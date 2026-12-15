"""Network remote-control API for the Mobipick Labs GUI.

The server exposes a small JSON-over-HTTP API so another machine (or an
automation agent such as Claude Code) can press toolbar buttons, wait for
launch events, read log tabs, and run commands in persistent ROS 1 shell
sessions inside the Mobipick containers.

Design notes:

- The HTTP server runs in a daemon thread. Anything that touches Qt objects
  is marshalled onto the GUI thread through :class:`GuiInvoker`.
- Events (button state changes, finished processes, auto-launch readiness,
  applied window layouts) are recorded in an :class:`EventBus` with
  monotonically increasing sequence numbers so clients can wait without
  missing anything.
- Shell sessions are plain ``subprocess.Popen`` pipes owned by the server.
  Their output is mirrored into a GUI tab and buffered with line sequence
  numbers so clients can decide how much of it to stream back.
"""
from __future__ import annotations

import base64
import codecs
import json
import os
import re
import secrets
import shlex
import subprocess
import sys
import threading
import time
import traceback
import uuid
from collections import deque
from dataclasses import dataclass
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Callable, Deque, Iterable
from urllib.parse import parse_qs, unquote, urlsplit

from PyQt5.QtCore import QObject, Qt, QThread, pyqtSignal

from .ansi import CSI_SEQ_RE, OSC_SEQ_RE

REMOTE_CONTROL_DEFAULTS: dict[str, Any] = {
    'enabled': False,
    'host': '0.0.0.0',
    'port': 8765,
    'token': '',
    'gui_timeout_s': 1.0,
    'shell_max_lines': 20000,
    'shell_start_timeout_s': 180.0,
    'default_exec_timeout_s': 60.0,
    'max_output_lines': 400,
}

END_MARKER_PREFIX = '__MPRC_END_'
PID_MARKER = '__MPRC_PID__'
_END_MARKER_RE = re.compile(r'^__MPRC_END_([0-9a-f]+)__ (-?\d+)\s*$')
_PID_MARKER_RE = re.compile(r'^__MPRC_PID__ (\d+)\s*$')
MASTER_MARKER_PREFIX = '__MPRC_MASTER_'
_MASTER_MARKER_RE = re.compile(r'^__MPRC_MASTER_([0-9a-f]+)__ ?(.*?)\s*$')
# Shell variable that remembers the ROS_MASTER_URI the GUI last put into a
# session. A ROS_MASTER_URI that differs from it was exported by the user of
# the shell and is left alone (see build_exec_line).
GUI_MASTER_VAR = '__MPRC_GUI_MASTER'
_LINE_SPLIT_RE = re.compile(r'\r?\n')


class RemoteControlError(Exception):
    """Base error carrying an HTTP status code."""

    status = HTTPStatus.BAD_REQUEST

    def __init__(self, message: str, *, status: HTTPStatus | int | None = None, **extra):
        super().__init__(message)
        self.message = message
        if status is not None:
            self.status = status
        self.extra = extra


class NotFound(RemoteControlError):
    status = HTTPStatus.NOT_FOUND


class Conflict(RemoteControlError):
    status = HTTPStatus.CONFLICT


class GuiTimeout(RemoteControlError):
    status = HTTPStatus.GATEWAY_TIMEOUT


# ---------------------------------------------------------------------------
# Event bus
# ---------------------------------------------------------------------------


class EventBus:
    """Thread-safe append-only event log with blocking waits."""

    def __init__(self, max_events: int = 5000):
        self._events: Deque[dict] = deque(maxlen=max_events)
        self._cond = threading.Condition()
        self._seq = 0

    @property
    def last_seq(self) -> int:
        with self._cond:
            return self._seq

    def emit(self, name: str, /, **data: Any) -> dict:
        with self._cond:
            self._seq += 1
            event = {
                'seq': self._seq,
                'time': time.time(),
                'name': str(name),
                'data': _jsonable(data),
            }
            self._events.append(event)
            self._cond.notify_all()
        return event

    def since(
        self,
        seq: int,
        names: Iterable[str] | None = None,
        *,
        limit: int | None = None,
    ) -> list[dict]:
        wanted = {str(n) for n in names} if names else None
        with self._cond:
            found = [
                event
                for event in self._events
                if event['seq'] > seq and (not wanted or event['name'] in wanted)
            ]
        if limit is not None and limit >= 0:
            found = found[-limit:] if limit else []
        return found

    def wait(
        self,
        names: Iterable[str] | None,
        since: int,
        timeout: float,
        *,
        key: str | None = None,
    ) -> dict | None:
        """Block until an event newer than ``since`` matches ``names``.

        With ``key``, events that carry a ``key`` field (``button_state``,
        ``button_ready``, ``process_finished``...) only match that key;
        events without one (``window_layout_applied``) still match.
        """
        wanted = {str(n) for n in names} if names else None
        deadline = time.monotonic() + max(0.0, float(timeout))
        with self._cond:
            while True:
                for event in self._events:
                    if event['seq'] <= since:
                        continue
                    if wanted and event['name'] not in wanted:
                        continue
                    if key is not None and 'key' in event['data'] and event['data']['key'] != key:
                        continue
                    return event
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self._cond.wait(remaining)


# ---------------------------------------------------------------------------
# GUI thread marshalling
# ---------------------------------------------------------------------------


class _Job:
    __slots__ = ('fn', 'result', 'error', 'done', 'lock', 'state')

    def __init__(self, fn: Callable[[], Any]):
        self.fn = fn
        self.result: Any = None
        self.error: BaseException | None = None
        self.done = threading.Event()
        self.lock = threading.Lock()
        self.state = 'pending'

    def cancel_if_pending(self) -> bool:
        """Cancel a queued call before the GUI thread begins executing it."""
        with self.lock:
            if self.state != 'pending':
                return False
            self.state = 'cancelled'
            return True

    def begin(self) -> bool:
        """Claim a queued call for execution unless its caller timed out."""
        with self.lock:
            if self.state != 'pending':
                return False
            self.state = 'running'
            return True


def thread_stack(ident: int | None, limit: int = 12) -> str:
    """Innermost ``limit`` Python frames of thread ``ident``, outermost first, as ``file:line func`` > ...

    Read from another thread with ``sys._current_frames()``, so it works while that thread is stuck (no
    ptrace or debugger needed). Empty when the thread is gone or runs no Python code.
    """
    frame = sys._current_frames().get(ident) if ident is not None else None
    if frame is None:
        return ''
    frames = traceback.extract_stack(frame)[-max(1, int(limit)):]
    return ' > '.join(f'{os.path.basename(f.filename)}:{f.lineno} {f.name}' for f in frames)


class GuiInvoker(QObject):
    """Run callables on the Qt GUI thread from any other thread."""

    _job_signal = pyqtSignal(object)
    # a GUI thread that stays busy is reported on stderr (the journal) at most this often, with its stack
    stack_report_interval_s = 30.0

    def __init__(self, parent: QObject | None = None):
        super().__init__(parent)
        self._job_signal.connect(self._run_job, Qt.QueuedConnection)
        self._gui_thread_ident = threading.get_ident()   # created on the GUI thread
        self._last_stack_report = 0.0

    def invoke(self, fn: Callable[[], Any], *, timeout: float = 1.0) -> Any:
        if QThread.currentThread() is self.thread():
            return fn()
        job = _Job(fn)
        self._job_signal.emit(job)
        if not job.done.wait(max(0.0, float(timeout))):
            cancelled = job.cancel_if_pending()
            outcome = (
                'the queued action was cancelled'
                if cancelled else
                'the action had already begun; its outcome is unknown'
            )
            message = (
                f'GUI action failed: the GUI thread was unavailable for '
                f'{timeout:g}s ({outcome})'
            )
            stack = thread_stack(self._gui_thread_ident)
            if stack:
                # names the loop that blocks it (#157: it spun for hours and nothing could attach to see where)
                message += f'; GUI thread busy in: {stack}'
                now = time.monotonic()
                if now - self._last_stack_report >= self.stack_report_interval_s:
                    self._last_stack_report = now
                    print(f'mobipick GUI remote control: {message}', file=sys.stderr, flush=True)
            raise GuiTimeout(message)
        if job.error is not None:
            raise job.error
        return job.result

    def post(self, fn: Callable[[], Any]) -> None:
        """Queue ``fn`` on the GUI thread without waiting for it."""
        self._job_signal.emit(_Job(fn))

    def _run_job(self, job: _Job) -> None:
        if not job.begin():
            job.done.set()
            return
        try:
            job.result = job.fn()
        except BaseException as exc:  # noqa: BLE001 - forwarded to caller
            job.error = exc
        finally:
            job.done.set()


class DirectInvoker:
    """Invoker used in tests and headless contexts: runs callables inline."""

    def invoke(self, fn: Callable[[], Any], *, timeout: float = 10.0) -> Any:
        return fn()

    def post(self, fn: Callable[[], Any]) -> None:
        fn()


# ---------------------------------------------------------------------------
# Shell sessions
# ---------------------------------------------------------------------------


def clean_output_line(line: str) -> str:
    """Strip terminal escapes and collapse carriage-return overwrites."""
    if '\x1b' in line:
        line = OSC_SEQ_RE.sub('', line)
        line = CSI_SEQ_RE.sub('', line)
        line = line.replace('\x1b7', '').replace('\x1b8', '')
    line = line.replace('\x07', '')
    if '\r' in line:
        line = line.split('\r')[-1]
    if '\b' in line:
        chars: list[str] = []
        for ch in line:
            if ch == '\b':
                if chars:
                    chars.pop()
            else:
                chars.append(ch)
        line = ''.join(chars)
    return line


def build_exec_line(command: str, token: str, master_uri: str | None = None) -> str:
    """Return the single shell line that runs ``command`` and prints a marker.

    The command is base64-encoded so arbitrary quoting, newlines, and shell
    syntax survive transport through the session's stdin pipe. Standard input
    of the command is redirected from ``/dev/null`` so commands that read the
    terminal fail fast instead of consuming later API requests.

    With ``master_uri`` (the GUI's current ROS master) the line first moves the
    shell's ``ROS_MASTER_URI`` to it, so a shell opened before roscore ran does
    not keep the fallback master forever. A value the user exported in the
    shell (one that differs from what the GUI last set, kept in
    ``GUI_MASTER_VAR``) is left alone until the user exports the GUI's master
    again. Every line also prints a hidden marker
    with the ``ROS_MASTER_URI`` the command starts with.
    """
    encoded = base64.b64encode(command.encode('utf-8')).decode('ascii')
    sync = ''
    if master_uri:
        quoted = shlex.quote(str(master_uri))
        # follow the GUI while the shell still has the value the GUI set, or
        # the GUI master of the previous command (a user who exported that
        # one asked to follow the GUI again)
        sync = (
            f'if [ -z "${{{GUI_MASTER_VAR}+x}}" ] || '
            f'[ "${{ROS_MASTER_URI:-}}" = "${GUI_MASTER_VAR}" ] || '
            f'[ "${{ROS_MASTER_URI:-}}" = "${{{GUI_MASTER_VAR}_SEEN:-}}" ]; then '
            f'export ROS_MASTER_URI={quoted}; {GUI_MASTER_VAR}={quoted}; fi; '
            f'{GUI_MASTER_VAR}_SEEN={quoted}; '
        )
    return (
        sync
        + f"printf '{MASTER_MARKER_PREFIX}%s__ %s\\n' {shlex.quote(token)} \"${{ROS_MASTER_URI:-}}\"; "
        f'eval "$(printf %s {shlex.quote(encoded)} | base64 -d)" </dev/null; '
        '__mprc_rc=$?; '
        f"printf '\\n{END_MARKER_PREFIX}%s__ %d\\n' {shlex.quote(token)} \"$__mprc_rc\"\n"
    )


@dataclass
class ShellCommand:
    id: int
    command: str
    token: str
    started: float
    first_seq: int
    finished: float | None = None
    exit_code: int | None = None
    last_seq: int | None = None
    timed_out: bool = False
    interrupted: bool = False
    session_closed: bool = False
    master_uri: str | None = None

    @property
    def running(self) -> bool:
        return self.finished is None

    def describe(self) -> dict:
        return {
            'id': self.id,
            'command': self.command,
            'running': self.running,
            'exit_code': self.exit_code,
            'started': self.started,
            'finished': self.finished,
            'duration_s': (
                round((self.finished or time.time()) - self.started, 3)
            ),
            'first_seq': self.first_seq,
            'last_seq': self.last_seq,
            'interrupted': self.interrupted,
            'session_closed': self.session_closed,
            'master_uri': self.master_uri,
        }


class RemoteShellSession:
    """A persistent shell whose stdin/stdout are driven by the API."""

    def __init__(
        self,
        session_id: int,
        name: str,
        argv: list[str],
        *,
        env: dict[str, str] | None = None,
        cwd: str | None = None,
        container_name: str | None = None,
        tab_key: str | None = None,
        target: str | None = None,
        runs_on: str = 'container',
        signal_prefix: list[str] | None = None,
        signal_quote: bool = False,
        stream_default: bool = True,
        max_lines: int = 20000,
        on_output: Callable[['RemoteShellSession', list[str]], None] | None = None,
        on_exit: Callable[['RemoteShellSession'], None] | None = None,
    ):
        self.id = session_id
        self.name = name
        self.argv = list(argv)
        self.container_name = container_name
        self.tab_key = tab_key
        self.target = target or container_name
        self.runs_on = str(runs_on or 'container')
        # command prefix that reaches the shell's own machine, e.g. ['docker',
        # 'exec', container] or ['ssh', ..., 'robot@host']; empty runs locally
        self.signal_prefix = (
            list(signal_prefix) if signal_prefix is not None
            else (['docker', 'exec', container_name] if container_name else [])
        )
        # ssh joins its remote arguments with spaces, so the remote command has
        # to reach it as one already-quoted word
        self.signal_quote = bool(signal_quote)
        self.stream_default = bool(stream_default)
        self.created = time.time()
        self.shell_pid: int | None = None
        self._on_output = on_output
        self._on_exit = on_exit
        self._cond = threading.Condition()
        self._lines: Deque[tuple[int, str]] = deque(maxlen=max(100, int(max_lines)))
        self._line_seq = 0
        self._partial = ''
        self._held: list[str] = []
        self._commands: dict[int, ShellCommand] = {}
        self._command_counter = 0
        self._current: ShellCommand | None = None
        self._closed = False
        self._close_thread: threading.Thread | None = None
        self._exit_code: int | None = None
        self._decoder = codecs.getincrementaldecoder('utf-8')(errors='replace')
        self.proc = subprocess.Popen(
            self.argv,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            env=env,
            cwd=cwd,
            bufsize=0,
            start_new_session=True,
        )
        self._reader = threading.Thread(
            target=self._read_loop,
            name=f'mobipick-remote-shell-{session_id}',
            daemon=True,
        )
        self._reader.start()

    # -- state -------------------------------------------------------------

    @property
    def closed(self) -> bool:
        return self._closed

    @property
    def busy(self) -> bool:
        with self._cond:
            return self._current is not None

    @property
    def last_seq(self) -> int:
        with self._cond:
            return self._line_seq

    def describe(self) -> dict:
        with self._cond:
            current = self._current.describe() if self._current else None
            line_count = self._line_seq
        return {
            'id': self.id,
            'name': self.name,
            'container': self.container_name,
            'target': self.target,
            'runs_on': self.runs_on,
            'tab': self.tab_key,
            'shell_pid': self.shell_pid,
            'closed': self._closed,
            'exit_code': self._exit_code,
            'busy': current is not None,
            'current_command': current,
            'stream_default': self.stream_default,
            'line_count': line_count,
            'created': self.created,
        }

    def command(self, command_id: int) -> ShellCommand:
        with self._cond:
            try:
                return self._commands[int(command_id)]
            except (KeyError, ValueError):
                raise NotFound(f'unknown command id {command_id}') from None

    # -- reader ------------------------------------------------------------

    def _read_loop(self) -> None:
        stdout = self.proc.stdout
        assert stdout is not None
        try:
            while True:
                try:
                    chunk = os.read(stdout.fileno(), 65536)
                except OSError:
                    chunk = b''
                if not chunk:
                    break
                self._ingest(self._decoder.decode(chunk))
        finally:
            self._ingest(self._decoder.decode(b'', final=True), final=True)
            code = self.proc.wait()
            self._finish_session(code)

    def _ingest(self, text: str, *, final: bool = False) -> None:
        if not text and not final:
            return
        data = self._partial + text
        parts = _LINE_SPLIT_RE.split(data)
        if final:
            self._partial = ''
            complete = list(parts)
            if complete and complete[-1] == '':
                complete.pop()
        else:
            self._partial = parts.pop() if parts else ''
            complete = parts
        complete = self._held + complete
        self._held = []
        if not complete:
            return
        visible: list[str] = []
        finished: list[ShellCommand] = []
        with self._cond:
            if not final and self._current is not None and clean_output_line(complete[-1]) == '':
                # bash writes the newline in front of the end marker on its own, so a blank last line may be that
                # newline: keep it back until the next output shows whether the end marker follows and drops it
                self._held = [complete.pop()]
            for raw in complete:
                line = clean_output_line(raw)
                pid_match = _PID_MARKER_RE.match(line)
                if pid_match:
                    self.shell_pid = int(pid_match.group(1))
                    continue
                master_match = _MASTER_MARKER_RE.match(line)
                if master_match:
                    current = self._current
                    if current is not None and current.token == master_match.group(1):
                        current.master_uri = master_match.group(2)
                    continue
                end_match = _END_MARKER_RE.match(line)
                if end_match:
                    token, code = end_match.group(1), int(end_match.group(2))
                    current = self._current
                    if current is not None and current.token == token:
                        # The marker is preceded by an extra newline so it
                        # always starts on its own line; drop that blank.
                        if (
                            self._lines
                            and self._lines[-1][0] > current.first_seq
                            and self._lines[-1][1] == ''
                        ):
                            self._lines.pop()
                            self._line_seq -= 1
                        current.exit_code = code
                        current.finished = time.time()
                        current.last_seq = self._line_seq
                        self._current = None
                        finished.append(current)
                    continue
                self._line_seq += 1
                self._lines.append((self._line_seq, line))
                visible.append(raw)
            self._cond.notify_all()
        if visible and self._on_output:
            try:
                self._on_output(self, visible)
            except Exception:
                pass

    def _finish_session(self, code: int) -> None:
        with self._cond:
            self._closed = True
            self._exit_code = code
            current = self._current
            if current is not None:
                current.finished = time.time()
                current.exit_code = code
                current.last_seq = self._line_seq
                current.session_closed = True
                self._current = None
            self._cond.notify_all()
        if self._on_exit:
            try:
                self._on_exit(self)
            except Exception:
                pass

    # -- commands ----------------------------------------------------------

    def run(self, command: str, *, master_uri: str | None = None) -> ShellCommand:
        """Start ``command`` and return its record without waiting.

        ``master_uri`` is the GUI's current ROS master the command should run
        against (see :func:`build_exec_line`); ``None`` keeps the shell's own.
        """
        with self._cond:
            if self._closed:
                raise Conflict('shell session is closed')
            if self._current is not None:
                raise Conflict(
                    'shell session is busy running command '
                    f'{self._current.id}: {self._current.command!r}; '
                    'wait for it, poll its output, or interrupt it',
                    command=self._current.describe(),
                )
            self._command_counter += 1
            token = uuid.uuid4().hex[:12]
            record = ShellCommand(
                id=self._command_counter,
                command=command,
                token=token,
                started=time.time(),
                first_seq=self._line_seq,
            )
            self._commands[record.id] = record
            self._current = record
            if len(self._commands) > 200:
                oldest = sorted(self._commands)[: len(self._commands) - 200]
                for key in oldest:
                    self._commands.pop(key, None)
        line = build_exec_line(command, token, master_uri)
        try:
            assert self.proc.stdin is not None
            self.proc.stdin.write(line.encode('utf-8'))
            self.proc.stdin.flush()
        except (OSError, ValueError) as exc:
            with self._cond:
                record.finished = time.time()
                record.exit_code = -1
                record.last_seq = self._line_seq
                record.session_closed = True
                self._current = None
                self._cond.notify_all()
            raise Conflict(f'failed to write to shell session: {exc}') from exc
        return record

    def wait(self, record: ShellCommand, timeout: float) -> bool:
        """Wait for ``record`` to finish; return False on timeout."""
        deadline = time.monotonic() + max(0.0, float(timeout))
        with self._cond:
            while record.running:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    record.timed_out = True
                    return False
                self._cond.wait(remaining)
        return True

    def wait_for_lines(self, since_seq: int, timeout: float) -> bool:
        """Block until a line newer than ``since_seq`` exists or the session idles out."""
        deadline = time.monotonic() + max(0.0, float(timeout))
        with self._cond:
            while self._line_seq <= since_seq:
                if self._closed:
                    return False
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return False
                self._cond.wait(remaining)
            return True

    def lines(
        self,
        *,
        since: int = 0,
        until: int | None = None,
        tail: int | None = None,
        grep: str | None = None,
        max_lines: int | None = None,
        include_partial: bool = False,
    ) -> tuple[list[dict], int, bool]:
        """Return ``(lines, total_matching, truncated)`` for the requested range."""
        pattern = re.compile(grep) if grep else None
        with self._cond:
            selected = [
                {'seq': seq, 'text': text}
                for seq, text in self._lines
                if seq > since and (until is None or seq <= until)
            ]
            partial = self._partial if include_partial else ''
        if pattern is not None:
            selected = [entry for entry in selected if pattern.search(entry['text'])]
        total = len(selected)
        truncated = False
        if tail is not None and tail >= 0 and len(selected) > tail:
            selected = selected[-tail:] if tail else []
            truncated = True
        if max_lines is not None and max_lines >= 0 and len(selected) > max_lines:
            selected = selected[-max_lines:] if max_lines else []
            truncated = True
        if partial:
            selected.append({'seq': None, 'text': clean_output_line(partial), 'partial': True})
        return selected, total, truncated

    def interrupt(self, sig: str = 'INT') -> dict:
        signal_name = str(sig or 'INT').upper().replace('SIG', '')
        if signal_name not in {'INT', 'TERM', 'KILL', 'HUP'}:
            raise RemoteControlError(f'unsupported signal {sig!r}')
        if self._closed:
            raise Conflict('shell session is closed')
        if not self.shell_pid:
            raise Conflict('shell PID is unknown; the session is not ready yet')
        with self._cond:
            current = self._current
            if current is not None:
                current.interrupted = True
        prefix = list(self.signal_prefix)
        script = (
            f'if command -v pkill >/dev/null 2>&1; then pkill -{signal_name} -P {self.shell_pid}; '
            f'else for p in $(pgrep -P {self.shell_pid}); do kill -{signal_name} "$p"; done; fi'
        )
        argv = (
            [*prefix, f'sh -c {shlex.quote(script)}'] if self.signal_quote
            else [*prefix, 'sh', '-c', script]
        )
        cp = subprocess.run(
            argv,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            check=False,
            timeout=15,
        )
        return {
            'signal': signal_name,
            'returncode': cp.returncode,
            'output': (cp.stdout or '').strip(),
        }

    def close(self, timeout: float = 5.0, *, wait: bool = True) -> threading.Thread:
        """Exit the shell and remove its container.

        The teardown waits for the shell to exit, then runs ``docker stop`` and
        ``docker rm`` (up to a minute for a shell that is still running a
        command), so it always happens on its own thread: the GUI thread
        cleans up after a lapsed client and must never block on it.  With
        ``wait`` the caller joins that thread; the returned thread lets a
        caller that passed ``wait=False`` join later.
        """
        with self._cond:
            thread = self._close_thread
            if thread is None:
                thread = threading.Thread(
                    target=self._teardown,
                    args=(timeout,),
                    name=f'mobipick-remote-shell-close-{self.id}',
                    daemon=True,
                )
                self._close_thread = thread
                thread.start()
        if wait:
            thread.join()
        return thread

    def _teardown(self, timeout: float) -> None:
        if not self._closed:
            try:
                assert self.proc.stdin is not None
                self.proc.stdin.write(b'exit\n')
                self.proc.stdin.flush()
                self.proc.stdin.close()
            except (OSError, ValueError, AssertionError):
                pass
            try:
                self.proc.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                try:
                    self.proc.terminate()
                    self.proc.wait(timeout=2)
                except Exception:
                    try:
                        self.proc.kill()
                    except Exception:
                        pass
            # The reader thread reports the exit (code, exit callback) once it
            # has read the last output: give it a moment, so a caller that
            # waits for the close sees the exit reported. A process that had to
            # be killed may leave it hanging, so the session counts as closed
            # from here on either way.
            self._reader.join(timeout=1.0)
            with self._cond:
                self._closed = True
                self._cond.notify_all()
        if self.container_name:
            for docker_args in (['stop', '-t', '2'], ['rm', '-f']):
                try:
                    subprocess.run(
                        ['docker', *docker_args, self.container_name],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        check=False,
                        timeout=30,
                    )
                except Exception:
                    pass
        elif self.signal_prefix and self.shell_pid:
            # a shell on another machine (ssh): closing the pipe ends the
            # transport, so whatever it still ran has to be killed there
            script = (
                f'pkill -KILL -P {self.shell_pid} 2>/dev/null; '
                f'kill -KILL {self.shell_pid} 2>/dev/null'
            )
            argv = (
                [*self.signal_prefix, f'sh -c {shlex.quote(script)}']
                if self.signal_quote
                else [*self.signal_prefix, 'sh', '-c', script]
            )
            try:
                subprocess.run(
                    argv,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    check=False,
                    timeout=30,
                )
            except Exception:
                pass


# ---------------------------------------------------------------------------
# Server
# ---------------------------------------------------------------------------


# A client's presence lapses this long after its last activity; when it lapses
# the GUI stops everything that client started (see
# MainWindow._sync_remote_clients).  Every request the client sends counts as
# activity (see RemoteControlServer.touch_presence; an anonymous GET is a monitor's
# read and refreshes nobody), and a client is kept while
# one of its shells runs a command or it streams events / output, so a client
# never needs a heartbeat process of its own: a background refresher that
# outlives its owner is exactly how a stale presence once lingered for hours.
PRESENCE_DEFAULT_TTL_S = 600.0
PRESENCE_MAX_TTL_S = 1800.0
# Header (or body / query field ``client``) naming the client a request belongs
# to; without it a request refreshes the client that owns new processes, i.e.
# the one present the longest.
CLIENT_HEADER = 'X-Client-Name'

API_INDEX = [
    ('GET', '/', 'This endpoint list.'),
    ('GET', '/status', 'GUI summary: workspace, image, running state, buttons, tabs, shells; "shell" says where POST /shell opens (container vs robot) and the robot target.'),
    ('GET', '/buttons', 'Toolbar buttons with their color state, text, args, full_command and readiness (startup_seconds, ready_in_s, ready).'),
    ('POST', '/buttons/{key}/click', 'Press a button. Body: {"args": {"name": "value"}, "wait_for": [events], "timeout": s, "allow_window": false}. Events with a key only match this button; "button_ready" returns at once when it is already ready. While headless mode is on, starting a button that opens a desktop window (RViz, RQt, viewers, Terminal) is refused with 409 and refused "headless_window"; take screenshots off-screen (e.g. a virtual display) or pass "allow_window": true only when the user explicitly asked to watch it.'),
    ('POST', '/buttons/{key}/start', 'Press only when the button is not running. Same body and headless window refusal as click.'),
    ('POST', '/buttons/{key}/stop', 'Press only when the button is running.'),
    ('GET', '/args', 'Launch arguments and world with values, choices, descriptions, scope (real, sim or shared; the scope that is off on this target is disabled), invalid choices, and applicable buttons.'),
    ('POST', '/args', 'Select argument values without touching the profile. Body: {"anygrasp_mode": "real", "world": "moelk_tables"}. On a remote ROS master a value that switches a careful feature or mode on is refused (400) and nothing is selected: only a tick in the Features dialog switches one on there.'),
    ('GET', '/features', 'Features of the button profile (features file beside it): groups with each mode or feature, its class, whether it is on, the options it sets, options the profile lacks and choices the rules refuse; the target (sim or real), the presets, the loaded preset and the options that differ from it.'),
    ('POST', '/features', 'Switch features relative to the current state. Body: {"on": [keys], "off": [keys], "modes": {"group": "mode"}, "options": {"name": "value"}}. On a remote ROS master careful features and modes stay off (only a tick in the Features dialog there switches one on; an allow_careful field is ignored and reported; an option that would set a value of such an unticked careful feature or mode is refused). Reports applied, refused (rules), missing and careful_kept_off.'),
    ('GET', '/preset', 'The loaded preset and the presets there are.'),
    ('POST', '/preset', 'Load a preset: {"name": "sim-full"} sets every feature and mode of it (careful ones stay off on a remote ROS master); or save the current selection as your preset: {"save": "name", "description": "..."}.'),
    ('GET', '/presence', 'Clients that declared they are using the GUI (lights the window icon), each with `owned`, the buttons, tabs, shells and recordings it started. Any number of differently named agents may be present at once.'),
    ('POST', '/presence', 'Declare that you are using the GUI. Body: {"name": "<agent>", "ttl_s": 600, "note": ""}. Every later request refreshes it (name yourself with the X-Client-Name header or a "client" field; an anonymous GET is a monitor read and refreshes nobody, an anonymous POST or DELETE refreshes the client present the longest), as does a running shell command or an open stream; ttl_s (max 1800) idle time without any of those lapses it and the GUI stops what you started.'),
    ('DELETE', '/presence', 'Declare that you are done; stops what you started unless {"keep": true}. Body: {"name": "<agent>", "token": "<token from the first POST /presence reply>"}; a wrong token is refused (409) so two agents with the same name cannot withdraw each other.'),
    ('GET', '/events?since=N&names=a,b&follow=1&timeout=s', 'List or stream (NDJSON) events.'),
    ('POST', '/wait', 'Block until an event. Body: {"events": [names], "since": N, "timeout": s, "key": "sim"}.'),
    ('POST', '/reload', 'Re-read gui_settings.yaml and the workspace button profile without restarting the GUI.'),
    ('GET', '/workspaces', 'Configured ROS workspaces (name, directory, image), the active one and whether processes run.'),
    ('POST', '/workspace', 'Switch the active ROS workspace like the combo box (all tabs are discarded and recreated). Body: {"name": "gpt_ws"}; "" is the Docker image default. Needs remote_control.allow_workspace_switch: true in gui_settings.yaml (403 otherwise). Refused (409) while workspace processes run, for an unknown name or a missing Docker image.'),
    ('GET', '/headless', 'Headless mode: enabled, the window buttons Auto Launch skips, and the headless_args each button gets.'),
    ('POST', '/headless', 'Switch headless mode for the next launches (running processes keep their windows). Body: {"enabled": true}. On: Auto Launch skips buttons that open a window (RViz, RQt, viewers), window_layout_applied fires with skipped "headless", and every button start appends its headless_args (e.g. sim gui:=false).'),
    ('GET', '/recording', 'Screen recording state: active, paused, segments, recorded_s, video_path and the sped-up video_speedup_path.'),
    ('POST', '/recording/{start|pause|resume|stop}', 'Control the screen recording without Auto Launch. Pause ends the current segment, resume starts the next one; stop concatenates the segments and renders the sped-up copy (event recording_exported).'),
    ('POST', '/tabs/{key}/stop', 'Stop the process behind a log tab: a button process, a customN command, or a remote shell.'),
    ('GET', '/tabs', 'Log tabs and whether their process runs.'),
    ('GET', '/tabs/{key}?tail=N&grep=RE', 'Plain text of a log tab.'),
    ('GET', '/dialogs', 'Active modal dialog, if any.'),
    ('POST', '/dialogs/dismiss', 'Close the active modal dialog. Body: {"button": "text|accept|reject"}.'),
    ('POST', '/command', 'Run text through the GUI custom command box. Body: {"command": "..."}.'),
    ('GET', '/shell', 'Open remote shell sessions.'),
    ('POST', '/shell', 'Open a shell. Body: {"name": "", "stream": true, "root": null, "robot": null}. Default: the ROS tool container, which is where ROS work belongs. "robot": true ssh-es onto the robot PC instead (remote ROS master mode only) for debugging that machine; see /status "shell".'),
    ('GET', '/shell/{id}', 'Session details and its current command.'),
    ('POST', '/shell/{id}/exec', 'Run a command. Body: {"command", "stream", "tail", "grep", "timeout", "wait"}. A local container shell follows the GUI\'s current ROS master unless it exported its own; the reply\'s master_uri is the master the command ran against (master_uri_gui and master_uri_note when that differs from the GUI\'s).'),
    ('GET', '/shell/{id}/output?since=N&tail=N&grep=RE&command=ID&follow=1&timeout=s', 'Fetch or stream buffered output.'),
    ('POST', '/shell/{id}/interrupt', 'Send SIGINT (or {"signal": "TERM"}) to the running command.'),
    ('POST', '/shell/{id}/settings', 'Change session defaults. Body: {"stream": bool}.'),
    ('DELETE', '/shell/{id}', 'Close the session and its container.'),
    ('POST', '/quit', 'Close the GUI with its normal cleanup.'),
]


class RemoteControlServer:
    """HTTP server that drives a GUI adapter from other threads."""

    def __init__(
        self,
        adapter: 'GuiAdapter',
        *,
        host: str = '0.0.0.0',
        port: int = 8765,
        token: str = '',
        invoker: Any = None,
        gui_timeout: float = 1.0,
        shell_max_lines: int = 20000,
        shell_start_timeout: float = 180.0,
        default_exec_timeout: float = 60.0,
        max_output_lines: int = 400,
    ):
        self.adapter = adapter
        self.host = host
        self.port = int(port)
        self.token = str(token or '')
        self.invoker = invoker or DirectInvoker()
        self.gui_timeout = max(0.5, float(gui_timeout))
        self.shell_max_lines = int(shell_max_lines)
        self.shell_start_timeout = float(shell_start_timeout)
        self.default_exec_timeout = float(default_exec_timeout)
        self.max_output_lines = int(max_output_lines)
        self.events = EventBus()
        self._sessions: dict[int, RemoteShellSession] = {}
        self._session_counter = 0
        self._sessions_lock = threading.Lock()
        self._httpd: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None
        self._active_requests = 0
        self._active_requests_lock = threading.Lock()
        self._clients: dict[str, dict] = {}
        self._clients_lock = threading.Lock()
        self._unknown_seen: set[str] = set()
        self._unknown_new: list[str] = []
        # (kind, key) of processes each client started and has not stopped yet
        self._owned: dict[str, list[dict]] = {}
        self._leave_reasons: dict[str, str] = {}
        # the client named by the request this thread is handling (#206)
        self._request = threading.local()
        self.started = time.time()

    # -- lifecycle ---------------------------------------------------------

    @property
    def running(self) -> bool:
        return self._httpd is not None

    @property
    def active_requests(self) -> int:
        """Number of HTTP requests currently being served (including streams)."""
        with self._active_requests_lock:
            return self._active_requests

    def _request_started(self) -> None:
        with self._active_requests_lock:
            self._active_requests += 1

    def _request_finished(self) -> None:
        with self._active_requests_lock:
            self._active_requests = max(0, self._active_requests - 1)

    # -- presence ----------------------------------------------------------
    #
    # A client that plans to send several requests announces itself first so
    # the GUI can show "in use" (window icon glow) for the whole session
    # instead of flickering per request.  Entries expire ``ttl_s`` after the
    # client's last activity in case it dies without saying goodbye; activity
    # is any request, a shell command it started that still runs, or a stream
    # it keeps open, so a present client is never expired while it works.

    def declare_presence(self, name: str, ttl_s: float | None = None, note: str = '') -> dict:
        name = str(name or '').strip()
        if not name:
            raise RemoteControlError('presence needs a client name')
        ttl = float(ttl_s) if ttl_s is not None else PRESENCE_DEFAULT_TTL_S
        ttl = max(1.0, min(ttl, PRESENCE_MAX_TTL_S))
        now = time.time()
        with self._clients_lock:
            self._expire_clients_locked(now)
            entry = self._clients.get(name)
            fresh = entry is None
            if fresh:
                # The token is only returned to the client that registered the
                # name; a bye must present it, so two agents that picked the same
                # name cannot withdraw (and clean up after) each other.
                entry = {'name': name, 'since': now, 'token': secrets.token_hex(8)}
                self._clients[name] = entry
            entry['last_activity'] = now
            entry['expires'] = now + ttl
            entry['ttl_s'] = ttl
            entry['note'] = str(note or '')
            snapshot = dict(entry)
        if fresh:
            self.events.emit('client_connected', name=name, note=snapshot['note'])
        else:
            snapshot.pop('token', None)  # a refresh does not reveal the token to a namesake
        return snapshot

    def touch_presence(self, name: str | None = None) -> str | None:
        """Count a request as activity of ``name`` (default: the current client).

        Returns the client refreshed, or None when nobody is present. Unknown
        names are ignored: only ``POST /presence`` creates a client.
        """
        name = str(name or '').strip() or self._current_client()
        if not name:
            return None
        now = time.time()
        with self._clients_lock:
            entry = self._clients.get(name)
            if entry is None:
                return None
            entry['expires'] = max(entry['expires'], now + entry['ttl_s'])
            entry['last_activity'] = now
        return name

    def _note_unknown_client(self, name: str | None) -> None:
        """Record, once per name, a request from a client without presence.

        Diagnostic only: an agent that drives the GUI without ``POST /presence``
        never turns the window icon green, and nothing else says so.
        """
        name = str(name or '').strip() or '(anonymous)'
        with self._clients_lock:
            if name in self._unknown_seen:
                return
            self._unknown_seen.add(name)
            self._unknown_new.append(name)
        self.events.emit('unknown_client', name=name)

    def take_unknown_clients(self) -> list[str]:
        """Names first seen without presence since the last call (for the GUI log)."""
        with self._clients_lock:
            names, self._unknown_new = self._unknown_new, []
        return names

    def _client_is_working(self, name: str) -> bool:
        """True while a shell this client started runs a command."""
        shell_ids = {e['key'] for e in self._owned.get(name, []) if e['kind'] == 'shell'}
        if not shell_ids:
            return False
        return any(session.id in shell_ids and session.busy for session in self.sessions())

    def withdraw_presence(self, name: str, *, keep: bool = False, token: str | None = None) -> bool:
        """Forget ``name``; with ``keep`` its processes are left running.

        ``token`` must be the one ``declare_presence`` returned for this
        registration; a wrong token is a namesake trying to say bye for
        somebody else and is refused with 409.
        """
        name = str(name or '').strip()
        with self._clients_lock:
            entry = self._clients.get(name)
            if entry is not None and entry.get('token') and str(token or '') != entry['token']:
                raise Conflict(
                    f'client {name!r} was registered by another session; pass the token '
                    'its POST /presence returned, or use a unique name per session'
                )
            removed = self._clients.pop(name, None) is not None
            if keep:
                self._owned.pop(name, None)
            if removed:
                self._leave_reasons[name] = 'done (processes kept)' if keep else 'done'
        if removed:
            self.events.emit('client_disconnected', name=name, keep=bool(keep))
        return removed

    # -- ownership: what each client started -------------------------------

    def _current_client(self) -> str | None:
        with self._clients_lock:
            self._expire_clients_locked(time.time())
            if not self._clients:
                return None
            return min(self._clients.values(), key=lambda entry: entry['since'])['name']

    def _request_client(self) -> str | None:
        """The present client the current request names, else None (anonymous)."""
        name = str(getattr(self._request, 'client', None) or '').strip()
        if not name:
            return None
        with self._clients_lock:
            self._expire_clients_locked(time.time())
            return name if name in self._clients else None

    def _record_owned(self, kind: str, key: Any) -> None:
        # what a request starts belongs to the client that sent it; only an
        # anonymous request falls back to the longest present client
        name = self._request_client() or self._current_client()
        if name is None:
            return
        with self._clients_lock:
            entries = self._owned.setdefault(name, [])
            if not any(e['kind'] == kind and e['key'] == key for e in entries):
                entries.append({'kind': kind, 'key': key, 'started': time.time()})

    def _forget_owned(self, kind: str, key: Any) -> None:
        with self._clients_lock:
            for entries in self._owned.values():
                entries[:] = [e for e in entries if not (e['kind'] == kind and e['key'] == key)]

    def owned_by(self, name: str) -> list[dict]:
        with self._clients_lock:
            return [dict(e) for e in self._owned.get(name, [])]

    def leave_reason(self, name: str) -> str:
        with self._clients_lock:
            return self._leave_reasons.pop(name, 'done')

    def take_owned(self, name: str) -> list[dict]:
        """Return and forget what ``name`` started; used for cleanup after it left."""
        with self._clients_lock:
            return self._owned.pop(name, [])

    def clients(self) -> list[dict]:
        """Present clients, expired entries pruned; ``[]`` when nobody is using the GUI."""
        now = time.time()
        with self._clients_lock:
            expired = self._expire_clients_locked(now)
            entries = [dict(entry) for entry in self._clients.values()]
        for name in expired:
            self.events.emit('client_disconnected', name=name, expired=True)
        for entry in entries:
            entry.pop('token', None)
            entry['expires_in_s'] = round(max(0.0, entry['expires'] - now), 1)
            entry['idle_s'] = round(max(0.0, now - entry.get('last_activity', entry['since'])), 1)
            entry['owned'] = [{'kind': e['kind'], 'key': e['key']} for e in self.owned_by(entry['name'])]
        return sorted(entries, key=lambda entry: entry['since'])

    @property
    def in_use(self) -> bool:
        return bool(self.clients())

    def _expire_clients_locked(self, now: float) -> list[str]:
        expired = []
        for name, entry in list(self._clients.items()):
            if entry['expires'] > now:
                continue
            if self._client_is_working(name):
                # a command of theirs is still running: that is activity too
                entry['expires'] = now + entry['ttl_s']
                entry['last_activity'] = now
                continue
            del self._clients[name]
            self._leave_reasons[name] = 'presence expired'
            expired.append(name)
        return expired

    @property
    def address(self) -> tuple[str, int]:
        if self._httpd is not None:
            host, port = self._httpd.server_address[:2]
            return str(host), int(port)
        return self.host, self.port

    def start(self) -> tuple[str, int]:
        if self._httpd is not None:
            return self.address
        server = self

        class Handler(_RequestHandler):
            remote = server

        httpd = ThreadingHTTPServer((self.host, self.port), Handler)
        httpd.daemon_threads = True
        self._httpd = httpd
        self._thread = threading.Thread(
            target=httpd.serve_forever,
            kwargs={'poll_interval': 0.25},
            name='mobipick-remote-control',
            daemon=True,
        )
        self._thread.start()
        self.events.emit('server_started', host=self.address[0], port=self.address[1])
        return self.address

    def stop(self, *, wait: bool = True) -> None:
        """Stop serving and tear down the shells (in the background when ``wait`` is false)."""
        self.close_all_sessions(wait=wait)
        httpd = self._httpd
        self._httpd = None
        if httpd is not None:
            try:
                httpd.shutdown()
                httpd.server_close()
            except Exception:
                pass
        if self._thread is not None:
            self._thread.join(timeout=2)
            self._thread = None

    def emit(self, name: str, /, **data: Any) -> dict:
        return self.events.emit(name, **data)

    # -- sessions ----------------------------------------------------------

    def sessions(self) -> list[RemoteShellSession]:
        with self._sessions_lock:
            return [self._sessions[key] for key in sorted(self._sessions)]

    def session(self, session_id: Any) -> RemoteShellSession:
        try:
            key = int(session_id)
        except (TypeError, ValueError):
            raise NotFound(f'invalid shell session id {session_id!r}') from None
        with self._sessions_lock:
            session = self._sessions.get(key)
        if session is None:
            raise NotFound(f'unknown shell session {key}')
        return session

    def session_for_tab(self, tab_key: str) -> RemoteShellSession | None:
        with self._sessions_lock:
            for session in self._sessions.values():
                if session.tab_key == tab_key:
                    return session
        return None

    def open_session(
        self,
        *,
        name: str = '',
        stream: bool | None = None,
        root: bool | None = None,
        robot: bool | None = None,
        timeout: float | None = None,
    ) -> dict:
        with self._sessions_lock:
            self._session_counter += 1
            session_id = self._session_counter
        label = str(name or '').strip() or f'Remote Shell {session_id}'
        spec = self._invoke(
            lambda: self.adapter.shell_spec(
                session_id, label, root=root, robot=robot
            )
        )
        network = str(spec.get('ensure_docker_network') or '').strip()
        if network:
            self._ensure_docker_network(network)
        session = RemoteShellSession(
            session_id,
            label,
            spec['argv'],
            env=spec.get('env'),
            cwd=spec.get('cwd'),
            container_name=spec.get('container_name'),
            tab_key=spec.get('tab_key'),
            target=spec.get('target'),
            runs_on=str(spec.get('runs_on') or 'container'),
            signal_prefix=spec.get('signal_prefix'),
            signal_quote=bool(spec.get('signal_quote')),
            stream_default=True if stream is None else bool(stream),
            max_lines=self.shell_max_lines,
            on_output=self._on_session_output,
            on_exit=self._on_session_exit,
        )
        with self._sessions_lock:
            self._sessions[session_id] = session
        self.events.emit(
            'shell_opened',
            id=session_id,
            name=label,
            container=spec.get('container_name'),
            target=spec.get('target'),
            runs_on=str(spec.get('runs_on') or 'container'),
        )
        self._record_owned('shell', session_id)
        init_command = str(spec.get('init_command') or '').strip()
        ready_timeout = self.shell_start_timeout if timeout is None else float(timeout)
        init = session.run(f'{init_command}; echo "{PID_MARKER} $$"' if init_command else f'echo "{PID_MARKER} $$"')
        ready = session.wait(init, ready_timeout)
        init_lines, _, _ = session.lines(since=init.first_seq, until=init.last_seq, tail=self.max_output_lines)
        result = {
            'session': session.describe(),
            'ready': ready and not session.closed and init.exit_code == 0,
            'startup_output': [entry['text'] for entry in init_lines],
        }
        notice = str(spec.get('notice') or '').strip()
        if notice:
            result['notice'] = notice
        if not result['ready']:
            result['error'] = (
                'shell session exited during startup'
                if session.closed
                else 'shell session did not become ready in time'
                if not ready
                else f'startup command failed with exit code {init.exit_code}'
            )
        return result

    @staticmethod
    def _ensure_docker_network(name: str) -> None:
        """Ensure a network from an HTTP worker, never from the Qt thread."""
        inspected = subprocess.run(
            ['docker', 'network', 'inspect', name],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        )
        if inspected.returncode != 0:
            subprocess.run(
                ['docker', 'network', 'create', name],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                check=False,
            )

    def stop_tab(self, key: str) -> dict:
        """Stop whatever runs behind log tab ``key`` (button, custom command, shell)."""
        session = self.session_for_tab(key)
        if session is not None:
            result = self.close_session(session.id)
            return {'tab': key, 'stopped': True, 'kind': 'shell', 'session': result.get('session')}
        result = dict(self._invoke(lambda: self.adapter.stop_tab(key)))
        if result.get('stopped'):
            self._forget_owned('tab', key)
            self._forget_owned('button', key)
        return result

    def close_session(self, session_id: Any, *, wait: bool = True) -> dict:
        """Forget and tear down a shell; ``wait=False`` returns before the teardown ends."""
        session = self.session(session_id)
        self._forget_owned('shell', session.id)
        with self._sessions_lock:
            self._sessions.pop(session.id, None)
        session.close(wait=wait)
        self.events.emit('shell_closed', id=session.id, name=session.name)
        return {'session': session.describe()}

    def close_all_sessions(self, *, wait: bool = True) -> None:
        """Tear down every shell at once; with ``wait`` join all teardowns."""
        with self._sessions_lock:
            sessions = list(self._sessions.values())
            self._sessions.clear()
        threads = []
        for session in sessions:
            try:
                threads.append(session.close(wait=False))
            except Exception:
                pass
        if wait:
            for thread in threads:
                thread.join()

    def _on_session_output(self, session: RemoteShellSession, lines: list[str]) -> None:
        text = ''.join(line + '\n' for line in lines)
        self.invoker.post(lambda: self.adapter.mirror_shell_output(session, text))

    def _on_session_exit(self, session: RemoteShellSession) -> None:
        self.events.emit('shell_exited', id=session.id, name=session.name, exit_code=session._exit_code)
        self.invoker.post(lambda: self.adapter.shell_session_exited(session))

    # -- helpers -----------------------------------------------------------

    def _invoke(self, fn: Callable[[], Any], timeout: float | None = None) -> Any:
        return self.invoker.invoke(fn, timeout=self.gui_timeout if timeout is None else timeout)

    def _active_dialog(self) -> dict | None:
        try:
            return self.invoker.invoke(self.adapter.active_dialog, timeout=2.0)
        except Exception:
            return None

    def _envelope(self, payload: dict | None = None) -> dict:
        data = {'ok': True}
        if payload:
            data.update(payload)
        data['seq'] = self.events.last_seq
        return data

    # -- request dispatch ------------------------------------------------

    def handle(self, method: str, path: str, query: dict[str, str], body: dict,
               client: str | None = None) -> tuple[int, dict]:
        """Dispatch a non-streaming request; returns ``(status, payload)``.

        ``client`` (the ``X-Client-Name`` header) names whose presence the
        request refreshes; ``client`` in the body or query does the same.
        """
        parts = [unquote(part) for part in path.strip('/').split('/') if part]
        named = client or body.get('client') or query.get('client')
        # an anonymous read is a monitor's poll (a watchdog asks /status or /recording every few
        # seconds), not a client's work: it would keep the longest present client alive forever,
        # also one whose owner is gone and can no longer say bye; a client's own reads name it
        monitor_read = method == 'GET' and not named
        if parts and parts != ['presence']:
            if monitor_read:
                if self._current_client() is None:
                    self._note_unknown_client(named)   # reported as before when nobody is present
            elif self.touch_presence(named) is None:
                self._note_unknown_client(named)
        self._request.client = named
        try:
            payload = self._dispatch(method, parts, query, body)
        except GuiTimeout as exc:
            cached = self.adapter.status()
            data = {
                'ok': False,
                'error': exc.message,
                'dialog': cached.get('dialog'),
            }
            data.update(exc.extra)
            return int(exc.status), data
        except RemoteControlError as exc:
            data = {'ok': False, 'error': exc.message}
            data.update(_jsonable(exc.extra))
            return int(exc.status), data
        except Exception as exc:  # noqa: BLE001 - reported to the client
            return int(HTTPStatus.INTERNAL_SERVER_ERROR), {
                'ok': False,
                'error': f'{type(exc).__name__}: {exc}',
            }
        finally:
            self._request.client = None
        return int(HTTPStatus.OK), self._envelope(payload)

    def _dispatch(self, method: str, parts: list[str], query: dict[str, str], body: dict) -> dict:
        if not parts:
            if method != 'GET':
                raise RemoteControlError('method not allowed', status=HTTPStatus.METHOD_NOT_ALLOWED)
            return {
                'name': 'mobipick-labs-docker-gui remote control',
                'endpoints': [
                    {'method': m, 'path': p, 'description': d} for m, p, d in API_INDEX
                ],
                'events': [
                    'server_started', 'button_state', 'button_ready', 'process_finished',
                    'auto_launch_started', 'auto_launch_ready', 'auto_launch_complete',
                    'auto_launch_stopped', 'window_layout_applied', 'shell_opened',
                    'shell_exited', 'shell_closed', 'client_connected',
                    'client_disconnected', 'config_reloaded', 'gui_closing',
                    'recording_started', 'recording_paused', 'recording_resumed',
                    'recording_stopped', 'recording_exported', 'headless_changed', 'workspace_changed',
                    'preset_applied',
                ],
            }
        head = parts[0]
        if head == 'status' and method == 'GET':
            status = self.adapter.status()
            status['shells'] = [session.describe() for session in self.sessions()]
            status['clients'] = self.clients()
            status['in_use'] = bool(status['clients'])
            status['server'] = {
                'host': self.address[0],
                'port': self.address[1],
                'uptime_s': round(time.time() - self.started, 1),
            }
            return status
        if head == 'buttons':
            return self._dispatch_buttons(method, parts[1:], body)
        if head == 'presence' and len(parts) == 1:
            if method == 'GET':
                return {'clients': self.clients()}
            if method == 'POST':
                entry = self.declare_presence(
                    body.get('name') or query.get('name') or '',
                    _float_param(body.get('ttl_s'), None),
                    str(body.get('note') or ''),
                )
                entry['expires_in_s'] = round(entry['expires'] - time.time(), 1)
                return {'client': entry, 'clients': self.clients()}
            if method == 'DELETE':
                name = str(body.get('name') or query.get('name') or '')
                keep = _bool_param(body.get('keep', query.get('keep')), False)
                token = str(body.get('token') or query.get('presence_token') or '')
                return {'removed': self.withdraw_presence(name, keep=keep, token=token), 'clients': self.clients()}
            raise RemoteControlError('method not allowed', status=HTTPStatus.METHOD_NOT_ALLOWED)
        if head == 'events' and method == 'GET':
            since = _int_param(query.get('since'), 0)
            names = _list_param(query.get('names'))
            limit = _int_param(query.get('limit'), 200)
            events = self.events.since(since, names, limit=limit)
            return {'events': events}
        if head == 'wait' and method == 'POST':
            names = _list_param(body.get('events') or body.get('event'))
            since = _int_param(body.get('since'), None)
            timeout = _float_param(body.get('timeout'), 120.0)
            key = str(body.get('key')).strip() if body.get('key') else None
            return self._wait_for_event(names, since, timeout, key=key)
        if head == 'args' and len(parts) == 1:
            if method == 'GET':
                return {'args': self._invoke(self.adapter.args)}
            if method == 'POST':
                values = body.get('args') if isinstance(body.get('args'), dict) else body
                values = {k: v for k, v in dict(values).items() if k != 'args'}
                if not values:
                    raise RemoteControlError('body must map argument names to values')
                return self._invoke(lambda: self.adapter.set_args_by_agent(values))
            raise RemoteControlError('method not allowed', status=HTTPStatus.METHOD_NOT_ALLOWED)
        if head == 'features' and len(parts) == 1:
            if method == 'GET':
                return {'features': self._invoke(self.adapter.features)}
            if method == 'POST':
                return {'features': self._invoke(lambda: self.adapter.set_features(dict(body)))}
            raise RemoteControlError('method not allowed', status=HTTPStatus.METHOD_NOT_ALLOWED)
        if head == 'preset' and len(parts) == 1:
            if method == 'GET':
                status = self._invoke(self.adapter.features)
                return {'preset': status.get('preset'), 'presets': status.get('presets', [])}
            if method == 'POST':
                result = self._invoke(lambda: self.adapter.set_preset(dict(body)))
                self.emit('preset_applied', preset=result.get('preset') or result.get('name'))
                return {'preset': result}
            raise RemoteControlError('method not allowed', status=HTTPStatus.METHOD_NOT_ALLOWED)
        if head == 'workspaces' and len(parts) == 1 and method == 'GET':
            return {'workspaces': self._invoke(self.adapter.workspaces)}
        if head == 'workspace' and len(parts) == 1 and method == 'POST':
            if 'name' not in body:
                raise RemoteControlError('body must be {"name": "<workspace>"}')
            result = self._invoke(
                lambda: self.adapter.set_workspace(str(body.get('name') or '')),
                timeout=30.0,
            )
            if not result.get('accepted'):
                raise RemoteControlError(result.get('reason', 'refused'), status=HTTPStatus.CONFLICT)
            if result.get('changed'):
                self.emit('workspace_changed', workspace=result.get('active'))
            return {'workspace': result}
        if head == 'headless' and len(parts) == 1:
            if method == 'GET':
                return {'headless': self._invoke(self.adapter.headless)}
            if method == 'POST':
                if 'enabled' not in body:
                    raise RemoteControlError('body must be {"enabled": true|false}')
                enabled = _bool_param(body.get('enabled'), False)
                result = self._invoke(lambda: self.adapter.set_headless(enabled))
                self.emit('headless_changed', enabled=bool(result.get('enabled')))
                return {'headless': result}
            raise RemoteControlError('method not allowed', status=HTTPStatus.METHOD_NOT_ALLOWED)
        if head == 'recording':
            if method == 'GET' and len(parts) == 1:
                return {'recording': self._invoke(self.adapter.recording)}
            if method == 'POST' and len(parts) == 2:
                action = parts[1]
                event_names = {'start': 'started', 'pause': 'paused', 'resume': 'resumed', 'stop': 'stopped'}
                if action not in event_names:
                    raise NotFound(f'unknown recording action {action!r}')
                result = self._invoke(lambda: self.adapter.recording_action(action))
                if result.get('accepted'):
                    if action == 'start':
                        self._record_owned('recording', 'screen')
                    elif action == 'stop':
                        self._forget_owned('recording', 'screen')
                    self.emit(f'recording_{event_names[action]}')
                return result
            raise RemoteControlError('method not allowed', status=HTTPStatus.METHOD_NOT_ALLOWED)
        if head == 'tabs':
            if method == 'POST' and len(parts) == 3 and parts[2] == 'stop':
                return self.stop_tab(parts[1])
            if method != 'GET':
                raise RemoteControlError('method not allowed', status=HTTPStatus.METHOD_NOT_ALLOWED)
            if len(parts) == 1:
                return {'tabs': self.adapter.cached_tabs()}
            key = parts[1]
            tail = _int_param(query.get('tail'), 100)
            grep = query.get('grep') or None
            text = self._invoke(lambda: self.adapter.tab_text(key))
            lines = text.splitlines()
            total = len(lines)
            if grep:
                pattern = re.compile(grep)
                lines = [line for line in lines if pattern.search(line)]
            matched = len(lines)
            truncated = False
            if tail is not None and tail >= 0 and len(lines) > tail:
                lines = lines[-tail:] if tail else []
                truncated = True
            return {
                'tab': key,
                'total_lines': total,
                'matched_lines': matched,
                'truncated': truncated,
                'lines': lines,
            }
        if head == 'dialogs':
            if method == 'GET' and len(parts) == 1:
                return {'dialog': self._invoke(self.adapter.active_dialog)}
            if method == 'POST' and len(parts) == 2 and parts[1] == 'dismiss':
                button = str(body.get('button') or 'reject')
                return self._invoke(lambda: self.adapter.dismiss_dialog(button))
        if head == 'reload' and method == 'POST':
            return self._invoke(self.adapter.reload_configuration)
        if head == 'command' and method == 'POST':
            command = str(body.get('command') or '').strip()
            if not command:
                raise RemoteControlError('"command" is required')
            result = dict(self._invoke(lambda: self.adapter.run_gui_command(command)))
            if result.get('accepted') and result.get('tab'):
                self._record_owned('tab', result['tab'])
            return result
        if head == 'shell':
            return self._dispatch_shell(method, parts[1:], query, body)
        if head == 'quit' and method == 'POST':
            self.events.emit('gui_closing')
            self.invoker.post(self.adapter.quit)
            return {'quitting': True}
        raise NotFound(f'no endpoint for {method} /{"/".join(parts)}')

    def _dispatch_buttons(self, method: str, parts: list[str], body: dict) -> dict:
        if not parts:
            if method != 'GET':
                raise RemoteControlError('method not allowed', status=HTTPStatus.METHOD_NOT_ALLOWED)
            return {'buttons': self.adapter.cached_buttons()}
        key = parts[0]
        action = parts[1] if len(parts) > 1 else 'click'
        if method != 'POST' or action not in {'click', 'start', 'stop'}:
            raise NotFound(f'unknown button action {action!r}')
        names = _list_param(body.get('wait_for'))
        timeout = _float_param(body.get('timeout'), 120.0)
        args = body.get('args')
        if args is not None and not isinstance(args, dict):
            raise RemoteControlError('"args" must map argument names to values')
        allow_window = _bool_param(body.get('allow_window'), False)
        if not allow_window and action != 'stop':
            # headless: an agent must not pop a window up on the user's desktop
            refusal = self._invoke(lambda: self.adapter.window_press_refusal(key, action))
            if refusal:
                raise RemoteControlError(
                    str(refusal.get('reason') or 'refused: the button opens a window'),
                    status=HTTPStatus.CONFLICT,
                    accepted=False,
                    refused='headless_window',
                    button=refusal.get('button'),
                )
        since = self.events.last_seq
        ignored = {}
        if args and action != 'stop':
            ignored = self._invoke(lambda: self.adapter.set_args_by_agent(args)).get('ignored_args') or {}
        client = self._request_client() or self._current_client() or 'remote control'
        result = self._invoke(lambda: self.adapter.press_button_by(key, action, client))
        result = dict(result)
        if ignored:
            result['ignored_args'] = ignored
        if result.get('accepted'):
            # a click toggles: it starts the process unless it was running
            if action == 'stop' or (action == 'click' and result.get('was_running')):
                self._forget_owned('button', key)
            else:
                self._record_owned('button', key)
        if names:
            button = result.get('button') or {}
            if not result.get('accepted') and 'button_ready' in names and button.get('ready'):
                # already running and past its startup estimate: nothing to wait for
                result['wait'] = {
                    'timed_out': False, 'since': since, 'event': None, 'already_ready': True,
                }
            elif result.get('accepted'):
                result['wait'] = self._wait_for_event(names, since, timeout, key=key)
        return result

    def _wait_for_event(
        self, names: list[str], since: int | None, timeout: float, *, key: str | None = None
    ) -> dict:
        start_seq = self.events.last_seq if since is None else since
        event = self.events.wait(names, start_seq, timeout, key=key)
        if event is None:
            return {
                'timed_out': True,
                'events': names,
                'since': start_seq,
                'timeout': timeout,
                'event': None,
            }
        return {'timed_out': False, 'since': start_seq, 'event': event}

    def _dispatch_shell(self, method: str, parts: list[str], query: dict[str, str], body: dict) -> dict:
        if not parts:
            if method == 'GET':
                return {'shells': [session.describe() for session in self.sessions()]}
            if method == 'POST':
                return self.open_session(
                    name=str(body.get('name') or ''),
                    stream=_bool_param(body.get('stream'), None),
                    root=_bool_param(body.get('root'), None),
                    robot=_bool_param(body.get('robot'), None),
                    timeout=_float_param(body.get('timeout'), None),
                )
            raise RemoteControlError('method not allowed', status=HTTPStatus.METHOD_NOT_ALLOWED)
        session = self.session(parts[0])
        action = parts[1] if len(parts) > 1 else ''
        if method == 'GET' and not action:
            return {'session': session.describe()}
        if (method == 'DELETE' and not action) or (method == 'POST' and action == 'close'):
            return self.close_session(session.id)
        if method == 'POST' and action == 'exec':
            return self._exec(session, body)
        if method == 'GET' and action == 'output':
            return self._output(session, query)
        if method == 'POST' and action == 'interrupt':
            return session.interrupt(str(body.get('signal') or 'INT'))
        if method == 'POST' and action == 'settings':
            stream = _bool_param(body.get('stream'), None)
            if stream is not None:
                session.stream_default = stream
            return {'session': session.describe()}
        raise NotFound(f'unknown shell action {method} {action!r}')

    def _exec(self, session: RemoteShellSession, body: dict) -> dict:
        command = body.get('command')
        if not isinstance(command, str) or not command.strip():
            raise RemoteControlError('"command" is required')
        stream = _bool_param(body.get('stream'), session.stream_default)
        wait = _bool_param(body.get('wait'), True)
        timeout = _float_param(body.get('timeout'), self.default_exec_timeout)
        tail = _int_param(body.get('tail'), None)
        grep = body.get('grep') or None
        max_lines = _int_param(body.get('max_lines'), self.max_output_lines)
        gui_master = self._shell_master_uri(session)
        record = session.run(command, master_uri=gui_master)
        if not wait:
            return {'command': record.describe(), 'session_id': session.id, 'waited': False}
        finished = session.wait(record, timeout)
        result: dict[str, Any] = {
            'command': record.describe(),
            'session_id': session.id,
            'waited': True,
            'timed_out': not finished,
            'master_uri': record.master_uri,
        }
        if gui_master and record.master_uri is not None and record.master_uri != gui_master:
            result['master_uri_gui'] = gui_master
            result['master_uri_note'] = (
                f'the command ran against ROS_MASTER_URI={record.master_uri or "(unset)"}, '
                f'which this shell exported itself, but the GUI master is {gui_master}; '
                f'run "export ROS_MASTER_URI={gui_master}" to follow the GUI again'
            )
        lines, total, truncated = session.lines(
            since=record.first_seq,
            until=record.last_seq,
            tail=tail,
            grep=grep,
            max_lines=max_lines if stream else 0,
            include_partial=stream and not finished,
        )
        result['line_count'] = total
        if stream:
            result['output'] = [entry['text'] for entry in lines]
            result['truncated'] = truncated
        else:
            result['output_hint'] = (
                f'GET /shell/{session.id}/output?command={record.id}&tail=50 '
                'returns the buffered output'
            )
        if not finished:
            result['hint'] = (
                'command still running; poll /output, wait again, or POST /interrupt'
            )
        return result

    def _shell_master_uri(self, session: RemoteShellSession) -> str | None:
        """Return the GUI's current ROS master for ``session``, or ``None``.

        ``None`` means the shell keeps its own value (a shell on the robot, the
        remote ROS master mode, or an adapter without a master). A failure to
        ask the GUI must not block the command, so it also gives ``None``.
        """
        try:
            value = self._invoke(lambda: self.adapter.shell_master_uri(session))
        except Exception:
            return None
        return str(value) if value else None

    def _output(self, session: RemoteShellSession, query: dict[str, str]) -> dict:
        since = _int_param(query.get('since'), 0)
        until: int | None = None
        command_id = _int_param(query.get('command'), None)
        record = None
        if command_id is not None:
            record = session.command(command_id)
            since = max(since, record.first_seq)
            until = record.last_seq
        tail = _int_param(query.get('tail'), None)
        grep = query.get('grep') or None
        max_lines = _int_param(query.get('max_lines'), self.max_output_lines)
        lines, total, truncated = session.lines(
            since=since,
            until=until,
            tail=tail,
            grep=grep,
            max_lines=max_lines,
            include_partial=_bool_param(query.get('partial'), False),
        )
        return {
            'session_id': session.id,
            'command': record.describe() if record else None,
            'since': since,
            'last_seq': session.last_seq,
            'matched_lines': total,
            'truncated': truncated,
            'lines': lines,
            'busy': session.busy,
            'closed': session.closed,
        }

    # -- streaming ---------------------------------------------------------

    def stream_events(self, query: dict[str, str], write: Callable[[dict], bool],
                      client: str | None = None) -> None:
        since = _int_param(query.get('since'), self.events.last_seq)
        names = _list_param(query.get('names'))
        timeout = _float_param(query.get('timeout'), 300.0)
        deadline = time.monotonic() + timeout
        client = self.touch_presence(client or query.get('client'))
        for event in self.events.since(since, names):
            since = event['seq']
            if not write(event):
                return
        while True:
            self.touch_presence(client)      # an open stream is activity
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                write({'name': 'stream_timeout', 'seq': self.events.last_seq})
                return
            event = self.events.wait(names, since, min(remaining, 1.0))
            if event is None:
                continue
            since = event['seq']
            if not write(event):
                return

    def stream_shell_output(
        self,
        session: RemoteShellSession,
        query: dict[str, str],
        write: Callable[[dict], bool],
        client: str | None = None,
    ) -> None:
        since = _int_param(query.get('since'), None)
        grep = query.get('grep') or None
        pattern = re.compile(grep) if grep else None
        command_id = _int_param(query.get('command'), None)
        timeout = _float_param(query.get('timeout'), 300.0)
        record = session.command(command_id) if command_id is not None else None
        if since is None:
            since = record.first_seq if record else session.last_seq
        deadline = time.monotonic() + timeout
        client = self.touch_presence(client or query.get('client'))
        while True:
            self.touch_presence(client)      # an open stream is activity
            # ``grep`` is applied here, not in ``lines()``: ``since`` must
            # advance over every line the shell produced, matching or not,
            # because ``wait_for_lines`` returns at once while a newer line
            # exists.  Filtering first left ``since`` behind on unmatched
            # lines and the loop spun at 100 % CPU until the stream timed out.
            lines, _, _ = session.lines(since=since, max_lines=None)
            for entry in lines:
                since = entry['seq']
                if pattern is not None and not pattern.search(entry['text']):
                    continue
                if not write(entry):
                    return
            with session._cond:
                current = session._current
            finished = record is not None and not record.running
            idle = record is None and current is None
            if finished or (idle and since >= session.last_seq) or session.closed:
                if session.lines(since=since, max_lines=None)[0]:
                    continue
                write({
                    'done': True,
                    'closed': session.closed,
                    'busy': session.busy,
                    'command': record.describe() if record else None,
                    'last_seq': session.last_seq,
                })
                return
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                write({'done': False, 'timed_out': True, 'last_seq': session.last_seq})
                return
            session.wait_for_lines(since, min(remaining, 1.0))


# ---------------------------------------------------------------------------
# HTTP plumbing
# ---------------------------------------------------------------------------


class _RequestHandler(BaseHTTPRequestHandler):
    remote: RemoteControlServer
    protocol_version = 'HTTP/1.1'
    server_version = 'MobipickRemoteControl/1.0'

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002 - Qt API naming
        return

    def _authorized(self) -> bool:
        token = self.remote.token
        if not token:
            return True
        header = self.headers.get('Authorization', '')
        if header.lower().startswith('bearer ') and secrets.compare_digest(header[7:].strip(), token):
            return True
        alt = self.headers.get('X-Mobipick-Token', '')
        if alt and secrets.compare_digest(alt.strip(), token):
            return True
        query = parse_qs(urlsplit(self.path).query)
        query_token = (query.get('token') or [''])[0]
        return bool(query_token) and secrets.compare_digest(query_token, token)

    def _send_json(self, status: int, payload: dict) -> None:
        data = json.dumps(payload, ensure_ascii=False).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def _read_body(self) -> dict:
        length = int(self.headers.get('Content-Length') or 0)
        if length <= 0:
            return {}
        raw = self.rfile.read(length)
        if not raw.strip():
            return {}
        try:
            body = json.loads(raw.decode('utf-8'))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise RemoteControlError(f'invalid JSON body: {exc}') from exc
        if not isinstance(body, dict):
            raise RemoteControlError('JSON body must be an object')
        return body

    def _handle(self, method: str) -> None:
        self.remote._request_started()
        try:
            self._handle_request(method)
        finally:
            self.remote._request_finished()

    def _handle_request(self, method: str) -> None:
        if not self._authorized():
            self._send_json(int(HTTPStatus.UNAUTHORIZED), {'ok': False, 'error': 'missing or invalid token'})
            return
        split = urlsplit(self.path)
        query = {key: values[-1] for key, values in parse_qs(split.query, keep_blank_values=True).items()}
        query.pop('token', None)
        try:
            body = self._read_body() if method in {'POST', 'PUT', 'PATCH', 'DELETE'} else {}
        except RemoteControlError as exc:
            self._send_json(int(exc.status), {'ok': False, 'error': exc.message})
            return
        client = (self.headers.get(CLIENT_HEADER) or '').strip() or None
        if method == 'GET' and _bool_param(query.get('follow'), False):
            if self._stream(split.path, query, client):
                return
        status, payload = self.remote.handle(method, split.path, query, body, client)
        self._send_json(status, payload)

    def _stream(self, path: str, query: dict[str, str], client: str | None = None) -> bool:
        parts = [unquote(part) for part in path.strip('/').split('/') if part]
        if parts == ['events']:
            producer = lambda write: self.remote.stream_events(query, write, client)  # noqa: E731
        elif len(parts) == 3 and parts[0] == 'shell' and parts[2] == 'output':
            try:
                session = self.remote.session(parts[1])
            except RemoteControlError as exc:
                self._send_json(int(exc.status), {'ok': False, 'error': exc.message})
                return True
            producer = lambda write: self.remote.stream_shell_output(session, query, write, client)  # noqa: E731
        else:
            return False
        self.send_response(int(HTTPStatus.OK))
        self.send_header('Content-Type', 'application/x-ndjson; charset=utf-8')
        self.send_header('Transfer-Encoding', 'chunked')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Accel-Buffering', 'no')
        self.end_headers()

        def write(item: dict) -> bool:
            data = (json.dumps(item, ensure_ascii=False) + '\n').encode('utf-8')
            try:
                self.wfile.write(f'{len(data):x}\r\n'.encode('ascii') + data + b'\r\n')
                self.wfile.flush()
                return True
            except (BrokenPipeError, ConnectionResetError, OSError):
                return False

        try:
            producer(write)
        finally:
            try:
                self.wfile.write(b'0\r\n\r\n')
                self.wfile.flush()
            except OSError:
                pass
            self.close_connection = True
        return True

    def do_GET(self) -> None:  # noqa: N802 - http.server API
        self._handle('GET')

    def do_POST(self) -> None:  # noqa: N802 - http.server API
        self._handle('POST')

    def do_DELETE(self) -> None:  # noqa: N802 - http.server API
        self._handle('DELETE')

    def do_PATCH(self) -> None:  # noqa: N802 - http.server API
        self._handle('PATCH')


# ---------------------------------------------------------------------------
# Adapter protocol (implemented by MainWindow's remote adapter)
# ---------------------------------------------------------------------------


class GuiAdapter:
    """Interface the server expects.

    Widget methods run on the GUI thread. Cached read methods must be safe on
    HTTP threads; the defaults support headless test adapters.
    """

    def status(self) -> dict:
        raise NotImplementedError

    def buttons(self) -> list[dict]:
        raise NotImplementedError

    def cached_buttons(self) -> list[dict]:
        return self.buttons()

    def press_button(self, key: str, action: str) -> dict:
        raise NotImplementedError

    def press_button_by(self, key: str, action: str, client: str) -> dict:
        """Press for a remote-control client (an agent): its starts get the buttons' ``agent_args``."""
        return self.press_button(key, action)

    def window_press_refusal(self, key: str, action: str) -> dict | None:
        """Refusal for a remote press that would open a window while headless.

        Returns ``{'accepted': False, 'reason': ..., 'button': ...}`` or None.
        """
        return None

    def workspaces(self) -> dict:
        return {'active': '', 'workspaces': [], 'processes_running': False}

    def set_workspace(self, name: str) -> dict:
        raise RemoteControlError('this GUI has no workspaces')

    def args(self) -> list[dict]:
        return []

    def set_args(self, values: dict) -> list[dict]:
        raise RemoteControlError('this GUI has no toolbar arguments')

    def set_args_by_agent(self, values: dict) -> dict:
        """set_args for a remote-control client; names an agent's start sets itself are left alone and listed."""
        return {'args': self.set_args(values), 'ignored_args': {}}

    def tabs(self) -> list[dict]:
        raise NotImplementedError

    def cached_tabs(self) -> list[dict]:
        return self.tabs()

    def tab_text(self, key: str) -> str:
        raise NotImplementedError

    def stop_tab(self, key: str) -> dict:
        raise NotImplementedError

    def reload_configuration(self) -> dict:
        raise NotImplementedError

    def headless(self) -> dict:
        return {'enabled': False, 'skipped_by_auto_launch': [], 'headless_args': {}}

    def features(self) -> dict:
        return {'available': False, 'path': None, 'errors': []}

    def set_features(self, body: dict) -> dict:
        raise RemoteControlError('this GUI has no features')

    def set_preset(self, body: dict) -> dict:
        raise RemoteControlError('this GUI has no presets')

    def set_headless(self, enabled: bool) -> dict:
        raise RemoteControlError('this GUI has no headless mode')

    def recording(self) -> dict:
        return {'active': False, 'paused': False, 'armed': False}

    def recording_action(self, action: str) -> dict:
        raise RemoteControlError('this GUI has no screen recording')

    def stop_owned(self, name: str, entries: list[dict]) -> list[str]:
        raise NotImplementedError

    def active_dialog(self) -> dict | None:
        return None

    def dismiss_dialog(self, button: str) -> dict:
        raise NotImplementedError

    def run_gui_command(self, command: str) -> dict:
        raise NotImplementedError

    def shell_spec(
        self,
        session_id: int,
        label: str,
        *,
        root: bool | None,
        robot: bool | None = None,
    ) -> dict:
        """Return the session spec.

        Keys: ``argv``, ``env``, ``cwd``, ``container_name``, ``tab_key``,
        ``init_command`` and, for a shell that is not a local container,
        ``target``, ``runs_on`` and ``signal_prefix``.
        """
        raise NotImplementedError

    def shell_master_uri(self, session: RemoteShellSession) -> str | None:
        """Return the ROS master a command in ``session`` should run against.

        ``None`` (the default) leaves the shell's own ``ROS_MASTER_URI``.
        """
        return None

    def mirror_shell_output(self, session: RemoteShellSession, text: str) -> None:
        pass

    def shell_session_exited(self, session: RemoteShellSession) -> None:
        pass

    def quit(self) -> None:
        raise NotImplementedError


# ---------------------------------------------------------------------------
# Small parsing helpers
# ---------------------------------------------------------------------------


def _jsonable(value: Any) -> Any:
    if isinstance(value, dict):
        return {str(k): _jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, set)):
        return [_jsonable(v) for v in value]
    if isinstance(value, (str, int, float, bool)) or value is None:
        return value
    return str(value)


def _int_param(value: Any, default: int | None) -> int | None:
    if value is None or value == '':
        return default
    try:
        return int(value)
    except (TypeError, ValueError):
        raise RemoteControlError(f'expected an integer, got {value!r}') from None


def _float_param(value: Any, default: float | None) -> float | None:
    if value is None or value == '':
        return default
    try:
        return float(value)
    except (TypeError, ValueError):
        raise RemoteControlError(f'expected a number, got {value!r}') from None


def _bool_param(value: Any, default: bool | None) -> bool | None:
    if value is None or value == '':
        return default
    if isinstance(value, bool):
        return value
    text = str(value).strip().lower()
    if text in {'1', 'true', 'yes', 'on'}:
        return True
    if text in {'0', 'false', 'no', 'off'}:
        return False
    raise RemoteControlError(f'expected a boolean, got {value!r}')


def _list_param(value: Any) -> list[str]:
    if value is None:
        return []
    if isinstance(value, str):
        return [item.strip() for item in value.split(',') if item.strip()]
    if isinstance(value, (list, tuple, set)):
        return [str(item).strip() for item in value if str(item).strip()]
    raise RemoteControlError(f'expected a list or comma-separated string, got {value!r}')


def remote_control_settings(config: dict | None, overrides: dict | None = None) -> dict:
    """Merge defaults, the config section, and CLI/env overrides."""
    merged = dict(REMOTE_CONTROL_DEFAULTS)
    for source in (config or {}, overrides or {}):
        for key, value in source.items():
            if value is None:
                continue
            merged[str(key)] = value
    merged['enabled'] = bool(_bool_param(merged.get('enabled'), False))
    merged['host'] = str(merged.get('host') or '0.0.0.0')
    port = merged.get('port')
    try:
        merged['port'] = 8765 if port is None or port == '' else int(port)
    except (TypeError, ValueError):
        merged['port'] = 8765
    merged['token'] = str(merged.get('token') or '')
    return merged


__all__ = [
    'API_INDEX',
    'DirectInvoker',
    'EventBus',
    'GuiAdapter',
    'GuiInvoker',
    'GuiTimeout',
    'REMOTE_CONTROL_DEFAULTS',
    'RemoteControlError',
    'RemoteControlServer',
    'RemoteShellSession',
    'build_exec_line',
    'clean_output_line',
    'remote_control_settings',
]
