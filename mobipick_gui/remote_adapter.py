"""Bridge between :class:`RemoteControlServer` and :class:`MainWindow`.

Widget actions run through :class:`~mobipick_gui.remote_control.GuiInvoker`.
Read-only status, button, and tab inventories are snapshots that HTTP worker
threads can read without depending on the Qt event thread.
"""
from __future__ import annotations

import functools
import html
import subprocess
import threading
import uuid
from typing import TYPE_CHECKING

from PyQt5.QtWidgets import QApplication, QDialog, QMessageBox, QPushButton

from .remote_control import (
    GUI_MASTER_VAR,
    Conflict,
    GuiAdapter,
    NotFound,
    RemoteControlError,
    RemoteShellSession,
)
from . import popups
from .headless import headless_window_refusal, remote_press_opens_window
from .version import __version__

if TYPE_CHECKING:  # pragma: no cover
    from .main_window import MainWindow

REMOTE_SHELL_TAB_PREFIX = 'terminal-remote'
REMOTE_SHELL_XHOST_SOURCE = 'remote-shell'


def tab_process_alive(window, key: str) -> bool:
    '''True when the GUI itself tracks a process of the tab (client alive or a container attached)'''
    tab = window.tasks.get(key)
    return tab is not None and (bool(tab.is_running()) or bool(getattr(tab, 'exec_id', None)))


def _running_containers_with_tab(key: str) -> list[str]:
    '''names of the running containers labelled mobipick.tab=<key>; [] when docker cannot be asked'''
    try:
        result = subprocess.run(
            ['docker', 'ps', '--filter', f'label=mobipick.tab={key}', '--format', '{{.Names}}'],
            capture_output=True, text=True, timeout=5.0,
        )
    except (OSError, subprocess.SubprocessError):
        return []
    if result.returncode != 0:
        return []
    return [name for name in result.stdout.split() if name]


def _stop_containers(names: list[str]) -> list[str]:
    '''docker stop each container (10 s grace); returns the names that could not be stopped'''
    failed = []
    for name in names:
        try:
            result = subprocess.run(['docker', 'stop', '-t', '10', name], capture_output=True, text=True, timeout=30.0)
        except (OSError, subprocess.SubprocessError):
            failed.append(name)
            continue
        if result.returncode != 0:
            failed.append(name)
    return failed


def _refreshes_snapshot(method):
    """Publish the state snapshot as soon as ``method`` has changed the GUI.

    The HTTP reads (``GET /buttons``, ``/status``, ``/tabs``) answer from the
    snapshot, which the icon timer otherwise renews only on its next tick: a
    read sent right after the reply of a reload, an argument change or a
    button press could still show the state from before it.  The method runs
    on the GUI thread, so publishing here is safe and costs one walk of the
    widgets.
    """
    @functools.wraps(method)
    def wrapper(self, *args, **kwargs):
        result = method(self, *args, **kwargs)
        self._publish_after_change()
        return result
    wrapper.refreshes_snapshot = True
    return wrapper


class MainWindowRemoteAdapter(GuiAdapter):
    """Expose MainWindow state and actions to the remote-control server."""

    def __init__(self, window: 'MainWindow'):
        self.window = window
        self._snapshot_lock = threading.Lock()
        self._snapshot: dict = {}
        # Lightweight harnesses and shell-only adapters do not necessarily
        # provide widgets. A real MainWindow publishes immediately.
        if hasattr(window, '_button_widgets') and hasattr(window, 'tasks'):
            self.publish_snapshot()

    # -- status --------------------------------------------------------

    def _status_from_gui(self) -> dict:
        window = self.window
        registry = getattr(window, '_workspace_registry', None)
        return {
            'version': __version__,
            'workspace': getattr(registry, 'active', None) if registry else None,
            'image': getattr(window, '_selected_image', None),
            'world': window._current_world() if hasattr(window, '_current_world') else None,
            'remote_master': bool(window._remote_master_enabled()),
            'master_uri': window._current_master_uri(),
            'shell': self.shell_targets(),
            'roscore_running': bool(getattr(window, '_roscore_running_cached', False)),
            'sim_running': bool(getattr(window, '_sim_running_cached', False)),
            'terminal_running': bool(getattr(window, '_terminal_running_cached', False)),
            'auto_launch_running': bool(getattr(window, '_auto_launch_running', False)),
            'auto_launch_active': list(getattr(window, '_auto_launch_active_keys', []) or []),
            'auto_launch_ready': sorted(getattr(window, '_auto_launch_ready_keys', set()) or []),
            'headless': bool(getattr(window, '_headless_mode', False)),
            'exit_in_progress': bool(getattr(window, '_exit_in_progress', False)),
            'buttons': self.buttons(),
            'tabs': self.tabs(),
            'dialog': self.active_dialog(),
        }

    def publish_snapshot(self) -> None:
        """Publish widget-derived state for HTTP threads to read safely."""
        snapshot = self._status_from_gui()
        with self._snapshot_lock:
            self._snapshot = snapshot

    def _publish_after_change(self) -> None:
        # adapters built without a window snapshot (shell-only harnesses) keep none
        if getattr(self, '_snapshot_lock', None) is None:
            return
        window = self.window
        if hasattr(window, '_button_widgets') and hasattr(window, 'tasks'):
            self.publish_snapshot()

    def status(self) -> dict:
        """Return the latest GUI snapshot without accessing Qt objects."""
        with self._snapshot_lock:
            return dict(self._snapshot)

    def cached_buttons(self) -> list[dict]:
        with self._snapshot_lock:
            return [dict(entry) for entry in self._snapshot.get('buttons', [])]

    def cached_tabs(self) -> list[dict]:
        with self._snapshot_lock:
            return [dict(entry) for entry in self._snapshot.get('tabs', [])]

    def shell_targets(self) -> dict:
        """Describe where ``POST /shell`` can open a session, and where by default."""
        window = self.window
        target = window._robot_ssh_target()
        return {
            'default': 'robot' if (
                target and window._robot_shell_by_default()
            ) else 'container',
            'container_service': window._ros_tool_service(),
            'robot_available': bool(target),
            'robot_target': target,
            'hint': (
                'ROS work (rostopic, roslaunch, the workspace) belongs in the '
                'container shell; open a robot shell ({"robot": true}) only to '
                'debug the robot PC itself'
                if target else
                'robot shells need remote ROS master mode'
            ),
        }

    # -- screen recording ------------------------------------------------

    def recording(self) -> dict:
        return self.window.recording_status()

    def recording_action(self, action: str) -> dict:
        window = self.window
        status_before = window.recording_status()
        if action == 'start':
            if status_before.get('active'):
                return {'accepted': False, 'reason': 'recording already active', **window.recording_status()}
            window._log_event('remote client started screen recording')
            window._start_screen_recording()
            status = window.recording_status()
            return {
                'accepted': bool(status.get('active')),
                'reason': None if status.get('active') else 'ffmpeg did not start',
                **status,
            }
        if not status_before.get('active'):
            return {'accepted': False, 'reason': 'no recording active', **status_before}
        if action == 'pause':
            accepted = window.pause_recording()
            reason = None if accepted else 'recording is already paused or stopping'
        elif action == 'resume':
            accepted = window.resume_recording()
            reason = None if accepted else 'recording is not paused'
        elif action == 'stop':
            window._stop_screen_recording(save_logs=True, reason='remote client stopped screen recording')
            accepted = True
            reason = None
        else:
            raise NotFound(f'unknown recording action {action!r}')
        return {'accepted': accepted, 'reason': reason, **window.recording_status()}

    # -- workspace switch ----------------------------------------------

    def workspaces(self) -> dict:
        return self.window.workspaces_status()

    @_refreshes_snapshot
    def set_workspace(self, name: str) -> dict:
        from .config import CONFIG
        from .remote_control import RemoteControlError
        if not (CONFIG.get('remote_control') or {}).get('allow_workspace_switch', False):
            raise RemoteControlError(
                'switching the workspace by remote control is off: set '
                'remote_control.allow_workspace_switch: true in gui_settings.yaml',
                status=403,
            )
        return self.window.switch_workspace_remote(name)

    # -- headless mode ---------------------------------------------------

    def headless(self) -> dict:
        return self.window.headless_status()

    @_refreshes_snapshot
    def set_headless(self, enabled: bool) -> dict:
        if enabled and self.window._remote_master_enabled():
            from .headless import HEADLESS_SIM_ONLY_REASON
            from .remote_control import RemoteControlError
            raise RemoteControlError(HEADLESS_SIM_ONLY_REASON, status=409)
        return self.window.set_headless(enabled)

    # -- buttons -------------------------------------------------------

    def _button_widget(self, key: str) -> QPushButton | None:
        window = self.window
        widget = getattr(window, '_button_widgets', {}).get(key)
        if widget is None:
            widget = getattr(window, f'{key}_button', None)
        return widget if isinstance(widget, QPushButton) else None

    def _button_keys(self) -> list[str]:
        window = self.window
        keys: list[str] = []
        for key in (
            'roscore',
            *getattr(window, '_config_button_order', []),
            'terminal',
            'auto_launch',
        ):
            if key not in keys:
                keys.append(key)
        for key in getattr(window, '_button_widgets', {}):
            if key not in keys:
                keys.append(key)
        return keys

    def _describe_button(self, key: str) -> dict:
        window = self.window
        widget = self._button_widget(key)
        config = window._config_buttons.get(key, {})
        state = window._toggle_states.get(key)
        if state is None and widget is not None:
            state = 'red' if widget.isEnabled() else 'grey'
        return {
            'key': key,
            'label': str(config.get('label') or (widget.text() if widget else key)),
            'text': widget.text() if widget else '',
            'state': state,
            'enabled': bool(widget.isEnabled()) if widget else False,
            'running': state == 'green',
            'busy': state == 'yellow',
            'kind': str(config.get('kind') or 'builtin'),
            'command': config.get('command'),
            'tooltip': (widget.toolTip() if widget else '') or str(config.get('tooltip') or ''),
            'runs_on': 'host' if window._config_runs_on_host(config) else 'container',
            'tab': key if key in window.tasks else None,
            'args': window.button_args(key),
            'full_command': (
                window._command_with_generic_args(str(config.get('command')), config)
                if config.get('command') else None
            ),
            # what a start through the remote control (an agent's) forces on top of full_command
            'agent_args': dict(config.get('agent_args') or {}),
            **window.button_readiness(key),
        }

    def buttons(self) -> list[dict]:
        return [self._describe_button(key) for key in self._button_keys()]

    # -- toolbar arguments ----------------------------------------------

    def args(self) -> list[dict]:
        return self.window.generic_args()

    @_refreshes_snapshot
    def set_args(self, values: dict) -> list[dict]:
        try:
            return self.window.set_generic_args(values)
        except ValueError as exc:
            raise RemoteControlError(str(exc)) from exc

    def _agent_arg_names(self) -> dict[str, list[str]]:
        '''name -> the buttons whose agent_args set it: an agent's start of them sets it itself.'''
        names: dict[str, list[str]] = {}
        for key, config in getattr(self.window, '_config_buttons', {}).items():
            for name in dict(config.get('agent_args') or {}):
                names.setdefault(str(name), []).append(str(key))
        return names

    @_refreshes_snapshot
    def set_args_by_agent(self, values: dict) -> dict:
        '''set_args for a remote-control client: a name an agent's start sets itself (agent_args) never moves its
        dropdown, which stays the user's choice for the user's own starts; it is logged and listed in
        ``ignored_args``.'''
        names = self._agent_arg_names()
        ignored = {str(name): str(value).strip() for name, value in dict(values).items() if str(name) in names}
        rest = {name: value for name, value in dict(values).items() if str(name) not in names}
        if ignored:
            buttons = sorted({key for name in ignored for key in names[name]})
            self.window._log_info(
                f'remote control: {", ".join(f"{n}={v}" for n, v in ignored.items())} ignored: an agent\'s start of '
                f'{", ".join(buttons)} sets it itself, the dropdown stays the user\'s choice')
        try:
            args = self.window.set_generic_args(rest) if rest else self.window.generic_args()
        except ValueError as exc:
            raise RemoteControlError(str(exc)) from exc
        return {'args': args, 'ignored_args': ignored}

    # -- features and presets ---------------------------------------------

    def features(self) -> dict:
        return self.window.feature_status()

    def _require_features(self):
        if not getattr(self.window, '_features', None):
            raise RemoteControlError('this button profile has no features file')
        return self.window._features

    @_refreshes_snapshot
    def set_features(self, body: dict) -> dict:
        """Switch features relative to the current state: {"on": [keys], "off": [keys], "modes": {group: mode},
        "options": {name: value}}. On a remote ROS master careful features and modes stay off: only a tick in the
        Features dialog there switches one on, so an ``allow_careful`` field is ignored and reported."""
        from .features import current_selection
        features = self._require_features()
        selection, _mixed = current_selection(features, self.window._feature_option_values(),
                                              sim=not self.window._remote_master_enabled())
        on, off = set(body.get('on') or ()), set(body.get('off') or ())
        modes = dict(body.get('modes') or {})
        unknown = sorted(key for key in on | off if key not in features.features)
        unknown += sorted(f'{group}: {mode}' for group, mode in modes.items()
                          if mode not in features.modes.get(group, {}))
        if unknown:
            raise RemoteControlError(f'unknown features or modes: {", ".join(unknown)}')
        selection.features_on = (selection.features_on | on) - off
        selection.modes.update(modes)
        report = self.window.apply_feature_selection(
            selection, options=body.get('options') or None, source='remote control',
            keep_names=self._agent_arg_names())
        return self._report_ignored_careful(body, report)

    @_refreshes_snapshot
    def set_preset(self, body: dict) -> dict:
        """{"name": preset} loads a preset; {"save": name, "description": text} saves the current selection as the
        user's preset."""
        self._require_features()
        try:
            if body.get('save'):
                return self.window.save_feature_preset(str(body['save']), str(body.get('description') or ''))
            if not body.get('name'):
                raise RemoteControlError('body must be {"name": "<preset>"} or {"save": "<name>"}')
            report = self.window.load_feature_preset(str(body['name']), source='remote control',
                                                     keep_names=self._agent_arg_names())
            return self._report_ignored_careful(body, report)
        except (OSError, ValueError) as exc:
            raise RemoteControlError(str(exc)) from exc

    def _report_ignored_careful(self, body: dict, report: dict) -> dict:
        if body.get('allow_careful'):
            report['ignored'] = (
                'allow_careful is ignored: a careful feature goes on on the real robot only by a tick in the '
                'Features dialog there'
            )
            self.window._log_info(f'remote control: {report["ignored"]}')
        return report

    def _leftover_process(self, key: str, before: dict) -> str:
        '''why a command button that does not show green still has a process: its tab's client or container is
        alive (a launch that is dying, or one the GUI lost track of); '' when there is none. The click handler
        toggles on the process, not on the colour, so a "start" would stop it (#79, #61).'''
        if before['running'] or key not in getattr(self.window, '_config_buttons', {}):
            return ''
        tab = self.window.tasks.get(key)
        if tab is None:
            return ''
        if tab.is_running():
            return 'its client process is alive'
        if getattr(tab, 'exec_id', None):
            return f'container {tab.container_name or tab.exec_id} is still attached'
        lost = self._lost_containers(key)
        if lost:
            return f'container {", ".join(lost)} still runs (the GUI lost track of it)'
        return ''

    def _lost_containers(self, key: str) -> list[str]:
        '''running containers labelled mobipick.tab=<key> that no tab process or exec id of the GUI tracks (#79)'''
        if key not in getattr(self.window, '_config_buttons', {}):
            return []
        return _running_containers_with_tab(key)

    def window_press_refusal(self, key: str, action: str) -> dict | None:
        '''refusal for a remote press that would open a window while headless, else None'''
        window = self.window
        if action == 'stop' or not getattr(window, '_headless_mode', False):
            return None
        if self._button_widget(key) is None:
            return None  # press_button reports the unknown key
        config = getattr(window, '_config_buttons', {}).get(key, {})
        if not remote_press_opens_window(key, config):
            return None
        before = self._describe_button(key)
        if before['running']:
            return None  # a click stops it; start answers "already running"
        reason = headless_window_refusal(key, before['label'])
        window._log_info(f'remote control: {action} {key} refused: headless, it opens a window')
        return {'accepted': False, 'reason': reason, 'button': before}

    def press_button_by(self, key: str, action: str, client: str) -> dict:
        # a start in this click is an agent's: the button gets its agent_args (main_window._run_config_command)
        previous = getattr(self.window, '_remote_start_client', '')
        self.window._remote_start_client = str(client or 'remote control')
        try:
            return self.press_button(key, action)
        finally:
            self.window._remote_start_client = previous

    @_refreshes_snapshot
    def press_button(self, key: str, action: str = 'click') -> dict:
        widget = self._button_widget(key)
        if widget is None:
            raise NotFound(
                f'unknown button {key!r}; known keys: {", ".join(self._button_keys())}'
            )
        before = self._describe_button(key)
        if before['busy']:
            return {
                'accepted': False,
                'reason': f'button is busy: {before["text"]}',
                'button': before,
            }
        if not before['enabled']:
            return {
                'accepted': False,
                'reason': f'button is disabled: {before["text"]}',
                'button': before,
            }
        leftover = self._leftover_process(key, before)
        if action == 'start' and before['running']:
            return {'accepted': False, 'reason': 'already running', 'button': before}
        if action == 'start' and leftover:
            # the click would toggle this half-alive run off instead of starting it (#79, #61)
            return {
                'accepted': False,
                'reason': f'busy: the previous process of {key} is still running ({leftover}); stop it first',
                'button': before,
            }
        if action == 'stop' and not before['running'] and not leftover:
            return {'accepted': False, 'reason': 'not running', 'button': before}
        if action == 'stop' and not before['running'] and not tab_process_alive(self.window, key):
            # a container the GUI lost: a click would start a new run next to it, so stop it with docker (#79)
            lost = self._lost_containers(key)
            self.window._log_info(f'remote control: stop {key}: docker stop {" ".join(lost)}')
            failed = _stop_containers(lost)
            return {
                'accepted': not failed,
                'action': action,
                'was_running': False,
                'stopped_containers': [name for name in lost if name not in failed],
                'reason': f'docker stop failed for {", ".join(failed)}' if failed else '',
                'button': self._describe_button(key),
            }
        if (
            key == 'auto_launch'
            and action != 'stop'
            and not getattr(self.window, '_auto_launch_running', False)
        ):
            refusal = self.window._auto_launch_start_refusal()
            if refusal:
                self.window._log_info(f'remote control: auto launch not started: {refusal}')
                return {'accepted': False, 'reason': refusal, 'button': before}
        if not before['running']:
            blocked = self.window._start_blocked_reason(key)
            if blocked:
                return {
                    'accepted': False,
                    'reason': f'blocked by option rules: {blocked}',
                    'button': before,
                }
        self.window._log_info(f'remote control: {action} {key}')
        widget.click()
        return {
            'accepted': True,
            'action': action,
            'was_running': bool(before['running']),
            'button': self._describe_button(key),
        }

    # -- tabs ----------------------------------------------------------

    def tabs(self) -> list[dict]:
        window = self.window
        entries = []
        for key, tab in window.tasks.items():
            index = window.tabs.indexOf(tab.output)
            entries.append({
                'key': key,
                'label': window.tabs.tabText(index) if index >= 0 else tab.label,
                'running': bool(tab.is_running()),
                'container': tab.container_name,
                'closable': bool(tab.closable),
            })
        return entries

    @_refreshes_snapshot
    def reload_configuration(self) -> dict:
        """Re-read config and the button profile without restarting the GUI."""
        return self.window.reload_configuration()

    @_refreshes_snapshot
    def stop_tab(self, key: str) -> dict:
        """Stop the process behind tab ``key``; remote shells are handled by the server."""
        window = self.window
        tab = window.tasks.get(key)
        if tab is None:
            raise NotFound(f'unknown tab {key!r}; known tabs: {", ".join(window.tasks)}')
        if self._button_widget(key) is not None and key in window._toggle_states:
            result = self.press_button(key, 'stop')
            return {'tab': key, 'stopped': bool(result.get('accepted')), 'kind': 'button', **result}
        if not tab.is_running():
            return {'tab': key, 'stopped': False, 'reason': 'not running', 'kind': 'process'}
        window._log_info(f'remote control: stop tab {key}')
        if key == window._script_active_tab_key:
            window.set_script_visual('yellow', 'Stopping Script...', False)
        window._stop_custom_tab(tab)
        return {'tab': key, 'stopped': True, 'kind': 'process'}

    def stop_owned(self, name: str, entries: list[dict]) -> list[str]:
        """Stop what remote client ``name`` left running; returns human-readable notes."""
        window = self.window
        notes: list[str] = []
        for entry in entries:
            kind, key = entry.get('kind'), entry.get('key')
            try:
                if kind == 'button':
                    result = self.press_button(str(key), 'stop')
                    if result.get('accepted'):
                        notes.append(f'stopped button {key}')
                elif kind == 'tab':
                    result = self.stop_tab(str(key))
                    if result.get('stopped'):
                        notes.append(f'stopped tab {key}')
                elif kind == 'recording':
                    if window.recording_status().get('active'):
                        window._stop_screen_recording(
                            save_logs=True, reason=f'remote client {name} left; stopping recording'
                        )
                        notes.append('stopped screen recording')
                elif kind == 'shell':
                    server = window.remote_control
                    if server is not None and any(s.id == key for s in server.sessions()):
                        # Runs on the GUI thread: the container teardown
                        # (docker stop/rm) happens in the background so the
                        # window never freezes after a client lapses.
                        server.close_session(key, wait=False)
                        notes.append(f'closed shell {key}')
            except Exception as exc:  # noqa: BLE001 - best effort cleanup
                notes.append(f'could not stop {kind} {key}: {exc}')
        return notes

    def tab_text(self, key: str) -> str:
        tab = self.window.tasks.get(key)
        if tab is None:
            raise NotFound(
                f'unknown tab {key!r}; known tabs: {", ".join(self.window.tasks)}'
            )
        flush = getattr(tab.output, '_flush', None)
        if callable(flush):
            flush()
        return tab.output.toPlainText()

    # -- dialogs -------------------------------------------------------

    @staticmethod
    def _button_texts(dialog) -> list[str]:
        texts = []
        if isinstance(dialog, QMessageBox):
            for button in dialog.buttons():
                texts.append(button.text().replace('&', ''))
        else:
            for button in dialog.findChildren(QPushButton):
                text = button.text().replace('&', '').strip()
                if text:
                    texts.append(text)
        return texts

    @staticmethod
    def _open_dialog():
        """The dialog a remote client answers: the modal one, else the newest non-modal pop-up box."""
        app = QApplication.instance()
        if app is None:
            return None
        dialog = app.activeModalWidget()
        if dialog is not None:
            return dialog
        boxes = [box for box in popups.open_boxes() if box.isVisible()]
        return boxes[-1] if boxes else None

    def active_dialog(self) -> dict | None:
        dialog = self._open_dialog()
        if dialog is None:
            return None
        info = {
            'class': type(dialog).__name__,
            'title': dialog.windowTitle(),
            'buttons': self._button_texts(dialog),
            'modal': dialog is QApplication.instance().activeModalWidget(),
        }
        if isinstance(dialog, QMessageBox):
            info['text'] = dialog.text()
            info['informative_text'] = dialog.informativeText()
        return info

    def dismiss_dialog(self, button: str = 'reject') -> dict:
        dialog = self._open_dialog()
        if dialog is None:
            return {'dismissed': False, 'reason': 'no open dialog'}
        info = self.active_dialog()
        wanted = (button or 'reject').strip()
        lowered = wanted.lower()
        if isinstance(dialog, QMessageBox):
            for candidate in dialog.buttons():
                if candidate.text().replace('&', '').strip().lower() == lowered:
                    candidate.click()
                    return {'dismissed': True, 'button': candidate.text().replace('&', ''), 'dialog': info}
        else:
            for candidate in dialog.findChildren(QPushButton):
                if candidate.text().replace('&', '').strip().lower() == lowered:
                    candidate.click()
                    return {'dismissed': True, 'button': candidate.text().replace('&', ''), 'dialog': info}
        if lowered in {'accept', 'ok', 'yes'} and isinstance(dialog, QDialog):
            dialog.accept()
            return {'dismissed': True, 'button': 'accept', 'dialog': info}
        if lowered in {'reject', 'cancel', 'close', 'no'} and isinstance(dialog, QDialog):
            dialog.reject()
            return {'dismissed': True, 'button': 'reject', 'dialog': info}
        raise RemoteControlError(
            f'no button named {wanted!r} on the active dialog',
            dialog=info,
        )

    # -- custom command box -------------------------------------------

    def run_gui_command(self, command: str) -> dict:
        window = self.window
        command_input = getattr(window, 'command_input', None)
        if command_input is None:
            raise RemoteControlError('the GUI command box is not available')
        command_input.setText(command)
        window._log_info(f'remote control: custom command {command}')
        window.run_custom_command()
        key = window._current_tab_key()
        return {'accepted': True, 'tab': key}

    # -- remote shells -------------------------------------------------

    def robot_shell_spec(self, session_id: int, label: str) -> dict:
        """Return the spec of a shell that ssh's onto the robot itself.

        This is the shell for debugging the robot PC - its own nodes, drivers,
        logs, disks, services - which a container cannot see. ROS work stays in
        the container shell, which carries the workspace chain and talks to the
        same master over the network. The ssh key is expected to be in place
        (``BatchMode=yes``: no password prompt, a clear error instead).
        """
        window = self.window
        target = window._robot_ssh_target()
        if not target:
            raise RemoteControlError(
                'no robot to open a shell on: remote ROS master mode is off, '
                'or its ROS_MASTER_URI names no host. Enable it, or ask for a '
                'container shell with {"robot": false}.'
            )
        options = window._robot_ssh_options()
        tab_key = f'{REMOTE_SHELL_TAB_PREFIX}{session_id}'
        argv = ['ssh', *options, target, 'bash', '--noprofile', '--norc']
        master = window._current_master_uri()
        tab = window._ensure_tab(tab_key, label, closable=True)
        tab.container_name = None
        tab.exec_id = None
        window._append_gui_html(
            tab_key,
            f'<i>Remote shell {session_id} starting on the robot '
            f'{html.escape(target)}: {html.escape(" ".join(argv))}</i>',
        )
        window._focus_tab(tab_key)
        window._log_info(
            f'remote control: opening shell {session_id} on {target} over ssh'
        )
        return {
            'argv': argv,
            # ssh inherits the GUI environment (ssh agent, known hosts)
            'env': None,
            'cwd': None,
            'container_name': None,
            'tab_key': tab_key,
            'target': target,
            'runs_on': 'robot',
            # signals go to the command on the robot, not to the local ssh
            'signal_prefix': ['ssh', *options, target],
            'signal_quote': True,
            'init_command': (
                '[ -r /etc/profile ] && . /etc/profile >/dev/null 2>&1; '
                '[ -r "$HOME/.bashrc" ] && . "$HOME/.bashrc" >/dev/null 2>&1; '
                'if [ -z "${ROS_DISTRO:-}" ]; then '
                'for s in /opt/ros/*/setup.bash; do [ -r "$s" ] && '
                '. "$s" >/dev/null 2>&1 && break; done; fi; '
                f'export ROS_MASTER_URI="${{ROS_MASTER_URI:-{master}}}"; '
                'echo "remote shell host: $(whoami)@$(hostname) '
                '(ROS_DISTRO=${ROS_DISTRO:-unset})"; '
                'echo "remote shell ROS_MASTER_URI=${ROS_MASTER_URI:-unset} '
                'ROS_IP=${ROS_IP:-unset}"'
            ),
        }

    def shell_spec(
        self,
        session_id: int,
        label: str,
        *,
        root: bool | None,
        robot: bool | None = None,
    ) -> dict:
        from .main_window import CONTAINER_SCRIPTS_DIR

        window = self.window
        if window._exit_in_progress:
            raise Conflict('the GUI is shutting down')
        if robot is None:
            # the container is the default: ROS work belongs there, and only
            # debugging of the robot PC itself asks for a shell on the robot
            robot = (
                window._remote_master_enabled()
                and window._robot_shell_by_default()
            )
        if robot:
            return self.robot_shell_spec(session_id, label)
        exec_id = uuid.uuid4().hex
        container_name = f'mobipick-remote-shell-{exec_id[:10]}'
        tab_key = f'{REMOTE_SHELL_TAB_PREFIX}{session_id}'
        run_as_root = window._terminal_run_as_root_requested() if root is None else bool(root)
        env_overrides: dict[str, str] = {}
        if run_as_root:
            env_overrides = {
                'MOBIPICK_UID': '0',
                'MOBIPICK_GID': '0',
                'MOBIPICK_HOST_USER': 'root',
                'MOBIPICK_HOST_GROUP': 'root',
                'MOBIPICK_HOST_HOME': '/root',
                'MOBIPICK_CONTAINER_USER': 'root',
            }
        window._grant_x(REMOTE_SHELL_XHOST_SOURCE, log_key='log')
        argv = [
            'docker', 'compose', 'run', '--rm', '-T', '--name', container_name,
            '--label', f'mobipick.exec={exec_id}',
            '--label', 'mobipick.role=remote-shell',
            '--label', f'mobipick.tab={tab_key}',
            '--user', 'root',
            *window._compose_env_args(env_overrides, container_name=container_name),
            window._ros_tool_service(),
            'python3',
            f'{CONTAINER_SCRIPTS_DIR}/enter_host_shell.py',
            'bash', '--noprofile', '--norc',
        ]
        env = window._prepare_run_env({})['env']
        env.update(env_overrides)
        tab = window._ensure_tab(tab_key, label, closable=True)
        tab.container_name = container_name
        tab.exec_id = exec_id
        window._append_gui_html(
            tab_key,
            f'<i>Remote shell {session_id} starting in container '
            f'{html.escape(container_name)}: {html.escape(" ".join(argv))}</i>',
        )
        notice = self._no_roscore_notice(session_id)
        if notice:
            window._append_gui_html(tab_key, f'<i>{html.escape(notice)}</i>')
        window._focus_tab(tab_key)
        window._log_info(f'remote control: opening shell {session_id} ({container_name})')
        return {
            'argv': argv,
            'ensure_docker_network': 'mobipick',
            'env': env,
            'cwd': str(window._project_root),
            'container_name': container_name,
            'tab_key': tab_key,
            'target': container_name,
            'runs_on': 'container',
            'notice': notice,
            'init_command': (
                f'source {CONTAINER_SCRIPTS_DIR}/terminal.bashrc; '
                # the master the GUI started this shell with; a later
                # ROS_MASTER_URI that differs from it was exported by the
                # user and is not moved to the GUI's master (shell_master_uri)
                f'{GUI_MASTER_VAR}="${{ROS_MASTER_URI:-}}"; '
                'echo "remote shell workspace: ${MOBIPICK_WORKSPACE_NAME:-Docker image default}'
                ' (ROS_WORKSPACE=${ROS_WORKSPACE:-unset})"; '
                'echo "remote shell workspace chain: ${MOBIPICK_WORKSPACE_DEVEL_PATHS:-none}"; '
                'echo "remote shell ROS_MASTER_URI=${ROS_MASTER_URI:-unset} ROS_IP=${ROS_IP:-unset}"'
            ),
        }

    def _no_roscore_notice(self, session_id: int) -> str:
        """Return a warning when a local container shell opens without roscore.

        Such a shell starts with the fallback master; commands sent through
        ``/shell/<id>/exec`` follow the GUI's master once roscore runs.
        """
        window = self.window
        if window._remote_master_enabled():
            return ''
        master = window._current_master_uri()
        container = getattr(window, '_roscore_container_name', 'mobipick-roscore')
        running_master = f'http://{container}:11311'
        if master == running_master:
            return ''
        return (
            f'Remote shell {session_id}: no roscore is running right now, so '
            f'this shell starts with ROS_MASTER_URI={master}. Commands sent '
            f'through /shell/{session_id}/exec switch to {running_master} '
            'once roscore runs, unless you export ROS_MASTER_URI yourself.'
        )

    def shell_master_uri(self, session: RemoteShellSession) -> str | None:
        """Return the GUI's current master for a local container shell.

        A shell on the robot and every shell in remote ROS master mode keep
        their own ``ROS_MASTER_URI`` (``None``).
        """
        window = self.window
        if session.runs_on != 'container' or window._remote_master_enabled():
            return None
        return window._current_master_uri() or None

    def mirror_shell_output(self, session: RemoteShellSession, text: str) -> None:
        window = self.window
        if window._exit_in_progress or not session.tab_key:
            return
        tab = window._ensure_tab(session.tab_key, session.name, closable=True)
        data = window._filter_terminal_escapes(text)
        data = window._collapse_carriage_returns(data)
        window._prepare_tab_for_origin(session.tab_key, 'container')
        tab._enqueue_output_lines(data)

    def shell_session_exited(self, session: RemoteShellSession) -> None:
        window = self.window
        if window._exit_in_progress:
            return
        if session.tab_key and session.tab_key in window.tasks:
            window._append_gui_html(
                session.tab_key,
                f'<i>Remote shell {session.id} closed (exit code {session._exit_code}).</i>',
            )
            tab = window.tasks[session.tab_key]
            tab.container_name = None
            tab.exec_id = None
        server = window.remote_control
        if server is None or not server.sessions():
            window._revoke_x(REMOTE_SHELL_XHOST_SOURCE, log_key='log')

    # -- quit ----------------------------------------------------------

    def quit(self) -> None:
        self.window.close()


__all__ = ['MainWindowRemoteAdapter', 'REMOTE_SHELL_TAB_PREFIX']
