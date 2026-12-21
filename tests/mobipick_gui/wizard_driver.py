"""Click through the setup wizard by code, the way a user does.

``WizardDriver`` opens the wizard from a real ``MainWindow`` and presses its real buttons with mouse events, so a
test covers the pages, the button states, the pop-ups and the commands the setup runs. A button that is hidden or
greyed out cannot be pressed: the driver fails there, like the user would be stuck there.

``ScriptedDocker`` puts a ``docker`` on PATH that behaves like a machine with some local images and a Docker Hub with
some published ones; an image in neither place ends in the "not found" error of the real Docker.
"""
from __future__ import annotations

import re
import shlex
import stat
import time
from pathlib import Path

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import (
    QAbstractButton,
    QAction,
    QApplication,
    QCheckBox,
    QMessageBox,
    QWizard,
)

from mobipick_gui import popups

_FAKE_DOCKER = r'''#!/bin/bash
state=__STATE__
has() { grep -qxF -- "$2" "$state/$1"; }
add() { has local "$1" || echo "$1" >> "$state/local"; }
log() { echo "$*" >> "$state/calls"; }
available() {
    has local "$1" && return 0
    if has hub "$1"; then add "$1"; return 0; fi
    echo "Error response from daemon: failed to resolve reference \"docker.io/$1\": docker.io/$1: not found" >&2
    return 1
}
step() {  # step NAME: wait while the test holds it, then fail when the test asks for it
    touch "$state/started-$1"
    for _ in $(seq 600); do [ -e "$state/hold-$1" ] || break; sleep 0.05; done
    if [ -e "$state/fail-$1" ]; then echo "scripted $1 failure" >&2; exit 1; fi
}
case "$1 $2" in
    "images "*)
        while IFS= read -r ref; do
            [ -n "$ref" ] && echo "{\"Repository\":\"${ref%:*}\",\"Tag\":\"${ref##*:}\",\"ID\":\"${ref##*:}\"}"
        done < "$state/local"
        exit 0 ;;
    "image inspect") has local "$3"; exit $? ;;
    "network ls") echo 0123456789ab; exit 0 ;;
    "pull "*)
        log "pull $2"; step pull; available "$2" || exit 1
        echo "Status: Downloaded newer image for $2"; exit 0 ;;
    "build "*)
        context="${*: -1}"; tag=""; user=""
        while [ $# -gt 0 ]; do
            [ "$1" = -t ] && tag="$2"
            case "$1" in USER=*) user="${1#USER=}" ;; esac
            shift
        done
        log "build $tag"; step build
        available "$(sed -n 's/^FROM //p' "$context/Dockerfile")" || exit 1
        add "$tag"; echo "$user" > "$state/user-${tag##*:}"; exit 0 ;;
    "compose run")
        log "install $MOBIPICK_IMAGE"; step install; available "$MOBIPICK_IMAGE" || exit 1
        users="$state/user-${MOBIPICK_IMAGE##*:}"
        if [ "$MOBIPICK_CONTAINER_USER" != root ] && [ -e "$users" ] \
                && ! grep -qxF -- "$MOBIPICK_CONTAINER_USER" "$users"; then
            echo "Error response from daemon: unable to find user $MOBIPICK_CONTAINER_USER:" \
                "no matching entries in passwd file" >&2
            exit 1
        fi
        echo "Built and sourced"; exit 0 ;;
esac
log "other $*"
exit 1
'''


class ScriptedDocker:
    """A ``docker`` command with a scripted set of local and published images."""

    def __init__(self, directory: Path, *, hub=(), local=()):
        self.state = Path(directory)
        self.state.mkdir(parents=True, exist_ok=True)
        (self.state / 'hub').write_text(''.join(f'{ref}\n' for ref in hub), encoding='utf-8')
        (self.state / 'local').write_text(''.join(f'{ref}\n' for ref in local), encoding='utf-8')
        (self.state / 'calls').touch()
        self.bin = self.state / 'bin'
        self.bin.mkdir()
        write_executable(self.bin / 'docker', _FAKE_DOCKER.replace('__STATE__', shlex.quote(str(self.state))))

    def hold(self, step: str) -> None:
        """Keep ``pull``, ``build`` or ``install`` running until ``release``."""
        (self.state / f'hold-{step}').touch()

    def release(self, step: str) -> None:
        (self.state / f'hold-{step}').unlink()

    def fail(self, step: str) -> None:
        (self.state / f'fail-{step}').touch()

    def started(self, step: str) -> bool:
        return (self.state / f'started-{step}').exists()

    def local_images(self) -> list[str]:
        return (self.state / 'local').read_text(encoding='utf-8').splitlines()

    def setup_calls(self) -> list[str]:
        """The pulls, builds and installs so far, in order (``pull REF``, ``build TAG``, ``install IMAGE``)."""
        lines = (self.state / 'calls').read_text(encoding='utf-8').splitlines()
        return [line for line in lines if line.split(' ', 1)[0] in {'pull', 'build', 'install'}]


def write_executable(path: Path, text: str) -> None:
    path.write_text(text, encoding='utf-8')
    path.chmod(path.stat().st_mode | stat.S_IXUSR)


def _plain(text: str) -> str:
    return re.sub(r'&(.)', r'\1', text)


class WizardDriver:
    """Drives the setup wizard of ``window`` with mouse clicks.

    ``answers`` maps the title of a pop-up to the text of the button to press in it. Any other pop-up is closed and
    fails the action that opened it, with the pop-up's text.
    """

    def __init__(self, app: QApplication, window, answers: dict[str, str] | None = None):
        self.app = app
        self.window = window
        self.answers = dict(answers or {})
        self.answered: list[str] = []
        self.unexpected: list[str] = []
        self.wizard = None
        self._popup_timer = QTimer()
        self._popup_timer.setInterval(20)
        self._popup_timer.timeout.connect(self._handle_popups)
        self._popup_timer.start()

    # ---- waiting and pop-ups

    def wait_until(self, condition, what: str, timeout: float = 10.0) -> None:
        deadline = time.monotonic() + timeout
        while not condition():
            self._check_popups()
            assert time.monotonic() < deadline, f'timed out waiting until {what}; {self.describe()}'
            self.app.processEvents()
            time.sleep(0.005)
        self._check_popups()

    def _handle_popups(self) -> None:
        # runs inside a pop-up's own event loop, where an exception would abort the process: only record here
        boxes = popups.open_boxes()
        modal = self.app.activeModalWidget()
        if modal is not None and modal is not self.wizard and modal not in boxes:
            boxes.append(modal)
        for box in boxes:
            title = box.windowTitle()
            wanted = self.answers.get(title)
            button = next((b for b in box.findChildren(QAbstractButton) if _plain(b.text()) == wanted), None)
            if button is not None and button.isEnabled():
                self.answered.append(title)
                QTest.mouseClick(button, Qt.LeftButton)
                continue
            text = box.text() if isinstance(box, QMessageBox) else ''
            self.unexpected.append(f'{title}: {text}')
            box.close() if box in popups.open_boxes() else box.reject()

    def _check_popups(self) -> None:
        assert not self.unexpected, f'unexpected pop-up: {self.unexpected}'

    def describe(self) -> str:
        if self.wizard is None:
            return 'no wizard open'
        return f'page {self.title!r}, progress log:\n{self.progress_text()}'

    # ---- what the user sees

    @property
    def title(self) -> str:
        return self.wizard.currentPage().title()

    @property
    def is_open(self) -> bool:
        return self.window._setup_wizard_dialog is not None

    def can_click(self, which) -> bool:
        button = self.wizard.button(which)
        return button.isVisible() and button.isEnabled()

    def progress_text(self) -> str:
        self.wizard.progress_log._flush()
        return self.wizard.progress_log.toPlainText()

    def summary(self) -> str:
        return self.wizard.summary_label.text() + '\n' + self.wizard.summary_edit.toPlainText()

    # ---- what the user does

    def open(self) -> 'WizardDriver':
        """Open the wizard with the Setup Wizard action of the main window's menu."""
        action = next(a for a in self.window.findChildren(QAction) if _plain(a.text()) == 'Setup Wizard')
        action.trigger()
        return self.wait_open()

    def wait_open(self) -> 'WizardDriver':
        """Wait for a wizard the main window opens itself, as it does on a machine without Mobipick images."""
        self.wait_until(lambda: self.is_open, 'the wizard is open')
        self.wizard = self.window._setup_wizard_dialog
        self.wait_until(self.wizard.isVisible, 'the wizard is visible')
        return self

    def click(self, button: QAbstractButton) -> None:
        name = _plain(button.text())
        assert button.isVisible(), f'button {name!r} is not visible; {self.describe()}'
        assert button.isEnabled(), f'button {name!r} is greyed out; {self.describe()}'
        point = button.rect().center()
        if isinstance(button, QCheckBox):
            point.setX(8)   # the box itself: the label may be shorter than the widget
        QTest.mouseClick(button, Qt.LeftButton, Qt.NoModifier, point)
        self.app.processEvents()
        self._check_popups()

    def set_checked(self, checkbox: QCheckBox, checked: bool) -> None:
        if checkbox.isChecked() != checked:
            self.click(checkbox)
        assert checkbox.isChecked() == checked, f'{checkbox.text()!r} did not change'

    def next(self) -> None:
        before = self.wizard.currentId()
        self.click(self.wizard.button(QWizard.NextButton))
        assert self.wizard.currentId() != before, f'Next did not leave the page; {self.describe()}'

    def back(self) -> None:
        before = self.wizard.currentId()
        self.click(self.wizard.button(QWizard.BackButton))
        assert self.wizard.currentId() != before, f'Back did not leave the page; {self.describe()}'

    def go_to(self, page_id: int) -> None:
        """Press Next until ``page_id`` is shown."""
        while self.wizard.currentId() != page_id:
            assert self.wizard.currentId() < page_id, f'page {page_id} is behind; {self.describe()}'
            self.next()

    def skip_step(self) -> None:
        """Press Skip This Step on the current page."""
        button = next(
            b for b in self.wizard.currentPage().findChildren(QAbstractButton) if _plain(b.text()) == 'Skip This Step'
        )
        self.click(button)

    def start_setup(self) -> None:
        """Press Start Setup on the last input page."""
        button = self.wizard.button(QWizard.FinishButton)
        assert _plain(button.text()) == 'Start Setup', f'no Start Setup here; {self.describe()}'
        self.click(button)

    def wait_for_setup(self, timeout: float = 30.0) -> None:
        """Wait until the running setup unlocks Next, then open the summary."""
        self.wait_until(
            lambda: self.wizard.currentId() == self.wizard._progress_page_id and self.can_click(QWizard.NextButton),
            'the setup is done', timeout,
        )
        self.next()
        assert self.wizard.currentId() == self.wizard._summary_page_id

    def finish(self) -> None:
        """Press Finish Setup on the summary page; the wizard closes."""
        button = self.wizard.button(QWizard.FinishButton)
        assert _plain(button.text()) == 'Finish Setup', f'no Finish Setup here; {self.describe()}'
        self.click(button)
        self.wait_until(lambda: not self.is_open, 'the wizard is closed')

    def cancel(self) -> None:
        self.click(self.wizard.button(QWizard.CancelButton))
        self.wait_until(lambda: not self.is_open, 'the wizard is closed')

    def close(self) -> None:
        """Drop the driver at the end of a test."""
        self._popup_timer.stop()
        if self.is_open:
            self.window._setup_wizard_dialog.close()
        self.app.processEvents()
