"""One window for the option rules' start reminders.

Starting several buttons (e.g. during Auto Launch) can raise several
``remind_start`` notices. They are collected in a single non-modal window
instead of one popup each. The window stays a couple of lines: it shows the
first notice and every notice that names the e-stop or a robot motion (those
are never cut); the others are counted ("N more in the log", where every
notice is logged). Every notice keeps its button that copies its clipboard
text, and Close dismisses the window without copying anything (the reminded
process may already be running).
"""

from __future__ import annotations

import re

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QApplication,
    QDialog,
    QDialogButtonBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)


# a notice naming the e-stop or a robot motion is always shown, never counted as "more in the log"
SAFETY_WORDS = re.compile(r'e-?stop|emergency stop|\bmotion|\bmov(e|es|ing)\b', re.IGNORECASE)


def is_safety_notice(notice: str) -> bool:
    """Whether ``notice`` names the e-stop or a robot motion."""
    return bool(SAFETY_WORDS.search(notice))


class StartReminderDialog(QDialog):
    """Non-modal list of start reminders, each with an optional copy button."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle('Start reminders')
        self.setModal(False)
        self.setAttribute(Qt.WA_DeleteOnClose)
        self.setMinimumWidth(520)
        self._items: list[tuple[str, str, str]] = []
        self._copy_buttons: dict[str, QPushButton] = {}
        self._copied: set[str] = set()
        self._more_label: QLabel | None = None
        layout = QVBoxLayout(self)
        self._rows = QVBoxLayout()
        layout.addLayout(self._rows)
        buttons = QDialogButtonBox(QDialogButtonBox.Close)
        buttons.rejected.connect(self.close)
        layout.addWidget(buttons)

    def items(self) -> list[tuple[str, str, str]]:
        """``(button label, notice, clipboard)`` of every reminder added, written out or counted."""
        return list(self._items)

    def copy_button(self, clipboard: str) -> QPushButton | None:
        return self._copy_buttons.get(clipboard)

    def shown(self) -> list[tuple[str, str, str]]:
        """The reminders written out in the window: the first one and every one that names the e-stop or a motion."""
        return [item for index, item in enumerate(self._items) if index == 0 or is_safety_notice(item[1])]

    def more_text(self) -> str:
        """The line that counts the reminders not written out ('' when every one is)."""
        return self._more_label.text() if self._more_label is not None else ''

    def add(self, label: str, notice: str, clipboard: str = '') -> bool:
        """Add a reminder unless the same one is already shown; returns whether it was added."""
        if any(item[1:] == (notice, clipboard) for item in self._items):
            return False
        self._items.append((label, notice, clipboard))
        self._rebuild()
        return True

    def _rebuild(self) -> None:
        _clear_layout(self._rows)
        self._copy_buttons = {}
        self._more_label = None
        shown = self.shown()
        for label, notice, clipboard in shown:
            row = QHBoxLayout()
            text = QLabel(f'<b>{label}</b>: {notice}')
            text.setWordWrap(True)
            text.setTextFormat(Qt.RichText)
            text.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
            row.addWidget(text, 1)
            if clipboard:
                row.addWidget(self._new_copy_button(clipboard), 0, Qt.AlignTop)
            self._rows.addLayout(row)
        hidden = [item for item in self._items if item not in shown]
        if hidden:
            row = QHBoxLayout()
            self._more_label = QLabel(f'{len(hidden)} more in the log.')
            row.addWidget(self._more_label, 1)
            for _label, _notice, clipboard in hidden:
                if clipboard and clipboard not in self._copy_buttons:
                    row.addWidget(self._new_copy_button(clipboard), 0, Qt.AlignTop)
            self._rows.addLayout(row)
        self.adjustSize()

    def _new_copy_button(self, clipboard: str) -> QPushButton:
        verb = 'Copied' if clipboard in self._copied else 'Copy'
        button = QPushButton(f'{verb} "{clipboard}"')
        button.setToolTip(f'Copy {clipboard} to the clipboard')
        button.clicked.connect(lambda _checked=False, value=clipboard: self._copy(value))
        self._copy_buttons[clipboard] = button
        return button

    def _copy(self, value: str) -> None:
        QApplication.clipboard().setText(value)
        self._copied.add(value)
        button = self._copy_buttons.get(value)
        if button is not None:
            button.setText(f'Copied "{value}"')


def _clear_layout(layout) -> None:
    """Remove and delete every widget and sub-layout of ``layout``."""
    while layout.count():
        child = layout.takeAt(0)
        if child.widget() is not None:
            child.widget().deleteLater()
        elif child.layout() is not None:
            _clear_layout(child.layout())
