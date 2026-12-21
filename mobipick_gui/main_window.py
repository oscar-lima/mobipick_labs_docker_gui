from __future__ import annotations

import copy
import getpass
import html
import json
import math
import os
import pwd
import re
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import time
import uuid
from collections import deque
from datetime import datetime
from fnmatch import fnmatchcase
from ipaddress import ip_address
from pathlib import Path
from typing import Callable, Match, Optional
from urllib.parse import urlsplit

import yaml
from PyQt5.QtCore import (
    QEvent,
    QIODevice,
    QObject,
    QPoint,
    QProcess,
    QProcessEnvironment,
    QThread,
    QTimer,
    Qt,
)
from PyQt5.QtGui import (
    QColor,
    QGuiApplication,
    QIcon,
    QKeySequence,
    QPainter,
    QPixmap,
    QStandardItemModel,
    QTextCursor,
    QTextDocument,
)
from PyQt5.QtWidgets import (
    QAction,
    QAbstractItemView,
    QApplication,
    QCheckBox,
    QComboBox,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QInputDialog,
    QLabel,
    QLayout,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QMainWindow,
    QMenu,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSpinBox,
    QTabBar,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QTextEdit,
    QToolTip,
    QVBoxLayout,
    QWidget,
)

from .start_reminders import StartReminderDialog
from .launch_arguments_dialog import LaunchArgumentsDialog
from . import features as feature_sets
from .features_dialog import FeaturesDialog

from .ansi import CSI_SEQ_RE, OSC_SEQ_RE, ansi_to_html
from .async_tasks import AsyncTaskRunner
from .bug_report import BugReportDialog
from .config import (
    normalize_arg_scope,
    normalize_name_list,
    profile_arg_scope,
    saved_option_value,
    BUTTON_CONFIG_FILE,
    CONFIG,
    DEFAULT_BUTTON_COMMANDS,
    DEFAULT_ADVANCED_ARG_NAMES,
    DEFAULT_YAML_PATH,
    FEATURE_PRESET_DIR,
    GENERIC_BUTTON_ARG_SLOTS,
    PROJECT_ROOT,
    SCRIPT_CLEAN,
    USER_DATA_DIR,
    USER_CONFIG_FILE,
    WINDOW_LAYOUT_FILE,
    default_log_dir,
    load_docker_cp_config,
    load_docker_cp_user_config,
    load_button_layout,
    load_launch_sequence_plan,
    read_launch_sequence_file,
    reload_config,
    save_button_layout,
    save_docker_cp_config,
    save_launch_sequence_plan,
    save_user_config_update,
    user_configuration_paths,
    user_state_reset_command,
    user_state_reset_paths,
    writable_button_config_path,
    writable_docker_cp_config_path,
    writable_launch_sequence_path,
    writable_workspace_button_config_path,
    writable_workspace_docker_cp_config_path,
)
from .documentation_dialog import DocumentationDialog
from .desktop_launcher import (
    APPLICATION_DESKTOP_ID,
    APPLICATION_ICON,
    RQT_DESKTOP_ID,
    desktop_entry_for_command,
    install_desktop_launcher,
    tool_window_environment,
)
from .display_runtime import (
    DisplayRuntime,
    blocked_desktop_notification_environment,
    container_hostname_environment,
    detect_display_runtime,
    graphics_device_group_environment,
    ogre_glx_environment,
)
from .external_links import open_external_url
from .host_timezone import host_timezone_environment
from .flow_layout import FlowLayout
from .log_files import LogFileManager
from .headless import (
    HEADLESS_SIM_ONLY_REASON,
    button_opens_window,
    headless_launch_entries,
    normalize_headless_args,
)
from .option_groups import OptionGroups, load_option_groups
from .option_rules import REMOTE_MASTER_LABEL, load_option_rules, unavailable_text
from .settings_transfer import export_settings, import_settings

CONTAINER_SCRIPTS_DIR = str(
    CONFIG.get('process', {}).get('container_scripts_dir', '/scripts_430ofkjl04fsw')
)
from .process_tab import REQUIRED_NODE_DIED_COLOR, ProcessTab
from .remote_adapter import REMOTE_SHELL_TAB_PREFIX, MainWindowRemoteAdapter
from .remote_control import (
    GuiInvoker,
    RemoteControlServer,
    remote_control_settings,
)
from .robot_progress_bar_animation import RobotProgressAnimation
from .setup_wizard import HostDependency, ImageSetupWizard, SetupWizardSelection
from .version import get_version
from .window_utils import (
    MaximizableDialog as QDialog,
    PersistentWindowStateMixin,
    configure_maximizable_window,
    maximize_after_window_is_exposed,
    restore_window_geometry,
    saved_window_state,
)
from .window_control import (
    gnome_extension_files_installed,
    gnome_extension_install_command,
    gnome_extension_state,
    gnome_shell_major_version,
    GNOME_EXTENSION_UUID,
    GnomeAppGlow,
    find_own_window,
    session_type as desktop_session_type,
)
from .window_layout import WindowLayoutManager
from .workspace_dialog import WorkspaceManagerDialog
from .workspaces import RosWorkspace, WorkspaceRegistry
from . import popups

_SIGINT_TRIGGERED = False
ABOUT_MAINTAINER_NAME = 'Oscar Lima'
ABOUT_MAINTAINER_EMAIL = 'oscar.lima@dfki.de'


def _emit_remote_event(window, name: str, /, **data) -> None:
    """Record a remote-control event when ``window`` runs the API server.

    Uses ``getattr`` so lightweight test harnesses that bind MainWindow
    methods onto plain objects keep working.
    """
    server = getattr(window, 'remote_control', None)
    if server is None:
        return
    try:
        server.emit(name, **data)
    except Exception:
        pass


def trigger_sigint():
    """Signal the GUI to start its shutdown sequence."""
    global _SIGINT_TRIGGERED
    _SIGINT_TRIGGERED = True


def _text_width(font_metrics, text: str) -> int:
    """Return the display width for text across supported PyQt5 versions."""
    if hasattr(font_metrics, 'horizontalAdvance'):
        return font_metrics.horizontalAdvance(text)
    return font_metrics.width(text)


def dependency_launch_schedule(
    processes: list[dict],
    already_running: set[str] | None = None,
) -> dict[str, tuple[float, float, bool]]:
    """Return button -> (launch time, ready time, was already running)."""
    by_key = {
        str(entry.get('button')): entry
        for entry in processes
        if isinstance(entry, dict) and entry.get('button')
    }
    running = set(already_running or set())
    schedule: dict[str, tuple[float, float, bool]] = {}
    visiting: set[str] = set()

    def _visit(key: str) -> tuple[float, float, bool]:
        if key in schedule:
            return schedule[key]
        if key in visiting:
            raise ValueError('Auto-launch dependencies contain a cycle')
        visiting.add(key)
        entry = by_key[key]
        duration = max(0.0, float(entry.get('duration_seconds', 0) or 0))
        if key in running:
            result = (0.0, 0.0, True)
        else:
            dependency = str(entry.get('depends_on') or '').strip()
            launch_at = 0.0
            if dependency and dependency in by_key:
                dependency_launch, dependency_ready, dependency_running = (
                    _visit(dependency)
                )
                if not dependency_running:
                    if entry.get('dependency_type') == 'soft':
                        percentage = min(
                            100.0,
                            max(
                                0.0,
                                float(entry.get('ready_percentage', 30) or 0),
                            ),
                        )
                        dependency_duration = max(
                            0.0,
                            float(
                                by_key[dependency].get('duration_seconds', 0)
                                or 0
                            ),
                        )
                        launch_at = (
                            dependency_launch
                            + dependency_duration * percentage / 100.0
                        )
                    else:
                        launch_at = dependency_ready
            result = (launch_at, launch_at + duration, False)
        visiting.remove(key)
        schedule[key] = result
        return result

    for process_key in by_key:
        _visit(process_key)
    return schedule


def _configure_expanding_toolbar_button(button: QPushButton) -> None:
    """Let toolbar buttons grow with the window while keeping text readable."""
    button.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)


def _labeled_control(label_text: str, control: QWidget) -> tuple:
    """Group a label with its control so a wrapping row keeps them together."""
    container = QWidget()
    row = QHBoxLayout(container)
    row.setContentsMargins(0, 0, 0, 0)
    label = QLabel(label_text)
    row.addWidget(label)
    row.addWidget(control)
    container.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
    return container, label


def _mark_invalid_combo_items(
    combo: QComboBox,
    invalid: dict[str, str],
    remedies: dict[str, str] | None = None,
) -> None:
    """Disable the options in ``invalid`` and say in a tooltip why and what gets them back (``remedies``: reason ->
    remedy)."""
    model = combo.model()
    if not isinstance(model, QStandardItemModel):
        return
    for index in range(combo.count()):
        item = model.item(index)
        if item is None:
            continue
        reason = invalid.get(combo.itemText(index).strip())
        item.setEnabled(reason is None)
        description = str(item.data(Qt.UserRole + 1) or '')
        tooltip = '\n'.join(filter(None, (
            description, unavailable_text(reason, (remedies or {}).get(reason, '')) if reason else '',
        )))
        item.setToolTip(tooltip)


def _mark_disabled_combo(combo: QComboBox, reason: str | None, remedy: str = '') -> None:
    """Grey out the whole ``combo`` while a rule disables it, with ``reason`` in its note line and, in its tooltip,
    the reason and what gets it back (``remedy``)."""
    combo.setEnabled(reason is None)
    if combo.property('rule_description') is None:   # e.g. the world dropdown: its own tooltip is the description
        combo.setProperty('rule_description', combo.toolTip())
    description = str(combo.property('rule_description') or '')
    combo.setToolTip('\n'.join(filter(None, (description, unavailable_text(reason or '', remedy) if reason else ''))))
    note = getattr(combo, 'rule_note', None)
    if note is not None:
        note.setText(reason or '')
        note.setVisible(reason is not None)


# button texts of a yellow toggle whose process is going down (not starting)
STOPPING_TEXT_PREFIXES = ('stopping', 'shutting', 'closing')
ADVANCED_COLUMN_WIDTH = 560   # px per option column of the Advanced Launch Options dialog (#264)
# tabs of the Advanced Launch Options dialog in their order: (argument scope, tab title)
ADVANCED_SCOPE_TABS = (('real', 'Real robot'), ('sim', 'Sim only'), ('shared', 'Shared'))
# why a launch argument is greyed out and left off every command: a sim-only one on a remote ROS master (the real
# robot), a real-robot-only one without it (the simulation)
SIM_ONLY_OFF_REASON = 'Sim only: not launched on the real robot (the launch default applies)'
REAL_ONLY_OFF_REASON = 'Real robot only: not passed to any launch in the simulation'
SCOPE_OFF_REASONS = {'sim': SIM_ONLY_OFF_REASON, 'real': REAL_ONLY_OFF_REASON}
# what gets an argument back that its scope greys out (the tooltip's second line)
SCOPE_OFF_REMEDIES = {
    'sim': f'switch off "{REMOTE_MASTER_LABEL}" (the simulation)',
    'real': f'switch on "{REMOTE_MASTER_LABEL}" (the real robot)',
}
SCOPE_OFF_TAB_SUFFIX = {'sim': 'off on the real robot', 'real': 'off in the simulation'}
ADVANCED_EMPTY_TAB_TEXT = {
    'real': 'No real-robot-only option in this profile.',
    'sim': 'No sim-only option in this profile.',
    'shared': 'No shared option in this profile.',
}


def advanced_option_columns(count: int) -> int:
    """Columns of the Advanced Launch Options dialog: one for a few options, two up to 16, three above (#264)."""
    if count <= 4:
        return 1
    return 2 if count <= 16 else 3


def _configure_shrinkable_combo(
    combo: QComboBox,
    *,
    minimum_chars: int = 12,
) -> None:
    """Keep a long entry from pinning the window to a huge minimum width.

    Docker image references, workspace paths, and script names are far wider
    than a laptop panel.  The combo still expands into the space its row has
    to spare, but it no longer refuses to shrink below its longest entry.
    """
    combo.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
    combo.setMinimumContentsLength(minimum_chars)
    combo.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)


def _about_details_html() -> str:
    """Return the rich text used in the About dialog."""
    maintainer_name = html.escape(ABOUT_MAINTAINER_NAME)
    maintainer_email = html.escape(ABOUT_MAINTAINER_EMAIL)
    return (
        '<h2>Mobipick Labs Docker GUI</h2>'
        f'<p>Version: {html.escape(get_version())}</p>'
        '<p>Maintainer:<br>'
        f'{maintainer_name}<br>'
        f'<a href="mailto:{maintainer_email}">'
        f'{maintainer_email}</a></p>'
        '<p>GUI source code:<br>'
        '<a href="https://github.com/oscar-lima/mobipick_labs_docker_gui">'
        'https://github.com/oscar-lima/mobipick_labs_docker_gui</a></p>'
        '<p>Mobipick Labs:<br>'
        '<a href="https://github.com/DFKI-NI/mobipick_labs">'
        'https://github.com/DFKI-NI/mobipick_labs</a></p>'
    )


class ButtonProfileTable(QTableWidget):
    """Toolbar button editor table with priority-based column sizing."""

    FIELD_ORDER = [
        'key',
        'label',
        'command',
        'stop_command',
        'service',
        'host',
        'tooltip',
    ]
    MIN_WIDTHS = {
        'key': 96,
        'label': 132,
        'command': 280,
        'stop_command': 240,
        'service': 112,
        'host': 64,
        'tooltip': 72,
    }
    MAX_DESIRED_WIDTHS = {
        'key': 220,
        'label': 280,
        'command': 760,
        'stop_command': 640,
        'service': 180,
        'host': 80,
        'tooltip': 240,
    }
    EXPAND_WEIGHTS = {
        'key': 1,
        'label': 2,
        'command': 7,
        'stop_command': 6,
        'service': 1,
        'host': 0,
        'tooltip': 0,
    }

    def __init__(
        self,
        columns: list[tuple[str, str]],
        parent: QWidget | None = None,
    ):
        super().__init__(0, len(columns), parent)
        self._column_fields = [field for field, _label in columns]
        self.setHorizontalHeaderLabels([label for _field, label in columns])
        self.setHorizontalScrollMode(QAbstractItemView.ScrollPerPixel)
        header = self.horizontalHeader()
        header.setStretchLastSection(False)
        header.setSectionResizeMode(QHeaderView.Fixed)
        header.setMinimumSectionSize(48)

    def resizeEvent(self, event):  # noqa: N802 - Qt API
        super().resizeEvent(event)
        self.apply_column_widths()

    def apply_column_widths(self) -> None:
        if self.columnCount() <= 0:
            return
        widths = self._responsive_column_widths()
        for column, width in enumerate(widths):
            self.setColumnWidth(column, width)

    def _responsive_column_widths(self) -> list[int]:
        desired = self._desired_column_widths()
        minimum = [
            min(desired[index], self.MIN_WIDTHS.get(field, 90))
            for index, field in enumerate(self._column_fields)
        ]
        available = max(self.viewport().width(), sum(minimum))
        widths = list(minimum)
        remaining = available - sum(widths)

        for field in self.FIELD_ORDER:
            if remaining <= 0:
                break
            if field not in self._column_fields:
                continue
            index = self._column_fields.index(field)
            growth = max(0, desired[index] - widths[index])
            add = min(growth, remaining)
            widths[index] += add
            remaining -= add

        if remaining > 0:
            weighted_fields = [
                field
                for field in self.FIELD_ORDER
                if field in self._column_fields
                and self.EXPAND_WEIGHTS.get(field, 0) > 0
            ]
            total_weight = sum(
                self.EXPAND_WEIGHTS[field]
                for field in weighted_fields
            )
            for field in weighted_fields:
                index = self._column_fields.index(field)
                add = remaining * self.EXPAND_WEIGHTS[field] // total_weight
                widths[index] += add
            used = sum(widths)
            if used < available:
                widths[self._column_fields.index('command')] += available - used
        return widths

    def _desired_column_widths(self) -> list[int]:
        metrics = self.fontMetrics()
        widths: list[int] = []
        for column, field in enumerate(self._column_fields):
            header = self.horizontalHeaderItem(column)
            header_text = header.text() if header else field
            content_width = _text_width(metrics, header_text)
            for row in range(self.rowCount()):
                item = self.item(row, column)
                if item:
                    content_width = max(
                        content_width,
                        _text_width(metrics, item.text()),
                    )
            desired = content_width + 32
            widths.append(
                min(
                    max(desired, self.MIN_WIDTHS.get(field, 90)),
                    self.MAX_DESIRED_WIDTHS.get(field, 360),
                )
            )
        return widths


class ImageBlacklistDialog(QDialog):
    """Edit Docker image ignore patterns with a live result preview."""

    def __init__(
        self,
        patterns: list[str],
        discovery_filters: list[str],
        image_refs: list[str],
        matcher: Callable[[str, str], bool],
        parent: QWidget | None = None,
    ):
        super().__init__(parent)
        self._matcher = matcher
        self._image_refs = list(dict.fromkeys(ref for ref in image_refs if ref))

        self.setWindowTitle('Docker Image Filters')
        self.resize(1040, 640)

        layout = QVBoxLayout(self)
        intro = QLabel(
            'Discovery filters choose which local images are offered by the '
            'GUI. Ignore patterns then remove unwanted matches.'
        )
        intro.setWordWrap(True)
        layout.addWidget(intro)

        body = QHBoxLayout()
        layout.addLayout(body, 1)

        editor_column = QVBoxLayout()
        body.addLayout(editor_column, 1)

        editor_column.addWidget(QLabel('Discovery filters'))
        self.discovery_filter_editor = QTextEdit()
        self.discovery_filter_editor.setAcceptRichText(False)
        self.discovery_filter_editor.setPlainText('\n'.join(discovery_filters))
        self.discovery_filter_editor.setPlaceholderText(
            'mobipick\nx_mobipick_labs'
        )
        self.discovery_filter_editor.setMinimumWidth(320)
        self.discovery_filter_editor.setMaximumHeight(140)
        self.discovery_filter_editor.setSizePolicy(
            QSizePolicy.Expanding,
            QSizePolicy.Fixed,
        )
        editor_column.addWidget(self.discovery_filter_editor)

        filter_actions = QHBoxLayout()
        add_filter = QPushButton('Add Repository Filter')
        add_filter.clicked.connect(self._add_selected_repository_filter)
        filter_actions.addWidget(add_filter)
        filter_actions.addStretch(1)
        editor_column.addLayout(filter_actions)

        editor_column.addWidget(QLabel('Ignored refs and patterns'))
        self.pattern_editor = QTextEdit()
        self.pattern_editor.setAcceptRichText(False)
        self.pattern_editor.setPlainText('\n'.join(patterns))
        self.pattern_editor.setPlaceholderText('*n8n*\nrepo/image:tag')
        self.pattern_editor.setMinimumWidth(320)
        self.pattern_editor.setSizePolicy(
            QSizePolicy.Expanding,
            QSizePolicy.Expanding,
        )
        editor_column.addWidget(self.pattern_editor, 1)

        image_row = QHBoxLayout()
        self.image_combo = QComboBox()
        self.image_combo.setMinimumWidth(280)
        self.image_combo.setSizePolicy(
            QSizePolicy.Expanding,
            QSizePolicy.Fixed,
        )
        if self._image_refs:
            self.image_combo.addItems(self._image_refs)
        else:
            self.image_combo.addItem('No matching local Docker images found')
            self.image_combo.setEnabled(False)
        image_row.addWidget(self.image_combo, 1)

        add_exact = QPushButton('Add Image')
        add_exact.clicked.connect(self._add_selected_image)
        image_row.addWidget(add_exact)
        editor_column.addLayout(image_row)

        add_repo = QPushButton('Add Repository Pattern')
        add_repo.clicked.connect(self._add_selected_repository_pattern)
        editor_column.addWidget(add_repo)

        preview_column = QVBoxLayout()
        body.addLayout(preview_column, 2)

        self.summary_label = QLabel()
        self.summary_label.setWordWrap(True)
        preview_column.addWidget(self.summary_label)

        self.preview_table = QTableWidget(0, 4)
        self.preview_table.setHorizontalHeaderLabels(
            ['Result', 'Image', 'Discovery filter', 'Ignore pattern']
        )
        self.preview_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.preview_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.preview_table.verticalHeader().setVisible(False)
        header = self.preview_table.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(1, QHeaderView.Stretch)
        header.setSectionResizeMode(2, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(3, QHeaderView.ResizeToContents)
        preview_column.addWidget(self.preview_table, 1)

        buttons = QDialogButtonBox(
            QDialogButtonBox.Ok | QDialogButtonBox.Cancel
        )
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

        self.pattern_editor.textChanged.connect(self._refresh_preview)
        self.discovery_filter_editor.textChanged.connect(self._refresh_preview)
        self._refresh_preview()

    def patterns(self) -> list[str]:
        return self._normalize_patterns(self.pattern_editor.toPlainText())

    def discovery_filters(self) -> list[str]:
        return self._normalize_patterns(
            self.discovery_filter_editor.toPlainText()
        )

    @staticmethod
    def _normalize_patterns(text: str) -> list[str]:
        patterns: list[str] = []
        for item in re.split(r'[\n,]+', text or ''):
            pattern = item.strip()
            if pattern and pattern not in patterns:
                patterns.append(pattern)
        return patterns

    def _selected_image_ref(self) -> str:
        if not self.image_combo.isEnabled():
            return ''
        return str(self.image_combo.currentText() or '').strip()

    def _add_selected_image(self) -> None:
        self._append_pattern(self._selected_image_ref())

    def _add_selected_repository_pattern(self) -> None:
        self._append_pattern(self._repository_pattern_for_selected_image())

    def _add_selected_repository_filter(self) -> None:
        self._append_discovery_filter(
            self._repository_filter_for_selected_image()
        )

    def _repository_pattern_for_selected_image(self) -> str:
        image_ref = self._selected_image_ref()
        if not image_ref:
            return ''
        repository = self._repository_for_image_ref(image_ref)
        return f'{repository}:*' if repository else ''

    def _repository_filter_for_selected_image(self) -> str:
        return self._repository_for_image_ref(self._selected_image_ref())

    @staticmethod
    def _repository_for_image_ref(image_ref: str) -> str:
        last_slash = image_ref.rfind('/')
        last_colon = image_ref.rfind(':')
        return (
            image_ref[:last_colon]
            if last_colon > last_slash
            else image_ref
        )

    def _append_pattern(self, pattern: str) -> None:
        pattern = str(pattern or '').strip()
        if not pattern:
            return
        patterns = self.patterns()
        if pattern not in patterns:
            patterns.append(pattern)
        self.pattern_editor.setPlainText('\n'.join(patterns))
        cursor = self.pattern_editor.textCursor()
        cursor.movePosition(QTextCursor.End)
        self.pattern_editor.setTextCursor(cursor)

    def _append_discovery_filter(self, discovery_filter: str) -> None:
        discovery_filter = str(discovery_filter or '').strip()
        if not discovery_filter:
            return
        filters = self.discovery_filters()
        if discovery_filter not in filters:
            filters.append(discovery_filter)
        self.discovery_filter_editor.setPlainText('\n'.join(filters))
        cursor = self.discovery_filter_editor.textCursor()
        cursor.movePosition(QTextCursor.End)
        self.discovery_filter_editor.setTextCursor(cursor)

    def _refresh_preview(self) -> None:
        patterns = self.patterns()
        discovery_filters = self.discovery_filters()
        rows: list[tuple[str, str, str, str]] = []
        used_count = 0
        ignored_count = 0
        hidden_count = 0
        for image_ref in self._image_refs:
            filter_match = next(
                (
                    discovery_filter
                    for discovery_filter in discovery_filters
                    if discovery_filter.lower() in image_ref.lower()
                ),
                '',
            )
            matched_pattern = next(
                (
                    pattern
                    for pattern in patterns
                    if self._matcher(image_ref, pattern)
                ),
                '',
            )
            if matched_pattern:
                rows.append(('Ignored', image_ref, filter_match, matched_pattern))
                ignored_count += 1
            elif discovery_filters and not filter_match:
                rows.append(('Hidden', image_ref, '', ''))
                hidden_count += 1
            else:
                rows.append(('Used', image_ref, filter_match, ''))
                used_count += 1

        self.summary_label.setText(
            f'{used_count} image(s) will be used; '
            f'{ignored_count} image(s) will be ignored; '
            f'{hidden_count} image(s) will be hidden by discovery filters.'
        )
        self.preview_table.setRowCount(len(rows))
        for row, (
            result,
            image_ref,
            filter_match,
            matched_pattern,
        ) in enumerate(rows):
            result_item = QTableWidgetItem(result)
            if result == 'Ignored':
                result_item.setForeground(QColor('#9a3412'))
            elif result == 'Hidden':
                result_item.setForeground(QColor('#525252'))
            else:
                result_item.setForeground(QColor('#166534'))
            self.preview_table.setItem(row, 0, result_item)
            self.preview_table.setItem(row, 1, QTableWidgetItem(image_ref))
            self.preview_table.setItem(row, 2, QTableWidgetItem(filter_match))
            self.preview_table.setItem(row, 3, QTableWidgetItem(matched_pattern))


class ButtonArgumentsDialog(QDialog):
    """Configure the optional generic arguments for one toolbar button."""

    def __init__(
        self,
        entry: dict,
        parent: QWidget | None = None,
    ):
        super().__init__(parent)
        label = str(entry.get('label') or entry.get('key') or 'button')
        self.setWindowTitle(f'Configure Arguments — {label}')
        self.setMinimumWidth(720)
        self.resize(760, 620)
        self._name_inputs: dict[int, QLineEdit] = {}
        self._options_inputs: dict[int, QLineEdit] = {}
        self._applies_checks: dict[int, QCheckBox] = {}
        self._advanced_checks: dict[int, QCheckBox] = {}
        self._description_inputs: dict[int, QPlainTextEdit] = {}
        self._option_description_inputs: dict[int, QPlainTextEdit] = {}

        root = QVBoxLayout(self)
        note = QLabel(
            f'Configure up to {len(GENERIC_BUTTON_ARG_SLOTS)} optional ROS arguments. The same slot must '
            'use the same name on every toolbar button. Enable a slot to append '
            'its selected value to this button as name:=value.'
        )
        note.setWordWrap(True)
        root.addWidget(note)

        scroll = QScrollArea(self)
        scroll.setWidgetResizable(True)
        form_widget = QWidget()
        form = QFormLayout(form_widget)
        for slot in GENERIC_BUTTON_ARG_SLOTS:
            row_widget = QWidget()
            row = QVBoxLayout(row_widget)
            row.setContentsMargins(0, 0, 0, 0)
            name_row = QHBoxLayout()
            name_input = QLineEdit(
                str(entry.get(f'arg_{slot}_name') or '').strip()
            )
            name_input.setPlaceholderText('For example: model_profile')
            name_input.setMinimumWidth(280)
            name_input.setSizePolicy(
                QSizePolicy.Expanding,
                QSizePolicy.Preferred,
            )
            applies = QCheckBox('Apply to this button')
            applies.setChecked(bool(entry.get(f'arg_{slot}_applies')))
            advanced = QCheckBox('Advanced launch option')
            advanced.setChecked(bool(entry.get(f'arg_{slot}_advanced')))
            name_row.addWidget(QLabel('Name:'))
            name_row.addWidget(name_input, 1)
            name_row.addWidget(applies)
            row.addLayout(name_row)
            options_row = QHBoxLayout()
            options_input = QLineEdit(', '.join(
                str(value)
                for value in entry.get(f'arg_{slot}_options', []) or []
            ))
            options_input.setPlaceholderText(
                'Comma-separated options, for example: thor, panda, mobipick'
            )
            options_input.setMinimumWidth(420)
            options_input.setSizePolicy(
                QSizePolicy.Expanding,
                QSizePolicy.Preferred,
            )
            options_row.addWidget(QLabel('Combo options:'))
            options_row.addWidget(options_input, 1)
            row.addLayout(options_row)
            description_input = QPlainTextEdit(
                str(entry.get(f'arg_{slot}_description') or '')
            )
            description_input.setPlaceholderText('What does this option do?')
            description_input.setMaximumHeight(65)
            row.addWidget(QLabel('Description:'))
            row.addWidget(description_input)
            value_descriptions = entry.get(
                f'arg_{slot}_option_descriptions') or {}
            option_description_input = QPlainTextEdit('\n'.join(
                f'{value} | {text}'
                for value, text in value_descriptions.items()
            ))
            option_description_input.setPlaceholderText(
                'One per line: true | Enable this feature'
            )
            option_description_input.setMaximumHeight(75)
            row.addWidget(QLabel('Value descriptions:'))
            row.addWidget(option_description_input)
            row.addWidget(advanced)
            form.addRow(f'Argument {slot}:', row_widget)
            self._name_inputs[slot] = name_input
            self._options_inputs[slot] = options_input
            self._applies_checks[slot] = applies
            self._advanced_checks[slot] = advanced
            self._description_inputs[slot] = description_input
            self._option_description_inputs[slot] = option_description_input
        scroll.setWidget(form_widget)
        root.addWidget(scroll, 1)

        buttons = QDialogButtonBox(
            QDialogButtonBox.Save | QDialogButtonBox.Cancel
        )
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        root.addWidget(buttons)

    def arguments(self) -> dict:
        """Return argument names and per-button applicability flags."""
        result = {
            field: value
            for slot in GENERIC_BUTTON_ARG_SLOTS
            for field, value in (
                (f'arg_{slot}_name', self._name_inputs[slot].text().strip()),
                (
                    f'arg_{slot}_options',
                    list(dict.fromkeys(
                        value.strip()
                        for value in self._options_inputs[slot].text().split(',')
                        if value.strip()
                    )),
                ),
                (
                    f'arg_{slot}_applies',
                    self._applies_checks[slot].isChecked(),
                ),
                (
                    f'arg_{slot}_advanced',
                    self._advanced_checks[slot].isChecked(),
                ),
                (
                    f'arg_{slot}_description',
                    self._description_inputs[slot].toPlainText().strip(),
                ),
                (
                    f'arg_{slot}_option_descriptions',
                    self._value_descriptions(slot),
                ),
            )
        }
        return result

    def _value_descriptions(self, slot: int) -> dict[str, str]:
        descriptions = {}
        for line in self._option_description_inputs[
            slot
        ].toPlainText().splitlines():
            value, separator, text = line.partition('|')
            if separator and value.strip() and text.strip():
                descriptions[value.strip()] = text.strip()
        return descriptions

    def accept(self) -> None:
        for slot in GENERIC_BUTTON_ARG_SLOTS:
            if (
                self._applies_checks[slot].isChecked()
                and not self._name_inputs[slot].text().strip()
            ):
                popups.warning(
                    self,
                    'Toolbar Button Arguments',
                    f'Argument {slot} needs a name when it applies.',
                )
                return
            if (
                self._name_inputs[slot].text().strip()
                and not any(
                    value.strip()
                    for value in self._options_inputs[slot].text().split(',')
                )
            ):
                popups.warning(
                    self,
                    'Toolbar Button Arguments',
                    f'Argument {slot} needs at least one combo option.',
                )
                return
            options = {
                value.strip()
                for value in self._options_inputs[slot].text().split(',')
                if value.strip()
            }
            for line in self._option_description_inputs[
                slot
            ].toPlainText().splitlines():
                if not line.strip():
                    continue
                value, separator, text = line.partition('|')
                if not separator or value.strip() not in options or not text.strip():
                    popups.warning(
                        self, 'Toolbar Button Arguments',
                        f'Argument {slot}: use "value | description" '
                        'with one of its selectable values.',
                    )
                    return
        super().accept()


class ButtonImportSelectionDialog(QDialog):
    """Choose individual toolbar buttons to copy from a workspace."""

    def __init__(
        self,
        workspace_name: str,
        entries: list[dict],
        parent: QWidget | None = None,
    ):
        super().__init__(parent)
        self.setWindowTitle('Choose Toolbar Buttons')
        self.resize(620, 420)

        root = QVBoxLayout(self)
        note = QLabel(
            f'Select the buttons to copy from workspace "{workspace_name}". '
            'A selected button replaces the active workspace button with the '
            'same key; new keys are added.'
        )
        note.setWordWrap(True)
        root.addWidget(note)

        self.list_widget = QListWidget()
        for entry in entries:
            key = str(entry.get('key') or '').strip()
            label = str(entry.get('label') or key).strip()
            command = str(entry.get('command') or '').strip()
            text = f'{label} ({key})'
            if command:
                text += f' — {command}'
            item = QListWidgetItem(text)
            item.setFlags(
                item.flags()
                | Qt.ItemIsUserCheckable
            )
            item.setCheckState(Qt.Checked)
            item.setData(Qt.UserRole, copy.deepcopy(entry))
            self.list_widget.addItem(item)
        root.addWidget(self.list_widget, 1)

        selection_actions = QHBoxLayout()
        select_all = QPushButton('Select All')
        select_all.clicked.connect(lambda: self._set_all_checked(True))
        selection_actions.addWidget(select_all)
        clear_all = QPushButton('Clear All')
        clear_all.clicked.connect(lambda: self._set_all_checked(False))
        selection_actions.addWidget(clear_all)
        selection_actions.addStretch(1)
        root.addLayout(selection_actions)

        buttons = QDialogButtonBox(
            QDialogButtonBox.Ok | QDialogButtonBox.Cancel
        )
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        root.addWidget(buttons)

    def _set_all_checked(self, checked: bool) -> None:
        state = Qt.Checked if checked else Qt.Unchecked
        for row in range(self.list_widget.count()):
            self.list_widget.item(row).setCheckState(state)

    def selected_entries(self) -> list[dict]:
        return [
            copy.deepcopy(item.data(Qt.UserRole))
            for row in range(self.list_widget.count())
            if (item := self.list_widget.item(row)).checkState() == Qt.Checked
        ]

    def accept(self) -> None:
        if not self.selected_entries():
            popups.information(
                self,
                'Import Toolbar Buttons',
                'Select at least one button to import.',
            )
            return
        super().accept()


class ButtonProfileDialog(QDialog):
    """Edit the configurable top-row command buttons."""

    COLUMNS = [
        ('key', 'Key'),
        ('label', 'Label'),
        ('command', 'Command'),
        ('stop_command', 'Stop Command'),
        ('service', 'Service'),
        ('host', 'Host'),
        ('tooltip', 'Tooltip'),
    ]
    BOOL_FIELDS: set[str] = {'host'}
    REQUIRED_KEYS = {'sim', 'rviz'}
    RESERVED_KEYS = {'roscore', 'terminal'}
    KEY_RE = re.compile(r'^[A-Za-z0-9_.-]+$')

    def __init__(
        self,
        entries: list[dict],
        source_path: Path,
        save_path: Path,
        parent: QWidget | None = None,
        *,
        workspace_profiles: list[tuple[str, Path]] | None = None,
    ):
        # Establish the normal top-level window type before
        # MaximizableDialog adds its window-manager hints. Changing the type
        # afterwards can leave some window managers treating this as a dialog
        # whose maximize controls do not act on the window.
        super().__init__(None, Qt.Window)
        self.setWindowTitle('Configure Toolbar Buttons')
        self.resize(960, 560)
        self._owner = parent
        self._source_path = source_path
        self._save_path = save_path
        self._workspace_profiles = dict(workspace_profiles or [])

        root = QVBoxLayout(self)
        note_text = (
            'Roscore and Terminal are always present and are not editable '
            'here. Every listed button runs its command in its own tab. Sim '
            'and RViz cannot be removed. Stop Command is used by Host command '
            'buttons. Changes affect future launches; running commands keep '
            'the settings with which they were started.'
        )
        note = QLabel(note_text)
        note.setWordWrap(True)
        root.addWidget(note)

        path_text = f'Loaded from: {source_path}'
        path_text += f'\nSaves to: {save_path}'
        self.path_label = QLabel(path_text)
        self.path_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        root.addWidget(self.path_label)

        self.table = ButtonProfileTable(self.COLUMNS)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        root.addWidget(self.table, 1)

        for entry in entries:
            self._append_row(entry)
        self.table.itemChanged.connect(self._on_table_item_changed)
        self._update_stop_command_column_visibility()
        self.table.apply_column_widths()

        actions = QHBoxLayout()
        add_button = QPushButton('Add Command')
        add_button.clicked.connect(self._add_command_row)
        actions.addWidget(add_button)
        remove_button = QPushButton('Remove Selected')
        remove_button.clicked.connect(self._remove_selected_row)
        actions.addWidget(remove_button)
        up_button = QPushButton('Move Up')
        up_button.clicked.connect(lambda: self._move_selected_row(-1))
        actions.addWidget(up_button)
        down_button = QPushButton('Move Down')
        down_button.clicked.connect(lambda: self._move_selected_row(1))
        actions.addWidget(down_button)
        arguments_button = QPushButton('Configure Arguments...')
        arguments_button.setToolTip(
            'Configure up to three optional arguments for the selected button'
        )
        arguments_button.clicked.connect(self._configure_selected_arguments)
        actions.addWidget(arguments_button)
        load_button = QPushButton('Load Profile')
        load_button.clicked.connect(self._load_profile)
        actions.addWidget(load_button)
        self.import_workspace_button = QPushButton('Import from Workspace...')
        self.import_workspace_button.setToolTip(
            'Copy toolbar buttons from another registered workspace'
        )
        self.import_workspace_button.setEnabled(bool(self._workspace_profiles))
        self.import_workspace_button.clicked.connect(
            self._import_workspace_profile
        )
        actions.addWidget(self.import_workspace_button)
        export_button = QPushButton('Export Profile')
        export_button.clicked.connect(self._export_profile)
        actions.addWidget(export_button)
        actions.addStretch(1)
        root.addLayout(actions)

        buttons = QDialogButtonBox(
            QDialogButtonBox.Save | QDialogButtonBox.Cancel
        )
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        root.addWidget(buttons)

    def _append_row(self, entry: dict) -> None:
        row = self.table.rowCount()
        self.table.insertRow(row)
        key_text = str(entry.get('key') or '').strip()
        locked = key_text in self.REQUIRED_KEYS
        for column, (field, _label) in enumerate(self.COLUMNS):
            if field in self.BOOL_FIELDS:
                item = QTableWidgetItem()
                flags = Qt.ItemIsEnabled | Qt.ItemIsSelectable
                flags |= Qt.ItemIsUserCheckable
                item.setFlags(flags)
                item.setCheckState(
                    Qt.Checked if bool(entry.get(field, False)) else Qt.Unchecked
                )
            else:
                value = entry.get(field, '')
                item = QTableWidgetItem('' if value is None else str(value))
                flags = Qt.ItemIsEnabled | Qt.ItemIsSelectable
                if not (
                    locked
                    and field in {'key', 'kind', 'action'}
                ):
                    flags |= Qt.ItemIsEditable
                item.setFlags(flags)
            if column == 0:
                item.setData(Qt.UserRole, copy.deepcopy(entry))
            self.table.setItem(row, column, item)
        self._update_stop_command_availability(row)
        self.table.apply_column_widths()

    def _on_table_item_changed(self, item: QTableWidgetItem) -> None:
        host_column = self._field_column('host')
        stop_column = self._field_column('stop_command')
        if item.column() == stop_column:
            item.setData(Qt.UserRole, item.text().strip())
            return
        if item.column() != host_column:
            return
        self._update_stop_command_availability(item.row())
        self._update_stop_command_column_visibility()

    def _update_stop_command_availability(self, row: int) -> None:
        host_item = self.table.item(row, self._field_column('host'))
        stop_item = self.table.item(row, self._field_column('stop_command'))
        if stop_item is None:
            return
        host_enabled = bool(
            host_item and host_item.checkState() == Qt.Checked
        )
        was_blocked = self.table.blockSignals(True)
        try:
            if host_enabled:
                hidden_command = str(stop_item.data(Qt.UserRole) or '')
                if not stop_item.text() and hidden_command:
                    stop_item.setText(hidden_command)
                flags = Qt.ItemIsEnabled | Qt.ItemIsSelectable
                flags |= Qt.ItemIsEditable
                stop_item.setFlags(flags)
                stop_item.setToolTip('Command to run when this Host button stops')
            else:
                if stop_item.text():
                    stop_item.setData(Qt.UserRole, stop_item.text().strip())
                stop_item.setText('')
                stop_item.setFlags(Qt.NoItemFlags)
                stop_item.setToolTip(
                    'Enable Host for this button to configure a stop command'
                )
        finally:
            self.table.blockSignals(was_blocked)

    def _update_stop_command_column_visibility(self) -> None:
        host_column = self._field_column('host')
        any_host = any(
            bool(
                (item := self.table.item(row, host_column))
                and item.checkState() == Qt.Checked
            )
            for row in range(self.table.rowCount())
        )
        self.table.setColumnHidden(
            self._field_column('stop_command'),
            not any_host,
        )

    def _selected_row(self) -> int:
        indexes = self.table.selectionModel().selectedRows()
        return indexes[0].row() if indexes else -1

    def _field_column(self, field: str) -> int:
        return next(
            index
            for index, (candidate, _label) in enumerate(self.COLUMNS)
            if candidate == field
        )

    def _row_key(self, row: int) -> str:
        item = self.table.item(row, self._field_column('key'))
        return item.text().strip() if item else ''

    def _next_command_key(self) -> str:
        existing = {
            self._row_key(row)
            for row in range(self.table.rowCount())
        }
        index = 1
        while f'command_{index}' in existing:
            index += 1
        return f'command_{index}'

    def _add_command_row(self) -> None:
        key = self._next_command_key()
        self._append_row(
            {
                'key': key,
                'label': key.replace('_', ' ').title(),
                'kind': 'command',
                'action': '',
                'command': '',
                'stop_command': '',
                'requires_roscore': True,
                'reuse_tab': False,
                'world_config_required': False,
                'world_arg_name': 'world_config',
                'host': False,
                'pass_ros_master_uri': False,
                'service': '',
                **{
                    field: value
                    for slot in GENERIC_BUTTON_ARG_SLOTS
                    for field, value in (
                        (f'arg_{slot}_name', ''),
                        (f'arg_{slot}_options', []),
                        (f'arg_{slot}_applies', False),
                        (f'arg_{slot}_advanced', False),
                    )
                },
            }
        )
        self.table.selectRow(self.table.rowCount() - 1)

    def _replace_rows(self, entries: list[dict]) -> None:
        self.table.setRowCount(0)
        for entry in entries:
            self._append_row(entry)
        self._update_stop_command_column_visibility()
        self.table.apply_column_widths()

    def _merge_imported_rows(self, imported: list[dict]) -> None:
        entries = self.button_layout()
        positions = {
            str(entry.get('key') or '').strip(): index
            for index, entry in enumerate(entries)
        }
        for entry in imported:
            key = str(entry.get('key') or '').strip()
            if key in positions:
                entries[positions[key]] = copy.deepcopy(entry)
            else:
                positions[key] = len(entries)
                entries.append(copy.deepcopy(entry))
        self._replace_rows(entries)

    def _configure_selected_arguments(self) -> None:
        row = self._selected_row()
        if row < 0:
            popups.information(
                self,
                'Toolbar Button Arguments',
                'Select a toolbar button first.',
            )
            return
        entries = self.button_layout()
        entry = entries[row]
        for slot in GENERIC_BUTTON_ARG_SLOTS:
            name_field = f'arg_{slot}_name'
            options_field = f'arg_{slot}_options'
            if not entry.get(name_field):
                entry[name_field] = next(
                    (
                        candidate.get(name_field)
                        for candidate in entries
                        if candidate.get(name_field)
                    ),
                    '',
                )
            if not entry.get(options_field):
                entry[options_field] = next(
                    (
                        list(candidate.get(options_field) or [])
                        for candidate in entries
                        if candidate.get(options_field)
                    ),
                    [],
                )
            entry[f'arg_{slot}_advanced'] = next(
                (bool(candidate[f'arg_{slot}_advanced'])
                 for candidate in entries
                 if candidate.get(name_field)
                 and candidate.get(f'arg_{slot}_advanced') is not None),
                entry[name_field] in DEFAULT_ADVANCED_ARG_NAMES,
            )
            for suffix, default in (
                ('description', ''), ('option_descriptions', {}),
            ):
                field = f'arg_{slot}_{suffix}'
                if not entry.get(field):
                    entry[field] = next(
                        (candidate.get(field) for candidate in entries
                         if candidate.get(field)), default,
                    )
        dialog = ButtonArgumentsDialog(entry, None)   # top-level: moves independently
        if dialog.exec_() != QDialog.Accepted:
            return
        configured = dialog.arguments()
        for target_row, target in enumerate(entries):
            for slot in GENERIC_BUTTON_ARG_SLOTS:
                name_field = f'arg_{slot}_name'
                options_field = f'arg_{slot}_options'
                applies_field = f'arg_{slot}_applies'
                advanced_field = f'arg_{slot}_advanced'
                target[name_field] = configured.get(name_field, '')
                target[options_field] = configured.get(options_field, [])
                target[advanced_field] = configured.get(advanced_field, False)
                target[f'arg_{slot}_description'] = configured.get(
                    f'arg_{slot}_description', ''
                )
                target[f'arg_{slot}_option_descriptions'] = configured.get(
                    f'arg_{slot}_option_descriptions', {}
                )
                if target_row == row:
                    target[applies_field] = configured.get(applies_field, False)
                elif not configured.get(name_field):
                    target[applies_field] = False
                else:
                    target[applies_field] = bool(
                        target.get(applies_field, False)
                    )
            key_item = self.table.item(
                target_row,
                self._field_column('key'),
            )
            if key_item is not None:
                key_item.setData(Qt.UserRole, target)

    def _profile_dialog_start_dir(self) -> str:
        for path in (self._save_path, self._source_path):
            try:
                if path.parent:
                    return str(path.parent)
            except AttributeError:
                continue
        return str(Path.home())

    def _validated_layout(self) -> list[dict] | None:
        entries = self.button_layout()
        error = self._validation_error(entries)
        if error:
            popups.warning(self, 'Toolbar Buttons', error)
            return None
        return entries

    def _export_profile(self) -> None:
        entries = self._validated_layout()
        if entries is None:
            return
        path, _selected_filter = QFileDialog.getSaveFileName(
            None,   # top-level: moves independently
            'Export Toolbar Button Profile',
            self._profile_dialog_start_dir(),
            'YAML files (*.yaml *.yml);;All files (*)',
        )
        if not path:
            return
        target = Path(path).expanduser()
        if not target.suffix:
            target = target.with_suffix('.yaml')
        try:
            saved_path = save_button_layout(target, entries)
        except OSError as exc:
            popups.warning(
                self,
                'Toolbar Buttons',
                f'Failed to export toolbar button profile:\n{exc}',
            )
            return
        popups.information(
            self,
            'Toolbar Buttons',
            f'Exported toolbar button profile to:\n{saved_path}',
        )

    def _load_profile(self) -> None:
        path, _selected_filter = QFileDialog.getOpenFileName(
            None,   # top-level: moves independently
            'Load Toolbar Button Profile',
            self._profile_dialog_start_dir(),
            'YAML files (*.yaml *.yml);;All files (*)',
        )
        if not path:
            return
        source = Path(path).expanduser()
        try:
            entries = load_button_layout(source)
        except Exception as exc:
            popups.warning(
                self,
                'Toolbar Buttons',
                f'Failed to load toolbar button profile:\n{exc}',
            )
            return
        self._replace_rows(entries)
        self.table.selectRow(0)
        self.path_label.setText(
            f'Loaded from: {source}\nSaves to: {self._save_path}'
        )

    def _import_workspace_profile(self) -> None:
        """Load another workspace's buttons for an independent save."""
        names = list(self._workspace_profiles)
        if not names:
            return
        name, accepted = QInputDialog.getItem(
            None,   # top-level: moves independently
            'Import Toolbar Buttons',
            'Copy buttons from workspace:',
            names,
            0,
            False,
        )
        if not accepted or not name:
            return
        source = self._workspace_profiles[str(name)]
        if not source.is_file():
            popups.warning(
                self,
                'Toolbar Buttons',
                f'The button profile for workspace "{name}" does not exist:\n'
                f'{source}',
            )
            return
        try:
            entries = load_button_layout(source)
        except Exception as exc:
            popups.warning(
                self,
                'Toolbar Buttons',
                f'Failed to import buttons from workspace "{name}":\n{exc}',
            )
            return
        selection_dialog = ButtonImportSelectionDialog(
            str(name),
            entries,
            None,   # top-level: moves independently
        )
        if selection_dialog.exec_() != QDialog.Accepted:
            return
        selected_entries = selection_dialog.selected_entries()
        self._merge_imported_rows(selected_entries)
        imported_keys = {
            str(entry.get('key') or '').strip()
            for entry in selected_entries
        }
        selected_row = next(
            (
                row
                for row in range(self.table.rowCount())
                if self._row_key(row) in imported_keys
            ),
            -1,
        )
        if selected_row >= 0:
            self.table.selectRow(selected_row)
        self.path_label.setText(
            f'Imported {len(selected_entries)} button(s) from workspace: {name}\n'
            f'Source: {source}\n'
            f'Saves a copy to: {self._save_path}'
        )

    def _remove_selected_row(self) -> None:
        row = self._selected_row()
        if row < 0:
            return
        key = self._row_key(row)
        if key in self.REQUIRED_KEYS:
            popups.information(
                self,
                'Toolbar Buttons',
                'Sim and RViz cannot be removed.',
            )
            return
        self.table.removeRow(row)

    def _move_selected_row(self, direction: int) -> None:
        row = self._selected_row()
        target = row + direction
        if row < 0 or target < 0 or target >= self.table.rowCount():
            return
        values = [self._row_snapshot(row), self._row_snapshot(target)]
        self.table.removeRow(max(row, target))
        self.table.removeRow(min(row, target))
        insert_first = min(row, target)
        ordered = values if direction < 0 else values[::-1]
        for offset, entry in enumerate(ordered):
            self._insert_snapshot(insert_first + offset, entry)
        self.table.selectRow(target)
        self.table.apply_column_widths()

    def _insert_snapshot(self, row: int, entry: dict) -> None:
        self.table.insertRow(row)
        self._write_snapshot_to_row(row, entry)

    def _write_snapshot_to_row(self, row: int, entry: dict) -> None:
        key_text = str(entry.get('key') or '').strip()
        locked = key_text in self.REQUIRED_KEYS
        for column, (field, _label) in enumerate(self.COLUMNS):
            if field in self.BOOL_FIELDS:
                item = QTableWidgetItem()
                flags = Qt.ItemIsEnabled | Qt.ItemIsSelectable
                flags |= Qt.ItemIsUserCheckable
                item.setFlags(flags)
                item.setCheckState(
                    Qt.Checked if bool(entry.get(field, False)) else Qt.Unchecked
                )
            else:
                item = QTableWidgetItem(str(entry.get(field, '') or ''))
                flags = Qt.ItemIsEnabled | Qt.ItemIsSelectable
                if not (
                    locked
                    and field in {'key', 'kind', 'action'}
                ):
                    flags |= Qt.ItemIsEditable
                item.setFlags(flags)
            if column == 0:
                item.setData(Qt.UserRole, copy.deepcopy(entry))
            self.table.setItem(row, column, item)
        self._update_stop_command_availability(row)
        self._update_stop_command_column_visibility()
        self.table.apply_column_widths()

    def _row_snapshot(self, row: int) -> dict:
        base_item = self.table.item(row, 0)
        base = copy.deepcopy(base_item.data(Qt.UserRole) if base_item else {})
        if not isinstance(base, dict):
            base = {}
        original_key = str(base.get('key') or '').strip()
        for column, (field, _label) in enumerate(self.COLUMNS):
            item = self.table.item(row, column)
            if field in self.BOOL_FIELDS:
                base[field] = bool(item and item.checkState() == Qt.Checked)
            elif field == 'stop_command' and not base.get('host'):
                base[field] = ''
            else:
                base[field] = item.text().strip() if item else ''
        current_key = str(base.get('key') or '').strip()
        if (
            original_key
            and current_key
            and current_key != original_key
            and current_key not in self.REQUIRED_KEYS
        ):
            base['kind'] = 'command'
            base['action'] = ''
        return base

    def button_layout(self) -> list[dict]:
        return [
            self._row_snapshot(row)
            for row in range(self.table.rowCount())
        ]

    def _validation_error(self, entries: list[dict]) -> str:
        keys: list[str] = []
        slot_names: dict[int, str] = {}
        slot_options: dict[int, list[str]] = {}
        slot_placement: dict[int, bool] = {}
        for entry in entries:
            key = str(entry.get('key') or '').strip()
            if not key:
                return 'Every button needs a key.'
            if not self.KEY_RE.fullmatch(key):
                return (
                    f'Button key "{key}" may contain only letters, numbers, '
                    'dot, underscore, and hyphen.'
                )
            if key in self.RESERVED_KEYS:
                return 'Roscore and Terminal are fixed buttons and cannot be edited here.'
            if key in keys:
                return f'Button key "{key}" is duplicated.'
            keys.append(key)
            kind = str(entry.get('kind') or 'builtin').strip().lower()
            entry['kind'] = kind
            if key in self.REQUIRED_KEYS:
                required_action = key
                if kind != 'builtin' or str(entry.get('action') or key) != required_action:
                    return 'Sim and RViz must keep their builtin actions.'
                entry['action'] = required_action
            if not str(entry.get('command') or '').strip():
                return f'Button "{key}" needs a command.'
            for slot in GENERIC_BUTTON_ARG_SLOTS:
                field = f'arg_{slot}_name'
                name = str(entry.get(field) or '').strip()
                if name:
                    previous = slot_names.setdefault(slot, name)
                    if previous != name:
                        return (
                            f'Argument slot {slot} must use one name across '
                            f'the profile ("{previous}" or "{name}").'
                        )
                    placement = entry.get(f'arg_{slot}_advanced')
                    if placement is not None:
                        slot_placement[slot] = bool(placement)
                options = list(entry.get(f'arg_{slot}_options') or [])
                if options:
                    previous_options = slot_options.setdefault(slot, options)
                    if previous_options != options:
                        return (
                            f'Argument slot {slot} must use one option list '
                            'across the profile.'
                        )
                if entry.get(f'arg_{slot}_applies') and not name:
                    return (
                        f'Button "{key}" uses argument slot {slot}, so its '
                        'argument name cannot be empty.'
                    )
                if name and not options:
                    return (
                        f'Argument slot {slot} needs at least one combo option.'
                    )
        missing = sorted(self.REQUIRED_KEYS - set(keys))
        if missing:
            return f'Missing required button(s): {", ".join(missing)}.'
        main_count = sum(
            not slot_placement.get(
                slot, name in DEFAULT_ADVANCED_ARG_NAMES
            )
            for slot, name in slot_names.items()
        )
        if main_count > 6:
            return (
                'The main window can hold at most six arguments plus world. '
                'Move another argument to Advanced Launch Options.'
            )
        return ''

    def accept(self) -> None:
        entries = self.button_layout()
        error = self._validation_error(entries)
        if error:
            popups.warning(self, 'Toolbar Buttons', error)
            return
        super().accept()


def _robot_race_is_enabled() -> bool:
    """Return the effective Auto Launch robot-animation preference."""
    robot_race_env = os.environ.get('ROBOT_RACE')
    if robot_race_env is not None:
        return robot_race_env.strip().lower() == 'true'
    configured = CONFIG.get('launch_sequence', {}).get('robot_race', False)
    if isinstance(configured, str):
        return configured.strip().lower() in {'1', 'true', 'yes', 'on'}
    return bool(configured)


class AutoLaunchProgressWindow(PersistentWindowStateMixin, QWidget):
    """Centered countdown and per-process Auto Launch progress display."""

    def __init__(
        self,
        parent: QWidget | None = None,
        *,
        robot_race_enabled: bool | None = None,
    ):
        super().__init__(parent, Qt.Tool | Qt.WindowStaysOnTopHint)
        self.setWindowTitle('Auto Launch Progress')
        self.setMinimumWidth(520)
        self._total_seconds = 0.0
        self._started_at_ns: int | None = None
        self._clock = time.monotonic_ns
        self._process_rows: list[dict] = []
        self._robot_race_enabled = (
            _robot_race_is_enabled()
            if robot_race_enabled is None
            else bool(robot_race_enabled)
        )
        self._robot_gif_path = (
            PROJECT_ROOT / 'gif' / 'robot_progress_crash.gif'
        )

        layout = QVBoxLayout(self)
        self.status_label = QLabel('Preparing demo...')
        self.status_label.setAlignment(Qt.AlignCenter)
        layout.addWidget(self.status_label)
        self.robot_animation: RobotProgressAnimation | None = None
        if self._robot_race_enabled:
            self.robot_animation = RobotProgressAnimation(
                self._robot_gif_path,
                self,
            )
            layout.addWidget(self.robot_animation, alignment=Qt.AlignCenter)
            margins = layout.contentsMargins()
            self.setMinimumWidth(
                self.robot_animation.width()
                + margins.left()
                + margins.right()
            )
        self.progress_bar = QProgressBar()
        self.progress_bar.setRange(0, 1000)
        self.progress_bar.setValue(0)
        self.progress_bar.setFormat('%p%')
        layout.addWidget(self.progress_bar)
        self.progress_bar.setVisible(not self._robot_race_enabled)

        self.processes_widget = QWidget()
        self.processes_layout = QVBoxLayout(self.processes_widget)
        self.processes_layout.setContentsMargins(0, 6, 0, 0)
        self.processes_layout.setSpacing(4)
        layout.addWidget(self.processes_widget)
        self.processes_widget.hide()

        self._update_timer = QTimer(self)
        self._update_timer.setInterval(25)
        self._update_timer.setTimerType(Qt.PreciseTimer)
        self._update_timer.timeout.connect(self._update_progress)
        self._hide_timer = QTimer(self)
        self._hide_timer.setSingleShot(True)
        self._hide_timer.setInterval(1000)
        self._hide_timer.timeout.connect(self.hide)

    def start_countdown(
        self,
        total_seconds: float,
        processes: list[dict] | None = None,
    ) -> None:
        """Show and start a countdown for the configured readiness time."""
        self._total_seconds = max(0.0, float(total_seconds or 0))
        self._started_at_ns = self._clock()
        self._hide_timer.stop()
        self.progress_bar.setValue(0)
        if self.robot_animation is not None:
            self.robot_animation.reset()
        self._set_process_rows(processes or [])
        self.status_label.setText(
            f'Demo ready in {self._total_seconds:.1f} s'
        )
        if not getattr(self, '_persistent_window_state_restored', False):
            self.adjustSize()
            parent = self.parentWidget()
            if parent is not None and parent.isVisible():
                bounds = parent.frameGeometry()
            else:
                screen = self.screen() or QGuiApplication.primaryScreen()
                bounds = screen.availableGeometry() if screen else None
            if bounds is not None:
                self.move(
                    bounds.center().x() - self.width() // 2,
                    bounds.center().y() - self.height() // 2,
                )
        self.show()
        self._update_progress()
        if self._total_seconds > 0:
            self._update_timer.start()

    def _set_process_rows(self, processes: list[dict]) -> None:
        """Rebuild the process bars for the current launch schedule."""
        while self.processes_layout.count():
            item = self.processes_layout.takeAt(0)
            widget = item.widget()
            if widget is not None:
                widget.deleteLater()
        self._process_rows.clear()
        name_width = 120
        for process in processes:
            if not isinstance(process, dict):
                continue
            try:
                launch_at = max(0.0, float(process.get('launch_at', 0) or 0))
                ready_at = max(
                    launch_at,
                    float(process.get('ready_at', launch_at) or 0),
                )
            except (TypeError, ValueError):
                continue
            row_widget = QWidget()
            row_layout = QHBoxLayout(row_widget)
            row_layout.setContentsMargins(0, 0, 0, 0)
            row_layout.setSpacing(8)
            name = QLabel(
                str(process.get('label') or process.get('button') or 'Process')
            )
            name.setMinimumWidth(120)
            name.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            name_width = max(name_width, name.sizeHint().width())
            bar = QProgressBar(row_widget)
            bar.setRange(0, 1000)
            bar.setValue(0)
            row_layout.addWidget(name)
            animation = None
            if self._robot_race_enabled:
                animation = RobotProgressAnimation(
                    self._robot_gif_path,
                    row_widget,
                )
                row_layout.addWidget(animation)
                bar.hide()
            else:
                row_layout.addWidget(bar, 1)
            self.processes_layout.addWidget(row_widget)
            self._process_rows.append(
                {
                    'name': name,
                    'bar': bar,
                    'animation': animation,
                    'launch_at': launch_at,
                    'ready_at': ready_at,
                    'already_running': bool(process.get('already_running')),
                    'milestone': ready_at <= launch_at,
                    'pending_text': str(
                        process.get('pending_text') or 'Launches in'
                    ),
                    'complete_text': str(
                        process.get('complete_text') or 'Launched'
                    ),
                }
            )
        for row in self._process_rows:
            row['name'].setFixedWidth(name_width)
        if self._robot_race_enabled and self._process_rows:
            animation = self._process_rows[0]['animation']
            margins = self.layout().contentsMargins()
            self.setMinimumWidth(
                name_width
                + animation.width()
                + self.processes_layout.spacing()
                + margins.left()
                + margins.right()
            )
        self.processes_widget.setVisible(bool(self._process_rows))

    def _update_process_rows(self, elapsed: float) -> None:
        """Update each process bar from its launch and readiness timestamps."""
        for row in self._process_rows:
            bar = row['bar']
            launch_at = row['launch_at']
            ready_at = row['ready_at']
            animation = row['animation']
            if row['already_running']:
                bar.setValue(1000)
                bar.setFormat('Already running')
                if animation is not None:
                    animation.set_progress(1.0)
            elif elapsed < launch_at:
                bar.setValue(0)
                bar.setFormat(
                    f'{row["pending_text"]} {launch_at - elapsed:.1f} s'
                )
                if animation is not None:
                    animation.set_progress(0.0)
            elif row['milestone']:
                bar.setValue(1000)
                bar.setFormat(row['complete_text'])
                if animation is not None:
                    animation.set_progress(1.0)
            elif elapsed >= ready_at:
                bar.setValue(1000)
                bar.setFormat('Ready')
                if animation is not None:
                    animation.set_progress(1.0)
            else:
                fraction = (elapsed - launch_at) / (ready_at - launch_at)
                bar.setValue(int(min(1.0, fraction) * 1000))
                bar.setFormat(f'Ready in {ready_at - elapsed:.1f} s')
                if animation is not None:
                    animation.set_progress(fraction)

    def dismiss(self) -> None:
        """Stop the countdown and hide it immediately."""
        self._update_timer.stop()
        self._hide_timer.stop()
        self._started_at_ns = None
        if self.robot_animation is not None:
            self.robot_animation.reset()
        self.hide()

    def _update_progress(self) -> None:
        if self._started_at_ns is None:
            return
        elapsed = max(0.0, (self._clock() - self._started_at_ns) / 1e9)
        self._update_process_rows(elapsed)
        if self._total_seconds <= 0 or elapsed >= self._total_seconds:
            self.progress_bar.setValue(1000)
            if self.robot_animation is not None:
                self.robot_animation.set_progress(1.0)
            self.status_label.setText('Demo ready')
            self._update_timer.stop()
            self._hide_timer.start()
            return
        fraction = min(1.0, elapsed / self._total_seconds)
        self.progress_bar.setValue(int(fraction * 1000))
        if self.robot_animation is not None:
            self.robot_animation.set_progress(fraction)
        remaining_tenths = int(
            (self._total_seconds - elapsed) * 10 + 0.999999999
        )
        self.status_label.setText(
            f'Demo ready in {remaining_tenths / 10.0:.1f} s'
        )


class AutoLaunchWizard(QDialog):
    """Collect legacy or dependency-aware auto-launch settings."""

    def __init__(
        self,
        buttons: list[tuple[str, str]],
        timeline: list[dict],
        save_path: Path,
        recording_start_delay_seconds: float = 0.0,
        processes: list[dict] | None = None,
        mode: str = 'legacy',
        measurement_launcher: Callable[[str], bool] | None = None,
        parent: QWidget | None = None,
        process_settings: list[dict] | None = None,
        button_config: dict | None = None,
    ):
        super().__init__(parent)
        self.setWindowTitle('Configure Auto Launch')
        self._rows: list[tuple[str, QCheckBox, QDoubleSpinBox]] = []
        self._advanced_rows: list[dict] = []
        self._measurement_launcher = measurement_launcher
        self._measurement_clock = time.monotonic_ns
        self._save_path = Path(save_path)
        self._button_config = dict(button_config or {})

        root = QVBoxLayout(self)
        self._tabs = QTabWidget()
        root.addWidget(self._tabs)

        legacy_tab = QWidget()
        legacy_root = QVBoxLayout(legacy_tab)
        legacy_root.addWidget(
            QLabel('Legacy: start each process at a fixed time after Auto Launch.')
        )

        for key, label in buttons:
            row = QHBoxLayout()
            checkbox = QCheckBox(label)
            checkbox.setProperty('button_key', key)

            delay = QDoubleSpinBox()
            delay.setRange(0.0, 3600.0)
            delay.setDecimals(1)
            delay.setSingleStep(1.0)
            delay.setSuffix(' s')
            checkbox.toggled.connect(delay.setEnabled)

            row.addWidget(checkbox, 1)
            row.addWidget(QLabel('Delay:'))
            row.addWidget(delay)
            legacy_root.addLayout(row)
            self._rows.append((key, checkbox, delay))

        legacy_root.addStretch(1)
        self._tabs.addTab(legacy_tab, 'Legacy')

        advanced_tab = QWidget()
        advanced_root = QVBoxLayout(advanced_tab)
        advanced_root.addWidget(
            QLabel(
                'Advanced: a process becomes ready after its duration. Hard '
                'dependencies wait for 100%; soft dependencies wait for the '
                'selected percentage.'
            )
        )
        self._advanced_table = QTableWidget(len(buttons), 8)
        self._advanced_table.setHorizontalHeaderLabels(
            [
                'Use',
                'Process',
                'Ready after',
                'Test',
                'Ready',
                'Depends on',
                'Type',
                'Wait for',
            ]
        )
        header = self._advanced_table.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(1, QHeaderView.Stretch)
        header.setSectionResizeMode(2, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(3, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(4, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(5, QHeaderView.Stretch)
        header.setSectionResizeMode(6, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(7, QHeaderView.ResizeToContents)
        for row_index, (key, label) in enumerate(buttons):
            enabled = QCheckBox()
            self._advanced_table.setCellWidget(row_index, 0, enabled)
            self._advanced_table.setItem(row_index, 1, QTableWidgetItem(label))
            duration = QDoubleSpinBox()
            duration.setRange(0.0, 3600.0)
            duration.setDecimals(1)
            duration.setSuffix(' s')
            self._advanced_table.setCellWidget(row_index, 2, duration)
            measure = QPushButton('Measure')
            measure.setToolTip(
                'Launch this process now and begin measuring its startup time.'
            )
            self._advanced_table.setCellWidget(row_index, 3, measure)
            ready = QPushButton('Ready')
            ready.setToolTip(
                'Click when the process is usable to fill in Ready after.'
            )
            ready.setEnabled(False)
            self._advanced_table.setCellWidget(row_index, 4, ready)
            dependency = QComboBox()
            dependency.addItem('None', '')
            for dependency_key, dependency_label in buttons:
                if dependency_key != key:
                    dependency.addItem(dependency_label, dependency_key)
            self._advanced_table.setCellWidget(row_index, 5, dependency)
            dependency_type = QComboBox()
            dependency_type.addItem('Hard', 'hard')
            dependency_type.addItem('Soft', 'soft')
            self._advanced_table.setCellWidget(row_index, 6, dependency_type)
            percentage = QSpinBox()
            percentage.setRange(0, 100)
            percentage.setSuffix(' %')
            self._advanced_table.setCellWidget(row_index, 7, percentage)
            self._advanced_rows.append(
                {
                    'key': key,
                    'enabled': enabled,
                    'duration': duration,
                    'measure': measure,
                    'ready': ready,
                    'measurement_started_at': None,
                    'dependency': dependency,
                    'dependency_type': dependency_type,
                    'percentage': percentage,
                }
            )

            def _update_row(
                _value=None,
                *,
                row=self._advanced_rows[-1],
            ):
                row_enabled = row['enabled'].isChecked()
                has_dependency = bool(row['dependency'].currentData())
                is_soft = row['dependency_type'].currentData() == 'soft'
                for name in ('duration', 'measure', 'dependency'):
                    row[name].setEnabled(row_enabled)
                row['dependency_type'].setEnabled(row_enabled and has_dependency)
                row['percentage'].setEnabled(
                    row_enabled and has_dependency and is_soft
                )

            enabled.toggled.connect(_update_row)
            dependency.currentIndexChanged.connect(_update_row)
            dependency_type.currentIndexChanged.connect(_update_row)
            measure.clicked.connect(
                lambda _checked=False, row=self._advanced_rows[-1]:
                self._start_ready_measurement(row)
            )
            ready.clicked.connect(
                lambda _checked=False, row=self._advanced_rows[-1]:
                self._finish_ready_measurement(row)
            )
            self._advanced_rows[-1]['update'] = _update_row
        advanced_root.addWidget(self._advanced_table)
        self._tabs.addTab(advanced_tab, 'Advanced')
        self.resize(900, 560)

        recording_row = QHBoxLayout()
        recording_row.addWidget(QLabel('Extra recording start delay:'), 1)
        self._recording_delay = QDoubleSpinBox()
        self._recording_delay.setRange(0.0, 3600.0)
        self._recording_delay.setDecimals(1)
        self._recording_delay.setSingleStep(1.0)
        self._recording_delay.setSuffix(' s')
        self._recording_delay.setToolTip(
            'Additional time to wait after the last launch/layout delay '
            'before Auto Launch recording starts.'
        )
        recording_row.addWidget(self._recording_delay)
        root.addLayout(recording_row)

        self._path_label = QLabel(f'Saves to: {save_path}')
        self._path_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        root.addWidget(self._path_label)

        file_row = QHBoxLayout()
        import_button = QPushButton('Import...')
        import_button.setToolTip(
            'Load auto launch settings from a YAML file into this window'
        )
        import_button.clicked.connect(self._import_config)
        file_row.addWidget(import_button)
        export_button = QPushButton('Export...')
        export_button.setToolTip(
            'Write the settings shown in this window to a YAML file'
        )
        export_button.clicked.connect(self._export_config)
        file_row.addWidget(export_button)
        file_row.addStretch(1)
        root.addLayout(file_row)

        self._button_box = QDialogButtonBox(QDialogButtonBox.Save | QDialogButtonBox.Cancel)
        self._button_box.accepted.connect(self.accept)
        self._button_box.rejected.connect(self.reject)
        root.addWidget(self._button_box)

        self._apply_settings(
            timeline,
            mode,
            processes,
            process_settings,
            recording_start_delay_seconds,
        )

    def _apply_settings(
        self,
        timeline: list[dict],
        mode: str,
        processes: list[dict] | None,
        process_settings: list[dict] | None,
        recording_start_delay_seconds: float,
    ) -> None:
        """Show a launch plan's values in the legacy and advanced editors."""
        existing = {
            str(entry.get('button')): float(entry.get('at_seconds', 0.0))
            for entry in timeline
            if isinstance(entry, dict) and entry.get('button') is not None
        }
        for index, (key, checkbox, delay) in enumerate(self._rows):
            checked = key in existing
            if not existing and key != 'terminal':
                checked = True
            checkbox.setChecked(checked)
            delay.setValue(existing.get(key, float(index * 2)))
            delay.setEnabled(checked)

        saved_process_settings = (
            process_settings if process_settings is not None else processes
        )
        advanced_by_key = {
            str(entry.get('button')): entry
            for entry in (saved_process_settings or [])
            if isinstance(entry, dict) and entry.get('button')
        }
        for row in self._advanced_rows:
            key = row['key']
            current = advanced_by_key.get(key, {})
            if 'enabled' in current:
                row_enabled = bool(current['enabled'])
            else:
                row_enabled = (
                    key in advanced_by_key
                    or (not advanced_by_key and key in existing)
                )
            row['enabled'].setChecked(row_enabled)
            row['duration'].setValue(
                float(current.get('duration_seconds', 10.0))
            )
            dependency_index = row['dependency'].findData(
                current.get('depends_on', '')
            )
            row['dependency'].setCurrentIndex(max(0, dependency_index))
            type_index = row['dependency_type'].findData(
                current.get('dependency_type', 'hard')
            )
            row['dependency_type'].setCurrentIndex(max(0, type_index))
            row['percentage'].setValue(
                int(current.get('ready_percentage', 30))
            )
            row['update']()
        self._tabs.setCurrentIndex(1 if mode == 'advanced' else 0)
        self._recording_delay.setValue(
            max(0.0, float(recording_start_delay_seconds or 0))
        )

    def button_config(self) -> dict:
        """Return Auto Launch button text, including imported overrides."""
        return dict(self._button_config)

    def _selected_entries(self) -> list[dict]:
        if self.mode() == 'advanced':
            return self.processes()
        return self.timeline()

    def shutdown_order(self) -> list[str]:
        """Return the stop order: the reverse of the selected launch steps."""
        return [entry['button'] for entry in reversed(self._selected_entries())]

    def _file_dialog_start_dir(self) -> str:
        directory = self._save_path.parent
        return str(directory if directory.is_dir() else Path.home())

    def _import_config(self) -> None:
        """Replace the shown settings with those of a YAML file."""
        path, _selected_filter = QFileDialog.getOpenFileName(
            None,   # top-level: moves independently
            'Import Auto Launch Configuration',
            self._file_dialog_start_dir(),
            'YAML files (*.yaml *.yml);;All files (*)',
        )
        if not path:
            return
        source = Path(path).expanduser()
        try:
            plan = read_launch_sequence_file(source)
        except (OSError, ValueError, yaml.YAMLError) as exc:
            popups.warning(
                self,
                'Auto Launch',
                f'Failed to import auto launch configuration:\n{exc}',
            )
            return
        if not (
            plan['timeline'] or plan['processes'] or plan['process_settings']
        ):
            popups.warning(
                self,
                'Auto Launch',
                f'{source} does not define any auto launch steps.',
            )
            return
        known = {key for key, _checkbox, _delay in self._rows}
        referenced = {
            str(entry.get('button'))
            for entry in (
                plan['timeline']
                + plan['processes']
                + plan['process_settings']
            )
        }
        self._apply_settings(
            plan['timeline'],
            plan['mode'],
            plan['processes'],
            plan['process_settings'],
            plan['recording_start_delay_seconds'],
        )
        self._button_config.update(plan['button'])
        self._path_label.setText(
            f'Imported from: {source}\nSaves to: {self._save_path}'
        )
        unknown = sorted(referenced - known)
        if unknown:
            popups.information(
                self,
                'Auto Launch',
                'These processes are not toolbar buttons of the active '
                'workspace and were skipped:\n' + ', '.join(unknown),
            )

    def _export_config(self) -> None:
        """Write the shown settings to a YAML file chosen by the user."""
        if not self._validate():
            return
        path, _selected_filter = QFileDialog.getSaveFileName(
            None,   # top-level: moves independently
            'Export Auto Launch Configuration',
            self._file_dialog_start_dir(),
            'YAML files (*.yaml *.yml);;All files (*)',
        )
        if not path:
            return
        target = Path(path).expanduser()
        if not target.suffix:
            target = target.with_suffix('.yaml')
        try:
            saved_path = save_launch_sequence_plan(
                target,
                self.timeline(),
                self.shutdown_order(),
                self.button_config(),
                self.recording_start_delay_seconds(),
                mode=self.mode(),
                processes=self.processes(),
                process_settings=self.process_settings(),
            )
        except OSError as exc:
            popups.warning(
                self,
                'Auto Launch',
                f'Failed to export auto launch configuration:\n{exc}',
            )
            return
        popups.information(
            self,
            'Auto Launch',
            f'Exported auto launch configuration to:\n{saved_path}',
        )

    def timeline(self) -> list[dict]:
        """Return selected launch steps sorted by delay."""
        entries = [
            {
                'button': key,
                'at_seconds': delay.value(),
            }
            for key, checkbox, delay in self._rows
            if checkbox.isChecked()
        ]
        return sorted(entries, key=lambda entry: (entry['at_seconds'], entry['button']))

    def recording_start_delay_seconds(self) -> float:
        """Return extra delay before recording starts after the launch timeline."""
        return max(0.0, float(self._recording_delay.value()))

    def _start_ready_measurement(self, row: dict) -> None:
        """Launch one process and begin its interactive readiness timer."""
        if not self._measurement_launcher:
            popups.warning(
                self,
                'Measure Ready Time',
                'Process launching is unavailable in this window.',
            )
            return
        row['measurement_started_at'] = self._measurement_clock()
        if not self._measurement_launcher(row['key']):
            row['measurement_started_at'] = None
            return
        row['measure'].setEnabled(False)
        row['ready'].setEnabled(True)

    def _finish_ready_measurement(self, row: dict) -> None:
        """Store elapsed launch time, rounded upward to one decimal place."""
        started_at = row.get('measurement_started_at')
        if started_at is None:
            return
        elapsed_ns = max(0, self._measurement_clock() - started_at)
        tenth_seconds = (
            elapsed_ns + 100_000_000 - 1
        ) // 100_000_000
        measured_seconds = float(tenth_seconds) / 10.0
        row['duration'].setValue(measured_seconds)
        row['measurement_started_at'] = None
        row['ready'].setEnabled(False)
        row['measure'].setEnabled(row['enabled'].isChecked())

    def mode(self) -> str:
        """Return the selected launch configuration mode."""
        return 'advanced' if self._tabs.currentIndex() == 1 else 'legacy'

    def processes(self) -> list[dict]:
        """Return enabled dependency-aware process definitions."""
        return [
            {
                key: value
                for key, value in entry.items()
                if key != 'enabled'
            }
            for entry in self.process_settings()
            if entry['enabled']
        ]

    def process_settings(self) -> list[dict]:
        """Return dependency-aware settings for enabled and disabled rows."""
        result = []
        for row in self._advanced_rows:
            result.append(
                {
                    'button': row['key'],
                    'enabled': row['enabled'].isChecked(),
                    'duration_seconds': row['duration'].value(),
                    'depends_on': str(row['dependency'].currentData() or ''),
                    'dependency_type': str(
                        row['dependency_type'].currentData() or 'hard'
                    ),
                    'ready_percentage': float(row['percentage'].value()),
                }
            )
        return result

    def _advanced_validation_error(self) -> str:
        processes = self.processes()
        selected = {entry['button'] for entry in processes}
        dependencies = {
            entry['button']: entry['depends_on'] for entry in processes
        }
        for key, dependency in dependencies.items():
            if dependency and dependency not in selected:
                return f'Process "{key}" depends on a process that is not enabled.'
        for start in dependencies:
            seen = set()
            key = start
            while key:
                if key in seen:
                    return 'Dependencies contain a cycle. Remove one dependency.'
                seen.add(key)
                key = dependencies.get(key, '')
        return ''

    def _validate(self) -> bool:
        if not self._selected_entries():
            popups.warning(
                self,
                'Auto Launch',
                'Select at least one launch step before saving.',
            )
            return False
        if self.mode() == 'advanced':
            error = self._advanced_validation_error()
            if error:
                popups.warning(self, 'Auto Launch', error)
                return False
        return True

    def accept(self):
        if not self._validate():
            return
        super().accept()


class DockerCpConfigDialog(QDialog):
    """Edit persistent docker cp path mappings."""

    IMAGE_SETUP_PREFIX = '__image__:'
    DEFAULT_CONTAINER_PATH = (
        '/root/catkin_ws/src/mobipick_labs/tables_demo_bringup/config/'
        'pick_n_place.rviz'
    )
    CONTAINER_CONFIG_SUFFIX = (
        'src/mobipick_labs/tables_demo_bringup/config/pick_n_place.rviz'
    )

    def __init__(
        self,
        effective_config: dict[str, dict[str, list[dict]]],
        user_config: dict[str, dict[str, list[dict]]],
        selected_workspace: str,
        workspace_names: list[str],
        save_path: Path,
        container_options_provider: Callable[..., list[tuple[str, str]]] | None = None,
        container_path_provider: Callable[[str, str], str] | None = None,
        host_start_provider: Callable[[str], Path] | None = None,
        parent: QWidget | None = None,
    ):
        super().__init__(parent)
        self.setWindowTitle('Configure Docker cp Paths')
        self.resize(900, 620)
        self._effective_config = copy.deepcopy(effective_config or {})
        self._user_config = copy.deepcopy(user_config or {})
        self._selected_workspace = (selected_workspace or '').strip()
        self._workspace_names = [
            str(name).strip()
            for name in (workspace_names or [])
            if str(name).strip()
        ]
        self._container_options_provider = container_options_provider
        self._container_path_provider = container_path_provider
        self._host_start_provider = host_start_provider
        self._loading_profile = False

        root = QVBoxLayout(self)

        profile_row = QHBoxLayout()
        profile_row.addWidget(QLabel('Workspace:'))
        self.profile_combo = QComboBox()
        for label, key in self._profile_items():
            self.profile_combo.addItem(label, key)
        self.profile_combo.currentIndexChanged.connect(self._load_selected_profile)
        profile_row.addWidget(self.profile_combo, 1)
        root.addLayout(profile_row)

        self.tabs = QTabWidget()
        self.host_to_container_table = self._make_table(
            'Host source path',
            'Container destination path',
        )
        self.container_to_host_table = self._make_table(
            'Container source path',
            'Host destination path',
        )
        self.tabs.addTab(
            self._table_page(self.host_to_container_table),
            'Host to Container',
        )
        self.tabs.addTab(
            self._table_page(self.container_to_host_table),
            'Container to Host',
        )
        root.addWidget(self.tabs, 1)

        self.preview = QTextEdit()
        self.preview.setReadOnly(True)
        self.preview.setMinimumHeight(110)
        root.addWidget(self.preview)

        path_label = QLabel(f'Saves to: {save_path}')
        path_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        root.addWidget(path_label)

        self._button_box = QDialogButtonBox(
            QDialogButtonBox.Save | QDialogButtonBox.Cancel
        )
        self._button_box.accepted.connect(self.accept)
        self._button_box.rejected.connect(self.reject)
        root.addWidget(self._button_box)

        self._load_selected_profile()

    def _profile_items(self) -> list[tuple[str, str]]:
        items = [('Docker image default', 'default')]
        items.extend((name, name) for name in self._workspace_names)
        seen: set[str] = set()
        result: list[tuple[str, str]] = []
        for label, key in items:
            if key in seen:
                continue
            result.append((label, key))
            seen.add(key)
        selected = self._selected_workspace or 'default'
        if selected in seen:
            for index, (_label, key) in enumerate(result):
                if key == selected:
                    result.insert(0, result.pop(index))
                    break
        return result

    def _make_table(self, first_header: str, second_header: str) -> QTableWidget:
        table = QTableWidget(0, 2)
        table.setHorizontalHeaderLabels([first_header, second_header])
        table.setHorizontalScrollMode(QAbstractItemView.ScrollPerPixel)
        header = table.horizontalHeader()
        header.setStretchLastSection(False)
        header.setMinimumSectionSize(180)
        header.setSectionResizeMode(0, QHeaderView.Stretch)
        header.setSectionResizeMode(1, QHeaderView.Stretch)
        table.itemChanged.connect(lambda _item: self._update_preview())
        return table

    def _table_page(self, table: QTableWidget) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.addWidget(table)

        row = QHBoxLayout()
        add_button = QPushButton('Add Row')
        add_button.clicked.connect(
            lambda _checked=False, tbl=table: (
                self._add_row_from_dialog(tbl)
            )
        )
        row.addWidget(add_button)
        remove_button = QPushButton('Remove Selected')
        remove_button.clicked.connect(
            lambda _checked=False, tbl=table: self._remove_selected_rows(tbl)
        )
        row.addWidget(remove_button)
        row.addStretch(1)
        layout.addLayout(row)
        return page

    def _add_row_from_dialog(self, table: QTableWidget) -> None:
        host_first = table is self.host_to_container_table
        dialog = DockerCpPathDialog(
            host_first=host_first,
            host_start_path=self._host_start_path(
                self._selected_workspace_key()
            ),
            container_path=self._default_container_path(
                self._selected_workspace_key()
            ),
            container_options_provider=self._container_options_for_selected_workspace,
            container_path_provider=self._container_path_provider,
            parent=None,   # top-level: moves independently
        )
        if dialog.exec_() != QDialog.Accepted:
            return
        first, second = dialog.paths()
        self._add_row(table, first, second)

    def _container_options_for_selected_workspace(self) -> list[tuple[str, str]]:
        if not self._container_options_provider:
            return []
        workspace_key = self._selected_workspace_key()
        try:
            return self._container_options_provider(workspace_key)
        except TypeError:
            return self._container_options_provider()

    @classmethod
    def _default_container_path(cls, workspace_name: str = '') -> str:
        workspace = str(workspace_name or '').strip() or 'clean_mobipick_labs_ws'
        preferred_text = f'{workspace}/{cls.CONTAINER_CONFIG_SUFFIX}'
        preferred = Path(preferred_text)
        candidates = [
            preferred,
            Path.home() / 'ros_ws' / preferred,
        ]
        if any(candidate.exists() for candidate in candidates):
            return preferred_text
        return cls.DEFAULT_CONTAINER_PATH

    def _host_start_path(self, workspace_name: str) -> Path:
        if self._host_start_provider:
            return self._host_start_provider(workspace_name)
        return Path.home()

    def _selected_workspace_key(self) -> str:
        data = self.profile_combo.currentData()
        return str(data or 'default').strip() or 'default'

    def _profile_section(self, key: str) -> dict[str, list[dict]]:
        if key in self._user_config:
            return copy.deepcopy(self._user_config.get(key) or {})
        return copy.deepcopy(self._effective_config.get(key) or {})

    def _load_selected_profile(self) -> None:
        self._loading_profile = True
        key = self._selected_workspace_key()
        section = self._profile_section(key)
        if not section and key != 'default':
            section = self._profile_section('default')
        self._set_table_entries(
            self.host_to_container_table,
            section.get('host_to_container', []),
            host_first=True,
        )
        self._set_table_entries(
            self.container_to_host_table,
            section.get('container_to_host', []),
            host_first=False,
        )
        self._loading_profile = False
        self._update_preview()

    def _store_current_profile(self) -> bool:
        if getattr(self, '_loading_profile', False):
            return False
        key = self._selected_workspace_key()
        if not key:
            return False
        try:
            section = self._current_section()
        except ValueError:
            return False
        self._user_config[key] = section
        return True

    def _set_table_entries(
        self,
        table: QTableWidget,
        entries: list[dict],
        *,
        host_first: bool,
    ) -> None:
        table.blockSignals(True)
        table.setRowCount(0)
        for entry in entries or []:
            if not isinstance(entry, dict):
                continue
            host = str(entry.get('host') or '').strip()
            container = str(entry.get('container') or '').strip()
            if not host or not container:
                continue
            if host_first:
                self._add_row(table, host, container)
            else:
                self._add_row(table, container, host)
        table.blockSignals(False)

    def _add_row(
        self,
        table: QTableWidget,
        first: str = '',
        second: str = '',
    ) -> None:
        row = table.rowCount()
        table.insertRow(row)
        table.setItem(row, 0, QTableWidgetItem(first))
        table.setItem(row, 1, QTableWidgetItem(second))
        self._update_preview()

    def _remove_selected_rows(self, table: QTableWidget) -> None:
        rows = {index.row() for index in table.selectedIndexes()}
        for row in sorted(rows, reverse=True):
            table.removeRow(row)
        self._update_preview()

    def _table_entries(
        self,
        table: QTableWidget,
        *,
        host_first: bool,
    ) -> list[dict[str, str]]:
        entries: list[dict[str, str]] = []
        for row in range(table.rowCount()):
            first_item = table.item(row, 0)
            second_item = table.item(row, 1)
            first = first_item.text().strip() if first_item else ''
            second = second_item.text().strip() if second_item else ''
            if not first and not second:
                continue
            if not first or not second:
                raise ValueError('Every docker cp row needs both paths.')
            host, container = (first, second) if host_first else (second, first)
            entries.append({'host': host, 'container': container})
        return entries

    def _current_section(self) -> dict[str, list[dict[str, str]]]:
        return {
            'host_to_container': self._table_entries(
                self.host_to_container_table,
                host_first=True,
            ),
            'container_to_host': self._table_entries(
                self.container_to_host_table,
                host_first=False,
            ),
        }

    def _update_preview(self) -> None:
        key = self._selected_workspace_key()
        try:
            section = self._current_section()
        except ValueError:
            self.preview.setPlainText(
                'Complete both paths in each row to preview commands.'
            )
            return
        lines = [f'Workspace: {key or "default"}']
        for entry in section['host_to_container']:
            lines.append(
                f'docker cp {entry["host"]} <container>:{entry["container"]}'
            )
        for entry in section['container_to_host']:
            lines.append(
                f'docker cp <container>:{entry["container"]} {entry["host"]}'
            )
        if len(lines) == 1:
            lines.append('No docker cp commands configured for this profile.')
        self.preview.setPlainText('\n'.join(lines))
        self._store_current_profile()

    def docker_cp_config(self) -> dict[str, dict[str, list[dict]]]:
        self._store_current_profile()
        return copy.deepcopy(self._user_config)

    def accept(self):
        key = self._selected_workspace_key()
        if not key:
            popups.warning(
                self,
                'Docker cp Paths',
                'Select a workspace before saving.',
            )
            return
        try:
            section = self._current_section()
        except ValueError as exc:
            popups.warning(self, 'Docker cp Paths', str(exc))
            return
        self._user_config[key] = section
        self._store_current_profile()
        super().accept()


class DockerCpPathDialog(QDialog):
    """Collect one docker cp mapping with file pickers where available."""

    def __init__(
        self,
        *,
        host_first: bool,
        host_start_path: str | Path | None = None,
        container_path: str,
        container_options_provider: Callable[[], list[tuple[str, str]]] | None = None,
        container_path_provider: Callable[[str, str], str] | None = None,
        parent: QWidget | None = None,
    ):
        super().__init__(parent)
        self._host_first = host_first
        self._host_start_path = (
            Path(host_start_path).expanduser()
            if host_start_path
            else Path.home()
        )
        self._container_options_provider = container_options_provider
        self._container_path_provider = container_path_provider
        self.setWindowTitle(
            'Add Host to Container Path'
            if host_first
            else 'Add Container to Host Path'
        )

        root = QVBoxLayout(self)
        form = QFormLayout()
        form.setFieldGrowthPolicy(QFormLayout.AllNonFixedFieldsGrow)

        self.host_path_edit = QLineEdit()
        self.host_path_edit.setPlaceholderText('Select an existing host file')
        self._configure_path_edit(self.host_path_edit)
        host_row = QHBoxLayout()
        host_row.addWidget(self.host_path_edit, 1)
        host_browse = QPushButton('Browse')
        host_browse.clicked.connect(self._browse_host_path)
        host_row.addWidget(host_browse)

        self.container_path_edit = QLineEdit(container_path)
        self.container_path_edit.setPlaceholderText('Container file path')
        self._configure_path_edit(self.container_path_edit)
        container_row = QHBoxLayout()
        container_row.addWidget(self.container_path_edit, 1)
        container_browse = QPushButton('Browse')
        container_browse.clicked.connect(self._browse_container_path)
        container_row.addWidget(container_browse)
        default_button = QPushButton('Default')
        default_button.clicked.connect(
            lambda _checked=False: self.container_path_edit.setText(
                container_path
            )
        )
        container_row.addWidget(default_button)

        if host_first:
            form.addRow('Host source file:', host_row)
            form.addRow('Container destination:', container_row)
        else:
            form.addRow('Container source:', container_row)
            form.addRow('Host destination file:', host_row)

        root.addLayout(form)
        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        root.addWidget(buttons)
        self._fit_to_path_texts()

    def _configure_path_edit(self, edit: QLineEdit) -> None:
        edit.setMinimumWidth(520)
        edit.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        edit.textChanged.connect(lambda _text: self._fit_to_path_texts())

    def _fit_to_path_texts(self) -> None:
        metrics = self.fontMetrics()
        longest = max(
            (
                self.host_path_edit.text(),
                self.container_path_edit.text(),
                self.host_path_edit.placeholderText(),
                self.container_path_edit.placeholderText(),
            ),
            key=lambda text: _text_width(metrics, text),
        )
        desired = _text_width(metrics, longest) + 360
        width = min(max(760, desired), 1400)
        self.setMinimumWidth(width)
        if self.width() < width:
            self.resize(width, max(self.height(), self.sizeHint().height()))

    def _browse_host_path(self) -> None:
        current = self.host_path_edit.text().strip()
        start = str(self._host_browse_start(current, self._host_start_path))
        selected, _filter = QFileDialog.getOpenFileName(
            None,   # top-level: moves independently
            'Select Host File',
            start,
        )
        if selected:
            self.host_path_edit.setText(selected)

    @staticmethod
    def _host_browse_start(current: str, default_start: Path) -> Path:
        if current:
            parent = Path(current).expanduser().parent
            if parent.is_dir():
                return parent.resolve()
        start = Path(default_start).expanduser()
        if start.is_file():
            start = start.parent
        if start.is_dir():
            return start.resolve()
        return Path.home()

    def _browse_container_path(self) -> None:
        if self._container_options_provider and self._container_path_provider:
            dialog = DockerCpContainerSelectDialog(
                self._container_options_provider(),
                None,   # top-level: moves independently
            )
            if dialog.exec_() != QDialog.Accepted:
                return
            container_ref = dialog.container_ref()
            if container_ref:
                selected = self._container_path_provider(
                    container_ref,
                    self.container_path_edit.text().strip(),
                )
                if selected:
                    self.container_path_edit.setText(selected)
                return

        selected, _filter = QFileDialog.getOpenFileName(
            None,   # top-level: moves independently
            'Select Container File',
            self._container_browse_start(),
        )
        if selected:
            self.container_path_edit.setText(
                self._container_path_from_selection(Path(selected))
            )

    @staticmethod
    def _container_browse_start(workspace_name: str = '') -> str:
        preferred = Path(DockerCpConfigDialog._default_container_path(workspace_name))
        candidates = [
            preferred,
            Path.home() / 'ros_ws' / preferred,
        ]
        for candidate in candidates:
            if candidate.is_file():
                return str(candidate.resolve())
            if candidate.parent.is_dir():
                return str(candidate.parent.resolve())
        return str(Path.home())

    @staticmethod
    def _container_path_from_selection(path: Path) -> str:
        suffix = Path(DockerCpConfigDialog.CONTAINER_CONFIG_SUFFIX)
        parts = path.parts
        suffix_parts = suffix.parts
        for index in range(0, len(parts) - len(suffix_parts)):
            if parts[index + 1:index + 1 + len(suffix_parts)] == suffix_parts:
                workspace = parts[index]
                return f'{workspace}/{DockerCpConfigDialog.CONTAINER_CONFIG_SUFFIX}'
        return str(path)

    def paths(self) -> tuple[str, str]:
        host = self.host_path_edit.text().strip()
        container = self.container_path_edit.text().strip()
        return (host, container) if self._host_first else (container, host)

    def accept(self) -> None:
        host = self.host_path_edit.text().strip()
        container = self.container_path_edit.text().strip()
        if not host or not container:
            popups.warning(
                self,
                'Docker cp Paths',
                'Choose both the host file and container path.',
            )
            return
        host_path = Path(os.path.expanduser(os.path.expandvars(host)))
        if not host_path.is_file():
            popups.warning(
                self,
                'Docker cp Paths',
                'Choose an existing host file.',
            )
            return
        super().accept()


class DockerCpContainerSelectDialog(QDialog):
    """Choose a running container for container-side path setup."""

    def __init__(
        self,
        options: list[tuple[str, str]],
        parent: QWidget | None = None,
    ):
        super().__init__(parent)
        self.setWindowTitle('Select Setup Container')
        self.resize(520, 140)

        root = QVBoxLayout(self)
        root.addWidget(QLabel('Container used to browse or verify paths:'))
        self.container_combo = QComboBox()
        for label, ref in options or []:
            clean_ref = str(ref or '').strip()
            if clean_ref:
                self.container_combo.addItem(str(label or clean_ref), clean_ref)
        root.addWidget(self.container_combo)

        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        root.addWidget(buttons)

    def container_ref(self) -> str:
        return str(self.container_combo.currentData() or '').strip()

    def accept(self) -> None:
        if not self.container_ref():
            popups.warning(
                self,
                'Docker cp Paths',
                'Select a running container or type the path manually.',
            )
            return
        super().accept()


class DockerCpContainerPathDialog(QDialog):
    """Browse existing container paths while allowing arbitrary destinations."""

    def __init__(
        self,
        *,
        container_ref: str,
        start_path: str,
        list_provider: Callable[..., object],
        parent: QWidget | None = None,
    ):
        super().__init__(parent)
        self._container_ref = container_ref
        self._list_provider = list_provider
        self._refresh_generation = 0
        self.setWindowTitle('Select Container File')
        self.resize(900, 560)

        root = QVBoxLayout(self)
        root.addWidget(QLabel(f'Container: {container_ref}'))

        path_row = QHBoxLayout()
        self.path_edit = QLineEdit(start_path)
        self.path_edit.setMinimumWidth(620)
        self.path_edit.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        path_row.addWidget(self.path_edit, 1)
        up_button = QPushButton('Up')
        up_button.clicked.connect(self._go_up)
        path_row.addWidget(up_button)
        refresh_button = QPushButton('Refresh')
        refresh_button.clicked.connect(self._refresh)
        path_row.addWidget(refresh_button)
        root.addLayout(path_row)

        self.entries = QListWidget()
        self.entries.itemDoubleClicked.connect(self._activate_item)
        root.addWidget(self.entries, 1)

        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        root.addWidget(buttons)

        self._refresh()

    def selected_path(self) -> str:
        return self.path_edit.text().strip()

    def _refresh(self) -> None:
        self._refresh_generation += 1
        generation = self._refresh_generation
        self.entries.clear()
        loading = QListWidgetItem('Loading container paths…')
        loading.setForeground(QColor('gray'))
        loading.setFlags(loading.flags() & ~Qt.ItemIsEnabled)
        self.entries.addItem(loading)

        def apply(entries: list[dict[str, object]]) -> None:
            if generation != self._refresh_generation:
                return
            self._apply_entries(entries)

        try:
            result = self._list_provider(
                self._container_ref,
                self.path_edit.text().strip(),
                apply,
            )
        except TypeError:
            # Compatibility for simple synchronous providers used by callers
            # that do not touch Docker (and by older third-party tests).
            result = self._list_provider(
                self._container_ref,
                self.path_edit.text().strip(),
            )
        if result is not None:
            apply(result)

    def _apply_entries(self, entries: list[dict[str, object]]) -> None:
        self.entries.clear()
        for entry in entries:
            error = str(entry.get('error') or '').strip()
            if error:
                item = QListWidgetItem(error)
                item.setForeground(QColor('firebrick'))
                item.setFlags(item.flags() & ~Qt.ItemIsEnabled)
                self.entries.addItem(item)
                continue
            path = str(entry.get('path') or '').strip()
            if not path:
                continue
            is_dir = bool(entry.get('is_dir'))
            name = str(entry.get('name') or Path(path).name or path)
            label = f'[dir] {name}' if is_dir else name
            item = QListWidgetItem(label)
            item.setData(Qt.UserRole, {'path': path, 'is_dir': is_dir})
            self.entries.addItem(item)
        if self.entries.count() == 0:
            item = QListWidgetItem('No files found in this directory.')
            item.setForeground(QColor('gray'))
            item.setFlags(item.flags() & ~Qt.ItemIsEnabled)
            self.entries.addItem(item)

    def _activate_item(self, item: QListWidgetItem) -> None:
        data = item.data(Qt.UserRole) or {}
        path = str(data.get('path') or '').strip()
        if not path:
            return
        self.path_edit.setText(path)
        if bool(data.get('is_dir')):
            self._refresh()

    def _go_up(self) -> None:
        current = self.path_edit.text().strip() or '/'
        parent = str(Path(current).parent)
        self.path_edit.setText(parent if parent else '/')
        self._refresh()


class WorkspaceMatchDialog(QDialog):
    """Edit image-to-workspace compatibility profile entries."""

    def __init__(
        self,
        images: list[str],
        workspaces: list[str],
        matches: dict[str, list[str]],
        parent=None,
    ):
        super().__init__(parent)
        self.setWindowTitle('Workspace Matches')
        self.resize(520, 460)
        self._matches = {
            image: list(dict.fromkeys(values))
            for image, values in matches.items()
        }
        self._checkboxes: dict[str, QCheckBox] = {}

        layout = QVBoxLayout(self)
        form = QFormLayout()
        self.image_combo = QComboBox()
        for image in images:
            self.image_combo.addItem(image, image)
        self.image_combo.currentIndexChanged.connect(self._load_image)
        form.addRow('Docker image:', self.image_combo)
        layout.addLayout(form)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        content = QWidget()
        self.checkbox_layout = QVBoxLayout(content)
        self._add_checkbox('Docker image default', 'Docker image default')
        for workspace in workspaces:
            self._add_checkbox(workspace, workspace)
        self.checkbox_layout.addStretch(1)
        scroll.setWidget(content)
        layout.addWidget(scroll)

        buttons = QDialogButtonBox(
            QDialogButtonBox.Save | QDialogButtonBox.Cancel
        )
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)
        self._load_image()

    def _add_checkbox(self, label: str, value: str) -> None:
        checkbox = QCheckBox(label)
        checkbox.stateChanged.connect(self._store_current_image)
        self._checkboxes[value] = checkbox
        self.checkbox_layout.addWidget(checkbox)

    def _current_image(self) -> str:
        return str(self.image_combo.currentData() or '').strip()

    def _store_current_image(self) -> None:
        image = self._current_image()
        if not image:
            return
        self._matches[image] = [
            value
            for value, checkbox in self._checkboxes.items()
            if checkbox.isChecked()
        ]

    def _load_image(self) -> None:
        image = self._current_image()
        selected = set(self._matches.get(image, []))
        for value, checkbox in self._checkboxes.items():
            checkbox.blockSignals(True)
            checkbox.setChecked(value in selected)
            checkbox.blockSignals(False)

    def accept(self) -> None:
        self._store_current_image()
        super().accept()

    def matches(self) -> dict[str, list[str]]:
        return copy.deepcopy(self._matches)


# Idle (API listening, nobody working) is a calm light blue; a client that
# declared presence turns the halo green, which reads at a glance on the dock
# far better than the brightness difference alone.
REMOTE_ICON_GLOW_COLOR = QColor(120, 200, 255)
REMOTE_ICON_GLOW_COLOR_IN_USE = QColor(80, 230, 120)
REMOTE_ICON_GLOW_TICK_MS = 50
REMOTE_ICON_GLOW_PULSE_S = 1.2
REMOTE_ICON_GLOW_IDLE = 0.7  # API listening, nobody declared presence
REMOTE_ICON_GLOW_IN_USE = 1.0  # a client declared presence (POST /presence)
REMOTE_ICON_GLOW_PULSE_MIN = 0.15
REMOTE_ICON_GLOW_PULSE_MAX = 1.0
REMOTE_ICON_GLOW_LEVELS = 24
REMOTE_ICON_GLOW_MARGIN = 0.18
REMOTE_ICON_GLOW_RINGS = 6
REMOTE_ICON_GLOW_EXTENSION_VERSION = 4


def remote_glow_icon(
    base: QIcon,
    intensity: float,
    size: int = 256,
    color: QColor | None = None,
) -> QIcon:
    """Return ``base`` surrounded by a light-blue halo of the given intensity.

    ``intensity`` runs from 0 (no halo) to 1 (full halo).  The halo is built
    from progressively larger, fainter copies of the icon silhouette tinted
    with :data:`REMOTE_ICON_GLOW_COLOR`, so it hugs the icon outline instead
    of being a plain disc.
    """
    intensity = max(0.0, min(1.0, float(intensity)))
    source = base.pixmap(size, size)
    if source.isNull():
        return base
    inner = source.width()
    margin = int(round(inner * REMOTE_ICON_GLOW_MARGIN))
    outer = inner + 2 * margin

    silhouette = QPixmap(source.size())
    silhouette.fill(Qt.transparent)
    painter = QPainter(silhouette)
    painter.drawPixmap(0, 0, source)
    painter.setCompositionMode(QPainter.CompositionMode_SourceIn)
    painter.fillRect(silhouette.rect(), color or REMOTE_ICON_GLOW_COLOR)
    painter.end()

    canvas = QPixmap(outer, outer)
    canvas.fill(Qt.transparent)
    painter = QPainter(canvas)
    painter.setRenderHint(QPainter.SmoothPixmapTransform, True)
    for ring in range(REMOTE_ICON_GLOW_RINGS, 0, -1):
        fraction = ring / REMOTE_ICON_GLOW_RINGS
        grow = int(round(margin * fraction))
        painter.setOpacity(intensity * 0.55 * (1.0 - fraction) ** 1.5 + intensity * 0.08)
        painter.drawPixmap(
            margin - grow,
            margin - grow,
            inner + 2 * grow,
            inner + 2 * grow,
            silhouette,
        )
    painter.setOpacity(1.0)
    painter.drawPixmap(margin, margin, source)
    painter.end()
    return QIcon(canvas)


class MainWindow(QMainWindow):
    def __init__(
        self,
        verbosity: int = 1,
        remote_control: Optional[dict] = None,
    ):
        super().__init__()
        configure_maximizable_window(self)

        # The desktop session is stable for the lifetime of the GUI. Cache it
        # once so every window operation makes the same Xorg/Wayland choice.
        self._desktop_session_type = desktop_session_type()
        self._is_wayland_session = self._desktop_session_type == 'wayland'
        self._is_x11_session = self._desktop_session_type == 'x11'

        try:
            value = int(verbosity)
        except (TypeError, ValueError):
            value = 1
        self._verbosity = max(1, min(3, value))

        # Remote control must exist before any button visual is set so the
        # event hooks can run safely during construction.
        self.remote_control: RemoteControlServer | None = None
        self._remote_invoker: GuiInvoker | None = None
        remote_control_config = CONFIG.get('remote_control')
        self._remote_control_settings = remote_control_settings(
            remote_control_config,
            remote_control,
        )
        if (
            self._remote_control_settings.get('enabled')
            and not self._remote_control_settings.get('_enabled_source')
        ):
            self._remote_control_settings['_enabled_source'] = (
                'remote_control.enabled in gui_settings.yaml'
            )
        self._remote_control_action: QAction | None = None
        self._remote_icon_timer: QTimer | None = None
        self._remote_icon_base: QIcon | None = None
        self._remote_icon_cache: dict[tuple[int, int], QIcon] = {}
        self._remote_icon_level: tuple[int, int] | None = None
        self._remote_icon_pulse_started = 0.0
        self._remote_app_glow: GnomeAppGlow | None = None
        self._remote_client_names: set[str] = set()
        self._robot_race_action: QAction | None = None
        self._robot_race_enabled = _robot_race_is_enabled()

        window_cfg = CONFIG['window']
        self.setWindowTitle(window_cfg['title'])
        self._restore_window_state(window_cfg)

        self._killing = False
        # tabs whose container is still being stopped after the client exited
        self._stopping_tab_keys: set[str] = set()
        self._stopping_tab_generations: dict[str, int | None] = {}
        self._last_search = ''
        self._yaml_path = None
        self._custom_counter = 0
        self._timers_cfg = CONFIG['timers']
        self._images_cfg = CONFIG['images']
        saved_selections = CONFIG.get('selections', {})
        self._saved_selections = (
            saved_selections if isinstance(saved_selections, dict) else {}
        )
        self._image_profiles = self._normalize_image_profiles(
            self._images_cfg.get('profiles', [])
        )
        self._workspace_warning_cfg = CONFIG.get(
            'workspace_mismatch_warning',
            {},
        )
        self._workspace_mismatch_session_exceptions = (
            self._normalize_workspace_mismatch_exceptions(
                self._workspace_warning_cfg.get('silenced_exceptions', [])
            )
        )
        self._remembered_image = str(
            self._saved_selections.get('image', '') or ''
        ).strip()
        self._selected_image = (
            self._remembered_image or self._images_cfg.get('default', '')
        )
        self._image_choices: list[str] = []
        self._worlds_cfg = CONFIG['worlds']
        self._default_world = self._worlds_cfg.get('default', 'moelk_tables')
        self._selected_world = str(
            self._saved_selections.get('world', '') or self._default_world
        ).strip()
        self._scripts_dir = PROJECT_ROOT / 'scripts'
        self._script_choices: list[str] = []
        self._script_active_tab_key: str | None = None
        self._roscore_container_name = 'mobipick-roscore'
        self._roscore_running_cached = False
        self._roscore_stopping = False
        self._roscore_last_start_ts: float | None = None
        self._ros_cfg = CONFIG.get('ros', {})
        configured_master = self._normalize_ros_master_uri(
            self._ros_cfg.get('remote_master_uri', '')
        )
        self._remote_master_uri_value = (
            configured_master or 'http://mobipick-os-sensor:11311'
        )
        self._remote_ros_service = str(
            self._ros_cfg.get('remote_service', 'mobipick_remote_cmd')
        ).strip() or 'mobipick_remote_cmd'
        remote_default = self._ros_cfg.get(
            'remote_enabled_by_default',
            False,
        )
        if isinstance(remote_default, str):
            self._remote_master_enabled_value = (
                remote_default.strip().lower() in {'1', 'true', 'yes', 'on'}
            )
        else:
            self._remote_master_enabled_value = bool(remote_default)
        self._terminal_cfg = CONFIG.get('terminal', {})
        drop_to_host_user_default = self._terminal_cfg.get('drop_to_host_user', True)
        if drop_to_host_user_default is None:
            self._terminal_drop_to_host_user_default = True
        elif isinstance(drop_to_host_user_default, str):
            lowered = drop_to_host_user_default.strip().lower()
            self._terminal_drop_to_host_user_default = lowered not in {'0', 'false', 'no', 'off'}
        else:
            self._terminal_drop_to_host_user_default = bool(drop_to_host_user_default)
        self._terminal_launcher_template = str(self._terminal_cfg.get('launcher', 'gnome-terminal --wait --title "{title}" -- bash -lc "{command}"'))
        self._terminal_title = str(self._terminal_cfg.get('title', 'Mobipick Terminal'))
        self._terminal_container_prefix = str(self._terminal_cfg.get('container_prefix', 'mobipick-terminal'))
        self._terminal_proc: QProcess | None = None
        self._terminal_container_name: str | None = None
        self._terminal_exec_id: str | None = None
        self._terminal_running_cached = False
        self._terminal_stopping = False
        self._terminal_stream_tab_key: str | None = None
        self._terminal_stream_counter = 0
        self._project_root = PROJECT_ROOT
        self._workspace_load_error = ''
        workspace_registry = WorkspaceRegistry(
            container_workspace_root=(
                Path(
                    CONFIG['process']['qprocess_env'][
                        'MOBIPICK_HOST_HOME'
                    ]
                )
                / 'ros_ws'
            ),
        )
        try:
            workspace_registry.load()
        except Exception as exc:
            self._workspace_load_error = (
                f'Failed to load workspace registry '
                f'{workspace_registry.path}: {exc}'
            )
        self._workspace_registry = workspace_registry
        self._empty_workspace_dir = (
            self._workspace_registry.path.parent / 'empty_workspace'
        )
        try:
            self._empty_workspace_dir.mkdir(parents=True, exist_ok=True)
        except OSError:
            self._empty_workspace_dir = PROJECT_ROOT / 'empty_workspace'
        self._workspace_dialog: WorkspaceManagerDialog | None = None
        self._setup_wizard_dialog: ImageSetupWizard | None = None
        self._setup_wizard_process_tabs: list[ProcessTab] = []
        self._setup_wizard_auto_scheduled = False
        self._docker_cp_config = load_docker_cp_config(
            self._workspace_docker_cp_config_path()
        )
        self._docker_container_records_cache: list[dict[str, str]] = []
        self._synced_container_refs: set[str] = set()
        self._toggle_states: dict[str, str] = {}
        # Remote-control readiness: when a button left 'red' and when its
        # configured startup estimate (auto-launch duration_seconds) elapses.
        self._button_started_at: dict[str, float] = {}
        self._button_ready_at: dict[str, float] = {}
        self._button_ready_timers: dict[str, QTimer] = {}
        self._last_log_origin: dict[str, str] = {}
        self._gui_log_color = str(CONFIG['log'].get('gui_log_color', '#ff00ff'))
        self._command_log_color = str(CONFIG['log'].get('command_log_color', '#4da3ff'))
        self._bug_report_dialog: BugReportDialog | None = None
        self._documentation_dialog: DocumentationDialog | None = None
        self._config_paths_dialog: QDialog | None = None
        self._config_path_contents_dialog: QDialog | None = None
        self._view_actions: dict[str, QAction] = {}
        self._active_menu_tooltip_action: QAction | None = None
        self._create_menu_bar()

        # sim state
        self._sim_container_name = 'mobipick-run'
        self._xhost_sources: set[str] = set()
        self._xhost_principal: str | None = None
        self._display_warnings_logged: set[str] = set()
        self._sim_running_cached = False  # event driven sim state

        self.tasks: dict[str, ProcessTab] = {}
        self._log_files: LogFileManager | None = None
        self._log_files_timer: QTimer | None = None
        self._log_files_error: str | None = None
        self._init_log_files()
        self._bg_procs: list[QProcess] = []
        self._async_tasks = AsyncTaskRunner(self)
        self._cleanup_done = False
        self._exit_in_progress = False
        self._exit_dialog: Optional[QMessageBox] = None
        self._docker_stop_timeout = self._normalize_stop_timeout(CONFIG['exit'].get('docker_stop_timeout'))
        self._ros_shutdown_grace_s = self._normalize_grace(
            CONFIG['exit'].get('ros_shutdown_grace_s'), 20.0
        )
        self._ros_shutdown_grace_exit_s = self._normalize_grace(
            CONFIG['exit'].get('ros_shutdown_grace_exit_s'), 5.0
        )
        self._remote_ros_cleanup_pending = False
        self._button_layout = load_button_layout(
            self._workspace_button_config_path()
        )
        self._load_option_rules()
        self._launch_plan = load_launch_sequence_plan(
            self._workspace_button_config_path(),
            self._workspace_launch_config_path(),
        )
        self._launch_retry_ms = max(0, int(self._launch_plan.get('retry_delay_ms', 750) or 0))
        self._launch_max_retry = max(0, int(self._launch_plan.get('max_retry_attempts', 6) or 0))
        self._button_widgets: dict[str, QPushButton] = {}
        self._config_buttons: dict[str, dict] = {}
        self._config_button_order: list[str] = []
        self._active_config_button_configs: dict[str, dict] = {}
        self._retired_config_button_keys: set[str] = set()
        self._auto_launch_running = False
        self._auto_launch_stopping = False
        self._auto_launch_timers: list[QTimer] = []
        self._auto_launch_active_keys: list[str] = []
        self._auto_launch_ready_keys: set[str] = set()
        self._auto_launch_blocked_keys: set[str] = set()
        self._auto_launch_schedule: dict[str, tuple[float, float, bool]] = {}
        self._auto_launch_progress: AutoLaunchProgressWindow | None = None
        self._auto_launch_run_count = 0
        self._window_layout_cfg = CONFIG.get('window_layout', {})
        raw_auto_apply = self._window_layout_cfg.get('auto_apply', True)
        if isinstance(raw_auto_apply, str):
            self._window_layout_auto_apply = raw_auto_apply.strip().lower() not in {'0', 'false', 'no', 'off'}
        else:
            self._window_layout_auto_apply = bool(raw_auto_apply)
        self._window_layout_path_template = (
            self._window_layout_cfg.get('state_file') or str(WINDOW_LAYOUT_FILE)
        )
        self._window_layout_path = self._workspace_window_layout_path()
        self._window_layout_delay_ms = self._compute_window_layout_delay_ms()
        self._window_layout_manager = WindowLayoutManager(
            state_file=self._window_layout_path,
            log_info=lambda msg: self._async_tasks.post(
                lambda value=msg: self._log_info(value)
            ),
            log_warning=lambda msg: self._async_tasks.post(
                lambda value=msg: self._append_gui_html(
                    'log', f'<i>{html.escape(value)}</i>'
                )
            ),
            log_debug=lambda msg: self._async_tasks.post(
                lambda value=msg: self._console_log(3, value)
            ),
            apply_delay_ms=self._window_layout_delay_ms,
            on_applied=lambda count: self._async_tasks.post(
                lambda value=count: self._remote_emit(
                    'window_layout_applied', windows=int(value)
                )
            ),
        )
        self._window_layout_task_active = False
        main_window_title = self.windowTitle()
        self._async_tasks.submit(
            lambda: self._window_layout_manager.record_baseline(
                exclude_titles={main_window_title}
            )
        )
        self._window_attention_suppression_deadline = 0.0
        self._window_attention_timer = QTimer(self)
        self._window_attention_timer.setInterval(100)
        self._window_attention_timer.setTimerType(Qt.PreciseTimer)
        self._window_attention_timer.timeout.connect(
            self._suppress_managed_window_attention
        )
        self._window_layout_dialog: QDialog | None = None
        headless_cfg = CONFIG.get('headless', {})
        saved_headless = self._saved_selections.get('headless')
        # what the user ticked (persisted); _headless_mode is the effective value
        # (the choice, but never on with a remote ROS master: sim only)
        self._headless_sim_choice = bool(
            saved_headless if isinstance(saved_headless, bool)
            else (headless_cfg or {}).get('enabled_by_default', False)
        )
        self._headless_mode = bool(
            self._headless_sim_choice and not self._remote_master_enabled_value
        )
        self._recording_cfg = CONFIG.get('recording', {})
        self._recording_default_checked = bool(
            self._recording_cfg.get('enabled_by_default', False)
        )
        self._recording_remember_output_dir = bool(
            self._recording_cfg.get('remember_output_dir', False)
        )
        self._recording_show_control_window = bool(
            self._recording_cfg.get('show_control_window', True)
        )
        try:
            self._recording_speedup = max(1.0, float(self._recording_cfg.get('speedup', 1.0) or 0))
        except (TypeError, ValueError):
            self._recording_speedup = 1.0
        self._recording_output_root = self._resolve_recording_output_root()
        self._recording_workspace_name = self._normalize_workspace_name(self._recording_cfg.get('workspace_name'))
        active_workspace = self._workspace_registry.active_workspace()
        if active_workspace:
            self._recording_workspace_name = active_workspace.name
        self._screen_resolution = ''
        self._recording_counter = self._load_recording_counter()
        self._recording_resolutions = self._load_recording_resolutions()
        self._recording_default_resolution = self._select_default_resolution()
        self._recording_start_timer: QTimer | None = None
        self._recording_proc: QProcess | None = None
        self._recording_session: dict | None = None
        self._recording_window: QDialog | None = None
        self._recording_stop_button: QPushButton | None = None
        self._recording_pause_button: QPushButton | None = None
        self._recording_export_procs: list[QProcess] = []
        self._recording_path_label: QLabel | None = None
        self._recording_indicator_timer: QTimer | None = None
        self._recording_indicator_on = False

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)

        workspace_row = FlowLayout()
        workspace_row.addWidget(QLabel('ROS 1 workspace:'))
        self.workspace_combo = QComboBox()
        _configure_shrinkable_combo(self.workspace_combo, minimum_chars=16)
        self.workspace_combo.currentIndexChanged.connect(
            self._on_workspace_changed
        )
        workspace_row.addWidget(self.workspace_combo)
        self.manage_workspaces_button = QPushButton('Configure Workspaces')
        self.manage_workspaces_button.clicked.connect(
            self._open_workspace_manager
        )
        workspace_row.addWidget(self.manage_workspaces_button)
        root.addLayout(workspace_row)

        self.ros_master_controls = QWidget()
        ros_master_row = FlowLayout(self.ros_master_controls)
        self.remote_master_checkbox = QCheckBox('Use remote ROS master')
        self.remote_master_checkbox.setChecked(
            self._remote_master_enabled_value
        )
        self.remote_master_checkbox.setToolTip(
            'Run ROS tool containers with host networking and connect them '
            'to the selected external ROS 1 master.'
        )
        ros_master_row.addWidget(self.remote_master_checkbox)
        ros_master_row.addWidget(QLabel('ROS_MASTER_URI:'))
        self.remote_master_input = QLineEdit(
            self._remote_master_uri_value
        )
        self.remote_master_input.setPlaceholderText(
            'http://mobipick-os-sensor:11311'
        )
        self.remote_master_input.setEnabled(
            self._remote_master_enabled_value
        )
        self.remote_master_input.setToolTip(
            'ROS 1 master used by RViz, RQt, scripts, terminals, and custom '
            'commands while remote mode is enabled.'
        )
        ros_master_row.addWidget(self.remote_master_input)
        self.clean_stale_ros_nodes_button = QPushButton(
            'Clean stale ROS nodes'
        )
        self.clean_stale_ros_nodes_button.setToolTip(
            'Remove unreachable node registrations from the remote ROS '
            'master after a fast stop.'
        )
        self.clean_stale_ros_nodes_button.setEnabled(False)
        self.clean_stale_ros_nodes_button.clicked.connect(
            self._run_remote_ros_cleanup
        )
        ros_master_row.addWidget(self.clean_stale_ros_nodes_button)
        root.addWidget(self.ros_master_controls)
        self.remote_master_checkbox.toggled.connect(
            self._on_remote_master_toggled
        )
        self.remote_master_input.editingFinished.connect(
            self._on_remote_master_uri_edited
        )

        # top controls
        top = FlowLayout()
        self._top_controls_layout = top
        self.roscore_button = QPushButton()
        _configure_expanding_toolbar_button(self.roscore_button)
        self.roscore_button.clicked.connect(self._on_roscore_toggle_clicked)
        self.roscore_button.setToolTip(
            'Start or stop the local ROS 1 master container used by the other buttons'
        )
        top.addWidget(self.roscore_button)
        self._button_widgets['roscore'] = self.roscore_button

        self._build_configurable_buttons(top)

        self.terminal_button = QPushButton()
        _configure_expanding_toolbar_button(self.terminal_button)
        self.terminal_button.clicked.connect(self._on_terminal_toggle_clicked)
        self.terminal_button.setToolTip(
            'Open or close an interactive terminal inside the ROS tool container'
        )
        top.addWidget(self.terminal_button)
        self._button_widgets['terminal'] = self.terminal_button

        self.terminal_root_checkbox = QCheckBox('Run as root')
        self.terminal_root_checkbox.setToolTip('When checked, new terminals run as root inside the container.')
        self.terminal_root_checkbox.setChecked(not self._terminal_drop_to_host_user_default)
        top.addWidget(self.terminal_root_checkbox)

        self.fast_stop_checkbox = QCheckBox('Fast stop')
        self.fast_stop_checkbox.setChecked(False)
        self.fast_stop_checkbox.setToolTip(
            'Skip the ROS node-unregistration grace period when stopping '
            'containers. Slow stop is the default. Stopping the local '
            'roscore always uses fast stop.'
        )
        top.addWidget(self.fast_stop_checkbox)

        spacer = QWidget()
        spacer.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        top.addWidget(spacer)
        root.addLayout(top)
        self._populate_workspace_combo()

        self.clear_button = QPushButton('Clear Current Tab')
        self.clear_button.clicked.connect(self.clear_current_tab)

        self.clear_all_button = QPushButton('Clear All Tabs')
        self.clear_all_button.clicked.connect(self.clear_all_tabs)

        self.commit_current_tab_button = QPushButton('Commit Current Tab')
        self.commit_current_tab_button.setToolTip('Create a docker image from the container backing the current tab')
        self.commit_current_tab_button.clicked.connect(self.commit_current_tab)

        self.manage_images_button = QPushButton('Manage Images')
        self.manage_images_button.setToolTip('Remove docker images that match the configured filters')
        self.manage_images_button.clicked.connect(self.manage_images)

        self.setup_wizard_button = QPushButton('Setup Wizard')
        self.setup_wizard_button.setToolTip(
            'Configure first-run setup, host dependencies, workspaces, and images'
        )
        self.setup_wizard_button.clicked.connect(
            lambda _checked=False: self._open_setup_wizard()
        )

        self.build_custom_image_button = QPushButton('Build Custom Image')
        self.build_custom_image_button.setToolTip('Build a host-user development Docker image')
        self.build_custom_image_button.clicked.connect(
            lambda _checked=False: self._open_custom_image_builder()
        )

        self.execute_docker_cp_button = QPushButton('Execute Docker cp')
        self.execute_docker_cp_button.setToolTip('Copy configured paths from the active container to the host')
        self.execute_docker_cp_button.clicked.connect(self.execute_docker_cp_from_container)

        self.window_layout_button = QPushButton('Window Layout')
        self.window_layout_button.setToolTip('Open helper to save window positions for layout replay')
        self.window_layout_button.clicked.connect(self._on_window_layout_clicked)

        self.save_current_button = QPushButton('Save Current Log')
        self.save_current_button.clicked.connect(self.save_current_log)

        self.load_log_button = QPushButton('Load Log')
        self.load_log_button.clicked.connect(self.load_log_file)

        self.save_all_button = QPushButton('Save All Logs')
        self.save_all_button.clicked.connect(self.save_all_logs)

        # actions row
        actions = FlowLayout()

        self.auto_launch_button = QPushButton()
        self.auto_launch_button.clicked.connect(self._on_auto_launch_toggle_clicked)
        auto_launch_tooltip = str(self._launch_plan.get('button', {}).get('tooltip') or '').strip()
        self._auto_launch_base_tooltip = auto_launch_tooltip
        if auto_launch_tooltip:
            self.auto_launch_button.setToolTip(auto_launch_tooltip)
        actions.addWidget(self.auto_launch_button)
        self._button_widgets['auto_launch'] = self.auto_launch_button

        self.headless_checkbox = QCheckBox('Headless')
        self.headless_checkbox.setToolTip(
            'Open no windows: Auto Launch skips the buttons that open one '
            '(RViz, RQt, viewers) and does not arrange windows, and every '
            'button starts with its headless arguments (e.g. the simulator '
            'without the Gazebo window). Buttons pressed by hand still open '
            'their window.'
        )
        self._headless_tooltip = self.headless_checkbox.toolTip()
        self.headless_checkbox.setChecked(self._headless_mode)
        self.headless_checkbox.toggled.connect(self._on_headless_toggled)
        actions.addWidget(self.headless_checkbox)
        MainWindow._refresh_headless_for_target(self)

        self.recording_controls = QWidget()
        recording_row = FlowLayout(self.recording_controls)
        self.record_checkbox = QCheckBox('Record Auto Launch')
        self.record_checkbox.setToolTip(
            'Record the Auto Launch run: screen video plus run logs. '
            'Recording starts after you press Auto Launch and its timeline '
            'and window-layout delay finish.'
        )
        self.record_checkbox.setChecked(self._recording_default_checked)
        self.record_checkbox.toggled.connect(self._on_record_checkbox_toggled)
        recording_row.addWidget(self.record_checkbox)
        self.recording_indicator = QLabel('REC off')
        self.recording_indicator.setMinimumWidth(170)
        self.recording_indicator.setAlignment(Qt.AlignCenter)
        recording_row.addWidget(self.recording_indicator)
        self.recording_options_button = QPushButton('Recording Options')
        self.recording_options_button.clicked.connect(
            self._open_recording_options
        )
        recording_row.addWidget(self.recording_options_button)
        self.record_resolution_combo = QComboBox()
        self.record_resolution_combo.setInsertPolicy(QComboBox.NoInsert)
        self.record_resolution_combo.addItems(self._recording_resolutions)
        remembered_resolution = str(
            self._saved_selections.get('recording_resolution', '') or ''
        ).strip()
        selected_resolution = (
            remembered_resolution
            if remembered_resolution in self._recording_resolutions
            else self._recording_default_resolution
        )
        if selected_resolution in self._recording_resolutions:
            self.record_resolution_combo.setCurrentIndex(
                self._recording_resolutions.index(selected_resolution)
            )
        else:
            self.record_resolution_combo.setCurrentIndex(0)
        self.record_resolution_combo.setToolTip('Select the video resolution used for Auto Launch recording.')
        recording_row.addWidget(self.record_resolution_combo)
        actions.addWidget(self.recording_controls)
        self._update_recording_location_tooltip()
        self._set_recording_indicator(
            'armed' if self.record_checkbox.isChecked() else 'off'
        )

        self.world_combo = QComboBox()
        _configure_shrinkable_combo(self.world_combo)
        world_controls, self.world_label = _labeled_control(
            'world_config:',
            self.world_combo,
        )
        world_description = (
            'World configuration passed to the simulation and world-aware '
            'launch buttons.'
        )
        self.world_combo.setToolTip(world_description)
        self.world_label.setToolTip(world_description)
        actions.addWidget(world_controls)
        self.world_combo.currentIndexChanged.connect(self._on_world_changed)
        self.world_combo.activated.connect(
            lambda _index: self._apply_option_rules(notify=True)
        )

        self.generic_arg_controls = QWidget()
        self._generic_arg_controls_layout = FlowLayout(
            self.generic_arg_controls
        )
        self._generic_arg_inputs: dict[int, QComboBox] = {}
        self.advanced_launch_dialog = QDialog(None)   # top-level: moves independently
        self.advanced_launch_dialog.setWindowTitle('Advanced Launch Options')
        self.advanced_launch_dialog.setMinimumWidth(400)
        advanced_root = QVBoxLayout(self.advanced_launch_dialog)
        self._advanced_empty_label = QLabel(
            'No advanced options are configured. Choose Edit... to add one.'
        )
        self._advanced_empty_label.setWordWrap(True)
        advanced_root.addWidget(self._advanced_empty_label)
        self._advanced_filter = QLineEdit()
        self._advanced_filter.setPlaceholderText(
            'Search options by name, description or value (Esc clears)'
        )
        self._advanced_filter.setClearButtonEnabled(True)
        self._advanced_filter.textChanged.connect(
            lambda _text: MainWindow._apply_advanced_filter(self)
        )
        self._advanced_filter.installEventFilter(self)
        advanced_root.addWidget(self._advanced_filter)
        self._advanced_no_match_label = QLabel('No option matches the search.')
        self._advanced_no_match_label.setVisible(False)
        advanced_root.addWidget(self._advanced_no_match_label)
        # one tab per argument scope, each with its own scroll area and column grid
        self._advanced_tabs = QTabWidget()
        self._advanced_arg_layouts: dict[str, QGridLayout] = {}
        self._advanced_scrolls: dict[str, QScrollArea] = {}
        self._advanced_tab_empty_labels: dict[str, QLabel] = {}
        for scope, title in ADVANCED_SCOPE_TABS:
            grid = QGridLayout()
            grid.setHorizontalSpacing(8)
            grid.setVerticalSpacing(6)
            content = QWidget()
            content.setLayout(grid)
            scroll = QScrollArea()
            scroll.setWidgetResizable(True)
            scroll.setFrameShape(QFrame.NoFrame)
            scroll.setWidget(content)
            empty = QLabel()
            empty.setStyleSheet('color: #777;')
            empty.setVisible(False)
            page = QWidget()
            page_layout = QVBoxLayout(page)
            page_layout.setContentsMargins(4, 4, 4, 4)
            page_layout.addWidget(empty)
            page_layout.addWidget(scroll, 1)
            self._advanced_tabs.addTab(page, title)
            self._advanced_arg_layouts[scope] = grid
            self._advanced_scrolls[scope] = scroll
            self._advanced_tab_empty_labels[scope] = empty
        self._advanced_arg_layout = self._advanced_arg_layouts['shared']
        self._advanced_scroll = self._advanced_scrolls['shared']
        advanced_root.addWidget(self._advanced_tabs, 1)
        advanced_buttons = QDialogButtonBox(QDialogButtonBox.Close)
        edit_advanced_button = advanced_buttons.addButton(
            'Edit...', QDialogButtonBox.ActionRole
        )
        edit_advanced_button.clicked.connect(
            self._open_launch_arguments_dialog
        )
        self._advanced_features_button = advanced_buttons.addButton(
            'Features...', QDialogButtonBox.ActionRole
        )
        self._advanced_features_button.clicked.connect(
            lambda: MainWindow._show_features_dialog(self)
        )
        self._advanced_features_button.setVisible(False)
        self._advanced_preset_label = QLabel('')
        self._advanced_preset_label.setWordWrap(True)
        self._advanced_preset_label.setVisible(False)
        advanced_root.insertWidget(0, self._advanced_preset_label)
        advanced_buttons.rejected.connect(self.advanced_launch_dialog.close)
        advanced_root.addWidget(advanced_buttons)
        actions.addWidget(self.generic_arg_controls)
        self.advanced_launch_button = QPushButton('Advanced Launch Options...')
        self.advanced_launch_button.clicked.connect(
            lambda: MainWindow._show_advanced_launch_dialog(self)
        )
        actions.addWidget(self.advanced_launch_button)
        self.features_button = QPushButton('Features...')
        self.features_button.setToolTip(
            'Switch whole features on or off and load or save presets '
            '(the features file beside the button profile)'
        )
        self.features_button.clicked.connect(
            lambda: MainWindow._show_features_dialog(self)
        )
        self.features_button.setVisible(False)
        actions.addWidget(self.features_button)
        self._refresh_generic_arg_controls()

        self.image_combo = QComboBox()
        _configure_shrinkable_combo(self.image_combo, minimum_chars=16)
        image_controls, self.image_label = _labeled_control(
            'image:',
            self.image_combo,
        )
        actions.addWidget(image_controls)
        self.image_combo.currentIndexChanged.connect(self._on_image_changed)

        root.addLayout(actions)

        self.script_controls = QWidget()
        scripts_row = FlowLayout(self.script_controls)
        scripts_row.addWidget(QLabel('Scripts:'))
        self.script_combo = QComboBox()
        _configure_shrinkable_combo(self.script_combo, minimum_chars=16)
        scripts_row.addWidget(self.script_combo)
        self.refresh_scripts_button = QPushButton('Refresh Scripts')
        self.refresh_scripts_button.clicked.connect(self._on_refresh_scripts_clicked)
        scripts_row.addWidget(self.refresh_scripts_button)
        self.run_script_button = QPushButton('Run Script')
        self.run_script_button.clicked.connect(self._on_run_script_clicked)
        scripts_row.addWidget(self.run_script_button)
        root.addWidget(self.script_controls)

        self.run_script_button.setEnabled(False)
        self.script_combo.setEnabled(False)

        self._ensure_scripts_dir()

        self.image_combo.addItem('Loading images...')
        self.image_combo.setEnabled(False)
        self._load_available_images()

        # custom command row
        self.command_controls = QWidget()
        cmdrow = FlowLayout(self.command_controls)
        self.command_input = QLineEdit()
        self.command_input.setPlaceholderText('Enter custom command, press Enter to run')
        self.command_input.returnPressed.connect(self._on_command_input_return)
        cmdrow.addWidget(self.command_input)

        self.run_command_button = QPushButton('Run Command')
        self.run_command_button.clicked.connect(self._on_run_command_clicked)
        cmdrow.addWidget(self.run_command_button)

        self.stop_custom_button = QPushButton('Stop Command')
        self.stop_custom_button.setEnabled(False)
        self.stop_custom_button.clicked.connect(self._on_stop_custom_clicked)
        cmdrow.addWidget(self.stop_custom_button)

        self.reuse_checkbox = QCheckBox('Run in current custom tab')
        self.reuse_checkbox.setChecked(True)
        cmdrow.addWidget(self.reuse_checkbox)
        root.addWidget(self.command_controls)
        self._apply_view_action_visibility()

        # tabs
        self.tabs = QTabWidget()
        self.tabs.setTabsClosable(False)
        self.tabs.tabCloseRequested.connect(self.on_tab_close_requested)
        root.addWidget(self.tabs)

        controls_row = FlowLayout()
        controls_row.addWidget(self.clear_button)
        controls_row.addWidget(self.clear_all_button)

        spacer_controls = QWidget()
        spacer_controls.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        controls_row.addWidget(spacer_controls)

        root.addLayout(controls_row)

        # search row (bottom)
        search = FlowLayout()
        search.addWidget(QLabel('Search:'))
        self.search_input = QLineEdit()
        self.search_input.setPlaceholderText('Find text in current tab')
        self.search_input.returnPressed.connect(self.find_next)
        search.addWidget(self.search_input)
        self.find_prev_button = QPushButton('Prev')
        self.find_prev_button.clicked.connect(self.find_prev)
        search.addWidget(self.find_prev_button)
        self.find_next_button = QPushButton('Next')
        self.find_next_button.clicked.connect(self.find_next)
        search.addWidget(self.find_next_button)
        root.addLayout(search)

        self._create_workspace_tabs()

        self._apply_env_to_all_tabs()
        self._refresh_script_options()
        self._window_layout_manager.load_layout()

        # polling
        self.poll_timer = QTimer(self)
        self.poll_timer.timeout.connect(self._poll)
        self.poll_timer.start(int(self._timers_cfg['poll_ms']))

        self._sigint_timer = QTimer(self)
        self._sigint_timer.timeout.connect(self._check_sigint)
        self._sigint_timer.start(int(self._timers_cfg['sigint_check_ms']))

        self.load_yaml(DEFAULT_YAML_PATH)
        self._update_buttons()
        self.update_sim_status_from_poll(force=True)

        self._console_log(1, f'Mobipick Labs Control ready (verbosity {self._verbosity})')
        self._log_log_files_location()
        self._console_log(
            1,
            'desktop session: '
            f'{self._desktop_session_type or "unknown"} '
            '(detected from the process environment)',
        )
        if self._workspace_load_error:
            self._console_log(1, self._workspace_load_error)
        self._log_optional_dependency_warnings()

        app_instance = QApplication.instance()
        if app_instance:
            app_instance.installEventFilter(self)
            app_instance.aboutToQuit.connect(self._ensure_cleanup_before_exit)

        if self._remote_control_settings.get('enabled'):
            self._start_remote_control()

    # ---------- Automation preferences ----------

    def _on_robot_race_toggled(self, checked: bool) -> None:
        previous = self._robot_race_enabled
        self._robot_race_enabled = checked
        try:
            save_user_config_update({
                'launch_sequence': {'robot_race': checked},
            })
        except Exception as exc:
            self._robot_race_enabled = previous
            action = self._robot_race_action
            if action is not None:
                action.blockSignals(True)
                try:
                    action.setChecked(previous)
                finally:
                    action.blockSignals(False)
            self._append_gui_html(
                'log',
                '<i>Failed to save Robot Race preference: '
                f'{html.escape(str(exc))}</i>',
            )
            return
        self._log_info(
            'Robot Race animations enabled'
            if checked
            else 'Robot Race animations disabled'
        )

    # ---------- Remote control ----------

    def _remote_emit(self, name: str, /, **data) -> None:
        """Record an event for remote-control clients when the server runs."""
        _emit_remote_event(self, name, **data)

    def _start_remote_control(self) -> bool:
        if self.remote_control is not None:
            return True
        settings = self._remote_control_settings
        if self._remote_invoker is None:
            self._remote_invoker = GuiInvoker(self)
        server = RemoteControlServer(
            MainWindowRemoteAdapter(self),
            host=str(settings.get('host') or '0.0.0.0'),
            port=int(settings['port']),
            token=str(settings.get('token') or ''),
            invoker=self._remote_invoker,
            gui_timeout=float(settings.get('gui_timeout_s') or 1.0),
            shell_max_lines=int(settings.get('shell_max_lines') or 20000),
            shell_start_timeout=float(settings.get('shell_start_timeout_s') or 180.0),
            default_exec_timeout=float(settings.get('default_exec_timeout_s') or 60.0),
            max_output_lines=int(settings.get('max_output_lines') or 400),
        )
        try:
            host, port = server.start()
        except OSError as exc:
            self._append_gui_html(
                'log',
                '<i>Remote control server failed to start on '
                f'{html.escape(str(settings.get("host")))}:'
                f'{html.escape(str(settings.get("port")))}: '
                f'{html.escape(str(exc))}</i>',
            )
            self._sync_remote_control_action()
            return False
        self.remote_control = server
        token_note = 'token required' if server.token else 'no token configured'
        enabled_source = str(
            settings.get('_enabled_source') or 'Tools menu'
        )
        self._append_gui_html(
            'log',
            f'<i>Remote control API listening on http://{html.escape(host)}:{port}/ '
            f'({token_note}; enabled by {html.escape(enabled_source)}). '
            'Anyone who can reach this port can run commands '
            'inside the Mobipick containers.</i>',
        )
        self._console_log(
            1,
            f'remote control API listening on http://{host}:{port}/ '
            f'({token_note}; enabled by {enabled_source})',
        )
        self._sync_remote_control_action()
        self._start_remote_icon_glow()
        return True

    def _stop_remote_control(self) -> None:
        server = self.remote_control
        # The GNOME extension owns the dock-icon style independently of this
        # process.  Always restore it, even when the server has already been
        # detached or failed to start.
        self._stop_remote_icon_glow()
        if server is None:
            return
        self.remote_control = None
        try:
            # Shell containers are torn down in the background so toggling
            # the API off never freezes the window; only the exit sequence
            # waits, so no remote-shell container outlives the GUI.
            server.stop(wait=self._exit_in_progress)
        finally:
            for key in list(self.tasks):
                if key.startswith(REMOTE_SHELL_TAB_PREFIX):
                    tab = self.tasks[key]
                    tab.container_name = None
                    tab.exec_id = None
            self._revoke_x('remote-shell', log_key='log')
            if not self._exit_in_progress:
                self._append_gui_html('log', '<i>Remote control API stopped.</i>')
            self._sync_remote_control_action()

    # -- remote control icon glow ------------------------------------------

    def _start_remote_icon_glow(self) -> None:
        """Tint the window icon light blue while the remote API is listening.

        The glow is static while the server is idle and pulses while at least
        one HTTP request is being served.
        """
        if self._remote_icon_timer is None:
            timer = QTimer(self)
            timer.setInterval(REMOTE_ICON_GLOW_TICK_MS)
            timer.timeout.connect(self._update_remote_icon_glow)
            self._remote_icon_timer = timer
        if self._remote_icon_base is None:
            base = self.windowIcon()
            if base.isNull():
                base = QApplication.windowIcon()
            if base.isNull():
                base = QIcon(str(APPLICATION_ICON))
            if not base.isNull():
                self._remote_icon_base = base
                self._remote_icon_cache = {}
        if self._remote_app_glow is None or not self._remote_app_glow.available:
            # GNOME ignores the window icon; glow the dock icon via the
            # shell extension when it is installed and recent enough.  A
            # client that lost the extension is re-probed on every enable.
            self._remote_app_glow = GnomeAppGlow(
                APPLICATION_DESKTOP_ID,
                color=(
                    f'rgba({REMOTE_ICON_GLOW_COLOR.red()}, '
                    f'{REMOTE_ICON_GLOW_COLOR.green()}, '
                    f'{REMOTE_ICON_GLOW_COLOR.blue()}, 0.95)'
                ),
                log_warning=lambda message: self._console_log(1, message),
            )
            if not self._remote_app_glow.available:
                self._console_log(
                    2,
                    'remote control icon glow: GNOME Shell extension '
                    f'{GNOME_EXTENSION_UUID} v{REMOTE_ICON_GLOW_EXTENSION_VERSION}+ '
                    'not reachable; dock icon will not glow',
                )
        self._remote_icon_level = None
        self._remote_icon_pulse_started = 0.0
        self._update_remote_icon_glow()
        if not self._remote_icon_timer.isActive():
            self._remote_icon_timer.start()

    def _stop_remote_icon_glow(self) -> None:
        timer = self._remote_icon_timer
        if timer is not None and timer.isActive():
            timer.stop()
        if self._remote_icon_base is not None:
            self.setWindowIcon(self._remote_icon_base)
        if self._remote_app_glow is not None:
            self._remote_app_glow.clear()
        self._remote_icon_level = None
        self._remote_icon_pulse_started = 0.0
        self._remote_client_names = set()

    def _sync_remote_clients(self, server: RemoteControlServer) -> set[str]:
        """Log clients that declared or withdrew presence since the last tick."""
        names = {str(client['name']) for client in server.clients()}
        for unknown in server.take_unknown_clients():
            self._append_gui_html(
                'log',
                f'<i>Request from unknown client {html.escape(unknown)} (no presence): '
                'the window icon only turns green after POST /presence.</i>',
            )
            self._console_log(1, f'request from unknown client {unknown} (no presence)')
        previous = self._remote_client_names
        if names != previous:
            for name in sorted(names - previous):
                self._append_gui_html(
                    'log', f'<i>Remote client {html.escape(name)} is using the GUI.</i>'
                )
                self._console_log(1, f'remote client {name} is using the GUI')
            for name in sorted(previous - names):
                reason = server.leave_reason(name)
                self._append_gui_html(
                    'log', f'<i>Remote client {html.escape(name)}: {html.escape(reason)}.</i>'
                )
                self._console_log(1, f'remote client {name}: {reason}')
                # Safety net: whatever the client started and did not stop
                # is stopped now, so a crashed or forgetful agent cannot
                # leave the simulator burning CPU overnight.
                leftovers = server.take_owned(name)
                if leftovers:
                    notes = server.adapter.stop_owned(name, leftovers)
                    summary = '; '.join(notes) if notes else 'nothing left running'
                    self._append_gui_html(
                        'log',
                        f'<i>Cleaning up after remote client {html.escape(name)}: '
                        f'{html.escape(summary)}.</i>',
                    )
                    self._console_log(1, f'cleanup after remote client {name}: {summary}')
            self._remote_client_names = names
        return names

    def _update_remote_icon_glow(self) -> None:
        server = self.remote_control
        base = self._remote_icon_base
        if server is None:
            return
        server.adapter.publish_snapshot()
        clients = self._sync_remote_clients(server)
        if base is None:
            return
        now = time.monotonic()
        color = REMOTE_ICON_GLOW_COLOR_IN_USE if clients else REMOTE_ICON_GLOW_COLOR
        if server.active_requests > 0:
            if not self._remote_icon_pulse_started:
                self._remote_icon_pulse_started = now
            phase = (now - self._remote_icon_pulse_started) / REMOTE_ICON_GLOW_PULSE_S
            intensity = REMOTE_ICON_GLOW_PULSE_MIN + (
                REMOTE_ICON_GLOW_PULSE_MAX - REMOTE_ICON_GLOW_PULSE_MIN
            ) * (0.5 - 0.5 * math.cos(2 * math.pi * phase))
        else:
            self._remote_icon_pulse_started = 0.0
            intensity = REMOTE_ICON_GLOW_IN_USE if clients else REMOTE_ICON_GLOW_IDLE
        level = int(round(intensity * REMOTE_ICON_GLOW_LEVELS))
        state = (level, color.rgb())
        if state == self._remote_icon_level:
            return
        icon = self._remote_icon_cache.get(state)
        if icon is None:
            icon = remote_glow_icon(base, level / REMOTE_ICON_GLOW_LEVELS, color=color)
            self._remote_icon_cache[state] = icon
        self._remote_icon_level = state
        self.setWindowIcon(icon)
        if self._remote_app_glow is not None:
            self._remote_app_glow.set_level(
                level / REMOTE_ICON_GLOW_LEVELS,
                f'rgba({color.red()}, {color.green()}, {color.blue()}, 0.95)',
            )

    def _on_remote_control_toggled(self, checked: bool) -> None:
        if checked:
            self._remote_control_settings['_enabled_source'] = 'Tools menu'
            if not self._start_remote_control():
                self._sync_remote_control_action()
        else:
            self._stop_remote_control()

    def _sync_remote_control_action(self) -> None:
        action = self._remote_control_action
        if action is None:
            return
        action.blockSignals(True)
        try:
            action.setChecked(self.remote_control is not None)
        finally:
            action.blockSignals(False)

    def _remote_control_info_text(self) -> str:
        settings = self._remote_control_settings
        server = self.remote_control
        if server is not None:
            host, port = server.address
            state = f'Running on http://{host}:{port}/'
        else:
            state = (
                'Stopped (would listen on '
                f'http://{settings.get("host")}:{settings.get("port")}/)'
            )
        token = str(settings.get('token') or '')
        token_line = (
            'Token: required (send "Authorization: Bearer <token>")'
            if token
            else 'Token: none (any client that reaches the port is trusted)'
        )
        shells = len(server.sessions()) if server is not None else 0
        source = str(settings.get('_enabled_source') or 'not enabled')
        return (
            f'{state}\nEnabled by: {source}\n{token_line}\n'
            f'Open remote shells: {shells}\n\n'
            'Enable with --remote-control, MOBIPICK_GUI_REMOTE_CONTROL=1, or '
            'the Tools menu for the current session.\n'
            'Client: mobipick-labs-docker-gui-remote --url http://<host>:<port> status'
        )

    def _show_remote_control_info(self) -> None:
        popups.information(self, 'Remote Control', self._remote_control_info_text())

    def _mark_auto_launch_ready(self, key: str, *, already_running: bool = False) -> None:
        """Record an auto-launch process as ready and notify remote clients."""
        self._auto_launch_ready_keys.add(key)
        if already_running:
            self._log_info(
                f'auto launch: {key} is already running; treating it as ready'
            )
        else:
            self._log_info(f'auto launch: {key} is ready')
        _emit_remote_event(self, 'auto_launch_ready', key=key)
        active = [k for k in getattr(self, '_auto_launch_active_keys', []) if k]
        if active and all(k in self._auto_launch_ready_keys for k in active):
            _emit_remote_event(self, 'auto_launch_complete', keys=list(active))

    # ---------- Menu bar ----------

    def _create_menu_bar(self) -> None:
        menu_bar = self.menuBar()

        file_menu = self._add_menu(menu_bar, 'File')
        self._add_menu_action(
            file_menu,
            'Quit',
            self.close,
            shortcuts=[QKeySequence('Ctrl+Q')],
            tooltip='Close the GUI and clean up running containers',
        )

        workspace_menu = self._add_menu(menu_bar, 'Workspace')
        self._add_menu_action(
            workspace_menu,
            'Configure Workspaces',
            self._open_workspace_manager,
        )
        self._add_menu_action(
            workspace_menu,
            'Configure Workspace Matches',
            self._open_workspace_match_editor,
            tooltip='Edit which Docker images match which ROS workspaces',
        )
        self._add_menu_action(
            workspace_menu,
            'Build Active Workspace',
            self._build_active_workspace,
        )

        settings_menu = self._add_menu(menu_bar, 'Settings')
        self._add_menu_action(
            settings_menu,
            'Export All Settings...',
            self._export_all_settings,
            tooltip='Save portable GUI settings to one YAML file',
        )
        self._add_menu_action(
            settings_menu,
            'Import All Settings...',
            self._import_all_settings,
            tooltip='Load portable GUI settings from one YAML file',
        )
        settings_menu.addSeparator()
        self._add_menu_action(
            settings_menu,
            'Show Configuration Paths',
            self._show_configuration_paths,
            tooltip='Show writable config and data paths managed by the GUI',
        )
        self._add_menu_action(
            settings_menu,
            'Copy Full Reset Command...',
            self._copy_full_reset_command,
            tooltip=(
                'Copy a terminal command that deletes all GUI user '
                'config and data'
            ),
        )

        tools_menu = self._add_menu(menu_bar, 'Tools')
        self._add_menu_action(
            tools_menu,
            'Configure Toolbar Buttons',
            self._open_button_profile_dialog,
            tooltip='Edit the active workspace toolbar button profile',
        )
        self._add_menu_action(
            tools_menu,
            'Reload Configuration',
            lambda _checked=False: self.reload_configuration(),
            tooltip=(
                'Re-read gui_settings.yaml and the workspace button profile '
                'without restarting the GUI; running processes keep running'
            ),
        )
        self._add_menu_action(
            tools_menu,
            'Setup Wizard',
            lambda _checked=False: self._open_setup_wizard(),
            tooltip=(
                'Configure first-run setup, host dependencies, workspaces, '
                'and images'
            ),
        )
        tools_menu.addSeparator()

        docker_menu = self._add_menu(tools_menu, 'Docker')
        self._add_menu_action(docker_menu, 'Manage Images', self.manage_images)
        self._add_menu_action(
            docker_menu,
            'Configure Image Filters',
            self._open_image_blacklist_dialog,
            tooltip='Choose which Docker images are shown or ignored',
        )
        self._add_menu_action(
            docker_menu,
            'Build Custom Image',
            lambda _checked=False: self._open_custom_image_builder(),
            tooltip='Build a host-user development Docker image',
        )
        self._add_menu_action(
            docker_menu,
            'Commit Current Tab',
            self.commit_current_tab,
        )
        self._add_menu_action(
            docker_menu,
            'Execute Docker cp',
            self.execute_docker_cp_from_container,
            tooltip='Copy configured paths from the active container to the host',
        )
        self._add_menu_action(
            docker_menu,
            'Configure Docker cp Paths',
            self._open_docker_cp_config_dialog,
            tooltip='Edit persistent docker cp paths for default or image-specific profiles',
        )

        layout_menu = self._add_menu(tools_menu, 'Layout')
        self._add_menu_action(
            layout_menu,
            'Window Layout',
            self._on_window_layout_clicked,
            tooltip='Open helper to save window positions for layout replay',
        )

        automation_menu = self._add_menu(tools_menu, 'Automation')
        self._add_menu_action(
            automation_menu,
            'Configure Auto Launch',
            self._open_auto_launch_wizard,
        )
        self._robot_race_action = self._add_checkable_menu_action(
            automation_menu,
            'Use Robot Race Animations',
            self._on_robot_race_toggled,
        )
        self._robot_race_action.blockSignals(True)
        try:
            self._robot_race_action.setChecked(self._robot_race_enabled)
        finally:
            self._robot_race_action.blockSignals(False)
        robot_race_tooltip = (
            'Persistently replace Auto Launch progress bars with robot '
            'animations; applies to the next Auto Launch run'
        )
        self._robot_race_action.setProperty(
            'mobipick_menu_tooltip',
            robot_race_tooltip,
        )
        self._robot_race_action.setToolTip(robot_race_tooltip)
        self._robot_race_action.setStatusTip(robot_race_tooltip)

        remote_menu = self._add_menu(tools_menu, 'Remote Control')
        self._remote_control_action = self._add_checkable_menu_action(
            remote_menu,
            'Enable Remote Control API',
            self._on_remote_control_toggled,
        )
        self._remote_control_action.setToolTip(
            'Accept button clicks, log reads, and container shell commands '
            'over HTTP from other machines'
        )
        self._add_menu_action(
            remote_menu,
            'Show Remote Control Info',
            self._show_remote_control_info,
            tooltip='Show the remote control address, token policy, and open shells',
        )
        tools_menu.addSeparator()
        self._add_menu_action(
            tools_menu,
            'Update Status',
            self._on_refresh_clicked,
            tooltip='Refresh Docker container status',
        )

        view_menu = self._add_menu(menu_bar, 'View')
        self._view_actions['recording'] = self._add_checkable_menu_action(
            view_menu,
            'Recording Controls',
            self._set_recording_controls_visible,
        )
        self._view_actions['scripts'] = self._add_checkable_menu_action(
            view_menu,
            'Script Controls',
            self._set_script_controls_visible,
        )
        self._view_actions['commands'] = self._add_checkable_menu_action(
            view_menu,
            'Command Controls',
            self._set_command_controls_visible,
        )
        self._view_actions['remote_master'] = self._add_checkable_menu_action(
            view_menu,
            'Remote ROS Master',
            self._set_remote_master_controls_visible,
        )
        view_menu.addSeparator()
        self._add_menu_action(view_menu, 'Refresh Images', self._reload_images)

        logs_menu = self._add_menu(menu_bar, 'Logs')
        self._add_menu_action(logs_menu, 'Save Current Log', self.save_current_log)
        self._add_menu_action(logs_menu, 'Load Log', self.load_log_file)
        self._add_menu_action(logs_menu, 'Save All Logs', self.save_all_logs)
        logs_menu.addSeparator()
        self._add_menu_action(logs_menu, 'Clear Current Tab', self.clear_current_tab)
        self._add_menu_action(logs_menu, 'Clear All Tabs', self.clear_all_tabs)

        help_menu = self._add_menu(menu_bar, 'Help')
        self._add_menu_action(
            help_menu,
            'Documentation',
            self._open_documentation_dialog,
        )
        self._add_menu_action(
            help_menu,
            'File Bug Report...',
            self._open_bug_report_dialog,
        )
        self._add_menu_action(help_menu, 'About', self._show_about_dialog)

    def _add_menu(self, parent, text: str):
        menu = parent.addMenu(text)
        menu.setMouseTracking(True)
        menu.installEventFilter(self)
        return menu

    def event(self, event):  # noqa: N802 - Qt API
        if event.type() == QEvent.DeferredDelete:
            # Qt destroys the tab processes together with the window, and a process that still runs then reports
            # finished from inside that destruction, into slots of this half-destroyed window: stop them first
            self._exit_in_progress = True
            for tab in list(getattr(self, 'tasks', {}).values()):
                tab.stop_for_shutdown()
        return super().event(event)

    def eventFilter(self, watched, event):  # noqa: N802 - Qt API
        if (
            event.type() == QEvent.KeyPress
            and event.key() == Qt.Key_Escape
            and watched is getattr(self, '_advanced_filter', None)
            and watched.text()
        ):
            watched.clear()   # Esc first clears the search, a second Esc closes the dialog
            return True
        if event.type() == QEvent.KeyPress:
            if self._handle_active_window_close_shortcut(event):
                return True
        if isinstance(watched, QMenu):
            if event.type() == QEvent.MouseMove:
                self._update_menu_tooltip(watched, event)
            elif event.type() in (QEvent.Leave, QEvent.Hide):
                self._hide_menu_tooltip()
        return super().eventFilter(watched, event)

    def _handle_active_window_close_shortcut(self, event) -> bool:
        """Close the active closable tab or tool window for Ctrl+W."""
        is_ctrl_w = (
            event.key() == Qt.Key_W
            and event.modifiers() == Qt.ControlModifier
        )
        if (
            self._exit_in_progress
            or not (is_ctrl_w or event.matches(QKeySequence.Close))
        ):
            return False
        app_instance = QApplication.instance()
        active_window = app_instance.activeWindow() if app_instance else None
        if active_window is self:
            index = self.tabs.currentIndex()
            if index < 0:
                return True
            close_button = self.tabs.tabBar().tabButton(
                index,
                QTabBar.RightSide,
            )
            if close_button is None:
                return True
            self.on_tab_close_requested(index)
            return True
        if active_window is None:
            return False
        active_window.close()
        return True

    def _update_menu_tooltip(self, menu: QMenu, event) -> None:
        action = menu.actionAt(event.pos())
        tooltip = ''
        if action is not None:
            tooltip = str(action.property('mobipick_menu_tooltip') or '')
        if action is None or not tooltip:
            self._hide_menu_tooltip()
            return
        if action is self._active_menu_tooltip_action and QToolTip.isVisible():
            return

        self._active_menu_tooltip_action = action
        action_rect = menu.actionGeometry(action)
        tooltip_pos = event.globalPos() + QPoint(12, 16)
        QToolTip.showText(tooltip_pos, tooltip, menu, action_rect)

    def _hide_menu_tooltip(self) -> None:
        self._active_menu_tooltip_action = None
        QToolTip.hideText()

    def _add_menu_action(
        self,
        menu,
        text: str,
        slot,
        *,
        shortcuts=None,
        tooltip: str = '',
    ) -> QAction:
        action = QAction(text, self)
        if shortcuts:
            action.setShortcuts(shortcuts)
        if tooltip:
            action.setProperty('mobipick_menu_tooltip', tooltip)
            action.setToolTip(tooltip)
            action.setStatusTip(tooltip)
        action.triggered.connect(
            lambda _checked=False, callback=slot: callback()
        )
        menu.addAction(action)
        return action

    def _add_checkable_menu_action(self, menu, text: str, slot) -> QAction:
        action = QAction(text, self)
        action.setCheckable(True)
        action.setChecked(False)
        action.toggled.connect(slot)
        menu.addAction(action)
        return action

    def _export_all_settings(self) -> None:
        selected, _ = QFileDialog.getSaveFileName(
            None,   # top-level: moves independently
            'Export Mobipick GUI settings',
            str(Path.home() / 'mobipick-gui-settings.yaml'),
            'YAML files (*.yaml *.yml)',
        )
        if not selected:
            return
        try:
            export_settings(Path(selected), self._workspace_registry)
        except (OSError, ValueError) as exc:
            popups.critical(self, 'Export Settings', str(exc))
            return
        popups.information(
            self,
            'Export Settings',
            f'Settings exported to:\n{selected}',
        )

    def _import_all_settings(self) -> None:
        if self._workspace_processes_running():
            popups.warning(
                self,
                'Import Settings',
                'Stop running workspace processes before importing settings.',
            )
            return
        selected, _ = QFileDialog.getOpenFileName(
            None,   # top-level: moves independently
            'Import Mobipick GUI settings',
            str(Path.home()),
            'YAML files (*.yaml *.yml);;All files (*)',
        )
        if not selected:
            return
        start = self._workspace_registry.master_folder or str(Path.home())
        master = QFileDialog.getExistingDirectory(
            None,   # top-level: moves independently
            'Choose the workspace master folder for imported settings',
            start,
        )
        if not master:
            return
        answer = popups.question(
            self,
            'Import Settings',
            'Importing will replace the configured workspace list and active '
            'workspace. All current tabs and log output will be discarded. '
            'Workspace files on disk will not be changed.\n\n'
            'Continue?',
        )
        if answer != QMessageBox.Yes:
            return
        try:
            import_settings(
                Path(selected),
                self._workspace_registry,
                master_folder=Path(master),
            )
        except (OSError, ValueError, yaml.YAMLError) as exc:
            popups.critical(self, 'Import Settings', str(exc))
            return
        self._apply_imported_workspace_settings()
        popups.information(
            self,
            'Import Settings',
            'Settings imported. Restart the GUI to apply general GUI '
            'configuration overrides.',
        )

    def _copy_full_reset_command(self) -> None:
        paths_text = '\n'.join(
            f'  - {path.expanduser()}' for path in user_state_reset_paths()
        )
        message = QMessageBox(None)  # top-level: not attached to the main window
        message.setIcon(QMessageBox.Warning)
        message.setWindowTitle('Copy Full Reset Command')
        message.setText(
            'Danger: this is a development-only reset for Mobipick Labs '
            'Docker GUI.'
        )
        message.setInformativeText(
            'The command will permanently delete these per-user GUI state '
            f'roots from this PC:\n\n{paths_text}\n\n'
            'That removes GUI settings, the workspace registry, window '
            'layouts, Docker cp profiles, toolbar button profiles, '
            'auto-launch profiles, imported settings profiles, screen '
            'recordings, and custom image build contexts.\n\n'
            'It does not delete Docker images, Docker containers, ROS '
            'workspaces, this source checkout, or bundled package defaults.\n\n'
            'The GUI will only copy a terminal command to the clipboard. '
            'Nothing is deleted unless you paste it into a terminal and type '
            'its confirmation phrase.'
        )
        copy_button = message.addButton(
            'Copy Command',
            QMessageBox.AcceptRole,
        )
        message.addButton(QMessageBox.Cancel)
        command = user_state_reset_command()
        message.setDetailedText(command)
        message.exec_()
        if message.clickedButton() != copy_button:
            return
        QApplication.clipboard().setText(command)
        popups.information(
            self,
            'Copy Full Reset Command',
            'Reset command copied to the clipboard. Review it before running.',
        )

    def _show_configuration_paths(self) -> None:
        if self._config_paths_dialog:
            self.bring_window_to_front(self._config_paths_dialog)
            return
        dialog = QDialog(None)   # top-level: moves independently
        dialog.setWindowTitle('Configuration Paths')
        layout = QVBoxLayout(dialog)
        legend = QLabel(
            'These paths are affected by the GUI. Manual editing is not '
            'recommended.'
        )
        legend.setWordWrap(True)
        layout.addWidget(legend)

        paths = QTableWidget()
        paths.setColumnCount(4)
        paths.setHorizontalHeaderLabels(['Setting', 'Path', 'Copy', 'Show'])
        paths.setEditTriggers(QAbstractItemView.NoEditTriggers)
        paths.setSelectionBehavior(QAbstractItemView.SelectRows)
        paths.setSelectionMode(QAbstractItemView.SingleSelection)
        paths.verticalHeader().setVisible(False)
        header = paths.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(1, QHeaderView.Stretch)
        header.setSectionResizeMode(2, QHeaderView.ResizeToContents)
        header.setSectionResizeMode(3, QHeaderView.ResizeToContents)
        rows = self._configuration_path_rows()
        paths.setRowCount(len(rows))
        for row, (label, raw_path) in enumerate(rows):
            path = Path(raw_path).expanduser()
            paths.setItem(row, 0, QTableWidgetItem(label))
            paths.setItem(row, 1, QTableWidgetItem(str(path)))
            copy_button = QPushButton('Copy')
            show_button = QPushButton('Show')
            copy_button.clicked.connect(
                lambda _checked=False, item_path=path: (
                    self._copy_configuration_path(item_path)
                )
            )
            show_button.clicked.connect(
                lambda _checked=False, item_label=label, item_path=path: (
                    self._show_single_configuration_path_content(
                        item_label,
                        item_path,
                    )
                )
            )
            paths.setCellWidget(row, 2, copy_button)
            paths.setCellWidget(row, 3, show_button)
        paths.resizeColumnsToContents()
        layout.addWidget(paths)

        buttons = QDialogButtonBox(QDialogButtonBox.Close)
        copy_button = buttons.addButton(
            'Copy All Paths',
            QDialogButtonBox.ActionRole,
        )
        show_button = buttons.addButton(
            'Show All Contents',
            QDialogButtonBox.ActionRole,
        )
        copy_button.clicked.connect(self._copy_configuration_paths)
        show_button.clicked.connect(self._show_configuration_path_contents)
        buttons.rejected.connect(dialog.close)
        layout.addWidget(buttons)

        dialog.finished.connect(self._on_configuration_paths_closed)
        self._config_paths_dialog = dialog
        self._resize_configuration_paths_dialog(dialog, paths)
        dialog.show()

    def _resize_configuration_paths_dialog(
        self,
        dialog: QDialog,
        paths: QTableWidget,
    ) -> None:
        desired_width = (
            paths.verticalHeader().width()
            + sum(
                max(paths.columnWidth(column), paths.sizeHintForColumn(column))
                for column in range(paths.columnCount())
            )
            + paths.frameWidth() * 2
            + 56
        )
        screen = QGuiApplication.screenAt(self.frameGeometry().center())
        if screen is None:
            screen = QGuiApplication.primaryScreen()
        if screen is not None:
            available = screen.availableGeometry()
            desired_width = min(desired_width, max(760, available.width() - 80))
        dialog.resize(max(760, desired_width), 420)

    def _configuration_path_rows(self) -> list[tuple[str, Path]]:
        rows = user_configuration_paths(
            workspace_registry_path=self._workspace_registry.path,
            window_layout_template=self._window_layout_path_template,
        )
        active = self._workspace_registry.active_workspace()
        if active:
            if active.button_config:
                rows.append(
                    ('Active workspace button profile', Path(active.button_config))
                )
            if active.launch_config:
                rows.append(
                    ('Active workspace auto launch', Path(active.launch_config))
                )
        return rows

    def _configuration_paths_text(self) -> str:
        rows = self._configuration_path_rows()
        width = max(len(label) for label, _path in rows) if rows else 0
        return '\n'.join(
            f'{label:{width}}  {Path(path).expanduser()}'
            for label, path in rows
        )

    def _copy_configuration_paths(self) -> None:
        QApplication.clipboard().setText(self._configuration_paths_text())

    @staticmethod
    def _copy_configuration_path(path: Path) -> None:
        QApplication.clipboard().setText(str(Path(path).expanduser()))

    def _show_configuration_path_contents(self) -> None:
        self._open_configuration_path_contents_dialog(
            'Configuration Path Contents',
            self._configuration_path_contents_text(),
        )

    def _show_single_configuration_path_content(
        self,
        label: str,
        path: Path,
    ) -> None:
        path = Path(path).expanduser()
        text = (
            f'## {label}\n{path}\n\n'
            f'{self._read_configuration_path_content(path)}'
        )
        self._open_configuration_path_contents_dialog(
            f'{label} Contents',
            text,
        )

    def _open_configuration_path_contents_dialog(
        self,
        title: str,
        text: str,
    ) -> None:
        if self._config_path_contents_dialog:
            self._config_path_contents_dialog.close()
        dialog = QDialog(None)   # top-level: moves independently
        dialog.setWindowTitle(title)
        dialog.resize(900, 620)
        layout = QVBoxLayout(dialog)

        contents = QTextEdit()
        contents.setReadOnly(True)
        contents.setLineWrapMode(QTextEdit.NoWrap)
        contents.setPlainText(text)
        layout.addWidget(contents)

        buttons = QDialogButtonBox(QDialogButtonBox.Close)
        buttons.rejected.connect(dialog.close)
        layout.addWidget(buttons)

        dialog.finished.connect(self._on_configuration_path_contents_closed)
        self._config_path_contents_dialog = dialog
        dialog.show()

    def _configuration_path_contents_text(self) -> str:
        sections = []
        for label, raw_path in self._configuration_path_rows():
            path = Path(raw_path).expanduser()
            sections.append(f'## {label}\n{path}\n')
            sections.append(self._read_configuration_path_content(path))
        return '\n\n'.join(sections)

    def _read_configuration_path_content(self, path: Path) -> str:
        path_text = str(path)
        if '{workspace}' in path_text or '{workspace_slug}' in path_text:
            template_parent = path.parent
            if template_parent.exists():
                return self._format_directory_listing(template_parent)
            return '(template path; directory has not been created yet)'
        if path.is_dir():
            return self._format_directory_listing(path)
        if path.is_file():
            try:
                text = path.read_text(encoding='utf-8')
            except (OSError, UnicodeDecodeError) as exc:
                return f'(cannot read file: {exc})'
            limit = 200000
            if len(text) > limit:
                return text[:limit] + '\n\n(truncated)'
            return text or '(empty file)'
        return '(path has not been created yet)'

    @staticmethod
    def _format_directory_listing(path: Path) -> str:
        try:
            children = sorted(path.iterdir(), key=lambda item: item.name.lower())
        except OSError as exc:
            return f'(cannot list directory: {exc})'
        if not children:
            return '(empty directory)'
        return '\n'.join(
            f'{"[dir] " if child.is_dir() else "      "}{child.name}'
            for child in children
        )

    def _on_configuration_paths_closed(self, _result: int) -> None:
        self._config_paths_dialog = None

    def _on_configuration_path_contents_closed(self, _result: int) -> None:
        self._config_path_contents_dialog = None

    def _apply_view_action_visibility(self) -> None:
        recording = self._view_actions.get('recording')
        scripts = self._view_actions.get('scripts')
        commands = self._view_actions.get('commands')
        remote_master = self._view_actions.get('remote_master')
        self._set_recording_controls_visible(
            bool(recording and recording.isChecked())
        )
        self._set_script_controls_visible(
            bool(scripts and scripts.isChecked())
        )
        self._set_command_controls_visible(
            bool(commands and commands.isChecked())
        )
        self._set_remote_master_controls_visible(
            bool(remote_master and remote_master.isChecked())
        )

    def _set_recording_controls_visible(self, visible: bool) -> None:
        controls = getattr(self, 'recording_controls', None)
        if controls is not None:
            controls.setVisible(bool(visible))

    def _set_script_controls_visible(self, visible: bool) -> None:
        controls = getattr(self, 'script_controls', None)
        if controls is not None:
            controls.setVisible(bool(visible))

    def _set_command_controls_visible(self, visible: bool) -> None:
        controls = getattr(self, 'command_controls', None)
        if controls is not None:
            controls.setVisible(bool(visible))

    def _set_remote_master_controls_visible(self, visible: bool) -> None:
        controls = getattr(self, 'ros_master_controls', None)
        if controls is not None:
            controls.setVisible(bool(visible))

    def _show_about_dialog(self) -> None:
        dialog = QDialog(None)   # top-level: moves independently
        dialog.setWindowTitle('About Mobipick Labs Control')
        dialog.setModal(True)

        layout = QVBoxLayout(dialog)
        layout.setContentsMargins(24, 20, 24, 20)
        layout.setSpacing(14)

        logo_label = QLabel()
        logo_label.setAlignment(Qt.AlignCenter)
        logo = QPixmap(str(PROJECT_ROOT / 'images' / 'dfki_logo.svg'))
        if logo.isNull():
            logo_label.setText('DFKI')
        else:
            logo_label.setPixmap(logo.scaledToWidth(220, Qt.SmoothTransformation))
        layout.addWidget(logo_label)

        details = QLabel(_about_details_html())
        details.setTextFormat(Qt.RichText)
        details.setOpenExternalLinks(False)
        details.setTextInteractionFlags(Qt.TextBrowserInteraction)
        details.setAlignment(Qt.AlignCenter)
        details.linkActivated.connect(self._open_about_link)
        layout.addWidget(details)

        buttons = QDialogButtonBox(QDialogButtonBox.Ok)
        buttons.accepted.connect(dialog.accept)
        layout.addWidget(buttons)

        dialog.exec_()

    def _open_about_link(self, link: str) -> None:
        if not open_external_url(link):
            popups.warning(
                self,
                'About',
                'Unable to open the selected link.',
            )

    def _open_documentation_dialog(self) -> None:
        if self._documentation_dialog:
            self.bring_window_to_front(self._documentation_dialog)
            return
        dialog = DocumentationDialog(
            PROJECT_ROOT / 'gui_user_documentation.md',
            None,   # top-level: moves independently
        )
        dialog.finished.connect(self._on_documentation_dialog_closed)
        self._documentation_dialog = dialog
        dialog.show()

    def _on_documentation_dialog_closed(self, _result: int) -> None:
        self._documentation_dialog = None

    def _open_bug_report_dialog(self) -> None:
        if self._bug_report_dialog:
            self.bring_window_to_front(self._bug_report_dialog)
            return
        dialog = BugReportDialog(self._build_bug_report_context, None)   # top-level: moves independently
        dialog.finished.connect(self._on_bug_report_dialog_closed)
        self._bug_report_dialog = dialog
        dialog.show()

    def _on_bug_report_dialog_closed(self, _result: int) -> None:
        self._bug_report_dialog = None

    def _build_bug_report_context(self) -> dict:
        active = self._workspace_registry.active_workspace()
        workspaces = []
        for workspace in self._workspace_registry.workspaces:
            try:
                directory = str(workspace.directory)
            except OSError:
                directory = workspace.path
            workspaces.append(
                {
                    'name': workspace.name,
                    'path': directory,
                    'extends': list(workspace.extends),
                    'image': workspace.image,
                    'runtime_built': self._workspace_registry.is_runtime_built(
                        workspace
                    ),
                    'active': workspace.name == self._workspace_registry.active,
                }
            )

        return {
            'generated_at': datetime.now().astimezone().isoformat(
                timespec='seconds'
            ),
            'gui_version': get_version(),
            'selected_workspace': (
                {
                    'name': active.name,
                    'path': str(active.directory),
                    'extends': list(active.extends),
                    'image': active.image,
                    'runtime_built': self._workspace_registry.is_runtime_built(
                        active
                    ),
                    'active': True,
                }
                if active
                else {}
            ),
            'selected_image': self._selected_image or '(none)',
            'active_workspace_name': self._workspace_registry.active,
            'workspace_match': self._bug_report_workspace_match(),
            'host_workspace_mount': (
                'enabled'
                if self._selected_image
                and self._image_supports_host_workspaces(self._selected_image)
                else 'disabled'
            ),
            'workspace_registry_path': str(self._workspace_registry.path),
            'workspace_master_folder': self._workspace_registry.master_folder,
            'workspaces': workspaces,
            'log_tab_text': self._bug_report_log_tab_text(),
        }

    def _bug_report_workspace_match(self) -> str:
        image_ref = self._selected_image or ''
        active_name = self._workspace_registry.active
        if not image_ref:
            return 'no Docker image selected'
        compatible = self._image_compatible_with_workspace(
            image_ref,
            active_name,
        )
        if compatible is True:
            return 'workspace match'
        if compatible is False:
            return 'image profile does not list the active workspace'
        if active_name and not self._image_supports_host_workspaces(image_ref):
            return 'selected image uses its baked workspace'
        if active_name:
            return 'unknown (no explicit compatibility profile)'
        return 'not applicable (Docker image default workspace)'

    def _bug_report_log_tab_text(self) -> str:
        tab = self.tasks.get('log')
        if not tab:
            return ''
        return tab.output.toPlainText()

    # ---------- ROS workspace management ----------

    def _workspace_button_config_path(self) -> str | None:
        workspace = self._workspace_registry.active_workspace()
        if workspace and workspace.button_config:
            return workspace.button_config
        return (
            str(CONFIG.get('buttons', {}).get('config_file') or '')
            or str(BUTTON_CONFIG_FILE)
        )

    def _workspace_launch_config_path(self) -> str | None:
        workspace = self._workspace_registry.active_workspace()
        if workspace and workspace.launch_config:
            return workspace.launch_config
        return None

    def _resolved_button_config_path(self) -> Path:
        raw_path = Path(self._workspace_button_config_path() or BUTTON_CONFIG_FILE)
        raw_path = raw_path.expanduser()
        if not raw_path.is_absolute():
            raw_path = PROJECT_ROOT / raw_path
        return raw_path

    def _button_profile_save_path(self, source_path: Path) -> Path:
        workspace = self._workspace_registry.active_workspace()
        if workspace is None:
            return writable_button_config_path(source_path)
        return writable_workspace_button_config_path(source_path, workspace.name)

    def _workspace_button_profile_sources(self) -> list[tuple[str, Path]]:
        """Return other registered workspaces and their effective profiles."""
        default_path = Path(
            str(CONFIG.get('buttons', {}).get('config_file') or '')
            or BUTTON_CONFIG_FILE
        ).expanduser()
        if not default_path.is_absolute():
            default_path = PROJECT_ROOT / default_path

        profiles: list[tuple[str, Path]] = []
        active_name = self._workspace_registry.active
        for workspace in self._workspace_registry.workspaces:
            if workspace.name == active_name:
                continue
            path = (
                Path(workspace.button_config).expanduser()
                if workspace.button_config
                else default_path
            )
            if not path.is_absolute():
                path = PROJECT_ROOT / path
            profiles.append((workspace.name, path))
        return profiles

    def _workspace_docker_cp_config_path(self) -> Path:
        workspace = self._workspace_registry.active_workspace()
        if workspace is None:
            return writable_docker_cp_config_path()
        return writable_workspace_docker_cp_config_path(workspace.name)

    def _open_launch_arguments_dialog(self) -> None:
        """Edit all profile argument selectors and reload the saved profile."""
        source_path = self._resolved_button_config_path()
        save_path = self._button_profile_save_path(source_path)
        dialog = LaunchArgumentsDialog(
            self._button_layout_for_editor(), None   # top-level: moves independently
        )
        if dialog.exec_() != QDialog.Accepted:
            return
        button_layout = dialog.button_layout()
        try:
            saved_path = save_button_layout(save_path, button_layout)
            self._remember_button_profile_path(
                saved_path, source_path, button_layout,
            )
        except (OSError, ValueError) as exc:
            popups.warning(
                self, 'Launch Options',
                f'Failed to save launch options:\n{exc}',
            )
            return
        self._reload_workspace_profile(preserve_processes=True)
        self._create_workspace_tabs()
        self._apply_env_to_all_tabs()
        self._log_info(f'saved launch options to {saved_path}')

    def _open_button_profile_dialog(self) -> None:
        source_path = self._resolved_button_config_path()
        save_path = self._button_profile_save_path(source_path)
        dialog = ButtonProfileDialog(
            self._button_layout_for_editor(),
            source_path,
            save_path,
            None,   # top-level: moves independently
            workspace_profiles=self._workspace_button_profile_sources(),
        )
        if dialog.exec_() != QDialog.Accepted:
            return
        button_layout = dialog.button_layout()
        try:
            saved_path = save_button_layout(save_path, button_layout)
            self._remember_button_profile_path(
                saved_path,
                source_path,
                button_layout,
            )
        except (OSError, ValueError) as exc:
            popups.warning(
                self,
                'Toolbar Buttons',
                f'Failed to save toolbar button profile:\n{exc}',
            )
            return

        self._reload_workspace_profile(preserve_processes=True)
        self._create_workspace_tabs()
        self._apply_env_to_all_tabs()
        self._log_info(f'saved toolbar button profile to {saved_path}')

    def _remember_button_profile_path(
        self,
        saved_path: Path,
        source_path: Path,
        entries: list[dict],
    ) -> None:
        workspace = self._workspace_registry.active_workspace()
        if workspace is not None:
            changed = False
            if saved_path != source_path:
                workspace.button_config = str(saved_path)
                changed = True
            if workspace.sim_command and self._entry_command(entries, 'sim'):
                workspace.sim_command = ''
                changed = True
            if changed:
                self._workspace_registry.save()
            if self._workspace_dialog:
                self._workspace_dialog.refresh(self._workspace_registry.active)
            return
        if saved_path == source_path:
            return
        save_user_config_update({
            'buttons': {
                'config_file': str(saved_path),
            },
        })

    @staticmethod
    def _entry_command(entries: list[dict], key: str) -> str:
        for entry in entries:
            if str(entry.get('key') or '').strip() == key:
                return str(entry.get('command') or '').strip()
        return ''

    def _button_layout_for_editor(self) -> list[dict]:
        """Copy profile definitions without baking selected arguments into commands."""
        entries = copy.deepcopy(self._button_layout)
        workspace = self._workspace_registry.active_workspace()
        for entry in entries:
            if (
                entry.get('key') == 'sim'
                and entry.get('command_is_default')
                and workspace is not None
                and workspace.sim_command
            ):
                entry['command'] = workspace.sim_command
        return entries

    def _workspace_runtime_env(
        self,
        workspace_name: str | None = None,
        *,
        force_host_workspace: bool = False,
    ) -> dict[str, str]:
        requested_name = (
            self._workspace_registry.active
            if workspace_name is None
            else workspace_name
        )
        if (
            requested_name
            and not force_host_workspace
            and not self._image_supports_host_workspaces(self._selected_image)
        ):
            workspace_name = ''
        return self._workspace_registry.runtime_environment(
            empty_mount_source=self._empty_workspace_dir,
            workspace_name=workspace_name,
        )

    @staticmethod
    def _normalize_image_profiles(entries) -> list[dict]:
        profiles: list[dict] = []
        if not isinstance(entries, list):
            return profiles
        for entry in entries:
            if not isinstance(entry, dict):
                continue
            ref = str(entry.get('ref') or '').strip()
            match = str(entry.get('match') or '').strip()
            if not ref and not match:
                continue
            user = str(
                entry.get('user')
                or entry.get('container_user')
                or ''
            ).strip()
            compatible = entry.get('compatible_workspaces', [])
            if isinstance(compatible, str):
                compatible_items = [
                    item.strip()
                    for item in compatible.split(',')
                    if item.strip()
                ]
            elif isinstance(compatible, list):
                compatible_items = [
                    str(item).strip()
                    for item in compatible
                    if str(item).strip()
                ]
            else:
                compatible_items = []
            profiles.append(
                {
                    'ref': ref,
                    'match': match,
                    'user': user,
                    'supports_host_workspaces': entry.get(
                        'supports_host_workspaces',
                        entry.get('host_workspaces'),
                    ),
                    'compatible_workspaces': compatible_items,
                    'workdir': str(entry.get('workdir') or '').strip(),
                    'entrypoint': str(
                        entry.get('entrypoint')
                        or '/usr/local/bin/entrypoint_user.sh'
                    ).strip(),
                    'description': str(
                        entry.get('description') or ''
                    ).strip(),
                }
            )
        return profiles

    def _image_profile(self, image_ref: str | None = None) -> dict | None:
        ref = str(image_ref if image_ref is not None else self._selected_image)
        ref = ref.strip()
        if not ref:
            return None
        for profile in self._image_profiles:
            if profile.get('ref') == ref:
                return profile
        for profile in self._image_profiles:
            pattern = profile.get('match') or ''
            if pattern and fnmatchcase(ref, pattern):
                return profile
        return None

    def _image_supports_host_workspaces(
        self,
        image_ref: str | None = None,
    ) -> bool:
        profile = self._image_profile(image_ref)
        value = (
            profile.get('supports_host_workspaces')
            if profile
            else self._images_cfg.get('default_supports_host_workspaces')
        )
        if isinstance(value, str):
            return value.strip().lower() in {'1', 'true', 'yes', 'on'}
        return bool(value)

    def _image_container_user(self, image_ref: str | None = None) -> str:
        profile = self._image_profile(image_ref)
        raw_user = (
            profile.get('user')
            if profile and profile.get('user')
            else self._images_cfg.get('default_user', 'root')
        )
        user = str(raw_user or 'root').strip()
        if user.lower() == 'host':
            return str(
                CONFIG['process']['compose_run_env'].get(
                    'MOBIPICK_HOST_USER',
                    '',
                )
            ).strip() or str(os.environ.get('USER') or 'root')
        if user.lower() in {'', 'root'}:
            return 'root'
        return user

    def _image_entrypoint(self, image_ref: str | None = None) -> str:
        profile = self._image_profile(image_ref)
        if profile and profile.get('entrypoint'):
            return str(profile['entrypoint'])
        return '/usr/local/bin/entrypoint_user.sh'

    def _image_workdir(self, image_ref: str | None = None) -> str:
        profile = self._image_profile(image_ref)
        if profile and profile.get('workdir'):
            return str(profile['workdir'])
        return ''

    def _image_runtime_env(
        self,
        workspace_env: dict[str, str] | None = None,
        *,
        image_ref: str | None = None,
    ) -> dict[str, str]:
        workspace_env = workspace_env or self._workspace_runtime_env()
        image = image_ref or self._selected_image
        workdir = self._image_workdir(image)
        if not workdir:
            workdir = workspace_env.get('MOBIPICK_WORKSPACE_PATH') or '/tmp'
        return {
            'MOBIPICK_CONTAINER_USER': self._image_container_user(
                image
            ),
            'MOBIPICK_CONTAINER_ENTRYPOINT': self._image_entrypoint(
                image
            ),
            'MOBIPICK_CONTAINER_WORKDIR': workdir,
        }

    def _image_compatible_with_workspace(
        self,
        image_ref: str,
        workspace_name: str,
    ) -> bool | None:
        profile = self._image_profile(image_ref)
        if not profile:
            return None
        compatible = profile.get('compatible_workspaces') or []
        if '*' in compatible:
            return True
        if workspace_name:
            return workspace_name in compatible
        return (
            ''
            in compatible
            or 'Docker image default' in compatible
            or 'image default' in compatible
        )

    @staticmethod
    def _normalize_workspace_mismatch_exceptions(value) -> list[dict[str, str]]:
        if not isinstance(value, list):
            return []
        normalized: list[dict[str, str]] = []
        for item in value:
            if not isinstance(item, dict):
                continue
            image = str(item.get('image') or '').strip()
            workspace = str(item.get('workspace') or '').strip()
            if not image:
                continue
            if not workspace:
                workspace = 'Docker image default'
            entry = {'image': image, 'workspace': workspace}
            if entry not in normalized:
                normalized.append(entry)
        return normalized

    def _workspace_mismatch_workspace_key(self) -> str:
        return (
            str(self._workspace_registry.active or '').strip()
            or 'Docker image default'
        )

    def _workspace_mismatch_exception_entry(self) -> dict[str, str] | None:
        image = str(self._selected_image or '').strip()
        if not image:
            return None
        workspace = self._workspace_mismatch_workspace_key()
        return {'image': image, 'workspace': workspace}

    def _workspace_mismatch_exception_exists(self) -> bool:
        entry = self._workspace_mismatch_exception_entry()
        if not entry:
            return False
        return entry in self._workspace_mismatch_session_exceptions

    def _workspace_mismatch_warning_reason(self) -> str:
        image = str(self._selected_image or '').strip()
        if not image:
            return ''
        workspace = str(self._workspace_registry.active or '').strip()
        if self._image_compatible_with_workspace(image, workspace) is True:
            return ''
        if not self._image_supports_host_workspaces(image):
            return (
                'The selected Docker image does not mount host workspaces. '
                'Commands will run against the workspace baked into the image.'
            )
        if not workspace:
            return (
                'The selected Docker image does not declare a workspace match '
                'for Docker image default.'
            )
        return (
            'The selected Docker image does not declare a workspace match for '
            'the active ROS 1 workspace.'
        )

    def _remember_workspace_mismatch_exception(self) -> None:
        entry = self._workspace_mismatch_exception_entry()
        if not entry:
            return
        exceptions = list(self._workspace_mismatch_session_exceptions)
        if entry not in exceptions:
            exceptions.append(entry)
        self._workspace_mismatch_session_exceptions = exceptions
        self._workspace_warning_cfg['silenced_exceptions'] = exceptions
        save_user_config_update({
            'workspace_mismatch_warning': {
                'silenced_exceptions': exceptions,
            },
        })

    def _mark_current_image_workspace_match(self) -> None:
        image = str(self._selected_image or '').strip()
        workspace = self._workspace_mismatch_workspace_key()
        self._mark_image_workspace_match(image, workspace)

    def _mark_image_workspace_match(self, image: str, workspace: str) -> None:
        image = str(image or '').strip()
        workspace = str(workspace or '').strip() or 'Docker image default'
        compatible_workspace = '' if workspace == 'Docker image default' else workspace
        if not image:
            return
        if self._image_compatible_with_workspace(
            image,
            compatible_workspace,
        ) is True:
            return
        profiles = copy.deepcopy(self._images_cfg.get('profiles', []) or [])
        match_profile = self._image_profile(image) or {}
        updated = False
        for profile in profiles:
            if not isinstance(profile, dict):
                continue
            if str(profile.get('ref') or '').strip() != image:
                continue
            compatible = self._compatible_workspace_list(
                profile.get('compatible_workspaces')
            )
            if workspace not in compatible:
                compatible.append(workspace)
            profile['compatible_workspaces'] = compatible
            updated = True
            break
        if not updated:
            profile = {
                'ref': image,
                'user': match_profile.get(
                    'user',
                    self._images_cfg.get('default_user', 'root'),
                ),
                'supports_host_workspaces': match_profile.get(
                    'supports_host_workspaces',
                    self._images_cfg.get('default_supports_host_workspaces'),
                ),
                'compatible_workspaces': [workspace],
            }
            for key in ('workdir', 'entrypoint', 'description'):
                value = match_profile.get(key)
                if value not in (None, ''):
                    profile[key] = value
            profiles.append(profile)

        save_user_config_update({'images': {'profiles': profiles}})
        self._images_cfg['profiles'] = profiles
        CONFIG['images']['profiles'] = profiles
        self._image_profiles = self._normalize_image_profiles(
            self._images_cfg.get('profiles', [])
        )
        self._refresh_image_combo_labels()
        self._log_info(
            f'marked {image} as a workspace match for {workspace}'
        )

    def _open_workspace_match_editor(self) -> None:
        images = list(self._image_choices)
        if not images:
            popups.information(
                self,
                'Workspace Matches',
                'No local Docker images are available to configure.',
            )
            return
        dialog = WorkspaceMatchDialog(
            images,
            [workspace.name for workspace in self._workspace_registry.workspaces],
            self._workspace_match_map(images),
            None,   # top-level: moves independently
        )
        if dialog.exec_() != QDialog.Accepted:
            return
        try:
            self._save_workspace_match_map(dialog.matches())
        except Exception as exc:
            popups.warning(
                self,
                'Workspace Matches',
                f'Failed to save workspace matches:\n{exc}',
            )
            return
        self._refresh_image_combo_labels()
        self._log_info('workspace matches updated')

    def _workspace_match_map(self, images: list[str]) -> dict[str, list[str]]:
        result: dict[str, list[str]] = {}
        for image in images:
            profile = self._image_profile(image) or {}
            compatible = self._compatible_workspace_list(
                profile.get('compatible_workspaces')
            )
            values = []
            for item in compatible:
                if item in {'', 'image default'}:
                    item = 'Docker image default'
                if item not in values:
                    values.append(item)
            result[image] = values
        return result

    def _save_workspace_match_map(
        self,
        matches: dict[str, list[str]],
    ) -> None:
        profiles = copy.deepcopy(self._images_cfg.get('profiles', []) or [])
        for image, workspaces in matches.items():
            profiles = self._profiles_with_workspace_matches(
                profiles,
                image,
                workspaces,
            )
        save_user_config_update({'images': {'profiles': profiles}})
        self._images_cfg['profiles'] = profiles
        CONFIG['images']['profiles'] = profiles
        self._image_profiles = self._normalize_image_profiles(profiles)

    def _profiles_with_workspace_matches(
        self,
        profiles: list,
        image: str,
        workspaces: list[str],
    ) -> list:
        image = str(image or '').strip()
        if not image:
            return profiles
        compatible = [
            str(workspace or '').strip() or 'Docker image default'
            for workspace in workspaces
            if str(workspace or '').strip()
        ]
        compatible = list(dict.fromkeys(compatible))
        match_profile = self._image_profile(image) or {}
        for profile in profiles:
            if not isinstance(profile, dict):
                continue
            if str(profile.get('ref') or '').strip() != image:
                continue
            profile['compatible_workspaces'] = compatible
            return profiles
        profile = {
            'ref': image,
            'user': match_profile.get(
                'user',
                self._images_cfg.get('default_user', 'root'),
            ),
            'supports_host_workspaces': match_profile.get(
                'supports_host_workspaces',
                self._images_cfg.get('default_supports_host_workspaces'),
            ),
            'compatible_workspaces': compatible,
        }
        for key in ('workdir', 'entrypoint', 'description'):
            value = match_profile.get(key)
            if value not in (None, ''):
                profile[key] = value
        profiles.append(profile)
        return profiles

    def _mark_workspace_build_image_match(self, workspace: RosWorkspace) -> bool:
        try:
            self._mark_image_workspace_match(
                self._selected_image,
                workspace.name,
            )
        except Exception as exc:
            popups.warning(
                self,
                'Build Workspace',
                f'Failed to save image/workspace match:\n{exc}',
            )
            return False
        return True

    @staticmethod
    def _compatible_workspace_list(value) -> list[str]:
        if isinstance(value, str):
            return [
                item.strip()
                for item in value.split(',')
                if item.strip()
            ]
        if isinstance(value, list):
            return [
                str(item).strip()
                for item in value
                if str(item).strip()
            ]
        return []

    def _confirm_workspace_mismatch_warning(self, action_label: str) -> bool:
        reason = self._workspace_mismatch_warning_reason()
        if not reason or self._workspace_mismatch_exception_exists():
            return True

        workspace = self._workspace_mismatch_workspace_key()
        image = self._selected_image or '(none)'
        message = QMessageBox(None)  # top-level: not attached to the main window
        message.setIcon(QMessageBox.Warning)
        message.setWindowTitle('Workspace/Image Mismatch')
        message.setText(
            f'{action_label} is about to run without a workspace match.'
        )
        message.setInformativeText(
            f'Active workspace: {workspace}\n'
            f'Docker image: {image}\n\n'
            f'{reason}\n\n'
            'Continue only if this image/workspace combination is intentional.'
        )
        continue_button = message.addButton('Continue', QMessageBox.AcceptRole)
        mark_match_button = message.addButton(
            'Mark as Workspace Match',
            QMessageBox.AcceptRole,
        )
        message.addButton(QMessageBox.Cancel)
        remember = QCheckBox(
            'Do not warn again for this image/workspace pair'
        )
        message.setCheckBox(remember)
        message.setDefaultButton(QMessageBox.Cancel)
        message.exec_()
        clicked = message.clickedButton()
        if clicked == mark_match_button:
            try:
                self._mark_current_image_workspace_match()
            except Exception as exc:
                popups.warning(
                    self,
                    'Workspace Match',
                    f'Failed to save workspace match:\n{exc}',
                )
                return False
            return True
        if clicked != continue_button:
            return False
        if remember.isChecked():
            try:
                self._remember_workspace_mismatch_exception()
            except Exception as exc:
                self._append_gui_html(
                    'log',
                    '<i>Failed to save workspace mismatch warning '
                    f'exception: {html.escape(str(exc))}</i>',
                )
        else:
            entry = self._workspace_mismatch_exception_entry()
            if entry and entry not in self._workspace_mismatch_session_exceptions:
                self._workspace_mismatch_session_exceptions.append(entry)
        return True

    def _image_choice_label(self, image_ref: str) -> str:
        active_name = self._workspace_registry.active
        compatible = self._image_compatible_with_workspace(
            image_ref,
            active_name,
        )
        if compatible is True:
            return f'{image_ref}  [workspace match]'
        if active_name and not self._image_supports_host_workspaces(image_ref):
            return f'{image_ref}  [image default only]'
        return image_ref

    def _image_choice_tooltip(self, image_ref: str) -> str:
        profile = self._image_profile(image_ref)
        parts = [image_ref]
        if profile and profile.get('description'):
            parts.append(str(profile['description']))
        user = self._image_container_user(image_ref)
        parts.append(f'Container user: {user}')
        if self._image_supports_host_workspaces(image_ref):
            parts.append('Host workspace mount: enabled')
        else:
            parts.append('Host workspace mount: disabled; uses image workspace')
        return '\n'.join(parts)

    def _decorate_image_combo_item(self, index: int, image_ref: str) -> None:
        self.image_combo.setItemData(
            index,
            self._image_choice_tooltip(image_ref),
            Qt.ToolTipRole,
        )
        self.image_combo.setItemData(index, None, Qt.ForegroundRole)
        if self._image_compatible_with_workspace(
            image_ref,
            self._workspace_registry.active,
        ) is True:
            self.image_combo.setItemData(
                index,
                QColor('#1b7f3a'),
                Qt.ForegroundRole,
            )
        elif (
            self._workspace_registry.active
            and not self._image_supports_host_workspaces(image_ref)
        ):
            self.image_combo.setItemData(
                index,
                QColor('#9a6700'),
                Qt.ForegroundRole,
            )

    def _refresh_image_combo_labels(self) -> None:
        if not hasattr(self, 'image_combo') or not self._image_choices:
            return
        self.image_combo.blockSignals(True)
        for index, image_ref in enumerate(self._image_choices):
            self.image_combo.setItemText(
                index,
                self._image_choice_label(image_ref),
            )
            self.image_combo.setItemData(index, image_ref)
            self._decorate_image_combo_item(index, image_ref)
        if self._selected_image in self._image_choices:
            self.image_combo.setCurrentIndex(
                self._image_choices.index(self._selected_image)
            )
        self.image_combo.blockSignals(False)
        self.image_combo.setToolTip(
            self._image_choice_tooltip(self._selected_image)
            if self._selected_image
            else 'No image selected'
        )

    def _workspace_image(self, name: str | None) -> str:
        return self._workspace_registry.image_for(
            name,
            str(self._images_cfg.get('default', '') or ''),
        )

    def _workspace_match_image(
        self,
        name: str | None,
        choices: list[str] | None = None,
    ) -> str:
        workspace_name = str(name or '').strip()
        image_choices = choices if choices is not None else self._image_choices
        for image_ref in image_choices:
            if self._image_compatible_with_workspace(
                image_ref,
                workspace_name,
            ) is True:
                return image_ref
        return ''

    def _populate_workspace_combo(self) -> None:
        selected = self._workspace_registry.active
        self.workspace_combo.blockSignals(True)
        self.workspace_combo.clear()
        self.workspace_combo.addItem('Docker image default', '')
        for workspace in self._workspace_registry.workspaces:
            self.workspace_combo.addItem(
                f'{workspace.name}  [{workspace.directory}]',
                workspace.name,
            )
        index = self.workspace_combo.findData(selected)
        self.workspace_combo.setCurrentIndex(index if index >= 0 else 0)
        self.workspace_combo.blockSignals(False)
        active = self._workspace_registry.active_workspace()
        host_workspace_enabled = self._image_supports_host_workspaces(
            self._selected_image
        )
        if active:
            setup_status = (
                'built'
                if self._workspace_registry.is_runtime_built(active)
                else 'not built; base ROS remains available'
            )
            mount_status = (
                'host workspace will be mounted'
                if host_workspace_enabled
                else 'selected image uses its baked Docker workspace'
            )
            self.workspace_combo.setToolTip(
                f'{active.directory}\n{setup_status}\n{mount_status}'
            )
        else:
            self.workspace_combo.setToolTip(
                'Use the catkin workspace bundled in the selected Docker image.'
            )
        self._refresh_image_combo_labels()

    def _on_workspace_changed(self, index: int) -> None:
        name = str(self.workspace_combo.itemData(index) or '')
        if name == self._workspace_registry.active:
            return
        self._activate_workspace(name)

    def _workspace_processes_running(self) -> bool:
        return bool(
            self._roscore_running_cached
            or self._sim_running_cached
            or self._terminal_running_cached
            or self._recording_is_active()
            or any(tab.is_running() for tab in self.tasks.values())
        )

    def workspaces_status(self) -> dict:
        """Configured workspaces and the active one, for the remote API."""
        active = self._workspace_registry.active
        return {
            'active': active,
            'processes_running': bool(self._workspace_processes_running()),
            'workspaces': [
                {
                    'name': workspace.name,
                    'directory': str(workspace.directory),
                    'active': workspace.name == active,
                    'image': self._workspace_match_image(workspace.name)
                    or self._workspace_image(workspace.name),
                }
                for workspace in self._workspace_registry.workspaces
            ],
        }

    def switch_workspace_remote(self, name: str) -> dict:
        """Switch workspace without pop-ups; refuses with a reason instead.

        Same effect as picking it in the combo and answering Yes: all tabs
        are discarded and recreated. Refused while workspace processes run,
        for an unknown name or when the workspace's Docker image is missing.
        """
        name = str(name or '').strip()
        if name == self._workspace_registry.active:
            return {'accepted': True, 'changed': False, **self.workspaces_status()}
        if name and self._workspace_registry.get(name) is None:
            return {'accepted': False, 'reason': f'workspace {name!r} is not configured'}
        if self._workspace_processes_running():
            return {
                'accepted': False,
                'reason': 'stop running workspace processes before switching',
            }
        target_image = self._workspace_match_image(name) or self._workspace_image(name)
        if target_image and target_image not in self._image_choices:
            return {
                'accepted': False,
                'reason': f'the Docker image of this workspace is not installed: {target_image}',
            }
        self._workspace_switch_error = ''
        ok = self._activate_workspace(name, ask=False)
        if not ok:
            return {
                'accepted': False,
                'reason': self._workspace_switch_error or 'the workspace switch failed',
            }
        return {'accepted': True, 'changed': True, **self.workspaces_status()}

    def _activate_workspace(self, name: str, ask: bool = True) -> bool:
        if name == self._workspace_registry.active:
            self._populate_workspace_combo()
            return True
        workspace = self._workspace_registry.get(name) if name else None
        if name and workspace is None:
            popups.warning(
                self,
                'ROS 1 Workspace',
                f'Workspace "{name}" is not configured.',
            )
            self._populate_workspace_combo()
            return False
        if self._workspace_processes_running():
            popups.warning(
                self,
                'ROS 1 Workspace',
                'Stop running workspace processes before switching.',
            )
            self._populate_workspace_combo()
            return False

        target_image = (
            self._workspace_match_image(name)
            or self._workspace_image(name)
        )
        if target_image and target_image not in self._image_choices:
            message = QMessageBox(None)  # top-level: not attached to the main window
            message.setIcon(QMessageBox.Warning)
            message.setWindowTitle('ROS 1 Workspace')
            message.setText(
                f'The Docker image configured for this workspace is not '
                f'installed:\n\n{target_image}\n\n'
                'Install it or update the workspace settings before switching.',
            )
            configure_button = message.addButton(
                'Open Workspace Settings',
                QMessageBox.ActionRole,
            )
            message.addButton(QMessageBox.Ok)
            message.setDefaultButton(QMessageBox.Ok)
            message.exec_()
            self._populate_workspace_combo()
            if message.clickedButton() == configure_button:
                self._open_workspace_manager(name)
            return False

        current_name = self._workspace_registry.active or 'Docker image default'
        target_name = name or 'Docker image default'
        answer = QMessageBox.Yes if not ask else popups.question(
            self,
            'Switch ROS 1 Workspace',
            f'Switch from "{current_name}" to "{target_name}"?\n\n'
            'All current tabs and their log output will be discarded and '
            'recreated for the selected workspace.\n\n'
            f'Docker image: {target_image or "(none)"}',
            QMessageBox.Yes | QMessageBox.Cancel,
            QMessageBox.Cancel,
        )
        if answer != QMessageBox.Yes:
            self._populate_workspace_combo()
            if self._workspace_dialog:
                self._workspace_dialog.refresh(
                    self._workspace_registry.active
                )
            return False

        previous_name = self._workspace_registry.active
        self._workspace_registry.active = name
        try:
            self._workspace_registry.save()
        except (OSError, ValueError) as exc:
            self._workspace_registry.active = previous_name
            if ask:
                popups.critical(self, 'ROS 1 Workspace', str(exc))
            else:
                self._workspace_switch_error = f'could not save the workspace registry: {exc}'
            self._populate_workspace_combo()
            return False

        self._reset_workspace_tabs()
        self._reload_workspace_profile()
        self._reload_window_layout_for_workspace()
        if target_image:
            self._select_image(target_image, log_selection=False)
        self._create_workspace_tabs()
        self._apply_env_to_all_tabs()

        if workspace:
            self._recording_workspace_name = workspace.name
            self._log_info(
                f'active ROS 1 workspace: {workspace.name} '
                f'({workspace.directory})'
            )
        else:
            configured_name = self._recording_cfg.get(
                'workspace_name',
                'workspace',
            )
            self._recording_workspace_name = self._normalize_workspace_name(
                configured_name
            )
            self._log_info('using the Docker image default ROS 1 workspace')
        self._populate_workspace_combo()
        if self._workspace_dialog:
            self._workspace_dialog.refresh(name)
        return True

    def _reset_workspace_tabs(self) -> None:
        self._cancel_auto_launch_timers()
        self._cancel_recording_schedule()
        self._auto_launch_running = False
        self._auto_launch_stopping = False
        self._auto_launch_active_keys.clear()
        self._auto_launch_run_count = 0
        self._script_active_tab_key = None
        self._terminal_stream_tab_key = None
        self._custom_counter = 0
        self._last_log_origin.clear()
        self._synced_container_refs.clear()
        self._toggle_states.clear()
        self._active_config_button_configs.clear()
        self._retired_config_button_keys.clear()

        for tab in list(self.tasks.values()):
            index = self.tabs.indexOf(tab.output)
            if index >= 0:
                self.tabs.removeTab(index)
            if self._log_files is not None and tab.key != 'log':
                self._log_files.close(getattr(tab, '_disk_log', None))
            tab.proc.deleteLater()
            tab.output.deleteLater()
        self.tasks.clear()

    def _create_workspace_tabs(self) -> None:
        self._ensure_tab('roscore', 'Roscore', closable=False)
        for key in self._config_button_order:
            config = self._config_buttons[key]
            self._ensure_tab(
                key,
                str(config.get('label') or key),
                closable=False,
            )
        self._ensure_tab('sim', 'Sim', closable=False)
        if self._has_builtin_action('tables'):
            self._ensure_tab('tables', 'Tables Demo', closable=False)
        self._ensure_tab('rviz', 'RViz', closable=False)
        if self._has_builtin_action('rqt'):
            self._ensure_tab('rqt', 'RQt Tables', closable=False)
        self._ensure_tab('log', 'Log', closable=False)

    _BUILTIN_ACTION_KEYS = {
        'sim': {'sim', 'toggle_sim', 'sim_toggle'},
        'tables': {'tables', 'tables_demo', 'toggle_tables'},
        'rviz': {'rviz', 'toggle_rviz'},
        'rqt': {'rqt', 'rqt_tables', 'toggle_rqt'},
    }

    def _has_builtin_action(self, tab_key: str) -> bool:
        actions = self._BUILTIN_ACTION_KEYS.get(tab_key, set())
        for key in self._config_button_order:
            config = self._config_buttons.get(key, {})
            if str(config.get('kind') or 'builtin').lower() != 'builtin':
                continue
            action = str(config.get('action') or key).strip().lower()
            if action in actions:
                return True
        return False

    def _refresh_launch_plan_settings(self) -> None:
        self._launch_retry_ms = max(
            0,
            int(self._launch_plan.get('retry_delay_ms', 750) or 0),
        )
        self._launch_max_retry = max(
            0,
            int(self._launch_plan.get('max_retry_attempts', 6) or 0),
        )
        if hasattr(self, '_window_layout_cfg'):
            self._window_layout_delay_ms = self._compute_window_layout_delay_ms()
            manager = getattr(self, '_window_layout_manager', None)
            if manager is not None:
                manager.set_apply_delay_ms(self._window_layout_delay_ms)

    def reload_configuration(self) -> dict:
        """Re-read the GUI config and the workspace button profile in place.

        Button commands, labels, tooltips and argument slots are picked up
        without restarting the GUI, so editing a profile (for example adding
        ``grasp_fix:=true`` to the Sim command) takes effect on the next press.
        Running processes and their tabs are preserved.
        """
        reload_config()
        self._reload_workspace_profile(preserve_processes=True)
        summary = {
            'reloaded': True,
            'buttons': list(self._config_button_order),
            'profile': str(self._workspace_button_config_path() or ''),
        }
        self._append_gui_html(
            'log',
            '<i>Configuration reloaded: '
            f'{len(summary["buttons"])} toolbar buttons from '
            f'{html.escape(summary["profile"] or "defaults")}.</i>',
        )
        self._console_log(1, f'configuration reloaded from {summary["profile"]}')
        _emit_remote_event(self, 'config_reloaded', **summary)
        return summary

    def _reload_workspace_profile(
        self,
        *,
        preserve_processes: bool = False,
    ) -> None:
        button_states: dict[str, tuple[str, str, bool]] = {}
        old_keys = list(self._config_button_order)
        for key in old_keys:
            button = self._button_widgets.pop(key, None)
            if button:
                button_states[key] = (
                    self._toggle_states.get(key, 'red'),
                    button.text(),
                    button.isEnabled(),
                )
                self._top_controls_layout.removeWidget(button)
                button.deleteLater()
        self._button_layout = load_button_layout(
            self._workspace_button_config_path()
        )
        self._load_option_rules()
        self._launch_plan = load_launch_sequence_plan(
            self._workspace_button_config_path(),
            self._workspace_launch_config_path(),
        )
        self._docker_cp_config = load_docker_cp_config(
            self._workspace_docker_cp_config_path()
        )
        self._synced_container_refs.clear()
        self._refresh_launch_plan_settings()
        terminal_index = self._top_controls_layout.indexOf(
            self.terminal_button
        )
        runtime_layout = list(self._button_layout)
        configured_keys = {
            str(entry.get('key') or '').strip()
            for entry in runtime_layout
            if isinstance(entry, dict)
        }
        retired_keys: set[str] = set()
        for key, config in list(self._active_config_button_configs.items()):
            tab = self.tasks.get(key)
            active = bool(tab and tab.is_running()) or (
                self._toggle_states.get(key) == 'yellow'
            )
            if not active:
                self._active_config_button_configs.pop(key, None)
                continue
            if key in configured_keys:
                continue
            runtime_layout.append(copy.deepcopy(config))
            retired_keys.add(key)
        self._retired_config_button_keys = retired_keys
        self._build_configurable_buttons(
            self._top_controls_layout,
            insert_at=terminal_index,
            entries=runtime_layout,
        )
        for key in self._config_button_order:
            config = self._config_buttons.get(key, {})
            if key in button_states:
                state, text, enabled = button_states[key]
                label = self._config_label(config)
                if state == 'red':
                    text = f'Start {label}'
                elif state == 'green':
                    text = f'Stop {label}'
                self._set_config_visual(config, state, text, enabled)
                continue
            label = self._config_label(config)
            tab = self.tasks.get(key)
            if tab is not None and tab.is_running():
                self._set_config_visual(
                    config,
                    'green',
                    f'Stop {label}',
                    True,
                )
            else:
                self._set_config_visual(
                    config,
                    'red',
                    f'Start {label}',
                    True,
                )
        self._refresh_generic_arg_controls()
        self._auto_launch_base_tooltip = str(
            self._launch_plan.get('button', {}).get('tooltip') or ''
        )
        if getattr(self, 'record_checkbox', None) and self.record_checkbox.isChecked():
            state = 'active' if self._recording_is_active() else 'armed'
        else:
            state = 'off'
        self._set_auto_launch_recording_hint(state)
        if not preserve_processes:
            self._update_buttons()

    def _open_workspace_manager(self, select_name: str = '') -> None:
        if self._workspace_dialog:
            if select_name:
                self._workspace_dialog.refresh(select_name)
            self.bring_window_to_front(self._workspace_dialog)
            return
        dialog = WorkspaceManagerDialog(
            self._workspace_registry,
            # Keep this as an independent top-level window. Giving the dialog
            # a parent makes many window managers keep it above, or minimize
            # it together with, the main log window.
            None,
            replace_allowed=lambda: not self._workspace_processes_running(),
            image_choices=self._image_choices,
            image_workspace_path=self._image_workdir(self._selected_image),
        )
        dialog.workspace_activated.connect(self._activate_workspace)
        dialog.build_requested.connect(self._build_workspace)
        dialog.settings_imported.connect(
            self._apply_imported_workspace_settings
        )
        dialog.finished.connect(self._on_workspace_manager_closed)
        self._workspace_dialog = dialog
        if select_name:
            dialog.refresh(select_name)
        dialog.show()

    def _apply_imported_workspace_settings(self) -> None:
        self._reset_workspace_tabs()
        self._reload_workspace_profile()
        target_image = (
            self._workspace_match_image(self._workspace_registry.active)
            or self._workspace_image(self._workspace_registry.active)
        )
        if target_image and target_image in self._image_choices:
            self._select_image(target_image, log_selection=False)
        self._create_workspace_tabs()
        self._apply_env_to_all_tabs()
        active = self._workspace_registry.active_workspace()
        self._recording_workspace_name = (
            active.name
            if active
            else self._normalize_workspace_name(
                self._recording_cfg.get('workspace_name', 'workspace')
            )
        )
        self._populate_workspace_combo()

    def _on_workspace_manager_closed(self, _result: int) -> None:
        self._workspace_dialog = None
        self._populate_workspace_combo()

    # ---------- First-run setup and custom image builds ----------

    def _setup_wizard_cfg(self) -> dict:
        cfg = CONFIG.get('setup_wizard', {})
        return cfg if isinstance(cfg, dict) else {}

    def _schedule_first_run_setup_wizard(self) -> None:
        if self._setup_wizard_auto_scheduled:
            return
        if not self._should_auto_show_setup_wizard():
            return
        self._setup_wizard_auto_scheduled = True
        QTimer.singleShot(0, self._open_setup_wizard)

    def _setup_wizard_completed(self) -> bool:
        return self._bool_config_value(
            self._setup_wizard_cfg().get('completed', False)
        )

    def _should_auto_show_setup_wizard(self) -> bool:
        cfg = self._setup_wizard_cfg()
        if not self._bool_config_value(cfg.get('show_on_first_run', True)):
            return False
        platform = os.environ.get('QT_QPA_PLATFORM', '').strip().lower()
        if platform == 'offscreen':
            return False
        return not bool(self._image_choices)

    def _can_offer_setup_wizard(self) -> bool:
        cfg = self._setup_wizard_cfg()
        if not self._bool_config_value(cfg.get('show_on_first_run', True)):
            return False
        platform = os.environ.get('QT_QPA_PLATFORM', '').strip().lower()
        return platform != 'offscreen'

    @staticmethod
    def _bool_config_value(value, default: bool = False) -> bool:
        if value is None:
            return default
        if isinstance(value, str):
            return value.strip().lower() in {'1', 'true', 'yes', 'on'}
        return bool(value)

    def _missing_optional_dependency_features(
        self,
    ) -> list[tuple[str, str]]:
        checks = [
            ('dot', 'workspace graph rendering'),
            ('ffmpeg', 'Auto Launch screen recording'),
        ]
        missing = []
        if desktop_session_type() == 'wayland':
            if not self._gnome_window_extension_status()[0]:
                missing.append(
                    (
                        GNOME_EXTENSION_UUID,
                        'window layout capture and replay on Wayland '
                        f'(install with "{gnome_extension_install_command()}" '
                        'and log in again)',
                    )
                )
        else:
            checks = [
                ('wmctrl', 'window layout capture and replay'),
                (
                    'xprop',
                    'automatic window identification for layout replay',
                ),
                *checks,
            ]
        for command, feature in checks:
            installed, _detail = self._host_shell_status(
                f'command -v {command}'
            )
            if not installed:
                missing.append((command, feature))
        return missing

    @classmethod
    def _gnome_window_extension_status(cls) -> tuple[bool, str]:
        """Return whether the bundled GNOME Shell window extension responds."""
        return cls._host_command_status(
            [
                'gdbus',
                'call',
                '--session',
                '--dest',
                'org.gnome.Shell',
                '--object-path',
                '/org/gnome/Shell/Extensions/MobipickWinCtl',
                '--method',
                'org.gnome.Shell.Extensions.MobipickWinCtl.Version',
            ]
        )

    def _log_optional_dependency_warnings(self) -> None:
        """Describe unavailable optional features in the GUI Log tab."""
        if self._bool_config_value(
            os.environ.get(
                'MOBIPICK_GUI_SUPPRESS_OPTIONAL_DEPENDENCY_WARNINGS'
            )
        ):
            return
        platform = os.environ.get('QT_QPA_PLATFORM', '').strip().lower()
        if platform == 'offscreen':
            return
        def report(missing: list[tuple[str, str]]) -> None:
            if not missing:
                return
            details = '; '.join(
                f'{command}: {feature} will not be available'
                for command, feature in missing
            )
            self._console_log(
                1,
                'Optional host dependencies are missing. '
                f'{details}. Suppress this warning with '
                'MOBIPICK_GUI_SUPPRESS_OPTIONAL_DEPENDENCY_WARNINGS=1.',
            )

        self._async_tasks.submit(
            self._missing_optional_dependency_features,
            on_result=report,
        )

    @staticmethod
    def _host_command_status(
        args: list[str],
        *,
        timeout: float = 4.0,
    ) -> tuple[bool, str]:
        try:
            cp = subprocess.run(
                args,
                check=False,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                timeout=timeout,
            )
        except FileNotFoundError:
            return False, f'command not found: {args[0]}'
        except subprocess.TimeoutExpired:
            return False, f'command timed out: {shlex.join(args)}'
        except OSError as exc:
            return False, str(exc)
        output = (cp.stdout or cp.stderr or '').strip()
        if cp.returncode == 0:
            return True, output
        detail = output or f'exit code {cp.returncode}'
        return False, detail

    @classmethod
    def _host_shell_status(
        cls,
        command: str,
        *,
        timeout: float = 4.0,
    ) -> tuple[bool, str]:
        return cls._host_command_status(
            ['bash', '-lc', command],
            timeout=timeout,
        )

    def _gnome_extension_advice(self, install_command: str) -> str:
        """Explain why installed extension files are not answering."""
        state = gnome_extension_state()
        shell_major = gnome_shell_major_version()
        if state == 'OUT OF DATE' and shell_major.isdigit() and int(shell_major) < 45:
            return (
                f'GNOME Shell {shell_major} is older than 45, the first '
                'version the window extension supports (Ubuntu 24.04 and '
                'newer). Window layout capture and replay stay unavailable '
                'on this Wayland session; use an X11 session for them. '
            )
        if state == 'OUT OF DATE':
            return (
                'GNOME Shell refuses the installed extension as OUT OF DATE: '
                'its metadata does not list this GNOME Shell version'
                + (f' ({shell_major})' if shell_major else '')
                + f'. Run "{install_command}" again, which adds the running '
                'version, then log out and back in once. '
            )
        if state == 'ERROR':
            return (
                'GNOME Shell loaded the extension but it failed (state '
                'ERROR); see "journalctl --user -b" for the JavaScript error. '
            )
        if state in {'INACTIVE', 'INITIALIZED'}:
            return (
                f'The extension is installed but disabled (state {state}). '
                f'Run "gnome-extensions enable {GNOME_EXTENSION_UUID}". '
            )
        if state:
            return (
                f'The extension is in state {state} but does not answer on '
                'D-Bus. Log out and back in, then run the checks again. '
            )
        return (
            'The extension files are installed but GNOME Shell has not '
            'loaded them yet: GNOME Shell only scans for new extensions at '
            'login. Log out and back in, then run the checks again. '
        )

    @classmethod
    def _installable_nvidia_driver(
        cls,
        recommended: str,
        candidates: list[str],
    ) -> tuple[str, str]:
        """Pick the driver flavour whose packages apt can actually install.

        Ubuntu's archive sometimes publishes the signed kernel modules of a
        driver series before the matching user-space packages (or the other
        way round), and then ``ubuntu-drivers install`` of the recommended
        flavour fails with unsatisfiable dependencies.  Dry-run each
        candidate (recommended first, then the newest open flavours) with
        apt and take the first that resolves.  Returns the package name
        and a note when the recommended flavour was skipped.
        """
        release_ok, release = cls._host_shell_status(
            '. /etc/os-release && echo "$VERSION_ID"'
        )
        release = release.strip() if release_ok else ''

        def resolves(package: str) -> bool:
            modules = (
                package.replace('nvidia-driver-', 'linux-modules-nvidia-')
                + (f'-generic-hwe-{release}' if release else '-generic')
            )
            ok, _detail = cls._host_shell_status(
                f'apt-get -s install {shlex.quote(package)} '
                f'{shlex.quote(modules)} >/dev/null 2>&1',
                timeout=30.0,
            )
            return ok

        def series(package: str) -> int:
            match = re.search(r'nvidia-driver-(\d+)', package)
            return int(match.group(1)) if match else 0

        ordered = [recommended] if recommended else []
        open_first = sorted(
            (c for c in candidates if c and c != recommended),
            key=lambda c: (not c.endswith('-open'), -series(c)),
        )
        ordered.extend(open_first)
        if not ordered:
            return '', ''
        if not shutil.which('apt-get'):
            return ordered[0], ''
        for package in ordered:
            if resolves(package):
                if recommended and package != recommended:
                    return package, (
                        f'The recommended {recommended} cannot be installed '
                        'right now: its signed kernel modules and user-space '
                        'packages are at different versions in the Ubuntu '
                        f'archive (apt dry run fails). {package} resolves, so '
                        'install that one; switch to the recommended series '
                        'later with one ubuntu-drivers call once the archive '
                        'has caught up.'
                    )
                return package, ''
        return ordered[0], (
            'No driver flavour currently resolves in an apt dry run; run '
            '"sudo apt update" and try again, or check the Ubuntu archive '
            'status for nvidia-graphics-drivers.'
        )

    @staticmethod
    def _ubuntu_drivers_spec(package: str) -> str:
        """Turn "nvidia-driver-595-open" into the ubuntu-drivers spec "nvidia:595-open".

        ``ubuntu-drivers install <spec>`` picks the pre-signed
        linux-modules-nvidia package for the running kernel, which a plain
        ``apt install nvidia-driver-...`` does not; that matters under
        Secure Boot.
        """
        prefix = 'nvidia-driver-'
        if package.startswith(prefix) and len(package) > len(prefix):
            return 'nvidia:' + package[len(prefix):]
        return ''

    @classmethod
    def _nvidia_driver_dependency(cls) -> HostDependency:
        """Check for an NVIDIA GPU with a working proprietary driver.

        The NVIDIA Container Toolkit (next wizard step) needs the host
        driver: without it every GPU container fails with "failed to
        initialize NVML: ERROR_LIBRARY_NOT_FOUND".  A fresh Ubuntu boots
        the GPU on the open-source nouveau module, which does not provide
        NVML, so nvidia-smi is the decisive probe.
        """
        gpu_command = "lspci -d 10de: -nn 2>/dev/null | grep -E 'VGA|3D|Display'"
        smi_command = (
            'nvidia-smi --query-gpu=name,driver_version --format=csv,noheader'
        )
        modules_command = (
            "lsmod | awk '$1 == \"nvidia\" || $1 == \"nouveau\" {print $1}'"
        )
        recommended_command = (
            "ubuntu-drivers devices 2>/dev/null | awk '/recommended/ {print $3}'"
        )
        candidates_command = (
            "ubuntu-drivers devices 2>/dev/null "
            "| awk '/^driver/ && /nvidia-driver-/ && !/server/ {print $3}'"
        )
        secure_boot_command = 'mokutil --sb-state 2>/dev/null'
        check_commands = [
            gpu_command,
            smi_command,
            modules_command,
            recommended_command,
            secure_boot_command,
        ]
        gpu_ok, gpu_detail = cls._host_shell_status(gpu_command)
        gpu_detail = gpu_detail.strip()
        smi_ok, smi_detail = cls._host_shell_status(smi_command)
        smi_detail = smi_detail.strip()
        _modules_ok, modules_detail = cls._host_shell_status(modules_command)
        modules = set(modules_detail.split())
        _rec_ok, recommended = cls._host_shell_status(recommended_command)
        recommended = recommended.strip().splitlines()[0].strip() if recommended.strip() else ''
        _cand_ok, candidates_detail = cls._host_shell_status(candidates_command)
        candidates = [line.strip() for line in candidates_detail.splitlines() if line.strip()]
        _sb_ok, secure_boot = cls._host_shell_status(secure_boot_command)
        secure_boot_on = 'enabled' in secure_boot.lower()

        install_commands: list[str] = []
        if smi_ok and smi_detail:
            installed = True
            reason = (
                f'NVIDIA driver is loaded: {smi_detail.replace(chr(10), "; ")}.'
            )
        elif not gpu_ok or not gpu_detail:
            installed = False
            reason = (
                'No NVIDIA GPU was found on the PCI bus (lspci -d 10de:). '
                'Mobipick Labs needs a CUDA capable NVIDIA GPU for Gazebo, '
                'RViz and the perception containers. '
                f'Probe output: {gpu_detail or "no NVIDIA VGA/3D device"}; '
                f'nvidia-smi: {smi_detail or "not available"}.'
            )
        else:
            installed = False
            details = [
                f'An NVIDIA GPU is present ({gpu_detail.splitlines()[0]}) but '
                'the proprietary driver is not working: '
                f'nvidia-smi {"failed: " + smi_detail if smi_detail else "was not found"}.'
            ]
            if 'nouveau' in modules and 'nvidia' not in modules:
                details.append(
                    'The GPU runs on the open-source nouveau module, which '
                    'the NVIDIA Container Toolkit cannot use.'
                )
            elif 'nvidia' in modules:
                details.append(
                    'The nvidia kernel module is loaded but nvidia-smi '
                    'fails: the user-space packages (nvidia-utils) are '
                    'missing or do not match the module; reinstall the '
                    'driver and reboot.'
                )
            else:
                details.append(
                    'No NVIDIA kernel module is loaded: the driver is not '
                    'installed, or the system was not rebooted after '
                    'installing it.'
                )
            chosen, skew_note = cls._installable_nvidia_driver(
                recommended, candidates
            )
            driver_spec = cls._ubuntu_drivers_spec(chosen)
            if recommended:
                details.append(
                    f'Ubuntu recommends {recommended}'
                    + (
                        ' (the open kernel module flavour, required for '
                        'recent GPUs).'
                        if recommended.endswith('-open')
                        else '.'
                    )
                )
            if skew_note:
                details.append(skew_note)
            if secure_boot_on:
                details.append(
                    'Secure Boot is enabled: ubuntu-drivers installs '
                    "Canonical's pre-signed kernel modules, so no MOK "
                    'enrollment is needed; only if the install builds a '
                    'DKMS module instead, set the MOK password it asks for '
                    'and choose "Enroll MOK" at the next boot.'
                )
            details.append('Reboot after the installation.')
            reason = ' '.join(details)
            install_commands = [
                '# Install the NVIDIA driver Ubuntu recommends for this GPU '
                '(pre-signed modules, nouveau gets blacklisted).',
                'sudo apt update',
                (
                    f'sudo ubuntu-drivers install {driver_spec}'
                    if driver_spec
                    else 'sudo ubuntu-drivers install'
                ),
                '# Do not use the NVIDIA .run installer or the CUDA '
                'repository driver: they fight apt on kernel updates and '
                'are unsigned under Secure Boot.',
            ]
            install_commands.append(
                '# Then reboot and run the checks again: sudo reboot '
                '(over ssh, where the desktop login inhibits it: '
                'sudo systemctl reboot -i).'
            )
        return HostDependency(
            key='nvidia_driver',
            label='NVIDIA driver',
            package='',
            installed=installed,
            reason=reason,
            required=True,
            check_commands=check_commands,
            install_commands=install_commands,
        )

    @classmethod
    def _session_restart_hint(cls, required_group: str) -> str:
        """Say how to get a desktop session whose groups include the group.

        On a systemd desktop (GNOME, KDE) applications are children of the
        user's ``systemd --user`` manager and inherit its groups.  That
        manager outlives a logout while any other session of the user is
        open, typically an ssh login, so logging out and back in changes
        nothing.  Detect that from the manager's own groups.
        """
        user = os.environ.get('USER', '') or 'the user'
        manager_ok, manager_groups = cls._host_shell_status(
            'systemd-run --user --pipe --quiet --collect id -nG'
        )
        if manager_ok and required_group not in set(manager_groups.split()):
            return (
                'Logging out and back in is not enough here: the user '
                'session manager (systemd --user) keeps the old groups while '
                'another login of this user is open, usually an ssh session. '
                f'Close those logins, then run "loginctl terminate-user {user}" '
                'from a text console or another machine, or reboot.'
            )
        return 'Log out and back in.'

    @classmethod
    def _docker_apt_candidate_status(
        cls,
        packages: list[str],
    ) -> tuple[bool, str]:
        lines: list[str] = []
        missing: list[str] = []
        for package in packages:
            ok, output = cls._host_shell_status(
                'apt-cache policy '
                + shlex.quote(package)
                + r" | awk '/Candidate:/ {print $2; exit}'",
            )
            candidate = output.strip() if ok else ''
            if not candidate or candidate == '(none)':
                missing.append(package)
                candidate = candidate or '(none)'
            lines.append(f'{package}: {candidate}')
        if missing:
            lines.append('missing candidates: ' + ', '.join(missing))
            return False, '; '.join(lines)
        return True, '; '.join(lines)

    def _host_dependency_statuses(self) -> list[HostDependency]:
        docker_packages = [
            'docker-ce',
            'docker-ce-cli',
            'containerd.io',
            'docker-buildx-plugin',
            'docker-compose-plugin',
        ]
        apt_candidate_commands = [
            'apt-cache policy '
            + shlex.quote(package)
            + r" | awk '/Candidate:/ {print $2; exit}'"
            for package in docker_packages
        ]
        repo_command = (
            r'grep -R "download.docker.com/linux/ubuntu" '
            r'/etc/apt/sources.list /etc/apt/sources.list.d/*.list '
            r'2>/dev/null'
        )
        snap_command = (
            'if command -v snap >/dev/null 2>&1 '
            '&& snap list docker >/dev/null 2>&1; then '
            'snap list docker; exit 1; '
            'else echo "Snap Docker not detected."; fi'
        )
        systemd_command = 'ps -p 1 -o comm='
        docker_probe_commands = [
            *apt_candidate_commands,
            repo_command,
            snap_command,
            systemd_command,
            'systemctl is-active docker',
            'systemctl is-active containerd',
            'id -nG',
            'ls -l /var/run/docker.sock',
            'command -v docker',
            'docker ps',
        ]
        compose_probe_commands = [
            *apt_candidate_commands,
            repo_command,
            'docker compose version',
            'docker compose run --help',
        ]
        apt_candidates_ok, apt_candidate_detail = (
            self._docker_apt_candidate_status(docker_packages)
        )
        repo_ok, repo_detail = self._host_shell_status(repo_command)
        snap_ok, snap_detail = self._host_shell_status(snap_command)
        systemd_ok, systemd_detail = self._host_shell_status(systemd_command)
        has_systemd = systemd_ok and systemd_detail.strip() == 'systemd'
        if has_systemd:
            docker_service_ok, docker_service_detail = self._host_command_status(
                ['systemctl', 'is-active', 'docker']
            )
            containerd_service_ok, containerd_service_detail = (
                self._host_command_status(['systemctl', 'is-active', 'containerd'])
            )
        else:
            docker_service_ok = False
            containerd_service_ok = False
            docker_service_detail = 'systemd is not PID 1'
            containerd_service_detail = 'systemd is not PID 1'
        _groups_ok, groups_detail = self._host_command_status(['id', '-nG'])
        _socket_ok, socket_detail = self._host_command_status(
            ['ls', '-l', '/var/run/docker.sock']
        )

        docker_path_ok, docker_path_detail = self._host_shell_status(
            'command -v docker'
        )
        if docker_path_ok:
            docker_path = docker_path_detail or 'docker'
            docker_ok, docker_detail = self._host_command_status(['docker', 'ps'])
            if docker_ok:
                docker_reason = 'Docker daemon is reachable by the current user.'
            else:
                details = [
                    f'Docker command was found at {docker_path}, but '
                    f'"docker ps" failed: {docker_detail}.',
                ]
                if not repo_ok:
                    details.append(
                        'Docker apt repository was not detected in apt '
                        f'sources: {repo_detail}.'
                    )
                if not apt_candidates_ok:
                    details.append(
                        f'Docker apt candidate check failed: {apt_candidate_detail}.'
                    )
                if not snap_ok:
                    details.append(f'Snap Docker appears to be installed: {snap_detail}.')
                if has_systemd:
                    if not containerd_service_ok:
                        details.append(
                            f'containerd service is not active: {containerd_service_detail}.'
                        )
                    if not docker_service_ok:
                        details.append(
                            f'docker service is not active: {docker_service_detail}.'
                        )
                else:
                    details.append(
                        'systemd is not PID 1; Docker service management with '
                        'systemctl may not work in this environment.'
                    )
                details.extend([
                    f'Current groups: {groups_detail or "(unknown)"}.',
                    f'Docker socket: {socket_detail or "(missing)"}.',
                ])
                session_groups = set((groups_detail or '').split())
                _member_ok, member_detail = self._host_shell_status(
                    'getent group docker | cut -d: -f4 | tr , " "'
                )
                if (
                    'docker' not in session_groups
                    and os.environ.get('USER', '') in set(member_detail.split())
                ):
                    details.append(
                        'This user is already in the docker group, but this '
                        'desktop session started before that change. '
                        + self._session_restart_hint('docker')
                        + ' Then start the GUI and run the checks again; '
                        'nothing else is missing.'
                    )
                else:
                    details.append(
                        'Start Docker and make sure this user is in the docker '
                        'group; log out and back in, or run newgrp docker, '
                        'after changing groups.'
                    )
                docker_reason = ' '.join(details)
        else:
            docker_ok = False
            details = [
                'Docker command was not found. Install Docker Engine from '
                "Docker's official Ubuntu apt repository."
            ]
            if not repo_ok:
                details.append(
                    f'Docker apt repository was not detected: {repo_detail}.'
                )
            if not apt_candidates_ok:
                details.append(
                    f'Docker apt candidate check failed: {apt_candidate_detail}.'
                )
            if not snap_ok:
                details.append(f'Snap Docker appears to be installed: {snap_detail}.')
            docker_reason = ' '.join(details)

        compose_ok, compose_detail = self._host_command_status(
            ['docker', 'compose', 'version']
        )
        compose_help_ok, compose_help_detail = self._host_command_status(
            ['docker', 'compose', 'run', '--help']
        )
        docker_compose_ok = compose_ok and compose_help_ok
        if docker_compose_ok:
            compose_reason = (
                'Docker Compose plugin is available'
                + (f': {compose_detail}' if compose_detail else '.')
            )
        elif not compose_ok:
            details = [
                f'"docker compose version" failed: {compose_detail}. Install '
                'the docker-compose-plugin package from Docker\'s official '
                'Ubuntu apt repository.'
            ]
            if not apt_candidates_ok:
                details.append(
                    f'Docker apt candidate check failed: {apt_candidate_detail}.'
                )
            if not repo_ok:
                details.append(
                    f'Docker apt repository was not detected: {repo_detail}.'
                )
            compose_reason = ' '.join(details)
        else:
            compose_reason = (
                f'"docker compose run --help" failed: {compose_help_detail}. '
                'Reinstall the Docker Compose plugin from Docker\'s official '
                'Ubuntu apt repository.'
            )
        wmctrl_ok, wmctrl_detail = self._host_shell_status('command -v wmctrl')
        xprop_ok, xprop_detail = self._host_shell_status('command -v xprop')
        dot_ok, dot_detail = self._host_shell_status('command -v dot')
        ffmpeg_ok, ffmpeg_detail = self._host_shell_status('command -v ffmpeg')
        on_wayland = desktop_session_type() == 'wayland'
        extension_install_command = gnome_extension_install_command()
        window_deps: list[HostDependency] = []
        if on_wayland:
            ext_ok, ext_detail = self._gnome_window_extension_status()
            window_deps.append(
                HostDependency(
                    key='gnome_window_extension',
                    label='GNOME Shell window extension',
                    package='',
                    installed=ext_ok,
                    reason=(
                        'Optional; enables window layout capture and replay '
                        'on Wayland sessions, where wmctrl cannot see native '
                        'windows. '
                        + (
                            self._gnome_extension_advice(
                                extension_install_command
                            )
                            if not ext_ok and gnome_extension_files_installed()
                            else
                            f'Install with "{extension_install_command}" '
                            'and log out and back in. '
                        )
                        + f'Probe output: {ext_detail or "extension not responding"}.'
                    ),
                    check_commands=[
                        f'gnome-extensions info {GNOME_EXTENSION_UUID}',
                    ],
                    install_commands=[
                        '# Install the bundled GNOME Wayland window extension once.',
                        extension_install_command,
                        '# Log out and back in once so GNOME Shell loads it.',
                    ],
                )
            )
        x11_note = (
            ' Only used on X11 sessions; this session is Wayland.'
            if on_wayland
            else ''
        )

        nvidia_dep = self._nvidia_driver_dependency()

        return [
            HostDependency(
                key='docker',
                label='Docker Engine',
                package='docker-ce',
                installed=docker_ok,
                reason=docker_reason,
                required=True,
                check_commands=docker_probe_commands,
            ),
            nvidia_dep,
            HostDependency(
                key='docker_compose',
                label='Docker Compose plugin',
                package='docker-compose-plugin',
                installed=docker_compose_ok,
                reason=compose_reason,
                required=True,
                check_commands=compose_probe_commands,
            ),
            *window_deps,
            HostDependency(
                key='wmctrl',
                label='wmctrl',
                package='wmctrl',
                installed=wmctrl_ok,
                reason=(
                    'Optional; enables window layout capture and replay.'
                    f'{x11_note} '
                    f'Probe output: {wmctrl_detail or "not found"}.'
                ),
                check_commands=['command -v wmctrl'],
            ),
            HostDependency(
                key='xprop',
                label='xprop',
                package='x11-utils',
                installed=xprop_ok,
                reason=(
                    'Optional; helps identify windows for layout replay.'
                    f'{x11_note} '
                    f'Probe output: {xprop_detail or "not found"}.'
                ),
                check_commands=['command -v xprop'],
            ),
            HostDependency(
                key='graphviz',
                label='Graphviz',
                package='graphviz',
                installed=dot_ok,
                reason=(
                    'Optional; renders workspace graphs. '
                    f'Probe output: {dot_detail or "not found"}.'
                ),
                check_commands=['command -v dot'],
            ),
            HostDependency(
                key='ffmpeg',
                label='FFmpeg',
                package='ffmpeg',
                installed=ffmpeg_ok,
                reason=(
                    'Optional; records Auto Launch screen captures. '
                    f'Probe output: {ffmpeg_detail or "not found"}.'
                ),
                check_commands=['command -v ffmpeg'],
            ),
        ]

    def _open_custom_image_builder(self) -> None:
        self._open_setup_wizard(build_custom_default=True)

    def _open_setup_wizard(
        self,
        *,
        build_custom_default: bool = False,
        host_dependencies: list[HostDependency] | None = None,
    ) -> None:
        if self._setup_wizard_dialog:
            self.bring_window_to_front(self._setup_wizard_dialog)
            return
        if host_dependencies is None:
            if getattr(self, '_setup_dependency_probe_pending', False):
                return
            self._setup_dependency_probe_pending = True

            def ready(result: list[HostDependency]) -> None:
                self._setup_dependency_probe_pending = False
                self._open_setup_wizard(
                    build_custom_default=build_custom_default,
                    host_dependencies=result,
                )

            self._async_tasks.submit(
                self._host_dependency_statuses,
                on_result=ready,
                on_error=lambda _exc: ready([]),
            )
            return
        cfg = self._setup_wizard_cfg()
        public_images = self._normalize_image_list(
            cfg.get('public_images')
        ) or [
            str(self._images_cfg.get('default', '') or '').strip()
        ]
        default_image = str(
            self._images_cfg.get('default')
            or (public_images[0] if public_images else '')
        ).strip()
        host_user = str(
            cfg.get('host_user')
            or CONFIG['process']['compose_run_env'].get(
                'MOBIPICK_HOST_USER',
                '',
            )
        ).strip()
        host_uid = str(
            cfg.get('host_uid')
            or CONFIG['process']['compose_run_env'].get('MOBIPICK_UID', '')
        ).strip()
        host_gid = str(
            cfg.get('host_gid')
            or CONFIG['process']['compose_run_env'].get('MOBIPICK_GID', '')
        ).strip()
        base_image = str(
            cfg.get('development_base_image')
            or 'ozkrelo/x_mobipick_labs:noetic-v2.0'
        ).strip()
        target_image = self._default_custom_image_ref(host_user, cfg)
        source_image = str(
            cfg.get('source_image')
            or target_image
            or base_image
            or default_image
        ).strip()
        active = self._workspace_registry.active
        workspace_names = [
            workspace.name
            for workspace in self._workspace_registry.workspaces
        ]
        wizard = ImageSetupWizard(
            public_images=public_images,
            default_image=default_image,
            host_user=host_user,
            host_uid=host_uid,
            host_gid=host_gid,
            base_image=base_image,
            target_image=target_image,
            workspace_names=workspace_names,
            active_workspace=active,
            build_custom_default=build_custom_default,
            configuration_paths=[
                (label, str(path))
                for label, path in user_configuration_paths(
                    workspace_registry_path=self._workspace_registry.path,
                    window_layout_template=self._window_layout_path_template,
                )
            ],
            source_master_folder=self._default_source_master_folder(),
            source_workspace_name=str(
                cfg.get('source_workspace_name')
                or 'clean_mobipick_labs_ws'
            ).strip(),
            source_repository=str(
                cfg.get('source_repository')
                or 'https://github.com/DFKI-NI/mobipick_labs.git'
            ).strip(),
            source_branch=str(cfg.get('source_branch') or 'noetic').strip(),
            source_image=source_image,
            install_source_default=self._bool_config_value(
                cfg.get('source_install_by_default', False)
            ),
            image_blacklist=self._image_blacklist_patterns(),
            host_dependencies=host_dependencies,
            host_dependency_refresher=lambda: self._refresh_setup_dependencies(
                wizard
            ),
            host_dependency_report_handler=(
                self._open_setup_dependency_report
            ),
            simulation_test_start_handler=lambda: (
                self._start_setup_simulation_test(wizard)
            ),
            simulation_test_stop_handler=self._stop_setup_simulation_test,
            simulation_test_report_handler=(
                self._open_setup_simulation_report
            ),
            parent=None,   # top-level: moves independently
        )
        wizard.set_setup_start_handler(
            lambda selection: self._apply_setup_wizard(
                selection,
                wizard=wizard,
            )
        )
        wizard.finished.connect(self._on_setup_wizard_closed)
        self._setup_wizard_dialog = wizard
        wizard.show()

    def _refresh_setup_dependencies(
        self, wizard: ImageSetupWizard
    ) -> None:
        """Refresh setup probes without holding the GUI event loop."""
        def ready(dependencies: list[HostDependency]) -> None:
            try:
                wizard.apply_host_dependencies(dependencies)
                wizard._finish_dependency_check()
            except RuntimeError:
                pass

        self._async_tasks.submit(
            self._host_dependency_statuses,
            on_result=ready,
            on_error=lambda _exc: ready([]),
        )
        return None

    def _open_setup_dependency_report(self, setup_diagnostics: str) -> None:
        def _context() -> dict:
            context = self._build_bug_report_context()
            context['setup_diagnostics'] = setup_diagnostics
            return context

        if self._bug_report_dialog:
            self._bug_report_dialog.close()
        dialog = BugReportDialog(
            _context,
            None,   # top-level: moves independently
            initial_notes='Host dependency checks failed during setup.',
            initial_checked_keys={
                'ubuntu_version',
                'gui_version',
                'setup_diagnostics',
                'log_tab',
                'user_notes',
            },
        )
        dialog.finished.connect(self._on_bug_report_dialog_closed)
        self._bug_report_dialog = dialog
        dialog.show()

    def _open_setup_simulation_report(self, setup_diagnostics: str) -> None:
        """Open a prefilled report for a failed final visibility test."""
        failure_match = re.search(
            r'^Launch failure: (.+)$', setup_diagnostics, re.M
        )
        launch_failure = failure_match.group(1).strip() if failure_match else ''

        def _context() -> dict:
            context = self._build_bug_report_context()
            context['setup_diagnostics'] = setup_diagnostics
            return context

        if self._bug_report_dialog:
            self._bug_report_dialog.close()
        dialog = BugReportDialog(
            _context,
            None,   # top-level: moves independently
            initial_notes=(
                'The setup wizard simulation test failed before Gazebo '
                f'started: {launch_failure}'
                if launch_failure else
                'The setup wizard simulation test ran, but no Gazebo window '
                'was visible.'
            ),
            initial_checked_keys={
                'ubuntu_version',
                'nvidia_smi',
                'gui_version',
                'docker_images',
                'selected_workspace',
                'selected_image_match',
                'setup_diagnostics',
                'log_tab',
                'user_notes',
            },
        )
        dialog.finished.connect(self._on_bug_report_dialog_closed)
        self._bug_report_dialog = dialog
        dialog.show()

    def _start_setup_simulation_test(self, wizard: ImageSetupWizard) -> bool:
        """Launch an image-default simulation and stream output to the wizard."""
        if any(
            tab.key == 'setup-wizard-simulation-test' and tab.is_running()
            for tab in self._setup_wizard_process_tabs
        ):
            return False
        tab = ProcessTab(
            'setup-wizard-simulation-test',
            'Simulation Test',
            self,
            closable=False,
            output=wizard.simulation_test_output,
            notify_parent_finished=False,
        )
        self._setup_wizard_process_tabs.append(tab)
        exec_id = uuid.uuid4().hex
        tab.exec_id = exec_id
        tab.container_name = f'mobipick-setup-test-{exec_id[:10]}'
        selected_image = self._setup_simulation_test_image(
            wizard.selection().default_image
        )
        workspace_env = self._workspace_runtime_env(workspace_name='')
        test_overrides = {
            **workspace_env,
            **self._image_runtime_env(
                workspace_env,
                image_ref=selected_image,
            ),
            'MOBIPICK_CONTAINER_USER': 'root',
            'ROS_MASTER_URI': 'http://mobipick:11311',
        }
        if selected_image:
            test_overrides['MOBIPICK_IMAGE'] = selected_image
        tab.set_environment_overrides(test_overrides)
        wizard.simulation_test_output.enqueue(
            False,
            'Setup smoke test image: '
            f'{selected_image or "Docker Compose default"}\n'
            'Host workspace mounting is disabled for this test.\n',
        )
        args = [
            'compose', 'run', '--rm', '--use-aliases',
            '--name', tab.container_name,
            '--label', f'mobipick.exec={exec_id}',
            '--label', 'mobipick.tab=setup-wizard-simulation-test',
            *self._compose_env_args(
                test_overrides,
                container_name=tab.container_name,
            ),
            'mobipick', 'bash', '-lc',
            self._wrap_line_buffered(DEFAULT_BUTTON_COMMANDS['sim']),
        ]

        def finished(code: int, _status) -> None:
            self._release_xhost(tab, log_key='log')
            wizard.simulation_test_finished(code)

        tab.proc.finished.connect(finished)
        error_signal = getattr(tab.proc, 'errorOccurred', None)
        if error_signal is not None:
            error_signal.connect(
                lambda _error: self._release_xhost(tab, log_key='log')
            )

        def launch() -> None:
            self._claim_xhost(
                tab,
                'setup-wizard-simulation-test',
                log_key='log',
                on_finished=lambda: tab.start_program('docker', args),
            )

        network_result = self._ensure_network(
            log_key='log', on_finished=launch
        )
        if network_result is True:  # compatibility with simple test doubles
            launch()
        return True

    def _setup_simulation_test_image(self, default_image: str) -> str:
        """Choose the simplest locally available image for the smoke test."""
        repository_priority = (
            'mobipick_labs',
            'x_mobipick_labs',
        )
        available_images = list(
            dict.fromkeys(getattr(self, '_image_choices', []))
        )
        portable_images = [
            image
            for image in available_images
            if (
                self._image_container_user(image) == 'root'
                and not self._image_supports_host_workspaces(image)
            )
        ]
        for repository_name in repository_priority:
            for image in portable_images:
                repository, _tag = self._split_image_ref(image)
                if repository.rsplit('/', 1)[-1] == repository_name:
                    return image
        return str(default_image or '').strip()

    def _stop_setup_simulation_test(self) -> None:
        """Stop any simulation visibility test started by the wizard."""
        for tab in self._setup_wizard_process_tabs:
            if tab.key != 'setup-wizard-simulation-test':
                continue
            if tab.is_running():
                tab.proc.terminate()
                self._graceful_stop_container(
                    tab.container_name,
                    tab,
                    exec_id=tab.exec_id,
                    on_finished=lambda tab=tab: self._release_xhost(
                        tab, log_key='log'
                    ),
                )
            else:
                self._release_xhost(tab, log_key='log')

    def _default_source_master_folder(self) -> str:
        if self._workspace_registry.master_folder:
            return self._workspace_registry.master_folder
        host_home = str(
            CONFIG['process']['qprocess_env'].get(
                'MOBIPICK_HOST_HOME',
                '',
            )
        ).strip()
        if host_home:
            return str(Path(host_home).expanduser() / 'ros_ws')
        return str(Path.home() / 'ros_ws')

    def _on_setup_wizard_closed(self, _result: int) -> None:
        for tab in list(self._setup_wizard_process_tabs):
            tab.stop_for_shutdown()
        self._setup_wizard_process_tabs.clear()
        self._setup_wizard_dialog = None

    def _default_custom_image_ref(self, host_user: str, cfg: dict) -> str:
        repo = str(
            cfg.get('development_image_repository')
            or 'ozkrelo/x_mobipick_labs'
        ).strip()
        template = str(
            cfg.get('development_image_tag_template')
            or '{user}_user_from_2.0'
        )
        safe_user = self._safe_image_tag_part(host_user or 'user')
        try:
            tag = template.format(user=safe_user)
        except (KeyError, ValueError):
            tag = f'{safe_user}_user_from_2.0'
        tag = self._safe_image_tag_part(tag)
        return f'{repo}:{tag}' if repo else tag

    @staticmethod
    def _safe_image_tag_part(value: str) -> str:
        cleaned = re.sub(r'[^A-Za-z0-9_.-]+', '-', str(value).strip())
        cleaned = cleaned.strip('.-')
        return cleaned or 'user'

    @staticmethod
    def _normalize_image_list(value) -> list[str]:
        if isinstance(value, str):
            raw_items = re.split(r'[\n,]+', value)
        elif isinstance(value, list):
            raw_items = value
        else:
            raw_items = []
        images: list[str] = []
        for item in raw_items:
            image = str(item).strip()
            if image and image not in images:
                images.append(image)
        return images

    def _image_blacklist_patterns(self) -> list[str]:
        images_cfg = self.__dict__.get('_images_cfg', {}) or {}
        return self._normalize_image_list(images_cfg.get('blacklist'))

    def _image_discovery_filters(self) -> list[str]:
        images_cfg = self.__dict__.get('_images_cfg', {}) or {}
        return self._normalize_image_list(images_cfg.get('discovery_filters'))

    @staticmethod
    def _image_ref_matches_pattern(image_ref: str, pattern: str) -> bool:
        image_text = str(image_ref or '').strip().lower()
        pattern_text = str(pattern or '').strip().lower()
        if not image_text or not pattern_text:
            return False
        if fnmatchcase(image_text, pattern_text):
            return True
        if not any(char in pattern_text for char in '*?['):
            return pattern_text in image_text
        return False

    def _image_ref_blacklisted(
        self,
        image_ref: str,
        patterns: list[str] | None = None,
    ) -> bool:
        active_patterns = (
            patterns
            if patterns is not None
            else self._image_blacklist_patterns()
        )
        return any(
            self._image_ref_matches_pattern(image_ref, pattern)
            for pattern in active_patterns
        )

    def _open_image_blacklist_dialog(self) -> None:
        self._async_tasks.submit(
            lambda: self._discover_filtered_image_records(
                blacklist_patterns=[], discovery_filters=[]
            ),
            on_result=lambda result: self._show_image_blacklist_dialog(
                result[0]
            ),
            on_error=lambda _exc: self._show_image_blacklist_dialog([]),
        )

    def _show_image_blacklist_dialog(
        self, records: list[dict[str, str]]
    ) -> None:
        image_refs = [
            record.get('ref', '')
            for record in records
            if record.get('ref')
        ]
        if not image_refs:
            image_refs = list(getattr(self, '_image_choices', []))
        dialog = ImageBlacklistDialog(
            self._image_blacklist_patterns(),
            self._image_discovery_filters(),
            image_refs,
            self._image_ref_matches_pattern,
            None,   # top-level: moves independently
        )
        if dialog.exec_() != QDialog.Accepted:
            return
        patterns = dialog.patterns()
        discovery_filters = dialog.discovery_filters()
        try:
            save_user_config_update(
                {
                    'images': {
                        'blacklist': patterns,
                        'discovery_filters': discovery_filters,
                    }
                }
            )
        except OSError as exc:
            popups.warning(
                self,
                'Docker Image Filters',
                f'Failed to save image filters:\n{exc}',
            )
            return
        self._images_cfg['discovery_filters'] = discovery_filters
        self._images_cfg['blacklist'] = patterns
        CONFIG['images']['discovery_filters'] = discovery_filters
        CONFIG['images']['blacklist'] = patterns
        self._load_available_images(show_feedback=False)
        self._log_info('docker image filters updated')

    def _apply_setup_wizard(
        self,
        selection: SetupWizardSelection,
        *,
        wizard: ImageSetupWizard | None = None,
    ) -> bool:
        if selection.default_image:
            self._images_cfg['default'] = selection.default_image
        profile = None
        if selection.build_custom_image:
            validation_error = self._validate_custom_image_selection(selection)
            if validation_error:
                popups.warning(self, 'Build Custom Image', validation_error)
                return False
            profile = self._custom_image_profile(selection)
            self._upsert_runtime_image_profile(profile)
        if selection.install_source_workspace:
            validation_error = self._validate_source_workspace_selection(
                selection
            )
            if validation_error:
                popups.warning(
                    self,
                    'Install mobipick_labs Source',
                    validation_error,
                )
                return False
        pull_public_images_automatically = (
            selection.pull_public_images
            and selection.public_images
            and selection.public_image_pull_mode != 'manual'
        )
        if pull_public_images_automatically:
            if not self._confirm_host_image_pull(selection.public_images):
                return False
        elif selection.pull_public_images and selection.public_images:
            if not self._confirm_manual_image_pull(selection.public_images):
                return False

        updates = {
            'setup_wizard': {
                'completed': bool(selection.remember_completion),
                'host_user': selection.host_user,
                'host_uid': selection.host_uid,
                'host_gid': selection.host_gid,
                'public_images': selection.public_images,
                'development_base_image': selection.base_image,
                'development_image_repository': self._split_image_ref(
                    selection.target_image
                )[0],
                'development_image_tag_template': (
                    self._split_image_ref(selection.target_image)[1]
                    or '{user}_user_from_2.0'
                ),
                'source_repository': selection.source_repository,
                'source_branch': selection.source_branch,
                'source_workspace_name': selection.source_workspace_name,
                'source_image': selection.source_image,
                'source_install_by_default': (
                    selection.install_source_workspace
                ),
            },
            'images': {
                'default': selection.default_image,
                'blacklist': list(selection.image_blacklist),
            },
        }
        if profile:
            updates['images']['profiles'] = list(
                self._images_cfg.get('profiles', [])
            )
        try:
            save_user_config_update(updates)
        except OSError as exc:
            popups.warning(
                self,
                'Setup Wizard',
                f'Failed to save setup settings:\n{exc}',
            )
            return False

        self._images_cfg = CONFIG['images']
        self._image_profiles = self._normalize_image_profiles(
            self._images_cfg.get('profiles', [])
        )

        if selection.install_desktop_launcher:
            def installed(result: tuple[Path, bool]) -> None:
                desktop_file, pinned = result
                dock_status = (
                    'added to the Ubuntu dock'
                    if pinned
                    else 'already present in the Ubuntu dock'
                )
                launcher_summary = (
                    f'Installed application launcher: {desktop_file} '
                    f'({dock_status}).'
                )
                self._log_info(launcher_summary)
                self._continue_setup_wizard_apply(
                    selection,
                    wizard,
                    pull_public_images_automatically,
                    True,
                    launcher_summary,
                )

            def install_failed(exc: BaseException) -> None:
                launcher_summary = (
                    f'Failed to install the application launcher: {exc}'
                )
                self._log_info(launcher_summary)
                self._continue_setup_wizard_apply(
                    selection,
                    wizard,
                    pull_public_images_automatically,
                    False,
                    launcher_summary,
                )

            self._async_tasks.submit(
                install_desktop_launcher,
                on_result=installed,
                on_error=install_failed,
            )
            return True

        return self._continue_setup_wizard_apply(
            selection,
            wizard,
            pull_public_images_automatically,
            True,
            '',
        )

    def _continue_setup_wizard_apply(
        self,
        selection: SetupWizardSelection,
        wizard: ImageSetupWizard | None,
        pull_public_images_automatically: bool,
        launcher_success: bool,
        launcher_summary: str,
    ) -> bool:

        if wizard is not None:
            self._run_setup_wizard_sequence(
                wizard,
                selection,
                pull_public_images_automatically=pull_public_images_automatically,
                launcher_success=launcher_success,
                launcher_summary=launcher_summary,
            )
            return True

        source_started = False

        def start_source_once() -> None:
            nonlocal source_started
            if source_started or not selection.install_source_workspace:
                return
            source_started = True
            self._start_source_workspace_install(selection)

        wait_for_custom_image = (
            selection.install_source_workspace
            and selection.build_custom_image
            and selection.source_image == selection.target_image
        )
        wait_for_public_pull = (
            selection.install_source_workspace
            and not wait_for_custom_image
            and pull_public_images_automatically
            and selection.source_image in selection.public_images
        )

        if pull_public_images_automatically:
            if wait_for_public_pull:
                self._start_image_pulls(
                    selection.public_images,
                    on_success=start_source_once,
                )
            else:
                self._start_image_pulls(selection.public_images)
        if selection.build_custom_image:
            if wait_for_custom_image:
                self._start_custom_image_build(
                    selection,
                    on_success=start_source_once,
                )
            else:
                self._start_custom_image_build(selection)
        if selection.install_source_workspace and not (
            wait_for_custom_image or wait_for_public_pull
        ):
            start_source_once()

        if self._image_choices:
            self._load_available_images(show_feedback=False)
        self._log_info('setup wizard settings saved')
        return True

    def _run_setup_wizard_sequence(
        self,
        wizard: ImageSetupWizard,
        selection: SetupWizardSelection,
        *,
        pull_public_images_automatically: bool,
        launcher_success: bool = True,
        launcher_summary: str = '',
    ) -> None:
        wizard.begin_setup()
        self._setup_wizard_process_tabs.clear()
        summary: list[str] = [
            'Saved setup wizard configuration.',
            f'Default Docker image: {selection.default_image or "(not set)"}',
        ]
        if selection.image_blacklist:
            summary.append(
                'Image blacklist: ' + ', '.join(selection.image_blacklist)
            )
        else:
            summary.append('Image blacklist: no patterns configured.')
        if launcher_summary:
            summary.append(launcher_summary)
        steps: deque[tuple[str, Callable[[Callable[[int], None]], bool]]] = deque()

        if pull_public_images_automatically:
            images_text = ', '.join(selection.public_images)
            steps.append((
                f'Pulled public image(s): {images_text}',
                lambda done: self._start_image_pulls(
                    selection.public_images,
                    tab=self._setup_wizard_process_tab(
                        wizard,
                        'setup-wizard-pull-images',
                        'Pull Images',
                    ),
                    on_finished=done,
                ),
            ))
        elif selection.pull_public_images and selection.public_images:
            summary.append(
                'Manual pull confirmed for: '
                + ', '.join(selection.public_images)
            )

        if selection.build_custom_image:
            steps.append((
                f'Built custom development image: {selection.target_image}',
                lambda done: self._start_custom_image_build(
                    selection,
                    tab=self._setup_wizard_process_tab(
                        wizard,
                        'setup-wizard-build-image',
                        'Build Image',
                    ),
                    on_finished=done,
                ),
            ))

        if selection.install_source_workspace:
            workspace_path = (
                Path(selection.source_master_folder).expanduser()
                / selection.source_workspace_name
            )
            steps.append((
                'Installed source workspace: '
                f'{workspace_path.resolve()}',
                lambda done: self._start_source_workspace_install(
                    selection,
                    tab=self._setup_wizard_process_tab(
                        wizard,
                        'setup-wizard-source-workspace',
                        'Install Source',
                    ),
                    on_finished=done,
                ),
            ))

        summary.append(
            'Docker cp paths were left unchanged. Configure them later from '
            'Tools > Docker > Configure Docker cp Paths if needed.'
        )
        total_steps = len(steps)

        def finish(success: bool) -> None:
            self._load_available_images(show_feedback=False)
            self._log_info('setup wizard settings saved')
            wizard.complete_setup(
                success=success and launcher_success,
                summary_lines=summary,
            )

        def start_next() -> None:
            if not steps:
                finish(True)
                return
            label, starter = steps.popleft()
            step_number = total_steps - len(steps)
            step_label = f'Step {step_number}/{total_steps}: {label}'
            wizard.progress_status_label.setText(step_label)
            wizard.append_progress_html(
                f'<b>{html.escape(step_label)}</b>'
            )

            def on_finished(code: int) -> None:
                wizard.append_progress_html(
                    f'<i>Step {step_number}/{total_steps} finished '
                    f'with code {code}</i>'
                )
                if code == 0:
                    summary.append(label)
                    QTimer.singleShot(0, start_next)
                    return
                summary.append(f'Failed: {label}')
                finish(False)

            if not starter(on_finished):
                wizard.append_progress_html(
                    f'<i>Step {step_number}/{total_steps} failed to start</i>'
                )
                summary.append(f'Failed to start: {label}')
                finish(False)

        QTimer.singleShot(0, start_next)

    def _setup_wizard_process_tab(
        self,
        wizard: ImageSetupWizard,
        key: str,
        label: str,
    ) -> ProcessTab:
        tab = ProcessTab(
            key,
            label,
            self,
            closable=False,
            output=wizard.progress_log,
            notify_parent_finished=False,
        )
        self._setup_wizard_process_tabs.append(tab)
        return tab

    def _confirm_host_image_pull(self, images: list[str]) -> bool:
        commands = '\n'.join(f'docker pull {image}' for image in images)
        message = QMessageBox(None)  # top-level: not attached to the main window
        message.setIcon(QMessageBox.Question)
        message.setWindowTitle('Pull Docker Images')
        message.setText(
            'Pull the selected Docker image(s) on this PC now?'
        )
        message.setInformativeText(
            'The terminal output will stream into the Pull Images tab.\n\n'
            f'{commands}'
        )
        pull_button = message.addButton(
            'Pull on This PC',
            QMessageBox.AcceptRole,
        )
        message.addButton(QMessageBox.Cancel)
        message.setDefaultButton(pull_button)
        message.exec_()
        return message.clickedButton() is pull_button

    def _confirm_manual_image_pull(self, images: list[str]) -> bool:
        commands = '\n'.join(f'docker pull {image}' for image in images)
        dialog = QDialog(None)   # top-level: moves independently
        dialog.setWindowTitle('Manual Docker Pull')

        layout = QVBoxLayout(dialog)
        message = QLabel(
            'Pull the selected Docker image(s) in a host terminal, then '
            'confirm when they are available locally.'
        )
        message.setWordWrap(True)
        layout.addWidget(message)

        command_edit = QTextEdit()
        command_edit.setAcceptRichText(False)
        command_edit.setReadOnly(True)
        command_edit.setPlainText(commands)
        command_edit.setMinimumHeight(90)
        command_edit.setMinimumWidth(560)
        command_edit.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        layout.addWidget(command_edit)

        buttons = QDialogButtonBox(QDialogButtonBox.Cancel)
        done_button = buttons.addButton(
            'I Pulled These Images',
            QDialogButtonBox.AcceptRole,
        )

        def _copy_commands() -> None:
            QApplication.clipboard().setText(commands)

        copy_button = buttons.addButton(
            'Copy Command',
            QDialogButtonBox.ActionRole,
        )
        copy_button.clicked.connect(_copy_commands)
        buttons.accepted.connect(dialog.accept)
        buttons.rejected.connect(dialog.reject)
        layout.addWidget(buttons)
        done_button.setDefault(True)
        return dialog.exec_() == QDialog.Accepted

    def _validate_custom_image_selection(
        self,
        selection: SetupWizardSelection,
    ) -> str:
        if not selection.host_user:
            return 'Host user is required.'
        if not selection.host_uid.isdigit() or not selection.host_gid.isdigit():
            return 'Host UID and GID must be numeric.'
        if ':' not in selection.base_image:
            return 'Base image must include a tag, for example image:tag.'
        if ':' not in selection.target_image:
            return 'Target image must include a tag, for example image:tag.'
        return ''

    def _validate_source_workspace_selection(
        self,
        selection: SetupWizardSelection,
    ) -> str:
        if not selection.source_master_folder:
            return 'Choose a master folder for the source workspace.'
        if not selection.source_workspace_name:
            return 'Enter a source workspace name.'
        try:
            RosWorkspace(
                name=selection.source_workspace_name,
                path=str(
                    Path(selection.source_master_folder).expanduser()
                    / selection.source_workspace_name
                ),
            ).normalized()
        except ValueError as exc:
            return str(exc)
        if not selection.source_repository:
            return 'Enter the mobipick_labs repository URL.'
        if not selection.source_image:
            return 'Choose the Docker image used to build the source workspace.'
        return ''

    @staticmethod
    def _custom_image_user(host_user: str) -> str:
        """The profile user of an image built for ``host_user``.

        ``host`` stands for the login user and keeps the settings portable;
        any other name exists only in that image and must be saved with it.
        """
        login = str(
            CONFIG['process']['compose_run_env'].get('MOBIPICK_HOST_USER', '')
        ).strip()
        return 'host' if host_user == login else host_user

    def _custom_image_profile(self, selection: SetupWizardSelection) -> dict:
        compatible = (
            [selection.compatible_workspace]
            if selection.compatible_workspace
            else []
        )
        return {
            'ref': selection.target_image,
            'user': self._custom_image_user(selection.host_user),
            'supports_host_workspaces': True,
            'compatible_workspaces': compatible,
            'description': (
                'Local development image with a user matching the host.'
            ),
        }

    def _upsert_runtime_image_profile(self, profile: dict) -> None:
        profiles = list(self._images_cfg.get('profiles', []) or [])
        ref = str(profile.get('ref') or '').strip()
        updated = False
        for index, item in enumerate(profiles):
            if isinstance(item, dict) and str(item.get('ref') or '').strip() == ref:
                profiles[index] = profile
                updated = True
                break
        if not updated:
            profiles.append(profile)
        self._images_cfg['profiles'] = profiles
        CONFIG['images']['profiles'] = profiles
        self._image_profiles = self._normalize_image_profiles(profiles)

    def _start_image_pulls(
        self,
        images: list[str],
        *,
        on_success: Callable[[], None] | None = None,
        on_finished: Callable[[int], None] | None = None,
        tab: ProcessTab | None = None,
    ) -> bool:
        key = 'setup-pull-images'
        focus_tab = tab is None
        if tab is None:
            tab = self._ensure_tab(key, 'Pull Images', closable=True)
        if tab.is_running():
            if focus_tab:
                self._focus_tab(key)
            popups.information(
                self,
                'Pull Images',
                'An image pull is already running.',
            )
            return False
        command = ' && '.join(
            shlex.join(['docker', 'pull', image])
            for image in images
        )
        if not command:
            return False

        def _after_pull(code: int, _status) -> None:
            self._load_available_images(show_feedback=False)
            if code == 0 and on_success:
                on_success()
            if on_finished:
                on_finished(code)

        tab.proc.finished.connect(_after_pull)
        tab.start_program('bash', ['-lc', command])
        if focus_tab:
            self._focus_tab(key)
        return True

    def _start_custom_image_build(
        self,
        selection: SetupWizardSelection,
        *,
        on_success: Callable[[], None] | None = None,
        on_finished: Callable[[int], None] | None = None,
        tab: ProcessTab | None = None,
    ) -> bool:
        key = 'setup-build-image'
        focus_tab = tab is None
        if tab is None:
            tab = self._ensure_tab(key, 'Build Image', closable=True)
        if tab.is_running():
            if focus_tab:
                self._focus_tab(key)
            popups.information(
                self,
                'Build Custom Image',
                'A custom image build is already running.',
            )
            return False
        try:
            context_dir = self._write_custom_image_build_context(selection)
        except OSError as exc:
            popups.warning(
                self,
                'Build Custom Image',
                f'Failed to prepare Docker build context:\n{exc}',
            )
            return False
        args = [
            'build',
            '--build-arg',
            f'USER={selection.host_user}',
            '--build-arg',
            f'UID={selection.host_uid}',
            '--build-arg',
            f'GID={selection.host_gid}',
            '-t',
            selection.target_image,
            str(context_dir),
        ]

        def _after_build(code: int, _status) -> None:
            self._load_available_images(show_feedback=False)
            if code == 0 and on_success:
                on_success()
            if on_finished:
                on_finished(code)

        tab.proc.finished.connect(_after_build)
        self._start_program_with_pseudo_terminal(tab, 'docker', args)
        if focus_tab:
            self._focus_tab(key)
        return True

    @staticmethod
    def _local_image_exists(image_ref: str) -> bool:
        """True when Docker has the image locally (unknown counts as present)."""
        try:
            result = subprocess.run(
                ['docker', 'image', 'inspect', image_ref],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=10,
                check=False,
            )
        except (OSError, subprocess.SubprocessError):
            return True
        return result.returncode == 0

    def _source_install_image(self, selection: SetupWizardSelection) -> str:
        """The image the source workspace install runs in.

        The wizard proposes the host-user development image, a local-only tag.
        When this setup does not build it and it does not exist yet, Docker
        would look it up on Docker Hub and fail with 'not found'; the install
        then runs in the default (public) image, or the development base image.
        """
        source = selection.source_image
        if (
            not source
            or source != selection.target_image
            or selection.build_custom_image
            or self._local_image_exists(source)
        ):
            return source
        return selection.default_image or selection.base_image or source

    def _start_source_workspace_install(
        self,
        selection: SetupWizardSelection,
        *,
        on_finished: Callable[[int], None] | None = None,
        tab: ProcessTab | None = None,
    ) -> bool:
        key = 'setup-source-workspace'
        focus_tab = tab is None
        if tab is None:
            tab = self._ensure_tab(key, 'Install Source', closable=True)
        if tab.is_running():
            if focus_tab:
                self._focus_tab(key)
            popups.information(
                self,
                'Install mobipick_labs Source',
                'A source workspace install is already running.',
            )
            return False
        try:
            workspace = self._prepare_source_workspace(selection)
        except (OSError, ValueError) as exc:
            popups.warning(
                self,
                'Install mobipick_labs Source',
                f'Failed to prepare the source workspace:\n{exc}',
            )
            return False
        source_image = self._source_install_image(selection)
        if source_image != selection.source_image:
            tab.append_line_html(
                '<i>The development image '
                f'{html.escape(selection.source_image)} is not built on this '
                'machine and this setup does not build it; installing in '
                f'{html.escape(source_image)} instead.</i>'
            )
        workspace_env = self._workspace_runtime_env(
            workspace.name,
            force_host_workspace=True,
        )
        workspace_env.update(
            self._image_runtime_env(
                workspace_env,
                image_ref=source_image,
            )
        )
        workspace_env['MOBIPICK_IMAGE'] = source_image
        tab.set_environment_overrides(workspace_env)
        exec_id = uuid.uuid4().hex
        tab.exec_id = exec_id
        tab.container_name = f'mobipick-source-{exec_id[:10]}'
        command = self._source_workspace_install_command(
            workspace_env['MOBIPICK_WORKSPACE_PATH'],
            repository=selection.source_repository,
            branch=selection.source_branch,
        )
        args = [
            'compose',
            'run',
            '--rm',
            '--name',
            tab.container_name,
            '--label',
            f'mobipick.exec={exec_id}',
            '--label',
            f'mobipick.tab={key}',
            *self._compose_env_args(
                workspace_env,
                container_name=tab.container_name,
            ),
            'mobipick_cmd',
            'bash',
            '-lc',
            self._wrap_line_buffered(command),
        ]

        def _after_source_install(code: int, _status) -> None:
            self._on_source_workspace_install_finished(
                code,
                workspace,
                selection,
            )
            if on_finished:
                on_finished(code)

        tab.proc.finished.connect(_after_source_install)
        self._ensure_network(
            log_key='log',
            on_finished=lambda: self._start_program_with_pseudo_terminal(
                tab, 'docker', args
            ),
        )
        if focus_tab:
            self._focus_tab(key)
        self._log_info(
            f'installing mobipick_labs source workspace at '
            f'{workspace.directory}'
        )
        return True

    def _prepare_source_workspace(
        self,
        selection: SetupWizardSelection,
    ) -> RosWorkspace:
        master = Path(selection.source_master_folder).expanduser().resolve()
        workspace_dir = master / selection.source_workspace_name
        (workspace_dir / 'src').mkdir(parents=True, exist_ok=True)
        existing = self._workspace_registry.get(selection.source_workspace_name)
        workspace = RosWorkspace(
            name=selection.source_workspace_name,
            path=str(workspace_dir),
            extends=list(existing.extends) if existing else [],
            button_config=existing.button_config if existing else '',
            launch_config=existing.launch_config if existing else '',
            sim_command=existing.sim_command if existing else '',
            image=selection.source_image,
        ).normalized()
        self._workspace_registry.master_folder = str(master)
        self._workspace_registry.upsert(workspace)
        self._workspace_registry.save()
        self._populate_workspace_combo()
        if self._workspace_dialog:
            self._workspace_dialog.refresh(self._workspace_registry.active)
        return workspace

    def _source_workspace_install_command(
        self,
        container_workspace_path: str,
        *,
        repository: str,
        branch: str,
    ) -> str:
        workspace = Path(container_workspace_path)
        src_dir = workspace / 'src'
        repo_dir = src_dir / 'mobipick_labs'
        setup_file = workspace / 'devel' / 'setup.bash'
        quoted_repo = self._sh_quote(repository)
        quoted_branch = self._sh_quote(branch) if branch else ''
        quoted_origin_branch = (
            self._sh_quote(f'origin/{branch}') if branch else ''
        )
        clone_branch = f' --branch {quoted_branch}' if branch else ''
        branch_checkout = (
            'git -C "$repo_dir" fetch --all --prune; '
            f'git -C "$repo_dir" checkout {quoted_branch} '
            f'|| git -C "$repo_dir" checkout -b {quoted_branch} '
            f'{quoted_origin_branch}; '
            f'git -C "$repo_dir" pull --ff-only origin {quoted_branch}'
            if branch
            else 'git -C "$repo_dir" pull --ff-only'
        )
        return (
            'set -e; '
            'export DEBIAN_FRONTEND=noninteractive; '
            'source /opt/ros/noetic/setup.bash; '
            f'workspace={self._sh_quote(str(workspace))}; '
            f'src_dir={self._sh_quote(str(src_dir))}; '
            f'repo_dir={self._sh_quote(str(repo_dir))}; '
            f'setup_file={self._sh_quote(str(setup_file))}; '
            'mkdir -p "$src_dir"; '
            'if [ -d "$repo_dir/.git" ]; then '
            'echo "Updating existing mobipick_labs checkout"; '
            f'{branch_checkout}; '
            'elif [ -e "$repo_dir" ]; then '
            'echo "Path exists but is not a git checkout: $repo_dir" >&2; '
            'exit 1; '
            'else '
            'echo "Cloning mobipick_labs"; '
            f'git clone{clone_branch} {quoted_repo} "$repo_dir"; '
            'fi; '
            'cd "$repo_dir"; '
            './install-deps.sh; '
            './build.sh; '
            'if [ -s "$setup_file" ]; then '
            'source "$setup_file"; '
            'echo "Built and sourced $setup_file"; '
            'else '
            'echo "Build did not create $setup_file" >&2; '
            'exit 1; '
            'fi'
        )

    def _on_source_workspace_install_finished(
        self,
        code: int,
        workspace: RosWorkspace,
        selection: SetupWizardSelection,
    ) -> None:
        if code == 0:
            try:
                self._mark_image_workspace_match(
                    selection.source_image,
                    workspace.name,
                )
            except Exception as exc:
                self._append_gui_html(
                    'log',
                    '<i>Failed to save source workspace image match: '
                    f'{html.escape(str(exc))}</i>',
                )
            self._populate_workspace_combo()
            if self._workspace_dialog:
                self._workspace_dialog.refresh(self._workspace_registry.active)
            self._log_info(
                f'mobipick_labs source workspace is ready: '
                f'{workspace.directory}'
            )
            if selection.activate_source_workspace:
                self._activate_workspace(workspace.name)
        else:
            self._append_gui_html(
                'log',
                '<i>mobipick_labs source workspace install failed; '
                'see the Install Source tab for details.</i>',
            )

    def _write_custom_image_build_context(
        self,
        selection: SetupWizardSelection,
    ) -> Path:
        slug = self._safe_image_tag_part(
            selection.target_image.replace('/', '_').replace(':', '_')
        )
        context_dir = USER_DATA_DIR / 'image_builds' / slug
        context_dir.mkdir(parents=True, exist_ok=True)
        dockerfile = context_dir / 'Dockerfile'
        dockerfile.write_text(
            self._custom_image_dockerfile(selection.base_image),
            encoding='utf-8',
        )
        entrypoint_source = PROJECT_ROOT / 'custom_entrypoint.sh'
        entrypoint_target = context_dir / 'entrypoint_user.sh'
        entrypoint_target.write_text(
            entrypoint_source.read_text(encoding='utf-8'),
            encoding='utf-8',
        )
        return context_dir

    @staticmethod
    def _custom_image_dockerfile(base_image: str) -> str:
        """Return a host-user image recipe safe for large directory UIDs."""
        return f"""FROM {base_image}

ARG USER
ARG UID
ARG GID

ENV USER=${{USER}} \\
    HOME=/home/${{USER}}

USER root

RUN set -eux; \\
    : "${{USER:?USER build-arg required}}"; \\
    : "${{UID:?UID build-arg required}}"; \\
    : "${{GID:?GID build-arg required}}"; \\
    if ! getent group "${{GID}}" >/dev/null 2>&1; then \\
        groupadd -g "${{GID}}" "${{USER}}"; \\
    fi; \\
    if ! id -u "${{USER}}" >/dev/null 2>&1; then \\
        useradd --no-log-init -m -u "${{UID}}" -g "${{GID}}" \\
            -s /bin/bash "${{USER}}"; \\
    fi

# A retired package mirror in the base image (snapshots.ros.org answers 403
# for ROS Noetic, seen 2026-12-21) must not stop the build: qtwayland5 and
# sudo come from the Ubuntu sources; the install still fails if they cannot.
RUN (apt-get update || \\
        echo "WARNING: apt-get update failed for at least one source;" \\
             "installing from the sources that answered") && \\
    DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \\
        qtwayland5 sudo && \\
    rm -rf /var/lib/apt/lists/* && \\
    echo "${{USER}} ALL=(ALL) NOPASSWD:ALL" > "/etc/sudoers.d/${{USER}}" && \\
    chmod 0440 "/etc/sudoers.d/${{USER}}"

COPY entrypoint_user.sh /usr/local/bin/entrypoint_user.sh
RUN chmod 0755 /usr/local/bin/entrypoint_user.sh

USER ${{USER}}
WORKDIR ${{HOME}}

ENTRYPOINT ["/usr/local/bin/entrypoint_user.sh"]
CMD ["bash"]
"""

    def _build_active_workspace(self) -> None:
        workspace = self._workspace_registry.active_workspace()
        if workspace:
            self._build_workspace(workspace.name)

    def _build_workspace(self, name: str) -> None:
        workspace = self._workspace_registry.get(name)
        if not workspace:
            return
        if not self._image_supports_host_workspaces(self._selected_image):
            popups.warning(
                self,
                'Build Workspace',
                'The selected Docker image uses its baked workspace and '
                'does not mount host ROS workspaces. Select a development '
                'image with a matching host user before building.',
            )
            return
        if self._workspace_processes_running():
            popups.warning(
                self,
                'Build Workspace',
                'Stop running workspace processes before building.',
            )
            return
        key = f'build-{workspace.name}'
        tab = self._ensure_tab(
            key,
            f'Build {workspace.name}',
            closable=True,
        )
        if tab.is_running():
            self._focus_tab(key)
            return
        if not self._mark_workspace_build_image_match(workspace):
            return
        workspace_env = self._workspace_runtime_env(
            workspace.name,
            force_host_workspace=True,
        )
        tab.set_environment_overrides(workspace_env)
        exec_id = uuid.uuid4().hex
        tab.exec_id = exec_id
        tab.container_name = f'mobipick-build-{exec_id[:10]}'
        command = self._workspace_registry.build_command(
            workspace,
            image_workspace_path=self._image_workdir(self._selected_image),
        )
        args = [
            'compose',
            'run',
            '--rm',
            '--name',
            tab.container_name,
            '--label',
            f'mobipick.exec={exec_id}',
            '--label',
            f'mobipick.tab={key}',
            *self._compose_env_args(
                workspace_env,
                container_name=tab.container_name,
            ),
            'mobipick_cmd',
            'bash',
            '-lc',
            self._wrap_line_buffered(command),
        ]
        self._ensure_network(
            log_key='log',
            on_finished=lambda: self._start_program_with_pseudo_terminal(
                tab, 'docker', args
            ),
        )
        self._focus_tab(key)

    def _workspace_sim_command(self) -> str:
        workspace = self._workspace_registry.active_workspace()
        sim_cfg = getattr(self, '_config_buttons', {}).get('sim', {})
        command = str(sim_cfg.get('command') or '').strip()
        if command and not (
            sim_cfg.get('command_is_default')
            and workspace
            and workspace.sim_command
        ):
            selected = command
        elif workspace and workspace.sim_command:
            selected = workspace.sim_command
        else:
            selected = DEFAULT_BUTTON_COMMANDS['sim']
        return MainWindow._command_with_generic_args(self, selected, sim_cfg)

    def _rviz_command(self) -> str:
        command = self._profile_button_command('rviz')
        if command:
            return command
        return DEFAULT_BUTTON_COMMANDS['rviz']

    def _tables_demo_command(self) -> str:
        command = self._profile_button_command('tables')
        return command or DEFAULT_BUTTON_COMMANDS['tables']

    def _rqt_tables_command(self) -> str:
        command = self._profile_button_command('rqt')
        return command or DEFAULT_BUTTON_COMMANDS['rqt']

    def _profile_button_command(self, key: str) -> str:
        cfg = getattr(self, '_config_buttons', {}).get(key, {})
        command = str(cfg.get('command') or '').strip()
        return MainWindow._command_with_generic_args(self, command, cfg)

    def _refresh_generic_arg_controls(self) -> None:
        """Build main and advanced argument selectors from the profile."""
        controls = getattr(self, 'generic_arg_controls', None)
        layout = getattr(self, '_generic_arg_controls_layout', None)
        if controls is None or layout is None:
            return
        previous = {
            slot: widget.currentText()
            for slot, widget in getattr(
                self,
                '_generic_arg_inputs',
                {},
            ).items()
        }
        previous_names = getattr(self, '_generic_arg_names_by_slot', {})
        saved_values = getattr(self, '_saved_selections', {}).get(
            'generic_args',
            {},
        )
        if not isinstance(saved_values, dict):
            saved_values = {}
        names = {
            slot: next(
                (
                    str(entry.get(f'arg_{slot}_name') or '').strip()
                    for entry in self._button_layout
                    if isinstance(entry, dict)
                    and str(entry.get(f'arg_{slot}_name') or '').strip()
                ),
                '',
            )
            for slot in GENERIC_BUTTON_ARG_SLOTS
        }
        old_names = {
            slot: next(
                (
                    list(entry.get(f'arg_{slot}_old_names') or [])
                    for entry in self._button_layout
                    if isinstance(entry, dict)
                    and entry.get(f'arg_{slot}_old_names')
                ),
                [],
            )
            for slot in GENERIC_BUTTON_ARG_SLOTS
        }
        options = {
            slot: next(
                (
                    list(entry.get(f'arg_{slot}_options') or [])
                    for entry in self._button_layout
                    if isinstance(entry, dict)
                    and entry.get(f'arg_{slot}_options')
                ),
                [],
            )
            for slot in GENERIC_BUTTON_ARG_SLOTS
        }
        descriptions = {
            slot: next((
                str(entry.get(f'arg_{slot}_description') or '').strip()
                for entry in self._button_layout
                if isinstance(entry, dict)
                and entry.get(f'arg_{slot}_description')
            ), '')
            for slot in GENERIC_BUTTON_ARG_SLOTS
        }
        value_descriptions = {
            slot: next((
                dict(entry.get(f'arg_{slot}_option_descriptions') or {})
                for entry in self._button_layout
                if isinstance(entry, dict)
                and entry.get(f'arg_{slot}_option_descriptions')
            ), {})
            for slot in GENERIC_BUTTON_ARG_SLOTS
        }
        advanced = {
            slot: next((
                bool(entry[f'arg_{slot}_advanced'])
                for entry in self._button_layout
                if isinstance(entry, dict)
                and entry.get(f'arg_{slot}_name')
                and entry.get(f'arg_{slot}_advanced') is not None
            ), names[slot] in DEFAULT_ADVANCED_ARG_NAMES)
            for slot in GENERIC_BUTTON_ARG_SLOTS
        }
        scopes = {
            slot: profile_arg_scope(self._button_layout, slot) or 'shared'
            for slot in GENERIC_BUTTON_ARG_SLOTS
            if names[slot]
        }
        while layout.count():
            item = layout.takeAt(0)
            widget = item.widget()
            if widget is not None:
                widget.deleteLater()
        advanced_layouts = MainWindow._advanced_layouts(self)
        advanced_layout = getattr(self, '_advanced_arg_layout', None)
        if advanced_layouts:
            for each_layout in advanced_layouts.values():
                while each_layout.count():
                    item = each_layout.takeAt(0)
                    widget = item.widget()
                    if widget is not None:
                        widget.deleteLater()
            for label, field, *_rest in getattr(self, '_advanced_all_rows', []):
                label.deleteLater()   # rows hidden by the search are not in the layout
                field.deleteLater()
            self._advanced_all_rows = []
            self._advanced_group_boxes = []   # deleted with the layout items above

        inputs: dict[int, QComboBox] = {}
        main_count = 0
        # (label, field, selector, search text, scope)
        advanced_rows: list[tuple[QLabel, QWidget, QComboBox, str, str]] = []
        for slot in GENERIC_BUTTON_ARG_SLOTS:
            name = names[slot]
            if not name:
                continue
            previous_value = (
                previous.get(slot, '')
                if previous_names.get(slot) == name
                else ''
            )
            if not previous_value:
                previous_value = saved_option_value(
                    saved_values.get(str(slot), {}), name, old_names[slot]
                )
            value_input = QComboBox()
            value_input.addItems(options[slot])
            description = descriptions[slot]
            value_input.setToolTip(description)
            value_input.setProperty('rule_description', description)
            for index, value in enumerate(options[slot]):
                item = value_input.model().item(index)
                if item is not None:
                    value_description = str(
                        value_descriptions[slot].get(value) or ''
                    )
                    item.setData(value_description, Qt.UserRole + 1)
                    item.setToolTip(value_description)
            if previous_value in options[slot]:
                value_input.setCurrentIndex(options[slot].index(previous_value))
            value_input.setProperty('arg_name', name)   # the Advanced dialog's group boxes place a row by its option
            _configure_shrinkable_combo(value_input)
            value_input.activated.connect(
                lambda _index: MainWindow._apply_option_rules(self, True)
            )
            if advanced_layout is not None and (advanced[slot] or main_count >= 6):
                field = QWidget()
                field_layout = QVBoxLayout(field)
                field_layout.setContentsMargins(0, 0, 0, 0)
                field_layout.addWidget(value_input)
                if description:
                    help_line = QLabel(description.splitlines()[0])
                    help_line.setWordWrap(True)
                    help_line.setStyleSheet('color: #777;')
                    help_line.setToolTip(description)
                    field_layout.addWidget(help_line)
                rule_note = QLabel()   # why a rule or the sim-only scope greys this option out
                rule_note.setWordWrap(True)
                rule_note.setStyleSheet('color: #d08000;')
                rule_note.setVisible(False)
                field_layout.addWidget(rule_note)
                value_input.rule_note = rule_note
                field_layout.addStretch(1)   # spare height of the row goes below the help line, not into the selector
                label = QLabel(f'{name}:')
                label.setToolTip(description)
                advanced_rows.append((label, field, value_input, f'{name}\n{description}', scopes[slot]))
            else:
                slot_controls, _slot_label = _labeled_control(
                    f'{name}:', value_input,
                )
                _slot_label.setToolTip(description)
                layout.addWidget(slot_controls)
                main_count += 1
            inputs[slot] = value_input
        advanced_count = len(advanced_rows)
        if advanced_layout is not None:
            self._advanced_all_rows = advanced_rows
            MainWindow._apply_advanced_filter(self)
        self._generic_arg_inputs = inputs
        self._generic_arg_names_by_slot = {
            slot: names[slot] for slot in inputs
        }
        self._generic_arg_scopes = {slot: scopes[slot] for slot in inputs}
        self._generic_arg_descriptions = descriptions
        self._generic_arg_value_descriptions = value_descriptions
        controls.setVisible(bool(main_count))
        empty_label = getattr(self, '_advanced_empty_label', None)
        if empty_label is not None:
            empty_label.setVisible(advanced_count == 0)
        advanced_button = getattr(self, 'advanced_launch_button', None)
        if advanced_button is not None:
            advanced_button.setVisible(True)
        MainWindow._apply_preferred_at_load(self)
        MainWindow._apply_option_rules(self)

    def _advanced_layouts(self) -> dict:
        """``{scope: grid}`` of the Advanced Launch Options tabs; a window without the tabs (a test harness) has one
        grid that takes every scope; empty when there is no dialog."""
        layouts = getattr(self, '_advanced_arg_layouts', None)
        if layouts:
            return layouts
        layout = getattr(self, '_advanced_arg_layout', None)
        return {'shared': layout} if layout is not None else {}

    def _apply_advanced_filter(self) -> None:
        """Show only the Advanced Launch Options whose name, description or current value contain the search text
        (case-insensitive) and lay them out in columns again, each in the tab of its scope; hidden rows keep their
        values."""
        layouts = MainWindow._advanced_layouts(self)
        if not layouts:
            return
        rows = getattr(self, '_advanced_all_rows', [])
        search = getattr(self, '_advanced_filter', None)
        needle = search.text().strip().casefold() if search is not None else ''
        for layout in layouts.values():
            while layout.count():
                layout.takeAt(0)
            for column in range(layout.columnCount()):
                layout.setColumnStretch(column, 0)
                layout.setColumnMinimumWidth(column, 0)
        groups = getattr(self, '_option_groups', None) or OptionGroups()
        MainWindow._report_option_group_errors(self, groups)
        if groups or getattr(self, '_advanced_group_boxes', None):
            MainWindow._drop_advanced_group_boxes(self, rows, layouts)
        visible: dict[str, list] = {scope: [] for scope in layouts}
        totals = {scope: 0 for scope in layouts}
        for label, field, value_input, text, *rest in rows:
            scope = rest[0] if rest and rest[0] in layouts else 'shared'
            totals[scope] += 1
            match = not needle or needle in f'{text}\n{value_input.currentText()}'.casefold()
            label.setVisible(match)
            field.setVisible(match)
            if match:
                name = str(value_input.property('arg_name') or '')
                visible[scope].append((label, field, groups.title_of(name)))
        columns = 1
        for scope, layout in layouts.items():
            if groups:
                MainWindow._fill_advanced_groups(self, layout, visible[scope], groups)
            else:
                MainWindow._fill_advanced_columns(self, layout, [(lb, fd) for lb, fd, _title in visible[scope]])
            columns = max(columns, getattr(self, '_advanced_columns', 1))
        self._advanced_columns = columns   # the widest tab sizes the dialog
        self._advanced_tab_counts = {scope: len(shown) for scope, shown in visible.items()}
        self._advanced_tab_totals = totals
        no_match = getattr(self, '_advanced_no_match_label', None)
        if no_match is not None:
            no_match.setVisible(bool(rows) and not any(visible.values()))
        if search is not None:
            search.setVisible(bool(rows))
        MainWindow._update_advanced_tabs(self)

    def _update_advanced_tabs(self) -> None:
        """Tab titles with their visible option counts, a grey note on a tab without options, and the page of the
        scope that is off greyed out: Sim only on a remote ROS master, Real robot in the simulation (its tab still
        opens, to look at the options)."""
        tabs = getattr(self, '_advanced_tabs', None)
        if tabs is None:
            return
        counts = getattr(self, '_advanced_tab_counts', {})
        totals = getattr(self, '_advanced_tab_totals', {})
        search = getattr(self, '_advanced_filter', None)
        searching = bool(search is not None and search.text().strip())
        off_scope = MainWindow._off_scope(self)
        empty_labels = getattr(self, '_advanced_tab_empty_labels', {})
        scrolls = getattr(self, '_advanced_scrolls', {})
        for index, (scope, title) in enumerate(ADVANCED_SCOPE_TABS):
            count = counts.get(scope, 0)
            off = scope == off_scope
            tabs.setTabText(index, f'{title} ({count}, {SCOPE_OFF_TAB_SUFFIX[scope]})' if off else f'{title} ({count})')
            tabs.setTabToolTip(index, SCOPE_OFF_REASONS[scope] if off else '')
            scroll = scrolls.get(scope)
            if scroll is not None and scroll.widget() is not None:
                scroll.widget().setEnabled(not off)   # the scroll bars stay usable
            empty = empty_labels.get(scope)
            if empty is not None:
                if totals.get(scope, 0) and searching:
                    empty.setText('No option in this tab matches the search.')
                else:
                    empty.setText(ADVANCED_EMPTY_TAB_TEXT[scope])
                empty.setVisible(count == 0)

    def _report_option_group_errors(self, groups) -> None:
        """Show the problems of the groups file once per load, like the option rules'."""
        if getattr(self, '_option_groups_reported', True):
            return
        self._option_groups_reported = True
        for error in groups.errors:
            self._append_log_html(
                '<span style="color:#ff6e6e">' + html.escape(f'option groups {groups.path}: {error}') + '</span>'
            )

    def _drop_advanced_group_boxes(self, rows, layouts) -> None:
        """Move every option row back to the page of its tab and delete the group boxes: the next layout builds them
        again (a row hidden by the search is in no layout, but still a child of its box). A row is never parentless:
        shown without a parent it would be a window of its own."""
        for label, field, _input, _text, *rest in rows:
            scope = rest[0] if rest and rest[0] in layouts else 'shared'
            page = layouts[scope].parentWidget()
            for widget in (label, field):
                widget.setParent(page)
        for box in getattr(self, '_advanced_group_boxes', []):
            box.setParent(None)
            box.deleteLater()
        self._advanced_group_boxes = []

    def _fill_advanced_groups(self, layout, rows, groups) -> None:
        """Lay the options out in titled group boxes, one box per group in the groups file's order (options no group
        names last, in "Other"); a group without a visible option has no box. Inside a box the options fill columns
        as in the plain list. A box is wide as the tab: its options never wait for another group's column."""
        by_title: dict[str, list] = {}
        for label, field, title in rows:
            by_title.setdefault(title, []).append((label, field))
        row = 0
        columns = 1
        for title in groups.order():
            members = by_title.get(title)
            if not members:
                continue
            box = QGroupBox(f'{title} ({len(members)})')
            box.setObjectName(f'advanced_group_{title}')
            grid = QGridLayout(box)
            grid.setHorizontalSpacing(8)
            grid.setVerticalSpacing(6)
            MainWindow._fill_advanced_columns(self, grid, members)
            columns = max(columns, getattr(self, '_advanced_columns', 1))
            layout.addWidget(box, row, 0, 1, 3)
            self._advanced_group_boxes.append(box)
            row += 1
        layout.setColumnStretch(0, 1)
        layout.setRowStretch(row, 1)   # spare height goes below the last box
        self._advanced_columns = columns

    def _fill_advanced_columns(self, layout, rows) -> None:
        """Lay the Advanced Launch Options out in columns, the first column filled top to bottom before the next (#264)."""
        columns = advanced_option_columns(len(rows))
        per_column = -(-len(rows) // columns) if rows else 0
        for index, (label, field) in enumerate(rows):
            column, row = divmod(index, per_column)
            layout.addWidget(label, row, column * 3, Qt.AlignTop | Qt.AlignRight)
            layout.addWidget(field, row, column * 3 + 1)
        for column in range(columns):
            layout.setColumnStretch(column * 3 + 1, 1)
            if column:
                layout.setColumnMinimumWidth(column * 3 - 1, 16)
        self._advanced_columns = columns

    def _show_advanced_launch_dialog(self) -> None:
        """Show the Advanced Launch Options dialog as wide as the columns of its widest tab need (at most the screen),
        as tall as the options of its tallest tab need (at most the screen, then it scrolls)."""
        dialog = self.advanced_launch_dialog
        MainWindow._refresh_features_controls(self)
        if not dialog.isVisible():
            columns = getattr(self, '_advanced_columns', 1)
            screen = dialog.screen().availableGeometry() if dialog.screen() else None
            width = ADVANCED_COLUMN_WIDTH * columns
            scrolls = getattr(self, '_advanced_scrolls', None) or {'shared': self._advanced_scroll}
            tab_bar = getattr(self, '_advanced_tabs', None)
            height = max(scroll.widget().sizeHint().height() for scroll in scrolls.values()) + 80 + (
                tab_bar.tabBar().sizeHint().height() if tab_bar is not None else 0)
            if screen is not None:
                width = min(width, int(screen.width() * 0.95))
                height = min(max(height, 300), int(screen.height() * 0.9))
            dialog.resize(max(400, width), height)
        dialog.show()
        dialog.raise_()
        search = getattr(self, '_advanced_filter', None)
        if search is not None and not search.isHidden():
            search.setFocus(Qt.OtherFocusReason)
            search.selectAll()

    def _arg_scope(self, slot: int, config: dict | None = None) -> str:
        """Scope of argument ``slot`` (``real``, ``sim`` or ``shared``): the profile's, else ``config``'s own field."""
        scopes = getattr(self, '_generic_arg_scopes', None) or {}
        if slot in scopes:
            return scopes[slot]
        return normalize_arg_scope((config or {}).get(f'arg_{slot}_scope'))

    def _off_scope(self) -> str:
        """The argument scope that is off now: ``sim`` on a remote ROS master (the real robot), else ``real``."""
        return 'sim' if MainWindow._real_robot_mode(self) else 'real'

    def _scope_arg_off(self, slot: int, config: dict | None = None) -> bool:
        """True when argument ``slot`` does not apply to the current target: sim only on a remote ROS master, real
        robot only in the simulation. It is greyed out and left off every command, so the launch file's own default
        applies."""
        return MainWindow._arg_scope(self, slot, config) == MainWindow._off_scope(self)

    def _scope_off_arg_names(self) -> dict[str, str]:
        """``{argument name: reason}`` for the arguments the current target leaves off because of their scope."""
        names = getattr(self, '_generic_arg_names_by_slot', {})
        return {
            str(names.get(slot) or '').strip(): SCOPE_OFF_REASONS[scope]
            for slot, scope in (getattr(self, '_generic_arg_scopes', None) or {}).items()
            if scope == MainWindow._off_scope(self) and str(names.get(slot) or '').strip()
        }

    def _real_robot_mode(self) -> bool:
        """True on a remote ROS master (also for a stand-in window without the check)."""
        enabled = getattr(self, '_remote_master_enabled', None)
        return bool(enabled()) if callable(enabled) else False

    def _arg_disabled_reason(self, slot: int, rule_reason: str = '', separator: str = '\n') -> str:
        """Why argument ``slot`` is greyed out: its scope first, then an option rule's reason."""
        reasons = [SCOPE_OFF_REASONS[MainWindow._off_scope(self)]] if MainWindow._scope_arg_off(self, slot) else []
        if rule_reason and rule_reason not in reasons:
            reasons.append(rule_reason)
        return separator.join(reasons)

    def _arg_disabled_remedy(self, slot: int, rule_remedy: str = '') -> str:
        """What gets argument ``slot`` back: the target switch its scope needs, then what the greying rule needs (both
        must hold, so they are joined with "and")."""
        remedies = [SCOPE_OFF_REMEDIES[MainWindow._off_scope(self)]] if MainWindow._scope_arg_off(self, slot) else []
        if rule_remedy and rule_remedy not in remedies:
            remedies.append(rule_remedy)
        return ' and '.join(remedies)

    def _rule_remedies(self) -> dict[str, str]:
        """``{reason: remedy}`` of the option rules that match now (see ``OptionRules.remedies``)."""
        rules = getattr(self, '_option_rules', None)
        if rules is None or not rules.rules:
            return {}
        return rules.remedies(MainWindow._option_rule_state(self, rules, MainWindow._option_rule_combos(self)))

    def _mark_disabled_args(self, disabled: dict, *, world: bool = True) -> None:
        """Grey out the dropdowns a rule (``{dropdown: reason}``) or their scope disables, and refresh the
        Advanced Launch Options tabs; ``world`` False leaves the world dropdown alone."""
        inputs = getattr(self, '_generic_arg_inputs', {})
        names = getattr(self, '_generic_arg_names_by_slot', {})
        generic = {id(widget) for widget in inputs.values()}
        remedies = MainWindow._rule_remedies(self) if disabled else {}
        if world:
            for name, combo in MainWindow._option_rule_combos(self).items():
                if id(combo) not in generic:
                    _mark_disabled_combo(combo, disabled.get(name), remedies.get(disabled.get(name, ''), ''))
        for slot, combo in inputs.items():
            name = str(names.get(slot) or '').strip()
            rule_reason = disabled.get(name, '') if name else ''
            reason = MainWindow._arg_disabled_reason(self, slot, rule_reason)
            remedy = MainWindow._arg_disabled_remedy(self, slot, remedies.get(rule_reason, '') if rule_reason else '')
            _mark_disabled_combo(combo, reason or None, remedy)
        MainWindow._update_advanced_tabs(self)

    def _command_with_generic_args(self, command: str, config: dict, agent: str = '') -> str:
        """Append configured, non-empty generic ROS arguments to a command. The arguments whose scope is off are left
        off (sim only on a remote ROS master, real robot only in the simulation; the launch file's own default
        applies), also when headless mode or a rule sets them. ``agent``: the remote-control client starting the
        button; then its ``agent_args`` win over the dropdowns, headless mode and the rules."""
        full_command = str(command or '').strip()
        if not full_command:
            return ''
        inputs = getattr(self, '_generic_arg_inputs', {})
        headless_args = (
            dict(config.get('headless_args') or {})
            if getattr(self, '_headless_mode', False) else {}
        )
        forced = dict(config.get('agent_args') or {}) if agent else {}
        headless_args.update(forced)
        scope_off_names = set(MainWindow._scope_off_arg_names(self))
        for slot in GENERIC_BUTTON_ARG_SLOTS:
            if not config.get(f'arg_{slot}_applies'):
                continue
            name = str(config.get(f'arg_{slot}_name') or '').strip()
            if MainWindow._scope_arg_off(self, slot, config):
                scope_off_names.add(name)
                headless_args.pop(name, None)
                continue
            widget = inputs.get(slot)
            value = widget.currentText().strip() if widget is not None else ''
            if name in headless_args:
                value = headless_args.pop(name)
            if name and value:
                full_command += f' {name}:={self._sh_quote(value)}'
        for name, value in headless_args.items():
            if name in scope_off_names:
                continue
            full_command += f' {name}:={self._sh_quote(value)}'
        rules = getattr(self, '_option_rules', None)
        key = str(config.get('key') or '').strip()
        if rules is not None and rules.rules and key:
            state = MainWindow._option_rule_state(
                self, rules, MainWindow._option_rule_combos(self)
            )
            for name, value in rules.start_args(state, key):
                if name in scope_off_names or name in forced:
                    continue
                full_command += f' {name}:={self._sh_quote(value)}'
        return full_command

    def _window_button_keys(self) -> set[str]:
        """Keys of the profile buttons whose process opens a window."""
        return {
            key
            for key, config in getattr(self, '_config_buttons', {}).items()
            if button_opens_window(config)
        }

    def _on_headless_toggled(self, checked: bool) -> None:
        MainWindow.set_headless(self, checked)

    def _refresh_headless_for_target(self) -> None:
        """Headless is sim only: with a remote ROS master (real robot) it is off and the
        checkbox is greyed out; back in the sim the user's remembered choice returns."""
        remote = bool(self._remote_master_enabled())
        choice = bool(getattr(self, '_headless_sim_choice', False))
        effective = choice and not remote
        was = bool(getattr(self, '_headless_mode', False))
        self._headless_mode = effective
        checkbox = getattr(self, 'headless_checkbox', None)
        if checkbox is not None:
            checkbox.blockSignals(True)
            checkbox.setChecked(effective)
            checkbox.blockSignals(False)
            checkbox.setEnabled(not remote)
            checkbox.setToolTip(
                unavailable_text('Sim only: headless mode applies to the simulation; on the real robot (remote ROS master) '
                                 'every launch opens its windows', SCOPE_OFF_REMEDIES['sim'])
                if remote else getattr(self, '_headless_tooltip', checkbox.toolTip())
            )
        if remote and was:
            self._log_info('headless off: sim only, the real robot shows its windows')

    def set_headless(self, enabled: bool) -> dict:
        """Switch headless mode; applies to the next launches, not running ones.
        Remembers the choice; with a remote ROS master it stays off (sim only)."""
        enabled = bool(enabled)
        if self._remote_master_enabled():
            return MainWindow.headless_status(self)   # sim only: a full no-op, the sim choice is kept
        self._headless_sim_choice = enabled
        effective = enabled
        checkbox = getattr(self, 'headless_checkbox', None)
        if checkbox is not None and checkbox.isChecked() != effective:
            checkbox.blockSignals(True)
            checkbox.setChecked(effective)
            checkbox.blockSignals(False)
        if effective != getattr(self, '_headless_mode', False):
            self._headless_mode = effective
            self._log_info(
                'headless mode on: no windows from the next launches'
                if effective else 'headless mode off'
            )
        return MainWindow.headless_status(self)

    def headless_status(self) -> dict:
        """Headless state, the buttons Auto Launch skips and the args added."""
        configs = getattr(self, '_config_buttons', {})
        return {
            'enabled': bool(getattr(self, '_headless_mode', False)),
            **(
                {'sim_only_off': True, 'reason': HEADLESS_SIM_ONLY_REASON}
                if self._remote_master_enabled() else {}
            ),
            'skipped_by_auto_launch': sorted(
                MainWindow._window_button_keys(self)
            ),
            'headless_args': {
                key: dict(config.get('headless_args') or {})
                for key, config in configs.items()
                if config.get('headless_args')
            },
        }

    def _get_button_widget(self, key: str) -> QPushButton | None:
        return self._button_widgets.get(key)

    def _auto_launch_button_cfg(self) -> dict:
        return self._launch_plan.get('button', {}) if isinstance(self._launch_plan, dict) else {}

    def _auto_launch_label(self) -> str:
        cfg = self._auto_launch_button_cfg()
        return str(cfg.get('label') or cfg.get('start_text') or 'Auto Launch')

    def _auto_launch_start_text(self) -> str:
        cfg = self._auto_launch_button_cfg()
        return str(cfg.get('start_text') or cfg.get('label') or 'Start Auto Launch')

    def _auto_launch_stop_text(self) -> str:
        cfg = self._auto_launch_button_cfg()
        return str(cfg.get('stop_text') or cfg.get('label') or 'Stop Auto Launch')

    def _build_configurable_buttons(
        self,
        layout: QLayout,
        *,
        insert_at: int | None = None,
        entries: list[dict] | None = None,
    ):
        self._config_buttons: dict[str, dict] = {}
        self._config_button_order = []
        for entry in self._button_layout if entries is None else entries:
            if not isinstance(entry, dict):
                continue
            key = str(entry.get('key', '')).strip()
            if not key or key in {'roscore', 'terminal'}:
                continue
            normalized = {
                'key': key,
                'label': entry.get('label') or entry.get('text') or key,
                'kind': str(entry.get('kind') or entry.get('type') or 'builtin').lower(),
                'action': entry.get('action') or key,
                'command': entry.get('command'),
                # the profile left the command out, so the active workspace's sim command may replace it
                'command_is_default': bool(entry.get('command_is_default', False)),
                'tooltip': entry.get('tooltip'),
                'requires_roscore': bool(entry.get('requires_roscore', True)),
                'reuse_tab': bool(entry.get('reuse_tab', False)),
                'world_arg_name': entry.get('world_arg_name', 'world_config'),
                'world_config_required': entry.get('world_config_required', False),
                'setup': entry.get('setup') or entry.get('pre_command') or entry.get('prologue'),
                'host': bool(entry.get('host', False)),
                'stop_command': entry.get('stop_command'),
                'log_command': entry.get('log_command'),
                'pass_ros_master_uri': entry.get('pass_ros_master_uri', False),
                'service': entry.get('service') or '',
                'opens_window': entry.get('opens_window'),
                'headless_args': normalize_headless_args(
                    entry.get('headless_args')
                ),
                # forced when an agent starts the button through the remote control (_command_with_generic_args)
                'agent_args': normalize_headless_args(
                    entry.get('agent_args')
                ),
                'owned_containers': normalize_name_list(
                    entry.get('owned_containers')
                ),
            }
            for slot in GENERIC_BUTTON_ARG_SLOTS:
                normalized[f'arg_{slot}_name'] = str(
                    entry.get(f'arg_{slot}_name') or ''
                ).strip()
                normalized[f'arg_{slot}_options'] = list(
                    entry.get(f'arg_{slot}_options') or []
                )
                normalized[f'arg_{slot}_applies'] = bool(
                    entry.get(f'arg_{slot}_applies', False)
                )
                normalized[f'arg_{slot}_advanced'] = bool(
                    entry.get(f'arg_{slot}_advanced', False)
                )
                if entry.get(f'arg_{slot}_scope') is not None:
                    normalized[f'arg_{slot}_scope'] = normalize_arg_scope(
                        entry[f'arg_{slot}_scope']
                    )
            self._config_buttons[key] = normalized
            self._config_button_order.append(key)
            button = QPushButton(normalized['label'])
            _configure_expanding_toolbar_button(button)
            tooltip = normalized.get('tooltip')
            if tooltip:
                button.setToolTip(str(tooltip))
            button.clicked.connect(
                lambda _checked=False, k=key: self._on_config_button_clicked(k)
            )
            if insert_at is None or insert_at < 0:
                layout.addWidget(button)
            else:
                layout.insertWidget(insert_at, button)
                insert_at += 1
            self._button_widgets[key] = button

    def _on_config_button_clicked(self, key: str, *, popup: bool = True):
        button = self._get_button_widget(key)
        config = self._config_buttons.get(key, {})
        self._log_button_click(button, config.get('label') or key)
        if not config:
            return
        if not self._guard_rule_start(key, popup=popup):
            return
        if not self._is_button_running(key):
            MainWindow._show_start_reminders(self, key)
        kind = str(config.get('kind') or 'builtin').lower()
        if kind == 'command':
            self._run_config_command(config)
        else:
            self._dispatch_builtin_action(config)

    def _remove_retired_config_button(self, key: str) -> None:
        """Remove a deleted profile button after its old process exits."""
        self._retired_config_button_keys.discard(key)
        self._config_buttons.pop(key, None)
        if key in self._config_button_order:
            self._config_button_order.remove(key)
        button = self._button_widgets.pop(key, None)
        if button is not None:
            self._top_controls_layout.removeWidget(button)
            button.deleteLater()
        self._toggle_states.pop(key, None)

    def _config_label(self, config: dict) -> str:
        return str(config.get('label') or config.get('key') or 'Command')

    @staticmethod
    def _config_runs_on_host(config: dict) -> bool:
        kind = str(config.get('kind') or 'builtin').lower()
        return kind == 'command' and bool(config.get('host'))

    def _set_config_visual(self, config: dict, state: str, text: str, enabled: bool):
        key = str(config.get('key'))
        if key == 'sim':
            self.set_toggle_visual(state, text, enabled)
            return
        self._set_toggle_state(key, self._get_button_widget(key), state, text, enabled)

    def _mark_config_button_stopped(self, key: str) -> None:
        cfg = self._config_buttons.get(key)
        if cfg is None:
            return
        label = self._config_label(cfg)
        self._set_config_visual(cfg, 'red', f'Start {label}', True)
        getattr(
            self,
            '_active_config_button_configs',
            {},
        ).pop(key, None)
        if key in getattr(self, '_retired_config_button_keys', set()):
            self._remove_retired_config_button(key)

    def _reset_config_button_visuals(
        self,
        *,
        preserve_running_host_commands: bool = False,
    ):
        for key in self._config_button_order:
            config = self._config_buttons.get(key, {})
            running_config = getattr(
                self,
                '_active_config_button_configs',
                {},
            ).get(key, config)
            label = self._config_label(config)
            if (
                preserve_running_host_commands
                and self._config_runs_on_host(running_config)
                and (tab := self.tasks.get(key)) is not None
                and tab.is_running()
            ):
                self._set_config_visual(
                    config,
                    'green',
                    f'Stop {label}',
                    True,
                )
                continue
            self._set_config_visual(config, 'red', f'Start {label}', True)

    @staticmethod
    def _neutralize_compose_ignore(cmd: str) -> str:
        cmd = cmd.strip()
        if not cmd:
            return cmd
        return f'COMPOSE_IGNORE_ORPHANS= {cmd}'

    def _prepared_config_stop_command(self, config: dict) -> str:
        """Return a toolbar stop command with its configured environment."""
        command = str(config.get('stop_command') or '').strip()
        if not command:
            return ''
        if config.get('pass_ros_master_uri'):
            master = self._current_master_uri()
            if master:
                command = f"ROS_MASTER_URI={self._sh_quote(master)} {command}"
        if self._config_runs_on_host(config):
            command = self._neutralize_compose_ignore(command)
        return command

    def _dispatch_builtin_action(self, config: dict):
        action = str(config.get('action') or config.get('key') or '').strip().lower()
        button = self._get_button_widget(config.get('key', ''))
        if action in {'sim', 'toggle_sim', 'sim_toggle'}:
            if not self._guard_toggle_action('sim', button):
                return
            self.toggle_sim()
        elif action in {'tables', 'tables_demo', 'toggle_tables'}:
            if not self._guard_toggle_action('tables', button):
                return
            self.toggle_tables_demo()
        elif action in {'rviz', 'toggle_rviz'}:
            if not self._guard_toggle_action('rviz', button):
                return
            self.toggle_rviz()
        elif action in {'rqt', 'rqt_tables', 'toggle_rqt'}:
            if not self._guard_toggle_action('rqt', button):
                return
            self.toggle_rqt_tables_demo()
        elif action in {'refresh', 'refresh_status', 'refresh_sim'}:
            self._on_refresh_clicked()
        else:
            popups.information(self, 'Buttons', f'No builtin action registered for "{action}".')

    def _run_config_command(self, config: dict):
        command = str(config.get('command') or '').strip()
        if not command:
            popups.information(self, 'Buttons', 'Command is missing for this button.')
            return
        key = str(config.get('key') or '').strip() or 'command'
        button = self._get_button_widget(key)
        if not self._guard_toggle_action(key, button):
            return
        setup = str(config.get('setup') or '').strip()
        run_on_host = bool(config.get('host'))
        log_command = str(config.get('log_command') or '').strip()
        pass_master = bool(config.get('pass_ros_master_uri'))
        label = self._config_label(config)
        tab = self._ensure_tab(key, label, closable=False)
        if tab.is_running() or (not run_on_host and bool(tab.exec_id)):
            self._set_config_visual(config, 'yellow', f'Stopping {label}...', False)
            running_config = getattr(
                self,
                '_active_config_button_configs',
                {},
            ).get(
                key,
                config,
            )

            def _done():
                self._set_config_visual(config, 'red', f'Start {label}', True)

            stop_cmd_for_running = (
                self._prepared_config_stop_command(running_config)
                if self._config_runs_on_host(running_config) else None
            )
            self._stop_custom_tab(tab, on_stopped=_done, stop_command=stop_cmd_for_running)
            return
        if not run_on_host and not self._confirm_workspace_mismatch_warning(label):
            return
        if not hasattr(self, '_active_config_button_configs'):
            self._active_config_button_configs = {}
        self._active_config_button_configs[key] = copy.deepcopy(config)
        # an agent's start (remote control, or an Auto Launch it started): agent_args apply, the user's click: none
        agent = str(getattr(self, '_remote_start_client', '') or '')
        if agent and config.get('agent_args'):
            forced = ' '.join(f'{n}:={v}' for n, v in config['agent_args'].items())
            self._log_info(f'{key}: started by {agent} through the remote control, so {forced}')

        def _apply_env(
            cmd: str,
            host_ros_env: Optional[dict[str, str]] = None,
        ) -> str:
            if not pass_master:
                return cmd
            master = (host_ros_env or {}).get('ROS_MASTER_URI')
            if not master:
                master = self._current_master_uri()
            if not master:
                return cmd
            return f"ROS_MASTER_URI={self._sh_quote(master)} {cmd}"

        def _run_command(host_ros_env: dict[str, str] | None = None):
            host_ros_env = host_ros_env or {}
            key_label = config.get('key', 'button')
            full_command = MainWindow._command_with_generic_args(
                self,
                command,
                config,
                agent,
            )
            if config.get('world_config_required'):
                arg_name = str(config.get('world_arg_name') or 'world_config')
                world = self._current_world()
                if world:
                    full_command = f"{command} {arg_name}:={self._sh_quote(world)}"
                else:
                    self._log_info('world_config_required set but no world selected; running without flag')
            if setup:
                composed = f'{setup} && {full_command}'
                full_command = f"bash -lc {self._sh_quote(composed)}"
            full_command = _apply_env(full_command, host_ros_env)
            log_command_full = (
                _apply_env(log_command, host_ros_env) if log_command else ''
            )
            if run_on_host:
                full_command = self._neutralize_compose_ignore(full_command)
                if log_command_full:
                    log_command_full = self._neutralize_compose_ignore(log_command_full)
            self._log_info(f'running configured command ({key_label}): {full_command}')

            def mark_started() -> None:
                self._focus_tab(key)
                self._update_stop_custom_enabled()
                self._set_config_visual(
                    config, 'green', f'Stop {label}', True
                )

            if run_on_host:
                tab.container_name = None
                tab.exec_id = None
                tab.set_environment_overrides(host_ros_env)
                if host_ros_env:
                    self._log_info(
                        'host ROS environment: '
                        f'ROS_MASTER_URI={host_ros_env["ROS_MASTER_URI"]}, '
                        f'ROS_IP={host_ros_env["ROS_IP"]}'
                    )
                if log_command_full:
                    command_env = os.environ.copy()
                    command_env.update(host_ros_env)
                    self._sp_run_async(
                        ['bash', '-lc', full_command],
                        log_key=tab.key,
                        check=False,
                        env=command_env,
                        on_finished=lambda _cp: (
                            tab.start_program(
                                'bash', ['-lc', log_command_full]
                            ),
                            mark_started(),
                        ),
                        on_error=lambda _exc: mark_started(),
                    )
                else:
                    tab.start_program('bash', ['-lc', full_command])
                    mark_started()
            else:
                def launch_container() -> None:
                    exec_id = uuid.uuid4().hex
                    tab.exec_id = exec_id
                    tab.container_name = f'mpcmd-{exec_id[:10]}'
                    service = self._configured_command_service(config)
                    wrapped = self._wrap_line_buffered(full_command)
                    args = [
                        'compose', 'run', '--rm', '--name', tab.container_name,
                        '--label', f'mobipick.exec={exec_id}',
                        '--label', f'mobipick.tab={key}',
                        *self._compose_env_args(
                            container_name=tab.container_name,
                            desktop_entry=desktop_entry_for_command(full_command),
                        ),
                        service, 'bash', '-lc', wrapped,
                    ]
                    def start() -> None:
                        tab.start_program('docker', args)
                        self._schedule_host_to_container_copy(tab)
                        mark_started()

                    self._claim_xhost(
                        tab,
                        key,
                        log_key=tab.key,
                        on_finished=start,
                    )

                self._ensure_network(
                    log_key=tab.key, on_finished=launch_container
                )

        self._set_config_visual(config, 'yellow', f'Starting {label}...', False)
        if run_on_host:
            remote_master = self._remote_master_enabled()
            master_uri = self._current_master_uri()
            roscore_running = self.is_roscore_running()
            self._async_tasks.submit(
                lambda: self._host_ros_environment(
                    remote_master=remote_master,
                    master_uri=master_uri,
                    roscore_running=roscore_running,
                ),
                on_result=_run_command,
                on_error=lambda _exc: _run_command({}),
            )
        elif config.get('requires_roscore', True):
            self._ensure_roscore_ready(_run_command)
        else:
            _run_command()

    # ---------- Log tab helpers ----------

    def _fmt_args(self, args_or_str) -> str:
        if isinstance(args_or_str, str):
            return args_or_str
        return ' '.join(shlex.quote(s) for s in args_or_str)

    def _compose_env_args(
        self,
        overrides: Optional[dict[str, str]] = None,
        *,
        container_name: str | None = None,
        ogre_glx: bool = False,
        desktop_entry: str | None = None,
    ) -> list[str]:
        display_runtime = self._display_runtime()
        for warning in display_runtime.warnings:
            if warning not in self._display_warnings_logged:
                self._display_warnings_logged.add(warning)
                self._log_info(f'display configuration: {warning}')
        env_args: list[str] = []
        for source, target, access in display_runtime.mounts:
            env_args.extend(
                ['--volume', f'{source}:{target}:{access}']
            )
        # The host's time zone first, so a TZ in the settings or an override
        # still wins; without it every container clock shows UTC.
        compose_env = host_timezone_environment()
        compose_env.update(CONFIG['process']['compose_run_env'])
        compose_env.update(graphics_device_group_environment())
        compose_env.update(display_runtime.environment)
        if ogre_glx:
            compose_env.update(ogre_glx_environment(display_runtime))
        if desktop_entry:
            compose_env.update(tool_window_environment(desktop_entry))
        workspace_env = self._workspace_runtime_env()
        effective_workspace_env = dict(workspace_env)
        if overrides:
            for key, value in overrides.items():
                effective_workspace_env[str(key)] = str(value)
        compose_env.update(workspace_env)
        compose_env.update(self._image_runtime_env(effective_workspace_env))
        if self._selected_image:
            compose_env['MOBIPICK_IMAGE'] = self._selected_image
        world = self._current_world()
        if world:
            compose_env['MOBIPICK_WORLD'] = world
        master_uri = self._current_master_uri()
        if master_uri:
            compose_env['ROS_MASTER_URI'] = master_uri
        if overrides:
            for key, value in overrides.items():
                compose_env[str(key)] = str(value)
        # This is a host-integration boundary, not a configurable command
        # default. Apply it last so per-command overrides cannot reconnect a
        # container application to the host desktop notification service.
        compose_env.update(blocked_desktop_notification_environment())
        for key, value in compose_env.items():
            if key in {
                'MOBIPICK_WORKSPACE_COMPAT_ROOTS',
                'MOBIPICK_WORKSPACE_MOUNT_SOURCE',
            }:
                continue
            env_args.extend(['--env', f'{key}={value}'])
        return env_args

    @staticmethod
    def _display_runtime() -> DisplayRuntime:
        """Return display transports available to one-off containers."""
        display_config = CONFIG.get('display', {})
        mode = (
            display_config.get('mode', 'auto')
            if isinstance(display_config, dict)
            else 'auto'
        )
        return detect_display_runtime(str(mode))

    @staticmethod
    def _normalize_ros_master_uri(value) -> str:
        raw = str(value or '').strip()
        if not raw:
            return ''
        if '://' not in raw:
            raw = f'http://{raw}'
        try:
            parsed = urlsplit(raw)
            port = parsed.port or 11311
        except ValueError:
            return ''
        if (
            parsed.scheme.lower() != 'http'
            or not parsed.hostname
            or parsed.username
            or parsed.password
            or parsed.query
            or parsed.fragment
            or parsed.path not in {'', '/'}
        ):
            return ''
        hostname = parsed.hostname
        if ':' in hostname:
            hostname = f'[{hostname}]'
        return f'http://{hostname}:{port}'

    def _remote_master_enabled(self) -> bool:
        return bool(
            getattr(self, '_remote_master_enabled_value', False)
        )

    def _ros_tool_service(self) -> str:
        if self._remote_master_enabled():
            return self._remote_ros_service
        return 'mobipick_cmd'

    def _configured_command_service(self, config: dict) -> str:
        service = str(config.get('service') or '').strip()
        allowed = {'mobipick', 'mobipick_cmd', self._remote_ros_service}
        if service in allowed:
            if service == 'mobipick_cmd' and self._remote_master_enabled():
                # mobipick_cmd sits on the "mobipick" Docker bridge, whose
                # addresses the robot cannot reach back, so its nodes would
                # register with the remote master and then be unreachable.
                # The remote service is the same tool on host networking.
                label = self._config_label(config)
                self._log_info(
                    f'{label}: remote ROS master mode runs mobipick_cmd as '
                    f'{self._remote_ros_service} (host networking)'
                )
                return self._remote_ros_service
            return service
        if service:
            label = self._config_label(config)
            self._log_info(
                f'unknown compose service "{service}" for {label}; '
                f'using {self._ros_tool_service()}'
            )
        return self._ros_tool_service()

    def _current_master_uri(self) -> str:
        if self._remote_master_enabled():
            return self._remote_master_uri_value
        if getattr(self, '_roscore_stopping', False):
            return 'http://mobipick:11311'
        if getattr(self, '_roscore_running_cached', False):
            return f'http://{self._roscore_container_name}:11311'
        if 'roscore' in self.tasks and self.tasks['roscore'].is_running():
            self._roscore_running_cached = True
            return f'http://{self._roscore_container_name}:11311'
        return 'http://mobipick:11311'

    def _robot_ssh_target(self) -> str:
        """Return ``user@host`` of the robot behind the remote ROS master.

        Empty when no remote master is in use or its URI names no host. The
        host defaults to the master's host, which is the robot itself
        (``http://mobipick-os-sensor:11311`` -> ``robot@mobipick-os-sensor``).
        """
        if not self._remote_master_enabled():
            return ''
        host = str(self._ros_cfg.get('robot_ssh_host', '') or '').strip()
        if not host:
            host = urlsplit(self._current_master_uri()).hostname or ''
        if not host:
            return ''
        user = str(self._ros_cfg.get('robot_ssh_user', '') or '').strip()
        return f'{user}@{host}' if user else host

    def _robot_ssh_options(self) -> list[str]:
        """Return the ssh options for a robot shell (no password prompts)."""
        raw = self._ros_cfg.get('robot_ssh_options')
        if isinstance(raw, str):
            return shlex.split(raw)
        if isinstance(raw, (list, tuple)):
            return [str(option) for option in raw]
        return ['-o', 'BatchMode=yes', '-o', 'ConnectTimeout=10']

    def _robot_shell_by_default(self) -> bool:
        """Report whether a remote shell goes to the robot without being asked.

        Off by default: ROS work belongs in the tool container, and only
        debugging of the robot PC itself needs a shell on the robot.
        """
        raw = self._ros_cfg.get('robot_shell_by_default', False)
        if isinstance(raw, str):
            return raw.strip().lower() in {'1', 'true', 'yes', 'on'}
        return bool(raw)

    def _remote_host_ros_environment(
        self, master_uri: str | None = None
    ) -> dict[str, str]:
        """Return ROS addresses for a host process using the remote master."""
        master = master_uri or self._current_master_uri()
        hostname = urlsplit(master).hostname if master else ''
        if not hostname:
            return {}
        try:
            probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                # No packet is sent; connect() only picks the route the host
                # would use to reach the master, and with it our own address.
                probe.connect((hostname, urlsplit(master).port or 11311))
                host_ip = probe.getsockname()[0]
            finally:
                probe.close()
            if ip_address(host_ip).version != 4:
                return {}
        except (OSError, ValueError):
            message = (
                f'could not determine a host address reachable from {master}; '
                'starting the host command without ROS network overrides'
            )
            runner = getattr(self, '_async_tasks', None)
            if runner is not None:
                runner.post(lambda: self._log_info(message))
            else:
                self._log_info(message)
            return {}
        return {'ROS_MASTER_URI': master, 'ROS_IP': host_ip}

    def _host_ros_environment(
        self,
        *,
        remote_master: bool | None = None,
        master_uri: str | None = None,
        roscore_running: bool | None = None,
    ) -> dict[str, str]:
        """Return ROS addresses for a host process using the active master."""
        remote = (
            self._remote_master_enabled()
            if remote_master is None else remote_master
        )
        if remote:
            return self._remote_host_ros_environment(master_uri)
        running = (
            self.is_roscore_running()
            if roscore_running is None else roscore_running
        )
        if not running:
            return {}
        try:
            command = [
                    'docker',
                    'inspect',
                    '--format',
                    '{{if .State.Running}}'
                    '{{json (index .NetworkSettings.Networks "mobipick")}}'
                    '{{end}}',
                    self._roscore_container_name,
                ]
            if not hasattr(self, '_async_tasks'):
                cp = self._sp_run(
                    command,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                    check=False,
                    text=True,
                    log_key='log',
                    log_stdout=False,
                    log_stderr=False,
                )
            else:
                cp = subprocess.run(
                    command,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                    check=False,
                    text=True,
                )
            network = json.loads((cp.stdout or '').strip())
            master_ip = str(network.get('IPAddress') or '').strip()
            host_ip = str(network.get('Gateway') or '').strip()
            if (
                ip_address(master_ip).version != 4
                or ip_address(host_ip).version != 4
            ):
                return {}
        except (AttributeError, json.JSONDecodeError, TypeError, ValueError):
            message = (
                'could not determine the local roscore Docker addresses; '
                'starting the host command without ROS network overrides'
            )
            runner = getattr(self, '_async_tasks', None)
            if runner is not None:
                runner.post(lambda: self._log_info(message))
            else:
                self._log_info(message)
            return {}
        return {
            'ROS_MASTER_URI': f'http://{master_ip}:11311',
            'ROS_IP': host_ip,
        }

    def _set_remote_master_checkbox(self, checked: bool) -> None:
        self.remote_master_checkbox.blockSignals(True)
        self.remote_master_checkbox.setChecked(checked)
        self.remote_master_checkbox.blockSignals(False)

    def _on_remote_master_toggled(self, checked: bool) -> None:
        checked = bool(checked)
        if checked == self._remote_master_enabled_value:
            self.remote_master_input.setEnabled(checked)
            return
        if self._workspace_processes_running():
            popups.warning(
                self,
                'ROS Master',
                'Stop running containers before changing the ROS master.',
            )
            self._set_remote_master_checkbox(
                self._remote_master_enabled_value
            )
            return
        if checked:
            normalized = self._normalize_ros_master_uri(
                self.remote_master_input.text()
            )
            if not normalized:
                popups.warning(
                    self,
                    'ROS Master',
                    'Enter a valid ROS master URI such as '
                    'http://mobipick-os-sensor:11311.',
                )
                self._set_remote_master_checkbox(False)
                return
            self._remote_master_uri_value = normalized
            self.remote_master_input.setText(normalized)
        self._remote_master_enabled_value = checked
        self.remote_master_input.setEnabled(checked)
        self._clear_remote_ros_cleanup_offer()
        if checked:
            MainWindow._switch_careful_off(self)
        MainWindow._refresh_headless_for_target(self)
        self._apply_option_rules(notify=True)   # also greys out the arguments whose scope is off now
        if checked:
            MainWindow._warn_careful_still_on(self)   # after the rules settled: what could not be switched off
        features_dialog = getattr(self, '_features_dialog', None)
        if features_dialog is not None and features_dialog.isVisible():
            features_dialog.refresh()   # its target and the features greyed out by scope follow the switch
        self._apply_env_to_all_tabs()
        self._update_buttons()
        if checked:
            self._log_info(
                'using remote ROS master '
                f'{self._remote_master_uri_value}'
            )
        else:
            self._log_info('using local ROS master')

    def _on_remote_master_uri_edited(self) -> None:
        normalized = self._normalize_ros_master_uri(
            self.remote_master_input.text()
        )
        if not normalized:
            popups.warning(
                self,
                'ROS Master',
                'Enter a valid ROS master URI such as '
                'http://mobipick-os-sensor:11311.',
            )
            self.remote_master_input.setText(
                self._remote_master_uri_value
            )
            return
        if (
            normalized != self._remote_master_uri_value
            and self._workspace_processes_running()
        ):
            popups.warning(
                self,
                'ROS Master',
                'Stop running containers before changing the ROS master.',
            )
            self.remote_master_input.setText(
                self._remote_master_uri_value
            )
            return
        self._remote_master_uri_value = normalized
        self.remote_master_input.setText(normalized)
        self._clear_remote_ros_cleanup_offer()
        self._apply_env_to_all_tabs()
        if self._remote_master_enabled():
            self._log_info(f'remote ROS master set to {normalized}')

    def _build_process_environment(self, extra: Optional[dict[str, str]] = None) -> QProcessEnvironment:
        env = QProcessEnvironment.systemEnvironment()
        workspace_env = self._workspace_runtime_env()
        effective_workspace_env = dict(workspace_env)
        if extra:
            for key, value in extra.items():
                effective_workspace_env[str(key)] = str(value)
        for key, value in CONFIG['process']['qprocess_env'].items():
            env.insert(str(key), str(value))
        for key, value in graphics_device_group_environment().items():
            env.insert(key, value)
        for key, value in container_hostname_environment(
            CONFIG['process']['compose_run_env']
        ).items():
            env.insert(key, value)
        for key, value in workspace_env.items():
            env.insert(str(key), str(value))
        for key, value in self._image_runtime_env(
            effective_workspace_env
        ).items():
            env.insert(str(key), str(value))
        if self._selected_image:
            env.insert('MOBIPICK_IMAGE', self._selected_image)
        world = self._current_world()
        if world:
            env.insert('MOBIPICK_WORLD', world)
        if extra:
            for key, value in extra.items():
                env.insert(str(key), str(value))
        return env

    def _terminal_env_overrides(self) -> dict[str, str]:
        if not self._terminal_run_as_root_requested():
            return {}
        return {
            'MOBIPICK_UID': '0',
            'MOBIPICK_GID': '0',
            'MOBIPICK_HOST_USER': 'root',
            'MOBIPICK_HOST_GROUP': 'root',
            'MOBIPICK_HOST_HOME': '/root',
            'MOBIPICK_CONTAINER_USER': 'root',
        }

    def _terminal_run_as_root_requested(self) -> bool:
        checkbox = getattr(self, 'terminal_root_checkbox', None)
        return bool(checkbox and checkbox.isChecked())

    def _prepare_run_env(self, run_kwargs: dict) -> dict:
        env = run_kwargs.get('env')
        if env is None:
            env = os.environ.copy()
        else:
            env = {str(k): str(v) for k, v in env.items()}
        for key, value in CONFIG['process']['qprocess_env'].items():
            env[str(key)] = str(value)
        env.update(graphics_device_group_environment())
        env.update(
            container_hostname_environment(
                CONFIG['process']['compose_run_env']
            )
        )
        workspace_env = self._workspace_runtime_env()
        for key, value in workspace_env.items():
            env[str(key)] = str(value)
        for key, value in self._image_runtime_env(workspace_env).items():
            env[str(key)] = str(value)
        if self._selected_image:
            env['MOBIPICK_IMAGE'] = self._selected_image
        world = self._current_world()
        if world:
            env['MOBIPICK_WORLD'] = world
        run_kwargs['env'] = env
        return run_kwargs

    def _safe_docker_cmd(self, *docker_args: str, suppress_output: bool = True) -> list[str]:
        shell_cmd = shlex.join(['docker', *docker_args])
        if suppress_output:
            shell_cmd += ' >/dev/null 2>&1'
        shell_cmd += ' || true'
        return ['bash', '-lc', shell_cmd]

    def _interrupt_container_cmds(self, container_id: str) -> list[list[str]]:
        """The SIGINT that starts a container's clean ROS shutdown (#273).

        The GUI's containers run ``bash -lc "...; roslaunch ..."``, so a
        ``docker kill -s INT`` reaches bash as PID 1, which waits for its
        foreground roslaunch and forwards nothing: the stop then ends in
        SIGKILL and no node unregisters from the master. At the next start
        the master sends "new node registered with same name" shutdown calls
        to the dead nodes' addresses, which the recreated container reuses,
        and about one restart in five loses a random node of the fresh sim.
        So the roslaunch processes inside get the SIGINT themselves first;
        the container's own SIGINT follows as before (a container without
        roslaunch is unchanged).
        """
        return [
            self._safe_docker_cmd('exec', container_id, 'pkill', '-INT', '-x', 'roslaunch'),
            self._safe_docker_cmd('kill', '-s', 'INT', container_id),
        ]

    # one pass over the local master's nodes (#273): ping all of them at once
    # (rosnode cleanup pings one by one, 3 s each when a dead node's address is
    # gone, minutes for a killed sim's ~70 nodes) and unregister the ones that
    # do not answer, as rosnode cleanup does.
    # A node can also stay at the master with no topic or service at all: every
    # rospy node that logs holds a cached-parameter subscription
    # (/rosout_disable_topics_generation) that it never drops, not even at a
    # clean exit, and the master keeps a node with any registration left.
    # rosnode list and rosnode cleanup do not see that subscription. A new sim
    # container gets the same IP address, so when a new node registers under
    # such a name the master sends "new node registered with same name" to the
    # old address and shuts down whichever new node now holds that port (one
    # sim-only restart in four lost a random node: the arm controller spawner,
    # the pick pose selector). The candidates are every node the last sim run
    # started (its roslaunch "process[...]: started" lines in the sim tab's log
    # file, also after a crash and for short-lived spawners that exited long
    # before the stop), the snapshot taken before the stop, and each dead
    # node. Purged is a candidate that the master still holds at an address on
    # the sim container's host (from roslaunch's "started roslaunch server"
    # line; without it only snapshot entries at their recorded address and dead
    # nodes count) and whose address is silent: nobody there (connection
    # refused, host or network unreachable) or, on the sim host only and for a
    # name of the sim run or the snapshot, no answer within 6 s (a stopped
    # container's address often just times out; the GUI passes the sim host
    # only after docker ps showed no sim container running, and a node found
    # dead only by the ping may belong to another container that took the
    # freed address, so its timeout does not count). Anywhere else a
    # timeout or any other answer counts as alive, so a slow live node in
    # another container is never touched. The probe sets its own 6 s timeout
    # after the ping pass (rosnode's ping sets 3 s for the whole process).
    # The purge drops that parameter subscription under the old address, which
    # empties the entry and the master deletes it without calling anyone; an
    # entry that still holds some other parameter is taken over by a dummy
    # address and then dropped (the master's one shutdown call then goes to
    # the old address, which was just found silent). Lookups run one by one:
    # one master proxy shared by threads mixed up the answers. The script's
    # arguments: the sim host (or ''), then the sim run's node names.
    _LOCAL_MASTER_CLEANUP_PY = (
        'import concurrent.futures as cf, errno, json, os, socket, sys, rosgraph, rosnode, xmlrpc.client\n'
        'from urllib.parse import urlparse\n'
        "SNAPSHOT = '/tmp/mobipick_gui_master_nodes.json'\n"
        "master = rosgraph.Master('/mobipick_gui_cleanup')\n"
        'nodes = sorted({n for kind in master.getSystemState() for _, names in kind for n in names})\n'
        'def alive(name):\n'
        '    try:\n'
        '        return rosnode.rosnode_ping(name, max_count=1)\n'
        '    except Exception:\n'
        '        return False\n'
        'with cf.ThreadPoolExecutor(32) as pool:\n'
        '    dead = [n for n, ok in zip(nodes, pool.map(alive, nodes)) if not ok]\n'
        'if dead:\n'
        '    rosnode.cleanup_master_blacklist(master, dead)\n'
        "print('ROS master cleanup: %d nodes, %d unreachable unregistered%s' % "
        "(len(nodes), len(dead), (': ' + ' '.join(dead)) if dead else ''))\n"
        'try:\n'
        '    snapshot = json.load(open(SNAPSHOT))\n'
        'except Exception:\n'
        '    snapshot = {}\n'
        'try:\n'
        "    run_id = master.getParam('/run_id')\n"
        'except Exception:\n'
        '    run_id = None\n'
        "known = snapshot.get('nodes', {}) if run_id and snapshot.get('run_id') == run_id else {}\n"
        "host = sys.argv[1] if len(sys.argv) > 1 else ''\n"
        'launched = set(sys.argv[2:]) if host else set()\n'
        'def api_of(name):\n'
        '    try:\n'
        '        return master.lookupNode(name)\n'
        '    except Exception:\n'
        '        return None\n'
        'GONE = (errno.ECONNREFUSED, errno.EHOSTUNREACH, errno.ENETUNREACH, errno.EHOSTDOWN)\n'
        'def answers(api):\n'
        '    try:\n'
        "        xmlrpc.client.ServerProxy(api).getPid('/mobipick_gui_cleanup')\n"
        "        return 'yes'\n"
        '    except socket.timeout:\n'
        "        return 'timeout'\n"
        '    except OSError as exc:\n'
        "        return 'no' if exc.errno in GONE else 'yes'\n"
        '    except Exception:\n'
        "        return 'yes'\n"
        'names = sorted(set(dead) | set(known) | launched)\n'
        'apis = {n: api_of(n) for n in names}\n'
        'registered = [n for n in names if apis[n]]\n'
        'elsewhere = [n for n in registered if host and urlparse(apis[n]).hostname != host]\n'
        'moved = [n for n in registered if n not in elsewhere and n not in dead and n not in launched\n'
        '         and apis[n] != known.get(n)]\n'
        'left = [n for n in registered if n not in elsewhere and n not in moved]\n'
        'socket.setdefaulttimeout(6.0)\n'
        'with cf.ThreadPoolExecutor(32) as pool:\n'
        '    ok = dict(zip(left, pool.map(answers, [apis[n] for n in left])))\n'
        "stale = [n for n in left if ok[n] == 'no' or (ok[n] == 'timeout' and host\n"
        "         and urlparse(apis[n]).hostname == host and (n in launched or n in known))]\n"
        'for name in stale:\n'
        '    try:\n'
        "        rosgraph.Master(name).unsubscribeParam(apis[name], '/rosout_disable_topics_generation')\n"
        '        if api_of(name) == apis[name]:\n'
        "            dummy = 'http://127.0.0.1:9/'\n"
        "            rosgraph.Master(name).registerSubscriber('/mobipick_gui_purge', 'std_msgs/Empty', dummy)\n"
        "            rosgraph.Master(name).unregisterSubscriber('/mobipick_gui_purge', dummy)\n"
        '    except Exception:\n'
        '        pass\n'
        "keep = {n: a for n, a in known.items() if apis.get(n) == a and n not in stale}\n"
        'if keep:\n'
        "    json.dump({'run_id': run_id, 'nodes': keep}, open(SNAPSHOT, 'w'))\n"
        'elif os.path.exists(SNAPSHOT):\n'
        '    os.remove(SNAPSHOT)\n'
        "print('ROS master cleanup: %d stale entries purged%s; left alone: %d answering, %d on another host, '\n"
        "      '%d at a new address, %d not registered' % (len(stale), (': ' + ' '.join(stale)) if stale else '',\n"
        "      len(left) - len(stale), len(elsewhere), len(moved), len(names) - len(registered)))\n"
    )

    # the names and addresses of the local master's nodes, taken just before a
    # sim stop so that the cleanup after it can find the entries rosnode list
    # does not show (see above); merged into the file while the master runs
    _LOCAL_MASTER_SNAPSHOT_PY = (
        'import json, rosgraph\n'
        "SNAPSHOT = '/tmp/mobipick_gui_master_nodes.json'\n"
        "master = rosgraph.Master('/mobipick_gui_snapshot')\n"
        "run_id = master.getParam('/run_id')\n"
        'try:\n'
        '    snapshot = json.load(open(SNAPSHOT))\n'
        'except Exception:\n'
        '    snapshot = {}\n'
        "nodes = snapshot.get('nodes', {}) if snapshot.get('run_id') == run_id else {}\n"
        'for name in sorted({n for kind in master.getSystemState() for _, names in kind for n in names}):\n'
        '    try:\n'
        '        nodes[name] = master.lookupNode(name)\n'
        '    except Exception:\n'
        '        pass\n'
        "json.dump({'run_id': run_id, 'nodes': nodes}, open(SNAPSHOT, 'w'))\n"
        "print('ROS master snapshot: %d nodes' % len(nodes))\n"
    )

    def _local_master_snapshot_cmd(self) -> list[str]:
        """Record the local master's node addresses before a sim stop."""
        script = (
            'source /opt/ros/noetic/setup.bash >/dev/null 2>&1; '
            'timeout 5 python3 -c '
            + shlex.quote(self._LOCAL_MASTER_SNAPSHOT_PY)
            + ' 2>&1 || true'
        )
        return ['docker', 'exec', self._roscore_container_name, 'bash', '-lc', script]

    def _snapshot_local_master(
        self,
        on_finished: Callable[[], None] | None = None,
        *,
        log_key: str = 'log',
    ) -> None:
        """Before each sim stop: the cleanup after the stop purges the
        listed nodes the master still holds at an address that went silent."""
        if self._remote_master_enabled() or not self.is_roscore_running():
            if on_finished:
                QTimer.singleShot(0, on_finished)
            return
        self._run_command_sequence(
            [self._local_master_snapshot_cmd()],
            log_key=log_key,
            on_finished=on_finished,
        )

    _ROSLAUNCH_STARTED_RE = re.compile(r'process\[([A-Za-z0-9_/]+)-\d+\]: started with pid')
    _ROSLAUNCH_SERVER_RE = re.compile(r'started roslaunch server https?://([^:/\s]+)')

    def _sim_run_nodes(self) -> tuple[str, list[str]]:
        """The sim host and the node names the last sim run started, from the
        sim tab's log file ('' and [] when there is none to read)."""
        tab = getattr(self, 'tasks', {}).get('sim')
        writer = getattr(tab, '_disk_log', None) if tab is not None else None
        path = getattr(writer, 'path', None)
        if path is None:
            return '', []
        hosts: list[str] = []
        found: set[str] = set()
        try:
            if getattr(writer, 'is_open', False):
                writer.flush()
            # a long run's log is ~100 MB: only roslaunch's own lines go to the
            # regular expressions (a plain substring test per line is cheap)
            with open(path, 'r', encoding='utf-8', errors='replace') as handle:
                for line in handle:
                    if line.startswith('process['):
                        match = self._ROSLAUNCH_STARTED_RE.match(line)
                        if match:
                            found.add('/' + match.group(1).strip('/'))
                    elif line.startswith('started roslaunch server'):
                        match = self._ROSLAUNCH_SERVER_RE.match(line)
                        if match:
                            hosts.append(match.group(1))
        except (OSError, ValueError):
            return '', []
        return (hosts[-1] if hosts else ''), sorted(found)

    def _local_master_cleanup_cmd(self, host: str = '', names: list[str] | None = None) -> list[str]:
        """Unregister unreachable nodes at the local roscore (#273) and purge
        the stale entries of the last sim run (see above)."""
        args = ' '.join(shlex.quote(a) for a in [host, *(names or [])])
        script = (
            'source /opt/ros/noetic/setup.bash >/dev/null 2>&1; '
            'timeout 30 python3 -c '
            + shlex.quote(self._LOCAL_MASTER_CLEANUP_PY) + ' ' + args
            + ' 2>&1 | grep -v "^ERROR: connection refused\\|^cannot ping" || true'
        )
        return ['docker', 'exec', self._roscore_container_name, 'bash', '-lc', script]

    def _cleanup_local_master(
        self,
        on_finished: Callable[[], None] | None = None,
        *,
        log_key: str = 'log',
    ) -> None:
        """Before each sim start and after each sim stop (#273): a killed
        container's nodes stay registered at the local master; this removes
        them, so no stale twin of a new node's name exists when it registers.
        Remote masters keep their manual "Clean stale ROS nodes"."""
        if self._remote_master_enabled() or not self.is_roscore_running():
            if on_finished:
                QTimer.singleShot(0, on_finished)
            return
        self._append_gui_html(
            log_key,
            '<i>Unregistering unreachable nodes from the local ROS master...</i>',
        )
        def _run(host: str, names: list[str]) -> None:
            self._run_command_sequence(
                [self._local_master_cleanup_cmd(host, names)],
                log_key=log_key,
                on_finished=on_finished,
            )

        def _sim_containers(ids: list[str]) -> None:
            # the sim host and names (a timeout there counts as silent) only
            # while no sim container runs; otherwise the plain purge
            if ids:
                _run('', [])
            else:
                _run(*self._sim_run_nodes())

        self._resolve_container_ids_async(
            name=self._sim_container_name,
            on_finished=_sim_containers,
            on_error=lambda _exc: _run('', []),
        )

    @staticmethod
    def _normalize_stop_timeout(value) -> int | None:
        try:
            timeout = int(value)
        except (TypeError, ValueError):
            return None
        if timeout < 0:
            return None
        return timeout

    @staticmethod
    def _normalize_grace(value, default: float) -> float:
        """Return a non-negative shutdown grace period in seconds."""
        try:
            grace = float(default if value is None else value)
        except (TypeError, ValueError):
            return float(default)
        return max(0.0, grace)

    def _fast_stop_enabled(self) -> bool:
        """Return whether the user selected immediate container stopping."""
        checkbox = getattr(self, 'fast_stop_checkbox', None)
        return bool(checkbox and checkbox.isChecked())

    def _shutdown_grace(
        self,
        *,
        stopping_local_roscore: bool = False,
        exiting: bool = False,
    ) -> float:
        """Select the wait for the current master and shutdown policy."""
        if stopping_local_roscore or self._fast_stop_enabled():
            return 0.0
        if exiting:
            return self._ros_shutdown_grace_exit_s
        return self._ros_shutdown_grace_s

    def _clear_remote_ros_cleanup_offer(self) -> None:
        self._remote_ros_cleanup_pending = False
        button = getattr(self, 'clean_stale_ros_nodes_button', None)
        if button is not None:
            button.setEnabled(False)

    def _offer_remote_ros_cleanup(self, *, log_key: str = 'log') -> None:
        """Offer manual stale-registration cleanup after a remote fast stop."""
        if not self._remote_master_enabled() or not self._fast_stop_enabled():
            return
        if self._remote_ros_cleanup_pending:
            return
        self._remote_ros_cleanup_pending = True
        button = getattr(self, 'clean_stale_ros_nodes_button', None)
        if button is not None:
            button.setEnabled(True)
        self._append_gui_html(
            log_key,
            '<i>Fast stop may leave registrations at the remote ROS master. '
            'Use "Clean stale ROS nodes" if needed.</i>',
        )

    def _run_remote_ros_cleanup(self) -> None:
        """Run rosnode cleanup against the configured remote ROS master."""
        if not self._remote_master_enabled():
            self._clear_remote_ros_cleanup_offer()
            popups.information(
                self,
                'Clean stale ROS nodes',
                'This cleanup is only needed while using a remote ROS master.',
            )
            return
        answer = popups.ask(
            QMessageBox.Warning,
            'Clean stale ROS nodes',
            'This checks the remote ROS master and unregisters nodes that '
            'cannot be reached. Temporarily unavailable nodes may also be '
            'removed. Continue?',
            QMessageBox.Yes | QMessageBox.Cancel,
            QMessageBox.Cancel,
        )
        if answer != QMessageBox.Yes:
            return

        exec_id = uuid.uuid4().hex
        container_name = f'mpcmd-cleanup-{exec_id[:10]}'
        command = [
            'docker', 'compose', 'run', '--rm', '--name', container_name,
            '--label', f'mobipick.exec={exec_id}',
            '--label', 'mobipick.tab=log',
            *self._compose_env_args(container_name=container_name),
            self._ros_tool_service(), 'bash', '-lc',
            self._wrap_line_buffered("printf 'y\\n' | rosnode cleanup"),
        ]
        self.clean_stale_ros_nodes_button.setEnabled(False)
        self._append_gui_html(
            'log',
            '<i>Cleaning unreachable registrations from the remote ROS '
            'master...</i>',
        )

        def _finished():
            self._clear_remote_ros_cleanup_offer()
            self._append_gui_html('log', '<i>ROS node cleanup finished.</i>')

        self._ensure_network(
            log_key='log',
            on_finished=lambda: self._run_command_sequence(
                [command],
                on_finished=_finished,
                log_key='log',
            ),
        )

    def _wait_for_container_exit_cmd(
        self,
        container_id: str,
        grace_s: float,
    ) -> list[str]:
        """Wait for a signalled container to exit before it is stopped.

        A clean roslaunch shutdown unregisters every node at the master, one
        XML-RPC round trip each, which takes seconds when that master is the
        robot's. Stopping the container before that finishes leaves the
        registrations behind, and everything that later tries to reach those
        dead nodes waits out a TCP timeout ("XmlRpcClient::writeRequest: write
        error"). ``docker wait`` returns immediately once the container is
        gone, so this only costs time when the shutdown really needs it.
        """
        shell_cmd = (
            f'timeout {grace_s:g} '
            + shlex.join(['docker', 'wait', container_id])
            + ' >/dev/null 2>&1 || true'
        )
        return ['bash', '-lc', shell_cmd]

    def _docker_stop_args(self, container_id: str) -> list[str]:
        if self._docker_stop_timeout is None:
            return ['stop', container_id]
        return ['stop', '--time', str(self._docker_stop_timeout), container_id]

    def _docker_stop_display(self, label: str) -> str:
        if self._docker_stop_timeout is None:
            return f'docker stop {label}'
        return f'docker stop --time {self._docker_stop_timeout} {label}'

    def _ensure_network(
        self,
        *,
        log_key: str = 'log',
        on_finished: Callable[[], None] | None = None,
    ) -> None:
        """Ensure the Compose network without waiting in the GUI thread."""
        waiters = getattr(self, '_network_ensure_waiters', None)
        if waiters is None:
            waiters = []
            self._network_ensure_waiters = waiters
        if on_finished:
            waiters.append(on_finished)
        if getattr(self, '_network_ensure_pending', False):
            return
        self._network_ensure_pending = True

        def done() -> None:
            self._network_ensure_pending = False
            callbacks = list(self._network_ensure_waiters)
            self._network_ensure_waiters.clear()
            for callback in callbacks:
                callback()

        def inspected(cp: subprocess.CompletedProcess) -> None:
            if (cp.stdout or '').strip():
                done()
                return
            self._sp_run_async(
                ['docker', 'network', 'create', 'mobipick'],
                check=False,
                log_key=log_key,
                on_finished=lambda _cp: done(),
                on_error=lambda _exc: done(),
            )

        self._sp_run_async(
            ['docker', 'network', 'ls', '-q', '--filter', 'name=^mobipick$'],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            check=False,
            text=True,
            log_key=log_key,
            log_stdout=False,
            log_stderr=False,
            on_finished=inspected,
            on_error=lambda _exc: self._sp_run_async(
                ['docker', 'network', 'create', 'mobipick'],
                check=False,
                log_key=log_key,
                on_finished=lambda _cp: done(),
                on_error=lambda _error: done(),
            ),
        )

    @staticmethod
    def _split_image_ref(image_ref: str) -> tuple[str, str]:
        if not image_ref:
            return '', ''
        if ':' in image_ref and not image_ref.endswith(']'):
            repo, tag = image_ref.rsplit(':', 1)
            return repo, tag
        return image_ref, ''

    def _docker_cp_entries(self, direction: str) -> list[dict[str, str]]:
        config = getattr(self, '_docker_cp_config', {}) or {}
        if direction not in {'host_to_container', 'container_to_host'}:
            return []
        if not config:
            return []
        workspace = self._workspace_registry.active_workspace()
        key = workspace.name if workspace else 'default'
        section = config.get(key)
        if section is None and key != 'default':
            section = config.get('default')
        if not isinstance(section, dict):
            return []
        values = section.get(direction)
        if not isinstance(values, list):
            return []
        return [value for value in values if isinstance(value, dict)]

    def _docker_cp_workspace_names(self) -> list[str]:
        return [workspace.name for workspace in self._workspace_registry.workspaces]

    def _docker_cp_host_start_path(self, workspace_name: str) -> Path:
        workspace_key = str(workspace_name or '').strip()
        raw_master = str(self._workspace_registry.master_folder or '').strip()
        master = Path(raw_master).expanduser() if raw_master else None
        if workspace_key and master is not None:
            candidate = master / workspace_key
            if candidate.is_dir():
                return candidate
        workspace = self._workspace_registry.get(workspace_key)
        if workspace and workspace.directory.is_dir():
            return workspace.directory
        if master is not None and master.is_dir():
            return master
        return Path.home()

    def _docker_ps_container_records(self) -> list[dict[str, str]]:
        try:
            cp = subprocess.run(
                [
                    'docker',
                    'ps',
                    '--format',
                    '{{.ID}}\t{{.Image}}\t{{.Names}}',
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                check=False,
                text=True,
                timeout=8,
            )
        except Exception as exc:
            self._post_console_log(
                1, f'Failed to query running containers: {exc}'
            )
            return []
        records: list[dict[str, str]] = []
        for line in (cp.stdout or '').splitlines():
            parts = line.split('\t', 2)
            if len(parts) != 3:
                continue
            container_id, image, name = (part.strip() for part in parts)
            if self._image_ref_blacklisted(image):
                continue
            if container_id:
                records.append(
                    {
                        'id': container_id,
                        'image': image,
                        'name': name,
                    }
                )
        return records

    def _docker_cp_workspace_match_images(self, workspace_name: str) -> list[str]:
        match_image = ''
        try:
            match_image = self._workspace_match_image(workspace_name)
        except Exception:
            match_image = ''
        registry_image = ''
        image_for = getattr(self._workspace_registry, 'image_for', None)
        if callable(image_for):
            registry_image = image_for(workspace_name, '')
        selected_image = ''
        try:
            selected_image = getattr(self, '_selected_image', '')
        except Exception:
            selected_image = ''
        candidates = [
            match_image,
            registry_image,
            selected_image
            if self._image_compatible_with_workspace(
                selected_image,
                workspace_name,
            ) is True
            else '',
        ]
        return list(
            dict.fromkeys(
                image.strip()
                for image in candidates
                if (
                    isinstance(image, str)
                    and image.strip()
                    and not self._image_ref_blacklisted(image)
                )
            )
        )

    def _docker_cp_setup_container_options(
        self,
        workspace_name: str | None = None,
    ) -> list[tuple[str, str]]:
        options: list[tuple[str, str]] = []
        seen: set[str] = set()

        def add_record(label: str, container_ref: str) -> None:
            if not container_ref or container_ref in seen:
                return
            options.append((label, container_ref))
            seen.add(container_ref)

        def add_tab(label: str, tab: ProcessTab | None) -> None:
            if not isinstance(tab, ProcessTab):
                return
            if not getattr(tab, 'container_name', None):
                return
            container_ref = self._container_reference_for_tab(tab)
            if not container_ref:
                return
            add_record(label, container_ref)

        workspace_key = (
            self._workspace_registry.active
            if workspace_name is None
            else str(workspace_name or '').strip()
        )
        if workspace_key == 'default':
            workspace_key = ''
        for image_ref in self._docker_cp_workspace_match_images(workspace_key):
            add_record(
                f'Workspace match image ({image_ref})',
                f'{DockerCpConfigDialog.IMAGE_SETUP_PREFIX}{image_ref}',
            )

        records = list(
            self.__dict__.get('_docker_container_records_cache', [])
        )
        for record in records:
            image = record.get('image', '')
            if self._image_ref_blacklisted(image):
                continue
            if self._image_compatible_with_workspace(image, workspace_key) is True:
                label = (
                    'Workspace match container '
                    f'({record.get("name") or record["id"]}, {image})'
                )
                add_record(label, record['id'])

        current = self.tasks.get(self._current_tab_key() or '')
        if current:
            add_tab('Workspace match container (current tab)', current)
        for key in ('sim', 'roscore', 'rviz', 'tables', 'rqt'):
            add_tab(f'Workspace match container ({key})', self.tasks.get(key))
        for key, tab in self.tasks.items():
            add_tab(f'{key}: {getattr(tab, "container_name", "")}', tab)
        return options

    def _docker_cp_container_path_from_setup(
        self,
        container_ref: str,
        default_path: str,
    ) -> str:
        default_path = str(default_path or '').strip()
        if not container_ref:
            return default_path
        start_path = (
            '/'
            if container_ref.startswith(DockerCpConfigDialog.IMAGE_SETUP_PREFIX)
            else default_path or '/'
        )
        dialog = DockerCpContainerPathDialog(
            container_ref=container_ref,
            start_path=start_path,
            list_provider=self._docker_cp_list_container_paths_async,
        )
        if dialog.exec_() == QDialog.Accepted and dialog.selected_path():
            return dialog.selected_path()
        return default_path

    def _docker_cp_container_command(
        self,
        container_ref: str,
        script: str,
    ) -> list[str]:
        image_ref = ''
        if container_ref.startswith(DockerCpConfigDialog.IMAGE_SETUP_PREFIX):
            image_ref = container_ref[
                len(DockerCpConfigDialog.IMAGE_SETUP_PREFIX):
            ]
        if image_ref:
            command = [
                'docker',
                'run',
                '--rm',
                '--user',
                'root',
                '--entrypoint',
                'bash',
            ]
            workspace_env = self._docker_cp_workspace_browser_env()
            source = workspace_env.get('MOBIPICK_WORKSPACE_MOUNT_SOURCE', '')
            target = workspace_env.get('MOBIPICK_WORKSPACE_MOUNT_TARGET', '')
            if source and target:
                command.extend(['--volume', f'{source}:{target}:rw'])
            for key, value in workspace_env.items():
                if key in {
                    'MOBIPICK_WORKSPACE_COMPAT_ROOTS',
                    'MOBIPICK_WORKSPACE_MOUNT_SOURCE',
                }:
                    continue
                command.extend(['--env', f'{key}={value}'])
            command.extend([image_ref, '-lc', script])
            return command
        return ['docker', 'exec', container_ref, 'bash', '-lc', script]

    def _docker_cp_workspace_browser_env(self) -> dict[str, str]:
        try:
            return self._workspace_runtime_env(force_host_workspace=True)
        except Exception as exc:
            self._post_console_log(
                1,
                f'Failed to prepare workspace mount for docker cp browser: {exc}',
            )
            return {}

    def _docker_cp_list_container_paths(
        self,
        container_ref: str,
        path: str,
    ) -> list[dict[str, object]]:
        target = str(path or '/').strip() or '/'
        script = (
            'set -e; '
            f'target={shlex.quote(target)}; '
            'if [ -d "$target" ]; then dir="$target"; '
            'else dir=$(dirname -- "$target"); fi; '
            'printf "__DIR__\\t%s\\n" "$dir"; '
            'if [ -d "$dir" ]; then '
            'for item in "$dir"/* "$dir"/.[!.]* "$dir"/..?*; do '
            '[ -e "$item" ] || continue; '
            'if [ -d "$item" ]; then kind=d; else kind=f; fi; '
            'name=${item##*/}; '
            'printf "%s\\t%s\\t%s\\n" "$kind" "$name" "$item"; '
            'done | sort; '
            'fi'
        )
        entries: list[dict[str, object]] = []
        try:
            cp = subprocess.run(
                self._docker_cp_container_command(container_ref, script),
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                check=False,
                text=True,
                timeout=8,
            )
        except Exception as exc:
            self._post_console_log(
                1,
                f'Failed to inspect container paths in {container_ref}: {exc}',
            )
            return [{'error': f'Failed to inspect container paths: {exc}'}]
        returncode = getattr(cp, 'returncode', 0)
        if returncode != 0:
            details = (cp.stderr or cp.stdout or '').strip()
            if not details:
                details = f'docker command exited with status {returncode}'
            message = f'Unable to read container path {target}: {details}'
            self._post_console_log(1, message)
            return [{'error': message}]
        for line in (cp.stdout or '').splitlines():
            if not line.strip():
                continue
            if line.startswith('__DIR__\t'):
                directory = line.split('\t', 1)[1].strip()
                if directory and directory != '/':
                    entries.append(
                        {
                            'name': '..',
                            'path': str(Path(directory).parent),
                            'is_dir': True,
                        }
                    )
                continue
            parts = line.split('\t', 2)
            if len(parts) != 3:
                continue
            kind, name, item_path = parts
            entries.append(
                {
                    'name': name,
                    'path': item_path,
                    'is_dir': kind == 'd',
                }
            )
        return entries

    def _docker_cp_list_container_paths_async(
        self,
        container_ref: str,
        path: str,
        callback: Callable[[list[dict[str, object]]], None],
    ) -> None:
        """List container paths in a worker and update the open dialog."""
        self._async_tasks.submit(
            lambda: self._docker_cp_list_container_paths(container_ref, path),
            on_result=callback,
            on_error=lambda exc: callback([
                {'error': f'Failed to inspect container paths: {exc}'}
            ]),
        )

    @staticmethod
    def _expand_host_path(path: str) -> str:
        return os.path.expanduser(os.path.expandvars(path or ''))

    def _container_reference_for_tab(self, tab: ProcessTab) -> str | None:
        return getattr(tab, 'container_name', None)

    def _schedule_host_to_container_copy(
        self, tab: ProcessTab, attempt: int = 0, generation: int | None = None
    ):
        if attempt > 6:
            return
        if not isinstance(tab, ProcessTab):
            return
        if not getattr(tab, 'container_name', None):
            return
        if generation is None:
            generation = tab.run_generation
        if tab.run_generation != generation:
            return
        entries = self._docker_cp_entries('host_to_container')
        if not entries:
            return

        delay_ms = 500 if attempt == 0 else 1000

        def _attempt():
            if tab.run_generation != generation or not tab.container_name:
                return

            def resolved(ids: list[str]) -> None:
                if tab.run_generation != generation:
                    return
                container_ref = ids[0] if ids else None
                if not container_ref:
                    self._schedule_host_to_container_copy(
                        tab, attempt + 1, generation
                    )
                    return
                ref_key = f'{container_ref}:{tab.key}'
                if ref_key in self._synced_container_refs:
                    return
                commands = self._build_host_to_container_commands(
                    container_ref, entries, tab
                )
                self._synced_container_refs.add(ref_key)
                if not commands:
                    return
                self._append_gui_html(
                    tab.key,
                    '<i>Copying configured host files into container...</i>',
                )
                self._log_host_to_container_commands(tab.key, commands)
                self._run_command_sequence(commands, log_key=tab.key)

            self._resolve_container_ids_async(
                name=tab.container_name,
                exec_id=tab.exec_id,
                on_finished=resolved,
            )

        QTimer.singleShot(delay_ms, _attempt)

    def _log_host_to_container_commands(
        self,
        tab_key: str,
        commands: list[list[str]],
    ) -> None:
        for command in commands:
            if len(command) < 4:
                continue
            host_path = command[2]
            container_target = command[3]
            self._append_gui_html(
                tab_key,
                (
                    '<i>Copying configured path from host at '
                    f'{html.escape(host_path)} -&gt; container at '
                    f'{html.escape(container_target)}</i>'
                ),
            )

    def _build_host_to_container_commands(
        self,
        container_ref: str,
        entries: list[dict[str, str]],
        tab: ProcessTab,
    ) -> list[list[str]]:
        commands: list[list[str]] = []
        for entry in entries:
            host_path = self._expand_host_path(entry.get('host', ''))
            container_path = entry.get('container', '')
            if not host_path or not container_path:
                continue
            if not os.path.exists(host_path):
                self._append_gui_html(
                    tab.key,
                    f'<i>docker cp skipped (missing host path): {html.escape(host_path)}</i>',
                )
                continue
            commands.append(['docker', 'cp', host_path, f'{container_ref}:{container_path}'])
        return commands

    def _build_container_to_host_commands(
        self,
        container_ref: str,
        entries: list[dict[str, str]],
        tab_key: str,
    ) -> list[list[str]]:
        commands: list[list[str]] = []
        for entry in entries:
            host_path_raw = entry.get('host', '')
            container_path = entry.get('container', '')
            host_path = self._expand_host_path(host_path_raw)
            if not host_path or not container_path:
                continue
            target = Path(host_path)
            try:
                if host_path.endswith(os.sep):
                    target.mkdir(parents=True, exist_ok=True)
                else:
                    target.parent.mkdir(parents=True, exist_ok=True)
            except Exception as exc:
                self._append_gui_html(
                    tab_key,
                    f'<i>Failed to prepare host path {html.escape(host_path)}: {html.escape(str(exc))}</i>',
                )
                continue
            commands.append(['docker', 'cp', f'{container_ref}:{container_path}', host_path])
        return commands

    def _current_world(self) -> str:
        world = (self._selected_world or '').strip()
        if not world:
            world = self._default_world
        return world or 'moelk_tables'

    def _reload_images(self):
        self._load_available_images(show_feedback=True)

    def _discover_filtered_image_records(
        self,
        blacklist_patterns: list[str] | None = None,
        discovery_filters: list[str] | None = None,
    ) -> tuple[list[dict[str, str]], str | None]:
        images_cfg = self._images_cfg
        raw_filters = (
            self._image_discovery_filters()
            if discovery_filters is None
            else discovery_filters
        )
        filters = [f.lower() for f in raw_filters if f]
        include_none = bool(images_cfg.get('include_none_tag', False))
        active_blacklist = (
            self._image_blacklist_patterns()
            if blacklist_patterns is None
            else blacklist_patterns
        )
        records: list[dict[str, str]] = []
        error_message: str | None = None

        try:
            run_kwargs = {'stdout': subprocess.PIPE, 'stderr': subprocess.PIPE, 'text': True, 'check': False}
            run_kwargs = self._prepare_run_env(run_kwargs)
            cp = subprocess.run(['docker', 'images', '--format', '{{json .}}'], **run_kwargs)
        except Exception as exc:
            error_message = f'Failed to list docker images: {exc}'
            return [], error_message

        if cp.returncode not in (0, None):
            stderr = (cp.stderr or '').strip() if isinstance(cp.stderr, str) else ''
            error_message = f'docker images returned {cp.returncode}' + (
                f': {stderr.splitlines()[-1]}' if stderr else ''
            )

        output_lines = (cp.stdout or '').splitlines() if isinstance(cp.stdout, str) else []
        for line in output_lines:
            line = line.strip()
            if not line:
                continue
            try:
                entry = json.loads(line)
            except json.JSONDecodeError:
                continue
            if not isinstance(entry, dict):
                continue
            repo = str(entry.get('Repository', '') or '')
            tag = str(entry.get('Tag', '') or '')
            if not include_none and ('<none>' in (repo.strip(), tag.strip())):
                continue
            ref = f'{repo}:{tag}' if tag else repo
            if not ref:
                continue
            if self._image_ref_blacklisted(ref, active_blacklist):
                continue
            if filters and not any(f in ref.lower() for f in filters):
                continue
            normalized_entry = {key: ('' if value is None else str(value)) for key, value in entry.items()}
            normalized_entry['ref'] = ref
            identifier = normalized_entry.get('ID') or normalized_entry.get('Id') or ref
            normalized_entry['identifier'] = identifier
            records.append(normalized_entry)

        return records, error_message

    def _manage_images_detail_level(self) -> str:
        value = str(self._images_cfg.get('manage_dialog_detail', 'simple') or '').strip().lower()
        if value in {'simple', 'medium', 'full'}:
            return value
        return 'simple'

    def _preferred_available_image(self, choices: list[str]) -> str:
        """Choose an installed image without changing the saved default."""
        remembered_image = str(
            getattr(self, '_remembered_image', '') or ''
        ).strip()
        if remembered_image in choices:
            return remembered_image
        active_workspace = self._workspace_registry.active_workspace()
        workspace_image = (
            str(active_workspace.image or '').strip()
            if active_workspace is not None
            else ''
        )
        if workspace_image in choices:
            return workspace_image
        workspace_name = self._workspace_registry.active
        for image in choices:
            if (
                self._image_supports_host_workspaces(image)
                and self._image_compatible_with_workspace(
                    image,
                    workspace_name,
                ) is True
            ):
                return image
        if self._selected_image in choices:
            return self._selected_image
        return choices[0] if choices else ''

    def _load_available_images(self, show_feedback: bool = False):
        """Refresh Docker images in a worker and apply them on the GUI thread."""
        if getattr(self, '_image_load_pending', False):
            return
        self._image_load_pending = True
        self.image_combo.setEnabled(False)
        self._async_tasks.submit(
            self._discover_filtered_image_records,
            on_result=lambda result: self._apply_available_images(
                result[0], result[1], show_feedback=show_feedback
            ),
            on_error=lambda exc: self._apply_available_images(
                [], f'Failed to list docker images: {exc}',
                show_feedback=show_feedback,
            ),
        )

    def _apply_available_images(
        self,
        records: list[dict[str, str]],
        error_message: str | None,
        *,
        show_feedback: bool = False,
    ) -> None:
        self._image_load_pending = False
        images_cfg = self._images_cfg
        if error_message:
            self._console_log(1, error_message)

        choices = [record.get('ref', '') for record in records if record.get('ref')]
        choices = [choice for choice in dict.fromkeys(choice for choice in choices if choice)]

        if not choices:
            self._selected_image = ''
            self._image_choices = []
            self.image_combo.blockSignals(True)
            self.image_combo.clear()
            self.image_combo.addItem(
                'Image discovery failed'
                if error_message else
                'No images found'
            )
            self.image_combo.setEnabled(False)
            self.image_combo.blockSignals(False)
            self.image_combo.setToolTip(
                error_message or 'No image selected'
            )
            if error_message and show_feedback:
                popups.warning(
                    self,
                    'Images',
                    error_message,
                )
                return
            if error_message and self._setup_wizard_completed():
                # Docker failed on a machine the wizard already set up
                # (daemon down, socket permissions): not a first run, so
                # the error stays in the log and the image box.
                return
            if self._should_auto_show_setup_wizard():
                self._console_log(
                    1,
                    'Docker is not usable yet and the setup wizard has not '
                    'completed on this machine; opening it to finish the '
                    'host setup'
                    if error_message else
                    'no matching Docker images found; opening setup wizard'
                )
                self._schedule_first_run_setup_wizard()
                return
            if error_message:
                return
            self._inform_no_images_and_exit()
            return

        default_image = str(images_cfg.get('default', '') or '').strip()
        default_available = default_image in choices
        if default_available:
            ordered_choices = [default_image] + [choice for choice in choices if choice != default_image]
        else:
            ordered_choices = list(choices)

        self._selected_image = self._preferred_available_image(
            ordered_choices
        )

        self._image_choices = ordered_choices

        self.image_combo.blockSignals(True)
        self.image_combo.clear()
        for index, choice in enumerate(ordered_choices):
            self.image_combo.addItem(self._image_choice_label(choice), choice)
            self._decorate_image_combo_item(index, choice)
        index = ordered_choices.index(self._selected_image)
        self.image_combo.setCurrentIndex(index)
        self.image_combo.setEnabled(True)
        self.image_combo.blockSignals(False)
        self.image_combo.setToolTip(
            self._image_choice_tooltip(self._selected_image)
            if self._selected_image
            else 'No image selected'
        )

        if show_feedback and error_message:
            popups.warning(self, 'Images', error_message)

        if show_feedback:
            self._console_log(2, f'Available images: {", ".join(ordered_choices)}')

        self._populate_workspace_combo()
        self._apply_env_to_all_tabs()

    def _apply_env_to_all_tabs(self):
        for tab in self.tasks.values():
            tab.refresh_environment()

    def _inform_no_images_and_exit(self):
        filters = self._images_cfg.get('discovery_filters', [])
        filters_desc = ', '.join(str(item) for item in filters) if filters else '(no filters)'
        config_path = str(USER_CONFIG_FILE)
        message = (
            'No docker images matched the configured discovery filters.\n\n'
            f'Filters: {filters_desc}\n'
            f'Create or update the "images.discovery_filters" setting in '
            f'{config_path} '
            'to change which images are considered.\n\n'
            'The application will now exit.'
        )
        self._console_log(1, message)
        popups.critical(self, 'Images', message)
        app = QApplication.instance()
        if app is not None:
            QTimer.singleShot(0, app.quit)

    def _select_image(
        self,
        image_ref: str,
        *,
        log_selection: bool = True,
    ) -> bool:
        if image_ref not in self._image_choices:
            return False
        changed = image_ref != self._selected_image
        self._selected_image = image_ref
        self._remembered_image = image_ref
        self.image_combo.blockSignals(True)
        self.image_combo.setCurrentIndex(self._image_choices.index(image_ref))
        self.image_combo.blockSignals(False)
        self.image_combo.setToolTip(self._image_choice_tooltip(image_ref))
        if changed and log_selection:
            self._console_log(2, f'Selected image: {image_ref}')
        self._apply_env_to_all_tabs()
        self._populate_workspace_combo()
        return True

    def _on_image_changed(self, index: int):
        if not self._image_choices:
            return
        if index < 0 or index >= len(self._image_choices):
            return
        new_image = self._image_choices[index]
        self._select_image(new_image)

    def _on_world_changed(self, index: int):
        if index < 0:
            return
        new_world = self.world_combo.itemText(index).strip()
        if not new_world:
            return
        if new_world == self._selected_world:
            return
        self._selected_world = new_world
        self._console_log(2, f'Selected world: {new_world}')
        self._apply_env_to_all_tabs()

    def _cleanup_script_available(self) -> bool:
        return Path(SCRIPT_CLEAN).is_file() and os.access(SCRIPT_CLEAN, os.X_OK)

    def _is_docker_command(self, args_or_str) -> bool:
        if isinstance(args_or_str, str):
            tokens = args_or_str.strip().split()
            return bool(tokens) and tokens[0] == 'docker'
        return bool(args_or_str) and args_or_str[0] == 'docker'

    def _console_log(self, level: int, message: str):
        if self._verbosity >= level:
            print(message, flush=True)

    @staticmethod
    def _decode_output(data) -> str:
        if data is None:
            return ''
        if isinstance(data, bytes):
            return data.decode(errors='replace')
        return str(data)

    # ---------- log files on disk ----------

    def _init_log_files(self) -> None:
        """Open this session's log directory (``log.disk`` settings)."""
        disk_cfg = (CONFIG.get('log') or {}).get('disk') or {}
        if not disk_cfg.get('enabled', True):
            return
        try:
            manager = LogFileManager(
                default_log_dir(),
                keep_sessions=int(disk_cfg.get('keep_sessions', 20)),
                flush_interval_s=float(disk_cfg.get('flush_interval_s', 1.0)),
                on_error=self._on_log_file_error,
            )
            manager.root.mkdir(parents=True, exist_ok=True)
            manager.prune()
        except Exception as exc:  # noqa: BLE001 - logging must never block startup
            self._log_files_error = f'log files disabled: {exc}'
            self._console_log(1, self._log_files_error)
            return
        self._log_files = manager
        self._log_files_timer = QTimer(self)
        self._log_files_timer.setInterval(
            max(100, int(float(disk_cfg.get('flush_interval_s', 1.0)) * 1000))
        )
        self._log_files_timer.timeout.connect(manager.flush_all)
        self._log_files_timer.start()

    def _on_log_file_error(self, message: str) -> None:
        if message == self._log_files_error:
            return
        self._log_files_error = message
        self._console_log(1, message)
        if 'log' in self.tasks:
            self._log_event(message)

    def _log_log_files_location(self) -> None:
        if self._log_files is None:
            if self._log_files_error:
                self._log_event(self._log_files_error)
            return
        self._log_info(
            f'logs are written to {self._log_files.root} '
            f'(GUI log {self._log_files.gui_log_path.name}, process tabs under '
            f'{self._log_files.session}/; newest {self._log_files.keep_sessions} '
            'sessions are kept)'
        )

    def _close_log_files(self) -> None:
        if self._log_files_timer is not None:
            self._log_files_timer.stop()
        if self._log_files is not None:
            self._log_files.close_all()

    def _append_log_html(self, html_text: str):
        if 'log' not in self.tasks:
            return
        tab = self._prepare_tab_for_origin('log', 'gui')
        tab.append_line_html(html_text)

    def _append_command_output(self, key: str, text, *, is_html: bool = False):
        if text is None:
            return
        if isinstance(text, bytes):
            text = text.decode(errors='replace')
        if not text:
            return
        lines = text.splitlines()
        if not lines:
            return
        for line in lines:
            if not line:
                self._append_html(key, '&nbsp;')
                continue
            if is_html:
                self._append_html(key, line)
            elif '\x1b[' in line:
                self._append_html(key, ansi_to_html(line))
            else:
                self._append_html(key, html.escape(line))

    def _log_cmd(self, args_or_str):
        ts = datetime.now().strftime('%H:%M:%S')

        if isinstance(args_or_str, str):
            fmt = args_or_str.strip()
        else:
            fmt = self._fmt_args(args_or_str)
        is_docker = self._is_docker_command(args_or_str)
        line = f'[{ts}] $ {fmt}'
        self._append_gui_html('log', html.escape(line), color=self._command_log_color)
        self._console_log(3, line)

    def _log_event(self, details: str):
        ts = datetime.now().strftime('%H:%M:%S')
        line = f'[{ts}] event: {details}'
        self._append_log_html(f'<span style="color:#ffa94d">{html.escape(line)}</span>')
        self._console_log(3, line)

    def _log_info(self, details: str):
        ts = datetime.now().strftime('%H:%M:%S')
        line = f'[{ts}] [INFO] {details}'
        self._append_log_html(f'<span style="color:#50fa7b">{html.escape(line)}</span>')
        self._console_log(2, line)

    def _log_button_click(self, button: QPushButton | None, fallback: str | None = None):
        label = button.text().strip() if button else ''
        if not label:
            label = fallback or 'button'
        self._log_event(f'user clicked {label}')

    def _on_sim_toggle_clicked(self):
        button = self._get_button_widget('sim')
        self._log_button_click(button, 'Sim Toggle')
        if not self._guard_toggle_action('sim', button):
            return
        self.toggle_sim()

    def _on_refresh_clicked(self):
        self._log_button_click(None, 'Update Status')
        self._log_info('refreshing sim status view')
        self.update_sim_status_from_poll(force=True)

    def _on_window_layout_clicked(self):
        self._log_button_click(self.window_layout_button, 'Window Layout')
        dialog = self._ensure_window_layout_dialog()
        dialog.show()
        self.bring_window_to_front(dialog)
        self.keep_window_above(dialog)

    def _compute_window_layout_delay_ms(self) -> int:
        raw = self._window_layout_cfg.get('apply_delay_ms', 'auto')
        if isinstance(raw, str):
            value = raw.strip().lower()
            if value in {'', 'auto'}:
                return self._window_layout_delay_from_timeline()
            try:
                return max(0, int(raw))
            except (TypeError, ValueError):
                return 0
        try:
            return max(0, int(raw))
        except (TypeError, ValueError):
            return 0

    def _window_layout_delay_from_timeline(self) -> int:
        try:
            if self._launch_plan.get('mode') == 'advanced':
                schedule = dependency_launch_schedule(
                    self._launch_plan.get('processes', [])
                )
                max_ready = max(
                    (ready_at for _, ready_at, _ in schedule.values()),
                    default=0.0,
                )
                return int(max_ready * 1000) + 1000
            timeline = self._launch_plan.get('timeline', []) if isinstance(self._launch_plan, dict) else []
            max_at = 0.0
            for entry in timeline:
                try:
                    max_at = max(max_at, float(entry.get('at_seconds', 0) or 0))
                except Exception:
                    continue
            return int(max_at * 1000) + 1000
        except Exception:
            return 0

    def _workspace_window_layout_path(self) -> Path:
        workspace_name = str(self._workspace_registry.active or '').strip()
        workspace_slug = self._normalize_workspace_name(
            workspace_name or 'docker_image_default'
        )
        template = str(self._window_layout_path_template or WINDOW_LAYOUT_FILE)
        if '{workspace' in template:
            formatted = template.format(
                workspace=workspace_slug,
                workspace_slug=workspace_slug,
            )
            return self._resolve_window_layout_path(formatted)

        base_path = self._resolve_window_layout_path(template)
        if base_path.suffix:
            return base_path.with_suffix('') / f'{workspace_slug}{base_path.suffix}'
        return base_path / f'{workspace_slug}.yaml'

    def _resolve_window_layout_path(self, value: str) -> Path:
        layout_path = Path(value).expanduser()
        if not layout_path.is_absolute():
            layout_path = PROJECT_ROOT / layout_path
        return layout_path

    def _reload_window_layout_for_workspace(self) -> None:
        self._window_layout_path = self._workspace_window_layout_path()
        self._window_layout_manager.state_file = self._window_layout_path
        self._window_layout_manager.load_layout()
        if self._window_layout_dialog is not None:
            self._window_layout_dialog.deleteLater()
            self._window_layout_dialog = None

    # Native Wayland blocks client-side activation and stacking requests. The
    # compositor extension handles those operations after the window appears.
    _WINDOW_ACTION_RETRY_MS = (0, 150, 400, 1000, 2500)

    def _uses_wayland(self) -> bool:
        """Return the cached session flag, with a fallback for test harnesses."""
        return self.__dict__.get(
            '_is_wayland_session',
            desktop_session_type() == 'wayland',
        )

    def _schedule_wayland_window_action(
        self,
        widget: QWidget,
        action_name: str,
        success_message: str,
        failure_message: str = '',
    ) -> None:
        """Run a compositor window action once a Wayland window is mapped."""
        manager = getattr(self, '_window_layout_manager', None)
        backend = getattr(manager, 'backend', None)
        action = getattr(backend, action_name, None)
        if backend is None or not backend.available or not callable(action):
            return
        title = widget.windowTitle()
        attempts = list(self._WINDOW_ACTION_RETRY_MS)

        def attempt():
            try:
                if not widget.isVisible():
                    return
            except RuntimeError:
                return
            def operate() -> bool:
                win = find_own_window(backend, title)
                return bool(win is not None and action(win.wid))

            def completed(success: bool) -> None:
                if success:
                    self._console_log(3, success_message.format(title=title))
                elif attempts:
                    QTimer.singleShot(attempts.pop(0), attempt)
                elif failure_message:
                    self._console_log(2, failure_message.format(title=title))

            self._async_tasks.submit(operate, on_result=completed)

        QTimer.singleShot(attempts.pop(0), attempt)

    def bring_window_to_front(self, widget: QWidget) -> None:
        """Bring a window forward without unsupported Qt calls on Wayland."""
        if self._uses_wayland():
            self._schedule_wayland_window_action(
                widget,
                'activate',
                'activated window {title!r} through the Wayland backend',
            )
            return
        widget.raise_()
        widget.activateWindow()

    def keep_window_above(self, widget: QWidget) -> None:
        """Pin ``widget`` above other windows on Wayland sessions.

        On X11 the ``WindowStaysOnTopHint`` flag already works. On Wayland the
        window is created asynchronously, so the lookup by title and pid is
        retried a few times through the GNOME Shell extension backend.
        """
        if not self._uses_wayland():
            return
        self._schedule_wayland_window_action(
            widget,
            'set_above',
            'pinned window {title!r} above others',
            'could not keep window {title!r} on top via the window backend',
        )

    def _ensure_window_layout_dialog(self) -> QDialog:
        if self._window_layout_dialog is not None:
            return self._window_layout_dialog
        dialog = QDialog(None)  # top-level so minimizing the main GUI leaves it visible
        dialog.setWindowTitle('Window Layout Helper')
        dialog.setWindowFlag(Qt.WindowStaysOnTopHint, True)
        dialog.setWindowModality(Qt.NonModal)
        layout = QVBoxLayout(dialog)
        manager = getattr(self, '_window_layout_manager', None)
        backend_name = manager.backend_name if manager is not None else 'the window tools'
        label = QLabel(f'Capture and reuse window positions with {backend_name}.')
        label.setWordWrap(True)
        layout.addWidget(label)
        path_label = QLabel(str(self._window_layout_path))
        path_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(path_label)
        save_button = QPushButton('Save Window State')
        save_button.clicked.connect(self._on_save_window_state_clicked)
        layout.addWidget(save_button)
        dialog.setLayout(layout)
        dialog.setMinimumWidth(280)
        self._window_layout_dialog = dialog
        return dialog

    def _on_save_window_state_clicked(self):
        exclude_titles = {self.windowTitle()}
        if self._window_layout_dialog:
            exclude_titles.add(self._window_layout_dialog.windowTitle())
        def completed(success: bool) -> None:
            if success:
                self._append_gui_html(
                    'log',
                    f'<i>Window layout saved to {html.escape(str(self._window_layout_path))}</i>',
                )
                if self._window_layout_dialog:
                    self._window_layout_dialog.close()
                return
            popups.warning(
                self,
                'Window Layout',
                'Unable to capture window state. Ensure the window tools are '
                'installed (wmctrl/xprop on X11, the bundled GNOME Shell '
                'extension on Wayland) and windows are visible.',
            )

        self._async_tasks.submit(
            lambda: self._window_layout_manager.capture_and_save(
                exclude_titles=exclude_titles
            ),
            on_result=completed,
        )

    def _on_stop_custom_clicked(self):
        self._log_button_click(self.stop_custom_button, 'Stop Command')
        self._log_info('stopping custom command tab')
        self.stop_custom_process()

    def _on_tables_toggle_clicked(self):
        button = self._get_button_widget('tables')
        self._log_button_click(button, 'Tables Demo')
        if not self._guard_toggle_action('tables', button):
            return
        self.toggle_tables_demo()

    def _on_rviz_toggle_clicked(self):
        button = self._get_button_widget('rviz')
        self._log_button_click(button, 'RViz')
        if not self._guard_toggle_action('rviz', button):
            return
        self.toggle_rviz()

    def _on_rqt_toggle_clicked(self):
        button = self._get_button_widget('rqt')
        self._log_button_click(button, 'RQt Tables Demo')
        if not self._guard_toggle_action('rqt', button):
            return
        self.toggle_rqt_tables_demo()

    def _on_terminal_toggle_clicked(self):
        self._log_button_click(self.terminal_button, 'Terminal')
        if not self._guard_toggle_action('terminal', self.terminal_button):
            return
        if not self._guard_rule_start('terminal'):
            return
        self.toggle_terminal()

    def _on_roscore_toggle_clicked(self):
        self._log_button_click(self.roscore_button, 'Roscore')
        if not self._guard_toggle_action('roscore', self.roscore_button):
            return
        if not self._guard_rule_start('roscore'):
            return
        self.toggle_roscore()

    def _on_auto_launch_toggle_clicked(self):
        self._log_button_click(self.auto_launch_button, self._auto_launch_label())
        if not self._guard_toggle_action('auto_launch', self.auto_launch_button):
            return
        if not self._auto_launch_running:
            reason = self._auto_launch_start_refusal()
            if reason:
                self._log_info(f'auto launch: not started: {reason}')
                popups.information(self, 'Please Wait', reason)
                return
        self._toggle_auto_launch_stack()

    def _stopping_process_keys(self) -> list[str]:
        """Keys of the processes that are still shutting down.

        Covers every toolbar button whose yellow state means stopping (not
        starting), custom tabs with a pending stop, and the roscore and sim
        shutdown flags.
        """
        keys: list[str] = []
        for key, state in getattr(self, '_toggle_states', {}).items():
            if key == 'auto_launch' or state != 'yellow':
                continue
            button = self._get_button_widget(key)
            text = button.text().strip().lower() if button else ''
            if text.startswith(STOPPING_TEXT_PREFIXES):
                keys.append(key)
        keys.extend(sorted(getattr(self, '_stopping_tab_keys', set())))
        if getattr(self, '_roscore_stopping', False):
            keys.append('roscore')
        if getattr(self, '_killing', False):
            keys.append('sim')
        return list(dict.fromkeys(keys))

    def _auto_launch_start_refusal(self) -> str | None:
        """Why Auto Launch must not start now, or None when it may.

        A process that is still dying would look running to the launch
        schedule, be treated as ready and then never be started.
        """
        keys = self._stopping_process_keys()
        if not keys:
            return None
        labels = dict(self._auto_launch_wizard_buttons())
        labels.setdefault('sim', 'Simulation')
        names = ', '.join(labels.get(key, key) for key in keys)
        return (
            f'Still shutting down: {names}. Wait until it has stopped, '
            'then start Auto Launch again.'
        )

    def _on_refresh_scripts_clicked(self):
        self._log_button_click(self.refresh_scripts_button, 'Refresh Scripts')
        count = self._refresh_script_options()
        self._log_info(f'Refreshed scripts list ({count} available)')

    def _on_run_script_clicked(self):
        self._log_button_click(self.run_script_button, 'Run Script')
        if not self._guard_toggle_action('script', self.run_script_button):
            return
        self.toggle_script_execution()

    def _select_custom_tab_key(self) -> str:
        if self.reuse_checkbox.isChecked():
            cur_key = self._current_tab_key()
            if cur_key and cur_key.startswith('custom') and not self.tasks[cur_key].is_running():
                self._ensure_close_for_key(cur_key)
                return cur_key
            for k, t in self.tasks.items():
                if k.startswith('custom') and not t.is_running():
                    self._ensure_close_for_key(k)
                    return k
        return self._new_custom_tab_key(always_new=True)

    def toggle_script_execution(self):
        if not self._script_choices:
            popups.information(self, 'Scripts', 'No scripts available. Click Refresh Scripts to update the list.')
            return
        script = self.script_combo.currentText().strip()
        if not script or script not in self._script_choices:
            popups.information(self, 'Scripts', 'Selected script is not available.')
            return

        active_key = self._script_active_tab_key
        if active_key and active_key in self.tasks and self.tasks[active_key].is_running():
            self.set_script_visual('yellow', 'Stopping Script...', False)
            self._stop_script_tab()
            return

        if not self._confirm_workspace_mismatch_warning(f'Script "{script}"'):
            return
        self.set_script_visual('yellow', 'Starting Script...', False)

        def _run_script():
            nonlocal script
            self._log_info(f'running script: {script}')

            key_target = self._select_custom_tab_key()
            tab = self.tasks[key_target]
            exec_id = uuid.uuid4().hex
            tab.exec_id = exec_id
            tab.container_name = f'mpcmd-{exec_id[:10]}'
            inner = f"python3 {CONTAINER_SCRIPTS_DIR}/{self._sh_quote(script)}"
            args = [
                'compose', 'run', '--rm', '--name', tab.container_name,
                '--label', f'mobipick.exec={exec_id}', '--label', f'mobipick.tab={key_target}',
                *self._compose_env_args(container_name=tab.container_name),
                self._ros_tool_service(),
                'bash',
                '-lc',
                self._wrap_line_buffered(inner),
            ]
            def start() -> None:
                tab.start_program('docker', args)
                self._schedule_host_to_container_copy(tab)
                self._script_active_tab_key = key_target
                self.set_script_visual('green', 'Stop Script', True)
                self._focus_tab(key_target)
                self._update_stop_custom_enabled()

            self._claim_xhost(
                tab,
                key_target,
                log_key=tab.key,
                on_finished=start,
            )

        self._ensure_roscore_ready(_run_script)

    def _stop_script_tab(self):
        key = self._script_active_tab_key
        if not key or key not in self.tasks:
            self._script_active_tab_key = None
            self.set_script_visual('red', 'Run Script', bool(self._script_choices))
            self._update_stop_custom_enabled()
            return
        tab = self.tasks[key]
        if not tab.is_running():
            self._script_active_tab_key = None
            self.set_script_visual('red', 'Run Script', bool(self._script_choices))
            self._update_stop_custom_enabled()
            return
        self._stop_custom_tab(
            tab,
            on_stopped=self._finalize_script_stop,
        )

    def _finalize_script_stop(self):
        self._script_active_tab_key = None
        self.set_script_visual('red', 'Run Script', bool(self._script_choices))

    def _ensure_scripts_dir(self):
        try:
            self._scripts_dir.mkdir(parents=True, exist_ok=True)
        except Exception as exc:
            self._console_log(1, f'Failed to ensure scripts directory {self._scripts_dir}: {exc}')

    def _update_stop_custom_enabled(self):
        if not hasattr(self, 'stop_custom_button'):
            return
        running_custom = any(
            tab.is_running() for key, tab in self.tasks.items() if key.startswith('custom')
        )
        self.stop_custom_button.setEnabled(running_custom)

    # ---------- Recording ----------

    def _resolve_recording_output_root(self) -> Path:
        raw = str(self._recording_cfg.get('output_dir') or '')
        path = Path(raw).expanduser()
        if not path.is_absolute():
            path = PROJECT_ROOT / path
        return path

    def _update_recording_location_tooltip(self) -> None:
        text = (
            'Auto Launch recordings are saved under:\n'
            f'{self._recording_output_root}\n\n'
            'A timestamped folder is created for each recording with the '
            'screen video and saved logs. Recording starts after Auto Launch '
            'finishes its timeline and window layout delay. It stops when '
            'Record Auto Launch is unchecked, Stop Recording '
            'is pressed in the optional pop-out window, Auto Launch is stopped, '
            'Roscore stops, or the GUI exits.'
        )
        if getattr(self, 'record_checkbox', None):
            self.record_checkbox.setToolTip(text)
        if getattr(self, 'recording_options_button', None):
            self.recording_options_button.setToolTip(
                text + '\n\nClick to choose a different recording folder.'
            )
        if getattr(self, 'recording_indicator', None):
            self.recording_indicator.setToolTip(
                'Red flashing means Auto Launch recording is actively running. '
                'REC armed means recording is waiting for you to press Auto Launch.'
            )

    def _on_recording_popup_toggled(self, checked: bool) -> None:
        self._recording_show_control_window = checked
        self._recording_cfg['show_control_window'] = checked
        try:
            save_user_config_update({
                'recording': {'show_control_window': checked},
            })
        except Exception as exc:
            self._append_gui_html(
                'log',
                '<i>Failed to save recording control window preference: '
                f'{html.escape(str(exc))}</i>',
            )
        if checked and self._recording_session:
            video_path = self._recording_session.get('video_path')
            if video_path:
                self._show_recording_window(Path(video_path))
        elif not checked and self._recording_window:
            self._recording_window.hide()

    def _open_recording_options(self) -> None:
        dialog = QDialog(None)   # top-level: moves independently
        dialog.setWindowTitle('Recording Options')
        layout = QVBoxLayout(dialog)

        summary = QLabel(
            'Recording captures the Auto Launch run: screen video plus saved '
            'GUI logs. It starts after you press Auto Launch and the launch '
            'timeline/window-layout delay finishes.'
        )
        summary.setWordWrap(True)
        layout.addWidget(summary)

        form = QFormLayout()
        path_row = QHBoxLayout()
        path_edit = QLineEdit(str(self._recording_output_root))
        path_row.addWidget(path_edit)
        browse = QPushButton('Browse')
        path_row.addWidget(browse)
        form.addRow('Save under:', path_row)

        remember = QCheckBox('Remember this folder')
        remember.setChecked(self._recording_remember_output_dir)
        form.addRow('', remember)

        resolution = QComboBox()
        resolution.setInsertPolicy(QComboBox.NoInsert)
        resolution.addItems(self._recording_resolutions)
        current = self._current_recording_resolution()
        index = resolution.findText(current)
        if index >= 0:
            resolution.setCurrentIndex(index)
        form.addRow('Screen resolution:', resolution)

        stop_window = QCheckBox('Show always-on-top Stop Recording window')
        stop_window.setChecked(self._recording_show_control_window)
        form.addRow('', stop_window)
        layout.addLayout(form)

        buttons = QDialogButtonBox(
            QDialogButtonBox.Save | QDialogButtonBox.Cancel
        )
        layout.addWidget(buttons)

        def _browse() -> None:
            selected = QFileDialog.getExistingDirectory(
                None,   # top-level: moves independently
                'Choose recording folder',
                path_edit.text().strip() or str(self._recording_output_root),
            )
            if selected:
                path_edit.setText(selected)

        def _save() -> None:
            raw = path_edit.text().strip()
            if not raw:
                popups.warning(
                    dialog,
                    'Recording Options',
                    'Choose a folder for recordings.',
                )
                return
            output_dir = Path(raw).expanduser()
            if not output_dir.is_absolute():
                output_dir = PROJECT_ROOT / output_dir
            selected_resolution = self._normalize_resolution_string(
                resolution.currentText()
            ) or self._select_default_resolution()
            self._recording_output_root = output_dir
            self._recording_counter = self._load_recording_counter()
            self._recording_remember_output_dir = remember.isChecked()
            self._recording_show_control_window = stop_window.isChecked()
            self._recording_cfg['output_dir'] = str(output_dir)
            self._recording_cfg['remember_output_dir'] = (
                self._recording_remember_output_dir
            )
            self._recording_cfg['show_control_window'] = (
                self._recording_show_control_window
            )
            self._recording_cfg['resolution'] = selected_resolution
            combo_index = self.record_resolution_combo.findText(
                selected_resolution
            )
            if combo_index >= 0:
                self.record_resolution_combo.setCurrentIndex(combo_index)
            try:
                save_user_config_update({
                    'recording': {
                        'output_dir': str(output_dir),
                        'remember_output_dir': (
                            self._recording_remember_output_dir
                        ),
                        'show_control_window': (
                            self._recording_show_control_window
                        ),
                        'resolution': selected_resolution,
                    },
                })
            except Exception as exc:
                self._append_gui_html(
                    'log',
                    '<i>Failed to save recording options: '
                    f'{html.escape(str(exc))}</i>',
                )
            self._update_recording_location_tooltip()
            self._log_info(f'recording options saved; output folder: {output_dir}')
            if self._recording_window and not self._recording_show_control_window:
                self._recording_window.hide()
            if self._recording_show_control_window and self._recording_session:
                video_path = self._recording_session.get('video_path')
                if video_path:
                    self._show_recording_window(Path(video_path))
            dialog.accept()

        browse.clicked.connect(_browse)
        buttons.accepted.connect(_save)
        buttons.rejected.connect(dialog.reject)
        dialog.exec_()

    def _set_recording_indicator(self, state: str) -> None:
        if not getattr(self, 'recording_indicator', None):
            return
        if state != 'active':
            self._stop_recording_indicator_flash()
        if state == 'active':
            self.recording_indicator.setText('● REC')
            self.recording_indicator.setToolTip(
                'Auto Launch recording is running. Uncheck Record Auto Launch, stop '
                'Auto Launch, or use the stop window to end it.'
            )
            self._set_auto_launch_recording_hint('active')
            self._start_recording_indicator_flash()
        elif state == 'paused':
            self.recording_indicator.setText('● REC paused')
            self.recording_indicator.setToolTip(
                'Recording is paused: nothing is captured until it is resumed '
                '(Recording Control window or the remote API).'
            )
            self._set_auto_launch_recording_hint('active')
            self.recording_indicator.setStyleSheet(
                'QLabel { color: #6c3b00; background: #fff3cd; '
                'border: 1px solid #f0c36d; border-radius: 4px; '
                'padding: 2px 6px; font-weight: bold; }'
            )
        elif state == 'armed':
            self.recording_indicator.setText('REC armed: press Auto Launch')
            self.recording_indicator.setToolTip(
                'Recording is armed but has not started. Press Auto Launch '
                'to trigger the launch timeline; recording starts after that '
                'timeline and the window-layout delay finish.'
            )
            self._set_auto_launch_recording_hint('armed')
            self.recording_indicator.setStyleSheet(
                'QLabel { color: #6c3b00; background: #fff3cd; '
                'border: 1px solid #f0c36d; border-radius: 4px; '
                'padding: 2px 6px; font-weight: bold; }'
            )
        else:
            self.recording_indicator.setText('REC off')
            self.recording_indicator.setToolTip(
                'Check Record Auto Launch to arm a recording for the next Auto Launch.'
            )
            self._set_auto_launch_recording_hint('off')
            self.recording_indicator.setStyleSheet(
                'QLabel { color: #666666; background: transparent; '
                'border: 1px solid transparent; padding: 2px 6px; }'
            )

    def _set_auto_launch_recording_hint(self, state: str) -> None:
        if not getattr(self, 'auto_launch_button', None):
            return
        base = getattr(self, '_auto_launch_base_tooltip', '') or ''
        if state == 'armed':
            hint = (
                'Recording is armed: click Auto Launch to trigger recording. '
                'Capture starts after the launch timeline and window-layout delay.'
            )
        elif state == 'active':
            hint = 'Recording is active: click Auto Launch to stop the launch stack and recording.'
        else:
            hint = ''
        tooltip = '\n\n'.join(part for part in (base, hint) if part)
        self.auto_launch_button.setToolTip(tooltip)

    def _start_recording_indicator_flash(self) -> None:
        if self._recording_indicator_timer is None:
            timer = QTimer(self)
            timer.timeout.connect(self._flash_recording_indicator)
            self._recording_indicator_timer = timer
        self._recording_indicator_on = True
        self._flash_recording_indicator()
        if not self._recording_indicator_timer.isActive():
            self._recording_indicator_timer.start(500)

    def _stop_recording_indicator_flash(self) -> None:
        timer = self._recording_indicator_timer
        if timer is not None and timer.isActive():
            timer.stop()
        self._recording_indicator_on = False

    def _flash_recording_indicator(self) -> None:
        if not getattr(self, 'recording_indicator', None):
            return
        if self._recording_indicator_on:
            self.recording_indicator.setStyleSheet(
                'QLabel { color: white; background: #d00000; '
                'border: 1px solid #7a0000; border-radius: 4px; '
                'padding: 2px 6px; font-weight: bold; }'
            )
        else:
            self.recording_indicator.setStyleSheet(
                'QLabel { color: #d00000; background: #ffe1e1; '
                'border: 1px solid #d00000; border-radius: 4px; '
                'padding: 2px 6px; font-weight: bold; }'
            )
        self._recording_indicator_on = not self._recording_indicator_on

    def _on_record_checkbox_toggled(self, checked: bool) -> None:
        if not checked:
            self._cancel_recording_schedule()
            if self._recording_is_active():
                self._stop_screen_recording(
                    save_logs=True,
                    reason='Record Auto Launch unchecked; stopping recording',
                )
            else:
                self._set_recording_indicator('off')
                self._log_info('Auto Launch recording disabled')
            return
        if self._recording_remember_output_dir:
            self._set_recording_indicator('armed')
            self._log_recording_armed()
            return
        if self._choose_recording_output_root(
            title='Choose Recording Folder',
            remember_default=False,
        ):
            self._set_recording_indicator('armed')
            self._log_recording_armed()
            return
        self.record_checkbox.blockSignals(True)
        self.record_checkbox.setChecked(False)
        self.record_checkbox.blockSignals(False)
        self._set_recording_indicator('off')
        self._log_info('Auto Launch recording was not enabled because no folder was selected')

    def _choose_recording_output_root(
        self,
        *,
        title: str,
        remember_default: bool,
    ) -> bool:
        selection = self._recording_output_dialog(title, remember_default)
        if selection is None:
            return False
        output_dir, remember = selection
        if not output_dir.is_absolute():
            output_dir = PROJECT_ROOT / output_dir
        self._recording_output_root = output_dir
        self._recording_counter = self._load_recording_counter()
        self._recording_remember_output_dir = remember
        self._recording_cfg['output_dir'] = str(output_dir)
        self._recording_cfg['remember_output_dir'] = remember
        if remember or remember_default:
            try:
                save_user_config_update({
                    'recording': {
                        'output_dir': str(output_dir),
                        'remember_output_dir': remember,
                    },
                })
            except Exception as exc:
                self._append_gui_html(
                    'log',
                    '<i>Failed to save recording folder preference: '
                    f'{html.escape(str(exc))}</i>',
                )
        self._update_recording_location_tooltip()
        self._log_info(f'Auto Launch recordings will be saved under {output_dir}')
        return True

    def _log_recording_armed(self) -> None:
        self._log_info(
            'Auto Launch recording armed; press Auto Launch to trigger it. '
            'Recording starts after Auto Launch finishes its timeline and '
            f'window layout delay. Output folder: '
            f'{self._recording_output_root}'
        )

    def _recording_output_dialog(
        self,
        title: str,
        remember_default: bool,
    ) -> tuple[Path, bool] | None:
        dialog = QDialog(None)   # top-level: moves independently
        dialog.setWindowTitle(title)
        layout = QVBoxLayout(dialog)

        label = QLabel(
            'Choose the folder that will contain Auto Launch recording '
            'sessions. Each recording saves screen video and logs in a '
            'timestamped subfolder. Recording is triggered by pressing Auto '
            'Launch, then starts after Auto Launch finishes its timeline and '
            'window layout delay. It stops when Record Auto Launch is '
            'unchecked, Stop Recording is pressed in the optional pop-out '
            'window, Auto Launch is stopped, Roscore stops, or the GUI exits.'
        )
        label.setWordWrap(True)
        layout.addWidget(label)

        path_row = QHBoxLayout()
        path_edit = QLineEdit(str(self._recording_output_root))
        path_edit.setMinimumWidth(420)
        path_row.addWidget(path_edit)
        browse = QPushButton('Browse')
        path_row.addWidget(browse)
        layout.addLayout(path_row)

        remember = QCheckBox('Remember this folder')
        remember.setChecked(remember_default)
        layout.addWidget(remember)

        buttons = QDialogButtonBox(
            QDialogButtonBox.Ok | QDialogButtonBox.Cancel
        )
        layout.addWidget(buttons)

        def _browse() -> None:
            selected = QFileDialog.getExistingDirectory(
                None,   # top-level: moves independently
                'Choose recording folder',
                path_edit.text().strip() or str(self._recording_output_root),
            )
            if selected:
                path_edit.setText(selected)

        def _accept() -> None:
            raw = path_edit.text().strip()
            if not raw:
                popups.warning(
                    dialog,
                    'Recording Folder',
                    'Choose a folder for Auto Launch recordings.',
                )
                return
            dialog.accept()

        browse.clicked.connect(_browse)
        buttons.accepted.connect(_accept)
        buttons.rejected.connect(dialog.reject)
        if dialog.exec_() != QDialog.Accepted:
            return None
        return Path(path_edit.text().strip()).expanduser(), remember.isChecked()

    def _load_recording_counter(self) -> int:
        try:
            root = self._recording_output_root
            if not root.exists():
                return 0
            max_idx = 0
            for entry in root.iterdir():
                if not entry.is_dir():
                    continue
                match = re.match(r'^(\d+)_', entry.name)
                if match:
                    try:
                        max_idx = max(max_idx, int(match.group(1)))
                    except ValueError:
                        continue
            return max_idx
        except Exception:
            return 0

    def _normalize_resolution_string(self, value) -> str:
        if not value:
            return ''
        text = str(value).lower().strip()
        match = re.match(r'^(\d{3,5})[xX](\d{3,5})$', text)
        if not match:
            return ''
        width, height = match.groups()
        return f'{int(width)}x{int(height)}'

    def _detect_screen_resolution(self) -> str:
        # Qt already knows the active screen and does not require a blocking
        # xrandr subprocess in the event thread.
        try:
            screen = QGuiApplication.primaryScreen()
            if screen is not None:
                geometry = screen.geometry()
                size = geometry.size()
                if size and size.width() > 0 and size.height() > 0:
                    detected = f'{int(size.width())}x{int(size.height())}'
                    normalized = self._normalize_resolution_string(detected)
                    if normalized:
                        self._screen_resolution = normalized
                        return normalized
        except Exception:
            pass

        configured = self._normalize_resolution_string(self._recording_cfg.get('resolution') or '3440x1440')
        self._screen_resolution = configured
        return configured

    def _load_recording_resolutions(self) -> list[str]:
        options: list[str] = []
        detected = self._normalize_resolution_string(self._detect_screen_resolution())
        if detected:
            options.append(detected)
        configured = self._normalize_resolution_string(self._recording_cfg.get('resolution'))
        if configured:
            options.append(configured)
        presets = self._recording_cfg.get('presets') or []
        for entry in presets:
            normalized = self._normalize_resolution_string(entry)
            if normalized:
                options.append(normalized)
        options.extend(['3440x1440', '3840x2160', '2560x1440', '1920x1080', '1600x900', '1280x720'])
        return list(dict.fromkeys([opt for opt in options if opt]))

    def _select_default_resolution(self) -> str:
        detected = self._normalize_resolution_string(self._screen_resolution)
        if detected and detected in self._recording_resolutions:
            return detected
        preferred = self._normalize_resolution_string(self._recording_cfg.get('resolution'))
        if preferred and preferred in self._recording_resolutions:
            return preferred
        return self._recording_resolutions[0] if self._recording_resolutions else '3440x1440'

    def _current_recording_resolution(self) -> str:
        combo = getattr(self, 'record_resolution_combo', None)
        if combo is not None:
            value = self._normalize_resolution_string(combo.currentText())
            if value:
                return self._clamp_resolution_to_screen(value)
        return self._clamp_resolution_to_screen(self._select_default_resolution())

    def _recording_display(self) -> str:
        configured = str(self._recording_cfg.get('display') or '').strip()
        return configured or os.environ.get('DISPLAY') or ':1'

    def _clamp_resolution_to_screen(self, resolution: str) -> str:
        parts = resolution.split('x')
        if len(parts) != 2:
            return resolution
        try:
            width = int(parts[0])
            height = int(parts[1])
        except ValueError:
            return resolution
        screen_res = self._normalize_resolution_string(self._screen_resolution or self._detect_screen_resolution())
        if not screen_res:
            return resolution
        sw, sh = (int(x) for x in screen_res.split('x'))
        clamped_w = min(width, sw)
        clamped_h = min(height, sh)
        clamped = f'{clamped_w}x{clamped_h}'
        if clamped != resolution:
            self._log_info(f'Adjusting recording resolution from {resolution} to {clamped} to fit screen ({screen_res})')
        return clamped

    @staticmethod
    def _normalize_workspace_name(value) -> str:
        raw = str(value or 'workspace')
        slug = re.sub(r'[^a-zA-Z0-9_-]+', '_', raw).strip('_')
        return slug or 'workspace'

    def _recording_start_delay_ms(self) -> int:
        timeline = self._launch_plan.get('timeline') if isinstance(self._launch_plan, dict) else []
        max_at_ms = 0
        if self._launch_plan.get('mode') == 'advanced':
            schedule = getattr(self, '_auto_launch_schedule', None) or (
                dependency_launch_schedule(
                    self._launch_plan.get('processes', [])
                )
            )
            max_at_ms = int(
                max(
                    (ready_at for _, ready_at, _ in schedule.values()),
                    default=0.0,
                )
                * 1000
            )
        else:
            for entry in timeline:
                try:
                    at_seconds = float(entry.get('at_seconds', 0) or 0)
                except Exception:
                    continue
                max_at_ms = max(max_at_ms, int(max(0.0, at_seconds) * 1000))
        layout_delay = max(0, int(self._window_layout_delay_ms))
        try:
            extra_delay_ms = int(
                max(
                    0.0,
                    float(
                        self._launch_plan.get(
                            'recording_start_delay_seconds',
                            0,
                        )
                        or 0
                    ),
                )
                * 1000
            )
        except (TypeError, ValueError):
            extra_delay_ms = 0
        return max(max_at_ms, layout_delay) + extra_delay_ms

    def _schedule_recording_after_launch(self):
        self._cancel_recording_schedule()
        if not getattr(self, 'record_checkbox', None):
            return
        if not self.record_checkbox.isChecked():
            self._console_log(2, 'Auto Launch recording skipped (checkbox unchecked)')
            return
        if self._recording_is_active():
            return
        delay_ms = self._recording_start_delay_ms()
        if delay_ms <= 0:
            self._start_screen_recording()
            return

        timer = QTimer(self)
        timer.setSingleShot(True)

        def _fire():
            try:
                self._start_screen_recording()
            finally:
                if self._recording_start_timer is timer:
                    self._recording_start_timer = None
                timer.deleteLater()

        timer.timeout.connect(_fire)
        self._recording_start_timer = timer
        timer.start(delay_ms)
        self._log_info(f'scheduling Auto Launch recording in {delay_ms / 1000:.1f}s')

    def _cancel_recording_schedule(self):
        timer = self._recording_start_timer
        if timer is not None:
            try:
                timer.stop()
            except Exception:
                pass
            timer.deleteLater()
        self._recording_start_timer = None

    def _recording_is_active(self) -> bool:
        if self._recording_proc and self._recording_proc.state() != QProcess.NotRunning:
            return True
        return bool(self._recording_session)

    def _ensure_recording_window(self) -> QDialog:
        # recreate if previously closed/deleted
        try:
            if self._recording_window is not None:
                _ = self._recording_window.windowTitle()
                return self._recording_window
        except RuntimeError:
            self._recording_window = None

        dialog = QDialog(None)  # top-level so layout replay can move it independently
        dialog.setWindowTitle('Recording Control')
        dialog.setWindowFlag(Qt.WindowStaysOnTopHint, True)
        dialog.setWindowModality(Qt.NonModal)
        dialog.setAttribute(Qt.WA_DeleteOnClose, False)
        layout = QVBoxLayout(dialog)
        label = QLabel('Screen recording is active.')
        label.setWordWrap(True)
        layout.addWidget(label)
        self._recording_path_label = QLabel('')
        self._recording_path_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self._recording_path_label)
        pause_button = QPushButton('Pause Recording')
        pause_button.clicked.connect(self._on_recording_pause_clicked)
        layout.addWidget(pause_button)
        self._recording_pause_button = pause_button
        button = QPushButton('Stop Recording')
        button.clicked.connect(self._on_recording_stop_clicked)
        layout.addWidget(button)
        self._recording_stop_button = button
        dialog.setLayout(layout)
        dialog.setMinimumWidth(260)

        def _mark_closed():
            self._recording_window = None

        dialog.destroyed.connect(lambda *_: _mark_closed())
        self._recording_window = dialog
        return dialog

    def _show_recording_window(self, video_path: Path):
        dialog = self._ensure_recording_window()
        if self._recording_path_label:
            self._recording_path_label.setText(str(video_path))
        if self._recording_stop_button:
            self._recording_stop_button.setEnabled(True)
        self._update_recording_pause_button()
        dialog.show()
        self.bring_window_to_front(dialog)
        self.keep_window_above(dialog)

    def _update_recording_pause_button(self) -> None:
        button = self._recording_pause_button
        if button is None:
            return
        try:
            session = self._recording_session
            button.setEnabled(session is not None and not session.get('stop_requested'))
            button.setText('Resume Recording' if session and session.get('paused') else 'Pause Recording')
        except RuntimeError:
            self._recording_pause_button = None

    def _on_recording_pause_clicked(self):
        session = self._recording_session
        if session is None:
            return
        if session.get('paused'):
            self._log_event('user requested recording resume')
            self.resume_recording()
        else:
            self._log_event('user requested recording pause')
            self.pause_recording()

    def _on_recording_stop_clicked(self):
        self._log_event('user requested recording stop')
        if self._recording_stop_button:
            self._recording_stop_button.setEnabled(False)
        if self._auto_launch_running:
            self._stop_auto_launch_stack()
            return
        self._stop_screen_recording(save_logs=True, reason='Stopping recording')

    def _start_screen_recording(self):
        if self._recording_is_active():
            return
        try:
            self._recording_output_root.mkdir(parents=True, exist_ok=True)
        except Exception as exc:
            self._append_gui_html('log', f'<i>Failed to prepare recording directory: {html.escape(str(exc))}</i>')
            return
        self._log_info(f'preparing Auto Launch recording under {self._recording_output_root}')
        now = datetime.now()
        next_idx = max(self._recording_counter, self._load_recording_counter()) + 1
        self._recording_counter = next_idx
        base_name = f'{next_idx}_{self._recording_workspace_name}_{now:%d_%m_%H%M%S}'
        base_dir = self._recording_output_root / base_name
        try:
            (base_dir / 'segments').mkdir(parents=True, exist_ok=True)
        except Exception as exc:
            self._append_gui_html('log', f'<i>Failed to create recording folder: {html.escape(str(exc))}</i>')
            return
        # unique video id, also the file name prefix, so a video can be referenced easily (#349)
        video_id = f'v{now:%Y%m%d-%H%M%S}-{uuid.uuid4().hex[:4]}'
        video_path = base_dir / f'{video_id}_{base_name}.mp4'
        ffmpeg_log = base_dir / 'ffmpeg.log'
        self._log_info(f'Auto Launch recording session folder: {base_dir}')
        # The recording is a list of segments: pausing ends the running ffmpeg
        # segment, resuming starts the next one, and stopping concatenates them
        # into video_path (plus a sped-up copy only when recording.speedup > 1), so idle time is simply never captured.
        self._recording_session = {
            'base_dir': base_dir,
            'video_id': video_id,
            'video_path': video_path,
            'video_speedup_path': base_dir / f'{video_id}_{base_name}_{self._recording_speedup:g}x.mp4',
            'ffmpeg_log': ffmpeg_log,
            'logs_dir': base_dir / 'logs',
            'save_logs': False,
            'segments': [],
            'segment_seconds': [],
            'segment_started': None,
            'paused': False,
            'stop_requested': False,
            'started': time.time(),
        }
        if not self._start_recording_segment():
            self._recording_session = None
            if getattr(self, 'record_checkbox', None):
                self.record_checkbox.blockSignals(True)
                self.record_checkbox.setChecked(False)
                self.record_checkbox.blockSignals(False)
            self._set_recording_indicator('off')
            return
        if self._recording_show_control_window:
            self._show_recording_window(video_path)

    def _start_recording_segment(self) -> bool:
        session = self._recording_session
        if session is None:
            return False
        if self._recording_proc and self._recording_proc.state() != QProcess.NotRunning:
            return True
        base_dir: Path = session['base_dir']
        ffmpeg_log: Path = session['ffmpeg_log']
        index = len(session['segments']) + 1
        segment_path = base_dir / 'segments' / f'segment_{index:03d}.mp4'
        proc = QProcess(self)
        proc.setProgram('ffmpeg')
        proc.setProcessChannelMode(QProcess.SeparateChannels)
        try:
            proc.setStandardOutputFile(str(ffmpeg_log), mode=QIODevice.Append)
            proc.setStandardErrorFile(str(ffmpeg_log), mode=QIODevice.Append)
        except Exception:
            # fallback: let ffmpeg print to stdout/stderr
            pass
        requested_res = self._current_recording_resolution()
        display = self._recording_display()
        args = [
            '-f', 'x11grab',
            '-s', requested_res,
            '-r', '30',
            '-i', display,
            '-vcodec', 'libx264',
            '-pix_fmt', 'yuv420p',
            '-preset', 'veryfast',
            '-threads', '8',
            str(segment_path),
        ]
        proc.finished.connect(lambda code, status, p=proc: self._on_recording_segment_finished(p, code, status))
        proc.errorOccurred.connect(lambda _err: self._append_gui_html(
            'log',
            f'<i>Recording error: {html.escape(proc.errorString())}</i>',
        ))
        self._recording_proc = proc
        if index == 1:
            self._log_info(f'starting Auto Launch recording at {requested_res} to {session["video_path"]}')
            self._log_info(f'recording command: {shlex.join(["ffmpeg", *args])}')
            self._log_info(f'ffmpeg output log: {ffmpeg_log}')
        else:
            self._log_info(f'recording resumed: segment {index} -> {segment_path.name}')
        def started() -> None:
            if self._recording_proc is not proc:
                return
            session['segments'].append(segment_path)
            session['segment_started'] = time.time()
            session['paused'] = False
            self._set_recording_indicator('active')

        proc.started.connect(started)
        proc.start('ffmpeg', args)
        self._update_recording_pause_button()
        return True

    def pause_recording(self) -> bool:
        """End the running segment; nothing is captured until :meth:`resume_recording`."""
        session = self._recording_session
        if session is None or session.get('stop_requested') or session.get('paused'):
            return False
        proc = self._recording_proc
        session['paused'] = True
        self._log_info('recording paused')
        self._set_recording_indicator('paused')
        self._update_recording_pause_button()
        if proc is not None and proc.state() != QProcess.NotRunning:
            self._request_ffmpeg_stop(proc)
            QTimer.singleShot(5000, lambda: self._terminate_recording_if_running(proc))
        return True

    def resume_recording(self) -> bool:
        """Start the next segment of a paused recording."""
        session = self._recording_session
        if session is None or session.get('stop_requested') or not session.get('paused'):
            return False
        proc = self._recording_proc
        if proc is not None and proc.state() != QProcess.NotRunning:
            # the previous segment is still flushing; resume once it has finished
            session['resume_pending'] = True
            return True
        return self._start_recording_segment()

    def recording_status(self) -> dict:
        """State of the screen recording for the remote API and tests."""
        session = self._recording_session
        armed = bool(getattr(self, 'record_checkbox', None) and self.record_checkbox.isChecked())
        if session is None:
            return {'active': False, 'paused': False, 'armed': armed, 'exporting': bool(self._recording_export_procs)}
        recorded = sum(session.get('segment_seconds') or [])
        started = session.get('segment_started')
        if started and not session.get('paused'):
            recorded += time.time() - started
        return {
            'active': True,
            'paused': bool(session.get('paused')),
            'stopping': bool(session.get('stop_requested')),
            'armed': armed,
            'base_dir': str(session['base_dir']),
            'video_path': str(session['video_path']),
            'video_speedup_path': str(session['video_speedup_path']),
            'speedup': self._recording_speedup,
            'segments': len(session.get('segments') or []),
            'recorded_s': round(recorded, 1),
            'elapsed_s': round(time.time() - session['started'], 1),
            'exporting': bool(self._recording_export_procs),
        }

    def _stop_screen_recording(self, *, save_logs: bool, reason: str | None = None):
        self._cancel_recording_schedule()
        session = self._recording_session
        if session is None and not self._recording_proc:
            return
        if session is not None:
            session['save_logs'] = session.get('save_logs', False) or save_logs
        if reason:
            self._log_info(reason)
        proc = self._recording_proc
        try:
            state = proc.state() if proc else None
        except RuntimeError:
            return
        if session is not None:
            session['resume_pending'] = False
        if proc and state != QProcess.NotRunning:
            if session is not None and not session.get('stop_requested'):
                session['stop_requested'] = True
                self._update_recording_pause_button()
                self._request_ffmpeg_stop(proc)
                QTimer.singleShot(
                    5000,
                    lambda: self._terminate_recording_if_running(proc),
                )
            return
        self._finalize_recording_session()

    def _request_ffmpeg_stop(self, proc: QProcess) -> None:
        self._log_info('requesting ffmpeg to finish recording cleanly')
        try:
            proc.write(b'q\n')
            proc.closeWriteChannel()
        except Exception as exc:
            self._append_gui_html(
                'log',
                '<i>Failed to send clean stop to ffmpeg; terminating: '
                f'{html.escape(str(exc))}</i>',
            )
            try:
                proc.terminate()
            except Exception:
                pass

    def _terminate_recording_if_running(self, proc: QProcess | None):
        if proc is None:
            return
        try:
            state = proc.state()
        except RuntimeError:
            return
        if state != QProcess.NotRunning:
            self._append_gui_html(
                'log',
                '<i>ffmpeg did not stop after clean quit request; terminating.</i>',
            )
            try:
                proc.terminate()
            except Exception:
                pass
            QTimer.singleShot(2000, lambda: self._force_kill_recording(proc))

    def _force_kill_recording(self, proc: QProcess | None):
        if proc is None:
            return
        try:
            state = proc.state()
        except RuntimeError:
            return
        if state != QProcess.NotRunning:
            try:
                proc.kill()
            except Exception:
                pass

    def _on_recording_segment_finished(self, proc: QProcess, code: int, _status):
        session = self._recording_session
        if proc is self._recording_proc:
            self._recording_proc = None
        if session is None:
            return
        started = session.get('segment_started')
        if started:
            session.setdefault('segment_seconds', []).append(time.time() - started)
        session['segment_started'] = None
        session['exit_code'] = code
        if session.get('stop_requested'):
            self._finalize_recording_session()
            return
        if session.get('paused'):
            if session.pop('resume_pending', False):
                self._start_recording_segment()
            return
        # ffmpeg died on its own (display lost, disk full, ...): end the session
        self._append_gui_html('log', f'<i>Recording segment ended unexpectedly (exit code {code}).</i>')
        self._finalize_recording_session()

    def _finalize_recording_session(self):
        session = self._recording_session
        proc = self._recording_proc
        self._recording_proc = None
        self._recording_session = None
        if self._recording_window:
            self._recording_window.hide()
        if getattr(self, 'record_checkbox', None) and self.record_checkbox.isChecked():
            self._set_recording_indicator('armed')
        else:
            self._set_recording_indicator('off')
        if session is None:
            return
        base_dir = session.get('base_dir')
        video_path = session.get('video_path')
        exit_code = session.get('exit_code')
        segments = [Path(p) for p in (session.get('segments') or []) if Path(p).is_file()]
        video_exists = bool(segments)
        if video_exists:
            recorded = sum(session.get('segment_seconds') or [])
            self._append_gui_html(
                'log',
                f'<i>Recording captured {len(segments)} segment(s), {recorded:.0f} s of footage; '
                f'exporting {html.escape(str(video_path))}'
                + (f' and the {self._recording_speedup:g}x version' if self._recording_speedup > 1.0 else '') + '.</i>',
            )
            self._export_recording(session, segments)
        if session.get('save_logs') and base_dir:
            logs_dir = session.get('logs_dir') or base_dir
            saved = self._save_logs_to_directory(Path(logs_dir))
            if saved:
                self._append_gui_html(
                    'log',
                    f'<i>Saved {saved} log file(s) to {html.escape(str(logs_dir))}</i>',
                )
        if not video_exists:
            self._append_gui_html(
                'log',
                '<i>No recording video was produced. Check '
                f'{html.escape(str(base_dir / "ffmpeg.log"))}.</i>',
            )
            popups.warning(
                self,
                'Recording',
                f'No video file was produced. Check ffmpeg.log in {base_dir}.',
            )
        elif exit_code not in (None, 0):
            # ffmpeg exits non-zero when we terminate it; suppress dialog if video is present.
            self._console_log(2, f'Recording finished with exit code {exit_code} (video saved).')
        if proc:
            try:
                proc.deleteLater()
            except Exception:
                pass

    def _export_recording(self, session: dict, segments: list[Path]) -> None:
        """Concatenate the segments into the final video, then render the sped-up copy when speedup > 1 (default 1:
        none, viewers play the video at 4x, #349)."""
        base_dir: Path = session['base_dir']
        video_path: Path = session['video_path']
        speedup_path: Path = session['video_speedup_path']
        ffmpeg_log: Path = session['ffmpeg_log']
        list_file = base_dir / 'segments' / 'segments.txt'
        try:
            list_file.write_text(''.join(f"file '{p}'\n" for p in segments), encoding='utf-8')
        except Exception as exc:
            self._append_gui_html('log', f'<i>Failed to write segment list: {html.escape(str(exc))}</i>')
            return
        concat_args = ['-y', '-f', 'concat', '-safe', '0', '-i', str(list_file), '-c', 'copy', str(video_path)]
        factor = self._recording_speedup
        speedup_args = [
            '-y', '-i', str(video_path),
            '-filter:v', f'setpts=PTS/{factor:g}', '-r', '30', '-an',
            '-vcodec', 'libx264', '-pix_fmt', 'yuv420p', '-preset', 'veryfast', '-threads', '8',
            str(speedup_path),
        ]

        def _run(args: list[str], on_done) -> None:
            proc = QProcess(self)
            try:
                proc.setStandardOutputFile(str(ffmpeg_log), mode=QIODevice.Append)
                proc.setStandardErrorFile(str(ffmpeg_log), mode=QIODevice.Append)
            except Exception:
                pass
            self._recording_export_procs.append(proc)

            def _finished(code: int, _status):
                if proc not in self._recording_export_procs:
                    return
                if proc in self._recording_export_procs:
                    self._recording_export_procs.remove(proc)
                try:
                    proc.deleteLater()
                except Exception:
                    pass
                on_done(code)

            proc.finished.connect(_finished)
            proc.errorOccurred.connect(lambda _error: _finished(-1, None))
            self._log_info(f'recording export: {shlex.join(["ffmpeg", *args])}')
            proc.start('ffmpeg', args)

        def _speedup_done(code: int) -> None:
            if code == 0 and speedup_path.is_file():
                size_mb = speedup_path.stat().st_size / (1024.0 * 1024.0)
                self._append_gui_html(
                    'log', f'<i>{factor:g}x recording saved to {html.escape(str(speedup_path))} ({size_mb:.1f} MB)</i>'
                )
            else:
                self._append_gui_html('log', f'<i>Sped-up export failed (exit code {code}); check {html.escape(str(ffmpeg_log))}.</i>')
            _emit_remote_event(
                self, 'recording_exported',
                video_path=str(video_path),
                video_speedup_path=str(speedup_path) if speedup_path.is_file() else None,
            )

        def _concat_done(code: int) -> None:
            if code != 0 or not video_path.is_file():
                self._append_gui_html('log', f'<i>Recording export failed (exit code {code}); segments kept in {html.escape(str(base_dir / "segments"))}.</i>')
                _emit_remote_event(self, 'recording_exported', video_path=None, video_speedup_path=None)
                return
            size_mb = video_path.stat().st_size / (1024.0 * 1024.0)
            self._append_gui_html('log', f'<i>Recording saved to {html.escape(str(video_path))} ({size_mb:.1f} MB)</i>')
            if factor <= 1.0:
                _emit_remote_event(self, 'recording_exported', video_path=str(video_path), video_speedup_path=None)
                return
            _run(speedup_args, _speedup_done)

        _run(concat_args, _concat_done)

    def _toggle_auto_launch_stack(self):
        if self._auto_launch_running:
            self._stop_auto_launch_stack()
        else:
            self._start_auto_launch_stack()

    def _start_auto_launch_stack(self):
        self._auto_launch_stopping = False
        # an Auto Launch an agent started through the remote control starts its buttons as that agent's
        self._auto_launch_agent = str(getattr(self, '_remote_start_client', '') or '')
        plan = self._launch_plan if isinstance(self._launch_plan, dict) else {}
        advanced = plan.get('mode') == 'advanced'
        timeline = plan.get('timeline') or []
        processes = plan.get('processes') or []
        launch_entries = processes if advanced else timeline
        if not launch_entries:
            message = QMessageBox(None)  # top-level: not attached to the main window
            message.setIcon(QMessageBox.Information)
            message.setWindowTitle('Auto Launch')
            text = (
                'No launch sequence is configured. Configure automation to '
                'create one from the available buttons.'
            )
            if getattr(self, 'record_checkbox', None) and self.record_checkbox.isChecked():
                text += (
                    '\n\nRecord Auto Launch is armed, but recording starts only '
                    'from an Auto Launch run. Configure an Auto Launch '
                    'sequence first, then press Auto Launch again.'
                )
                self._log_info(
                    'Auto Launch recording is armed but cannot start because no '
                    'Auto Launch sequence is configured'
                )
            message.setText(text)
            configure_button = message.addButton('Configure', QMessageBox.ActionRole)
            message.addButton(QMessageBox.Ok)
            message.exec_()
            if message.clickedButton() == configure_button:
                self._open_auto_launch_wizard()
            self._auto_launch_running = False
            self.set_auto_launch_visual('red', self._auto_launch_start_text(), True)
            return

        if not self._confirm_workspace_mismatch_warning(self._auto_launch_label()):
            self._auto_launch_running = False
            self.set_auto_launch_visual('red', self._auto_launch_start_text(), True)
            return

        processes = self._launch_entries_for_master(processes)
        remaining_timeline = self._launch_entries_for_master(timeline)
        if getattr(self, '_headless_mode', False):
            window_keys = MainWindow._window_button_keys(self)
            processes, skipped = headless_launch_entries(processes, window_keys)
            remaining_timeline, skipped_timeline = headless_launch_entries(
                remaining_timeline, window_keys
            )
            skipped = sorted(set(skipped) | set(skipped_timeline))
            if skipped:
                self._log_info(
                    'auto launch: headless, skipping window buttons: '
                    + ', '.join(skipped)
                )
        if len(remaining_timeline) != len(timeline):
            remaining_timeline = self._rebased_timeline(remaining_timeline)
        timeline = remaining_timeline
        launch_entries = processes if advanced else timeline
        if not launch_entries:
            self._log_info(
                'auto launch: the sequence only starts what the remote ROS '
                'master already provides; nothing to do'
            )
            self._auto_launch_running = False
            self.set_auto_launch_visual(
                'red',
                self._auto_launch_start_text(),
                True,
            )
            return

        blocked = MainWindow._auto_launch_blocked_steps(
            self,
            [
                str(entry.get('button'))
                for entry in launch_entries
                if isinstance(entry, dict) and entry.get('button')
            ],
        )
        if blocked:
            lines = [f'{label}: {reason}' for label, reason in blocked]
            self._log_info(
                'auto launch not started, option rules block '
                + '; '.join(lines)
            )
            MainWindow._show_rule_popup(
                self,
                f'Cannot start {self._auto_launch_label()}',
                'Blocked by the option rules: '
                + popups.first_and_more(lines),
            )
            self._auto_launch_running = False
            self.set_auto_launch_visual(
                'red',
                self._auto_launch_start_text(),
                True,
            )
            return

        if self._auto_launch_run_count > 0:
            self.clear_all_tabs()
            self._append_gui_html('log', '<i>Cleared tabs before starting a new auto launch run.</i>')
        self._auto_launch_run_count += 1

        if self._window_layout_auto_apply and self._window_layout_manager:
            self._window_layout_manager.reset_auto_apply()

        self._cancel_auto_launch_timers()
        self._auto_launch_running = True
        self._auto_launch_ready_keys.clear()
        self._auto_launch_blocked_keys = set()
        self._auto_launch_active_keys = [
            entry.get('button')
            for entry in launch_entries
            if isinstance(entry, dict) and entry.get('button')
        ]
        source = self._launch_plan.get('source', 'configuration')
        launch_kind = 'dependency plan' if advanced else 'timeline'
        self._log_info(f'starting auto launch {launch_kind} from {source}')
        _emit_remote_event(
            self,
            'auto_launch_started',
            keys=list(self._auto_launch_active_keys),
            mode='advanced' if advanced else 'timeline',
        )
        self.set_auto_launch_visual('green', self._auto_launch_stop_text(), True)
        if advanced:
            self._start_dependency_launch(processes)
            self._schedule_recording_after_launch()
            return
        total_seconds = 0.0
        for entry in timeline:
            try:
                total_seconds = max(
                    total_seconds,
                    max(0.0, float(entry.get('at_seconds', 0) or 0)),
                )
            except (AttributeError, TypeError, ValueError):
                continue
        labels = dict(self._auto_launch_wizard_buttons())
        progress_processes = []
        for entry in timeline:
            if not isinstance(entry, dict) or not entry.get('button'):
                continue
            try:
                launch_at = max(0.0, float(entry.get('at_seconds', 0) or 0))
            except (TypeError, ValueError):
                launch_at = 0.0
            key = str(entry['button'])
            progress_processes.append(
                {
                    'button': key,
                    'label': labels.get(key, key),
                    'launch_at': launch_at,
                    'ready_at': launch_at,
                }
            )
        progress_total = self._add_window_layout_progress(
            progress_processes,
            total_seconds,
        )
        self._show_auto_launch_progress(progress_total, progress_processes)
        self._schedule_auto_launch_layout_apply()
        for entry in timeline:
            key = entry.get('button') if isinstance(entry, dict) else None
            if not key:
                continue
            try:
                at_seconds = max(0.0, float(entry.get('at_seconds', 0)))
            except (TypeError, ValueError):
                at_seconds = 0.0
            delay_ms = int(at_seconds * 1000)
            if delay_ms <= 0:
                self._trigger_auto_launch_step(key, target_running=True)
            else:
                self._schedule_auto_launch_step(key, delay_ms)
        self._schedule_recording_after_launch()

    def _start_dependency_launch(self, processes: list[dict]) -> None:
        """Start processes according to readiness-based dependencies."""
        running = {
            str(entry.get('button'))
            for entry in processes
            if isinstance(entry, dict)
            and entry.get('button')
            and self._is_button_running(str(entry.get('button')))
        }
        try:
            schedule = dependency_launch_schedule(processes, running)
        except (TypeError, ValueError) as exc:
            self._log_info(f'auto launch: invalid dependency plan ({exc})')
            self._stop_auto_launch_stack()
            return
        self._auto_launch_schedule = schedule
        self._auto_launch_active_keys = [
            key for key, (_, _, was_running) in schedule.items() if not was_running
        ]
        max_ready = max(
            (ready_at for _, ready_at, _ in schedule.values()),
            default=0.0,
        )
        labels = dict(self._auto_launch_wizard_buttons())
        progress_processes = [
            {
                'button': key,
                'label': labels.get(key, key),
                'launch_at': launch_at,
                'ready_at': ready_at,
                'already_running': was_running,
            }
            for key, (launch_at, ready_at, was_running) in schedule.items()
        ]
        raw_layout_delay = self._window_layout_cfg.get('apply_delay_ms', 'auto')
        if str(raw_layout_delay).strip().lower() in {'', 'auto'}:
            self._window_layout_delay_ms = int(max_ready * 1000) + 1000
            if self._window_layout_manager:
                self._window_layout_manager.set_apply_delay_ms(
                    self._window_layout_delay_ms
                )
                self._window_layout_manager.reset_auto_apply()
        progress_total = self._add_window_layout_progress(
            progress_processes,
            max_ready,
        )
        self._show_auto_launch_progress(progress_total, progress_processes)
        self._schedule_auto_launch_layout_apply()
        for key, (launch_at, ready_at, was_running) in schedule.items():
            if was_running:
                self._mark_auto_launch_ready(key, already_running=True)
                continue
            launch_ms = int(max(0.0, launch_at) * 1000)
            if launch_ms:
                self._schedule_auto_launch_step(key, launch_ms)
            else:
                self._trigger_auto_launch_step(key, target_running=True)
            ready_ms = int(max(0.0, ready_at) * 1000)
            self._schedule_auto_launch_ready(key, ready_ms)

    def _schedule_auto_launch_ready(self, key: str, delay_ms: int) -> None:
        """Flag a process as ready when its configured startup time elapses."""
        timer = QTimer(self)
        timer.setSingleShot(True)

        def _ready():
            try:
                if key in getattr(self, '_auto_launch_blocked_keys', ()):
                    self._log_info(
                        f'auto launch: {key} was blocked, so it is not ready'
                    )
                elif self._auto_launch_running:
                    self._mark_auto_launch_ready(key)
            finally:
                if timer in self._auto_launch_timers:
                    self._auto_launch_timers.remove(timer)
                timer.deleteLater()

        timer.timeout.connect(_ready)
        self._auto_launch_timers.append(timer)
        timer.start(max(0, int(delay_ms)))

    def _add_window_layout_progress(
        self,
        processes: list[dict],
        total_seconds: float,
    ) -> float:
        """Add the saved-layout milestone and return the full display time."""
        manager = self._window_layout_manager
        if not (
            self._window_layout_auto_apply
            and manager
            and manager.has_saved_layout()
        ) or getattr(self, '_headless_mode', False):
            return total_seconds
        layout_at = max(0.0, self._window_layout_delay_ms / 1000.0)
        processes.append(
            {
                'label': 'Arrange windows',
                'launch_at': layout_at,
                'ready_at': layout_at,
                'pending_text': 'Runs in',
                'complete_text': 'Rearranged',
            }
        )
        return max(total_seconds, layout_at)

    def _schedule_auto_launch_layout_apply(self) -> None:
        """Apply the saved window layout at its exact Auto Launch deadline."""
        manager = self._window_layout_manager
        if not (
            self._window_layout_auto_apply
            and manager
            and manager.has_saved_layout()
        ):
            return
        timer = QTimer(self)
        timer.setSingleShot(True)
        timer.setTimerType(Qt.PreciseTimer)

        headless = bool(getattr(self, '_headless_mode', False))

        def _apply_layout():
            try:
                if self._auto_launch_running and headless:
                    # same moment as a real layout, so clients waiting for
                    # window_layout_applied keep their timing
                    self._log_info('auto launch: headless, windows not arranged')
                    self._remote_emit(
                        'window_layout_applied', windows=0, skipped='headless'
                    )
                elif self._auto_launch_running:
                    manager.maybe_apply_saved_layout()
            finally:
                if timer in self._auto_launch_timers:
                    self._auto_launch_timers.remove(timer)
                timer.deleteLater()

        timer.timeout.connect(_apply_layout)
        self._auto_launch_timers.append(timer)
        timer.start(max(0, int(self._window_layout_delay_ms)))

    def _show_auto_launch_progress(
        self,
        total_seconds: float,
        processes: list[dict] | None = None,
    ) -> None:
        """Show the readiness countdown only for launches with windows."""
        if getattr(self, '_headless_mode', False):
            if self._auto_launch_progress is not None:
                self._auto_launch_progress.dismiss()
            return
        if (
            self._auto_launch_progress is not None
            and self._auto_launch_progress._robot_race_enabled
            != self._robot_race_enabled
        ):
            self._auto_launch_progress.dismiss()
            self._auto_launch_progress.deleteLater()
            self._auto_launch_progress = None
        if self._auto_launch_progress is None:
            self._auto_launch_progress = AutoLaunchProgressWindow(
                self,
                robot_race_enabled=self._robot_race_enabled,
            )
        self._auto_launch_progress.start_countdown(total_seconds, processes)
        self.bring_window_to_front(self._auto_launch_progress)
        self.keep_window_above(self._auto_launch_progress)

    def _button_is_simulation(self, key: str) -> bool:
        """Report whether a toolbar button starts the Gazebo simulation."""
        if key == 'sim':
            return True
        config = self._config_buttons.get(key, {})
        if str(config.get('kind') or '').strip().lower() != 'builtin':
            return False
        action = str(config.get('action') or config.get('key') or '')
        return action.strip().lower() in {'sim', 'toggle_sim', 'sim_toggle'}

    def _launch_entries_for_master(self, entries: list) -> list:
        """Drop the entries the active ROS master already provides.

        In remote ROS master mode the simulation and the local roscore run on
        the real robot, and their buttons refuse to start, so auto launch
        neither launches them nor shows and waits for their progress; whatever
        depends on them starts right away.
        """
        if not self._remote_master_enabled():
            return list(entries)
        kept: list = []
        dropped: list[str] = []
        for entry in entries:
            key = (
                str(entry.get('button') or '')
                if isinstance(entry, dict) else ''
            )
            if key == 'roscore' or self._button_is_simulation(key):
                dropped.append(key)
                continue
            kept.append(entry)
        if dropped:
            self._log_info(
                'auto launch: remote ROS master mode assumes '
                f'{", ".join(dict.fromkeys(dropped))} already running on the '
                'robot; skipping'
            )
        return kept

    @staticmethod
    def _rebased_timeline(entries: list) -> list:
        """Start a shortened timeline right away instead of idling first."""
        offsets: list[Optional[float]] = []
        for entry in entries:
            if not isinstance(entry, dict):
                offsets.append(None)
                continue
            try:
                offsets.append(max(0.0, float(entry.get('at_seconds', 0) or 0)))
            except (TypeError, ValueError):
                offsets.append(0.0)
        known = [offset for offset in offsets if offset is not None]
        shift = min(known) if known else 0.0
        if shift <= 0.0:
            return entries
        rebased = []
        for entry, offset in zip(entries, offsets):
            if offset is None:
                rebased.append(entry)
                continue
            shifted = dict(entry)
            shifted['at_seconds'] = offset - shift
            rebased.append(shifted)
        return rebased

    def _auto_launch_wizard_buttons(self) -> list[tuple[str, str]]:
        buttons: list[tuple[str, str]] = [('roscore', 'Roscore')]
        for key in self._config_button_order:
            cfg = self._config_buttons.get(key, {})
            label = str(cfg.get('label') or key)
            buttons.append((key, label))
        buttons.append(('terminal', 'Terminal'))
        return list(dict.fromkeys(buttons))

    def _open_auto_launch_wizard(self):
        source = self._launch_plan.get('source') if isinstance(self._launch_plan, dict) else None
        save_path = writable_launch_sequence_path(source)
        recording_start_delay_seconds = (
            self._launch_plan.get('recording_start_delay_seconds', 0.0)
            if isinstance(self._launch_plan, dict)
            else 0.0
        )
        dialog = AutoLaunchWizard(
            self._auto_launch_wizard_buttons(),
            self._launch_plan.get('timeline', []) if isinstance(self._launch_plan, dict) else [],
            save_path,
            recording_start_delay_seconds,
            self._launch_plan.get('processes', []) if isinstance(self._launch_plan, dict) else [],
            self._launch_plan.get('mode', 'legacy') if isinstance(self._launch_plan, dict) else 'legacy',
            self._start_auto_launch_measurement,
            None,   # top-level: moves independently
            process_settings=(
                self._launch_plan.get('process_settings')
                if isinstance(self._launch_plan, dict)
                else None
            ),
            button_config=self._auto_launch_button_cfg(),
        )
        if dialog.exec_() != QDialog.Accepted:
            return

        try:
            saved_path = save_launch_sequence_plan(
                save_path,
                dialog.timeline(),
                dialog.shutdown_order(),
                dialog.button_config(),
                dialog.recording_start_delay_seconds(),
                mode=dialog.mode(),
                processes=dialog.processes(),
                process_settings=dialog.process_settings(),
            )
        except OSError as exc:
            popups.warning(
                self,
                'Auto Launch',
                f'Failed to save auto launch configuration:\n{exc}',
            )
            return

        self._launch_plan = load_launch_sequence_plan(
            self._workspace_button_config_path(),
            saved_path,
        )
        self._refresh_launch_plan_settings()
        self.set_auto_launch_visual('red', self._auto_launch_start_text(), True)
        self._log_info(f'saved auto launch configuration to {saved_path}')

    def _start_auto_launch_measurement(self, key: str) -> bool:
        """Launch a process immediately for interactive readiness timing."""
        if self._auto_launch_running:
            popups.warning(
                self,
                'Measure Ready Time',
                'Stop Auto Launch before measuring an individual process.',
            )
            return False
        if self._toggle_states.get(key) == 'yellow':
            popups.warning(
                self,
                'Measure Ready Time',
                f'{key} is busy. Wait for it to finish changing state.',
            )
            return False
        if self._is_button_running(key):
            popups.warning(
                self,
                'Measure Ready Time',
                f'{key} is already running. Stop it before measuring again.',
            )
            return False
        self._log_info(f'auto launch measurement: starting {key} at time 0')
        self._ensure_button_state(key, True)
        return True

    def _stop_auto_launch_stack(
        self,
        *,
        preserve_host_commands: bool = False,
    ):
        if self._auto_launch_stopping:
            return
        self._auto_launch_stopping = True
        progress = getattr(self, '_auto_launch_progress', None)
        if progress is not None:
            progress.dismiss()
        self._cancel_auto_launch_timers()
        self._cancel_recording_schedule()
        order = self._auto_launch_shutdown_order()
        if preserve_host_commands:
            order = [
                key
                for key in order
                if not self._config_runs_on_host(
                    getattr(
                        self,
                        '_active_config_button_configs',
                        {},
                    ).get(key, self._config_buttons.get(key, {}))
                )
            ]
        self._auto_launch_running = False
        if order:
            self.set_auto_launch_visual('yellow', 'Stopping Auto Launch...', False)
            self._flush_ui_events()
            for key in order:
                self._trigger_auto_launch_step(key, target_running=False)
        if self._recording_is_active():
            self._stop_screen_recording(save_logs=True, reason='Stopping recording after auto launch toggle')
        if self._roscore_stopping:
            return
        self._finalize_auto_launch_stop()

    def _finalize_auto_launch_stop(self):
        self._auto_launch_running = False
        self._auto_launch_stopping = False
        self._auto_launch_active_keys.clear()
        if hasattr(self, '_auto_launch_ready_keys'):
            self._auto_launch_ready_keys.clear()
        if hasattr(self, '_auto_launch_schedule'):
            self._auto_launch_schedule.clear()
        self.set_auto_launch_visual('red', self._auto_launch_start_text(), True)
        _emit_remote_event(self, 'auto_launch_stopped')

    def _flush_ui_events(self):
        app = QApplication.instance()
        if app:
            app.processEvents()

    def _auto_launch_shutdown_order(self) -> list[str]:
        plan_order = []
        if isinstance(self._launch_plan, dict):
            raw = self._launch_plan.get('shutdown_order') or []
            if isinstance(raw, list):
                plan_order = [str(item).strip() for item in raw if str(item).strip()]
            if not plan_order:
                entries = (
                    self._launch_plan.get('processes', [])
                    if self._launch_plan.get('mode') == 'advanced'
                    else self._launch_plan.get('timeline', [])
                )
                plan_order = [
                    entry.get('button')
                    for entry in entries
                    if isinstance(entry, dict) and entry.get('button')
                ]
        skip = set(self._launch_plan.get('shutdown_skip', [])) if isinstance(self._launch_plan, dict) else set()
        plan_order = [entry for entry in plan_order if entry and entry not in skip]
        advanced = (
            isinstance(self._launch_plan, dict)
            and self._launch_plan.get('mode') == 'advanced'
        )
        if not self._auto_launch_active_keys and not advanced:
            return plan_order
        ordered = [key for key in plan_order if key in self._auto_launch_active_keys and key not in skip]
        remaining = [
            key for key in self._auto_launch_active_keys
            if key and key not in ordered and key not in skip
        ]
        return list(dict.fromkeys(ordered + remaining))

    def _schedule_auto_launch_step(self, key: str, delay_ms: int):
        timer = QTimer(self)
        timer.setSingleShot(True)

        def _fire():
            try:
                self._trigger_auto_launch_step(key, target_running=True)
            finally:
                if timer in self._auto_launch_timers:
                    self._auto_launch_timers.remove(timer)
                timer.deleteLater()

        timer.timeout.connect(_fire)
        self._auto_launch_timers.append(timer)
        timer.start(max(0, int(delay_ms)))

    def _trigger_auto_launch_step(self, key: str, *, target_running: bool, attempt: int = 0):
        if not key:
            return
        if target_running and not self._auto_launch_running:
            return

        if self._toggle_states.get(key) == 'yellow':
            if attempt >= self._launch_max_retry:
                self._log_info(f'auto launch: skipping {key} (busy state)')
                return
            delay = self._launch_retry_ms or 500
            QTimer.singleShot(
                delay,
                lambda k=key, a=attempt + 1: self._trigger_auto_launch_step(k, target_running=target_running, attempt=a),
            )
            return

        self._ensure_button_state(key, target_running)

    def _ensure_button_state(self, key: str, target_running: bool):
        running = self._is_button_running(key)
        if target_running and running:
            return
        if not target_running and not running:
            return
        verb = 'starting' if target_running else 'stopping'
        self._log_info(f'auto launch: {verb} {key}')
        self._dispatch_auto_launch_toggle(key)

    def _dispatch_auto_launch_toggle(self, key: str) -> bool:
        if not self._is_button_running(key):
            reason = MainWindow._start_blocked_reason(self, key)
            if reason is not None:
                self._log_info(f'auto launch: {key} not started: {reason}')
                blocked = getattr(self, '_auto_launch_blocked_keys', None)
                if blocked is not None:
                    blocked.add(key)
                return False
        if key in self._config_buttons:
            previous = getattr(self, '_remote_start_client', '')
            self._remote_start_client = getattr(self, '_auto_launch_agent', '') or previous
            try:
                self._on_config_button_clicked(key, popup=False)
            finally:
                self._remote_start_client = previous
            return True
        if key == 'roscore':
            self.toggle_roscore()
            return True
        if key == 'terminal':
            self.toggle_terminal()
            return True
        self._log_info(f'auto launch: no action found for "{key}"')
        return False

    def _cancel_auto_launch_timers(self):
        for timer in list(self._auto_launch_timers):
            try:
                timer.stop()
            except Exception:
                pass
            timer.deleteLater()
        self._auto_launch_timers.clear()

    def _is_button_running(self, key: str) -> bool:
        if key == 'roscore':
            return self.is_roscore_running()
        if key == 'sim':
            return self.is_sim_running()
        tab = self.tasks.get(key)
        if tab:
            return tab.is_running() or bool(
                key in self._config_buttons and tab.exec_id
            )
        return False

    def _docker_ps_ids(self, filters: list[str]) -> list[str]:
        if not filters:
            return []
        cmd = ['docker', 'ps', '-q']
        for flt in filters:
            cmd.extend(['--filter', flt])
        try:
            cp = subprocess.run(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                check=False,
                text=True,
            )
            return [line.strip() for line in (cp.stdout or '').splitlines() if line.strip()]
        except Exception as exc:
            self._console_log(1, f'Failed to query docker ps {filters}: {exc}')
            return []

    def _resolve_container_ids(self, *, name: str | None = None, exec_id: str | None = None) -> list[str]:
        ids: list[str] = []
        if exec_id:
            ids.extend(self._docker_ps_ids([f'label=mobipick.exec={exec_id}']))
        elif name:
            ids.extend(self._docker_ps_ids([f'name={name}']))
            ids.extend(self._docker_ps_ids([f'label=com.docker.compose.oneoff.name={name}']))
        return list(dict.fromkeys(ids))

    def _resolve_container_ids_async(
        self,
        *,
        name: str | None = None,
        exec_id: str | None = None,
        on_finished: Callable[[list[str]], None],
        on_error: Callable[[Exception], None] | None = None,
    ) -> None:
        """Resolve live containers without querying Docker on the GUI thread."""
        def parsed(cp: subprocess.CompletedProcess) -> None:
            if cp.returncode != 0:
                if on_error is not None:
                    on_error(RuntimeError('docker ps failed'))
                else:
                    on_finished([])
                return
            ids: list[str] = []
            for line in (cp.stdout or '').splitlines():
                parts = line.split('|', 2)
                if len(parts) != 3:
                    continue
                container_id, container_name, labels = parts
                label_values = dict(
                    piece.split('=', 1)
                    for piece in labels.split(',')
                    if '=' in piece
                )
                if exec_id and label_values.get('mobipick.exec') == exec_id:
                    ids.append(container_id)
                    continue
                if not exec_id and name and (
                    container_name == name
                    or label_values.get('com.docker.compose.oneoff.name') == name
                ):
                    ids.append(container_id)
            on_finished(list(dict.fromkeys(ids)))

        self._sp_run_async(
            ['docker', 'ps', '--format', '{{.ID}}|{{.Names}}|{{.Labels}}'],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            check=False,
            text=True,
            log_stdout=False,
            log_stderr=False,
            on_finished=parsed,
            on_error=on_error or (lambda _exc: on_finished([])),
        )

    def _extract_widget_html(self, widget: QTextEdit) -> str | None:
        doc = widget.document()
        plain = doc.toPlainText()
        if not plain or not plain.strip():
            return None
        html_content = doc.toHtml()
        return html_content if html_content.strip() else None

    def _suggest_log_filename(self, label: str) -> str:
        slug = re.sub(r'[^a-zA-Z0-9_-]+', '_', label.strip().lower()).strip('_')
        if not slug:
            slug = 'log'
        return f'{slug}.html'

    @staticmethod
    def _ensure_html_extension(path: str) -> str:
        return path if path.lower().endswith('.html') else f'{path}.html'

    def _resolve_unique_path(self, directory: str, filename: str) -> str:
        base, ext = os.path.splitext(filename)
        candidate = os.path.join(directory, filename)
        counter = 1
        while os.path.exists(candidate):
            candidate = os.path.join(directory, f'{base}-{counter}{ext}')
            counter += 1
        return candidate

    def _write_html_file(self, path: str, html_content: str) -> bool:
        try:
            with open(path, 'w', encoding='utf-8') as fh:
                fh.write(html_content)
            return True
        except Exception as exc:
            popups.critical(
                self,
                'Save Log',
                f"Failed to save log to {html.escape(path)}:\n{html.escape(str(exc))}",
            )
            return False


    def _collect_scripts(self) -> list[str]:
        if not self._scripts_dir.exists():
            return []
        try:
            entries = [path.name for path in self._scripts_dir.iterdir()]
        except Exception as exc:
            self._console_log(1, f'Failed to list scripts: {exc}')
            return []
        scripts: list[str] = []
        for entry in entries:
            path = self._scripts_dir / entry
            if path.is_file() and entry.endswith('.py') and entry != 'enter_host_shell.py':
                scripts.append(entry)
        scripts.sort()
        return scripts

    def _refresh_script_options(self) -> int:
        scripts = self._collect_scripts()
        previous = self.script_combo.currentText().strip() if hasattr(self, 'script_combo') else ''
        if not previous:
            previous = str(
                getattr(self, '_saved_selections', {}).get('script', '') or ''
            ).strip()
        self._script_choices = scripts
        if hasattr(self, 'script_combo'):
            self.script_combo.blockSignals(True)
            self.script_combo.clear()
            if scripts:
                self.script_combo.addItems(scripts)
                index = scripts.index(previous) if previous in scripts else 0
                self.script_combo.setCurrentIndex(index)
                self.script_combo.setEnabled(True)
            else:
                self.script_combo.addItem('No scripts found')
                self.script_combo.setCurrentIndex(0)
                self.script_combo.setEnabled(False)
            self.script_combo.blockSignals(False)
        script_running = bool(
            self._script_active_tab_key and self._script_active_tab_key in self.tasks and self.tasks[self._script_active_tab_key].is_running()
        )
        if script_running:
            self.set_script_visual('green', 'Stop Script', True)
        else:
            enabled = bool(scripts)
            self.set_script_visual('red', 'Run Script', enabled)
            if not enabled:
                self.run_script_button.setEnabled(False)
        return len(scripts)

    def _on_run_command_clicked(self):
        self._log_button_click(self.run_command_button)
        self.run_custom_command()

    def _on_command_input_return(self):
        self._log_event('user pressed enter to run command')
        self.run_custom_command()

    def _sp_run(
        self,
        args,
        *,
        log_key: str | None = None,
        log_stdout: bool = True,
        log_stderr: bool = True,
        **kwargs,
    ):
        # wrapper around subprocess.run with logging into the Log tab and verbosity-aware console output
        app = QApplication.instance()
        if (
            self.__dict__.get('_async_tasks') is not None
            and app is not None
            and QThread.currentThread() is app.thread()
        ):
            raise RuntimeError(
                'blocking subprocess requested from the Qt event thread'
            )
        self._log_cmd(args)
        is_docker = self._is_docker_command(args)

        run_kwargs = dict(kwargs)
        run_kwargs = self._prepare_run_env(run_kwargs)
        if 'stdout' not in run_kwargs:
            run_kwargs['stdout'] = subprocess.PIPE
        if 'stderr' not in run_kwargs:
            run_kwargs['stderr'] = subprocess.PIPE
        if run_kwargs.get('text') is None and run_kwargs.get('stdout') == subprocess.PIPE:
            run_kwargs['text'] = True

        try:
            cp = subprocess.run(args, **run_kwargs)
        except subprocess.CalledProcessError as exc:
            msg = f'! command raised {exc.returncode}: {self._fmt_args(args)}'
            self._append_log_html(f"<i>{html.escape(msg)}</i>")
            self._console_log(1, msg)
            if log_key and log_stderr:
                self._append_command_output(log_key, msg)
            raise

        if self._is_clean_command(args) and cp.returncode == 0:
            self._cleanup_done = True

        self._maybe_emit_subprocess_output(cp, run_kwargs, is_docker)

        if log_key:
            if log_stdout and run_kwargs.get('stdout') == subprocess.PIPE:
                self._append_command_output(log_key, getattr(cp, 'stdout', None))
            if log_stderr and run_kwargs.get('stderr') == subprocess.PIPE:
                self._append_command_output(log_key, getattr(cp, 'stderr', None))

        return cp

    def _post_console_log(self, level: int, message: str) -> None:
        """Log safely whether called by the GUI or a host worker."""
        runner = self.__dict__.get('_async_tasks')
        if runner is None:
            self._console_log(level, message)
            return
        runner.post(
            lambda level=level, message=message: self._console_log(
                level, message
            )
        )

    def _sp_run_async(
        self,
        args,
        *,
        on_finished: Callable[[subprocess.CompletedProcess], None] | None = None,
        on_error: Callable[[BaseException], None] | None = None,
        log_key: str | None = None,
        log_stdout: bool = True,
        log_stderr: bool = True,
        **kwargs,
    ) -> int:
        """Run a blocking command in a worker and deliver completion via Qt."""
        self._log_cmd(args)
        is_docker = self._is_docker_command(args)
        run_kwargs = self._prepare_run_env(dict(kwargs))
        if 'stdout' not in run_kwargs:
            run_kwargs['stdout'] = subprocess.PIPE
        if 'stderr' not in run_kwargs:
            run_kwargs['stderr'] = subprocess.PIPE
        if run_kwargs.get('text') is None and run_kwargs.get('stdout') == subprocess.PIPE:
            run_kwargs['text'] = True

        def complete(cp: subprocess.CompletedProcess) -> None:
            if self._is_clean_command(args) and cp.returncode == 0:
                self._cleanup_done = True
            self._maybe_emit_subprocess_output(cp, run_kwargs, is_docker)
            if log_key:
                if log_stdout and run_kwargs.get('stdout') == subprocess.PIPE:
                    self._append_command_output(log_key, getattr(cp, 'stdout', None))
                if log_stderr and run_kwargs.get('stderr') == subprocess.PIPE:
                    self._append_command_output(log_key, getattr(cp, 'stderr', None))
            if on_finished:
                on_finished(cp)

        def failed(exc: BaseException) -> None:
            msg = f'! command failed: {self._fmt_args(args)} ({exc})'
            self._append_log_html(f'<i>{html.escape(msg)}</i>')
            self._console_log(1, msg)
            if log_key and log_stderr:
                self._append_command_output(log_key, msg)
            if on_error:
                on_error(exc)

        return self._async_tasks.submit(
            lambda: subprocess.run(args, **run_kwargs),
            on_result=complete,
            on_error=failed,
        )

    def _is_clean_command(self, args_or_str) -> bool:
        if isinstance(args_or_str, str):
            return args_or_str.strip().split()[:1] == [SCRIPT_CLEAN]
        if not args_or_str:
            return False
        return args_or_str[0] == SCRIPT_CLEAN

    def _maybe_emit_subprocess_output(self, cp: subprocess.CompletedProcess, run_kwargs: dict, is_docker: bool):
        stdout_setting = run_kwargs.get('stdout')
        stderr_setting = run_kwargs.get('stderr')

        if stdout_setting == subprocess.PIPE and not is_docker:
            out_text = self._decode_output(getattr(cp, 'stdout', None)).strip()
            if out_text:
                for line in out_text.splitlines():
                    self._console_log(3, line)

        if stderr_setting == subprocess.PIPE:
            err_text = self._decode_output(getattr(cp, 'stderr', None)).strip()
            if err_text:
                for line in err_text.splitlines():
                    self._console_log(1, line)

    def _ensure_cleanup_before_exit(self):
        if self._exit_in_progress:
            return
        if self._cleanup_done:
            return
        if not self._cleanup_script_available():
            self._console_log(2, 'clean.bash not found or not executable; skipping exit cleanup.')
            return
        self._console_log(1, 'Running clean.bash before exit...')
        self._sp_run_async(
            [SCRIPT_CLEAN],
            check=False,
            log_key='log',
            on_error=lambda exc: self._console_log(
                1, f'Failed to execute clean.bash during exit: {exc}'
            ),
        )

    def _run_command_sequence(
        self,
        commands: list[list[str]],
        *,
        env: dict | None = None,
        on_finished: Callable[[], None] | None = None,
        log_key: str | None = None,
    ):
        if not commands:
            if on_finished:
                QTimer.singleShot(0, on_finished)
            return

        proc = QProcess(self)
        proc.setProcessEnvironment(self._build_process_environment(env or {}))

        queue: deque[list[str]] = deque(commands)
        current: list[str] | None = None
        active = True

        def start_next():
            nonlocal current
            if not active:
                return
            if not queue:
                cleanup()
                return
            current = queue.popleft()
            self._log_cmd(current)
            proc.setProcessEnvironment(self._build_process_environment(env or {}))
            proc.start(current[0], current[1:])

        def handle_stdout():
            if not active:
                return
            data = bytes(proc.readAllStandardOutput())
            if data and log_key:
                self._append_command_output(log_key, data)

        def handle_stderr():
            if not active:
                return
            data = bytes(proc.readAllStandardError())
            if data and log_key:
                self._append_command_output(log_key, data)

        def handle_finished(code: int, _status):
            nonlocal current
            if not active or current is None:
                return
            handle_stdout()
            handle_stderr()
            if code != 0:
                msg = f'! command exited {code}: {self._fmt_args(current)}'
                self._append_log_html(f"<i>{html.escape(msg)}</i>")
                self._console_log(1, msg)
            if current and self._is_clean_command(current) and code == 0:
                self._cleanup_done = True
            current = None
            QTimer.singleShot(0, start_next)

        def handle_error(_error):
            nonlocal current
            if not active or current is None:
                return
            handle_stdout()
            handle_stderr()
            err = proc.errorString()
            msg = f'! command failed: {self._fmt_args(current)} ({err})'
            self._append_log_html(f"<i>{html.escape(msg)}</i>")
            self._console_log(1, msg)
            if current and self._is_clean_command(current):
                self._cleanup_done = False
            current = None
            QTimer.singleShot(0, start_next)

        def disconnect_callbacks():
            for process_signal, callback in (
                (proc.readyReadStandardOutput, handle_stdout),
                (proc.readyReadStandardError, handle_stderr),
                (proc.finished, handle_finished),
                (proc.errorOccurred, handle_error),
            ):
                try:
                    process_signal.disconnect(callback)
                except (RuntimeError, TypeError):
                    pass

        def cleanup(stop_running: bool = False):
            nonlocal active, current
            if not active:
                return
            active = False
            current = None
            queue.clear()
            disconnect_callbacks()
            if stop_running:
                try:
                    if proc.state() != QProcess.NotRunning:
                        proc.finished.connect(proc.deleteLater)
                        proc.kill()
                    else:
                        proc.deleteLater()
                except RuntimeError:
                    pass
            else:
                try:
                    proc.deleteLater()
                except RuntimeError:
                    pass
            if proc in self._bg_procs:
                self._bg_procs.remove(proc)
            if on_finished and not stop_running:
                QTimer.singleShot(0, on_finished)

        proc.readyReadStandardOutput.connect(handle_stdout)
        proc.readyReadStandardError.connect(handle_stderr)
        proc.finished.connect(handle_finished)
        proc.errorOccurred.connect(handle_error)
        proc._mobipick_cancel_sequence = lambda: cleanup(stop_running=True)
        self._bg_procs.append(proc)
        start_next()

    def _cancel_background_process(self, proc: QProcess) -> None:
        """Stop a background process without leaving live Qt callbacks behind."""
        cancel_sequence = getattr(proc, '_mobipick_cancel_sequence', None)
        if callable(cancel_sequence):
            cancel_sequence()
            return
        try:
            if proc.state() != QProcess.NotRunning:
                proc.finished.connect(proc.deleteLater)
                proc.kill()
            else:
                proc.deleteLater()
        except RuntimeError:
            pass
        if proc in self._bg_procs:
            self._bg_procs.remove(proc)

    # ---------- Tabs and process management ----------

    def _ensure_tab(self, key: str, label: str, closable: bool) -> ProcessTab:
        if key in self.tasks:
            return self.tasks[key]
        tab = ProcessTab(key, label, self, closable)
        if key == 'log' and self._log_files is not None:
            tab.set_disk_log(self._log_files.gui_writer())
        idx = self.tabs.addTab(tab.output, label)
        self._apply_close_button(idx, closable)
        if key == 'sim':
            self.tabs.setCurrentIndex(idx)
        self.tasks[key] = tab
        return tab

    def _apply_close_button(self, index: int, closable: bool):
        bar = self.tabs.tabBar()
        bar.setTabButton(index, QTabBar.RightSide, None)
        if closable:
            close_cfg = CONFIG['buttons']['close']
            btn = QPushButton(close_cfg['text'], self)
            btn.setToolTip(close_cfg['tooltip'])
            size = close_cfg.get('size', 18)
            btn.setFixedSize(size, size)
            btn.setStyleSheet(close_cfg.get('stylesheet', ''))
            btn.clicked.connect(self._on_close_button_clicked)
            bar.setTabButton(index, QTabBar.RightSide, btn)

    def _on_close_button_clicked(self):
        sender = self.sender()
        bar = self.tabs.tabBar()
        for i in range(self.tabs.count()):
            if bar.tabButton(i, QTabBar.RightSide) is sender:
                self.on_tab_close_requested(i)
                break

    def _new_custom_tab_key(self, always_new: bool = False) -> str:
        if not always_new:
            for k, t in self.tasks.items():
                if k.startswith('custom') and not t.is_running():
                    self._ensure_close_for_key(k)
                    return k
        self._custom_counter += 1
        key = f'custom{self._custom_counter}'
        label = f'Custom {self._custom_counter}'
        self._ensure_tab(key, label, closable=True)
        return key

    def _ensure_close_for_key(self, key: str):
        w = self.tasks[key].output
        for i in range(self.tabs.count()):
            if self.tabs.widget(i) is w:
                self._apply_close_button(i, True)
                break

    def _current_tab_key(self) -> str | None:
        w = self.tabs.currentWidget()
        for k, t in self.tasks.items():
            if t.output is w:
                return k
        return None

    def on_tab_close_requested(self, index: int):
        widget = self.tabs.widget(index)
        tab_text = self.tabs.tabText(index)
        if tab_text:
            self._log_event(f'user clicked close for {tab_text}')
        key = None
        for k, t in self.tasks.items():
            if t.output is widget:
                key = k
                break
        if key is None:
            return
        tab = self.tasks[key]
        if key == self._terminal_stream_tab_key:
            self._terminal_stream_tab_key = None
        if not (
            key.startswith('custom')
            or key.startswith('loadedlog')
            or key.startswith('terminal')
            or key.startswith('build-')
        ):
            popups.information(self, 'Info', 'Only custom, terminal, and loaded log tabs can be closed.')
            return
        if tab.is_running():
            try:
                tab.kill()
            except Exception:
                pass
        if key.startswith(REMOTE_SHELL_TAB_PREFIX) and self.remote_control is not None:
            session = self.remote_control.session_for_tab(key)
            if session is not None:
                self._log_info(f'remote control: closing shell {session.id} with its tab')
                try:
                    self.remote_control.close_session(session.id)
                except Exception:
                    pass
        self.tabs.removeTab(index)
        del self.tasks[key]

    def _focus_tab(self, key: str):
        w = self.tasks[key].output
        for i in range(self.tabs.count()):
            if self.tabs.widget(i) is w:
                self.tabs.setCurrentIndex(i)
                break

    # ---------- YAML ----------

    def load_yaml(self, path: str):
        self.world_combo.clear()
        values = []
        try:
            import yaml  # type: ignore
            if Path(path).is_file():
                with open(path, 'r', encoding='utf-8') as f:
                    data = yaml.safe_load(f)
                if isinstance(data, dict) and 'world_configs' in data and isinstance(data['world_configs'], list):
                    values = [str(x) for x in data['world_configs']]
                elif isinstance(data, list):
                    values = [str(x) for x in data]
                else:
                    self._append_gui_html('sim', f'<i>YAML format not recognized in {html.escape(path)}</i>')
                self._yaml_path = path
            else:
                self._append_gui_html('sim', f'<i>YAML not found: {html.escape(path)}</i>')
        except ImportError:
            self._append_gui_html('sim', '<i>PyYAML not installed, using default option set.</i>')
        except Exception as e:
            self._append_gui_html('sim', f'<i>Failed to load YAML: {html.escape(str(e))}</i>')
        if not values:
            values = ['moelk_tables']
        self.world_combo.blockSignals(True)
        self.world_combo.addItems(values)
        target_world = self._selected_world if self._selected_world in values else self._default_world
        if target_world in values:
            index = values.index(target_world)
        else:
            index = 0
            self._selected_world = values[0]
        self.world_combo.setCurrentIndex(index)
        self.world_combo.blockSignals(False)
        self._selected_world = self.world_combo.currentText().strip() or self._default_world
        self._on_world_changed(self.world_combo.currentIndex())
        self._apply_option_rules()

    # ---------- Sim control ----------

    def _display_access_user(self) -> str:
        """The host user to open the X display for.

        xhost only knows users of this host. A container user with another
        name shares the login user's UID, so that user gets the access.
        """
        user = self._image_container_user() or 'root'
        try:
            pwd.getpwnam(user)
        except KeyError:
            return getpass.getuser()
        return user

    def _grant_x(
        self,
        source: str,
        *,
        log_key: str | None = None,
        on_finished: Callable[[], None] | None = None,
    ) -> bool:
        display_runtime = self._display_runtime()
        if (
            not display_runtime.x11_available
            or display_runtime.xauthority_mounted
        ):
            if on_finished:
                on_finished()
            return False
        if source in self._xhost_sources:
            if on_finished:
                on_finished()
            return True
        waiters = getattr(self, '_xhost_grant_waiters', None)
        if waiters is None:
            waiters = []
            self._xhost_grant_waiters = waiters
        if on_finished:
            waiters.append(on_finished)
        already_granted = bool(self._xhost_sources)
        self._xhost_sources.add(source)
        if getattr(self, '_xhost_grant_pending', False):
            return True
        if already_granted:
            callbacks = list(waiters)
            waiters.clear()
            for callback in callbacks:
                callback()
            return True
        if not self._xhost_sources:
            return True
        self._xhost_principal = self._display_access_user()
        self._xhost_grant_pending = True

        def granted() -> None:
            self._xhost_grant_pending = False
            callbacks = list(self._xhost_grant_waiters)
            self._xhost_grant_waiters.clear()
            for callback in callbacks:
                callback()

        self._sp_run_async(
            ['xhost', f'+SI:localuser:{self._xhost_principal}'],
            check=False,
            log_key=log_key or 'sim',
            on_finished=lambda _cp: granted(),
            on_error=lambda _exc: granted(),
        )
        return True

    def _revoke_x(self, source: str | None = None, *, log_key: str | None = None):
        if source is None:
            if not self._xhost_sources:
                return
            self._xhost_sources.clear()
            principal = self._xhost_principal or 'root'
            self._sp_run_async(
                ['xhost', f'-SI:localuser:{principal}'],
                check=False,
                log_key=log_key or 'sim',
            )
            self._xhost_principal = None
            return
        if source not in self._xhost_sources:
            return
        self._xhost_sources.remove(source)
        if not self._xhost_sources:
            principal = self._xhost_principal or 'root'
            self._sp_run_async(
                ['xhost', f'-SI:localuser:{principal}'],
                check=False,
                log_key=log_key or 'sim',
            )
            self._xhost_principal = None

    def _claim_xhost(
        self,
        tab: ProcessTab,
        token: str,
        *,
        log_key: str | None = None,
        on_finished: Callable[[], None] | None = None,
    ):
        self._arm_managed_window_attention_suppression()
        claimed = self._grant_x(
            token,
            log_key=log_key or tab.key,
            on_finished=on_finished,
        )
        tab.xhost_token = token if claimed else None

    def _arm_managed_window_attention_suppression(self) -> None:
        """Suppress shell attention banners while container windows appear."""
        manager = getattr(self, '_window_layout_manager', None)
        timer = getattr(self, '_window_attention_timer', None)
        if manager is None or timer is None:
            return
        if self._window_layout_auto_apply:
            manager.rearm_auto_apply()
        if timer.isActive():
            self._window_attention_suppression_deadline = max(
                self._window_attention_suppression_deadline,
                time.monotonic() + 5.0,
            )
            return
        duration_ms = max(5000, int(self._window_layout_delay_ms) + 2000)

        def armed(active: bool) -> None:
            if not active:
                return
            self._window_attention_suppression_deadline = max(
                self._window_attention_suppression_deadline,
                time.monotonic() + (duration_ms / 1000.0),
            )
            self._suppress_managed_window_attention()
            if not timer.isActive():
                timer.start()

        self._async_tasks.submit(
            manager.begin_attention_suppression,
            on_result=armed,
        )

    def _suppress_managed_window_attention(self) -> None:
        """Clear attention on windows created during a GUI launch interval."""
        manager = getattr(self, '_window_layout_manager', None)
        timer = getattr(self, '_window_attention_timer', None)
        if manager is None or timer is None:
            return
        if time.monotonic() >= self._window_attention_suppression_deadline:
            timer.stop()
            manager.end_attention_suppression()
            return
        if self._window_layout_task_active:
            return
        self._window_layout_task_active = True
        self._async_tasks.submit(
            manager.suppress_new_window_attention,
            on_result=lambda _count: setattr(
                self, '_window_layout_task_active', False
            ),
            on_error=lambda _exc: setattr(
                self, '_window_layout_task_active', False
            ),
        )

    def _release_xhost(self, tab: ProcessTab, *, log_key: str | None = None):
        token = getattr(tab, 'xhost_token', None)
        if not token:
            return
        tab.xhost_token = None
        self._revoke_x(token, log_key=log_key or tab.key)

    def is_roscore_running(self) -> bool:
        tab = self.tasks.get('roscore')
        return bool(self._roscore_running_cached or (tab and tab.is_running()))

    def is_sim_running(self) -> bool:
        tab = self.tasks.get('sim')
        return bool(self._sim_running_cached or (tab and tab.is_running()))

    def toggle_roscore(self):
        if self._roscore_stopping:
            return
        if self.is_roscore_running():
            self.shutdown_roscore()
        else:
            if not self._confirm_workspace_mismatch_warning('Roscore'):
                return
            self.bring_up_roscore()

    def toggle_sim(self):
        if self._killing:
            return
        if self.is_sim_running():
            self.shutdown_sim()
        else:
            self.bring_up_sim()

    def _roscore_delay_ms(self) -> int:
        try:
            return max(0, int(self._timers_cfg.get('roscore_start_delay_ms', 1000)))
        except Exception:
            return 1000

    def _ensure_roscore_ready(
        self,
        callback: Callable[[], None],
        *,
        attempt: int = 0,
        allow_autostart: bool = True,
    ):
        if self._remote_master_enabled():
            # No local roscore runs in this mode, and starting it is what
            # normally creates the external "mobipick" Docker network, without
            # which docker compose refuses to run any container ("network
            # mobipick declared as external, but could not be found").
            self._ensure_network(log_key='log', on_finished=callback)
            return

        delay_ms = self._roscore_delay_ms()
        last_start = self._roscore_last_start_ts

        roscore_tab = self.tasks.get('roscore')
        roscore_active = self._roscore_running_cached or (
            roscore_tab.is_running() if roscore_tab else False
        )

        if roscore_active:
            if delay_ms > 0 and last_start is not None:
                elapsed_ms = int((time.monotonic() - last_start) * 1000)
                remaining = delay_ms - elapsed_ms
                if remaining > 0:
                    QTimer.singleShot(
                        remaining,
                        lambda: self._ensure_roscore_ready(
                            callback,
                            attempt=attempt + 1,
                            allow_autostart=allow_autostart,
                        ),
                    )
                    return
            callback()
            return

        if not allow_autostart:
            callback()
            return

        if self._roscore_stopping:
            self._log_info('roscore is shutting down; retrying shortly...')
            QTimer.singleShot(
                delay_ms or 1000,
                lambda: self._ensure_roscore_ready(
                    callback,
                    attempt=attempt + 1,
                    allow_autostart=allow_autostart,
                ),
            )
            return

        self._log_info('roscore not running; starting automatically')
        self.bring_up_roscore()
        QTimer.singleShot(
            delay_ms or 1000,
            lambda: self._ensure_roscore_ready(
                callback,
                attempt=attempt + 1,
                allow_autostart=allow_autostart,
            ),
        )

    def bring_up_roscore(self):
        if self._remote_master_enabled():
            self._log_info(
                'remote ROS master mode is active; local roscore was not '
                'started'
            )
            return
        if self._roscore_stopping:
            return
        self._log_info('starting roscore master')
        self.set_roscore_visual('yellow', 'Starting...', False)

        def start() -> None:
            if self._roscore_stopping:
                return
            tab = self._ensure_tab('roscore', 'Roscore', closable=False)
            tab.container_name = self._roscore_container_name
            exec_id = uuid.uuid4().hex
            tab.exec_id = exec_id
            self._roscore_running_cached = True
            self._roscore_stopping = False
            self._roscore_last_start_ts = time.monotonic()
            self.set_roscore_visual('green', 'Stop Roscore', enabled=True)
            args = [
                'compose', 'run', '--rm', '--name', self._roscore_container_name,
                '--label', f'mobipick.exec={exec_id}', '--label', f'mobipick.tab={tab.key}',
                *self._compose_env_args(container_name=self._roscore_container_name),
                'mobipick_cmd', 'bash', '-lc', self._wrap_line_buffered('roscore')
            ]
            tab.start_program('docker', args)
            self._schedule_host_to_container_copy(tab)
            self._focus_tab('roscore')

        self._ensure_network(log_key='roscore', on_finished=start)

    def shutdown_roscore(self):
        if self._roscore_stopping:
            return
        self._roscore_stopping = True
        self._stop_auto_launch_stack(preserve_host_commands=True)
        self._log_info('stopping roscore master')
        self.set_roscore_visual('yellow', 'Stopping...', enabled=False)

        sim_tab = self.tasks.get('sim')
        sim_running = bool(sim_tab and sim_tab.is_running())
        if not sim_running:
            sim_running = bool(self._sim_running_cached)

        if sim_running:
            self._killing = True
            self.set_toggle_visual('yellow', 'Shutting down...', False)
        else:
            self._killing = False
            self._disable_toggle_preserving_visual('sim', self._get_button_widget('sim'))
        tables_running = 'tables' in self.tasks and self.tasks['tables'].is_running()
        rviz_running = 'rviz' in self.tasks and self.tasks['rviz'].is_running()
        rqt_running = 'rqt' in self.tasks and self.tasks['rqt'].is_running()
        script_running = False
        if self._script_active_tab_key and self._script_active_tab_key in self.tasks:
            script_running = self.tasks[self._script_active_tab_key].is_running()

        if tables_running:
            self.set_tables_visual('yellow', 'Shutting down...', False)
        else:
            self._disable_toggle_preserving_visual('tables', self._get_button_widget('tables'))

        if rviz_running:
            self.set_rviz_visual('yellow', 'Shutting down...', False)
        else:
            self._disable_toggle_preserving_visual('rviz', self._get_button_widget('rviz'))

        if rqt_running:
            self.set_rqt_visual('yellow', 'Shutting down...', False)
        else:
            self._disable_toggle_preserving_visual('rqt', self._get_button_widget('rqt'))

        if script_running:
            self.set_script_visual('yellow', 'Shutting down...', False)
        else:
            self._disable_toggle_preserving_visual('script', self.run_script_button)

        for cfg_key in self._config_button_order:
            cfg = self._config_buttons.get(cfg_key, {})
            running_cfg = getattr(
                self,
                '_active_config_button_configs',
                {},
            ).get(cfg_key, cfg)
            if self._config_runs_on_host(running_cfg):
                continue
            tab_obj = self.tasks.get(cfg_key)
            running = bool(tab_obj and tab_obj.is_running())
            button = self._get_button_widget(cfg_key)
            if running:
                self._set_config_visual(cfg, 'yellow', 'Shutting down...', False)
            else:
                self._disable_toggle_preserving_visual(cfg_key, button)

        if self._terminal_is_active():
            self.stop_terminal()
        else:
            self._disable_toggle_preserving_visual('terminal', self.terminal_button)

        tab = self._ensure_tab('roscore', 'Roscore', closable=False)
        generation = tab.run_generation
        exec_id = tab.exec_id

        pid = tab.pid()
        if pid:
            try:
                os.kill(pid, signal.SIGINT)
                self._append_gui_html(tab.key, '<i>Sent SIGINT to roscore (graceful stop)...</i>')
                self._log_cmd(f'kill -SIGINT {pid}')
            except Exception as e:
                self._append_gui_html(tab.key, f'<i>Failed to send SIGINT: {html.escape(str(e))}</i>')

        def _cleanup():
            if tab.run_generation != generation:
                return
            def _finalize():
                if tab.run_generation != generation:
                    return
                self._roscore_running_cached = False
                self._roscore_stopping = False
                self._roscore_last_start_ts = None
                tab.container_name = None
                tab.exec_id = None
                self.set_roscore_visual('red', 'Start Roscore', enabled=True)
                self._revoke_x()
                self._sim_running_cached = False
                self._killing = False
                self.set_toggle_visual('red', 'Start Sim', enabled=True)
                self.set_tables_visual('red', 'Run Tables Demo', True)
                self.set_rviz_visual('red', 'Start RViz', True)
                self.set_rqt_visual('red', 'Start RQt Tables', True)
                self._reset_config_button_visuals(
                    preserve_running_host_commands=True,
                )
                self._script_active_tab_key = None
                self.set_script_visual('red', 'Run Script', bool(self._script_choices))
                self._terminal_stopping = False
                self._terminal_running_cached = False
                if self._terminal_stream_tab_key and self._terminal_stream_tab_key in self.tasks:
                    self._append_gui_html(self._terminal_stream_tab_key, '<i>Terminal session closed.</i>')
                    self._terminal_stream_tab_key = None
                self.set_terminal_visual('red', 'Open Terminal', True)
                self._update_stop_custom_enabled()
                self._finalize_auto_launch_stop()

            if not hasattr(self, '_sp_run_async'):
                commands = self._docker_stop_if_exists(
                    self._roscore_container_name,
                    tab,
                    exec_id=exec_id,
                    grace_s=0.0,
                )
                commands += self._stop_all_related(
                    tab,
                    exclude={self._roscore_container_name},
                    grace_s=0.0,
                )
                if commands:
                    self._run_command_sequence(
                        commands,
                        on_finished=_finalize,
                        log_key=tab.key,
                    )
                else:
                    _finalize()
                return

            def plan(cp: subprocess.CompletedProcess) -> None:
                if tab.run_generation != generation:
                    return
                commands: list[list[str]] = []
                running_ids: list[str] = []
                for line in (cp.stdout or '').splitlines():
                    parts = line.split('|', 4)
                    if len(parts) != 5:
                        continue
                    cid, name, image, labels, status = parts
                    if name == self._roscore_container_name:
                        running_ids.append(cid)
                    elif self._gui_owns_container(name, labels):
                        if status.lower().startswith('up'):
                            running_ids.append(cid)
                commands.extend(
                    self._container_commands_for_ids(
                        list(dict.fromkeys(running_ids)),
                        grace_s=0.0,
                        include_int=True,
                    )
                )
                clean_exists = self._cleanup_script_available()
                if not self._cleanup_done and clean_exists:
                    self._append_gui_html(
                        tab.key,
                        '<i>Invoking clean.bash for final cleanup...</i>',
                    )
                    commands.append([SCRIPT_CLEAN])
                elif not clean_exists:
                    self._append_gui_html(
                        tab.key,
                        '<i>clean.bash not found or not executable.</i>',
                    )
                if commands:
                    self._run_command_sequence(
                        commands,
                        on_finished=_finalize,
                        log_key=tab.key,
                    )
                else:
                    _finalize()

            self._sp_run_async(
                [
                    'docker', 'ps', '-a', '--format',
                    '{{.ID}}|{{.Names}}|{{.Image}}|{{.Labels}}|{{.Status}}',
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                check=False,
                text=True,
                log_stdout=False,
                log_stderr=False,
                on_finished=plan,
                on_error=lambda _exc: _finalize(),
            )

        delay = int(self._timers_cfg.get('custom_tab_sigint_delay_ms', 1000))
        QTimer.singleShot(delay, _cleanup)

    # event driven bring up
    def bring_up_sim(self):
        if self._remote_master_enabled():
            self._log_info(
                'simulation is disabled while remote ROS master mode is active'
            )
            return
        if self._killing:
            return
        if not self._confirm_workspace_mismatch_warning('Simulation'):
            return
        self.set_toggle_visual('yellow', 'Starting Sim...', False)

        def _start_sim():
            world = self._current_world()
            self._log_info(f'starting simulation stack (world {world})')
            tab = self._ensure_tab('sim', 'Sim', closable=False)
            tab.container_name = self._sim_container_name  # ensure sim tab is addressable
            exec_id = uuid.uuid4().hex
            tab.exec_id = exec_id

            # --use-aliases keeps "mobipick" resolvable for the Gazebo master
            # URI now that the container carries the host's hostname; the RQt
            # identity only reaches the launch's rqt panels because Gazebo and
            # RViz windows are claimed by their own StartupWMClass first.
            args = [
                'compose', 'run', '--rm', '--use-aliases',
                '--name', self._sim_container_name,
                '--label', f'mobipick.exec={exec_id}', '--label', f'mobipick.tab={tab.key}',
                *self._compose_env_args(
                    ogre_glx=True,
                    desktop_entry=RQT_DESKTOP_ID,
                ),
                'mobipick',
                'bash',
                '-lc',
                self._wrap_line_buffered(self._workspace_sim_command()),
            ]
            def start() -> None:
                tab.start_program('docker', args)
                self._schedule_host_to_container_copy(tab)
                self._focus_tab('sim')
                self._sim_running_cached = True
                self._killing = False
                self.set_toggle_visual('green', 'Stop Sim', enabled=True)

            self._claim_xhost(
                tab, 'sim', log_key=tab.key, on_finished=start
            )

        self._ensure_roscore_ready(lambda: self._cleanup_local_master(_start_sim))

    def _graceful_stop_container(
        self,
        name: str | None,
        tab: ProcessTab | None = None,
        exec_id: str | None = None,
        on_finished: Callable[[], None] | None = None,
    ):
        grace = self._shutdown_grace()
        fast_remote_stop = bool(
            self._fast_stop_enabled() and self._remote_master_enabled()
        )
        def resolved(ids: list[str]) -> None:
            commands = self._container_commands_for_ids(
                ids, grace_s=grace, include_int=True
            )
            if not commands:
                if tab:
                    label = name or (exec_id or 'container')
                    self._append_gui_html(
                        tab.key,
                        f'<i>No running container named {html.escape(label)}</i>',
                    )
                if on_finished:
                    on_finished()
                return
            if tab:
                label = name or (exec_id or 'container')
                self._append_gui_html(
                    tab.key, f'<i>docker kill -s INT {html.escape(label)}</i>'
                )
                if grace > 0:
                    self._append_gui_html(
                        tab.key,
                        '<i>waiting up to '
                        f'{grace:g} s for the ROS nodes to unregister from the master...</i>',
                    )
                self._append_gui_html(
                    tab.key,
                    f'<i>{html.escape(self._docker_stop_display(label))}</i>',
                )

            def finished() -> None:
                if on_finished:
                    on_finished()
                if fast_remote_stop:
                    self._offer_remote_ros_cleanup(
                        log_key=(tab.key if tab else 'log')
                    )

            self._run_command_sequence(
                commands,
                log_key=(tab.key if tab else 'log'),
                on_finished=finished,
            )

        self._resolve_container_ids_async(
            name=name,
            exec_id=exec_id,
            on_finished=resolved,
        )

    # event driven shutdown
    def shutdown_sim(self):
        self._log_info('stopping simulation stack')
        self.set_toggle_visual('yellow', 'Shutting down...', enabled=False)
        self._killing = True

        tab = self._ensure_tab('sim', 'Sim', closable=False)
        generation = tab.run_generation
        exec_id = tab.exec_id

        # the container gets the SIGINT while docker compose stays attached,
        # so the tab shows the roslaunch shutdown output until it has exited
        def _fallbacks():
            if tab.run_generation != generation:
                return
            def _finalize():
                if tab.run_generation != generation:
                    return
                self._release_xhost(tab, log_key=tab.key)
                self._reap_detached_client(tab)
                self._sim_running_cached = False
                self._killing = False
                self.set_toggle_visual('red', 'Start Sim', enabled=True)
                tab.exec_id = None
                self._cleanup_local_master(log_key=tab.key)   # a forced stop leaves registrations (#273)

            self._snapshot_local_master(
                lambda: self._graceful_stop_container(
                    self._sim_container_name,
                    tab,
                    exec_id=exec_id,
                    on_finished=_finalize,
                ),
                log_key=tab.key,
            )

        QTimer.singleShot(0, _fallbacks)

    def _collect_container_commands(
        self,
        name: str | None,
        *,
        exec_id: str | None = None,
        log_key: str | None = None,
        include_int: bool = True,
        grace_s: float | None = None,
    ) -> list[list[str]]:
        commands: list[list[str]] = []
        ids = self._resolve_container_ids(name=name, exec_id=exec_id)
        if not ids:
            return commands
        grace = self._ros_shutdown_grace_s if grace_s is None else grace_s
        for cid in ids:
            if include_int:
                commands.extend(self._interrupt_container_cmds(cid))
                if grace > 0:
                    commands.append(
                        self._wait_for_container_exit_cmd(cid, grace)
                    )
            commands.append(self._safe_docker_cmd(*self._docker_stop_args(cid)))
        return commands

    def _container_commands_for_ids(
        self,
        ids: list[str],
        *,
        grace_s: float,
        include_int: bool,
    ) -> list[list[str]]:
        commands: list[list[str]] = []
        for container_id in ids:
            if include_int:
                commands.extend(self._interrupt_container_cmds(container_id))
                if grace_s > 0:
                    commands.append(
                        self._wait_for_container_exit_cmd(container_id, grace_s)
                    )
            commands.append(
                self._safe_docker_cmd(*self._docker_stop_args(container_id))
            )
        return commands

    def _docker_stop_if_exists(
        self,
        name: str | None,
        tab: ProcessTab | None = None,
        exec_id: str | None = None,
        *,
        grace_s: float | None = None,
    ) -> list[list[str]]:
        commands: list[list[str]] = []
        ids = self._resolve_container_ids(name=name, exec_id=exec_id)
        grace = self._ros_shutdown_grace_s if grace_s is None else grace_s
        for cid in ids:
            # the caller has already interrupted the compose client
            if grace > 0:
                commands.append(self._wait_for_container_exit_cmd(cid, grace))
            commands.append(self._safe_docker_cmd(*self._docker_stop_args(cid)))
            if tab:
                stop_cmd = self._docker_stop_display(cid)
                self._append_gui_html(tab.key, f'<i>{html.escape(stop_cmd)}</i>')
        return commands

    def _collect_exit_commands(self) -> list[list[str]]:
        """Return cleanup commands for processes active at shutdown."""
        commands: list[list[str]] = []
        for key in reversed(self._config_button_order):
            tab = self.tasks.get(key)
            if tab is None or not tab.is_running():
                continue
            config = getattr(
                self,
                '_active_config_button_configs',
                {},
            ).get(key, self._config_buttons.get(key, {}))
            stop_command = self._prepared_config_stop_command(config)
            if stop_command:
                commands.append(['bash', '-lc', stop_command])
        # A local-master exit tears down the registry too, so there is no
        # reason to wait for unregister calls. A surviving remote master gets
        # the shorter exit grace unless the user selected fast stop.
        remote_master_enabled = getattr(
            self,
            '_remote_master_enabled',
            lambda: False,
        )()
        exit_grace = self._shutdown_grace(
            stopping_local_roscore=not remote_master_enabled,
            exiting=True,
        )
        commands += self._collect_container_commands(
            self._sim_container_name,
            log_key='log',
            grace_s=exit_grace,
        )
        commands += self._stop_all_related(None, grace_s=exit_grace)
        if not self._cleanup_done and self._cleanup_script_available():
            commands.append([SCRIPT_CLEAN])
        return commands

    def _collect_exit_commands_async(
        self, callback: Callable[[list[list[str]]], None]
    ) -> None:
        """Build shutdown commands without consulting Docker on the UI thread."""
        commands: list[list[str]] = []
        for key in reversed(self._config_button_order):
            tab = self.tasks.get(key)
            if tab is None or not tab.is_running():
                continue
            config = getattr(
                self,
                '_active_config_button_configs',
                {},
            ).get(key, self._config_buttons.get(key, {}))
            stop_command = self._prepared_config_stop_command(config)
            if stop_command:
                commands.append(['bash', '-lc', stop_command])

        remote_master_enabled = getattr(
            self,
            '_remote_master_enabled',
            lambda: False,
        )()
        exit_grace = self._shutdown_grace(
            stopping_local_roscore=not remote_master_enabled,
            exiting=True,
        )

        def finish_with_cleanup(planned: list[list[str]]) -> None:
            if not self._cleanup_done and self._cleanup_script_available():
                planned.append([SCRIPT_CLEAN])
            callback(planned)

        def resolved(cp: subprocess.CompletedProcess) -> None:
            running_ids: list[str] = []
            for line in (cp.stdout or '').splitlines():
                parts = line.split('|', 4)
                if len(parts) != 5:
                    continue
                cid, name, image, labels, status = parts
                if not status.lower().startswith('up'):
                    continue
                if name == self._sim_container_name or self._gui_owns_container(name, labels):
                    running_ids.append(cid)
            planned = list(commands)
            planned.extend(
                self._container_commands_for_ids(
                    list(dict.fromkeys(running_ids)),
                    grace_s=exit_grace,
                    include_int=True,
                )
            )
            finish_with_cleanup(planned)

        self._sp_run_async(
            [
                'docker', 'ps', '-a', '--format',
                '{{.ID}}|{{.Names}}|{{.Image}}|{{.Labels}}|{{.Status}}',
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            check=False,
            text=True,
            log_stdout=False,
            log_stderr=False,
            on_finished=resolved,
            on_error=lambda _exc: finish_with_cleanup(list(commands)),
        )

    # Stop all related containers, robust name/image/label pattern matching.
    # Sends INT first for a graceful shutdown of GUIs, then docker stop.
    def _gui_owns_container(self, name: str, labels: str) -> bool:
        """True for a container this GUI started (#300): it carries the GUI's own
        ``mobipick.exec`` label, belongs to the GUI's compose project, or its
        name is listed in ``images.owned_container_names`` or in a profile
        button's ``owned_containers`` (a container the button's own script starts
        without the GUI's labels, stopped also after that script died). A
        container that only runs a Mobipick image or has "mobipick" in its name
        (an agent's or a user's throwaway test container) is not the GUI's to stop."""
        keys: dict[str, str] = {}
        for item in (labels or '').split(','):
            key, _, value = item.strip().partition('=')
            if key:
                keys[key] = value
        if 'mobipick.exec' in keys:
            return True
        project = CONFIG['process']['qprocess_env'].get('COMPOSE_PROJECT_NAME', '')
        if project and keys.get('com.docker.compose.project') == project:
            return True
        if name in (self._images_cfg.get('owned_container_names') or []):
            return True
        return any(
            name in (config.get('owned_containers') or [])
            for config in (getattr(self, '_config_buttons', None) or {}).values()
        )

    def _stop_all_related(
        self,
        tab: ProcessTab | None = None,
        *,
        exclude: set[str] | None = None,
        grace_s: float | None = None,
    ) -> list[list[str]]:
        grace = self._ros_shutdown_grace_s if grace_s is None else grace_s
        commands: list[list[str]] = []
        try:
            cp = self._sp_run(
                ['docker', 'ps', '-a', '--format', '{{.ID}}|{{.Names}}|{{.Image}}|{{.Labels}}|{{.Status}}'],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, check=False, text=True
            )
            matches: list[tuple[str, str, str]] = []  # (id, name, status)
            for ln in cp.stdout.splitlines():
                ln = ln.strip()
                if not ln:
                    continue
                parts = ln.split('|', 4)
                if len(parts) < 5:
                    continue
                cid, cname, cimage, clabels, cstatus = parts
                if exclude and cname in exclude:
                    continue
                if not self._gui_owns_container(cname, clabels):
                    continue
                matches.append((cid, cname, cstatus))

            if not matches:
                if tab:
                    self._append_gui_html(tab.key, '<i>No related containers found.</i>')
                return commands

            running_ids: list[str] = []
            skipped: list[str] = []
            for cid, _, cstatus in matches:
                if cstatus.lower().startswith('up'):
                    running_ids.append(cid)
                else:
                    skipped.append(cid)

            if running_ids:
                if tab:
                    self._append_gui_html(
                        tab.key,
                        f'<i>Sending INT to related containers: {html.escape(" ".join(running_ids))}</i>'
                    )
                for cid in running_ids:
                    commands.extend(self._interrupt_container_cmds(cid))

            if running_ids:
                if tab:
                    self._append_gui_html(
                        tab.key,
                        f'<i>Stopping related containers: {html.escape(" ".join(running_ids))}</i>'
                    )
                for cid in running_ids:
                    if grace > 0:
                        commands.append(
                            self._wait_for_container_exit_cmd(cid, grace)
                        )
                    commands.append(self._safe_docker_cmd(*self._docker_stop_args(cid)))

            if skipped and tab:
                self._append_gui_html(
                    tab.key,
                    f'<i>Skipping already stopped containers: {html.escape(" ".join(skipped))}</i>'
                )
        except Exception as e:
            if tab:
                self._append_gui_html(tab.key, f'<i>Error while stopping related containers: {html.escape(str(e))}</i>')
            else:
                self._console_log(1, f'Error while stopping related containers: {e}')
        return commands

    # optionally keep a manual refresh helper for rare external changes
    def update_sim_status_from_poll(self, force=False):
        if force:
            if getattr(self, '_docker_status_query_pending', False):
                return
            self._docker_status_query_pending = True
            self._sp_run_async(
                ['docker', 'ps', '--format', '{{.Names}}'],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                check=False,
                text=True,
                log_stdout=False,
                log_stderr=False,
                on_finished=self._apply_polled_container_query,
                on_error=lambda _exc: setattr(
                    self, '_docker_status_query_pending', False
                ),
            )
            return

        self._update_roscore_status(force=False, names=None)
        self._update_terminal_status(force=False, names=None)

        if self._killing:
            self.set_toggle_visual('yellow', 'Shutting down...', enabled=False)
            return

        running = self._sim_running_cached or self.tasks['sim'].is_running()
        self._sim_running_cached = running

        self.set_toggle_visual('green', 'Stop Sim', True) if self._sim_running_cached \
            else self.set_toggle_visual('red', 'Start Sim', True)

    def _apply_polled_container_query(
        self, cp: subprocess.CompletedProcess
    ) -> None:
        self._docker_status_query_pending = False
        self._apply_polled_container_names(
            set((cp.stdout or '').strip().splitlines())
        )

    def _apply_polled_container_names(self, names: set[str]) -> None:
        self._update_roscore_status(force=True, names=names)
        self._update_terminal_status(force=True, names=names)
        if self._killing:
            self.set_toggle_visual('yellow', 'Shutting down...', enabled=False)
            return
        sim_tab = self.tasks.get('sim')
        running = self._sim_container_name in names or bool(
            sim_tab and sim_tab.is_running()
        )
        self._sim_running_cached = running
        if running:
            self.set_toggle_visual('green', 'Stop Sim', True)
        else:
            self.set_toggle_visual('red', 'Start Sim', True)

    def _update_roscore_status(self, *, force: bool = False, names: set[str] | None = None):
        if self._roscore_stopping:
            self.set_roscore_visual('yellow', 'Stopping...', enabled=False)
            return

        running = self._roscore_running_cached or self.tasks['roscore'].is_running()
        if force:
            if names is not None:
                running = (self._roscore_container_name in names) or self.tasks['roscore'].is_running()

        if running:
            self._roscore_running_cached = True
            self.set_roscore_visual('green', 'Stop Roscore', enabled=True)
        else:
            self._roscore_running_cached = False
            self.set_roscore_visual('red', 'Start Roscore', enabled=True)

    def _update_terminal_status(self, *, force: bool = False, names: set[str] | None = None):
        if self._terminal_stopping:
            self.set_terminal_visual('yellow', 'Closing Terminal...', False)
            return

        running = self._terminal_proc is not None and self._terminal_proc.state() != QProcess.NotRunning

        if force and names is not None and self._terminal_container_name:
            running = running or (self._terminal_container_name in names)

        self._terminal_running_cached = running

        if running:
            self.set_terminal_visual('green', 'Close Terminal', True)
        else:
            self.set_terminal_visual('red', 'Open Terminal', True)

    def _set_toggle_state(self, key: str, button: QPushButton | None, state: str, text: str, enabled: bool):
        button = button or self._get_button_widget(key)
        if not button:
            previous = self._toggle_states.get(key)
            self._toggle_states[key] = state
            self._track_button_readiness(key, previous, state)
            return
        button.setText(text)
        toggle_cfg = CONFIG['buttons']['sim_toggle']
        states = toggle_cfg['states']
        default_state = states.get('grey', next(iter(states.values())))
        state_cfg = states.get(state, default_state)
        padding = toggle_cfg.get('padding_px', 6)
        disabled_opacity = toggle_cfg.get('disabled_opacity', 0.85)
        bg = state_cfg.get('bg', '#6c757d')
        fg = state_cfg.get('fg', '#ffffff')
        button.setStyleSheet(
            f'QPushButton {{ background-color: {bg}; color: {fg}; border: none; padding: {padding}px; }}'
            f'QPushButton:disabled {{ opacity: {disabled_opacity}; }}'
        )
        button.setEnabled(enabled)
        previous = self._toggle_states.get(key)
        self._toggle_states[key] = state
        if getattr(self, 'remote_control', None) is not None and (
            previous != state or previous is None
        ):
            _emit_remote_event(
                self,
                'button_state',
                key=key,
                state=state,
                previous=previous,
                text=text,
                enabled=bool(enabled),
            )
        self._track_button_readiness(key, previous, state)

    # -- readiness estimates (remote control) ----------------------------

    def button_startup_seconds(self, key: str) -> float | None:
        """Configured startup estimate of a button, from the auto-launch plan."""
        plan = self._launch_plan if isinstance(self._launch_plan, dict) else {}
        for entry in list(plan.get('processes') or []) + list(plan.get('process_settings') or []):
            if isinstance(entry, dict) and str(entry.get('button')) == key:
                try:
                    return max(0.0, float(entry.get('duration_seconds', 0) or 0))
                except (TypeError, ValueError):
                    return None
        return None

    def button_readiness(self, key: str) -> dict:
        """Readiness of a running button according to its startup estimate."""
        startup = self.button_startup_seconds(key)
        running = self._toggle_states.get(key) == 'green'
        started_at = self._button_started_at.get(key)
        ready_at = self._button_ready_at.get(key)
        ready = bool(running and (ready_at is None or time.time() >= ready_at))
        return {
            'startup_seconds': startup,
            'started_at': started_at if running else None,
            'ready_at': ready_at if running else None,
            'ready_in_s': (
                round(max(0.0, ready_at - time.time()), 1)
                if running and ready_at is not None and not ready
                else 0.0 if running else None
            ),
            'ready': ready,
        }

    def _track_button_readiness(self, key: str, previous: str | None, state: str) -> None:
        """Remember when ``key`` was started and emit ``button_ready`` on its estimate."""
        if state == previous:
            return
        if state == 'red' or state == 'grey':
            self._button_started_at.pop(key, None)
            self._button_ready_at.pop(key, None)
            timer = self._button_ready_timers.pop(key, None)
            if timer is not None:
                timer.stop()
                timer.deleteLater()
            return
        if previous in (None, 'red', 'grey'):
            self._button_started_at[key] = time.time()
        if state != 'green':
            return
        started = self._button_started_at.setdefault(key, time.time())
        startup = self.button_startup_seconds(key) or 0.0
        ready_at = started + startup
        self._button_ready_at[key] = ready_at
        delay_ms = int(max(0.0, ready_at - time.time()) * 1000)
        timer = self._button_ready_timers.pop(key, None)
        if timer is not None:
            timer.stop()
            timer.deleteLater()

        def _ready() -> None:
            if self._button_ready_timers.get(key) is timer:
                self._button_ready_timers.pop(key, None)
            if self._toggle_states.get(key) != 'green':
                return
            _emit_remote_event(
                self,
                'button_ready',
                key=key,
                startup_seconds=startup,
                estimated=startup > 0,
            )

        timer = QTimer(self)
        timer.setSingleShot(True)
        timer.timeout.connect(_ready)
        self._button_ready_timers[key] = timer
        timer.start(delay_ms)

    # -- option rules ----------------------------------------------------

    def _load_option_rules(self) -> None:
        """Load the rules file kept beside the workspace button profile."""
        self._option_rules = load_option_rules(
            self._resolved_button_config_path()
        )
        self._option_rules_reported = False
        self._option_groups = load_option_groups(self._resolved_button_config_path())
        self._option_groups_reported = False
        # prefer rules matching at load keep the saved choices of a remembered preset; without one the next
        # build of the dropdowns applies them once, so an older saved config does not silently run a feature off
        self._preferred_rules_matched = None
        # {dropdown: (the user's value, the value a rule moved it to)} for each choice a rule made invalid
        self._rule_overridden: dict[str, tuple[str, str]] = {}
        MainWindow._load_features(self)
        self._prefer_at_load_pending = not getattr(self, '_feature_preset', None)

    def _option_rule_combos(self) -> dict[str, QComboBox]:
        """Dropdowns rules can name: ``world`` and each toolbar argument."""
        combos: dict[str, QComboBox] = {}
        world_combo = getattr(self, 'world_combo', None)
        if world_combo is not None:
            combos['world'] = world_combo
        names = getattr(self, '_generic_arg_names_by_slot', {})
        for slot, widget in getattr(self, '_generic_arg_inputs', {}).items():
            name = str(names.get(slot) or '').strip()
            if name:
                combos.setdefault(name, widget)
        return combos

    def _option_rule_state(self, rules, combos: dict[str, QComboBox]) -> dict:
        """GUI state the rule conditions can read."""
        state: dict = {
            name: combo.currentText().strip()
            for name, combo in combos.items()
        }
        state['remote_master'] = self._remote_master_enabled()
        for key in rules.running_keys():
            state[f'running.{key}'] = self._is_button_running(key)
        return state

    def _start_blocked_reason(self, key: str) -> str | None:
        """Return why the rules forbid starting ``key``; None when allowed."""
        rules = getattr(self, '_option_rules', None)
        if rules is None or not rules.rules or self._is_button_running(key):
            return None
        state = MainWindow._option_rule_state(
            self, rules, MainWindow._option_rule_combos(self)
        )
        return rules.start_blocked(state, key)

    def _auto_launch_blocked_steps(
        self, keys: list[str]
    ) -> list[tuple[str, str]]:
        """Return ``(label, reason)`` for Auto Launch steps the rules block.

        Every step of the run counts as running, so a rule that only waits
        for another step of the same run (such as tables_demo_bringup) does
        not block it; anything else the run needs but never starts does.
        """
        rules = getattr(self, '_option_rules', None)
        if rules is None or not rules.rules:
            return []
        state = MainWindow._option_rule_state(
            self, rules, MainWindow._option_rule_combos(self)
        )
        for key in keys:
            state[f'running.{key}'] = True
        blocked = []
        for key in dict.fromkeys(keys):
            if self._is_button_running(key):
                continue
            reason = rules.start_blocked(state, key)
            if reason is not None:
                label = self._config_buttons.get(key, {}).get('label') or key
                blocked.append((label, reason))
        return blocked

    def _guard_rule_start(self, key: str, *, popup: bool = True) -> bool:
        """Refuse a start the rules block, telling the user why."""
        reason = MainWindow._start_blocked_reason(self, key)
        if reason is None:
            return True
        label = self._config_buttons.get(key, {}).get('label') or key
        self._log_info(f'{label} not started: {reason}')
        if popup:
            MainWindow._show_rule_popup(
                self, f'Cannot start {label}', f'{label} cannot start: {reason}.'
            )
        return False

    def _show_start_reminders(self, key: str) -> None:
        """Pop up the rules' reminders for starting ``key``.

        The start goes ahead. All reminders share one window (see
        ``start_reminders``): a reminder raised while it is open is added to
        it, and each clipboard text gets its own copy button.
        """
        rules = getattr(self, '_option_rules', None)
        if rules is None or not rules.rules:
            return
        state = MainWindow._option_rule_state(
            self, rules, MainWindow._option_rule_combos(self)
        )
        label = self._config_buttons.get(key, {}).get('label') or key
        reminders = rules.start_reminders(state, key)
        if not reminders:
            return
        dialog = getattr(self, '_start_reminder_dialog', None)
        if dialog is None:
            dialog = StartReminderDialog(None)   # top-level: moves independently
            # closing ends it at once (deletion itself is deferred)
            dialog.finished.connect(
                lambda *_: setattr(self, '_start_reminder_dialog', None)
            )
            self._start_reminder_dialog = dialog
        for notice, clipboard in reminders:
            if dialog.add(label, notice, clipboard):
                self._log_info(f'{label} reminder: {notice}')
        dialog.show()
        dialog.raise_()

    def _show_rule_popup(
        self,
        title: str,
        message: str,
        icon: QMessageBox.Icon = QMessageBox.Warning,
    ) -> None:
        """Show a rule notice in its own window, without blocking the event loop."""
        popups.show_box(icon, title, message)

    def _invalid_options(self) -> dict[str, dict[str, str]]:
        """Return ``{dropdown: {option: reason}}`` under the current state."""
        rules = getattr(self, '_option_rules', None)
        if rules is None or not rules.rules:
            return {}
        combos = MainWindow._option_rule_combos(self)
        state = MainWindow._option_rule_state(self, rules, combos)
        choices = {
            name: [combo.itemText(i).strip() for i in range(combo.count())]
            for name, combo in combos.items()
        }
        return rules.invalid_options(state, choices)

    def _disabled_options(self) -> dict[str, str]:
        """Return ``{dropdown: reason}`` for the dropdowns rules grey out now."""
        rules = getattr(self, '_option_rules', None)
        if rules is None or not rules.rules:
            return {}
        combos = MainWindow._option_rule_combos(self)
        return rules.disabled_options(
            MainWindow._option_rule_state(self, rules, combos)
        )

    def _apply_option_rules(self, notify: bool = False) -> None:
        """Grey out invalid dropdown options and move off invalid choices.

        ``notify`` pops up a window for switches the user's own change
        caused; loading and remote-control changes only log them.
        """
        rules = getattr(self, '_option_rules', None)
        if getattr(self, '_applying_option_rules', False):
            return
        if rules is None:
            MainWindow._mark_disabled_args(self, {}, world=False)   # the argument scopes still apply
            return
        if not getattr(self, '_option_rules_reported', True):
            self._option_rules_reported = True
            for error in rules.errors:
                self._append_log_html(
                    '<span style="color:#ff6e6e">'
                    + html.escape(f'option rules {rules.path}: {error}')
                    + '</span>'
                )
            if rules.rules:
                self._log_info(
                    f'loaded {len(rules.rules)} option rule(s) '
                    f'from {rules.path}'
                )
        self._applying_option_rules = True
        switches: list[str] = []
        try:
            switches += MainWindow._apply_preferred_options(self, rules)
            switches += MainWindow._restore_rule_overridden(self)
            # A switch can change what another rule forbids; settle it.
            for _attempt in range(4):
                invalid = MainWindow._invalid_options(self)
                remedies = MainWindow._rule_remedies(self) if invalid else {}
                switched = False
                for name, combo in MainWindow._option_rule_combos(
                    self
                ).items():
                    forbidden = invalid.get(name, {})
                    current = combo.currentText().strip()
                    # careful on-values are greyed out too (the current one stays: a tick in the Features window)
                    careful = {
                        value: reason for value in (combo.itemText(i).strip() for i in range(combo.count()))
                        if value != current and (reason := MainWindow._careful_option_refusal(self, name, value))
                    }
                    careful_remedies = {
                        reason: MainWindow._careful_option_remedy(self, name, value) for value, reason in careful.items()
                    }
                    _mark_invalid_combo_items(combo, {**careful, **forbidden}, {**careful_remedies, **remedies})
                    if current not in forbidden:
                        continue
                    fallback = next(
                        (
                            i
                            for i in range(combo.count())
                            if combo.itemText(i).strip() not in forbidden
                        ),
                        -1,
                    )
                    if fallback < 0:
                        continue
                    combo.setCurrentIndex(fallback)
                    overridden = getattr(self, '_rule_overridden', None)
                    if overridden is not None and name not in overridden:
                        overridden[name] = (current, combo.itemText(fallback).strip())
                    message = (
                        f'{name}={current} is invalid '
                        f'({forbidden[current]}); '
                        f'switched to {combo.itemText(fallback)}'
                    )
                    self._log_info(message)
                    switches.append(message)
                    switched = True
                if not switched:
                    break
            MainWindow._mark_disabled_args(self, MainWindow._disabled_options(self))
        finally:
            self._applying_option_rules = False
        if notify and switches:
            # each switch is logged above; a pop-up listing them all grew taller than the screen
            self._log_info(f'{len(switches)} option(s) changed by the option rules (listed above)')
        MainWindow._refresh_features_controls(self)

    def _restore_rule_overridden(self) -> list[str]:
        """Give each dropdown a rule moved off a choice that choice back once no rule forbids it any more (e.g. the
        sim's AnyGrasp mockup after a real-robot round trip). A dropdown whose value changed while the rule held (the
        user's choice or a ``prefer`` rule) keeps it: only a dropdown still at the value the rule picked goes back."""
        overridden = getattr(self, '_rule_overridden', None)
        if not overridden:
            return []
        combos = MainWindow._option_rule_combos(self)
        invalid = MainWindow._invalid_options(self)
        switches: list[str] = []
        for name, (value, forced) in list(overridden.items()):
            combo = combos.get(name)
            if combo is None or combo.currentText().strip() != forced:
                del overridden[name]
                continue
            if value in invalid.get(name, {}):
                continue
            del overridden[name]
            position = combo.findText(value)
            if position < 0:
                continue
            combo.setCurrentIndex(position)
            message = f'{name}={forced} switched back to {value} (the rule that forbade {value} no longer applies)'
            self._log_info(message)
            switches.append(message)
        return switches

    def _apply_preferred_options(self, rules) -> list[str]:
        """Move dropdowns to the values of ``prefer`` rules that started to match since the last evaluation."""
        combos = MainWindow._option_rule_combos(self)
        matched = rules.preferred_values(
            MainWindow._option_rule_state(self, rules, combos)
        )
        before = getattr(self, '_preferred_rules_matched', None)
        self._preferred_rules_matched = set(matched)
        if before is None:
            return []
        switches: list[str] = []
        for index, (values, reason) in matched.items():
            if index in before:
                continue
            for name, value in values.items():
                combo = combos.get(name)
                if combo is None or combo.currentText().strip() == value:
                    continue
                position = combo.findText(value)
                if position < 0:
                    continue
                previous = combo.currentText().strip()
                combo.setCurrentIndex(position)
                message = f'{name}={previous} switched to {value} ({reason})'
                self._log_info(message)
                switches.append(message)
        return switches

    def _apply_preferred_at_load(self) -> None:
        """Once after a load without a remembered preset: move the saved choices to the matching ``prefer`` values."""
        if not getattr(self, '_prefer_at_load_pending', False):
            return
        self._prefer_at_load_pending = False
        combos = MainWindow._option_rule_combos(self)
        for name, values in MainWindow._against_preferred(self).items():
            combo = combos[name]
            position = combo.findText(values['value'])
            if position < 0:
                continue
            combo.setCurrentIndex(position)
            self._log_info(
                f'{name}={values["current"]} switched to {values["value"]} '
                f'(no preset remembered; {values["reason"]})'
            )

    def _against_preferred(self) -> dict[str, dict[str, str]]:
        """Return ``{dropdown: {value, current, reason}}`` for dropdowns set against a matching ``prefer`` rule."""
        rules = getattr(self, '_option_rules', None)
        if rules is None or not rules.rules:
            return {}
        combos = MainWindow._option_rule_combos(self)
        result: dict[str, dict[str, str]] = {}
        matched = rules.preferred_values(MainWindow._option_rule_state(self, rules, combos))
        for values, reason in matched.values():
            for name, value in values.items():
                combo = combos.get(name)
                current = combo.currentText().strip() if combo is not None else value
                if current != value:
                    result.setdefault(name, {'value': value, 'current': current, 'reason': reason})
        return result

    # -- generic toolbar arguments (remote control) ----------------------

    def generic_args(self) -> list[dict]:
        """Toolbar argument dropdowns: name, current value, options, buttons they apply to."""
        inputs = getattr(self, '_generic_arg_inputs', {})
        names = getattr(self, '_generic_arg_names_by_slot', {})
        descriptions = getattr(self, '_generic_arg_descriptions', {})
        value_descriptions = getattr(
            self, '_generic_arg_value_descriptions', {}
        )
        invalid = MainWindow._invalid_options(self)
        disabled = MainWindow._disabled_options(self)
        against = MainWindow._against_preferred(self)
        entries: list[dict] = []
        for slot in GENERIC_BUTTON_ARG_SLOTS:
            widget = inputs.get(slot)
            name = str(names.get(slot) or '').strip()
            if widget is None or not name:
                continue
            entries.append(
                {
                    'slot': slot,
                    'name': name,
                    'scope': MainWindow._arg_scope(self, slot),
                    'description': descriptions.get(slot, ''),
                    'option_descriptions': value_descriptions.get(slot, {}),
                    'value': widget.currentText().strip(),
                    'options': [widget.itemText(i) for i in range(widget.count())],
                    'invalid': invalid.get(name, {}),
                    # an argument whose scope is off (sim only on the real robot, real only in the sim): that first
                    'disabled': MainWindow._arg_disabled_reason(self, slot, disabled.get(name, ''), '; '),
                    'against_prefer': against.get(name, {}),
                    'buttons': [
                        key
                        for key, config in self._config_buttons.items()
                        if config.get(f'arg_{slot}_applies')
                        and str(config.get(f'arg_{slot}_name') or '').strip() == name
                    ],
                }
            )
        world_combo = getattr(self, 'world_combo', None)
        if world_combo is not None:
            entries.append(
                {
                    'slot': 'world',
                    'name': 'world',
                    'description': world_combo.toolTip(),
                    'value': self._current_world(),
                    'options': [world_combo.itemText(i) for i in range(world_combo.count())],
                    'invalid': invalid.get('world', {}),
                    'disabled': disabled.get('world', ''),
                    'buttons': sorted(
                        key
                        for key, config in self._config_buttons.items()
                        if config.get('world_arg_name')
                    ) + ['sim'],
                }
            )
        return entries

    def button_args(self, key: str) -> dict[str, str]:
        """Argument name -> current value for the arguments ``key`` receives (without those whose scope is off, which
        its command leaves off)."""
        config = self._config_buttons.get(key, {})
        values: dict[str, str] = {}
        inputs = getattr(self, '_generic_arg_inputs', {})
        for slot in GENERIC_BUTTON_ARG_SLOTS:
            if not config.get(f'arg_{slot}_applies') or MainWindow._scope_arg_off(self, slot, config):
                continue
            name = str(config.get(f'arg_{slot}_name') or '').strip()
            widget = inputs.get(slot)
            if name and widget is not None:
                values[name] = widget.currentText().strip()
        return values

    def set_generic_args(self, values: dict) -> list[dict]:
        """Select toolbar argument values by name; raises ValueError on unknown input and, on a remote ROS master, on a
        value that switches a careful feature on (only a tick in the Features window does that there). Nothing is
        selected when one value is refused."""
        entries = {entry['name']: entry for entry in self.generic_args()}
        inputs = getattr(self, '_generic_arg_inputs', {})
        for name, value in dict(values or {}).items():
            entry = entries.get(str(name))
            text = str(value).strip()
            careful = '' if entry is None or entry['value'] == text else (
                MainWindow._careful_option_refusal(self, str(name), text))
            if careful:
                raise ValueError(careful)
        for name, value in dict(values or {}).items():
            entry = entries.get(str(name))
            if entry is None:
                raise ValueError(
                    f'unknown argument {name!r}; known: {", ".join(entries) or "none"}'
                )
            text = str(value).strip()
            if entry['disabled']:
                raise ValueError(f'{name} is disabled: {entry["disabled"]}')
            if text not in entry['options']:
                raise ValueError(
                    f'{name!r} accepts {entry["options"]}, not {text!r}'
                )
            if text in entry['invalid']:
                raise ValueError(
                    f'{name}={text} is invalid: {entry["invalid"][text]}'
                )
            if entry['slot'] == 'world':
                combo = self.world_combo
                combo.setCurrentIndex(entry['options'].index(text))
            else:
                inputs[entry['slot']].setCurrentIndex(entry['options'].index(text))
            self._log_info(f'remote control: set {name}={text}')
        self._apply_option_rules()
        return self.generic_args()

    def _careful_option_refusal(self, name: str, value: str) -> str:
        """Why ``name=value`` may not be chosen directly on a remote ROS master: it is the value a careful feature or
        mode sets, and on the real robot careful features stay off unless ticked in the Features window, which asks
        first; '' when the value may be chosen."""
        features = getattr(self, '_features', None)
        if not features or not self._remote_master_enabled():
            return ''
        label = MainWindow._careful_owner_label(self, name, value)
        if not label:
            return ''
        return (f'{name}={value} switches on the careful feature "{label}": on the real robot careful features stay '
                'off; only a tick in the Features window (it asks first) switches one on')

    def _careful_owner_label(self, name: str, value: str) -> str:
        """The label of the careful feature or mode that sets ``name=value``, '' when none does."""
        features = getattr(self, '_features', None)
        owner = feature_sets.careful_option_values(features, set()).get((name, value)) if features else None
        if owner is None:
            return ''
        feature = features.features.get(owner)
        return feature.label if feature is not None else next(
            (mode.label for modes in features.modes.values() for key, mode in modes.items() if key == owner), owner)

    def _careful_option_remedy(self, name: str, value: str) -> str:
        """What gets a careful value back on the real robot: its feature's tick in the Features window."""
        label = MainWindow._careful_owner_label(self, name, value)
        return f'tick "{label}" in the Features window (it asks first)' if label else ''

    def _switch_careful_off(self) -> list[str]:
        """On the switch to the real robot: every option a careful feature or mode set (e.g. carried over from the sim)
        goes to its off value, each logged, plus one summary line; no pop-up (off is the safe state, and a list of them
        grew taller than the screen). A tick in the Features window switches one on again there. Returns the
        messages."""
        features = getattr(self, '_features', None)
        if not features:
            return []
        entries = {entry['name']: entry for entry in self.generic_args()}
        inputs = getattr(self, '_generic_arg_inputs', {})
        values = {name: entry['value'] for name, entry in entries.items()}
        messages: list[str] = []
        for name, (off, owner) in sorted(feature_sets.careful_off_values(features, values).items()):
            entry = entries[name]
            if entry['slot'] == 'world' or off not in entry['options']:
                continue
            inputs[entry['slot']].setCurrentIndex(entry['options'].index(off))
            messages.append(f'{name}={values[name]} switched to {off} (careful: {owner})')
        for message in messages:
            self._log_info(f'real robot: {message}')
        if messages:
            self._log_info(f'{len(messages)} careful option(s) switched off for the real robot; a tick in the Features '
                           'window (it asks first) switches one on again')
        return messages

    def _careful_still_on(self, *, world: bool = False) -> list[str]:
        """``name=value (careful: owner)`` for every option whose current value a careful feature or mode sets, e.g.
        one whose off value is not in its dropdown or one without an off value: the switch to the real robot could
        not turn it off. ``world`` picks the world selector alone instead of the other options (the careful switch
        never moves the world)."""
        features = getattr(self, '_features', None)
        if not features:
            return []
        owners = feature_sets.careful_option_values(features, set())
        return [f'{entry["name"]}={entry["value"]} (careful: {owner})' for entry in self.generic_args()
                if (entry['slot'] == 'world') == world
                and (owner := owners.get((entry['name'], str(entry['value'])))) is not None]

    def _warn_careful_still_on(self) -> list[str]:
        """After the switch to the real robot: log every careful value that is still on and, when an option other
        than the world is one, say so in a short pop-up (the names are in the log; the world is logged only).
        Returns the options counted in the pop-up."""
        still_on = MainWindow._careful_still_on(self)
        for line in still_on + MainWindow._careful_still_on(self, world=True):
            self._log_info(f'real robot: careful value still on: {line}')
        if still_on:
            count = len(still_on)
            MainWindow._show_careful_notice(
                self, f'{count} careful option{"s are" if count > 1 else " is"} still ON for the real robot. '
                      'Names are in the log.')
        return still_on

    def _show_careful_notice(self, text: str) -> None:
        """Show a short careful-feature note in a top-level window without a parent: it moves independently of the
        main window and blocks nothing. A note still open from an earlier switch is replaced."""
        old = getattr(self, '_careful_notice', None)
        if old is not None:
            try:
                old.close()
            except RuntimeError:   # already deleted (WA_DeleteOnClose)
                pass
        box = QMessageBox(QMessageBox.Warning, 'Careful feature on the real robot', text, QMessageBox.Ok, None)
        box.setWindowModality(Qt.NonModal)
        box.setAttribute(Qt.WA_DeleteOnClose)
        self._careful_notice = box
        box.show()

    # -- features and presets (Features dialog, remote control) ----------

    def _load_features(self) -> None:
        """Load the features file and the presets that belong to the button profile."""
        profile = self._resolved_button_config_path()
        self._features = feature_sets.load_features(profile)
        self._feature_presets: dict = {}
        errors = list(self._features.errors)
        if self._features:
            self._feature_presets, preset_errors = feature_sets.load_presets(
                profile, MainWindow._user_presets_dir(self)
            )
            errors += preset_errors
            for preset in self._feature_presets.values():
                errors += [
                    f'preset {preset.name}: {problem}'
                    for problem in feature_sets.preset_problems(self._features, preset)
                ]
            self._log_info(
                f'loaded {len(self._features.features)} feature(s) and '
                f'{len(self._feature_presets)} preset(s) from {self._features.path}'
            )
        for error in errors:
            self._append_log_html(
                '<span style="color:#ff6e6e">' + html.escape(f'features: {error}') + '</span>'
            )
        if not hasattr(self, '_feature_preset'):
            saved = getattr(self, '_saved_selections', {}) or {}
            self._feature_preset = str(saved.get('feature_preset') or '').strip() or None
        MainWindow._refresh_features_controls(self)

    def _user_presets_dir(self) -> Path:
        profile = self._resolved_button_config_path()
        return FEATURE_PRESET_DIR / (Path(profile).stem if profile else 'default')

    def _refresh_features_controls(self) -> None:
        available = bool(getattr(self, '_features', None))
        for name in ('features_button', '_advanced_features_button'):
            widget = getattr(self, name, None)
            if widget is not None:
                widget.setVisible(available)
        label = getattr(self, '_advanced_preset_label', None)
        if label is not None:
            lines = [MainWindow._preset_difference_text(self) if available else '']
            against = MainWindow._against_preferred(self)
            if against:
                listed = ', '.join(
                    f'{name}={values["current"]} (default {values["value"]}: {values["reason"]})'
                    for name, values in sorted(against.items()))
                lines.append(f'{len(against)} option(s) set against their default here: {listed}.')
            text = '\n'.join(line for line in lines if line)
            label.setText(text)
            label.setVisible(bool(text))

    def _feature_option_values(self) -> dict[str, str]:
        return {entry['name']: entry['value'] for entry in self.generic_args()}

    def _preset_differences(self) -> dict[str, dict[str, str]]:
        """option -> {preset, current} where the arguments differ from the loaded preset"""
        preset = getattr(self, '_feature_presets', {}).get(getattr(self, '_feature_preset', None) or '')
        if preset is None:
            return {}
        current = MainWindow._feature_option_values(self)
        wanted = feature_sets.preset_values(self._features, preset)
        return {
            name: {'preset': value, 'current': current[name]}
            for name, value in wanted.items()
            if name in current and current[name] != value
        }

    def _preset_difference_text(self) -> str:
        name = getattr(self, '_feature_preset', None)
        if not name:
            return ''
        differs = MainWindow._preset_differences(self)
        if not differs:
            return f'Preset {name}: every option as the preset sets it.'
        listed = ', '.join(f'{option}={values["current"]}' for option, values in sorted(differs.items()))
        return f'Preset {name}: {len(differs)} option(s) differ from the preset: {listed}.'

    def feature_status(self) -> dict:
        """The features, the current selection, the presets and what differs (Features dialog, GET /features)."""
        features = getattr(self, '_features', None)
        if not features:
            return {'available': False, 'path': None, 'errors': list(getattr(features, 'errors', []) or [])}
        values = MainWindow._feature_option_values(self)
        selection, mixed = feature_sets.current_selection(features, values, sim=not self._remote_master_enabled())
        missing = feature_sets.missing_options(features, set(values))
        invalid = MainWindow._invalid_options(self)
        real = self._remote_master_enabled()

        def refused(wanted: dict[str, str]) -> dict[str, str]:
            return {name: invalid[name][value] for name, value in wanted.items()
                    if value in invalid.get(name, {})}

        scope_off = MainWindow._scope_off_arg_names(self)
        rule_remedies = MainWindow._rule_remedies(self) if invalid else {}

        def remedy(missing_names: list, refusals: dict[str, str], scope: str) -> str:
            # what gets a greyed-out member back, in the order the dialog's note names the cause
            if missing_names:
                return 'pick a workspace whose button profile has these options'
            if scope:
                return SCOPE_OFF_REMEDIES[MainWindow._off_scope(self)]
            return ' and '.join(dict.fromkeys(filter(None, (rule_remedies.get(r, '') for r in refusals.values()))))

        def scope_reason(feature) -> str:
            # every option of the feature is left off on this target (e.g. all sim only on the real robot)
            names = set(feature.on) | set(feature.off)
            return next(iter(scope_off.values())) if names and names <= set(scope_off) else ''

        groups = []
        for group in features.groups:
            if group.kind == 'modes':
                members = [{
                    'key': mode.key, 'label': mode.label, 'class': mode.cls, 'default': mode.default,
                    'sim_default': mode.sim_default,
                    'on': selection.modes.get(group.key) == mode.key, 'sets': dict(mode.sets),
                    'missing': missing.get(mode.key, []), 'refused': refused(mode.sets),
                    'pending': dict(mode.pending), 'pending_on': mode.pending_on,
                    'remedy': remedy(missing.get(mode.key, []), refused(mode.sets), ''),
                } for mode in features.modes[group.key].values()]
            else:
                members = [{
                    'key': feature.key, 'label': feature.label, 'class': feature.cls,
                    'description': feature.description, 'parent': feature.parent,
                    'on': key in selection.features_on, 'mixed': mixed.get(key, ''),
                    'set_on': dict(feature.on), 'set_off': dict(feature.off),
                    'missing': missing.get(key, []), 'refused': refused(feature.on),
                    'scope_off': scope_reason(feature),
                    'remedy': remedy(missing.get(key, []), refused(feature.on), scope_reason(feature)),
                } for key, feature in ((k, features.features[k]) for k in group.members)]
            groups.append({'key': group.key, 'name': group.name, 'kind': group.kind,
                           'description': group.description, 'mixed': mixed.get(group.key, ''),
                           'members': members})
        return {
            'available': True,
            'path': str(features.path),
            'errors': list(features.errors),
            'target': 'real' if real else 'sim',
            'preset': getattr(self, '_feature_preset', None),
            'differs': MainWindow._preset_differences(self),
            'presets': [
                {'name': preset.name, 'description': preset.description, 'target': preset.target,
                 'user': preset.user, 'path': str(preset.path) if preset.path else None}
                for preset in getattr(self, '_feature_presets', {}).values()
            ],
            'groups': groups,
        }

    def apply_feature_selection(
        self,
        selection,
        *,
        options: dict | None = None,
        preset: str | None = None,
        ticked_careful=(),
        source: str = 'Features dialog',
        keep_names=(),
    ) -> dict:
        """Select the argument values of a feature selection (every mode group, every feature on or off) plus plain
        ``options``. On a remote ROS master careful features and modes stay off unless ``ticked_careful`` names them:
        only the Features dialog passes it, with the keys the user confirmed there by a tick; the gate also holds for
        the plain options (a preset's or the remote API's), which cannot set a value an unticked careful one sets.
        Values the profile lacks, the rules refuse or a disabled dropdown keeps are reported, not raised.
        ``keep_names``: dropdowns this call leaves as they are (the remote control passes the names an agent's start
        sets itself); a value for one that differs from its dropdown is reported in ``ignored_args``."""
        features = self._features
        careful_off: list[str] = []
        remote = self._remote_master_enabled()
        if remote:
            selection, careful_off = feature_sets.without_careful(features, selection, set(ticked_careful))
        gated = feature_sets.selection_values(features, selection)
        values = dict(gated)
        values.update({str(name): str(value) for name, value in dict(options or {}).items()})
        refused: dict[str, dict[str, str]] = {}
        if remote:
            # the final values, plain options included: an option must not switch an unticked careful one back on
            values, refused = feature_sets.gate_careful_options(features, values, gated, set(ticked_careful))
        entries = {entry['name']: entry for entry in self.generic_args()}
        inputs = getattr(self, '_generic_arg_inputs', {})
        ignored = {name: values.pop(name) for name in keep_names if name in values}
        ignored = {name: value for name, value in ignored.items() if entries.get(name, {}).get('value') != value}
        applied: dict[str, str] = {}
        missing: list[str] = []
        for name, value in values.items():
            entry = entries.get(name)
            if entry is None:
                missing.append(name)
                continue
            if entry['value'] == value:
                continue
            reason = (
                f'disabled: {entry["disabled"]}' if entry['disabled']
                else '' if value in entry['options'] else f'not one of {entry["options"]}'
            ) or entry['invalid'].get(value, '')
            if reason:
                refused[name] = {'value': value, 'reason': reason}
                continue
            combo = self.world_combo if entry['slot'] == 'world' else inputs[entry['slot']]
            combo.setCurrentIndex(entry['options'].index(value))
            applied[name] = value
        self._apply_option_rules()
        after = MainWindow._feature_option_values(self)
        for name, value in applied.items():
            if after.get(name) != value:
                refused[name] = {'value': value, 'reason': f'the option rules switched it to {after.get(name)}'}
        self._feature_preset = preset
        refused_text = ', '.join(f"{n}={r['value']} ({r['reason']})" for n, r in refused.items())
        summary = (
            f'{source}: {"preset " + preset if preset else "features"} set {len(applied)} option(s)'
            + (f', refused {refused_text}' if refused else '')
            + (f', careful kept off on the real robot: {", ".join(careful_off)}' if careful_off else '')
            + (f', not in this profile: {", ".join(missing)}' if missing else '')
            + (f', left as the user chose (an agent\'s start sets it itself): '
               f'{", ".join(f"{n}={v}" for n, v in ignored.items())}' if ignored else '')
        )
        self._log_info(summary)
        MainWindow._refresh_features_controls(self)
        return {'preset': preset, 'applied': applied, 'refused': refused, 'missing': missing,
                'careful_kept_off': careful_off, 'ignored_args': ignored, 'summary': summary}

    def load_feature_preset(self, name: str, *, source: str = 'Features dialog', keep_names=()) -> dict:
        """Apply a preset by name; on a remote ROS master its careful features and modes stay off (a tick in the
        Features dialog is the only way to switch one on there). ``keep_names``: as in apply_feature_selection."""
        preset = getattr(self, '_feature_presets', {}).get(name)
        if preset is None:
            raise ValueError(
                f'unknown preset {name!r}; known: {", ".join(sorted(getattr(self, "_feature_presets", {}))) or "none"}'
            )
        report = MainWindow.apply_feature_selection(
            self,
            feature_sets.selection_of(self._features, preset),
            options=preset.options,
            preset=name,
            source=source,
            keep_names=keep_names,
        )
        target = 'real' if self._remote_master_enabled() else 'sim'
        report['target_mismatch'] = (
            f'preset {name} is for the {preset.target}, the GUI is on the {target}'
            if preset.target != target else ''
        )
        if report['target_mismatch']:
            self._log_info(report['target_mismatch'])
        return report

    def save_feature_preset(self, name: str, description: str = '', selection=None, options=None) -> dict:
        """Save the current (or given) selection as the user's preset ``name``."""
        features = self._features
        if selection is None:
            selection, _mixed = feature_sets.current_selection(features, MainWindow._feature_option_values(self),
                                                               sim=not self._remote_master_enabled())
        preset = feature_sets.Preset(
            name=name.strip(),
            description=description.strip(),
            target='real' if self._remote_master_enabled() else 'sim',
            modes=dict(selection.modes),
            features_on=tuple(sorted(selection.features_on)),
            options=dict(options or {}),
        )
        path = feature_sets.save_preset(preset, MainWindow._user_presets_dir(self))
        self._feature_presets[preset.name] = preset
        self._feature_preset = preset.name
        self._log_info(f'saved preset {preset.name} to {path}')
        MainWindow._refresh_features_controls(self)
        return {'name': preset.name, 'path': str(path)}

    def _show_features_dialog(self) -> None:
        if not getattr(self, '_features', None):
            return
        dialog = getattr(self, '_features_dialog', None)
        if dialog is None:
            dialog = FeaturesDialog(self)
            self._features_dialog = dialog
        dialog.refresh()
        dialog.show()
        dialog.raise_()

    def _apply_features_and_auto_launch(self) -> None:
        if self._toggle_states.get('auto_launch') == 'green':
            return
        self._on_auto_launch_toggle_clicked()

    def _disable_toggle_preserving_visual(self, key: str, button: QPushButton | None):
        current_state = self._toggle_states.get(key, 'red')
        current_text = button.text() if button else ''
        self._set_toggle_state(key, button, current_state, current_text, False)

    def set_toggle_visual(self, state: str, text: str, enabled: bool):
        if self._remote_master_enabled():
            self._set_toggle_state(
                'sim',
                self._get_button_widget('sim'),
                'grey',
                'Sim unavailable with remote ROS',
                False,
            )
            return
        self._set_toggle_state('sim', self._get_button_widget('sim'), state, text, enabled)

    def set_roscore_visual(self, state: str, text: str, enabled: bool):
        if self._remote_master_enabled():
            self._set_toggle_state(
                'roscore',
                self.roscore_button,
                'grey',
                'Using Remote Roscore',
                False,
            )
            return
        self._set_toggle_state('roscore', self.roscore_button, state, text, enabled)

    def set_tables_visual(self, state: str, text: str, enabled: bool):
        self._set_toggle_state('tables', self._get_button_widget('tables'), state, text, enabled)

    def set_rviz_visual(self, state: str, text: str, enabled: bool):
        self._set_toggle_state('rviz', self._get_button_widget('rviz'), state, text, enabled)

    def set_rqt_visual(self, state: str, text: str, enabled: bool):
        self._set_toggle_state('rqt', self._get_button_widget('rqt'), state, text, enabled)

    def set_script_visual(self, state: str, text: str, enabled: bool):
        self._set_toggle_state('script', self.run_script_button, state, text, enabled)

    def set_terminal_visual(self, state: str, text: str, enabled: bool):
        self._set_toggle_state('terminal', self.terminal_button, state, text, enabled)

    def set_auto_launch_visual(self, state: str, text: str, enabled: bool):
        self._set_toggle_state('auto_launch', self.auto_launch_button, state, text, enabled)

    def _guard_toggle_action(self, key: str, button: QPushButton | None = None) -> bool:
        if self._toggle_states.get(key) != 'yellow':
            return True
        text = button.text().strip().lower() if button else ''
        if 'shutting' in text or 'stop' in text:
            msg = 'Process is shutting down, please wait.'
        elif 'starting' in text or 'start' in text:
            msg = 'Process is starting, please wait.'
        else:
            msg = 'Process is busy, please wait.'
        popups.information(self, 'Please Wait', msg)
        return False

    # ---------- Buffering control helper ----------
    def _wrap_line_buffered(self, inner: str) -> str:
        # Keep stdout/stderr moving in GUI tabs; color is also forced for
        # non-interactive tools, and PTY-sensitive tools get a wrapper above.
        color_env = (
            'export TERM="${TERM:-xterm-256color}" '
            'FORCE_COLOR=1 CLICOLOR_FORCE=1; '
        )
        return (
            'export PYTHONUNBUFFERED=1 PYTHONIOENCODING=UTF-8; '
            f'{color_env}'
            'if command -v stdbuf >/dev/null 2>&1; then '
            # The command may start with a shell builtin (for example,
            # ``source``) or contain multiple statements. Run the complete
            # program in Bash instead of asking stdbuf to execute its first
            # token as an external command.
            f'stdbuf -oL -eL bash -c {self._sh_quote(inner)}; '
            'else '
            f'{inner}; '
            'fi'
        )

    def _start_program_with_pseudo_terminal(
        self,
        tab: ProcessTab,
        program: str,
        args: list[str],
    ) -> None:
        command = self._fmt_args([program] + args)
        wrapped = (
            'if command -v script >/dev/null 2>&1; then '
            f'script -qefc {self._sh_quote(command)} /dev/null; '
            'else '
            f'{command}; '
            'fi'
        )
        tab.start_shell(wrapped)

    # ---------- Actions ----------

    def toggle_tables_demo(self):
        tab = self.tasks.get('tables')
        if tab is not None and tab.is_running():
            self.stop_tables_demo()
        else:
            self.run_tables_demo()

    def run_tables_demo(self):
        tab = self._ensure_tab('tables', 'Tables Demo', closable=False)
        if tab.is_running():
            self.set_tables_visual('green', 'Stop Tables Demo', True)
            self._focus_tab('tables')
            return

        if not self._confirm_workspace_mismatch_warning('Tables Demo'):
            return
        self.set_tables_visual('yellow', 'Starting Tables Demo...', False)

        def _start_tables():
            self._log_info('launching tables demo container')
            tab = self._ensure_tab('tables', 'Tables Demo', closable=False)
            exec_id = uuid.uuid4().hex
            tab.exec_id = exec_id
            tab.container_name = f'mpcmd-{exec_id[:10]}'
            inner = self._tables_demo_command()
            args = [
                'compose', 'run', '--rm', '--name', tab.container_name,
                '--label', f'mobipick.exec={exec_id}', '--label', f'mobipick.tab={tab.key}',
                *self._compose_env_args(container_name=tab.container_name),
                self._ros_tool_service(),
                'bash',
                '-lc',
                self._wrap_line_buffered(inner),
            ]
            def start() -> None:
                tab.start_program('docker', args)
                self._schedule_host_to_container_copy(tab)
                self.set_tables_visual('green', 'Stop Tables Demo', True)
                self._focus_tab('tables')

            self._claim_xhost(
                tab, 'tables', log_key=tab.key, on_finished=start
            )

        self._ensure_roscore_ready(_start_tables)

    def stop_tables_demo(self):
        tab = self.tasks.get('tables')
        if tab is None or not tab.is_running():
            self.set_tables_visual('red', 'Run Tables Demo', True)
            return
        self.set_tables_visual('yellow', 'Stopping Tables Demo...', False)
        def _on_stopped():
            self._release_xhost(tab, log_key=tab.key)
            self.set_tables_visual('red', 'Run Tables Demo', True)

        self._stop_custom_tab(tab, on_stopped=_on_stopped)

    def toggle_rviz(self):
        tab = self.tasks['rviz']
        if tab.is_running():
            self.stop_rviz()
        else:
            self.open_rviz()

    def open_rviz(self):
        tab = self.tasks['rviz']
        if tab.is_running():
            self.set_rviz_visual('green', 'Stop RViz', True)
            self._focus_tab('rviz')
            return

        if not self._confirm_workspace_mismatch_warning('RViz'):
            return
        self.set_rviz_visual('yellow', 'Starting RViz...', False)

        def _start_rviz():
            self._log_info('starting RViz viewer')
            tab = self._ensure_tab('rviz', 'RViz', closable=False)
            exec_id = uuid.uuid4().hex
            tab.exec_id = exec_id
            tab.container_name = f'mpcmd-{exec_id[:10]}'
            rviz_cmd = self._rviz_command()
            args = [
                'compose', 'run', '--rm', '--name', tab.container_name,
                '--label', f'mobipick.exec={exec_id}', '--label', f'mobipick.tab={tab.key}',
                *self._compose_env_args(
                    container_name=tab.container_name,
                    ogre_glx=True,
                ),
                self._ros_tool_service(),
                'bash',
                '-lc',
                self._wrap_line_buffered(rviz_cmd),
            ]
            def start() -> None:
                tab.start_program('docker', args)
                self._schedule_host_to_container_copy(tab)
                self.set_rviz_visual('green', 'Stop RViz', True)
                self._focus_tab('rviz')

            self._claim_xhost(
                tab, 'rviz', log_key=tab.key, on_finished=start
            )

        self._ensure_roscore_ready(_start_rviz)

    def stop_rviz(self):
        tab = self.tasks['rviz']
        if not tab.is_running():
            self.set_rviz_visual('red', 'Start RViz', True)
            return
        self.set_rviz_visual('yellow', 'Stopping RViz...', False)
        def _on_stopped():
            self._release_xhost(tab, log_key=tab.key)
            self.set_rviz_visual('red', 'Start RViz', True)

        self._stop_custom_tab(tab, on_stopped=_on_stopped)

    def toggle_rqt_tables_demo(self):
        tab = self.tasks.get('rqt')
        if tab is not None and tab.is_running():
            self.stop_rqt_tables_demo()
        else:
            self.open_rqt_tables_demo()

    def open_rqt_tables_demo(self):
        tab = self._ensure_tab('rqt', 'RQt Tables', closable=False)
        if tab.is_running():
            self.set_rqt_visual('green', 'Stop RQt Tables', True)
            self._focus_tab('rqt')
            return

        if not self._confirm_workspace_mismatch_warning('RQt Tables'):
            return
        self.set_rqt_visual('yellow', 'Starting RQt Tables...', False)

        def _start_rqt():
            world = self.world_combo.currentText().strip() or 'moelk_tables'
            self._log_info(f'starting rqt tables demo for {world}')
            tab = self._ensure_tab('rqt', 'RQt Tables', closable=False)
            exec_id = uuid.uuid4().hex
            tab.exec_id = exec_id
            tab.container_name = f'mpcmd-{exec_id[:10]}'
            cmd = self._rqt_tables_command()
            args = [
                'compose', 'run', '--rm', '--name', tab.container_name,
                '--label', f'mobipick.exec={exec_id}', '--label', f'mobipick.tab={tab.key}',
                *self._compose_env_args(
                    container_name=tab.container_name,
                    desktop_entry=RQT_DESKTOP_ID,
                ),
                self._ros_tool_service(),
                'bash',
                '-lc',
                self._wrap_line_buffered(cmd),
            ]
            def start() -> None:
                tab.start_program('docker', args)
                self._schedule_host_to_container_copy(tab)
                self.set_rqt_visual('green', 'Stop RQt Tables', True)
                self._focus_tab('rqt')

            self._claim_xhost(
                tab, 'rqt', log_key=tab.key, on_finished=start
            )

        self._ensure_roscore_ready(_start_rqt)

    def stop_rqt_tables_demo(self):
        tab = self.tasks.get('rqt')
        if tab is None or not tab.is_running():
            self.set_rqt_visual('red', 'Start RQt Tables', True)
            return
        self.set_rqt_visual('yellow', 'Stopping RQt Tables...', False)
        def _on_stopped():
            self._release_xhost(tab, log_key=tab.key)
            self.set_rqt_visual('red', 'Start RQt Tables', True)

        self._stop_custom_tab(tab, on_stopped=_on_stopped)

    def toggle_terminal(self):
        if self._terminal_stopping:
            return
        if self._terminal_is_active():
            self.stop_terminal()
        else:
            self.open_terminal()

    def open_terminal(self):
        if self._terminal_stopping or self._terminal_is_active():
            return
        if not self._confirm_workspace_mismatch_warning('Terminal'):
            return
        self.set_terminal_visual('yellow', 'Starting Terminal...', False)

        def _start_terminal():
            exec_id = uuid.uuid4().hex
            container_name = f"{self._terminal_container_prefix}-{exec_id[:10]}"

            env_overrides = self._terminal_env_overrides()

            command_parts = [
                'docker', 'compose', 'run', '--rm', '--name', container_name,
                '--label', f'mobipick.exec={exec_id}',
                '--label', 'mobipick.role=terminal',
                '--label', 'mobipick.tab=terminal',
                '--user', 'root',
            ]
            env_overrides = dict(env_overrides)
            command_parts.extend(self._compose_env_args(env_overrides, container_name=container_name))
            command_parts.extend(
                [
                    self._ros_tool_service(),
                    'python3',
                    f'{CONTAINER_SCRIPTS_DIR}/enter_host_shell.py',
                    'bash',
                    '--rcfile',
                    f'{CONTAINER_SCRIPTS_DIR}/terminal.bashrc',
                    '-i',
                ]
            )
            command_str = self._fmt_args(command_parts)
            launcher = self._build_terminal_launcher(command_str)
            if not launcher:
                self._append_gui_html('log', '<i>Terminal launcher is not configured properly.</i>')
                self.set_terminal_visual('red', 'Open Terminal', True)
                return

            def start_process() -> None:
                self._terminal_stopping = False
                self._terminal_running_cached = True
                self._terminal_container_name = container_name
                self._terminal_exec_id = exec_id

                proc = QProcess(self)
                proc.setProcessEnvironment(
                    self._build_process_environment(env_overrides)
                )
                proc.setWorkingDirectory(str(self._project_root))
                proc.finished.connect(self._on_terminal_proc_finished)
                proc.errorOccurred.connect(self._on_terminal_proc_error)
                self._terminal_proc = proc

                def started() -> None:
                    if self._terminal_proc is not proc:
                        return
                    self._start_terminal_stream(container_name, exec_id)
                    self._append_gui_html(
                        'log',
                        f'<i>Launching terminal: {html.escape(command_str)}</i>',
                    )
                    self.set_terminal_visual('green', 'Close Terminal', True)

                proc.started.connect(started)
                proc.start(launcher[0], launcher[1:])

            self._grant_x(
                'terminal', log_key='log', on_finished=start_process
            )

        self._ensure_roscore_ready(
            lambda: self._ensure_network(
                log_key='log', on_finished=_start_terminal
            ),
            allow_autostart=False,
        )

    def stop_terminal(self):
        if self._terminal_stopping and self._terminal_proc is None:
            self._finalize_terminal_stop()
            return
        if not self._terminal_is_active() and not self._terminal_container_name:
            self._terminal_running_cached = False
            self.set_terminal_visual('red', 'Open Terminal', True)
            return
        if not self._terminal_stopping:
            self._terminal_stopping = True
            self.set_terminal_visual('yellow', 'Closing Terminal...', False)

        if self._terminal_proc and self._terminal_proc.state() != QProcess.NotRunning:
            proc = self._terminal_proc
            proc.terminate()
            QTimer.singleShot(
                2000, lambda: self._force_kill_terminal_proc(proc)
            )
        else:
            self._finalize_terminal_stop()

        self._cleanup_terminal_container()

    def _force_kill_terminal_proc(self, proc: QProcess):
        if proc is self._terminal_proc and proc.state() != QProcess.NotRunning:
            proc.kill()

    def _finalize_terminal_stop(self):
        self._terminal_running_cached = False
        self._terminal_stopping = False
        self.set_terminal_visual('red', 'Open Terminal', True)

    def _terminal_is_active(self) -> bool:
        if self._terminal_proc and self._terminal_proc.state() != QProcess.NotRunning:
            return True
        return bool(self._terminal_running_cached)

    def _build_terminal_launcher(self, command: str) -> list[str] | None:
        template = (self._terminal_launcher_template or '').strip()
        if not template:
            return None
        try:
            formatted = template.format(title=self._terminal_title, command=command)
        except Exception as exc:
            self._append_gui_html('log', f'<i>Failed to format terminal launcher: {html.escape(str(exc))}</i>')
            return None
        try:
            parts = shlex.split(formatted)
        except ValueError as exc:
            self._append_gui_html('log', f'<i>Invalid terminal launcher command: {html.escape(str(exc))}</i>')
            return None
        if not parts:
            return None
        return self._terminal_launcher_waits(parts)

    @staticmethod
    def _terminal_launcher_waits(parts: list[str]) -> list[str]:
        """The launcher must run until the shell ends: its exit removes the terminal container.

        gnome-terminal hands the window to its server and exits at once unless it gets --wait, so a
        launcher template without it (e.g. an older per-user gui_settings.yaml) gets it added.
        """
        if os.path.basename(parts[0]) != 'gnome-terminal':
            return parts
        options = parts[1:parts.index('--')] if '--' in parts else parts[1:]
        if '--wait' in options:
            return parts
        return [parts[0], '--wait'] + parts[1:]

    def _on_terminal_proc_finished(self, exit_code: int, exit_status):
        if self._terminal_proc:
            self._terminal_proc.deleteLater()
        self._terminal_proc = None
        self._cleanup_terminal_container()
        self._finalize_terminal_stop()

    def _on_terminal_proc_error(self, _error):
        self._append_gui_html('log', '<i>Terminal launcher reported an error.</i>')
        if self._terminal_proc and self._terminal_proc.state() != QProcess.NotRunning:
            self._terminal_proc.kill()
        if self._terminal_proc:
            self._terminal_proc.deleteLater()
        self._terminal_proc = None
        self._cleanup_terminal_container()
        self._terminal_running_cached = False
        self._terminal_stopping = False
        self.set_terminal_visual('red', 'Open Terminal', True)

    def _cleanup_terminal_container(self):
        name = self._terminal_container_name
        if not name:
            return
        self._terminal_container_name = None
        self._terminal_exec_id = None
        self._revoke_x('terminal', log_key='log')
        self._run_command_sequence(
            [['docker', 'stop', name], ['docker', 'rm', name]],
            log_key='log',
        )

    def _start_terminal_stream(self, container_name: str, exec_id: str):
        self._terminal_stream_counter += 1
        key = f'terminal{self._terminal_stream_counter}'
        label = f'Terminal {self._terminal_stream_counter}'
        tab = self._ensure_tab(key, label, closable=True)
        tab.output.clear()
        tab.container_name = container_name
        tab.exec_id = exec_id
        quoted = self._sh_quote(container_name)
        script = (
            f'until docker container inspect {quoted} >/dev/null 2>&1; do '
            'sleep 0.2; '
            'done; '
            f'docker logs -f --tail 0 {quoted}'
        )
        tab.start_program('bash', ['-lc', script])
        self._focus_tab(key)
        self._terminal_stream_tab_key = key

    def run_custom_command(self):
        text = self.command_input.text().strip()
        if not text:
            return
        if not self._confirm_workspace_mismatch_warning('Custom command'):
            return

        def _run_command():
            self._log_info(f'running custom command: {text}')

            key_target = self._select_custom_tab_key()

            tab = self.tasks[key_target]
            exec_id = uuid.uuid4().hex
            tab.exec_id = exec_id
            tab.container_name = f'mpcmd-{exec_id[:10]}'
            wrapped = self._wrap_line_buffered(text)
            args = [
                'compose', 'run', '--rm', '--name', tab.container_name,
                '--label', f'mobipick.exec={exec_id}', '--label', f'mobipick.tab={key_target}',
                *self._compose_env_args(
                    container_name=tab.container_name,
                    desktop_entry=desktop_entry_for_command(text),
                ),
                self._ros_tool_service(), 'bash', '-lc', wrapped
            ]
            def start() -> None:
                tab.start_program('docker', args)
                self._schedule_host_to_container_copy(tab)
                self._focus_tab(key_target)
                self._update_stop_custom_enabled()

            self._claim_xhost(
                tab,
                key_target,
                log_key=tab.key,
                on_finished=start,
            )

        self._ensure_roscore_ready(_run_command)

    # ---------- Interrupt current tab (ctrl+c / SIGINT) ----------

    def stop_custom_process(self):
        key = self._current_tab_key()
        if not key or not key.startswith('custom'):
            key = None
            for candidate, tab_obj in self.tasks.items():
                if candidate.startswith('custom') and tab_obj.is_running():
                    key = candidate
                    break
        if not key or key not in self.tasks:
            self._update_stop_custom_enabled()
            return
        tab = self.tasks[key]
        if not tab.is_running():
            self._update_stop_custom_enabled()
            return

        if key == self._script_active_tab_key:
            self.set_script_visual('yellow', 'Stopping Script...', False)

        self._stop_custom_tab(tab)

    def _stop_custom_tab(
        self,
        tab: ProcessTab,
        *,
        on_stopped: Callable[[], None] | None = None,
        stop_command: str | None = None,
    ):
        container_name = tab.container_name
        exec_id = getattr(tab, 'exec_id', None)
        generation = getattr(tab, 'run_generation', None)

        def same_launch() -> bool:
            if generation is not None:
                return getattr(tab, 'run_generation', None) == generation
            return tab.container_name == container_name and tab.exec_id == exec_id

        # a container command is interrupted inside the container while its
        # docker client stays attached, so the tab keeps streaming the
        # roslaunch shutdown ("killing ...", "shutting down processing
        # monitor...") instead of the client exiting with 130 at once
        container_backed = bool(container_name or exec_id)

        pid = tab.pid()
        if pid and not container_backed:
            try:
                os.kill(pid, signal.SIGINT)
                self._append_gui_html(tab.key, '<i>Sent SIGINT to client (ctrl+c)...</i>')
                self._log_cmd(f'kill -SIGINT {pid}')
            except Exception as e:
                self._append_gui_html(tab.key, f'<i>Failed to SIGINT client: {html.escape(str(e))}</i>')

        if not hasattr(self, '_stopping_tab_keys'):
            self._stopping_tab_keys = set()
        self._stopping_tab_keys.add(tab.key)
        if not hasattr(self, '_stopping_tab_generations'):
            self._stopping_tab_generations = {}
        self._stopping_tab_generations[tab.key] = generation

        def finalize():
            if self._stopping_tab_generations.get(tab.key) == generation:
                self._stopping_tab_generations.pop(tab.key, None)
                self._stopping_tab_keys.discard(tab.key)
            if not same_launch():
                return
            if container_name:
                tab.container_name = None
            tab.exec_id = None
            self._release_xhost(tab, log_key=tab.key)
            if container_backed:
                self._reap_detached_client(tab)
            if on_stopped:
                on_stopped()
            if tab.key in getattr(self, '_config_buttons', {}) and not tab.is_running():
                self._mark_config_button_stopped(tab.key)
            self._update_stop_custom_enabled()

        def _container_sigint_then_stop():
            if not same_launch():
                finalize()
                return
            def stop_container() -> None:
                if not same_launch():
                    finalize()
                    return
                if container_name or exec_id:
                    self._graceful_stop_container(
                        container_name,
                        tab,
                        exec_id=exec_id,
                        on_finished=finalize,
                    )
                else:
                    finalize()

            if stop_command:
                self._sp_run_async(
                    ['bash', '-lc', stop_command],
                    log_key=tab.key,
                    check=False,
                    on_finished=lambda _cp: stop_container(),
                    on_error=lambda _exc: stop_container(),
                )
                return
            if container_name or exec_id:
                stop_container()
            else:
                finalize()

        delay = (
            0 if container_backed
            else int(self._timers_cfg['custom_tab_sigint_delay_ms'])
        )
        QTimer.singleShot(delay, _container_sigint_then_stop)

    def _reap_detached_client(
        self,
        tab: ProcessTab,
        timeout_ms: int = 3000,
    ) -> None:
        """Kill a docker client still attached after its container is gone.

        The client normally exits on its own once the container has stopped;
        this only guards against one that hangs, so the tab and its button
        can never stay busy forever.
        """
        generation = getattr(tab, 'run_generation', None)
        pid = tab.pid() if hasattr(tab, 'pid') else None

        def reap() -> None:
            if generation is not None and tab.run_generation != generation:
                return
            if pid and tab.pid() != pid:
                return
            if not tab.is_running():
                return
            self._append_gui_html(
                tab.key,
                '<i>docker client still attached after its container '
                'stopped, killing it</i>',
            )
            tab.kill()

        QTimer.singleShot(timeout_ms, reap)

    def _is_stopping_tab_run(self, key: str, tab: ProcessTab) -> bool:
        """Whether the pending stop belongs to the tab's current launch."""
        if key not in getattr(self, '_stopping_tab_keys', set()):
            return False
        generations = getattr(self, '_stopping_tab_generations', None)
        return generations is None or generations.get(key) == getattr(
            tab, 'run_generation', None
        )

    # ---------- Output and search ----------

    def clear_current_tab(self):
        widget = self.tabs.currentWidget()
        if isinstance(widget, QTextEdit):
            widget.clear()
            key = self._current_tab_key()
            if key:
                self._last_log_origin.pop(key, None)

    def clear_all_tabs(self):
        for i in range(self.tabs.count()):
            widget = self.tabs.widget(i)
            if isinstance(widget, QTextEdit):
                widget.clear()
        self._last_log_origin.clear()

    def commit_current_tab(self):
        self._log_button_click(self.commit_current_tab_button, 'Commit Current Tab')

        key = self._current_tab_key()
        if not key:
            popups.information(self, 'Commit Current Tab', 'Select a tab before committing its container.')
            return

        tab = self.tasks.get(key)
        if not tab:
            popups.information(self, 'Commit Current Tab', 'The selected tab is unavailable.')
            return

        container_name = getattr(tab, 'container_name', None)
        if not container_name:
            popups.information(self, 'Commit Current Tab', 'The current tab is not associated with a running container.')
            return

        image_ref = (self._selected_image or '').strip()
        if not image_ref:
            popups.information(self, 'Commit Current Tab', 'Choose a target image from the image list before committing.')
            return

        container_ref = container_name

        base_image, base_tag = self._split_image_ref(image_ref)
        if not base_image:
            popups.warning(
                self,
                'Commit Current Tab',
                'Unable to determine the repository for the selected image.',
            )
            return

        display_base_tag = base_tag or 'latest'
        timestamp = datetime.now().strftime('%d-%m-%Y-%H-%M-%S')
        timestamp_tag = f'{display_base_tag}--{timestamp}'

        dialog = QDialog(None)   # top-level: moves independently
        dialog.setWindowTitle('Commit Current Tab')

        layout = QVBoxLayout(dialog)
        intro = QLabel('Choose how you want to create the new image tag:')
        layout.addWidget(intro)

        overwrite_row = QHBoxLayout()
        overwrite_label = QLabel(f'{base_image}:{display_base_tag}')
        overwrite_row.addWidget(overwrite_label)
        overwrite_button = QPushButton('Overwrite existing tag')
        overwrite_row.addWidget(overwrite_button)
        layout.addLayout(overwrite_row)

        timestamp_row = QHBoxLayout()
        timestamp_label = QLabel(f'{base_image}:{timestamp_tag}')
        timestamp_row.addWidget(timestamp_label)
        timestamp_button = QPushButton('Create snapshot (timestamp)')
        timestamp_row.addWidget(timestamp_button)
        layout.addLayout(timestamp_row)

        custom_row = QHBoxLayout()
        custom_image_edit = QLineEdit(base_image)
        custom_tag_prefill = f'{display_base_tag}-' if display_base_tag else ''
        custom_tag_edit = QLineEdit(custom_tag_prefill)
        custom_row.addWidget(custom_image_edit)
        colon_label = QLabel(':')
        colon_label.setAlignment(Qt.AlignCenter)
        custom_row.addWidget(colon_label)
        custom_row.addWidget(custom_tag_edit)
        custom_button = QPushButton('Create snapshot (custom tag)')
        custom_row.addWidget(custom_button)
        layout.addLayout(custom_row)

        buttons_row = QHBoxLayout()
        buttons_row.addStretch(1)
        show_mounts_button = QPushButton('Show Mounts')
        buttons_row.addWidget(show_mounts_button)
        cancel_button = QPushButton('Cancel')
        buttons_row.addWidget(cancel_button)
        layout.addLayout(buttons_row)

        def _run_commit(target_repo: str, target_tag: str):
            repo = (target_repo or '').strip()
            tag = (target_tag or '').strip()
            if not repo:
                popups.warning(dialog, 'Commit Current Tab', 'Image name is required to commit the container.')
                return
            if not tag:
                popups.warning(dialog, 'Commit Current Tab', 'Tag name is required to commit the container.')
                return
            target_ref = f'{repo}:{tag}'
            for control in (overwrite_button, timestamp_button, custom_button):
                control.setEnabled(False)

            def completed(commit_cp: subprocess.CompletedProcess) -> None:
                for control in (overwrite_button, timestamp_button, custom_button):
                    control.setEnabled(True)
                if commit_cp.returncode == 0:
                    message = f'Committed container {container_name} to image {target_ref}.'
                    self._append_gui_html(key, html.escape(message))
                    dialog.accept()
                else:
                    stderr_text = self._decode_output(
                        getattr(commit_cp, 'stderr', '')
                    ).strip()
                    if stderr_text:
                        self._append_gui_html(key, html.escape(stderr_text))
                    popups.warning(
                        dialog,
                        'Commit Current Tab',
                        'Failed to commit the current tab container. '
                        'Check the tab log for details.',
                    )

            self._sp_run_async(
                ['docker', 'commit', container_ref, target_ref],
                log_key=key,
                text=True,
                on_finished=completed,
            )

        def _show_mounts_dialog():
            mounts_dialog = QDialog(None)   # top-level: moves independently
            mounts_dialog.setWindowTitle('Container Mounts')
            mounts_layout = QVBoxLayout(mounts_dialog)
            mounts_text = QTextEdit(mounts_dialog)
            mounts_text.setReadOnly(True)

            mounts_text.setPlainText('Loading mount information...')

            def completed(mounts_cp: subprocess.CompletedProcess) -> None:
                mounts_output = 'No mount information available.'
                if mounts_cp.returncode == 0:
                    data = (mounts_cp.stdout or '').strip()
                    if data:
                        try:
                            mounts = json.loads(data)
                        except json.JSONDecodeError:
                            mounts_output = data
                        else:
                            if isinstance(mounts, list) and mounts:
                                lines = []
                                for mount in mounts:
                                    if isinstance(mount, dict):
                                        details = [
                                            f'{name}: {mount.get(field)}'
                                            for name, field in (
                                                ('Source', 'Source'),
                                                ('Destination', 'Destination'),
                                                ('Mode', 'Mode'),
                                                ('Read/Write', 'RW'),
                                            )
                                            if mount.get(field) not in ('', None)
                                        ]
                                        if details:
                                            lines.append('\n'.join(details))
                                mounts_output = '\n\n'.join(lines) or mounts_output
                else:
                    mounts_output = (
                        self._decode_output(mounts_cp.stderr).strip()
                        or mounts_output
                    )
                mounts_text.setPlainText(mounts_output)

            self._sp_run_async(
                    [
                        'docker',
                        'container',
                        'inspect',
                        '--format',
                        '{{json .Mounts}}',
                        container_ref,
                    ],
                    log_stdout=False,
                    log_stderr=False,
                    text=True,
                    on_finished=completed,
                )
            mounts_layout.addWidget(mounts_text)

            ok_button = QPushButton('OK')
            ok_button.clicked.connect(mounts_dialog.accept)
            ok_row = QHBoxLayout()
            ok_row.addStretch(1)
            ok_row.addWidget(ok_button)
            mounts_layout.addLayout(ok_row)

            mounts_dialog.exec_()

        overwrite_button.clicked.connect(lambda: _run_commit(base_image, display_base_tag))
        timestamp_button.clicked.connect(lambda: _run_commit(base_image, timestamp_tag))
        custom_button.clicked.connect(lambda: _run_commit(custom_image_edit.text(), custom_tag_edit.text()))
        cancel_button.clicked.connect(dialog.reject)
        show_mounts_button.clicked.connect(_show_mounts_dialog)

        dialog.exec_()

    def manage_images(self):
        self._log_button_click(self.manage_images_button, 'Manage Images')

        dialog = QDialog(None)   # top-level: moves independently
        dialog.setWindowTitle('Manage Images')
        dialog.setModal(True)

        layout = QVBoxLayout(dialog)
        intro_label = QLabel(
            'Select the images you would like to remove and click Apply. '
            'Only images that match the configured discovery filters are shown.'
        )
        intro_label.setWordWrap(True)
        layout.addWidget(intro_label)

        status_label = QLabel()
        status_label.setWordWrap(True)
        status_label.setStyleSheet('color: #ff6b6b;')
        status_label.hide()
        layout.addWidget(status_label)

        scroll_area = QScrollArea(dialog)
        scroll_area.setWidgetResizable(True)
        layout.addWidget(scroll_area, 1)

        list_container = QWidget()
        scroll_area.setWidget(list_container)
        list_layout = QVBoxLayout(list_container)
        list_layout.setContentsMargins(0, 0, 0, 0)
        list_layout.setSpacing(6)

        force_checkbox = QCheckBox('Force removal (-f)')
        layout.addWidget(force_checkbox)

        button_row = QHBoxLayout()
        button_row.addStretch(1)
        apply_button = QPushButton('Apply')
        close_button = QPushButton('Close')
        button_row.addWidget(apply_button)
        button_row.addWidget(close_button)
        layout.addLayout(button_row)

        detail_level = self._manage_images_detail_level()
        entries: list[dict[str, object]] = []

        def _format_entry_text(record: dict[str, str]) -> str:
            repo = record.get('Repository', '') or ''
            tag = record.get('Tag', '') or ''
            if not repo and not tag:
                repo, tag = self._split_image_ref(record.get('ref', ''))
            repo_html = html.escape(repo) if repo else ''
            tag_html = html.escape(tag) if tag else ''
            if tag_html:
                tag_html = f'<span style="font-weight:600;">{tag_html}</span>'
            if repo_html and tag_html:
                ref_html = f'{repo_html}:{tag_html}'
            elif tag_html:
                ref_html = tag_html
            elif repo_html:
                ref_html = repo_html
            else:
                ref_html = html.escape(record.get('ref', '') or '')
            if not ref_html:
                ref_html = 'Unnamed image'

            if detail_level == 'simple':
                return ref_html

            parts: list[str] = [ref_html]
            created = record.get('CreatedSince', '') or record.get('CreatedAt', '')
            if created:
                parts.append(f'Created {html.escape(created)}')

            if detail_level == 'medium':
                return ' | '.join(parts)

            identifier = record.get('identifier', '')
            if identifier:
                short_id = identifier.split(':', 1)[-1]
                if short_id:
                    parts.append(f'ID {html.escape(short_id[:12])}')
            size = record.get('Size', '')
            if size:
                parts.append(f'Size {html.escape(size)}')

            return ' | '.join(parts)

        def _clear_list_layout():
            while list_layout.count():
                item = list_layout.takeAt(0)
                widget = item.widget()
                if widget is not None:
                    widget.deleteLater()

        def _populate_images():
            nonlocal entries
            entries = []
            _clear_list_layout()
            list_layout.addWidget(QLabel('Loading Docker images...'))

            def apply_result(result) -> None:
                nonlocal entries
                records, error_message = result
                entries = []
                _clear_list_layout()
                try:
                    _apply_records(records, error_message)
                except RuntimeError:
                    pass

            self._async_tasks.submit(
                self._discover_filtered_image_records,
                on_result=apply_result,
                on_error=lambda exc: apply_result(
                    ([], f'Failed to list docker images: {exc}')
                ),
            )

        def _apply_records(records, error_message):
            nonlocal entries
            if error_message:
                status_label.setText(error_message)
                status_label.show()
            else:
                status_label.hide()
                status_label.clear()
            if not records:
                placeholder = QLabel('No images match the configured filters.')
                placeholder.setWordWrap(True)
                list_layout.addWidget(placeholder)
                list_layout.addStretch(1)
                return
            for record in records:
                checkbox = QCheckBox()
                checkbox.setChecked(False)

                row_widget = QWidget()
                row_layout = QHBoxLayout(row_widget)
                row_layout.setContentsMargins(0, 0, 0, 0)
                row_layout.setSpacing(8)

                row_layout.addWidget(checkbox, 0, Qt.AlignTop)

                label = QLabel(_format_entry_text(record))
                label.setTextFormat(Qt.RichText)
                label.setWordWrap(True)
                label.setTextInteractionFlags(Qt.TextSelectableByMouse)

                original_mouse_release = label.mouseReleaseEvent

                def _label_mouse_release(event, *, cb=checkbox, original=original_mouse_release, lbl=label):
                    if event.button() == Qt.LeftButton:
                        cb.toggle()
                    if original is not None:
                        original(event)
                    else:
                        QLabel.mouseReleaseEvent(lbl, event)

                label.mouseReleaseEvent = _label_mouse_release  # type: ignore[method-assign]

                row_layout.addWidget(label, 1)
                list_layout.addWidget(row_widget)

                entries.append(
                    {
                        'checkbox': checkbox,
                        'target': record.get('identifier') or record.get('ref', ''),
                        'ref': record.get('ref', ''),
                    }
                )
            list_layout.addStretch(1)

        def _apply_removal():
            selected_targets: list[str] = []
            selected_refs: list[str] = []
            for entry in entries:
                checkbox = entry.get('checkbox')
                if not isinstance(checkbox, QCheckBox) or not checkbox.isChecked():
                    continue
                target = str(entry.get('target') or '').strip()
                if not target:
                    continue
                selected_targets.append(target)
                ref = str(entry.get('ref') or target)
                selected_refs.append(ref)
            if not selected_targets:
                popups.information(dialog, 'Manage Images', 'Select at least one image to remove.')
                return

            args = ['docker', 'rmi']
            if force_checkbox.isChecked():
                args.append('-f')
            args.extend(selected_targets)

            apply_button.setEnabled(False)

            def completed(cp: subprocess.CompletedProcess) -> None:
                apply_button.setEnabled(True)
                if cp.returncode not in (0, None):
                    popups.warning(
                        dialog,
                        'Manage Images',
                        'Failed to remove one or more images. '
                        'Check the Log tab for details.',
                    )
                else:
                    removed = ', '.join(selected_refs)
                    if removed:
                        self._log_info(f'Removed images: {removed}')
                    popups.information(
                        dialog,
                        'Manage Images',
                        'Selected images were removed.',
                    )
                self._load_available_images()
                _populate_images()

            self._sp_run_async(
                args,
                log_key='log',
                text=True,
                on_finished=completed,
                on_error=lambda _exc: apply_button.setEnabled(True),
            )

        _populate_images()

        apply_button.clicked.connect(_apply_removal)
        close_button.clicked.connect(dialog.reject)

        dialog.exec_()

    def execute_docker_cp_from_container(self):
        self._log_button_click(self.execute_docker_cp_button, 'Execute Docker cp')

        key = self._current_tab_key()
        if not key:
            popups.information(self, 'Execute Docker cp', 'Select a tab before copying from its container.')
            return

        tab = self.tasks.get(key)
        if not tab:
            popups.information(self, 'Execute Docker cp', 'The selected tab is unavailable.')
            return

        container_name = getattr(tab, 'container_name', None)
        if not container_name:
            popups.information(self, 'Execute Docker cp', 'The current tab is not associated with a running container.')
            return

        entries = self._docker_cp_entries('container_to_host')
        if not entries:
            popups.information(self, 'Execute Docker cp', 'No docker cp paths configured for the selected image.')
            return

        container_ref = container_name
        if not container_ref:
            popups.warning(self, 'Execute Docker cp', 'Unable to determine the running container for the current tab.')
            return

        commands = self._build_container_to_host_commands(container_ref, entries, key)
        if not commands:
            self._append_gui_html(key, '<i>No docker cp commands to execute for the current configuration.</i>')
            return

        self._append_gui_html(key, '<i>Copying configured container paths to the host...</i>')
        self._run_command_sequence(commands, log_key=key)

    def _open_docker_cp_config_dialog(self):
        """Refresh container choices without holding up the GUI."""
        self._async_tasks.submit(
            self._docker_ps_container_records,
            on_result=self._show_docker_cp_config_dialog,
            on_error=lambda _exc: self._show_docker_cp_config_dialog([]),
        )

    def _show_docker_cp_config_dialog(
        self, records: list[dict[str, str]]
    ) -> None:
        self._docker_container_records_cache = records
        save_path = self._workspace_docker_cp_config_path()
        dialog = DockerCpConfigDialog(
            self._docker_cp_config,
            load_docker_cp_user_config(save_path),
            self._workspace_registry.active,
            self._docker_cp_workspace_names(),
            save_path,
            self._docker_cp_setup_container_options,
            self._docker_cp_container_path_from_setup,
            self._docker_cp_host_start_path,
            None,   # top-level: moves independently
        )
        if dialog.exec_() != QDialog.Accepted:
            return
        try:
            saved_path = save_docker_cp_config(
                dialog.docker_cp_config(),
                save_path,
            )
        except Exception as exc:
            popups.warning(
                self,
                'Docker cp Paths',
                f'Failed to save docker cp paths:\n{exc}',
            )
            return
        self._docker_cp_config = load_docker_cp_config(save_path)
        self._synced_container_refs.clear()
        self._log_info(f'docker cp paths saved to {saved_path}')
        popups.information(
            self,
            'Docker cp Paths',
            f'Docker cp paths saved to:\n{saved_path}',
        )

    def save_current_log(self):
        index = self.tabs.currentIndex()
        if index < 0:
            return
        widget = self.tabs.widget(index)
        if not isinstance(widget, QTextEdit):
            popups.information(self, 'Save Log', 'The current tab has no log to save.')
            return
        html = self._extract_widget_html(widget)
        if html is None:
            popups.information(self, 'Save Log', 'Nothing to save in the current tab.')
            return
        label = self.tabs.tabText(index).strip() or f'tab{index + 1}'
        default_name = self._suggest_log_filename(label)
        path, _ = QFileDialog.getSaveFileName(
            None,   # top-level: moves independently
            'Save Current Log',
            default_name,
            'HTML Files (*.html);;All Files (*)',
        )
        if not path:
            return
        path = self._ensure_html_extension(path)
        self._write_html_file(path, html)

    def load_log_file(self):
        path, _ = QFileDialog.getOpenFileName(
            None,   # top-level: moves independently
            'Load Log',
            '',
            'HTML Files (*.html);;All Files (*)',
        )
        if not path:
            return
        try:
            with open(path, 'r', encoding='utf-8') as f:
                html_content = f.read()
        except Exception as exc:
            popups.critical(self, 'Load Log', f'Failed to load log file:\n{exc}')
            return
        if not html_content.strip():
            popups.information(self, 'Load Log', 'The selected log file is empty.')
            return
        label = Path(path).stem or 'log'
        key = f'loadedlog_{uuid.uuid4().hex}'
        tab = self._ensure_tab(key, label, closable=True)
        widget = tab.output
        widget.clear()
        widget.setHtml(html_content)
        index = self.tabs.indexOf(widget)
        if index >= 0:
            self.tabs.setTabText(index, label)
        self._focus_tab(key)

    def _collect_log_entries(self) -> list[tuple[str, str]]:
        entries: list[tuple[str, str]] = []
        for i in range(self.tabs.count()):
            widget = self.tabs.widget(i)
            if not isinstance(widget, QTextEdit):
                continue
            html_content = self._extract_widget_html(widget)
            if html_content is None:
                continue
            label = self.tabs.tabText(i).strip() or f'tab{i + 1}'
            entries.append((label, html_content))
        return entries

    def _save_logs_to_directory(self, directory: Path, entries: list[tuple[str, str]] | None = None) -> int:
        entries = entries if entries is not None else self._collect_log_entries()
        if not entries:
            return 0
        try:
            directory.mkdir(parents=True, exist_ok=True)
        except Exception as exc:
            self._append_gui_html(
                'log',
                f'<i>Failed to prepare log directory {html.escape(str(directory))}: {html.escape(str(exc))}</i>',
            )
            return 0
        count = 0
        for label, html_content in entries:
            filename = self._suggest_log_filename(label)
            path = self._resolve_unique_path(str(directory), filename)
            if self._write_html_file(path, html_content):
                count += 1
        return count

    def save_all_logs(self):
        entries = self._collect_log_entries()
        if not entries:
            popups.information(self, 'Save Logs', 'There are no logs to save.')
            return
        directory = QFileDialog.getExistingDirectory(None, 'Select folder to save logs')   # top-level: moves independently
        if not directory:
            return
        saved = self._save_logs_to_directory(Path(directory), entries=entries)
        if saved:
            popups.information(self, 'Save Logs', f'Saved {saved} log file(s).')

    def _prepare_tab_for_origin(self, key: str, origin: str) -> ProcessTab:
        tab = self._ensure_tab(key, key.title(), closable=(key.startswith('custom')))
        last_origin = self._last_log_origin.get(key)
        if last_origin and last_origin != origin:
            tab.output.enqueue(True, '<br><br>')
        self._last_log_origin[key] = origin
        return tab

    def _append_html(self, key: str, html_text: str, *, gui: bool = False, color: str | None = None):
        origin = 'gui' if gui else 'container'
        tab = self._prepare_tab_for_origin(key, origin)
        if gui:
            color = html.escape(color or self._gui_log_color)
            tab.append_line_html(f'<span style="color:{color}">{html_text}</span>')
        else:
            tab.append_line_html(html_text)

    def _append_gui_html(self, key: str, html_text: str, *, color: str | None = None):
        self._append_html(key, html_text, gui=True, color=color)

    def _filter_terminal_escapes(self, data: str) -> str:
        if '\x1b' not in data:
            return data
        sanitized = OSC_SEQ_RE.sub('', data)
        sanitized = sanitized.replace('\x07', '')

        def _keep_sgr(match: Match[str]) -> str:
            seq = match.group(0)
            return seq if seq.endswith('m') else ''

        sanitized = CSI_SEQ_RE.sub(_keep_sgr, sanitized)
        sanitized = sanitized.replace('\x1b7', '').replace('\x1b8', '')
        if '\b' in sanitized:
            out_chars: list[str] = []
            for ch in sanitized:
                if ch == '\b':
                    if out_chars:
                        out_chars.pop()
                else:
                    out_chars.append(ch)
            sanitized = ''.join(out_chars)
        return sanitized

    def _collapse_carriage_returns(self, text: str) -> str:
        if '\r' not in text:
            return text
        text = text.replace('\r\n', '\n')
        if '\r' not in text:
            return text
        out_chars: list[str] = []
        for ch in text:
            if ch == '\r':
                while out_chars and out_chars[-1] != '\n':
                    out_chars.pop()
            else:
                out_chars.append(ch)
        return ''.join(out_chars)

    # ---------- Utils ----------

    @staticmethod
    def _sh_quote(s: str) -> str:
        return "'" + s.replace("'", "'\\''") + "'"

    # ---------- Search within current tab ----------

    def _current_text_edit(self) -> QTextEdit | None:
        w = self.tabs.currentWidget()
        return w if isinstance(w, QTextEdit) else None

    def _do_find(self, edit: QTextEdit, pattern: str, flags=QTextDocument.FindFlags()):
        if not pattern:
            return False
        original_cursor = edit.textCursor()
        if pattern != self._last_search:
            cursor = edit.textCursor()
            cursor.movePosition(QTextCursor.Start)
            edit.setTextCursor(cursor)
            self._last_search = pattern
        found = edit.find(pattern, flags)
        if not found:
            cursor = edit.textCursor()
            if flags & QTextDocument.FindBackward:
                cursor.movePosition(QTextCursor.End)
            else:
                cursor.movePosition(QTextCursor.Start)
            edit.setTextCursor(cursor)
            found = edit.find(pattern, flags)
        if not found:
            edit.setTextCursor(original_cursor)
        return found

    def find_next(self):
        edit = self._current_text_edit()
        if not edit:
            return
        pattern = self.search_input.text()
        if not pattern:
            return
        if not self._do_find(edit, pattern):
            popups.information(self, 'Search', f"No match for '{pattern}'")

    def find_prev(self):
        edit = self._current_text_edit()
        if not edit:
            return
        pattern = self.search_input.text()
        if not pattern:
            return
        if not self._do_find(edit, pattern, QTextDocument.FindBackward):
            popups.information(self, 'Search', f"No match for '{pattern}'")

    # ---------- Process completion callback ----------

    def _reconcile_config_container_exit(
        self, key: str, tab: ProcessTab
    ) -> None:
        """Keep a command button attached when its Docker client exits first."""
        exec_id = tab.exec_id
        name = tab.container_name
        config = self._config_buttons[key]
        label = self._config_label(config)
        self._set_config_visual(config, 'yellow', f'Checking {label}...', False)

        def resolved(ids: list[str]) -> None:
            if tab.exec_id != exec_id or MainWindow._is_stopping_tab_run(self, key, tab):
                return
            if ids:
                self._append_gui_html(
                    key,
                    '<i>Docker client exited, but its container is still '
                    'running. Use the button to stop it.</i>',
                )
                self._set_config_visual(config, 'green', f'Stop {label}', True)
                return
            self._release_xhost(tab, log_key=key)
            tab.container_name = None
            tab.exec_id = None
            self._mark_config_button_stopped(key)

        def query_failed(exc: Exception) -> None:
            if tab.exec_id != exec_id or MainWindow._is_stopping_tab_run(self, key, tab):
                return
            self._append_gui_html(
                key,
                '<i>Could not verify whether the container is running: '
                f'{html.escape(str(exc))}. Use the button to stop it.</i>',
            )
            self._set_config_visual(config, 'green', f'Stop {label}', True)

        self._resolve_container_ids_async(
            name=name, exec_id=exec_id,
            on_finished=resolved, on_error=query_failed,
        )

    def on_task_finished(self, key: str, exit_code: int, exit_status):
        # Exit cleanup owns process teardown. Do not enqueue GUI updates while
        # Qt is in the process of destroying child widgets and timers.
        if self._exit_in_progress:
            return
        status_name = 'NormalExit' if int(exit_status) == int(QProcess.NormalExit) else 'Crashed'
        if key == self._terminal_stream_tab_key:
            self._terminal_stream_tab_key = None
        tab = self.tasks.get(key)
        required_died = getattr(tab, 'required_node_died', None) if tab else None
        if required_died and MainWindow._is_stopping_tab_run(self, key, tab):
            # a stop the user asked for is not a failure
            required_died = None
        _emit_remote_event(
            self,
            'process_finished',
            key=key,
            exit_code=int(exit_code),
            status=status_name,
            required_node_died=required_died,
        )
        if tab:
            self._append_gui_html(key, f'<i>Process finished with code {exit_code} [{status_name}]</i>')
            if required_died:
                self._append_gui_html(
                    key,
                    '<b>Launch failed: the required node '
                    f'{html.escape(required_died)} died, so roslaunch shut '
                    'everything down (the exit code does not show this). '
                    'Its error is in the lines above.</b>',
                    color=REQUIRED_NODE_DIED_COLOR,
                )
            flush_disk_log = getattr(tab, 'flush_disk_log', None)
            if callable(flush_disk_log):
                flush_disk_log()
            if (
                self._config_buttons.get(key, {}).get('kind') == 'command'
                and tab.exec_id
            ):
                if not MainWindow._is_stopping_tab_run(self, key, tab):
                    self._reconcile_config_container_exit(key, tab)
                return
            self._release_xhost(tab, log_key=key)
            tab.container_name = None
            tab.exec_id = None
        if key == 'roscore':
            self._roscore_running_cached = False
            if self._roscore_stopping:
                self._cancel_auto_launch_timers()
                self._cancel_recording_schedule()
                if self._recording_is_active():
                    self._stop_screen_recording(save_logs=True, reason='Roscore stopped; ending recording')
                self._finalize_auto_launch_stop()
                return
            self._roscore_last_start_ts = None
            self.set_roscore_visual('red', 'Start Roscore', enabled=True)
            self._sim_running_cached = False
            self.set_toggle_visual('red', 'Start Sim', enabled=True)
            self.set_tables_visual('red', 'Run Tables Demo', True)
            self.set_rviz_visual('red', 'Start RViz', True)
            self.set_rqt_visual('red', 'Start RQt Tables', True)
            self.stop_terminal()
            self._cancel_recording_schedule()
            if self._recording_is_active():
                self._stop_screen_recording(save_logs=True, reason='Roscore exited; stopping recording')
            self._script_active_tab_key = None
            self.set_script_visual('red', 'Run Script', bool(self._script_choices))
            self._update_stop_custom_enabled()
            return
        if key == 'sim':
            self._sim_running_cached = False
            if self._killing:
                return
            self.set_toggle_visual('red', 'Start Sim', enabled=True)
            return
        if key in self._config_buttons:
            if tab and MainWindow._is_stopping_tab_run(self, key, tab):
                # the docker client exited, but the container may still be
                # shutting down; _stop_custom_tab turns the button red once
                # it is gone, so a restart cannot overlap the old nodes
                return
            self._mark_config_button_stopped(key)
            return
        if key == 'tables':
            if self._roscore_stopping or self._toggle_states.get('tables') == 'yellow':
                return
            self.set_tables_visual('red', 'Run Tables Demo', True)
            return
        if key == 'rviz':
            if self._roscore_stopping or self._toggle_states.get('rviz') == 'yellow':
                return
            self.set_rviz_visual('red', 'Start RViz', True)
            return
        if key == 'rqt':
            if self._roscore_stopping or self._toggle_states.get('rqt') == 'yellow':
                return
            self.set_rqt_visual('red', 'Start RQt Tables', True)
            return
        if key == self._script_active_tab_key:
            if self._toggle_states.get('script') == 'yellow':
                return
            self._script_active_tab_key = None
            if self._roscore_stopping:
                self.set_script_visual('yellow', 'Shutting down...', False)
            else:
                self.set_script_visual('red', 'Run Script', bool(self._script_choices))
            self._update_stop_custom_enabled()
            return

        if key.startswith('custom'):
            self._update_stop_custom_enabled()

    # ---------- Poll and initial states ----------

    def _poll(self):
        self._update_stop_custom_enabled()
        if (
            self._window_layout_auto_apply
            and self._window_layout_manager
            and not self._window_layout_task_active
        ):
            self._window_layout_task_active = True
            self._async_tasks.submit(
                self._window_layout_manager.maybe_apply_saved_layout,
                on_result=lambda _result: setattr(
                    self, '_window_layout_task_active', False
                ),
                on_error=lambda _exc: setattr(
                    self, '_window_layout_task_active', False
                ),
            )

    def _check_sigint(self):
        global _SIGINT_TRIGGERED
        if not _SIGINT_TRIGGERED:
            return
        _SIGINT_TRIGGERED = False
        self._begin_exit_sequence()

    def _begin_exit_sequence(self):
        if self._exit_in_progress:
            return
        self._exit_in_progress = True
        # The application-wide event filter (Ctrl+W, Esc in the option search) has nothing left to do: PyQt wraps
        # every object that gets any event for it, also widgets in the middle of their destruction, so a window that
        # keeps filtering while it and its children go away (and in the test suite, dozens of closed windows) can
        # crash the process.
        app_instance = QApplication.instance()
        if app_instance and isinstance(self, QObject):
            app_instance.removeEventFilter(self)
        # Clear the shell-owned dock halo before any shutdown work that may
        # wait on child processes.  Otherwise the icon can remain green while
        # the main window is already hidden.
        self._stop_remote_icon_glow()
        self._save_window_state()
        exit_cfg = CONFIG['exit']
        self._console_log(1, exit_cfg['log_start_message'])
        self.hide()
        self._exit_dialog = QMessageBox()
        self._exit_dialog.setWindowTitle(exit_cfg['dialog_title'])
        self._exit_dialog.setText(exit_cfg['dialog_message'])
        self._exit_dialog.setIcon(QMessageBox.Information)
        self._exit_dialog.setStandardButtons(QMessageBox.NoButton)
        self._exit_dialog.setWindowModality(Qt.ApplicationModal)
        self._exit_dialog.setWindowFlag(Qt.WindowStaysOnTopHint, True)
        self._exit_dialog.show()
        self.keep_window_above(self._exit_dialog)
        QTimer.singleShot(0, self._perform_exit_cleanup)

    def _perform_exit_cleanup(self):
        _emit_remote_event(self, 'gui_closing')
        self._stop_remote_control()
        self._cancel_auto_launch_timers()
        self._cancel_recording_schedule()
        self._stop_screen_recording(save_logs=False, reason='Exit requested; stopping recording')
        self._auto_launch_running = False
        self.stop_terminal()

        for proc in list(self._bg_procs):
            self._cancel_background_process(proc)
        self._bg_procs.clear()

        process_tabs = [
            *self.tasks.values(),
            *self._setup_wizard_process_tabs,
        ]
        self._exit_pending_processes: set[QProcess] = set()
        for process_tab in dict.fromkeys(process_tabs):
            process_tab.stop_for_shutdown()
            proc = process_tab.proc
            if proc.state() != QProcess.NotRunning:
                self._exit_pending_processes.add(proc)
                proc.finished.connect(
                    lambda _code, _status, proc=proc: (
                        self._exit_pending_processes.discard(proc),
                        self._maybe_finalize_exit(),
                    )
                )

        self._exit_commands_complete = False
        self._collect_exit_commands_async(self._run_exit_commands)

    def _run_exit_commands(self, commands: list[list[str]]) -> None:
        if commands:
            self._run_command_sequence(
                commands,
                on_finished=self._mark_exit_commands_complete,
                log_key='log',
            )
            return
        self._mark_exit_commands_complete()

    def _mark_exit_commands_complete(self) -> None:
        self._exit_commands_complete = True
        self._maybe_finalize_exit()

    def _maybe_finalize_exit(self) -> None:
        if not getattr(self, '_exit_commands_complete', False):
            return
        if getattr(self, '_exit_pending_processes', set()):
            return
        self._finalize_exit()

    def _finalize_exit(self):
        if self._exit_dialog:
            self._exit_dialog.close()
            self._exit_dialog = None

        self._revoke_x()

        if not self._cleanup_done and not self._cleanup_script_available():
            self._cleanup_done = True

        self._console_log(1, CONFIG['exit']['log_done_message'])
        self._close_log_files()

        app = QApplication.instance()
        if app:
            QTimer.singleShot(0, app.quit)

    def _update_buttons(self):
        self.set_roscore_visual('red', 'Start Roscore', True)
        self.set_toggle_visual('red', 'Start Sim', True)
        self.set_tables_visual('red', 'Run Tables Demo', True)
        self.set_rviz_visual('red', 'Start RViz', True)
        self.set_rqt_visual('red', 'Start RQt Tables', True)
        self.set_script_visual('red', 'Run Script', bool(self._script_choices))
        self.set_terminal_visual('red', 'Open Terminal', True)
        self.set_auto_launch_visual('red', self._auto_launch_start_text(), True)
        for key in self._config_button_order:
            cfg = self._config_buttons.get(key, {})
            label = self._config_label(cfg)
            self._set_config_visual(cfg, 'red', f'Start {label}', True)
        self.stop_custom_button.setEnabled(False)
        self._update_stop_custom_enabled()

    # ---------- Close ----------

    def _restore_window_state(self, window_cfg: dict) -> None:
        self._restore_maximized = restore_window_geometry(
            self,
            window_cfg,
            desktop_session=getattr(
                self,
                '_desktop_session_type',
                desktop_session_type(),
            ),
        )

    def show_with_restored_state(self) -> None:
        """Show the window using the saved window-manager state.

        The window is first mapped at its saved normal geometry and only then
        maximized after Qt reports its native surface exposed. Mutter (GNOME
        on X11) ignores a maximized request sent before the window is mapped,
        and a zero-delay event-loop callback can still be too early. Waiting
        for exposure also keeps the saved geometry as the normal geometry, so
        un-maximizing returns to it.
        """
        self.show()
        if self._restore_maximized:
            maximize_after_window_is_exposed(self)

    def _save_window_state(self) -> None:
        updates = {
            'window': saved_window_state(
                self,
                CONFIG.get('window', {}),
                desktop_session=getattr(
                    self,
                    '_desktop_session_type',
                    desktop_session_type(),
                ),
            ),
        }
        selections = MainWindow._ui_selection_state(self)
        if selections:
            updates['selections'] = selections
        try:
            save_user_config_update(updates)
        except Exception as exc:
            self._console_log(1, f'Warning: failed to save window state: {exc}')

    def _ui_selection_state(self) -> dict:
        """Return restorable values from the main window's combo boxes."""
        selections: dict[str, object] = {}

        image = str(getattr(self, '_selected_image', '') or '').strip()
        if image:
            selections['image'] = image

        world = str(getattr(self, '_selected_world', '') or '').strip()
        if world:
            selections['world'] = world

        script_combo = getattr(self, 'script_combo', None)
        if script_combo is not None and script_combo.isEnabled():
            script = script_combo.currentText().strip()
            if script:
                selections['script'] = script

        resolution_combo = getattr(self, 'record_resolution_combo', None)
        if resolution_combo is not None:
            resolution = resolution_combo.currentText().strip()
            if resolution:
                selections['recording_resolution'] = resolution

        if getattr(self, 'headless_checkbox', None) is not None:
            selections['headless'] = bool(
                getattr(self, '_headless_sim_choice', getattr(self, '_headless_mode', False))
            )

        generic_args = {}
        names = getattr(self, '_generic_arg_names_by_slot', {})
        for slot, combo in getattr(self, '_generic_arg_inputs', {}).items():
            name = str(names.get(slot, '') or '').strip()
            value = combo.currentText().strip()
            if name and value:
                generic_args[str(slot)] = {'name': name, 'value': value}
        if generic_args:
            selections['generic_args'] = generic_args

        preset = getattr(self, '_feature_preset', None)
        if preset:
            selections['feature_preset'] = preset

        return selections

    def closeEvent(self, event):
        if self._exit_in_progress:
            event.ignore()
            return
        event.ignore()
        self._begin_exit_sequence()
