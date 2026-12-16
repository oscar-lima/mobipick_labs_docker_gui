import os

import pytest
import yaml

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from mobipick_gui.main_window import MainWindow
from PyQt5.QtWidgets import QComboBox
from mobipick_gui.option_rules import (
    load_option_rules,
    option_rules_path,
    parse_option_rules,
)

from mobipick_gui.remote_adapter import MainWindowRemoteAdapter
from test_remote_ros_master import _create_window

REAL_ROBOT_RULES = {
    'rules': [
        {
            'when': {'remote_master': True},
            'only': {'world': ['cic_tables']},
            'reason': 'the real robot only runs cic_tables',
        }
    ]
}
WORLDS = {'world': ['moelk_tables', 'cic_tables']}
BRINGUP_FIRST = {
    'when': {'remote_master': True, 'running.tables_demo_bringup': False},
    'block_start': 'all',
    'except': ['tables_demo_bringup'],
    'reason': 'start tables_demo_bringup first',
}


SNAPSHOT_REMINDER = {
    'when': {'remote_master': True},
    'remind_start': ['tables_demo_bringup'],
    'notice': 'launch rgbd_snapshot_server.py on the real robot',
    'clipboard': 'rgbd_snapshot_server',
}


def _record_popups(monkeypatch) -> list:
    popups = []
    monkeypatch.setattr(
        MainWindow,
        '_show_rule_popup',
        lambda self, title, message, *_icon: popups.append(
            (title, message)
        ),
    )
    return popups


def _record_log(monkeypatch, window) -> list:
    """The GUI log's INFO lines (their details) written from now on."""
    logged = []
    original = MainWindow._log_info
    monkeypatch.setattr(window, '_log_info', lambda details: (logged.append(details), original(window, details)))
    return logged


def test_only_rule_invalidates_other_options_while_condition_holds():
    rules = parse_option_rules(REAL_ROBOT_RULES)

    assert rules.invalid_options({'remote_master': False}, WORLDS) == {}
    assert rules.invalid_options({'remote_master': True}, WORLDS) == {
        'world': {'moelk_tables': 'the real robot only runs cic_tables'}
    }


def test_invalid_rule_matches_any_listed_condition_value():
    rules = parse_option_rules(
        {
            'rules': [
                {
                    'when': {'model_profile': ['o3', 'o3-jev']},
                    'invalid': {'disc_mode': 'cpu'},
                }
            ]
        }
    )
    choices = {'disc_mode': ['mockup', 'cpu']}

    assert rules.invalid_options({'model_profile': 'jev'}, choices) == {}
    invalid = rules.invalid_options({'model_profile': 'o3-jev'}, choices)
    assert list(invalid) == ['disc_mode']
    assert list(invalid['disc_mode']) == ['cpu']
    assert 'model_profile=o3|o3-jev' in invalid['disc_mode']['cpu']


def test_malformed_rules_are_reported_and_skipped():
    rules = parse_option_rules(
        {'rules': [{'when': {'remote_master': True}}, 'bad', REAL_ROBOT_RULES['rules'][0]]}
    )

    assert len(rules.rules) == 1
    assert len(rules.errors) == 2


def test_block_start_spares_excepted_buttons_and_lifts_when_running():
    rules = parse_option_rules({'rules': [BRINGUP_FIRST]})
    waiting = {'remote_master': True, 'running.tables_demo_bringup': False}
    running = {'remote_master': True, 'running.tables_demo_bringup': True}

    assert rules.running_keys() == {'tables_demo_bringup'}
    assert rules.start_blocked(waiting, 'rviz') == (
        'start tables_demo_bringup first'
    )
    assert rules.start_blocked(waiting, 'tables_demo_bringup') is None
    assert rules.start_blocked(running, 'rviz') is None
    assert rules.start_blocked({'remote_master': False}, 'rviz') is None


def test_rules_file_is_found_beside_the_button_profile(tmp_path):
    profile = tmp_path / 'profile.yaml'
    profile.write_text('buttons: []\n')
    assert option_rules_path(profile) is None
    assert len(load_option_rules(profile).rules) == 4   # the shared file beside the GUI

    shared = tmp_path / 'option_rules.yaml'
    shared.write_text(yaml.safe_dump(REAL_ROBOT_RULES))
    assert option_rules_path(profile) == shared

    specific = tmp_path / 'profile_rules.yaml'
    specific.write_text(yaml.safe_dump(REAL_ROBOT_RULES))
    assert option_rules_path(profile) == specific
    assert len(load_option_rules(profile).rules) == 5


def test_remote_master_switches_all_robot_options_logs_them_without_a_pop_up(
    monkeypatch, tmp_path
):
    popups = _record_popups(monkeypatch)
    app, window = _create_window(monkeypatch, tmp_path)
    logged = _record_log(monkeypatch, window)
    try:
        window._option_rules = load_option_rules(None)
        disc = QComboBox(window)
        disc.addItems(['mockup', 'cpu'])
        anygrasp = QComboBox(window)
        anygrasp.addItems(['mockup', 'real'])
        window._generic_arg_inputs = {2: disc, 3: anygrasp}
        window._generic_arg_names_by_slot = {
            2: 'disc_mode', 3: 'anygrasp_mode'
        }
        window.world_combo.setCurrentText('moelk_tables')

        window.remote_master_checkbox.setChecked(True)

        assert window._current_world() == 'cic_tables'
        assert disc.currentText() == 'cpu'
        assert anygrasp.currentText() == 'real'
        assert popups == []   # the switches go to the log, one line each plus a summary
        assert all(
            any(line.startswith(value) for line in logged)
            for value in ('world=moelk_tables', 'disc_mode=mockup',
                          'anygrasp_mode=mockup')
        )
        assert '3 option(s) changed by the option rules (listed above)' in logged
        assert not disc.model().item(0).isEnabled()
        assert not anygrasp.model().item(0).isEnabled()
        with pytest.raises(ValueError, match='invalid'):
            window.set_generic_args({'disc_mode': 'mockup'})
    finally:
        window.close()
        app.processEvents()


def test_remote_master_makes_moelk_tables_invalid(monkeypatch, tmp_path):
    popups = _record_popups(monkeypatch)
    app, window = _create_window(monkeypatch, tmp_path)
    logged = _record_log(monkeypatch, window)
    try:
        window._option_rules = parse_option_rules(REAL_ROBOT_RULES)
        combo = window.world_combo
        combo.setCurrentIndex(combo.findText('moelk_tables'))
        moelk = combo.model().item(combo.findText('moelk_tables'))

        window.remote_master_checkbox.setChecked(True)

        assert window._current_world() == 'cic_tables'
        assert popups == []
        assert any('switched to cic_tables' in line for line in logged)
        assert not moelk.isEnabled()
        assert 'cic_tables' in moelk.toolTip()
        world = next(e for e in window.generic_args() if e['name'] == 'world')
        assert list(world['invalid']) == ['moelk_tables']
        with pytest.raises(ValueError, match='invalid'):
            window.set_generic_args({'world': 'moelk_tables'})

        window.remote_master_checkbox.setChecked(False)

        assert moelk.isEnabled()
        window.set_generic_args({'world': 'moelk_tables'})
        assert window._current_world() == 'moelk_tables'
    finally:
        window.close()
        app.processEvents()


def test_buttons_wait_for_bringup_on_the_real_robot(monkeypatch, tmp_path):
    popups = _record_popups(monkeypatch)
    app, window = _create_window(monkeypatch, tmp_path)
    try:
        window._option_rules = parse_option_rules({'rules': [BRINGUP_FIRST]})
        running = {'tables_demo_bringup': False}
        monkeypatch.setattr(
            window, '_is_button_running', lambda key: running.get(key, False)
        )
        started = []
        monkeypatch.setattr(window, 'toggle_rviz', lambda: started.append(1))
        adapter = MainWindowRemoteAdapter(window)

        window._on_config_button_clicked('rviz')
        assert started == [1]

        window.remote_master_checkbox.setChecked(True)
        window._on_config_button_clicked('rviz')
        assert started == [1]
        assert popups[-1][0] == 'Cannot start RViz'
        pressed = adapter.press_button('rviz', 'start')
        assert not pressed['accepted']
        assert 'tables_demo_bringup' in pressed['reason']

        running['tables_demo_bringup'] = True
        window._on_config_button_clicked('rviz')
        assert started == [1, 1]
    finally:
        window.close()
        app.processEvents()


def test_auto_launch_refuses_steps_the_rules_block(monkeypatch, tmp_path):
    popups = _record_popups(monkeypatch)
    app, window = _create_window(monkeypatch, tmp_path)
    try:
        window._option_rules = parse_option_rules({'rules': [BRINGUP_FIRST]})
        monkeypatch.setattr(window, '_is_button_running', lambda key: False)
        monkeypatch.setattr(
            window, '_confirm_workspace_mismatch_warning', lambda _label: True
        )
        launched = []
        monkeypatch.setattr(
            window, '_start_dependency_launch', launched.append
        )
        monkeypatch.setattr(window, '_schedule_recording_after_launch', lambda: None)
        window.remote_master_checkbox.setChecked(True)
        popups.clear()
        window._launch_plan = {
            'mode': 'advanced',
            'processes': [{'button': 'rviz'}],
        }

        # Repeated clicks keep refusing instead of turning the button green.
        for _attempt in range(2):
            window._on_auto_launch_toggle_clicked()
            assert launched == []
            assert not window._auto_launch_running
            assert popups[-1][0].startswith('Cannot start')
            assert 'RViz: start tables_demo_bringup first' in popups[-1][1]
        assert len(popups) == 2

        # A run that starts the bringup itself satisfies the rule.
        window._launch_plan = {
            'mode': 'advanced',
            'processes': [
                {'button': 'tables_demo_bringup'},
                {'button': 'rviz', 'depends_on': 'tables_demo_bringup'},
            ],
        }
        window._on_auto_launch_toggle_clicked()
        assert len(launched) == 1
        assert window._auto_launch_running
        assert len(popups) == 2
    finally:
        window._auto_launch_running = False
        window.close()
        app.processEvents()


def test_auto_launch_refusal_names_the_first_blocked_step_and_counts_the_rest(monkeypatch, tmp_path):
    """Many blocked steps: the pop-up stays a couple of lines, the log holds every step."""
    popups = _record_popups(monkeypatch)
    app, window = _create_window(monkeypatch, tmp_path)
    logged = _record_log(monkeypatch, window)
    try:
        window._option_rules = parse_option_rules({'rules': [BRINGUP_FIRST]})
        monkeypatch.setattr(window, '_is_button_running', lambda key: False)
        monkeypatch.setattr(window, '_confirm_workspace_mismatch_warning', lambda _label: True)
        monkeypatch.setattr(window, '_start_dependency_launch', lambda *_args: None)
        monkeypatch.setattr(window, '_schedule_recording_after_launch', lambda: None)
        window.remote_master_checkbox.setChecked(True)
        popups.clear()
        keys = ['rviz', 'rqt', 'disc', 'anygrasp']
        window._launch_plan = {'mode': 'advanced', 'processes': [{'button': key} for key in keys]}

        window._on_auto_launch_toggle_clicked()

        (title, text), = popups
        assert title.startswith('Cannot start')
        assert len(text.splitlines()) <= 3
        assert text.startswith('Blocked by the option rules: RViz: start tables_demo_bringup first')
        assert text.endswith('\n3 more in the log.')
        refusal = next(line for line in logged if line.startswith('auto launch not started'))
        assert refusal.count('start tables_demo_bringup first') == 4
    finally:
        window._auto_launch_running = False
        window.close()
        app.processEvents()


def test_start_reminders_write_out_the_first_and_every_safety_notice_and_count_the_rest(monkeypatch, tmp_path):
    """The reminder window stays short; a notice naming the e-stop or a motion is never the one counted."""
    popups = _record_popups(monkeypatch)
    app, window = _create_window(monkeypatch, tmp_path)
    logged = _record_log(monkeypatch, window)
    try:
        def reminder(notice, clipboard):
            return {'when': {'remote_master': True}, 'remind_start': ['tables_demo_bringup'],
                    'notice': notice, 'clipboard': clipboard}
        window._option_rules = parse_option_rules({'rules': [
            SNAPSHOT_REMINDER,
            reminder('Run the alias camera_watchdog on the robot PC.', 'camera_watchdog'),
            reminder('The arm moves to its home pose at start: keep the e-stop in hand.', ''),
            reminder('Run the alias disc_keyframe on the robot PC.', 'disc_keyframe'),
        ]})
        window.remote_master_checkbox.setChecked(True)
        app.clipboard().setText('before')

        window._show_start_reminders('tables_demo_bringup')

        dialog = window._start_reminder_dialog
        assert popups == [] and dialog.isVisible() and dialog.parent() is None and not dialog.isModal()
        assert len(dialog.items()) == 4
        assert [item[1] for item in dialog.shown()] == [
            'launch rgbd_snapshot_server.py on the real robot',
            'The arm moves to its home pose at start: keep the e-stop in hand.']
        assert dialog.more_text() == '2 more in the log.'
        assert sum(line.startswith('tables_demo_bringup reminder: ') for line in logged) == 4
        # every reminder keeps its copy button, also the counted ones; nothing is copied unasked
        assert app.clipboard().text() == 'before'
        dialog.copy_button('camera_watchdog').click()
        assert app.clipboard().text() == 'camera_watchdog'
        assert dialog.copy_button('disc_keyframe') is not None
        # a later reminder rebuilds the window and keeps what was copied
        window._option_rules.rules.append(parse_option_rules({'rules': [
            reminder('Run the alias pick_log on the robot PC.', 'pick_log')]}).rules[0])
        window._show_start_reminders('tables_demo_bringup')
        assert dialog.more_text() == '3 more in the log.'
        assert dialog.copy_button('camera_watchdog').text() == 'Copied "camera_watchdog"'
    finally:
        window.close()
        app.processEvents()


def test_counted_reminders_with_the_same_clipboard_text_share_one_copy_button(monkeypatch, tmp_path):
    from PyQt5.QtWidgets import QPushButton
    from mobipick_gui.start_reminders import StartReminderDialog

    app, window = _create_window(monkeypatch, tmp_path)
    dialog = StartReminderDialog(None)
    try:
        dialog.add('tables_demo_bringup', 'Run the alias camera_watchdog on the robot PC.', 'camera_watchdog')
        dialog.add('tables_demo_bringup', 'Run the alias pick_log on the robot PC.', 'pick_log')
        dialog.add('disc_ros', 'Also run pick_log after the DISC start.', 'pick_log')

        def copy_texts(layout):
            texts = []
            for index in range(layout.count()):
                item = layout.itemAt(index)
                if item.layout() is not None:
                    texts += copy_texts(item.layout())
                elif isinstance(item.widget(), QPushButton):
                    texts.append(item.widget().text())
            return texts

        assert dialog.more_text() == '2 more in the log.'
        assert copy_texts(dialog._rows) == ['Copy "camera_watchdog"', 'Copy "pick_log"']
    finally:
        dialog.close()
        window.close()
        app.processEvents()


def test_a_safety_notice_names_the_e_stop_or_a_motion():
    from mobipick_gui.start_reminders import is_safety_notice

    assert is_safety_notice('Keep the E-stop in hand.') and is_safety_notice('the estop must be within reach')
    assert is_safety_notice('The arm moves at start.') and is_safety_notice('robot motion follows')
    assert not is_safety_notice('Run the alias camera_watchdog.') and not is_safety_notice('it removes old logs')


def test_blocked_auto_launch_step_is_never_marked_ready(monkeypatch, tmp_path):
    app, window = _create_window(monkeypatch, tmp_path)
    try:
        window._option_rules = parse_option_rules({'rules': [BRINGUP_FIRST]})
        monkeypatch.setattr(window, '_is_button_running', lambda key: False)
        started = []
        monkeypatch.setattr(window, 'toggle_rviz', lambda: started.append(1))
        window.remote_master_checkbox.setChecked(True)
        window._auto_launch_running = True
        window._auto_launch_blocked_keys = set()

        assert window._dispatch_auto_launch_toggle('rviz') is False
        assert started == []
        assert window._auto_launch_blocked_keys == {'rviz'}

        window._schedule_auto_launch_ready('rviz', 0)
        for _ in range(5):
            app.processEvents()
        assert 'rviz' not in window._auto_launch_ready_keys
    finally:
        window._auto_launch_running = False
        window.close()
        app.processEvents()


def test_remind_start_needs_a_notice():
    rules = parse_option_rules(
        {'rules': [{'remind_start': 'all'}, SNAPSHOT_REMINDER]}
    )

    assert len(rules.rules) == 1
    assert 'notice' in rules.errors[0]
    assert rules.start_reminders({'remote_master': True}, 'rviz') == []
    assert rules.start_reminders(
        {'remote_master': True}, 'tables_demo_bringup'
    ) == [(SNAPSHOT_REMINDER['notice'], 'rgbd_snapshot_server')]
    assert rules.start_reminders(
        {'remote_master': False}, 'tables_demo_bringup'
    ) == []


def test_bringup_start_reminds_and_copies_to_clipboard(
    monkeypatch, tmp_path
):
    popups = _record_popups(monkeypatch)
    app, window = _create_window(monkeypatch, tmp_path)
    try:
        window._option_rules = parse_option_rules(
            {'rules': [BRINGUP_FIRST, SNAPSHOT_REMINDER]}
        )
        window._config_buttons['tables_demo_bringup'] = {
            'key': 'tables_demo_bringup',
            'label': 'Tables Demo Bringup',
            'kind': 'command',
        }
        running = {'tables_demo_bringup': False}
        monkeypatch.setattr(
            window, '_is_button_running', lambda key: running.get(key, False)
        )
        started = []
        monkeypatch.setattr(
            window, '_run_config_command', lambda config: started.append(1)
        )
        app.clipboard().setText('before')

        window._on_config_button_clicked('tables_demo_bringup')
        assert started == [1]
        assert popups == []
        assert app.clipboard().text() == 'before'

        window.remote_master_checkbox.setChecked(True)
        popups.clear()
        window._on_config_button_clicked('tables_demo_bringup')
        assert started == [1, 1]
        assert popups == []
        dialog = window._start_reminder_dialog
        assert dialog is not None and dialog.isVisible()
        assert [item[2] for item in dialog.items()] == ['rgbd_snapshot_server']
        assert 'rgbd_snapshot_server.py' in dialog.items()[0][1]
        # nothing is copied until the user asks for it
        assert app.clipboard().text() == 'before'
        dialog.copy_button('rgbd_snapshot_server').click()
        assert app.clipboard().text() == 'rgbd_snapshot_server'

        # Stopping a running bringup shows no reminder.
        running['tables_demo_bringup'] = True
        popups.clear()
        window._on_config_button_clicked('tables_demo_bringup')
        assert popups == []
    finally:
        window.close()
        app.processEvents()


KEYFRAME_ON_ROBOT = {
    'when': {'remote_master': True},
    'start_args': {'disc_ros': {'start_keyframe_node': False}},
    'reason': 'the keyframe node runs on the robot PC',
}


def test_start_args_apply_only_while_the_rule_matches():
    rules = parse_option_rules(
        {'rules': [KEYFRAME_ON_ROBOT, {'start_args': {'disc_ros': 'oops'}}]}
    )

    assert len(rules.rules) == 1
    assert 'start_args.disc_ros' in rules.errors[0]
    assert rules.start_args({'remote_master': True}, 'disc_ros') == [
        ('start_keyframe_node', 'false')
    ]
    assert rules.start_args({'remote_master': False}, 'disc_ros') == []
    assert rules.start_args({'remote_master': True}, 'rviz') == []


def test_start_args_reach_the_command_and_the_remote_api(monkeypatch, tmp_path):
    app, window = _create_window(monkeypatch, tmp_path)
    try:
        window._option_rules = parse_option_rules({'rules': [KEYFRAME_ON_ROBOT]})
        config = {
            'key': 'disc_ros',
            'label': 'DISC ROS',
            'kind': 'command',
            'command': 'roslaunch disc_mapping_ros disc_mapping_live.launch',
        }
        window._config_buttons['disc_ros'] = config

        assert MainWindow._command_with_generic_args(
            window, config['command'], config
        ) == config['command']

        window.remote_master_checkbox.setChecked(True)
        expected = f"{config['command']} start_keyframe_node:='false'"
        assert MainWindow._command_with_generic_args(
            window, config['command'], config
        ) == expected
        described = MainWindowRemoteAdapter(window)._describe_button('disc_ros')
        assert described['full_command'] == expected
    finally:
        window.close()
        app.processEvents()


def test_start_reminders_share_one_window(monkeypatch, tmp_path):
    """Reminders of several starts go into one window, each with its own copy button."""
    popups = _record_popups(monkeypatch)
    app, window = _create_window(monkeypatch, tmp_path)
    try:
        disc_reminder = {
            'when': {'remote_master': True},
            'remind_start': ['disc_ros'],
            'notice': 'Run the alias disc_keyframe on the robot PC.',
            'clipboard': 'disc_keyframe',
        }
        window._option_rules = parse_option_rules(
            {'rules': [SNAPSHOT_REMINDER, disc_reminder]}
        )
        window.remote_master_checkbox.setChecked(True)
        app.clipboard().setText('before')

        window._show_start_reminders('tables_demo_bringup')
        first = window._start_reminder_dialog
        window._show_start_reminders('disc_ros')
        window._show_start_reminders('tables_demo_bringup')  # a repeat is not added twice

        assert popups == []
        assert window._start_reminder_dialog is first
        assert [item[2] for item in first.items()] == ['rgbd_snapshot_server', 'disc_keyframe']
        assert app.clipboard().text() == 'before'
        first.copy_button('disc_keyframe').click()
        assert app.clipboard().text() == 'disc_keyframe'

        # Close copies nothing and the next reminder opens a fresh window
        app.clipboard().setText('before')
        first.close()
        app.processEvents()
        assert app.clipboard().text() == 'before'
        window._show_start_reminders('disc_ros')
        assert window._start_reminder_dialog is not first
        assert [item[2] for item in window._start_reminder_dialog.items()] == ['disc_keyframe']
    finally:
        window.close()
        app.processEvents()


SIM_ONLY_GUI = {
    'when': {'remote_master': True},
    'disable': ['gui'],
    'reason': 'sim only, the Gazebo window does not exist on the real robot',
}


def test_disable_rule_greys_out_named_dropdowns_while_it_matches():
    rules = parse_option_rules({'rules': [SIM_ONLY_GUI, {'disable': None}]})

    assert len(rules.rules) == 1
    assert '"disable"' in rules.errors[0]
    assert rules.disabled_options({'remote_master': True}) == {
        'gui': SIM_ONLY_GUI['reason']
    }
    assert rules.disabled_options({'remote_master': False}) == {}


def test_shared_rules_grey_out_gui_on_the_real_robot(monkeypatch, tmp_path):
    app, window = _create_window(monkeypatch, tmp_path)
    try:
        window._option_rules = load_option_rules(None)
        window._button_layout = [{
            'key': 'sim', 'arg_1_name': 'gui', 'arg_1_options': ['true', 'false'],
            'arg_1_advanced': True, 'arg_1_description': 'Open the Gazebo window',
        }]
        window._refresh_generic_arg_controls()
        combo = window._generic_arg_inputs[1]
        assert combo.isEnabled() and combo.rule_note.isHidden()

        window.remote_master_checkbox.setChecked(True)

        assert not combo.isEnabled()
        assert combo.rule_note.text().startswith('sim only')
        assert not combo.rule_note.isHidden()
        assert 'Open the Gazebo window' in combo.toolTip()
        assert 'sim only' in combo.toolTip()
        assert combo.currentText() == 'true'   # greyed out, the value stays
        gui = next(e for e in window.generic_args() if e['name'] == 'gui')
        assert gui['disabled'].startswith('sim only')
        with pytest.raises(ValueError, match='gui is disabled: sim only'):
            window.set_generic_args({'gui': 'false'})

        window.remote_master_checkbox.setChecked(False)

        assert combo.isEnabled() and combo.rule_note.isHidden()
        assert combo.toolTip() == 'Open the Gazebo window'
        window.set_generic_args({'gui': 'false'})
        assert combo.currentText() == 'false'
    finally:
        window.close()
        app.processEvents()


def test_shared_rules_grey_out_every_sim_only_option_on_the_real_robot():
    rules = load_option_rules(None)

    disabled = rules.disabled_options({'remote_master': True})

    assert set(disabled) == {
        'gui', 'num_robots', 'use_ur_polished_kinematics'
    }
    assert all(reason.startswith('sim only, ') for reason in disabled.values())
    assert rules.disabled_options({'remote_master': False}) == {}


SCAN_PREFERRED_IN_SIM = {
    'when': {'remote_master': False},
    'prefer': {'table_scan': 'true'},
    'reason': 'the sim exercises the table scan',
}


def test_prefer_rule_parses_and_reports_its_values_while_it_matches():
    rules = parse_option_rules({'rules': [SCAN_PREFERRED_IN_SIM]})
    assert rules.errors == []
    assert rules.preferred_values({'remote_master': False}) == {
        0: ({'table_scan': 'true'}, 'the sim exercises the table scan')}
    assert rules.preferred_values({'remote_master': True}) == {}
    assert rules.invalid_options({'remote_master': False}, {'table_scan': ['true', 'false']}) == {}


def test_prefer_rule_moves_a_choice_only_when_it_starts_to_match(monkeypatch, tmp_path):
    app, window = _create_window(monkeypatch, tmp_path)
    try:
        window._option_rules = parse_option_rules({'rules': [SCAN_PREFERRED_IN_SIM]})
        window._preferred_rules_matched = None
        window._button_layout = [{
            'key': 'sim', 'arg_1_name': 'table_scan', 'arg_1_options': ['false', 'true'],
            'arg_1_advanced': True,
        }]
        window._refresh_generic_arg_controls()
        combo = window._generic_arg_inputs[1]
        assert combo.currentText() == 'false'   # matching at load keeps the saved choice

        window.set_generic_args({'table_scan': 'false'})
        assert combo.currentText() == 'false'   # a choice in the sim is allowed and kept

        window.remote_master_checkbox.setChecked(True)
        window.set_generic_args({'table_scan': 'false'})
        window.remote_master_checkbox.setChecked(False)
        assert combo.currentText() == 'true'    # back in the sim: the rule started to match again

        window.set_generic_args({'table_scan': 'false'})
        assert combo.currentText() == 'false'
    finally:
        window.close()
        app.processEvents()


def test_a_choice_against_a_prefer_rule_is_marked_in_args_and_the_advanced_dialog(monkeypatch, tmp_path):
    app, window = _create_window(monkeypatch, tmp_path)
    try:
        window._option_rules = parse_option_rules({'rules': [SCAN_PREFERRED_IN_SIM]})
        window._button_layout = [{
            'key': 'sim', 'arg_1_name': 'table_scan', 'arg_1_options': ['false', 'true'],
            'arg_1_advanced': True,
        }]
        window._refresh_generic_arg_controls()
        window.set_generic_args({'table_scan': 'true'})
        entry = next(e for e in window.generic_args() if e['name'] == 'table_scan')
        assert entry['against_prefer'] == {}
        assert not window._advanced_preset_label.text()

        window.set_generic_args({'table_scan': 'false'})
        entry = next(e for e in window.generic_args() if e['name'] == 'table_scan')
        assert entry['against_prefer'] == {
            'value': 'true', 'current': 'false', 'reason': 'the sim exercises the table scan'}
        assert 'table_scan=false (default true' in window._advanced_preset_label.text()

        window.remote_master_checkbox.setChecked(True)   # the rule no longer matches on the real robot
        window.set_generic_args({'table_scan': 'false'})
        assert next(e for e in window.generic_args() if e['name'] == 'table_scan')['against_prefer'] == {}
    finally:
        window.close()
        app.processEvents()


def _load_with_saved_scan_off(window, preset):
    window._option_rules = parse_option_rules({'rules': [SCAN_PREFERRED_IN_SIM]})
    window._feature_preset = preset
    window._preferred_rules_matched = None
    window._prefer_at_load_pending = not preset
    window._generic_arg_inputs = {}
    window._saved_selections = {'generic_args': {'1': {'name': 'table_scan', 'value': 'false'}}}
    window._button_layout = [{
        'key': 'sim', 'arg_1_name': 'table_scan', 'arg_1_options': ['true', 'false'],
        'arg_1_advanced': True,
    }]
    window._refresh_generic_arg_controls()
    return window._generic_arg_inputs[1]


def test_load_without_a_remembered_preset_applies_the_prefer_values_once(monkeypatch, tmp_path):
    app, window = _create_window(monkeypatch, tmp_path)
    try:
        combo = _load_with_saved_scan_off(window, None)
        assert combo.currentText() == 'true'    # an older saved config does not run the sim with the scan off
        window.set_generic_args({'table_scan': 'false'})
        window._refresh_generic_arg_controls()
        assert combo.currentText() == 'false'   # only once per load: the user's later choice stays
    finally:
        window.close()
        app.processEvents()


def test_load_with_a_remembered_preset_keeps_the_saved_choices(monkeypatch, tmp_path):
    app, window = _create_window(monkeypatch, tmp_path)
    try:
        combo = _load_with_saved_scan_off(window, 'sim-baseline')
        assert combo.currentText() == 'false'
        assert next(e for e in window.generic_args() if e['name'] == 'table_scan')['against_prefer']
    finally:
        window.close()
        app.processEvents()


def test_unticking_the_remote_master_gives_back_the_world_a_rule_moved_off(monkeypatch, tmp_path):
    popups = _record_popups(monkeypatch)
    app, window = _create_window(monkeypatch, tmp_path)
    logged = _record_log(monkeypatch, window)
    try:
        window._option_rules = parse_option_rules(REAL_ROBOT_RULES)
        window._rule_overridden = {}
        combo = window.world_combo
        combo.setCurrentIndex(combo.findText('moelk_tables'))

        window.remote_master_checkbox.setChecked(True)
        assert window._current_world() == 'cic_tables'

        window.remote_master_checkbox.setChecked(False)

        assert window._current_world() == 'moelk_tables'
        assert popups == []
        assert any('world=cic_tables switched back to moelk_tables' in line for line in logged)
        assert window._rule_overridden == {}
    finally:
        window.close()
        app.processEvents()


MODE_RULES = {
    'rules': [
        {
            'when': {'remote_master': True},
            'only': {'mode': ['cpu', 'real']},
            'reason': 'the real robot has no mockup',
        }
    ]
}


def _mode_window(monkeypatch, tmp_path):
    app, window = _create_window(monkeypatch, tmp_path)
    window._option_rules = parse_option_rules(MODE_RULES)
    window._rule_overridden = {}
    window._button_layout = [{
        'key': 'anygrasp', 'arg_1_name': 'mode', 'arg_1_options': ['mockup', 'cpu', 'real'],
        'arg_1_advanced': True, 'arg_1_description': 'How the grasps are made',
    }]
    window._refresh_generic_arg_controls()
    window.set_generic_args({'mode': 'mockup'})   # saved values of an earlier test may have set another start value
    return app, window, window._generic_arg_inputs[1]


def test_a_choice_made_while_the_rule_held_is_kept_after_unticking(monkeypatch, tmp_path):
    _record_popups(monkeypatch)
    app, window, combo = _mode_window(monkeypatch, tmp_path)
    try:
        assert combo.currentText() == 'mockup'
        window.remote_master_checkbox.setChecked(True)
        assert combo.currentText() == 'cpu'
        window.set_generic_args({'mode': 'real'})   # chosen on the real robot

        window.remote_master_checkbox.setChecked(False)

        assert combo.currentText() == 'real'
        assert window._rule_overridden == {}
    finally:
        window.close()
        app.processEvents()


def test_the_overridden_choice_comes_back_only_once(monkeypatch, tmp_path):
    _record_popups(monkeypatch)
    app, window, combo = _mode_window(monkeypatch, tmp_path)
    try:
        window.remote_master_checkbox.setChecked(True)
        window.remote_master_checkbox.setChecked(False)
        assert combo.currentText() == 'mockup'

        window.set_generic_args({'mode': 'cpu'})   # a later sim choice is the user's, not the rule's
        window.remote_master_checkbox.setChecked(True)
        window.remote_master_checkbox.setChecked(False)

        assert combo.currentText() == 'cpu'
    finally:
        window.close()
        app.processEvents()


# -- why a greyed-out option is unavailable and what gets it back ------------

def test_the_remedy_undoes_one_condition_of_the_rule():
    from mobipick_gui.option_rules import condition_remedy, unavailable_text
    assert condition_remedy('voice_agent', ('off',)) == 'switch voice_agent on'
    assert condition_remedy('table_scan', ('true',)) == 'switch table_scan off'
    assert condition_remedy('remote_master', ('true',)) == 'switch off "Use remote ROS master" (the simulation)'
    assert condition_remedy('remote_master', ('false',)) == 'switch on "Use remote ROS master" (the real robot)'
    assert condition_remedy('running.disc_ros', ('false',)) == 'start disc_ros'
    assert condition_remedy('world', ('moelk_tables', 'cic_tables')) == (
        'set world to another value than moelk_tables or cic_tables')
    assert unavailable_text('the voice agent is off.', 'switch voice_agent on') == (
        'Unavailable: the voice agent is off.\nTo get it back: switch voice_agent on.')
    assert unavailable_text('no reason given') == 'Unavailable: no reason given.'
    assert unavailable_text('') == ''


def test_remedies_follow_the_matching_rules_and_a_rule_can_word_its_own_fix():
    rules = parse_option_rules({'rules': [
        {'when': {'voice_agent': ['off']}, 'disable': ['voice_ack'], 'reason': 'the voice agent is off'},
        {'when': {'remote_master': True, 'running.bringup': False}, 'only': {'world': ['cic_tables']},
         'reason': 'the robot runs cic_tables'},
        {'when': {'remote_master': True}, 'disable': ['gui'], 'reason': 'no window', 'fix': 'use the simulation'},
    ]})
    assert not rules.errors
    assert rules.remedies({'voice_agent': 'off', 'remote_master': False}) == {
        'the voice agent is off': 'switch voice_agent on'}
    assert rules.remedies({'voice_agent': 'cedar', 'remote_master': True, 'running.bringup': False}) == {
        'the robot runs cic_tables': 'switch off "Use remote ROS master" (the simulation) or start bringup',
        'no window': 'use the simulation'}
    # the reasons the API and the logs show stay as they were
    assert rules.disabled_options({'voice_agent': 'off'}) == {'voice_ack': 'the voice agent is off'}
