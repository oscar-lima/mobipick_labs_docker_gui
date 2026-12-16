"""agent_args: launch arguments a command button gets whenever an agent starts it through the remote control."""

import os

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from types import SimpleNamespace

import yaml
from PyQt5.QtWidgets import QApplication, QPushButton

from mobipick_gui.config import load_button_layout, save_button_layout
from mobipick_gui.main_window import MainWindow
from mobipick_gui.remote_adapter import MainWindowRemoteAdapter
from mobipick_gui.remote_control import DirectInvoker, GuiAdapter, RemoteControlServer

DEMO = 'gpt_robot_demo'


def test_profile_keeps_agent_args_as_launch_text(tmp_path):
    source = tmp_path / 'buttons.yaml'
    source.write_text(yaml.safe_dump({'buttons': [
        {'key': DEMO, 'kind': 'command', 'command': 'demo', 'agent_args': {'save_pictures': False}},
        {'key': 'other', 'kind': 'command', 'command': 'other'},
    ]}))
    entries = {entry['key']: entry for entry in load_button_layout(source)}
    assert entries[DEMO]['agent_args'] == {'save_pictures': 'false'}
    assert entries['other']['agent_args'] == {}
    saved_path = tmp_path / 'saved.yaml'
    save_button_layout(saved_path, list(entries.values()))
    saved = {entry['key']: entry for entry in yaml.safe_load(saved_path.read_text())['buttons']}
    assert saved[DEMO]['agent_args'] == {'save_pictures': 'false'}
    assert 'agent_args' not in saved['other']


class _Combo:
    def __init__(self, text):
        self._text = text

    def currentText(self):
        return self._text


class _Rules:
    rules = ['one']

    def running_keys(self):
        return []

    def start_args(self, state, key):
        return [('save_pictures', 'true'), ('voice', 'off')]


def _command_harness(headless=False, rules=None):
    return SimpleNamespace(
        _generic_arg_inputs={7: _Combo('true')},
        _headless_mode=headless,
        _option_rules=rules,
        _remote_master_enabled=lambda: False,
        _sh_quote=MainWindow._sh_quote,
    )


def _config(**extra):
    config = {'key': DEMO, 'arg_7_name': 'save_pictures', 'arg_7_applies': True,
              'agent_args': {'save_pictures': 'false'}}
    config.update(extra)
    return config


def test_an_agent_start_gets_agent_args_over_the_dropdown():
    harness = _command_harness()
    agent = MainWindow._command_with_generic_args(harness, 'roslaunch demo.launch', _config(), 'claude-1')
    user = MainWindow._command_with_generic_args(harness, 'roslaunch demo.launch', _config())
    assert agent == "roslaunch demo.launch save_pictures:='false'"
    assert user == "roslaunch demo.launch save_pictures:='true'"


def test_agent_args_win_over_headless_mode_and_rules_and_are_appended_without_a_slot():
    config = _config(arg_7_name='other', headless_args={'save_pictures': 'true'})
    harness = _command_harness(headless=True, rules=_Rules())
    agent = MainWindow._command_with_generic_args(harness, 'demo', config, 'claude-1')
    assert agent == "demo other:='true' save_pictures:='false' voice:='off'"
    user = MainWindow._command_with_generic_args(harness, 'demo', config)
    assert user == "demo other:='true' save_pictures:='true' save_pictures:='true' voice:='off'"


class _FakeWindow:
    """What press_button reads; the click records who the GUI thinks starts it."""

    def __init__(self):
        self.starters = []
        self._config_buttons = {DEMO: {'label': 'GPT Robot Demo', 'kind': 'command', 'command': 'x',
                                       'agent_args': {'save_pictures': 'false'}}}
        self._config_button_order = [DEMO]
        self._toggle_states = {DEMO: 'red'}
        button = QPushButton('Start GPT Robot Demo')
        button.clicked.connect(lambda: self.starters.append(getattr(self, '_remote_start_client', '')))
        self._button_widgets = {DEMO: button}
        self.tasks = {}

    def _config_runs_on_host(self, config):
        return False

    def button_args(self, key):
        return {}

    def _command_with_generic_args(self, command, config):
        return command

    def button_readiness(self, key):
        return {'ready': False}

    def _start_blocked_reason(self, key):
        return None

    def _log_info(self, text):
        pass


def test_a_remote_press_starts_as_the_client_and_forgets_it_afterwards():
    app = QApplication.instance() or QApplication([])
    window = _FakeWindow()
    adapter = MainWindowRemoteAdapter.__new__(MainWindowRemoteAdapter)
    adapter.window = window
    result = adapter.press_button_by(DEMO, 'start', 'claude-1')
    assert result['accepted'] and window.starters == ['claude-1']
    assert result['button']['agent_args'] == {'save_pictures': 'false'}       # GET /buttons lists them
    assert window._remote_start_client == ''
    window._button_widgets[DEMO].click()                                # the user's own click afterwards
    app.processEvents()
    assert window.starters == ['claude-1', '']


class _PressAdapter(GuiAdapter):
    def __init__(self):
        self.pressed = []

    def press_button_by(self, key, action, client):
        self.pressed.append((key, action, client))
        return {'accepted': True, 'button': {}}


def test_the_server_names_the_requesting_client_for_the_press():
    adapter = _PressAdapter()
    server = RemoteControlServer(adapter, host='127.0.0.1', port=0, invoker=DirectInvoker())
    server.handle('POST', '/presence', {}, {'name': 'claude-1', 'ttl_s': 60})
    server.handle('POST', '/presence', {}, {'name': 'claude-2', 'ttl_s': 60})
    server.handle('POST', f'/buttons/{DEMO}/start', {}, {}, client='claude-2')
    server.handle('POST', f'/buttons/{DEMO}/start', {}, {})              # anonymous: the longest present
    assert adapter.pressed == [(DEMO, 'start', 'claude-2'), (DEMO, 'start', 'claude-1')]


def test_a_press_without_anyone_present_still_counts_as_an_agent_start():
    adapter = _PressAdapter()
    server = RemoteControlServer(adapter, host='127.0.0.1', port=0, invoker=DirectInvoker())
    server.handle('POST', f'/buttons/{DEMO}/start', {}, {})
    assert adapter.pressed == [(DEMO, 'start', 'remote control')]


def _auto_launch_harness(agent):
    harness = SimpleNamespace(
        _auto_launch_agent=agent, _remote_start_client='', _config_buttons={DEMO: {}}, starters=[],
        _is_button_running=lambda key: False,
    )
    harness._on_config_button_clicked = lambda key, popup=True: harness.starters.append(harness._remote_start_client)
    return harness


class _StopHere(Exception):
    pass


class _AutoLaunchStart:
    _remote_start_client = 'claude-1'

    @property
    def _launch_plan(self):
        raise _StopHere


def test_an_auto_launch_remembers_the_agent_that_starts_it():
    harness = _AutoLaunchStart()
    try:
        MainWindow._start_auto_launch_stack(harness)
    except _StopHere:
        pass
    assert harness._auto_launch_agent == 'claude-1'
    harness._remote_start_client = ''
    try:
        MainWindow._start_auto_launch_stack(harness)
    except _StopHere:
        pass
    assert harness._auto_launch_agent == ''


def test_auto_launch_steps_start_as_the_agent_that_started_it_and_as_the_user_otherwise():
    harness = _auto_launch_harness('claude-1')
    assert MainWindow._dispatch_auto_launch_toggle(harness, DEMO)
    assert harness.starters == ['claude-1'] and harness._remote_start_client == ''
    harness = _auto_launch_harness('')
    MainWindow._dispatch_auto_launch_toggle(harness, DEMO)
    assert harness.starters == ['']


class _Tab:
    key = DEMO
    exec_id = None

    def is_running(self):
        return False


def _run_harness(client):
    logged = []
    later = []
    harness = SimpleNamespace(
        _remote_start_client=client, _generic_arg_inputs={}, _headless_mode=False, _option_rules=None,
        _sh_quote=MainWindow._sh_quote, logged=logged, later=later,
        _get_button_widget=lambda key: None, _guard_toggle_action=lambda key, button: True,
        _config_label=lambda config: 'GPT Robot Demo', _ensure_tab=lambda key, label, closable: _Tab(),
        _confirm_workspace_mismatch_warning=lambda label: True, _log_info=logged.append,
        _set_config_visual=lambda *a: None, _ensure_roscore_ready=later.append,
        _ensure_network=lambda log_key, on_finished: None,
    )
    return harness


def test_the_start_keeps_the_agent_until_roscore_is_ready_and_logs_it():
    config = {'key': DEMO, 'command': 'roslaunch demo.launch', 'agent_args': {'save_pictures': 'false'}}
    harness = _run_harness('claude-1')
    MainWindow._run_config_command(harness, config)
    harness._remote_start_client = ''                                  # the press returned long ago
    harness.later[0]()
    assert f'{DEMO}: started by claude-1 through the remote control, so save_pictures:=false' in harness.logged
    assert any(line.endswith("roslaunch demo.launch save_pictures:='false'") for line in harness.logged)


def test_the_users_click_starts_without_agent_args():
    config = {'key': DEMO, 'command': 'roslaunch demo.launch', 'agent_args': {'save_pictures': 'false'}}
    harness = _run_harness('')
    MainWindow._run_config_command(harness, config)
    harness.later[0]()
    assert not any('remote control' in line or 'save_pictures' in line for line in harness.logged)


# --- the remote control never moves the dropdown of a name an agent's start sets itself ---------------------------

PICTURE_LAYOUT = [{
    'key': 'sim',
    'arg_1_name': 'save_pictures', 'arg_1_options': ['true', 'false'], 'arg_1_advanced': True,
    'arg_2_name': 'cable_monitor', 'arg_2_options': ['false', 'true'], 'arg_2_advanced': True,
}]
PICTURE_FEATURES = {'version': 1, 'groups': [{
    'name': 'Experiment log', 'key': 'experiment_log', 'kind': 'features',
    'features': [{'key': 'pictures', 'label': 'Save pictures', 'class': 'safe',
                  'on': {'save_pictures': 'true'}, 'off': {'save_pictures': 'false'}}],
}]}


def _picture_window(monkeypatch, tmp_path):
    from test_remote_ros_master import _create_window
    from mobipick_gui.option_rules import parse_option_rules

    app, window = _create_window(monkeypatch, tmp_path)
    profile = tmp_path / 'demo.yaml'
    profile.write_text('buttons: []\n')
    (tmp_path / 'demo_features.yaml').write_text(yaml.safe_dump(PICTURE_FEATURES))
    (tmp_path / 'demo_presets').mkdir()
    (tmp_path / 'demo_presets' / 'no-pictures.yaml').write_text(yaml.safe_dump({
        'name': 'no-pictures', 'description': 'test', 'target': 'sim', 'modes': {}, 'features_on': [],
        'options': {'save_pictures': 'false', 'cable_monitor': 'true'}}))
    monkeypatch.setattr(MainWindow, '_resolved_button_config_path', lambda self: profile)
    monkeypatch.setattr(MainWindow, '_user_presets_dir', lambda self: tmp_path / 'user_presets')
    window._button_layout = PICTURE_LAYOUT
    window._refresh_generic_arg_controls()
    MainWindow._load_features(window)
    window._option_rules = parse_option_rules({'rules': []})
    slot = next(e['slot'] for e in window.generic_args() if e['name'] == 'save_pictures')
    config = {'key': DEMO, 'kind': 'command', 'command': 'roslaunch demo.launch', f'arg_{slot}_applies': True,
              f'arg_{slot}_name': 'save_pictures', 'agent_args': {'save_pictures': 'false'}}
    monkeypatch.setattr(window, '_config_buttons', dict(getattr(window, '_config_buttons', {}), **{DEMO: config}))
    logged = []
    monkeypatch.setattr(window, '_log_info', logged.append)
    adapter = MainWindowRemoteAdapter(window)
    monkeypatch.setattr(adapter, 'press_button_by', lambda key, action, client: {'accepted': True, 'button': {}})
    server = RemoteControlServer(adapter, host='127.0.0.1', port=0, invoker=DirectInvoker())
    return app, window, server, config, logged


def _picture_value(window):
    return next(e['value'] for e in window.generic_args() if e['name'] == 'save_pictures')


def _users_start(window, config):
    return MainWindow._command_with_generic_args(window, config['command'], config)


def test_no_remote_way_moves_the_dropdown_of_an_agent_arg_and_the_users_start_still_saves(monkeypatch, tmp_path):
    app, window, server, config, logged = _picture_window(monkeypatch, tmp_path)
    try:
        assert _picture_value(window) == 'true'
        replies = [
            server.handle('POST', '/args', {}, {'save_pictures': 'false', 'cable_monitor': 'true'})[1],
            server.handle('POST', f'/buttons/{DEMO}/start', {}, {'args': {'save_pictures': 'false'}})[1],
            server.handle('POST', '/features', {}, {'off': ['pictures'], 'options': {'save_pictures': 'false'}})[1][
                'features'],
            server.handle('POST', '/preset', {}, {'name': 'no-pictures'})[1]['preset'],
        ]
        for reply in replies:
            assert reply['ignored_args'] == {'save_pictures': 'false'}, reply
            assert _picture_value(window) == 'true'
        assert next(e['value'] for e in window.generic_args() if e['name'] == 'cable_monitor') == 'true'
        assert [e['name'] for e in replies[0]['args']].count('save_pictures') == 1      # the list still comes back
        assert sum('save_pictures=false ignored' in line for line in logged) == 2         # /args and the press
        assert sum("left as the user chose (an agent's start sets it itself): save_pictures=false" in line
                   for line in logged) == 2                                                # /features and /preset
        assert _users_start(window, config) == "roslaunch demo.launch save_pictures:='true'"
        agent = MainWindow._command_with_generic_args(window, config['command'], config, 'claude-1')
        assert agent == "roslaunch demo.launch save_pictures:='false'"
    finally:
        window.close()
        app.processEvents()


def test_the_users_own_choice_stays_and_other_names_still_move(monkeypatch, tmp_path):
    app, window, server, config, logged = _picture_window(monkeypatch, tmp_path)
    try:
        window.set_generic_args({'save_pictures': 'false', 'cable_monitor': 'false'})   # the user's own choice
        reply = server.handle('POST', '/args', {}, {'save_pictures': 'true'})[1]
        assert reply['ignored_args'] == {'save_pictures': 'true'} and _picture_value(window) == 'false'
        reply = server.handle('POST', '/preset', {}, {'name': 'no-pictures'})[1]['preset']   # same value: none
        assert reply['ignored_args'] == {} and reply['applied'] == {'cable_monitor': 'true'}
        reply = server.handle('POST', '/args', {}, {'cable_monitor': 'false'})[1]
        assert reply['ignored_args'] == {} and not any('cable_monitor=false ignored' in line for line in logged)
        report = window.apply_feature_selection(                               # the Features dialog: the user's
            __import__('mobipick_gui.features', fromlist=['Selection']).Selection({}, {'pictures'}))
        assert report['ignored_args'] == {} and _picture_value(window) == 'true'
        reply = server.handle('POST', f'/buttons/{DEMO}/start', {}, {'args': {'cable_monitor': 'true'}})[1]
        assert 'ignored_args' not in reply
    finally:
        window.close()
        app.processEvents()


# --- from the profile file through the GUI's own button builder to the start command ------------------------------

PROFILE_BUTTONS = {'buttons': [
    {'key': 'sim', 'kind': 'builtin', 'arg_1_name': 'save_pictures', 'arg_1_options': ['true', 'false'],
     'arg_1_applies': True},
    {'key': DEMO, 'kind': 'command', 'command': 'roslaunch demo.launch', 'agent_args': {'save_pictures': 'false'},
     'arg_1_name': 'save_pictures', 'arg_1_options': ['true', 'false'], 'arg_1_applies': True},
    # every value differs from the builder's default, so a builder that copies the wrong value is caught
    {'key': 'valued', 'kind': 'command', 'label': 'Valued', 'action': 'act', 'command': 'roslaunch valued.launch',
     'tooltip': 'tip', 'requires_roscore': False, 'reuse_tab': True, 'world_arg_name': 'world',
     'world_config_required': True, 'setup': 'source setup.bash', 'host': True, 'stop_command': 'pkill valued',
     'log_command': 'tail log', 'pass_ros_master_uri': True, 'service': 'valued_service', 'opens_window': True,
     'headless_args': {'gui': 'false'}, 'agent_args': {'save_pictures': 'false'}, 'owned_containers': ['valued_one']},
]}


def _profile_window(monkeypatch, tmp_path):
    """A real window whose buttons come from a profile file, loaded and built the way the GUI does it."""
    from test_remote_ros_master import _create_window
    from mobipick_gui.option_rules import parse_option_rules
    from PyQt5.QtWidgets import QHBoxLayout, QWidget

    app, window = _create_window(monkeypatch, tmp_path)
    profile = tmp_path / 'demo.yaml'
    profile.write_text(yaml.safe_dump(PROFILE_BUTTONS))
    entries = load_button_layout(profile)
    window._button_layout = entries
    window._refresh_generic_arg_controls()
    window._option_rules = parse_option_rules({'rules': []})
    holder = QWidget()
    window._build_configurable_buttons(QHBoxLayout(holder), entries=entries)
    started = []
    monkeypatch.setattr(window, '_run_config_command', lambda config: started.append(
        MainWindow._command_with_generic_args(window, config['command'], config,
                                              str(getattr(window, '_remote_start_client', '') or ''))))
    return app, window, holder, started


def test_a_profile_button_started_by_an_agent_gets_its_agent_args_and_the_users_click_the_dropdown(
        monkeypatch, tmp_path):
    app, window, holder, started = _profile_window(monkeypatch, tmp_path)
    try:
        window.set_generic_args({'save_pictures': 'true'})   # the user's choice
        assert window._config_buttons[DEMO]['agent_args'] == {'save_pictures': 'false'}
        assert MainWindowRemoteAdapter(window)._describe_button(DEMO)['agent_args'] == {'save_pictures': 'false'}

        window._remote_start_client = 'claude-1'              # what press_button_by sets around the click
        window._button_widgets[DEMO].click()
        window._remote_start_client = ''
        window._button_widgets[DEMO].click()                  # the user's own click

        assert started == ["roslaunch demo.launch save_pictures:='false'",
                           "roslaunch demo.launch save_pictures:='true'"]
    finally:
        window.close()
        holder.deleteLater()
        app.processEvents()


# keys of a profile entry the builder does not copy because nothing reads them from the built buttons: the dropdown
# texts and old names come from the profile layout itself, a scope that is not set stays unset
NOT_COPIED_BY_THE_BUILDER = {'arg_N_description', 'arg_N_option_descriptions', 'arg_N_old_names', 'arg_N_scope'}


def test_the_button_builder_keeps_every_key_of_a_profile_entry_but_the_named_ones(monkeypatch, tmp_path):
    import re

    app, window, holder, _started = _profile_window(monkeypatch, tmp_path)
    try:
        entry = next(entry for entry in window._button_layout if entry['key'] == DEMO)
        built = window._config_buttons[DEMO]
        lost = {re.sub(r'^arg_\d+_', 'arg_N_', name) for name in set(entry) - set(built)}
        assert lost == NOT_COPIED_BY_THE_BUILDER
        # a command the profile left out (here RViz's) is marked, so a workspace's own sim command can replace it
        marks = {entry['key']: entry['command_is_default'] for entry in window._button_layout}
        assert True in marks.values() and False in marks.values()
        assert {key: window._config_buttons[key]['command_is_default'] for key in marks} == marks
    finally:
        window.close()
        holder.deleteLater()
        app.processEvents()


def test_the_button_builder_copies_the_profile_values_not_only_the_keys(monkeypatch, tmp_path):
    app, window, holder, _started = _profile_window(monkeypatch, tmp_path)
    try:
        entry = next(entry for entry in window._button_layout if entry['key'] == 'valued')
        built = window._config_buttons['valued']
        source = next(button for button in PROFILE_BUTTONS['buttons'] if button['key'] == 'valued')
        assert set(source) <= set(entry) and set(source) <= set(built)
        assert {name: built[name] for name in source} == source
    finally:
        window.close()
        holder.deleteLater()
        app.processEvents()
