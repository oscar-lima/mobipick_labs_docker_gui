"""A read right after a state-changing remote call sees the change.

The HTTP reads answer from a snapshot that the icon timer renews on its next
tick; the state-changing adapter calls publish it themselves, so a
``GET /buttons`` sent right after the reply of ``POST /reload`` no longer
shows the launch command from before the reload.
"""
import os
import threading
from types import MethodType, SimpleNamespace

import pytest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from mobipick_gui.remote_adapter import MainWindowRemoteAdapter
from mobipick_gui.remote_control import RemoteControlError

CHANGING = (
    'reload_configuration', 'set_args', 'set_features', 'set_preset',
    'set_headless', 'set_workspace', 'press_button', 'stop_tab',
)


def _adapter(window):
    """An adapter whose snapshot holds the sim button's command as the window shows it."""
    adapter = MainWindowRemoteAdapter.__new__(MainWindowRemoteAdapter)
    adapter.window = window
    adapter._snapshot_lock = threading.Lock()

    def status(self):
        return {'buttons': [{'key': 'sim', 'full_command': self.window.command}]}

    adapter._status_from_gui = MethodType(status, adapter)
    adapter.publish_snapshot()
    return adapter


def _window(**methods):
    return SimpleNamespace(_button_widgets={}, tasks={}, command='roslaunch old', **methods)


def _cached_command(adapter):
    return adapter.cached_buttons()[0]['full_command']


def test_reload_publishes_the_new_command_before_it_returns():
    window = _window()

    def reload_configuration():
        window.command = 'roslaunch new'
        return {'reloaded': True}

    window.reload_configuration = reload_configuration
    adapter = _adapter(window)
    assert _cached_command(adapter) == 'roslaunch old'
    assert adapter.reload_configuration() == {'reloaded': True}
    assert _cached_command(adapter) == 'roslaunch new'
    assert adapter.status()['buttons'][0]['full_command'] == 'roslaunch new'


def test_set_args_publishes_the_new_command_before_it_returns():
    window = _window()

    def set_generic_args(values):
        window.command = 'roslaunch old ' + ' '.join(f'{k}:={v}' for k, v in values.items())
        return [{'name': 'world', 'value': values['world']}]

    window.set_generic_args = set_generic_args
    adapter = _adapter(window)
    assert adapter.set_args({'world': 'moelk_tables'}) == [{'name': 'world', 'value': 'moelk_tables'}]
    assert _cached_command(adapter) == 'roslaunch old world:=moelk_tables'


def test_a_refused_change_raises_its_own_error_and_keeps_the_snapshot():
    window = _window()

    def set_generic_args(values):
        window.command = 'half applied'
        raise ValueError('unknown argument nope')

    window.set_generic_args = set_generic_args
    adapter = _adapter(window)
    with pytest.raises(RemoteControlError, match='unknown argument nope'):
        adapter.set_args({'nope': 1})
    assert _cached_command(adapter) == 'roslaunch old'


@pytest.mark.parametrize('name', CHANGING)
def test_every_state_changing_call_refreshes_the_snapshot(name):
    method = getattr(MainWindowRemoteAdapter, name)
    assert getattr(method, 'refreshes_snapshot', False) is True
    assert method.__name__ == name


@pytest.mark.parametrize('name', ('status', 'cached_buttons', 'cached_tabs', 'buttons', 'args', 'tabs'))
def test_reads_do_not_publish(name):
    assert not getattr(getattr(MainWindowRemoteAdapter, name), 'refreshes_snapshot', False)


def test_an_adapter_without_a_snapshot_does_not_publish():
    """Harnesses build the adapter without a window snapshot; a change must not start one."""
    window = _window(reload_configuration=lambda: {'reloaded': True})
    adapter = MainWindowRemoteAdapter.__new__(MainWindowRemoteAdapter)
    adapter.window = window
    assert adapter.reload_configuration() == {'reloaded': True}
    assert not hasattr(adapter, '_snapshot')


def test_a_window_without_widgets_is_not_walked():
    window = SimpleNamespace(command='x', reload_configuration=lambda: {'reloaded': True})
    adapter = MainWindowRemoteAdapter.__new__(MainWindowRemoteAdapter)
    adapter.window = window
    adapter._snapshot_lock = threading.Lock()
    adapter._snapshot = {'buttons': [{'key': 'sim', 'full_command': 'before'}]}
    adapter._status_from_gui = MethodType(lambda self: pytest.fail('walked a window without widgets'), adapter)
    assert adapter.reload_configuration() == {'reloaded': True}
    assert _cached_command(adapter) == 'before'
