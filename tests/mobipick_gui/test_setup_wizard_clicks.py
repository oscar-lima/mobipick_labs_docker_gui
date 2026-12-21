"""Whole click-throughs of the setup wizard, from the main window's menu to Finish Setup.

The real main window opens the real wizard and runs its real setup steps; only the ``docker`` command is scripted
(see ``wizard_driver``). The live variant at the end does the same clicks with the real Docker and is off by default::

    MOBIPICK_GUI_WIZARD_LIVE=1 pytest tests/mobipick_gui/test_setup_wizard_clicks.py -k live -s

It pulls the public image, builds a throw-away development image and installs the source workspace in a temporary
folder (10 minutes or more per variant), then removes the image, the containers and the folder again.

``conftest.py`` runs this file before all others: it needs a Qt application without leftovers of closed windows.
"""
from __future__ import annotations

import copy
import getpass
import os
import re
import shlex
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from PyQt5.QtWidgets import QApplication, QWizard

from mobipick_gui import config as config_module
from mobipick_gui import main_window as main_window_module
from mobipick_gui.config import CONFIG
from mobipick_gui.main_window import MainWindow
from wizard_driver import ScriptedDocker, WizardDriver, write_executable

PUBLIC = 'ozkrelo/x_mobipick_labs:noetic-v2.0'
DEV = 'ozkrelo/x_mobipick_labs:tester_user_from_2.0'
PULL = 'Pull Docker Images'
PULL_YES = {PULL: 'Pull on This PC'}
WORKSPACE = 'clean_mobipick_labs_ws'


@pytest.fixture
def make_driver(monkeypatch, tmp_path):
    """Return a function that puts ``docker_bin`` on PATH and opens the wizard in a fresh main window.

    ``first_run``: wait for the wizard the window opens itself; otherwise use the menu.
    """
    saved_config = copy.deepcopy(CONFIG)
    drivers = []

    def make(docker_bin: Path, answers=None, *, host_user='tester', first_run=False) -> WizardDriver:
        monkeypatch.setenv('PATH', f'{docker_bin}{os.pathsep}{os.environ["PATH"]}')
        monkeypatch.setenv('MOBIPICK_WORKSPACE_CONFIG', str(tmp_path / 'workspaces.yaml'))
        # both are fixed when the modules are imported: keep the setup out of the user's home and other tests' settings
        monkeypatch.setattr(config_module, 'USER_CONFIG_FILE', tmp_path / 'gui_settings.yaml')
        monkeypatch.setattr(main_window_module, 'USER_DATA_DIR', tmp_path / 'data')
        # writes a desktop entry and pins it to the dock
        monkeypatch.setattr(
            main_window_module, 'install_desktop_launcher', lambda: (tmp_path / 'mobipick.desktop', True)
        )
        monkeypatch.setattr(MainWindow, '_host_dependency_statuses', lambda self: [])
        monkeypatch.setattr(MainWindow, 'update_sim_status_from_poll', lambda self, force=False: None)
        CONFIG['setup_wizard'].update({
            'host_user': host_user, 'host_uid': str(os.getuid()), 'host_gid': str(os.getgid()),
        })
        app = QApplication.instance() or QApplication([])
        # the window skips its first-run path when this names the offscreen platform the tests draw on
        monkeypatch.setenv('QT_QPA_PLATFORM', '')
        monkeypatch.setenv('MOBIPICK_GUI_SUPPRESS_OPTIONAL_DEPENDENCY_WARNINGS', '1')
        window = MainWindow(verbosity=1)
        window.poll_timer.stop()
        window._sigint_timer.stop()
        driver = WizardDriver(app, window, answers)
        drivers.append(driver)
        if first_run:
            driver.wait_open()
        else:
            driver.wait_until(lambda: window._image_choices, 'the images are listed')
            driver.open()
        driver.wizard.source_master_folder_edit.setText(str(tmp_path / 'ros_ws'))
        return driver

    yield make
    for driver in drivers:
        driver.close()
        driver.window.deleteLater()
        driver.app.processEvents()
    CONFIG.clear()
    CONFIG.update(saved_config)


@pytest.fixture
def scripted(make_driver, tmp_path):
    """Return ``open_wizard(answers, hub=, local=)`` -> (driver, docker)."""
    def open_wizard(answers=None, *, hub=(PUBLIC,), local=()):
        docker = ScriptedDocker(tmp_path / 'docker', hub=hub, local=local)
        return make_driver(docker.bin, PULL_YES if answers is None else answers, first_run=not local), docker

    return open_wizard


def _choose(driver, *, pull=True, dev=True, source=True):
    """Tick the setup steps on the Setup Guide page and click on to the last input page."""
    wizard = driver.wizard
    driver.go_to(wizard._intro_page_id)
    driver.set_checked(wizard.pull_public_images, pull)
    driver.set_checked(wizard.build_custom_image, dev)
    driver.set_checked(wizard.install_source_workspace, source)
    driver.go_to(wizard._source_page_id)


def _saved_settings(tmp_path):
    path = tmp_path / 'gui_settings.yaml'   # the window also saves its layout and the like here
    return yaml.safe_load(path.read_text(encoding='utf-8')) if path.exists() else {}


# ---- the combinations of setup steps

def test_all_steps_on_a_new_machine(scripted, tmp_path):
    driver, docker = scripted()
    _choose(driver)
    driver.start_setup()
    driver.wait_for_setup()

    assert docker.setup_calls() == [f'pull {PUBLIC}', f'build {DEV}', f'install {DEV}']
    assert driver.answered == [PULL]
    assert 'Setup finished successfully.' in driver.summary()
    assert 'Installed application launcher' in driver.summary()
    assert f'Installed source workspace: {tmp_path / "ros_ws" / WORKSPACE}' in driver.summary()

    driver.finish()
    saved = _saved_settings(tmp_path)
    assert saved['setup_wizard']['completed'] is True
    assert saved['images']['default'] == PUBLIC
    assert driver.window._workspace_registry.get(WORKSPACE) is not None


@pytest.mark.parametrize('local, install_image', [
    ((), PUBLIC),          # DEV is a local-only tag: Docker Hub answers "not found" for it
    ((PUBLIC, DEV), DEV),  # built by an earlier setup
], ids=['dev-image-never-built', 'dev-image-built-earlier'])
def test_source_workspace_without_building_the_dev_image(scripted, local, install_image):
    driver, docker = scripted(local=local)
    _choose(driver, dev=False)
    driver.start_setup()
    driver.wait_for_setup()

    assert docker.setup_calls() == [f'pull {PUBLIC}', f'install {install_image}']
    assert 'Setup finished successfully.' in driver.summary(), driver.progress_text()


def test_source_workspace_alone_on_a_new_machine(scripted):
    driver, docker = scripted({})
    _choose(driver, pull=False, dev=False)
    driver.start_setup()
    driver.wait_for_setup()

    assert docker.setup_calls() == [f'install {PUBLIC}']
    assert 'Setup finished successfully.' in driver.summary(), driver.progress_text()


def test_dev_image_alone(scripted):
    driver, docker = scripted({})
    _choose(driver, pull=False, source=False)
    driver.start_setup()
    driver.wait_for_setup()

    assert docker.setup_calls() == [f'build {DEV}']
    assert DEV in docker.local_images()
    assert 'Setup finished successfully.' in driver.summary()


def test_skip_this_step_on_every_page_only_saves_the_settings(scripted, tmp_path):
    driver, docker = scripted({})
    wizard = driver.wizard
    driver.go_to(wizard._image_page_id)
    driver.skip_step()
    assert wizard.currentId() == wizard._dev_page_id
    driver.skip_step()
    assert wizard.currentId() == wizard._source_page_id
    driver.skip_step()   # on the last input page it also starts the setup
    driver.wait_for_setup()

    assert docker.setup_calls() == []
    assert 'Setup finished successfully.' in driver.summary()
    driver.finish()
    assert _saved_settings(tmp_path)['setup_wizard']['completed'] is True


def test_manual_pull_waits_for_the_users_confirmation(scripted):
    driver, docker = scripted({'Manual Docker Pull': 'I Pulled These Images'}, local=(PUBLIC,))
    wizard = driver.wizard
    wizard.public_image_pull_mode.setCurrentIndex(wizard.public_image_pull_mode.findData('manual'))
    _choose(driver, dev=False, source=False)
    driver.start_setup()
    driver.wait_for_setup()

    assert driver.answered == ['Manual Docker Pull']
    assert docker.setup_calls() == []
    assert f'Manual pull confirmed for: {PUBLIC}' in driver.summary()


def test_new_workspace_becomes_active_when_the_user_asks_for_it(scripted):
    driver, docker = scripted({**PULL_YES, 'Switch ROS 1 Workspace': 'Yes'}, local=(PUBLIC,))
    _choose(driver)
    driver.set_checked(driver.wizard.activate_source_workspace, True)
    driver.start_setup()
    driver.wait_for_setup()

    assert 'Setup finished successfully.' in driver.summary()
    assert driver.window._workspace_registry.active == WORKSPACE
    assert driver.window._selected_image == DEV


@pytest.mark.parametrize('same_as_login', [True, False], ids=['login-name', 'another-name'])
def test_containers_run_as_the_host_user_chosen_in_the_wizard(scripted, tmp_path, same_as_login):
    driver, docker = scripted()
    login = CONFIG['process']['compose_run_env']['MOBIPICK_HOST_USER']
    name = login if same_as_login else 'someone_else'
    driver.wizard.host_user_edit.setText(name)
    _choose(driver)
    driver.start_setup()
    driver.wait_for_setup()

    assert 'Setup finished successfully.' in driver.summary(), driver.progress_text()
    # the simulation and the tools start later with the saved profile
    profile = next(p for p in _saved_settings(tmp_path)['images']['profiles'] if p.get('ref') == DEV)
    assert profile['user'] == ('host' if same_as_login else name), 'the login name is not written into the settings'
    assert driver.window._image_container_user(DEV) == name


def test_display_access_goes_to_the_login_user_when_the_host_does_not_know_the_container_user(monkeypatch):
    window = MainWindow.__new__(MainWindow)
    login = getpass.getuser()
    for container_user, principal in (('no_such_user_here', login), ('root', 'root'), (login, login)):
        monkeypatch.setattr(window, '_image_container_user', lambda user=container_user: user)
        assert window._display_access_user() == principal


# ---- buttons

def test_back_and_next_are_grey_only_while_the_setup_runs(scripted):
    driver, docker = scripted()
    docker.hold('build')
    _choose(driver)
    assert not driver.can_click(QWizard.NextButton), 'only Start Setup leaves the last input page'
    driver.start_setup()
    driver.wait_until(lambda: docker.started('build'), 'the build runs')

    assert driver.wizard.currentId() == driver.wizard._progress_page_id
    assert not driver.can_click(QWizard.NextButton)
    assert not driver.can_click(QWizard.BackButton)
    assert 'Step 2/3' in driver.wizard.progress_status_label.text()

    docker.release('build')
    driver.wait_for_setup()
    assert not driver.can_click(QWizard.BackButton)
    driver.finish()


def test_back_keeps_the_choices(scripted):
    driver, docker = scripted()
    _choose(driver, dev=False)
    while driver.wizard.currentId() != driver.wizard._hardware_page_id:
        driver.back()
    assert not driver.can_click(QWizard.BackButton)
    driver.go_to(driver.wizard._source_page_id)
    driver.start_setup()
    driver.wait_for_setup()

    assert docker.setup_calls() == [f'pull {PUBLIC}', f'install {PUBLIC}']


def test_cancel_before_the_setup_changes_nothing(scripted, tmp_path):
    driver, docker = scripted({})
    _choose(driver)
    driver.cancel()

    assert docker.setup_calls() == []
    assert 'setup_wizard' not in _saved_settings(tmp_path)
    assert not (tmp_path / 'ros_ws').exists()


def test_cancel_while_the_setup_runs_starts_no_further_step(scripted):
    driver, docker = scripted()
    docker.hold('pull')
    _choose(driver)
    driver.start_setup()
    driver.wait_until(lambda: docker.started('pull'), 'the pull runs')
    process = driver.window._setup_wizard_process_tabs[0].proc
    driver.cancel()
    driver.wait_until(lambda: process.state() == process.NotRunning, 'the pull is stopped')
    docker.release('pull')
    for _ in range(20):
        driver.app.processEvents()

    assert docker.setup_calls() == [f'pull {PUBLIC}']


def test_declined_pull_leaves_the_wizard_ready_for_another_try(scripted):
    driver, docker = scripted({PULL: 'Cancel'})
    _choose(driver, dev=False)
    driver.start_setup()
    assert driver.wizard.currentId() == driver.wizard._source_page_id
    assert docker.setup_calls() == []

    driver.answers = PULL_YES
    driver.start_setup()
    driver.wait_for_setup()
    assert docker.setup_calls() == [f'pull {PUBLIC}', f'install {PUBLIC}']


# ---- failures the user must see

@pytest.mark.parametrize('step, calls', [
    ('pull', 1), ('build', 2), ('install', 3),
])
def test_a_failed_step_stops_the_setup_and_reaches_the_summary(scripted, step, calls):
    driver, docker = scripted()
    docker.fail(step)
    _choose(driver)
    driver.start_setup()
    driver.wait_for_setup()

    assert f'scripted {step} failure' in driver.progress_text()
    assert 'Setup finished with errors.' in driver.summary()
    assert 'Failed: ' in driver.summary()
    assert len(docker.setup_calls()) == calls, 'no step may run after the failed one'
    driver.finish()


def test_a_public_image_missing_on_docker_hub_is_reported(scripted):
    driver, docker = scripted(hub=())
    _choose(driver)
    driver.start_setup()
    driver.wait_for_setup()

    assert f'{PUBLIC}: not found' in driver.progress_text()
    assert 'Setup finished with errors.' in driver.summary()
    assert docker.setup_calls() == [f'pull {PUBLIC}']


def test_an_incomplete_source_page_names_the_missing_field(scripted):
    driver, docker = scripted({'Install mobipick_labs Source': 'OK'})
    _choose(driver)
    driver.wizard.source_repository_edit.clear()
    driver.start_setup()
    driver.wait_until(lambda: driver.answered, 'the warning is answered')

    assert driver.wizard.currentId() == driver.wizard._source_page_id
    assert docker.setup_calls() == []


# ---- the same clicks with the real Docker

_LIVE_DOCKER = r'''#!/bin/bash
# Only the commands of the setup itself reach the real Docker: the main window also stops containers by fixed names,
# which could belong to a simulation that runs on this machine.
echo "$*" >> __LOG__
case "$1 $2" in
    "images "*|"image inspect"|"network ls"|"network create"|"pull "*|"build "*|"compose run") exec __DOCKER__ "$@" ;;
esac
exit 1
'''


@pytest.fixture
def live_docker(monkeypatch, tmp_path):
    """The real Docker behind a filter; removes the test's containers, files and development image afterwards."""
    fence = Path(shutil.which('docker')).parent   # the suite's fake docker, see tests/conftest.py
    path = os.pathsep.join(p for p in os.environ['PATH'].split(os.pathsep) if Path(p) != fence)
    real = shutil.which('docker', path=path)
    if real is None:
        pytest.skip('no docker command')
    monkeypatch.setenv('PATH', path)
    monkeypatch.delenv('DOCKER_HOST')
    log = tmp_path / 'docker_calls'
    log.touch()
    bin_dir = tmp_path / 'live_bin'
    bin_dir.mkdir()
    write_executable(
        bin_dir / 'docker',
        _LIVE_DOCKER.replace('__LOG__', shlex.quote(str(log))).replace('__DOCKER__', shlex.quote(real)),
    )
    yield bin_dir
    for name in set(re.findall(r'--name (mobipick-source-[0-9a-f]+)', log.read_text(encoding='utf-8'))):
        subprocess.run([real, 'rm', '-f', name], capture_output=True, check=False)
    # the install in the public image runs as root: only a container can remove its files
    subprocess.run([
        real, 'run', '--rm', '--entrypoint', 'rm', '-v', f'{tmp_path}:/live_test', PUBLIC, '-rf', '/live_test/ros_ws',
    ], capture_output=True, check=False)
    subprocess.run([real, 'image', 'rm', LIVE_DEV], capture_output=True, check=False)


LIVE_DEV = 'ozkrelo/x_mobipick_labs:wizard_live_test'   # a tag of its own: never the user's development image


@pytest.mark.skipif(
    os.environ.get('MOBIPICK_GUI_WIZARD_LIVE', '').strip().lower() not in {'1', 'true', 'yes'},
    reason='set MOBIPICK_GUI_WIZARD_LIVE=1: uses the real Docker and takes 10 minutes or more per variant',
)
@pytest.mark.parametrize('dev', [True, False], ids=['with-dev-image', 'public-image-only'])
def test_live_setup_installs_a_workspace_that_can_launch_the_demo(live_docker, make_driver, tmp_path, dev):
    # the container runs as the login user, so the development image needs that user
    driver = make_driver(live_docker, PULL_YES, host_user=getpass.getuser())
    driver.wizard.target_image_edit.setText(LIVE_DEV)
    driver.wizard.source_image_edit.setText(LIVE_DEV)
    _choose(driver, dev=dev)
    driver.start_setup()
    try:
        driver.wait_for_setup(timeout=3600)
    finally:
        (tmp_path / 'progress.log').write_text(driver.progress_text(), encoding='utf-8')
        print(f'\nprogress log: {tmp_path / "progress.log"}')

    assert 'Setup finished successfully.' in driver.summary(), driver.progress_text()[-4000:]
    driver.finish()

    workspace = tmp_path / 'ros_ws' / WORKSPACE
    # the build writes absolute paths and symlinks of the container's side, so mount it at that same place
    built = re.search(r'Built and sourced (\S+)/devel/setup\.bash', (tmp_path / 'progress.log').read_text(encoding='utf-8'))
    assert built and os.path.lexists(workspace / 'devel' / 'setup.bash')
    inside = built.group(1)
    launch = subprocess.run([
        shutil.which('docker', path=os.environ['PATH'].split(os.pathsep, 1)[1]), 'run', '--rm',
        '--entrypoint', 'bash', '-v', f'{workspace}:{inside}', LIVE_DEV if dev else PUBLIC, '-c',
        f'source {shlex.quote(inside)}/devel/setup.bash && rospack find tables_demo_bringup'
        ' && roslaunch --nodes tables_demo_bringup demo_sim.launch world_config:=moelk_tables',
    ], capture_output=True, text=True, check=False)
    assert launch.returncode == 0, launch.stderr
    assert inside in launch.stdout, 'the demo must come from the new workspace, not from the image'
