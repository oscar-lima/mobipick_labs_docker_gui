import copy
import os
import threading
import time
from types import SimpleNamespace

os.environ['QT_QPA_PLATFORM'] = 'offscreen'

import pytest
from PyQt5.QtWidgets import QApplication, QDialog, QLabel, QTextEdit, QWizard

from mobipick_gui.config import CONFIG
import mobipick_gui.main_window as main_window_module
from mobipick_gui.main_window import ImageBlacklistDialog, MainWindow
from mobipick_gui.process_tab import ProcessTab
from mobipick_gui.setup_wizard import (
    HostDependency,
    ImageSetupWizard,
    SetupWizardSelection,
)
from mobipick_gui.workspaces import RosWorkspace, WorkspaceRegistry


def _process_until(app, predicate, timeout=1.0):
    deadline = time.monotonic() + timeout
    while not predicate() and time.monotonic() < deadline:
        app.processEvents()


def test_wizard_parses_newline_and_comma_image_lists():
    images = ImageSetupWizard._parse_image_list(
        'ozkrelo/mobipick_labs:noetic, ozkrelo/x_mobipick_labs:noetic-v1.2\n'
        'ozkrelo/mobipick_labs:noetic'
    )

    assert images == [
        'ozkrelo/mobipick_labs:noetic',
        'ozkrelo/x_mobipick_labs:noetic-v1.2',
    ]


def test_wizard_collects_source_workspace_selection(tmp_path):
    app = QApplication.instance() or QApplication([])
    wizard = ImageSetupWizard(
        public_images=['ozkrelo/x_mobipick_labs:noetic-v1.2'],
        default_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        host_user='testuser',
        host_uid='1001',
        host_gid='1001',
        base_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        target_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
        workspace_names=['gpt_ws'],
        configuration_paths=[('Workspace registry', str(tmp_path / 'workspaces.yaml'))],
        source_master_folder=str(tmp_path / 'master'),
        source_workspace_name='clean_mobipick_labs_ws',
        source_repository='https://github.com/DFKI-NI/mobipick_labs.git',
        source_branch='noetic',
        source_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
        install_source_default=True,
        image_blacklist=['*n8n*'],
    )

    selection = wizard.selection()

    assert selection.install_source_workspace is True
    assert selection.source_master_folder == str(tmp_path / 'master')
    assert selection.source_workspace_name == 'clean_mobipick_labs_ws'
    assert selection.source_repository.endswith('mobipick_labs.git')
    assert selection.source_branch == 'noetic'
    assert selection.source_image == 'ozkrelo/x_mobipick_labs:host_user_from_1.2'
    assert selection.image_blacklist == ['*n8n*']
    assert selection.public_image_pull_mode == 'gui'
    assert selection.install_desktop_launcher is True

    wizard.public_image_pull_mode.setCurrentIndex(
        wizard.public_image_pull_mode.findData('manual')
    )

    assert wizard.selection().public_image_pull_mode == 'manual'

    wizard._skip_step(wizard.install_source_workspace)

    assert wizard.selection().install_source_workspace is False

    wizard.deleteLater()
    app.processEvents()


def test_wizard_setup_guide_learn_more_explains_checkboxes(tmp_path):
    app = QApplication.instance() or QApplication([])
    wizard = ImageSetupWizard(
        public_images=['ozkrelo/x_mobipick_labs:noetic-v1.2'],
        default_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        host_user='testuser',
        host_uid='1001',
        host_gid='1001',
        base_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        target_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
        workspace_names=[],
        configuration_paths=[],
        source_master_folder=str(tmp_path / 'master'),
        source_workspace_name='clean_mobipick_labs_ws',
        source_repository='https://github.com/DFKI-NI/mobipick_labs.git',
        source_branch='noetic',
        source_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
    )

    wizard._show_setup_options_help()
    app.processEvents()

    assert wizard._setup_options_dialog is not None
    detail_edits = wizard._setup_options_dialog.findChildren(QTextEdit)
    assert len(detail_edits) == 1
    details = detail_edits[0].toPlainText()
    assert 'Pull public Mobipick images' in details
    assert 'Downloads the public Docker images' in details
    assert 'Build a host-user development image' in details
    assert 'container user matching your host user' in details
    assert 'Clone and build mobipick_labs from source on this PC' in details
    assert 'Creates a host workspace for mobipick_labs' in details
    assert 'Install the app launcher and add it to the Ubuntu dock' in details
    assert 'one-click launching' in details
    assert 'Remember setup as completed' in details
    assert 'wizard remains available from the Tools menu' in details

    wizard.close()
    wizard.deleteLater()
    app.processEvents()


def test_wizard_page_titles_show_step_position(tmp_path):
    app = QApplication.instance() or QApplication([])
    wizard = ImageSetupWizard(
        public_images=['ozkrelo/x_mobipick_labs:noetic-v1.2'],
        default_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        host_user='testuser',
        host_uid='1001',
        host_gid='1001',
        base_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        target_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
        workspace_names=[],
        configuration_paths=[],
        source_master_folder=str(tmp_path / 'master'),
        source_workspace_name='clean_mobipick_labs_ws',
        source_repository='https://github.com/DFKI-NI/mobipick_labs.git',
        source_branch='noetic',
        source_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
    )
    expected_titles = [
        'Step 1/9: System Compatibility',
        'Step 2/9: Host Dependencies',
        'Step 3/9: NVIDIA Container Toolkit',
        'Step 4/9: Setup Guide',
        'Step 5/9: Public Images',
        'Step 6/9: Development Image',
        'Step 7/9: Source Workspace',
    ]

    wizard.show()
    app.processEvents()
    for expected_title in expected_titles:
        assert wizard.currentPage().title() == expected_title
        if expected_title != expected_titles[-1]:
            wizard.next()
            app.processEvents()

    assert wizard.page(wizard._progress_page_id).title() == 'Step 8/9: Run Setup'
    assert (
        wizard.page(wizard._summary_page_id).title()
        == 'Step 9/9: Setup Summary'
    )

    wizard.deleteLater()
    app.processEvents()


def test_wizard_describes_compatibility_and_provides_nvidia_actions(tmp_path):
    app = QApplication.instance() or QApplication([])
    wizard = ImageSetupWizard(
        public_images=['ozkrelo/x_mobipick_labs:noetic-v1.2'],
        default_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        host_user='testuser',
        host_uid='1001',
        host_gid='1001',
        base_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        target_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
        workspace_names=[],
        source_master_folder=str(tmp_path / 'master'),
    )

    warning_text = ' '.join(
        label.text() for label in wizard.page(
            wizard._hardware_page_id
        ).findChildren(QLabel)
    )
    assert 'Check operating system and hardware compatibility' in warning_text
    assert 'Ubuntu 22.04 LTS and Ubuntu 24.04 LTS' in warning_text
    assert 'dedicated, CUDA capable NVIDIA GPU' in warning_text
    assert 'about 500 MiB of GPU memory' in warning_text
    assert 'NVIDIA Quadro RTX 4000' in warning_text
    assert 'untested or unsupported system' in warning_text
    assert wizard.NVIDIA_TOOLKIT_URL == wizard.nvidia_url_edit.text()
    assert wizard.NVIDIA_TEST_COMMAND == wizard.nvidia_test_command_edit.text()

    wizard._copy_nvidia_url()
    assert QApplication.clipboard().text() == wizard.NVIDIA_TOOLKIT_URL
    wizard._copy_nvidia_test_command()
    assert QApplication.clipboard().text() == wizard.NVIDIA_TEST_COMMAND

    wizard.deleteLater()
    app.processEvents()


def test_nvidia_gpu_test_requires_driver_cuda_and_gpu_evidence():
    output = '''
NVIDIA-SMI 535.86.10    Driver Version: 535.86.10    CUDA Version: 12.2
|   0  Tesla T4            On   | 00000000:00:1E.0 Off |
'''

    assert ImageSetupWizard._nvidia_test_passed(0, output)
    assert not ImageSetupWizard._nvidia_test_passed(1, output)
    assert not ImageSetupWizard._nvidia_test_passed(
        0,
        'NVIDIA-SMI 535.86.10 Driver Version: 535.86.10',
    )


def test_wizard_dependency_page_builds_copyable_install_command(tmp_path):
    app = QApplication.instance() or QApplication([])
    refreshed = []

    def refresh_dependencies():
        refreshed.append(True)
        return [
            HostDependency(
                key='docker',
                label='Docker Engine',
                package='docker-ce',
                installed=True,
                reason='Required to run containers.',
                required=True,
            ),
            HostDependency(
                key='wmctrl',
                label='wmctrl',
                package='wmctrl',
                installed=False,
                reason='Optional window layout support.',
            ),
            HostDependency(
                key='gnome_window_extension',
                label='GNOME Shell window extension',
                package='',
                installed=False,
                reason='Optional native Wayland window support.',
                install_commands=[
                    '# Install the extension once.',
                    'mobipick-labs-docker-gui --install-gnome-window-extension',
                    '# Log out and back in once.',
                ],
            ),
            HostDependency(
                key='ffmpeg',
                label='FFmpeg',
                package='ffmpeg',
                installed=True,
                reason='Optional recording support.',
            ),
        ]

    wizard = ImageSetupWizard(
        public_images=['ozkrelo/x_mobipick_labs:noetic-v1.2'],
        default_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        host_user='testuser',
        host_uid='1001',
        host_gid='1001',
        base_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        target_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
        workspace_names=[],
        configuration_paths=[],
        source_master_folder=str(tmp_path / 'master'),
        source_workspace_name='clean_mobipick_labs_ws',
        source_repository='https://github.com/DFKI-NI/mobipick_labs.git',
        source_branch='noetic',
        source_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
        host_dependencies=[
            HostDependency(
                key='docker',
                label='Docker Engine',
                package='docker-ce',
                installed=False,
                reason='Required to run containers.',
                required=True,
            ),
            HostDependency(
                key='wmctrl',
                label='wmctrl',
                package='wmctrl',
                installed=False,
                reason='Optional window layout support.',
            ),
            HostDependency(
                key='gnome_window_extension',
                label='GNOME Shell window extension',
                package='',
                installed=False,
                reason='Optional native Wayland window support.',
                install_commands=[
                    '# Install the extension once.',
                    'mobipick-labs-docker-gui --install-gnome-window-extension',
                    '# Log out and back in once.',
                ],
            ),
            HostDependency(
                key='ffmpeg',
                label='FFmpeg',
                package='ffmpeg',
                installed=True,
                reason='Optional recording support.',
            ),
        ],
        host_dependency_refresher=refresh_dependencies,
    )
    command = wizard.dependency_command_edit.toPlainText()
    assert command.startswith(
        "# Install the tools needed to add Docker's package repository."
    )
    assert "bash <<" not in command
    assert 'confirm_step' not in command
    assert 'SETUP_STEP_' not in command
    assert 'https://download.docker.com/linux/ubuntu' in command
    assert 'sudo apt install -y ca-certificates curl' in command
    assert 'signed-by=/etc/apt/keyrings/docker.asc' in command
    assert 'docker-ce docker-ce-cli containerd.io' in command
    assert 'docker-buildx-plugin docker-compose-plugin' in command
    assert 'sudo apt install -y wmctrl' in command
    assert 'mobipick-labs-docker-gui --install-gnome-window-extension' in command
    assert '# Log out and back in once.' in command
    assert 'ffmpeg' not in command
    assert 'sudo usermod -aG docker "$USER"' in command
    assert wizard.copy_dependency_command_button.text() == 'Copy Commands'
    assert wizard.dependency_done_button.text() == 'Run Checks'

    wizard._dependency_checkboxes['wmctrl'].setChecked(False)
    wizard._dependency_checkboxes['gnome_window_extension'].setChecked(False)
    command = wizard.dependency_command_edit.toPlainText()
    assert 'docker-ce docker-ce-cli containerd.io' in command
    assert 'wmctrl' not in command
    assert '--install-gnome-window-extension' not in command

    wizard._mark_selected_dependencies_done()

    assert refreshed == [True]
    assert not wizard._dependency_checkboxes['docker'].isChecked()
    assert wizard._dependency_checkboxes['wmctrl'].isChecked()
    refreshed_command = wizard.dependency_command_edit.toPlainText()
    assert refreshed_command == (
        '# Refresh Ubuntu package information.\n'
        'sudo apt update\n\n'
        '# Install the selected host tools.\n'
        'sudo apt install -y wmctrl\n\n'
        '# Install the extension once.\n'
        'mobipick-labs-docker-gui --install-gnome-window-extension\n'
        '# Log out and back in once.'
    )
    assert 'download.docker.com' not in refreshed_command

    wizard.close()
    wizard.deleteLater()
    app.processEvents()


def test_wizard_dependency_check_opens_bug_report_for_failures(tmp_path):
    app = QApplication.instance() or QApplication([])
    reports = []

    def refresh_dependencies():
        return [
            HostDependency(
                key='docker',
                label='Docker Engine',
                package='docker-ce',
                installed=False,
                reason='"docker ps" failed: permission denied',
                required=True,
            ),
            HostDependency(
                key='docker_compose',
                label='Docker Compose plugin',
                package='docker-compose-plugin',
                installed=False,
                reason='"docker compose version" failed: no compose command',
                required=True,
            ),
        ]

    wizard = ImageSetupWizard(
        public_images=['ozkrelo/x_mobipick_labs:noetic-v1.2'],
        default_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        host_user='testuser',
        host_uid='1001',
        host_gid='1001',
        base_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        target_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
        workspace_names=[],
        configuration_paths=[],
        source_master_folder=str(tmp_path / 'master'),
        source_workspace_name='clean_mobipick_labs_ws',
        source_repository='https://github.com/DFKI-NI/mobipick_labs.git',
        source_branch='noetic',
        source_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
        host_dependencies=refresh_dependencies(),
        host_dependency_refresher=refresh_dependencies,
        host_dependency_report_handler=reports.append,
    )

    wizard._mark_selected_dependencies_done()

    assert wizard.dependency_report_button.isEnabled()
    assert 'Some host dependency checks still failed' in (
        wizard.dependency_result_label.text()
    )

    wizard._open_dependency_report()

    assert reports
    assert 'Docker Engine' in reports[-1]
    assert 'permission denied' in reports[-1]
    assert 'docker-compose-plugin' in reports[-1]

    wizard.close()
    wizard.deleteLater()
    app.processEvents()


def test_wizard_dependency_check_shows_explained_results(tmp_path):
    app = QApplication.instance() or QApplication([])

    def refresh_dependencies():
        return [
            HostDependency(
                key='docker',
                label='Docker Engine',
                package='docker-ce',
                installed=True,
                reason='"docker ps" succeeded',
                required=True,
                check_commands=['command -v docker', 'docker ps'],
            ),
            HostDependency(
                key='wmctrl',
                label='wmctrl',
                package='wmctrl',
                installed=True,
                reason='found at /usr/bin/wmctrl',
                check_commands=['command -v wmctrl'],
            ),
        ]

    wizard = ImageSetupWizard(
        public_images=['ozkrelo/x_mobipick_labs:noetic-v1.2'],
        default_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        host_user='testuser',
        host_uid='1001',
        host_gid='1001',
        base_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        target_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
        workspace_names=[],
        configuration_paths=[],
        source_master_folder=str(tmp_path / 'master'),
        source_workspace_name='clean_mobipick_labs_ws',
        source_repository='https://github.com/DFKI-NI/mobipick_labs.git',
        source_branch='noetic',
        source_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
        host_dependencies=refresh_dependencies(),
        host_dependency_refresher=refresh_dependencies,
    )

    wizard._mark_selected_dependencies_done()
    app.processEvents()

    assert wizard._dependency_details_dialog is not None
    detail_edits = wizard._dependency_details_dialog.findChildren(QTextEdit)
    assert len(detail_edits) == 2
    details = detail_edits[0].toPlainText()
    commands = detail_edits[1].toPlainText()
    assert 'Everything OK' in details
    assert 'All configured host dependency checks passed.' in details
    assert 'Check: Docker Engine' in details
    assert 'Result: OK' in details
    assert (
        'Why: This is a required host dependency. Apt package: docker-ce.'
        in details
    )
    assert 'Evidence: "docker ps" succeeded' in details
    assert 'Check: wmctrl' in details
    assert 'Evidence: found at /usr/bin/wmctrl' in details
    assert '# Docker Engine (OK)' in commands
    assert 'command -v docker' in commands
    assert 'docker ps' in commands
    assert '# wmctrl (OK)' in commands
    assert 'command -v wmctrl' in commands

    wizard.close()
    wizard.deleteLater()
    app.processEvents()


def test_host_dependency_checks_report_docker_install_details(monkeypatch):
    monkeypatch.setenv('XDG_SESSION_TYPE', 'x11')
    monkeypatch.setattr(
        main_window_module.shutil,
        'which',
        lambda name: '/usr/bin/docker' if name == 'docker' else None,
    )
    monkeypatch.setattr(
        MainWindow,
        '_docker_apt_candidate_status',
        classmethod(
            lambda cls, packages: (
                False,
                'docker-compose-plugin: (none); missing candidates: docker-compose-plugin',
            )
        ),
    )

    def fake_shell_status(command, timeout=4.0):
        if 'download.docker.com/linux/ubuntu' in command:
            return False, 'no Docker apt source'
        if 'snap list docker' in command:
            return False, 'Name    Version\n'
        if command == 'ps -p 1 -o comm=':
            return True, 'systemd'
        return True, ''

    def fake_command_status(args, timeout=4.0):
        if args == ['docker', 'ps']:
            return False, 'Cannot connect to the Docker daemon'
        if args == ['systemctl', 'is-active', 'docker']:
            return False, 'inactive'
        if args == ['systemctl', 'is-active', 'containerd']:
            return False, 'failed'
        if args == ['id', '-nG']:
            return True, 'rasputin sudo'
        if args == ['ls', '-l', '/var/run/docker.sock']:
            return True, 'srw-rw---- root docker /var/run/docker.sock'
        if args == ['docker', 'compose', 'version']:
            return False, 'docker: compose is not a docker command'
        if args == ['docker', 'compose', 'run', '--help']:
            return False, 'docker: compose is not a docker command'
        raise AssertionError(f'unexpected command: {args}')

    monkeypatch.setattr(
        MainWindow,
        '_host_shell_status',
        classmethod(lambda cls, command, timeout=4.0: fake_shell_status(command, timeout)),
    )
    monkeypatch.setattr(
        MainWindow,
        '_host_command_status',
        staticmethod(fake_command_status),
    )

    window = MainWindow.__new__(MainWindow)
    deps = window._host_dependency_statuses()
    docker = next(dep for dep in deps if dep.key == 'docker')
    compose = next(dep for dep in deps if dep.key == 'docker_compose')

    assert not docker.installed
    assert 'Cannot connect to the Docker daemon' in docker.reason
    assert 'no Docker apt source' in docker.reason
    assert 'docker-compose-plugin: (none)' in docker.reason
    assert 'Snap Docker appears to be installed' in docker.reason
    assert 'docker service is not active: inactive' in docker.reason
    assert 'Current groups: rasputin sudo' in docker.reason
    assert not compose.installed
    assert 'docker compose version' in compose.reason
    assert 'docker-compose-plugin: (none)' in compose.reason


def test_wizard_start_setup_shows_progress_then_summary(tmp_path):
    app = QApplication.instance() or QApplication([])
    wizard = ImageSetupWizard(
        public_images=['ozkrelo/x_mobipick_labs:noetic-v1.2'],
        default_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        host_user='testuser',
        host_uid='1001',
        host_gid='1001',
        base_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        target_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
        workspace_names=[],
        configuration_paths=[],
        source_master_folder=str(tmp_path / 'master'),
        source_workspace_name='clean_mobipick_labs_ws',
        source_repository='https://github.com/DFKI-NI/mobipick_labs.git',
        source_branch='noetic',
        source_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
    )

    def start_setup(_selection):
        wizard.begin_setup()
        wizard.append_progress_html('<b>Running install</b>')
        wizard.complete_setup(
            success=True,
            summary_lines=['Installed source workspace.'],
        )
        return True

    wizard.set_setup_start_handler(start_setup)
    wizard.show()
    app.processEvents()
    while wizard.currentId() != wizard._source_page_id:
        wizard.next()
        app.processEvents()
    wizard.accept()
    wizard.progress_log._flush()

    assert wizard.currentId() == wizard._progress_page_id
    assert wizard.button(QWizard.NextButton).isEnabled()
    assert 'Running install' in wizard.progress_log.toHtml()

    wizard.next()

    assert wizard.currentId() == wizard._summary_page_id
    assert wizard.buttonText(QWizard.FinishButton) == 'Finish Setup'
    assert wizard.summary_edit.toPlainText() == 'Installed source workspace.'

    wizard.deleteLater()
    app.processEvents()


def test_wizard_simulation_visibility_failure_packages_output(tmp_path):
    app = QApplication.instance() or QApplication([])
    started = []
    stopped = []
    reports = []
    wizard = ImageSetupWizard(
        public_images=['ozkrelo/x_mobipick_labs:noetic-v1.2'],
        default_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        host_user='testuser',
        host_uid='1001',
        host_gid='1001',
        base_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        target_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
        workspace_names=[],
        source_master_folder=str(tmp_path / 'master'),
        simulation_test_start_handler=lambda: started.append(True) or True,
        simulation_test_stop_handler=lambda: stopped.append(True),
        simulation_test_report_handler=reports.append,
    )

    wizard.run_simulation_test_button.click()
    wizard.simulation_test_output.enqueue(
        False,
        'Gazebo transport error: cannot open display :1\n',
    )
    wizard.simulation_test_output._flush()

    assert started == [True]
    assert not wizard.run_simulation_test_button.isEnabled()
    assert wizard.simulation_not_visible_button.isEnabled()

    wizard.simulation_not_visible_button.click()

    assert stopped == [True]
    assert len(reports) == 1
    assert 'User result: no Gazebo simulation window was visible' in reports[0]
    assert 'Gazebo transport error: cannot open display :1' in reports[0]
    assert 'still running or stopped by the user' in reports[0]

    wizard.deleteLater()
    app.processEvents()


def test_setup_simulation_test_prefers_simplest_portable_local_image():
    window = MainWindow.__new__(MainWindow)
    window._images_cfg = copy.deepcopy(CONFIG['images'])
    window._image_profiles = window._normalize_image_profiles(
        window._images_cfg['profiles']
    )
    default_image = 'ozkrelo/x_mobipick_labs:noetic-v1.2'
    custom_image = 'ozkrelo/x_mobipick_labs:test_user_from_1.2'
    x_image = 'ozkrelo/x_mobipick_labs:noetic-v1.1'
    labs_image = 'ozkrelo/mobipick_labs:noetic'
    unsupported_image = 'ozkrelo/mobipick:noetic-v1.1'
    window._image_choices = [
        custom_image,
        x_image,
        labs_image,
        unsupported_image,
    ]

    assert window._setup_simulation_test_image(default_image) == labs_image

    window._image_choices.remove(labs_image)
    assert window._setup_simulation_test_image(default_image) == x_image

    window._image_choices.clear()
    assert window._setup_simulation_test_image(default_image) == default_image


def test_setup_simulation_test_disables_host_workspace_and_uses_root(
    monkeypatch,
):
    started = {}

    class FakeSignal:
        def connect(self, callback):
            started['finished_callback'] = callback

    class FakeProcess:
        finished = FakeSignal()

        @staticmethod
        def waitForStarted(_timeout):
            return True

    class FakeProcessTab:
        def __init__(self, key, _label, _parent, **_kwargs):
            self.key = key
            self.proc = FakeProcess()
            self.environment_overrides = {}
            self.exec_id = ''
            self.container_name = ''
            started['tab'] = self

        @staticmethod
        def is_running():
            return False

        def set_environment_overrides(self, values):
            self.environment_overrides = dict(values)

        def start_program(self, program, args):
            started['program'] = program
            started['args'] = args

    class FakeOutput:
        def enqueue(self, _is_html, message):
            started.setdefault('output', []).append(message)

    class FakeWizard:
        simulation_test_output = FakeOutput()

        @staticmethod
        def selection():
            return type(
                'Selection',
                (),
                {'default_image': 'ozkrelo/x_mobipick_labs:noetic-v1.2'},
            )()

    basic_image = 'ozkrelo/mobipick_labs:noetic'
    workspace_env = {
        'MOBIPICK_WORKSPACE_ENABLED': '0',
        'MOBIPICK_WORKSPACE_NAME': '',
        'MOBIPICK_WORKSPACE_PATH': '',
        'MOBIPICK_WORKSPACE_SETUP': '',
        'MOBIPICK_WORKSPACE_DEVEL_PATHS': '',
        'MOBIPICK_WORKSPACE_BUILT': '0',
        'MOBIPICK_ROS_PACKAGE_PATH': '',
        'ROS_WORKSPACE': '',
        'MOBIPICK_WORKSPACE_MOUNT_SOURCE': '/tmp/empty-workspace',
        'MOBIPICK_WORKSPACE_MOUNT_TARGET': '/tmp/empty-workspace',
    }
    window = MainWindow.__new__(MainWindow)
    window._setup_wizard_process_tabs = []
    monkeypatch.setattr(main_window_module, 'ProcessTab', FakeProcessTab)
    monkeypatch.setattr(
        window,
        '_setup_simulation_test_image',
        lambda _default: basic_image,
    )
    monkeypatch.setattr(
        window,
        '_workspace_runtime_env',
        lambda workspace_name=None: dict(workspace_env),
    )
    monkeypatch.setattr(
        window,
        '_image_runtime_env',
        lambda _workspace_env, image_ref=None: {
            'MOBIPICK_CONTAINER_USER': 'testuser',
            'MOBIPICK_CONTAINER_ENTRYPOINT': '/entrypoint.sh',
            'MOBIPICK_CONTAINER_WORKDIR': '/tmp',
        },
    )
    monkeypatch.setattr(window, '_ensure_network', lambda **_kwargs: True)
    monkeypatch.setattr(
        window,
        '_claim_xhost',
        lambda *_args, **kwargs: kwargs.get('on_finished', lambda: None)(),
    )
    monkeypatch.setattr(window, '_release_xhost', lambda *_args, **_kwargs: None)
    monkeypatch.setattr(window, '_wrap_line_buffered', lambda command: command)

    def compose_env_args(overrides, **_kwargs):
        started['compose_overrides'] = dict(overrides)
        return ['--env', 'captured=1']

    monkeypatch.setattr(window, '_compose_env_args', compose_env_args)

    assert window._start_setup_simulation_test(FakeWizard())

    overrides = started['compose_overrides']
    assert overrides['MOBIPICK_IMAGE'] == basic_image
    assert overrides['MOBIPICK_CONTAINER_USER'] == 'root'
    assert overrides['MOBIPICK_WORKSPACE_ENABLED'] == '0'
    assert overrides['MOBIPICK_WORKSPACE_NAME'] == ''
    assert overrides['MOBIPICK_WORKSPACE_PATH'] == ''
    assert started['tab'].environment_overrides == overrides
    assert started['program'] == 'docker'
    assert started['args'][-1] == main_window_module.DEFAULT_BUTTON_COMMANDS['sim']
    assert basic_image in ''.join(started['output'])
    assert 'Host workspace mounting is disabled' in ''.join(started['output'])


def test_setup_wizard_progress_labels_selected_step_count(tmp_path, monkeypatch):
    app = QApplication.instance() or QApplication([])
    wizard = ImageSetupWizard(
        public_images=['ozkrelo/x_mobipick_labs:noetic-v1.2'],
        default_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        host_user='testuser',
        host_uid='1001',
        host_gid='1001',
        base_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        target_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
        workspace_names=[],
        configuration_paths=[],
        source_master_folder=str(tmp_path / 'master'),
        source_workspace_name='clean_mobipick_labs_ws',
        source_repository='https://github.com/DFKI-NI/mobipick_labs.git',
        source_branch='noetic',
        source_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
    )
    window = MainWindow.__new__(MainWindow)
    window._setup_wizard_process_tabs = []

    monkeypatch.setattr(
        window,
        '_setup_wizard_process_tab',
        lambda *_args, **_kwargs: object(),
    )
    monkeypatch.setattr(
        window,
        '_load_available_images',
        lambda show_feedback=False: None,
    )
    monkeypatch.setattr(window, '_log_info', lambda _message: None)

    def finish_immediately(*_args, on_finished=None, **_kwargs):
        assert on_finished is not None
        on_finished(0)
        return True

    monkeypatch.setattr(window, '_start_image_pulls', finish_immediately)
    monkeypatch.setattr(window, '_start_custom_image_build', finish_immediately)
    monkeypatch.setattr(
        window,
        '_start_source_workspace_install',
        finish_immediately,
    )

    selection = SetupWizardSelection(
        pull_public_images=True,
        public_images=['ozkrelo/x_mobipick_labs:noetic-v1.2'],
        default_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        build_custom_image=True,
        host_user='testuser',
        host_uid='1001',
        host_gid='1001',
        base_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        target_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
        compatible_workspace='',
        remember_completion=True,
        install_source_workspace=True,
        source_master_folder=str(tmp_path / 'master'),
        source_workspace_name='clean_mobipick_labs_ws',
        source_repository='https://github.com/DFKI-NI/mobipick_labs.git',
        source_branch='noetic',
        source_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
    )

    window._run_setup_wizard_sequence(
        wizard,
        selection,
        pull_public_images_automatically=True,
    )
    for _attempt in range(10):
        app.processEvents()
        if wizard._setup_complete:
            break
    wizard.progress_log._flush()

    progress_html = wizard.progress_log.toHtml()
    assert 'Step 1/3:' in progress_html
    assert 'Step 2/3:' in progress_html
    assert 'Step 3/3:' in progress_html
    assert 'Step 1/3 finished with code 0' in progress_html
    assert 'Step 3/3 finished with code 0' in progress_html

    wizard.deleteLater()
    app.processEvents()


def test_source_install_runs_in_the_public_image_when_the_dev_image_is_not_built(monkeypatch):
    # the host-user image is a local-only tag: without it on this machine and without
    # its build in this setup, Docker would ask Docker Hub for it and fail with 'not found'
    from mobipick_gui.setup_wizard import SetupWizardSelection
    import dataclasses
    fields = {f.name: f.default for f in dataclasses.fields(SetupWizardSelection)
              if f.default is not dataclasses.MISSING}
    base = dict(fields, pull_public_images=True, public_images=['ozkrelo/x_mobipick_labs:noetic-v2.0'],
                default_image='ozkrelo/x_mobipick_labs:noetic-v2.0', build_custom_image=False,
                host_user='testuser', host_uid='1001', host_gid='1001',
                compatible_workspace='', remember_completion=True,
                base_image='ozkrelo/x_mobipick_labs:noetic-v2.0',
                target_image='ozkrelo/x_mobipick_labs:testuser_user_from_2.0',
                source_image='ozkrelo/x_mobipick_labs:testuser_user_from_2.0')
    base = {k: v for k, v in base.items() if k in {f.name for f in dataclasses.fields(SetupWizardSelection)}}
    window = MainWindow.__new__(MainWindow)
    present = set()
    monkeypatch.setattr(MainWindow, '_local_image_exists', staticmethod(lambda ref: ref in present))

    assert window._source_install_image(SetupWizardSelection(**base)) == 'ozkrelo/x_mobipick_labs:noetic-v2.0'
    built_now = dict(base, build_custom_image=True)
    assert window._source_install_image(SetupWizardSelection(**built_now)) == base['target_image']
    present.add(base['target_image'])     # built in an earlier setup
    assert window._source_install_image(SetupWizardSelection(**base)) == base['target_image']
    own = dict(base, source_image='ozkrelo/x_mobipick_labs:my_own')   # typed in: kept
    assert window._source_install_image(SetupWizardSelection(**own)) == 'ozkrelo/x_mobipick_labs:my_own'


def test_custom_image_dockerfile_creates_host_user_image():
    dockerfile = MainWindow._custom_image_dockerfile(
        'ozkrelo/x_mobipick_labs:noetic-v1.2'
    )

    assert dockerfile.startswith('FROM ozkrelo/x_mobipick_labs:noetic-v1.2')
    assert 'ARG USER' in dockerfile
    assert 'useradd --no-log-init -m -u "${UID}"' in dockerfile
    assert 'useradd -m -u "${UID}"' not in dockerfile
    assert 'qtwayland5 sudo' in dockerfile
    # a dead mirror in the base image (403 from snapshots.ros.org) must not end the build
    assert '(apt-get update || \\' in dockerfile
    assert 'ENTRYPOINT ["/usr/local/bin/entrypoint_user.sh"]' in dockerfile


def test_setup_wizard_persists_custom_image_profile(
    tmp_path,
    monkeypatch,
):
    registry_path = tmp_path / 'workspaces.yaml'
    workspace_path = tmp_path / 'ros_ws' / 'gpt_ws'
    (workspace_path / 'src').mkdir(parents=True)
    registry = WorkspaceRegistry(registry_path)
    registry.master_folder = str(workspace_path.parent)
    registry.upsert(
        RosWorkspace(
            name='gpt_ws',
            path=str(workspace_path),
            image='ozkrelo/x_mobipick_labs:gpt_ws_from_host_user',
        )
    )
    registry.active = 'gpt_ws'
    registry.save()

    monkeypatch.setenv('MOBIPICK_WORKSPACE_CONFIG', str(registry_path))
    monkeypatch.setitem(CONFIG, 'images', copy.deepcopy(CONFIG['images']))
    monkeypatch.setattr(
        MainWindow,
        '_discover_filtered_image_records',
        lambda self: (
            [
                {'ref': 'ozkrelo/x_mobipick_labs:noetic-v1.1'},
                {'ref': 'ozkrelo/x_mobipick_labs:gpt_ws_from_host_user'},
            ],
            None,
        ),
    )
    monkeypatch.setattr(
        MainWindow,
        'update_sim_status_from_poll',
        lambda self, force=False: None,
    )
    started = {}
    monkeypatch.setattr(
        MainWindow,
        '_start_image_pulls',
        lambda self, images: started.setdefault('pulls', images),
    )
    monkeypatch.setattr(
        MainWindow,
        '_start_custom_image_build',
        lambda self, selection: started.setdefault('build', selection),
    )
    monkeypatch.setattr(
        MainWindow,
        '_confirm_host_image_pull',
        lambda self, images: True,
    )
    saved = {}
    monkeypatch.setattr(
        main_window_module,
        'save_user_config_update',
        lambda updates: saved.setdefault('updates', updates),
    )
    launcher_calls = []
    monkeypatch.setattr(
        main_window_module,
        'install_desktop_launcher',
        lambda: (
            launcher_calls.append(True)
            or (tmp_path / 'mobipick-labs-docker-gui.desktop', True)
        ),
    )

    app = QApplication.instance() or QApplication([])
    window = MainWindow(verbosity=1)
    window.poll_timer.stop()
    window._sigint_timer.stop()

    selection = SetupWizardSelection(
        pull_public_images=True,
        public_images=['ozkrelo/x_mobipick_labs:noetic-v1.1'],
        default_image='ozkrelo/x_mobipick_labs:noetic-v1.1',
        build_custom_image=True,
        host_user='testuser',
        host_uid='1001',
        host_gid='1001',
        base_image='ozkrelo/x_mobipick_labs:noetic-v1.2',
        target_image='ozkrelo/x_mobipick_labs:gpt_ws_from_host_user',
        compatible_workspace='gpt_ws',
        remember_completion=True,
        install_desktop_launcher=True,
    )

    window._apply_setup_wizard(selection)

    deadline = time.monotonic() + 1.0
    while 'pulls' not in started and time.monotonic() < deadline:
        app.processEvents()

    updates = saved['updates']
    assert updates['setup_wizard']['completed'] is True
    assert updates['images']['default'] == 'ozkrelo/x_mobipick_labs:noetic-v1.1'
    assert updates['images']['blacklist'] == []
    assert any(
        profile.get('ref') == 'ozkrelo/x_mobipick_labs:gpt_ws_from_host_user'
        and profile.get('compatible_workspaces') == ['gpt_ws']
        for profile in updates['images']['profiles']
    )
    assert started['pulls'] == ['ozkrelo/x_mobipick_labs:noetic-v1.1']
    assert started['build'] is selection
    assert launcher_calls == [True]

    window.deleteLater()
    app.processEvents()


def test_setup_wizard_manual_pull_pauses_before_saving(
    tmp_path,
    monkeypatch,
):
    registry_path = tmp_path / 'workspaces.yaml'
    monkeypatch.setenv('MOBIPICK_WORKSPACE_CONFIG', str(registry_path))
    monkeypatch.setitem(CONFIG, 'images', copy.deepcopy(CONFIG['images']))
    monkeypatch.setattr(
        MainWindow,
        '_discover_filtered_image_records',
        lambda self: (
            [{'ref': 'ozkrelo/x_mobipick_labs:noetic-v1.1'}],
            None,
        ),
    )
    monkeypatch.setattr(
        MainWindow,
        'update_sim_status_from_poll',
        lambda self, force=False: None,
    )

    calls = {'saved': False, 'pulls': False, 'source': False}
    monkeypatch.setattr(
        main_window_module,
        'save_user_config_update',
        lambda updates: calls.__setitem__('saved', True),
    )
    monkeypatch.setattr(
        MainWindow,
        '_start_image_pulls',
        lambda self, images, **kwargs: calls.__setitem__('pulls', True),
    )
    monkeypatch.setattr(
        MainWindow,
        '_start_source_workspace_install',
        lambda self, selection: calls.__setitem__('source', True),
    )
    monkeypatch.setattr(
        MainWindow,
        '_confirm_manual_image_pull',
        lambda self, images: False,
    )

    app = QApplication.instance() or QApplication([])
    window = MainWindow(verbosity=1)
    window.poll_timer.stop()
    window._sigint_timer.stop()

    selection = SetupWizardSelection(
        pull_public_images=True,
        public_images=['ozkrelo/x_mobipick_labs:noetic-v1.1'],
        default_image='ozkrelo/x_mobipick_labs:noetic-v1.1',
        build_custom_image=False,
        host_user='testuser',
        host_uid='1001',
        host_gid='1001',
        base_image='ozkrelo/x_mobipick_labs:noetic-v1.1',
        target_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
        compatible_workspace='',
        remember_completion=True,
        install_source_workspace=True,
        source_master_folder=str(tmp_path / 'master'),
        source_workspace_name='clean_mobipick_labs_ws',
        source_repository='https://github.com/DFKI-NI/mobipick_labs.git',
        source_branch='noetic',
        source_image='ozkrelo/x_mobipick_labs:noetic-v1.1',
        activate_source_workspace=False,
        public_image_pull_mode='manual',
    )

    window._apply_setup_wizard(selection)

    assert calls == {'saved': False, 'pulls': False, 'source': False}

    window.deleteLater()
    app.processEvents()


def test_discover_filtered_image_records_skips_blacklist(monkeypatch):
    window = MainWindow.__new__(MainWindow)
    window._images_cfg = {
        'discovery_filters': [],
        'include_none_tag': False,
        'blacklist': ['*n8n*'],
    }
    window._console_log = lambda *_args, **_kwargs: None
    window._prepare_run_env = lambda kwargs: kwargs

    monkeypatch.setattr(
        main_window_module.subprocess,
        'run',
        lambda *args, **kwargs: type(
            'Result',
            (),
            {
                'returncode': 0,
                'stdout': (
                    '{"Repository":"docker.n8n.io/n8nio/n8n","Tag":"latest"}\n'
                    '{"Repository":"ozkrelo/x_mobipick_labs","Tag":"gpt"}\n'
                ),
            },
        )(),
    )

    records, error = window._discover_filtered_image_records()

    assert error is None
    assert [record['ref'] for record in records] == [
        'ozkrelo/x_mobipick_labs:gpt'
    ]


def test_default_discovery_filter_excludes_other_mobipick_images(monkeypatch):
    window = MainWindow.__new__(MainWindow)
    window._images_cfg = copy.deepcopy(CONFIG['images'])
    window._console_log = lambda *_args, **_kwargs: None
    window._prepare_run_env = lambda kwargs: kwargs

    monkeypatch.setattr(
        main_window_module.subprocess,
        'run',
        lambda *args, **kwargs: type(
            'Result',
            (),
            {
                'returncode': 0,
                'stdout': (
                    '{"Repository":"mobipick_graspness","Tag":"latest"}\n'
                    '{"Repository":"ozkrelo/x_mobipick_labs","Tag":"noetic-v2.0"}\n'
                ),
            },
        )(),
    )

    records, error = window._discover_filtered_image_records()

    assert error is None
    assert [record['ref'] for record in records] == [
        'ozkrelo/x_mobipick_labs:noetic-v2.0'
    ]


def test_image_blacklist_dialog_saves_patterns(monkeypatch):
    window = MainWindow.__new__(MainWindow)
    images_cfg = copy.deepcopy(CONFIG['images'])
    images_cfg['blacklist'] = []
    monkeypatch.setitem(CONFIG, 'images', images_cfg)
    window._images_cfg = images_cfg
    window._image_choices = ['ozkrelo/x_mobipick_labs:gpt']
    window._load_available_images = lambda show_feedback=False: None
    window._log_info = lambda *_args, **_kwargs: None

    def discover_images(blacklist_patterns=None, discovery_filters=None):
        return ([{'ref': 'ozkrelo/x_mobipick_labs:gpt'}], None)

    window._discover_filtered_image_records = discover_images
    window._async_tasks = SimpleNamespace(
        submit=lambda function, on_result=None, on_error=None: on_result(
            function()
        )
    )
    saved = {}

    class AcceptedDialog:
        def __init__(self, *args, **kwargs):
            pass

        def exec_(self):
            return QDialog.Accepted

        def patterns(self):
            return ['*n8n*', 'repo/ignore:tag']

        def discovery_filters(self):
            return ['mobipick']

    monkeypatch.setattr(
        main_window_module,
        'ImageBlacklistDialog',
        AcceptedDialog,
    )
    monkeypatch.setattr(
        main_window_module,
        'save_user_config_update',
        lambda updates: saved.setdefault('updates', updates),
    )

    window._open_image_blacklist_dialog()

    assert saved['updates'] == {
        'images': {
            'blacklist': ['*n8n*', 'repo/ignore:tag'],
            'discovery_filters': ['mobipick'],
        }
    }
    assert window._images_cfg['blacklist'] == ['*n8n*', 'repo/ignore:tag']
    assert window._images_cfg['discovery_filters'] == ['mobipick']


def test_image_blacklist_dialog_updates_preview_from_combo():
    app = QApplication.instance() or QApplication([])
    dialog = ImageBlacklistDialog(
        [],
        ['mobipick'],
        [
            'ozkrelo/x_mobipick_labs:noetic-v1.2',
            'docker.n8n.io/n8nio/n8n:latest',
        ],
        MainWindow._image_ref_matches_pattern,
    )

    assert dialog.summary_label.text() == (
        '1 image(s) will be used; 0 image(s) will be ignored; '
        '1 image(s) will be hidden by discovery filters.'
    )
    assert dialog.preview_table.item(1, 0).text() == 'Hidden'

    dialog.image_combo.setCurrentIndex(1)
    dialog._add_selected_image()

    assert dialog.patterns() == ['docker.n8n.io/n8nio/n8n:latest']
    assert dialog.summary_label.text() == (
        '1 image(s) will be used; 1 image(s) will be ignored; '
        '0 image(s) will be hidden by discovery filters.'
    )
    assert dialog.preview_table.item(1, 0).text() == 'Ignored'
    assert dialog.preview_table.item(1, 3).text() == (
        'docker.n8n.io/n8nio/n8n:latest'
    )

    dialog.deleteLater()
    app.processEvents()


def test_source_workspace_install_registers_workspace_and_streams_in_color(
    tmp_path,
    monkeypatch,
):
    registry_path = tmp_path / 'workspaces.yaml'
    source_image = 'ozkrelo/x_mobipick_labs:noetic-v1.2'
    monkeypatch.setenv('MOBIPICK_WORKSPACE_CONFIG', str(registry_path))
    monkeypatch.setattr(
        MainWindow,
        '_discover_filtered_image_records',
        lambda self: ([{'ref': source_image}], None),
    )
    monkeypatch.setattr(
        MainWindow,
        'update_sim_status_from_poll',
        lambda self, force=False: None,
    )
    monkeypatch.setattr(
        MainWindow,
        '_ensure_network',
        lambda self, log_key=None, on_finished=None: (
            on_finished() if on_finished else None
        ),
    )

    captured = {}

    def fake_start_shell(tab, bash_cmd):
        captured['command'] = bash_cmd
        captured['env'] = dict(tab.environment_overrides)
        captured['container_name'] = tab.container_name

    monkeypatch.setattr(ProcessTab, 'start_shell', fake_start_shell)

    app = QApplication.instance() or QApplication([])
    window = MainWindow(verbosity=1)
    window.poll_timer.stop()
    window._sigint_timer.stop()

    selection = SetupWizardSelection(
        pull_public_images=False,
        public_images=[],
        default_image=source_image,
        build_custom_image=False,
        host_user='testuser',
        host_uid='1001',
        host_gid='1001',
        base_image=source_image,
        target_image='ozkrelo/x_mobipick_labs:host_user_from_1.2',
        compatible_workspace='',
        remember_completion=True,
        install_source_workspace=True,
        source_master_folder=str(tmp_path / 'master'),
        source_workspace_name='clean_mobipick_labs_ws',
        source_repository='https://github.com/DFKI-NI/mobipick_labs.git',
        source_branch='noetic',
        source_image=source_image,
        activate_source_workspace=False,
    )

    window._start_source_workspace_install(selection)

    workspace = window._workspace_registry.get('clean_mobipick_labs_ws')
    assert workspace is not None
    assert workspace.directory == (
        tmp_path / 'master' / 'clean_mobipick_labs_ws'
    ).resolve()
    assert (workspace.directory / 'src').is_dir()
    assert captured['container_name'].startswith('mobipick-source-')
    assert 'script -qefc' in captured['command']
    assert 'git clone --branch' in captured['command']
    assert 'noetic' in captured['command']
    assert './install-deps.sh' in captured['command']
    assert './build.sh' in captured['command']
    assert 'FORCE_COLOR=1' in captured['command']
    assert captured['env']['MOBIPICK_IMAGE'] == source_image
    assert captured['env']['MOBIPICK_WORKSPACE_NAME'] == 'clean_mobipick_labs_ws'
    assert captured['env']['MOBIPICK_WORKSPACE_MOUNT_SOURCE'] == str(
        (tmp_path / 'master').resolve()
    )

    window.deleteLater()
    app.processEvents()


def test_setup_wizard_does_not_auto_open_when_images_are_available(
    tmp_path,
    monkeypatch,
):
    registry_path = tmp_path / 'workspaces.yaml'
    monkeypatch.setenv('MOBIPICK_WORKSPACE_CONFIG', str(registry_path))
    monkeypatch.setattr(
        MainWindow,
        '_discover_filtered_image_records',
        lambda self: ([{'ref': 'ozkrelo/x_mobipick_labs:noetic-v1.1'}], None),
    )
    monkeypatch.setattr(
        MainWindow,
        'update_sim_status_from_poll',
        lambda self, force=False: None,
    )
    app = QApplication.instance() or QApplication([])
    window = MainWindow(verbosity=1)
    window.poll_timer.stop()
    window._sigint_timer.stop()
    monkeypatch.setenv('QT_QPA_PLATFORM', 'xcb')
    _process_until(app, lambda: bool(window._image_choices))

    assert window._image_choices == ['ozkrelo/x_mobipick_labs:noetic-v1.1']
    assert not window._should_auto_show_setup_wizard()

    window.deleteLater()
    app.processEvents()


def test_setup_wizard_waits_for_async_image_discovery(
    tmp_path,
    monkeypatch,
):
    registry_path = tmp_path / 'workspaces.yaml'
    release = threading.Event()
    opened = []
    monkeypatch.setenv('MOBIPICK_WORKSPACE_CONFIG', str(registry_path))
    monkeypatch.setenv('QT_QPA_PLATFORM', 'xcb')

    def discover(_self):
        assert release.wait(2)
        return ([{'ref': 'ozkrelo/x_mobipick_labs:noetic-v1.1'}], None)

    monkeypatch.setattr(MainWindow, '_discover_filtered_image_records', discover)
    monkeypatch.setattr(
        MainWindow,
        '_open_setup_wizard',
        lambda self, **_kwargs: opened.append(True),
    )
    monkeypatch.setattr(
        MainWindow,
        'update_sim_status_from_poll',
        lambda self, force=False: None,
    )

    app = QApplication.instance() or QApplication([])
    window = MainWindow(verbosity=1)
    window.poll_timer.stop()
    window._sigint_timer.stop()
    app.processEvents()

    assert window._image_load_pending
    assert opened == []

    release.set()
    _process_until(app, lambda: bool(window._image_choices))
    app.processEvents()

    assert window._image_choices == ['ozkrelo/x_mobipick_labs:noetic-v1.1']
    assert opened == []

    window.deleteLater()
    app.processEvents()


def test_setup_wizard_does_not_open_when_image_discovery_fails(
    tmp_path,
    monkeypatch,
):
    """A machine the wizard already set up keeps quiet when Docker is down."""
    registry_path = tmp_path / 'workspaces.yaml'
    opened = []
    monkeypatch.setenv('MOBIPICK_WORKSPACE_CONFIG', str(registry_path))
    setup_cfg = copy.deepcopy(CONFIG['setup_wizard'])
    setup_cfg['completed'] = True
    monkeypatch.setitem(CONFIG, 'setup_wizard', setup_cfg)
    monkeypatch.setenv('QT_QPA_PLATFORM', 'xcb')
    monkeypatch.setattr(
        MainWindow,
        '_discover_filtered_image_records',
        lambda self: ([], 'Docker daemon is unavailable'),
    )
    monkeypatch.setattr(
        MainWindow,
        '_open_setup_wizard',
        lambda self, **_kwargs: opened.append(True),
    )
    monkeypatch.setattr(
        MainWindow,
        'update_sim_status_from_poll',
        lambda self, force=False: None,
    )

    app = QApplication.instance() or QApplication([])
    window = MainWindow(verbosity=1)
    window.poll_timer.stop()
    window._sigint_timer.stop()
    _process_until(app, lambda: not window._image_load_pending)
    app.processEvents()

    assert opened == []
    assert window.image_combo.currentText() == 'Image discovery failed'
    assert window.image_combo.toolTip() == 'Docker daemon is unavailable'

    window.deleteLater()
    app.processEvents()


def test_setup_wizard_does_not_auto_open_for_optional_dependency(
    tmp_path,
    monkeypatch,
):
    registry_path = tmp_path / 'workspaces.yaml'
    monkeypatch.setenv('MOBIPICK_WORKSPACE_CONFIG', str(registry_path))
    setup_cfg = copy.deepcopy(CONFIG['setup_wizard'])
    setup_cfg['completed'] = False
    monkeypatch.setitem(CONFIG, 'setup_wizard', setup_cfg)
    monkeypatch.setattr(
        MainWindow,
        '_discover_filtered_image_records',
        lambda self: ([{'ref': 'ozkrelo/x_mobipick_labs:noetic-v1.1'}], None),
    )
    monkeypatch.setattr(
        MainWindow,
        'update_sim_status_from_poll',
        lambda self, force=False: None,
    )
    monkeypatch.setattr(
        MainWindow,
        '_host_dependency_statuses',
        lambda self: pytest.fail(
            'dependency status must not control startup wizard display'
        ),
    )

    app = QApplication.instance() or QApplication([])
    window = MainWindow(verbosity=1)
    window.poll_timer.stop()
    window._sigint_timer.stop()
    monkeypatch.setenv('QT_QPA_PLATFORM', 'xcb')
    _process_until(app, lambda: bool(window._image_choices))

    assert not window._should_auto_show_setup_wizard()

    window.deleteLater()
    app.processEvents()


def test_setup_wizard_auto_opens_without_images_even_when_completed(
    tmp_path,
    monkeypatch,
):
    registry_path = tmp_path / 'workspaces.yaml'
    monkeypatch.setenv('MOBIPICK_WORKSPACE_CONFIG', str(registry_path))
    setup_cfg = copy.deepcopy(CONFIG['setup_wizard'])
    setup_cfg['completed'] = True
    monkeypatch.setitem(CONFIG, 'setup_wizard', setup_cfg)
    monkeypatch.setattr(
        MainWindow,
        '_discover_filtered_image_records',
        lambda self: ([{'ref': CONFIG['images']['default']}], None),
    )
    monkeypatch.setattr(
        MainWindow,
        'update_sim_status_from_poll',
        lambda self, force=False: None,
    )

    app = QApplication.instance() or QApplication([])
    window = MainWindow(verbosity=1)
    window.poll_timer.stop()
    window._sigint_timer.stop()
    _process_until(app, lambda: bool(window._image_choices))
    monkeypatch.setenv('QT_QPA_PLATFORM', 'xcb')
    window._image_choices = []

    assert window._should_auto_show_setup_wizard()

    window.deleteLater()
    app.processEvents()


def test_record_screen_prompts_for_output_folder_and_remembers(
    tmp_path,
    monkeypatch,
):
    registry_path = tmp_path / 'workspaces.yaml'
    output_dir = tmp_path / 'captures'
    recording_cfg = copy.deepcopy(CONFIG['recording'])
    recording_cfg.update({
        'enabled_by_default': False,
        'output_dir': str(tmp_path / 'default-captures'),
        'remember_output_dir': False,
    })
    monkeypatch.setenv('MOBIPICK_WORKSPACE_CONFIG', str(registry_path))
    monkeypatch.setitem(CONFIG, 'recording', recording_cfg)
    monkeypatch.setattr(
        MainWindow,
        '_discover_filtered_image_records',
        lambda self: ([{'ref': CONFIG['images']['default']}], None),
    )
    monkeypatch.setattr(
        MainWindow,
        'update_sim_status_from_poll',
        lambda self, force=False: None,
    )
    monkeypatch.setattr(
        MainWindow,
        '_recording_output_dialog',
        lambda self, title, remember_default: (output_dir, True),
    )
    saved = {}
    monkeypatch.setattr(
        main_window_module,
        'save_user_config_update',
        lambda updates: saved.setdefault('updates', updates),
    )

    app = QApplication.instance() or QApplication([])
    window = MainWindow(verbosity=1)
    window.poll_timer.stop()
    window._sigint_timer.stop()

    window.record_checkbox.setChecked(True)

    assert window.record_checkbox.isChecked()
    assert window._recording_output_root == output_dir
    assert window._recording_remember_output_dir is True
    assert saved['updates'] == {
        'recording': {
            'output_dir': str(output_dir),
            'remember_output_dir': True,
        },
    }

    window.deleteLater()
    app.processEvents()


def test_record_screen_cancel_keeps_checkbox_unchecked(tmp_path, monkeypatch):
    registry_path = tmp_path / 'workspaces.yaml'
    recording_cfg = copy.deepcopy(CONFIG['recording'])
    recording_cfg.update({
        'enabled_by_default': False,
        'remember_output_dir': False,
    })
    monkeypatch.setenv('MOBIPICK_WORKSPACE_CONFIG', str(registry_path))
    monkeypatch.setitem(CONFIG, 'recording', recording_cfg)
    monkeypatch.setattr(
        MainWindow,
        '_discover_filtered_image_records',
        lambda self: ([{'ref': CONFIG['images']['default']}], None),
    )
    monkeypatch.setattr(
        MainWindow,
        'update_sim_status_from_poll',
        lambda self, force=False: None,
    )
    monkeypatch.setattr(
        MainWindow,
        '_recording_output_dialog',
        lambda self, title, remember_default: None,
    )

    app = QApplication.instance() or QApplication([])
    window = MainWindow(verbosity=1)
    window.poll_timer.stop()
    window._sigint_timer.stop()

    window.record_checkbox.setChecked(True)

    assert not window.record_checkbox.isChecked()

    window.deleteLater()
    app.processEvents()


def test_missing_default_image_silently_uses_available_image(
    tmp_path,
    monkeypatch,
):
    registry_path = tmp_path / 'workspaces.yaml'
    monkeypatch.setenv('MOBIPICK_WORKSPACE_CONFIG', str(registry_path))
    images_cfg = copy.deepcopy(CONFIG['images'])
    images_cfg['default'] = 'ozkrelo/x_mobipick_labs:noetic-v1.1'
    monkeypatch.setitem(CONFIG, 'images', images_cfg)
    setup_cfg = copy.deepcopy(CONFIG['setup_wizard'])
    setup_cfg['completed'] = False
    monkeypatch.setitem(CONFIG, 'setup_wizard', setup_cfg)
    monkeypatch.setattr(
        MainWindow,
        '_discover_filtered_image_records',
        lambda self: ([{'ref': 'ozkrelo/x_mobipick_labs:noetic-v1.1'}], None),
    )
    monkeypatch.setattr(
        MainWindow,
        'update_sim_status_from_poll',
        lambda self, force=False: None,
    )

    app = QApplication.instance() or QApplication([])
    window = MainWindow(verbosity=1)
    window.poll_timer.stop()
    window._sigint_timer.stop()

    scheduled = []
    monkeypatch.setenv('QT_QPA_PLATFORM', 'xcb')
    monkeypatch.setattr(
        main_window_module.QTimer,
        'singleShot',
        lambda _delay, callback: scheduled.append(callback),
    )
    window._images_cfg['default'] = 'ozkrelo/mobipick_labs:noetic'

    window._load_available_images(show_feedback=False)
    _process_until(app, lambda: not window._image_load_pending)

    assert window._image_choices == ['ozkrelo/x_mobipick_labs:noetic-v1.1']
    assert window._selected_image == 'ozkrelo/x_mobipick_labs:noetic-v1.1'
    assert window._images_cfg['default'] == 'ozkrelo/mobipick_labs:noetic'
    assert scheduled == []

    window.deleteLater()
    app.processEvents()


def test_optional_dependency_warning_describes_disabled_functionality(
    tmp_path,
    monkeypatch,
):
    registry_path = tmp_path / 'workspaces.yaml'
    monkeypatch.setenv('MOBIPICK_WORKSPACE_CONFIG', str(registry_path))
    monkeypatch.setattr(
        MainWindow,
        '_discover_filtered_image_records',
        lambda self: ([{'ref': CONFIG['images']['default']}], None),
    )
    monkeypatch.setattr(
        MainWindow,
        'update_sim_status_from_poll',
        lambda self, force=False: None,
    )

    app = QApplication.instance() or QApplication([])
    window = MainWindow(verbosity=1)
    window.poll_timer.stop()
    window._sigint_timer.stop()
    messages = []
    monkeypatch.setenv('QT_QPA_PLATFORM', 'xcb')
    monkeypatch.setattr(
        window,
        '_missing_optional_dependency_features',
        lambda: [
            ('ffmpeg', 'Auto Launch screen recording'),
        ],
    )
    monkeypatch.setattr(
        window,
        '_console_log',
        lambda level, message: messages.append((level, message)),
    )

    window._log_optional_dependency_warnings()
    _process_until(
        app,
        lambda: any('Optional host dependencies' in item[1] for item in messages),
    )

    messages = [
        entry for entry in messages
        if 'Optional host dependencies' in entry[1]
    ]
    assert len(messages) == 1
    assert (
        'Auto Launch screen recording will not be available'
        in messages[0][1]
    )
    assert (
        'MOBIPICK_GUI_SUPPRESS_OPTIONAL_DEPENDENCY_WARNINGS=1'
        in messages[0][1]
    )

    messages.clear()
    monkeypatch.setenv(
        'MOBIPICK_GUI_SUPPRESS_OPTIONAL_DEPENDENCY_WARNINGS',
        '1',
    )
    window._log_optional_dependency_warnings()

    assert messages == []

    window.deleteLater()
    app.processEvents()


def test_host_dependency_checks_add_gnome_extension_on_wayland(monkeypatch):
    monkeypatch.setattr(
        main_window_module, 'gnome_extension_files_installed', lambda: False
    )
    monkeypatch.setenv('XDG_SESSION_TYPE', 'wayland')
    monkeypatch.setattr(
        main_window_module.shutil,
        'which',
        lambda name: f'/usr/bin/{name}',
    )
    monkeypatch.setattr(
        MainWindow,
        '_docker_apt_candidate_status',
        classmethod(lambda cls, packages: (True, 'ok')),
    )
    monkeypatch.setattr(
        MainWindow,
        '_host_shell_status',
        classmethod(lambda cls, command, timeout=4.0: (True, '/usr/bin/tool')),
    )

    def fake_command_status(args, timeout=4.0):
        if args[0] == 'gdbus':
            assert args[-1].endswith('MobipickWinCtl.Version')
            return False, 'Object does not exist at path'
        return True, 'ok'

    monkeypatch.setattr(
        MainWindow,
        '_host_command_status',
        staticmethod(fake_command_status),
    )

    window = MainWindow.__new__(MainWindow)
    deps = {dep.key: dep for dep in window._host_dependency_statuses()}

    ext = deps['gnome_window_extension']
    assert ext.installed is False
    assert ext.package == ''
    assert ext.install_commands == [
        '# Install the bundled GNOME Wayland window extension once.',
        'mobipick-labs-docker-gui --install-gnome-window-extension',
        '# Log out and back in once so GNOME Shell loads it.',
    ]
    assert '--install-gnome-window-extension' in ext.reason
    assert 'gnome-extensions info winctl@mobipick-labs-docker-gui' in ext.check_commands
    assert 'this session is Wayland' in deps['wmctrl'].reason

    missing = dict(window._missing_optional_dependency_features())
    assert 'winctl@mobipick-labs-docker-gui' in missing
    assert 'wmctrl' not in missing


def test_setup_wizard_auto_opens_when_image_discovery_fails(
    tmp_path,
    monkeypatch,
):
    """A host where the wizard never completed gets it on any Docker failure.

    Docker missing, or installed but not usable yet (the user joined the
    docker group without logging in again), both mean the host setup is
    unfinished.
    """
    registry_path = tmp_path / 'workspaces.yaml'
    monkeypatch.setenv('MOBIPICK_WORKSPACE_CONFIG', str(registry_path))
    setup_cfg = copy.deepcopy(CONFIG['setup_wizard'])
    setup_cfg['completed'] = False
    monkeypatch.setitem(CONFIG, 'setup_wizard', setup_cfg)
    monkeypatch.setattr(
        MainWindow,
        '_discover_filtered_image_records',
        lambda self: (
            [],
            'docker images returned 1: permission denied while trying to '
            'connect to the docker API at unix:///var/run/docker.sock',
        ),
    )
    monkeypatch.setattr(
        MainWindow,
        'update_sim_status_from_poll',
        lambda self, force=False: None,
    )
    monkeypatch.setattr(
        MainWindow,
        '_inform_no_images_and_exit',
        lambda self: pytest.fail('the GUI must not exit on a fresh host'),
    )
    scheduled = []
    monkeypatch.setattr(
        MainWindow,
        '_schedule_first_run_setup_wizard',
        lambda self: scheduled.append(True),
    )

    app = QApplication.instance() or QApplication([])
    window = MainWindow(verbosity=1)
    window.poll_timer.stop()
    window._sigint_timer.stop()
    monkeypatch.setenv('QT_QPA_PLATFORM', 'xcb')
    _process_until(app, lambda: bool(scheduled) or not window._image_load_pending)

    assert scheduled, 'image discovery failure must open the setup wizard'
    assert not window.image_combo.isEnabled()

    window.deleteLater()
    app.processEvents()


def test_gnome_extension_install_command_follows_the_launch(monkeypatch):
    from mobipick_gui import window_control

    monkeypatch.setattr(
        window_control.shutil, 'which', lambda name: '/x/' + name
    )
    assert window_control.gnome_extension_install_command() == (
        'mobipick-labs-docker-gui --install-gnome-window-extension'
    )

    monkeypatch.setattr(window_control.shutil, 'which', lambda name: None)
    monkeypatch.setattr(window_control.sys, 'executable', '/usr/bin/python3')
    assert window_control.gnome_extension_install_command() == (
        '/usr/bin/python3 -m mobipick_gui --install-gnome-window-extension'
    )


def test_dependency_page_scrolls_and_keeps_command_box_visible(
    tmp_path,
    monkeypatch,
):
    from PyQt5.QtWidgets import QScrollArea

    app = QApplication.instance() or QApplication([])
    deps = [
        HostDependency(
            key=f'dep{i}',
            label=f'Dependency {i}',
            package=f'pkg{i}',
            installed=False,
            reason='Optional; ' + 'a long explanation ' * 20,
        )
        for i in range(12)
    ]
    wizard = ImageSetupWizard(
        public_images=['x:1'],
        default_image='x:1',
        host_user='u',
        host_uid='1',
        host_gid='1',
        base_image='x:1',
        target_image='x:2',
        source_image='x:1',
        source_repository='',
        source_branch='',
        source_workspace_name='ws',
        workspace_names=['ws'],
        active_workspace='ws',
        host_dependencies=deps,
    )
    wizard.resize(700, 500)
    wizard.show()
    while wizard.currentId() != wizard._dependency_page_id:
        wizard.next()
    app.processEvents()

    page = wizard.currentPage()
    scroll = page.findChild(QScrollArea)
    assert scroll is not None
    command_box = wizard.dependency_command_edit
    button = wizard.copy_dependency_command_button
    assert command_box.isVisible() and button.isVisible()
    assert scroll.geometry().bottom() <= command_box.geometry().top()
    assert command_box.geometry().bottom() <= button.geometry().top()

    wizard.close()
    app.processEvents()


def test_session_restart_hint_names_the_lingering_user_manager(monkeypatch):
    def manager(groups):
        def shell(cls, command, **_kwargs):
            assert 'systemd-run --user' in command
            return True, groups
        return classmethod(shell)

    monkeypatch.setenv('USER', 'robot')
    # Manager without the docker group: a plain logout does not help.
    monkeypatch.setattr(MainWindow, '_host_shell_status', manager('robot adm'))
    hint = MainWindow._session_restart_hint('docker')
    assert 'loginctl terminate-user robot' in hint and 'ssh' in hint
    # Manager already has the group: a logout is all that is needed.
    monkeypatch.setattr(MainWindow, '_host_shell_status', manager('robot docker'))
    assert MainWindow._session_restart_hint('docker') == 'Log out and back in.'
    # No systemd user manager: nothing to detect.
    monkeypatch.setattr(
        MainWindow,
        '_host_shell_status',
        classmethod(lambda cls, command, **_kwargs: (False, 'no systemd')),
    )
    assert MainWindow._session_restart_hint('docker') == 'Log out and back in.'


def test_gnome_extension_advice_names_out_of_date_state(monkeypatch):
    monkeypatch.setattr(main_window_module, 'gnome_extension_state', lambda: 'OUT OF DATE')
    monkeypatch.setattr(main_window_module, 'gnome_shell_major_version', lambda: '50')
    window = MainWindow.__new__(MainWindow)
    advice = window._gnome_extension_advice('python3 -m mobipick_gui --install-gnome-window-extension')
    assert 'OUT OF DATE' in advice and '(50)' in advice
    assert 'python3 -m mobipick_gui --install-gnome-window-extension' in advice
    monkeypatch.setattr(main_window_module, 'gnome_extension_state', lambda: '')
    assert 'only scans for new extensions at login' in window._gnome_extension_advice('x')


def _nvidia_shell(answers):
    def shell(cls, command, **_kwargs):
        for needle, result in answers.items():
            if needle in command:
                return result
        return True, ''
    return classmethod(shell)


def test_nvidia_driver_check_fails_on_nouveau_with_install_advice(monkeypatch):
    monkeypatch.setattr(MainWindow, '_host_shell_status', _nvidia_shell({
        'lspci -d 10de:': (True, '02:00.0 VGA compatible controller: NVIDIA GB205M'),
        'nvidia-smi': (False, 'nvidia-smi: command not found'),
        'lsmod': (True, 'nouveau\n'),
        'ubuntu-drivers': (True, 'nvidia-driver-595-open\n'),
        'mokutil': (True, 'SecureBoot enabled'),
    }))
    dep = MainWindow._nvidia_driver_dependency()
    assert dep.key == 'nvidia_driver' and dep.required and not dep.installed
    assert 'nouveau' in dep.reason
    assert 'nvidia-driver-595-open' in dep.reason
    assert 'no MOK enrollment is needed' in dep.reason
    assert 'sudo ubuntu-drivers install nvidia:595-open' in dep.install_commands
    assert MainWindow._ubuntu_drivers_spec('nvidia-driver-580') == 'nvidia:580'
    assert MainWindow._ubuntu_drivers_spec('') == ''
    assert any('reboot' in line for line in dep.install_commands)
    assert 'sudo reboot' not in dep.install_commands
    assert dep.package == ''


def test_nvidia_driver_check_passes_with_working_nvidia_smi(monkeypatch):
    monkeypatch.setattr(MainWindow, '_host_shell_status', _nvidia_shell({
        'lspci -d 10de:': (True, '01:00.0 VGA compatible controller: NVIDIA'),
        'nvidia-smi': (True, 'Quadro RTX 4000, 595.84'),
        'lsmod': (True, 'nvidia\n'),
    }))
    dep = MainWindow._nvidia_driver_dependency()
    assert dep.installed
    assert '595.84' in dep.reason and dep.install_commands == []


def test_nvidia_driver_check_reports_missing_gpu(monkeypatch):
    monkeypatch.setattr(MainWindow, '_host_shell_status', _nvidia_shell({
        'lspci -d 10de:': (False, ''),
        'nvidia-smi': (False, ''),
    }))
    dep = MainWindow._nvidia_driver_dependency()
    assert not dep.installed and 'No NVIDIA GPU' in dep.reason


def test_nvidia_test_diagnosis_names_the_missing_host_driver():
    output = (
        'docker: Error response from daemon: failed to create task for '
        'container: ... failed to initialize NVML: ERROR_LIBRARY_NOT_FOUND'
    )
    text = ImageSetupWizard._nvidia_test_diagnosis(output)
    assert 'host dependency step' in text and 'driver' in text
    assert ImageSetupWizard._nvidia_test_diagnosis('something else') == ''
    assert 'nvidia-ctk runtime configure' in ImageSetupWizard._nvidia_test_diagnosis(
        'docker: Error response from daemon: unknown or invalid runtime name: nvidia'
    )


def test_nvidia_toolkit_commands_are_the_rootful_docker_steps():
    text = '\n'.join(ImageSetupWizard.NVIDIA_TOOLKIT_COMMANDS)
    assert 'libnvidia-container/stable/deb' in text
    assert 'experimental/deb' not in text.replace('experimental sections', '')
    assert 'sudo nvidia-ctk runtime configure --runtime=docker' in text
    assert 'sudo systemctl restart docker' in text
    assert 'systemctl --user' not in text.replace('(systemctl --user, no-cgroups)', '')


def test_gnome_extension_advice_on_too_old_shell(monkeypatch):
    monkeypatch.setattr(main_window_module, 'gnome_extension_state', lambda: 'OUT OF DATE')
    monkeypatch.setattr(main_window_module, 'gnome_shell_major_version', lambda: '42')
    window = MainWindow.__new__(MainWindow)
    advice = window._gnome_extension_advice('x')
    assert 'older than 45' in advice and 'X11 session' in advice


def test_installable_nvidia_driver_falls_back_when_recommended_has_archive_skew(monkeypatch):
    def shell(cls, command, **_kwargs):
        if 'os-release' in command:
            return True, '26.04'
        if command.startswith('apt-get -s install'):
            return ('595' not in command), ''
        return True, ''

    monkeypatch.setattr(MainWindow, '_host_shell_status', classmethod(shell))
    monkeypatch.setattr(main_window_module.shutil, 'which', lambda name: '/usr/bin/' + name)
    chosen, note = MainWindow._installable_nvidia_driver(
        'nvidia-driver-595-open',
        ['nvidia-driver-580', 'nvidia-driver-610-open', 'nvidia-driver-580-open', 'nvidia-driver-595-open'],
    )
    assert chosen == 'nvidia-driver-610-open'
    assert 'nvidia-driver-595-open cannot be installed right now' in note
    # Recommended flavour resolves: no note.
    monkeypatch.setattr(
        MainWindow, '_host_shell_status',
        classmethod(lambda cls, command, **_kw: (True, '26.04' if 'os-release' in command else '')),
    )
    assert MainWindow._installable_nvidia_driver('nvidia-driver-595-open', ['nvidia-driver-580-open']) == (
        'nvidia-driver-595-open', ''
    )


def test_last_input_page_offers_only_start_setup_until_setup_begins():
    from PyQt5.QtWidgets import QWizard

    app = QApplication.instance() or QApplication([])
    wizard = ImageSetupWizard(
        public_images=['x:1'],
        default_image='x:1',
        host_user='u',
        host_uid='1',
        host_gid='1',
        base_image='x:1',
        target_image='x:2',
        source_image='x:1',
        source_workspace_name='ws',
        workspace_names=['ws'],
        active_workspace='ws',
        host_dependencies=[],
    )
    wizard.show()
    while wizard.currentId() != wizard._source_page_id:
        before = wizard.currentId()
        wizard.next()
        assert wizard.currentId() != before, 'input pages must stay reachable'
    app.processEvents()
    assert wizard.nextId() == -1
    assert not wizard.button(QWizard.NextButton).isVisible()
    assert wizard.button(QWizard.FinishButton).text() == 'Start Setup'
    wizard.next()
    assert wizard.currentId() == wizard._source_page_id, 'Next must not leave the input page'
    wizard.begin_setup()
    assert wizard.currentId() == wizard._progress_page_id
    wizard.close()
    app.processEvents()


def test_wizard_simulation_test_names_the_roslaunch_error(tmp_path):
    app = QApplication.instance() or QApplication([])
    reports = []
    wizard = ImageSetupWizard(
        public_images=['x:1'],
        default_image='x:1',
        host_user='u',
        host_uid='1',
        host_gid='1',
        base_image='x:1',
        target_image='x:2',
        workspace_names=[],
        source_master_folder=str(tmp_path / 'master'),
        simulation_test_start_handler=lambda: True,
        simulation_test_stop_handler=lambda: None,
        simulation_test_report_handler=reports.append,
    )
    wizard.run_simulation_test_button.click()
    wizard.simulation_test_output.enqueue(
        False,
        '... logging to /root/.ros/log/x/roslaunch-host-1.log\n'
        'RLException: unused args [use_ur_polished_kinematics] for include of '
        '[/root/catkin_ws/src/mobipick/mobipick_moveit_config/launch/'
        'moveit_planning_execution.launch]\n'
        'The traceback for the exception was written to the log file\n',
    )
    wizard.simulation_test_output._flush()
    wizard.simulation_test_finished(1)

    text = wizard.simulation_test_result.text()
    assert 'before Gazebo could start' in text
    assert 'RLException: unused args [use_ur_polished_kinematics]' in text
    assert 'not a display problem' in text

    wizard.simulation_not_visible_button.click()
    assert 'Launch failure: RLException: unused args' in reports[0]

    wizard.deleteLater()
    app.processEvents()
