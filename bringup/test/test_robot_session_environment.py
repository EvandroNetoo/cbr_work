"""Run the service entrypoint in a clean shell, intercepting every ROS launch."""
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess

import pytest

PACKAGE = Path(__file__).parents[1]


@pytest.fixture
def runtime(tmp_path):
    workspace = tmp_path / 'workspace'
    (workspace / 'install').mkdir(parents=True)
    share = tmp_path / 'share'
    shutil.copytree(PACKAGE / 'scripts', share / 'scripts')
    shutil.copytree(PACKAGE / 'config', share / 'config')
    # A real venv establishes the same VIRTUAL_ENV and interpreter selection
    # as a board; it contains no hardware libraries and opens no devices.
    subprocess.run(['/usr/bin/python3', '-m', 'venv', '--without-pip',
                    '--system-site-packages', str(workspace / '.venv')], check=True)
    fake_bin = tmp_path / 'bin'
    fake_bin.mkdir()
    ros2 = fake_bin / 'ros2'
    ros2.write_text('''#!/bin/bash
if [[ "$1" == pkg ]]; then
    printf '%s\\n' "$CBR_TEST_SHARE"
    exit 0
fi
[[ "$1" == launch ]] || exit 90
exec /usr/bin/python3 -c 'import json,os; print(json.dumps({k:os.environ.get(k) for k in ("VIRTUAL_ENV","PATH","ROS_DOMAIN_ID","CYCLONEDDS_URI","OVERRIDE_LAUNCH_PROCESS_OUTPUT")}))'
''')
    ros2.chmod(0o755)
    (workspace / 'install/setup.bash').write_text(
        'export PATH=' + shlex.quote(str(fake_bin)) + ':"$PATH"\n')
    # Intercept the readiness command too: never inspect or wait on host eth0.
    (share / 'scripts/wait_for_ethernet.py').write_text(
        'import os,sys\nassert sys.executable.startswith(os.environ["VIRTUAL_ENV"])\n')
    env = dict(os.environ, CBR_WORKSPACE=str(workspace), CBR_TEST_SHARE=str(share),
               ROS_LOG_DIR=str(tmp_path / 'logs'), PATH='/usr/bin:/bin')
    env.pop('VIRTUAL_ENV', None)
    return workspace, share, env


@pytest.mark.parametrize('role', ['banana', 'rasp'])
def test_service_runner_activates_workspace_venv_without_bashrc(runtime, role):
    workspace, share, env = runtime
    result = subprocess.run(['bash', '--noprofile', '--norc',
                             str(share / 'scripts/robot_session.bash'), role],
                            env=env, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    state = json.loads(result.stdout)
    assert state['VIRTUAL_ENV'] == str(workspace / '.venv')
    assert str(workspace / '.venv/bin') in state['PATH'].split(':')
    assert state['ROS_DOMAIN_ID'] == '10'
    assert state['CYCLONEDDS_URI'].endswith(f'cyclonedds_{role}.xml')
    assert state['OVERRIDE_LAUNCH_PROCESS_OUTPUT'] == 'own_log'


@pytest.mark.parametrize('role', ['banana', 'rasp'])
def test_missing_venv_does_not_start_launch(runtime, role):
    workspace, share, env = runtime
    (workspace / '.venv/bin/activate').unlink()
    result = subprocess.run(['bash', '--noprofile', '--norc',
                             str(share / 'scripts/robot_session.bash'), role],
                            env=env, capture_output=True, text=True)
    assert result.returncode != 0
    assert 'launch não iniciado' in result.stderr
    assert not result.stdout  # No invocation reached the fake ROS CLI.
