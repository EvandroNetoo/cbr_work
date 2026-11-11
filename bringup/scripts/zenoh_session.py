#!/usr/bin/env python3
"""Render explicit endpoints. Fail closed rather than bind 0.0.0.0."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from network_config import load_network


def configuration(role, env=os.environ):
    if role not in ('rasp', 'notebook'):
        raise ValueError('Perfil deve ser rasp ou notebook')
    root = Path(__file__).resolve().parent.parent
    config = json.loads((root / 'config' / 'zenoh' / f'{role}.json5').read_text())
    # Each workstation bridge must use the same local DDS domain as its ROS
    # clients. WSL uses domain 12 to avoid discovering the native notebook's
    # domain-11 bridge over mirrored-network SPDP and creating routing loops.
    if role == 'notebook' and 'ROS_DOMAIN_ID' in env:
        domain = int(env['ROS_DOMAIN_ID'])
        if not 0 <= domain <= 232:
            raise ValueError('ROS_DOMAIN_ID deve estar entre 0 e 232')
        config['plugins']['ros2dds']['domain'] = domain
        if domain == 12:
            # WSL's wall clock can drift after Windows sleeps. Do not stamp
            # client data there: the Raspberry router assigns its synchronized
            # timestamp instead, preventing valid ROS traffic from being
            # rejected as more than 500 ms in the future.
            config['timestamping'] = {
                'enabled': {'router': True, 'peer': False, 'client': False},
                'drop_future_timestamp': False,
            }
            # Two RViz/MoveIt displays use the same global interactive-marker
            # interface names. Routing those workstation-local endpoints makes
            # each display consume the other's sequence and eventually crash.
            # Keep them local on WSL; robot topics, navigation and MoveIt
            # actions remain routed normally.
            local_marker = (
                r'^/?rviz_moveit_motion_planning_display/'
                r'robot_interaction_interactive_marker_topic(?:/.*)?$'
            )
            config['plugins']['ros2dds']['deny'] = {
                kind: [local_marker]
                for kind in (
                    'publishers', 'subscribers',
                    'service_servers', 'service_clients',
                )
            }
    network = load_network(env.get('CBR_NETWORK_CONFIG'))
    addr = network['CBR_RASPBERRY_WIFI_IP']
    if role == 'rasp':
        interfaces = json.loads(subprocess.check_output(
            ['ip', '-j', '-4', 'addr', 'show', 'dev', 'wlan0'], text=True))
        addresses = [item['local'] for interface in interfaces
                     for item in interface.get('addr_info', [])]
        if addr not in addresses:
            raise ValueError('CBR_RASPBERRY_WIFI_IP não está atribuído a wlan0')
        config['listen']['endpoints'] = [f'tcp/{addr}:7447']
    else:
        config['connect']['endpoints'] = [f'tcp/{addr}:7447']
    return config


def main():
    role = sys.argv[1]
    config = configuration(role)
    binary = os.environ.get('CBR_ZENOH_BIN', str(Path.home() / '.local/bin/zenoh-bridge-ros2dds'))
    binary = shutil.which(binary) or binary
    version = subprocess.check_output([binary, '--version'], text=True)
    if 'zenoh-bridge-ros2dds v1.10.2' not in {line.strip() for line in version.splitlines()}:
        raise RuntimeError(f'Esperado zenoh-bridge-ros2dds 1.10.2, encontrado: {version.strip()}')
    # The service runs the bridge as its main process, so SIGINT reaches it directly.
    # A fixed per-role file avoids temporary files accumulating after service restarts.
    runtime = Path(os.environ.get('XDG_RUNTIME_DIR', str(Path.home() / '.cache/cbr')))
    runtime.mkdir(mode=0o700, parents=True, exist_ok=True)
    path = runtime / f'cbr-zenoh-{role}.json'
    path.write_text(json.dumps(config))
    path.chmod(0o600)
    os.execv(binary, [binary, '-c', str(path)])


if __name__ == '__main__':
    main()
