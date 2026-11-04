#!/usr/bin/env python3
"""Render explicit endpoints. Fail closed rather than bind 0.0.0.0."""
import ipaddress
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from network_config import load_network


def configuration(role, env=os.environ):
    root = Path(__file__).resolve().parent.parent
    config = json.loads((root / 'config' / 'zenoh' / f'{role}.json5').read_text())
    network = load_network(env.get('CBR_NETWORK_CONFIG'))
    if role == 'rasp':
        addr = ipaddress.IPv4Address(network['CBR_RASPBERRY_WIFI_IP'])
        if addr.is_loopback or addr.is_unspecified or addr.is_multicast:
            raise ValueError('CBR_RASPBERRY_WIFI_IP deve ser o IPv4 unicast de wlan0')
        interfaces = json.loads(subprocess.check_output(
            ['ip', '-j', '-4', 'addr', 'show', 'dev', 'wlan0'], text=True))
        addresses = [item['local'] for interface in interfaces
                     for item in interface.get('addr_info', [])]
        if str(addr) not in addresses:
            raise ValueError('CBR_RASPBERRY_WIFI_IP não está atribuído a wlan0')
        config['listen']['endpoints'] = [f'tcp/{addr}:7447']
    elif role == 'notebook':
        # IPv4 literal avoids endpoint option injection and ambiguous DNS/routes.
        addr = ipaddress.IPv4Address(network['CBR_RASPBERRY_WIFI_IP'])
        if addr.is_unspecified or addr.is_multicast or addr in ipaddress.ip_network('10.50.0.0/30'):
            raise ValueError('Use o IPv4 Wi-Fi do Raspberry')
        config['connect']['endpoints'] = [f'tcp/{addr}:7447']
    else:
        raise ValueError('Perfil deve ser rasp ou notebook')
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
