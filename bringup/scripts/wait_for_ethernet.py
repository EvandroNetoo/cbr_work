#!/usr/bin/env python3
"""Wait for provisioned eth0 IPv4 before starting any physical launch."""
import json
import subprocess
import sys
import time


def ready(role):
    expected = {'banana': '10.50.0.1', 'rasp': '10.50.0.2'}[role]
    try:
        interfaces = json.loads(subprocess.check_output(
            ['ip', '-j', '-4', 'addr', 'show', 'dev', 'eth0'],
            text=True, stderr=subprocess.DEVNULL, timeout=2))
    except (subprocess.SubprocessError, ValueError):
        return False
    return any(address.get('local') == expected and address.get('prefixlen') == 30
               for interface in interfaces for address in interface.get('addr_info', []))


def main():
    role = sys.argv[1]
    deadline = time.monotonic() + 60
    print(f'Aguardando endereço Ethernet provisionado ({role}), até 60 s...', flush=True)
    while not ready(role):
        if time.monotonic() >= deadline:
            raise SystemExit('eth0 não tem IPv4 /30 esperado; launch não iniciado. Corrija a rede e faça start manual.')
        time.sleep(.5)
    # Carrier need not be up: sensors may start without the other board, safely.
    print('Endereço eth0 confirmado; iniciando launch.', flush=True)


if __name__ == '__main__':
    main()
