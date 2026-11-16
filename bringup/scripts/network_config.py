#!/usr/bin/env python3
"""Read the single operational network file without executing shell code."""
import argparse
import ipaddress
import json
import os
from pathlib import Path
import re
import subprocess

IP_KEYS = ('CBR_BANANA_WIFI_IP', 'CBR_RASPBERRY_WIFI_IP',
           'CBR_NOTEBOOK_WIFI_IP', 'CBR_NOTEBOOK_WIFI_IP_WSL')
USER_KEYS = ('CBR_BANANA_USER', 'CBR_RASPBERRY_USER')
KEYS = IP_KEYS + USER_KEYS


def interface_for_address(address):
    """Return the local interface owning address, without assuming its name."""
    interfaces = json.loads(subprocess.check_output(
        ['ip', '-j', '-4', 'addr', 'show'], text=True))
    matches = [
        interface['ifname']
        for interface in interfaces
        if any(item.get('local') == address
               for item in interface.get('addr_info', []))
    ]
    if len(matches) != 1:
        detail = ('não está atribuído' if not matches
                  else 'está atribuído a mais de uma interface')
        raise ValueError(f'{address} {detail} nesta máquina')
    return matches[0]


def load_network(path=None):
    path = Path(path or os.environ.get('CBR_NETWORK_CONFIG') or
                Path(__file__).resolve().parent.parent / 'config/robot_network.env')
    values = {}
    for number, line in enumerate(path.read_text().splitlines(), 1):
        line = line.strip()
        if not line or line.startswith('#'):
            continue
        key, sep, value = line.partition('=')
        if not sep or key not in KEYS or key in values:
            raise ValueError(f'{path}:{number}: chave desconhecida/duplicada ou formato inválido')
        if key in IP_KEYS:
            addr = ipaddress.IPv4Address(value)
            if (addr.is_loopback or addr.is_multicast or addr.is_unspecified
                    or addr == ipaddress.IPv4Address('255.255.255.255')
                    or addr in ipaddress.ip_network('10.50.0.0/30')):
                raise ValueError(f'{key}: informe o IPv4 unicast Wi-Fi, fora da rede crítica')
        elif not re.fullmatch(r'[a-z_][a-z0-9_-]*', value):
            raise ValueError(f'{key}: usuário SSH inválido')
        values[key] = value
    if set(values) != set(KEYS):
        raise ValueError(f'{path}: faltam {sorted(set(KEYS) - set(values))}')
    ips = [values[key] for key in IP_KEYS]
    if len(set(ips)) != len(ips):
        raise ValueError('Os quatro IPs Wi-Fi precisam ser distintos')
    return values


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('key', nargs='?', choices=KEYS)
    args = parser.parse_args()
    try:
        values = load_network()
    except (OSError, ValueError) as error:
        parser.error(str(error))
    if args.key:
        print(values[args.key])
    else:
        print('Configuração de rede válida.')


if __name__ == '__main__':
    main()
