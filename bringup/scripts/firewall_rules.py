#!/usr/bin/env python3
"""Print nftables rules for operator review; never changes the active network."""
import argparse
import ipaddress
from network_config import load_network

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('role', choices=['banana', 'rasp'])
parser.add_argument('--notebook-ip', type=ipaddress.IPv4Address)
args = parser.parse_args()
if args.notebook_ip is None:
    args.notebook_ip = ipaddress.IPv4Address(load_network()['CBR_NOTEBOOK_WIFI_IP'])
wifi = 'wlan1' if args.role == 'banana' else 'wlan0'
print('''table inet cbr_isolation {
  chain input {
    type filter hook input priority -10; policy accept;''')
print(f'    iifname "{wifi}" udp dport 9900-10039 drop')
if args.role == 'rasp':
    print(f'    iifname "wlan0" ip saddr {args.notebook_ip} tcp dport 7447 accept')
    print('    tcp dport 7447 drop')
print('''  }
  chain output {
    type filter hook output priority -10; policy accept;''')
print(f'    oifname "{wifi}" udp sport 9900-10039 drop')
print(f'    oifname "{wifi}" udp dport 9900-10039 drop')
print('''    ip daddr 10.50.0.0/30 oifname != { "eth0", "lo" } meta l4proto udp drop
  }
}''')
