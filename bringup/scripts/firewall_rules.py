#!/usr/bin/env python3
"""Print nftables rules for operator review; never changes the active network."""
import argparse
from network_config import load_network

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('role', choices=['banana', 'rasp'])
args = parser.parse_args()
network = load_network()
notebook_ips = (network['CBR_NOTEBOOK_WIFI_IP'],
                network['CBR_NOTEBOOK_WIFI_IP_WSL'])
print('''table inet cbr_isolation {
  chain input {
    type filter hook input priority -10; policy accept;''')
print('    iifname != { "eth0", "lo" } udp dport 9900-10039 drop')
if args.role == 'rasp':
    robot_ip = network['CBR_RASPBERRY_WIFI_IP']
    for notebook_ip in notebook_ips:
        print(f'    ip daddr {robot_ip} ip saddr {notebook_ip} tcp dport 7447 accept')
    print('    tcp dport 7447 drop')
print('''  }
  chain output {
    type filter hook output priority -10; policy accept;''')
print('    oifname != { "eth0", "lo" } udp sport 9900-10039 drop')
print('    oifname != { "eth0", "lo" } udp dport 9900-10039 drop')
print('''    ip daddr 10.50.0.0/30 oifname != { "eth0", "lo" } meta l4proto udp drop
  }
}''')
