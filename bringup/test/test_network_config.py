"""One network file must drive SSH, firewall and bridge without stale env overrides."""
import json
from pathlib import Path
import sys

import pytest

SCRIPTS = Path(__file__).parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPTS))
from network_config import load_network
from zenoh_session import configuration


@pytest.fixture
def network(tmp_path):
    path = tmp_path / 'network.env'
    path.write_text('''CBR_BANANA_WIFI_IP=192.0.2.10
CBR_RASPBERRY_WIFI_IP=192.0.2.20
CBR_NOTEBOOK_WIFI_IP=192.0.2.30
CBR_BANANA_USER=banana
CBR_RASPBERRY_USER=rasp
''')
    return path


@pytest.mark.parametrize('bad', ['127.0.0.1', '0.0.0.0', '224.0.0.1',
                                '10.50.0.2', '255.255.255.255', 'rasp.local'])
def test_no_ambiguous_or_critical_network_endpoints(network, bad):
    network.write_text(network.read_text().replace('192.0.2.20', bad))
    with pytest.raises(ValueError):
        load_network(network)


@pytest.mark.parametrize('line', ['CBR_NOTEBOOK_WIFI_IP=192.0.2.40',
                                  'UNEXPECTED=anything',
                                  'CBR_BANANA_USER=$(touch /tmp/unwanted)'])
def test_unknown_duplicate_and_shell_code_rejected(network, line):
    network.write_text(network.read_text() + line + '\n')
    with pytest.raises(ValueError):
        load_network(network)


def test_duplicate_addresses_rejected(network):
    network.write_text(network.read_text().replace('192.0.2.30', '192.0.2.20'))
    with pytest.raises(ValueError):
        load_network(network)


def test_bridge_uses_central_file_instead_of_old_ip_environment(network, monkeypatch):
    env = {'CBR_NETWORK_CONFIG': str(network), 'CBR_WIFI_IP': '192.0.2.99',
           'CBR_ROBOT_WIFI_IP': '192.0.2.98'}
    monkeypatch.setattr('zenoh_session.subprocess.check_output',
                        lambda *args, **kw: json.dumps([{'addr_info': [{'local': '192.0.2.20'}]}]))
    robot = configuration('rasp', env)
    notebook = configuration('notebook', env)
    assert robot['listen']['endpoints'] == ['tcp/192.0.2.20:7447']
    assert notebook['connect']['endpoints'] == ['tcp/192.0.2.20:7447']
    assert notebook['listen']['endpoints'] == []


def test_robot_cannot_bind_an_address_missing_from_wifi(network, monkeypatch):
    monkeypatch.setattr('zenoh_session.subprocess.check_output',
                        lambda *args, **kw: json.dumps([{'addr_info': [{'local': '192.0.2.88'}]}]))
    with pytest.raises(ValueError, match='wlan0'):
        configuration('rasp', {'CBR_NETWORK_CONFIG': str(network)})


def test_firewall_defaults_to_same_notebook_address(network, monkeypatch):
    import subprocess
    import os
    result = subprocess.run(['/usr/bin/python3', str(SCRIPTS / 'firewall_rules.py'), 'rasp'],
                            env=dict(os.environ, CBR_NETWORK_CONFIG=str(network)),
                            capture_output=True, text=True, check=True)
    assert 'ip saddr 192.0.2.30 tcp dport 7447 accept' in result.stdout
    assert 'tcp dport 7447 drop' in result.stdout
    assert '22' not in result.stdout  # No SSH rule is introduced.


@pytest.mark.parametrize('role', ['banana', 'rasp'])
def test_firewall_allows_local_ethernet_address_delivery_on_loopback(network, role):
    """Linux routes a host's own 10.50.0.x address through lo, not eth0."""
    import os
    import subprocess
    result = subprocess.run(['/usr/bin/python3', str(SCRIPTS / 'firewall_rules.py'), role],
                            env=dict(os.environ, CBR_NETWORK_CONFIG=str(network)),
                            capture_output=True, text=True, check=True)
    assert 'ip daddr 10.50.0.0/30 oifname != { "eth0", "lo" } meta l4proto udp drop' in result.stdout
    wifi = 'wlan1' if role == 'banana' else 'wlan0'
    assert f'iifname "{wifi}" udp dport 9900-10039 drop' in result.stdout
    assert f'oifname "{wifi}" udp dport 9900-10039 drop' in result.stdout
    assert f'oifname "{wifi}" udp sport 9900-10039 drop' in result.stdout
