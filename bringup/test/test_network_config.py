"""One network file must drive SSH, firewall and bridge without stale env overrides."""
import json
from pathlib import Path
import sys

import pytest

SCRIPTS = Path(__file__).parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPTS))
from network_config import interface_for_address, load_network
from zenoh_session import configuration


@pytest.fixture
def network(tmp_path):
    path = tmp_path / 'network.env'
    path.write_text('''CBR_BANANA_WIFI_IP=192.0.2.10
CBR_RASPBERRY_WIFI_IP=192.0.2.20
CBR_NOTEBOOK_WIFI_IP=192.0.2.30
CBR_NOTEBOOK_WIFI_IP_WSL=192.0.2.40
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
    network.write_text(network.read_text().replace('192.0.2.40', '192.0.2.30'))
    with pytest.raises(ValueError):
        load_network(network)


def test_bridge_uses_central_file_instead_of_old_ip_environment(network, monkeypatch):
    env = {'CBR_NETWORK_CONFIG': str(network), 'CBR_WIFI_IP': '192.0.2.99',
           'CBR_ROBOT_WIFI_IP': '192.0.2.98'}
    monkeypatch.setattr('network_config.subprocess.check_output',
                        lambda *args, **kw: json.dumps([
                            {'ifname': 'wlx088af13ae7c1',
                             'addr_info': [{'local': '192.0.2.20'}]},
                        ]))
    robot = configuration('rasp', env)
    notebook = configuration('notebook', env)
    assert robot['listen']['endpoints'] == ['tcp/192.0.2.20:7447']
    assert notebook['connect']['endpoints'] == ['tcp/192.0.2.20:7447']
    assert notebook['listen']['endpoints'] == []


def test_notebook_bridge_follows_isolated_local_domain(network):
    config = configuration('notebook', {
        'CBR_NETWORK_CONFIG': str(network),
        'ROS_DOMAIN_ID': '12',
    })
    assert config['plugins']['ros2dds']['domain'] == 12
    assert config['timestamping'] == {
        'enabled': {'router': True, 'peer': False, 'client': False},
        'drop_future_timestamp': False,
    }
    marker = (r'^/?rviz_moveit_motion_planning_display/'
              r'robot_interaction_interactive_marker_topic(?:/.*)?$')
    assert config['plugins']['ros2dds']['deny'] == {
        'publishers': [marker],
        'subscribers': [marker],
        'service_servers': [marker],
        'service_clients': [marker],
    }


def test_native_notebook_keeps_original_timestamp_configuration(network):
    config = configuration('notebook', {
        'CBR_NETWORK_CONFIG': str(network),
        'ROS_DOMAIN_ID': '11',
    })
    assert config['plugins']['ros2dds']['domain'] == 11
    assert 'timestamping' not in config
    assert 'deny' not in config['plugins']['ros2dds']


@pytest.mark.parametrize('domain', ['-1', '233'])
def test_notebook_bridge_rejects_invalid_local_domain(network, domain):
    with pytest.raises(ValueError, match='ROS_DOMAIN_ID'):
        configuration('notebook', {
            'CBR_NETWORK_CONFIG': str(network),
            'ROS_DOMAIN_ID': domain,
        })


def test_robot_cannot_bind_an_address_missing_from_wifi(network, monkeypatch):
    monkeypatch.setattr('network_config.subprocess.check_output',
                        lambda *args, **kw: json.dumps([
                            {'ifname': 'wlan1',
                             'addr_info': [{'local': '192.0.2.88'}]},
                        ]))
    with pytest.raises(ValueError, match='não está atribuído'):
        configuration('rasp', {'CBR_NETWORK_CONFIG': str(network)})


def test_interface_is_discovered_from_address_not_name(monkeypatch):
    monkeypatch.setattr('network_config.subprocess.check_output',
                        lambda *args, **kw: json.dumps([
                            {'ifname': 'wlan1', 'addr_info': [{'local': '192.0.2.10'}]},
                            {'ifname': 'wlx088af13ae7c1',
                             'addr_info': [{'local': '192.0.2.20'}]},
                        ]))
    assert interface_for_address('192.0.2.20') == 'wlx088af13ae7c1'


def test_firewall_allows_both_notebook_addresses(network, monkeypatch):
    import subprocess
    import os
    result = subprocess.run(['/usr/bin/python3', str(SCRIPTS / 'firewall_rules.py'), 'rasp'],
                            env=dict(os.environ, CBR_NETWORK_CONFIG=str(network)),
                            capture_output=True, text=True, check=True)
    assert 'ip saddr 192.0.2.30 tcp dport 7447 accept' in result.stdout
    assert 'ip saddr 192.0.2.40 tcp dport 7447 accept' in result.stdout
    assert 'ip daddr 192.0.2.20' in result.stdout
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
    assert 'iifname != { "eth0", "lo" } udp dport 9900-10039 drop' in result.stdout
    assert 'oifname != { "eth0", "lo" } udp dport 9900-10039 drop' in result.stdout
    assert 'oifname != { "eth0", "lo" } udp sport 9900-10039 drop' in result.stdout


@pytest.mark.parametrize('ssh_status', [0, 1])
def test_ip_update_only_copies_config_and_reloads_existing_raspberry_firewall(
        tmp_path, ssh_status):
    """Intercept SSH/rsync: an IP edit must never rebuild or provision a robot."""
    import os
    import subprocess

    fake_bin = tmp_path / 'bin'
    fake_bin.mkdir()
    calls_path = tmp_path / 'calls.jsonl'
    fake_tool = '''#!/usr/bin/python3
import json, os, pathlib, sys
record = {'tool': pathlib.Path(sys.argv[0]).name, 'args': sys.argv[1:]}
if record['tool'] == 'rsync' and sys.argv[-2].endswith('isolation.nft'):
    record['rules'] = pathlib.Path(sys.argv[-2]).read_text()
with open(os.environ['CBR_TEST_CALLS'], 'a') as stream:
    stream.write(json.dumps(record) + '\\n')
if record['tool'] == 'ssh':
    sys.exit(int(os.environ['CBR_TEST_SSH_STATUS']))
'''
    for name in ('ssh', 'rsync'):
        tool = fake_bin / name
        tool.write_text(fake_tool)
        tool.chmod(0o755)
    env = dict(os.environ, PATH=str(fake_bin) + ':/usr/bin:/bin',
               CBR_TEST_CALLS=str(calls_path), CBR_TEST_SSH_STATUS=str(ssh_status))
    for key in ('CBR_NETWORK_CONFIG', 'CBR_BANANA_SSH', 'CBR_RASPBERRY_SSH'):
        env.pop(key, None)
    repo = SCRIPTS.parents[1]
    result = subprocess.run(['bash', str(repo / 'configure_robot_network.bash')],
                            env=env, capture_output=True, text=True)
    assert result.returncode == ssh_status, result.stderr
    calls = [json.loads(line) for line in calls_path.read_text().splitlines()]
    assert [call['tool'] for call in calls] == ['rsync', 'rsync', 'rsync', 'ssh']
    network = load_network(repo / 'bringup/config/robot_network.env')
    assert calls[0]['args'][-1].startswith(network['CBR_BANANA_USER'] + '@')
    assert calls[1]['args'][-1].startswith(network['CBR_RASPBERRY_USER'] + '@')
    assert calls[2]['rules'].startswith('add table inet cbr_isolation\nflush table inet cbr_isolation\n')
    assert 'oifname != { "eth0", "lo" }' in calls[2]['rules']
    remote = calls[3]['args'][-1]
    assert 'nft --check' in remote
    assert 'systemctl reload cbr-firewall.service' in remote
    assert 'systemctl --user try-restart cbr-zenoh.service' in remote
    assert all(command not in remote for command in (
        'colcon', 'enable-linger', 'daemon-reload', 'cbr-banana.service', 'cbr-rasp.service'))
    if ssh_status:
        assert 'não concluída' in result.stderr
