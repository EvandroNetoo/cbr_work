"""Guard strict Ethernet isolation of the critical DDS domain."""

from pathlib import Path
import xml.etree.ElementTree as ET

import pytest


CONFIG = Path(__file__).parents[1] / 'config'
NS = {'c': 'https://cdds.io/config'}


def test_wsl_uses_mirrored_interface_spdp_without_redundancy():
    domain = ET.parse(CONFIG / 'cyclonedds_wsl.xml').find('c:Domain', NS)
    general = domain.find('c:General', NS)
    interface = general.find('c:Interfaces/c:NetworkInterface', NS)
    assert interface.get('autodetermine') == 'true'
    assert general.findtext('c:AllowMulticast', namespaces=NS) == 'spdp'
    assert general.findtext('c:RedundantNetworking', namespaces=NS) == 'false'
    assert domain.findtext('c:Discovery/c:ParticipantIndex', namespaces=NS) == 'auto'


@pytest.mark.parametrize('role,own,other,wifi', [
    ('banana', '10.50.0.1', '10.50.0.2', 'wlan1'),
    ('rasp', '10.50.0.2', '10.50.0.1', 'wlan0'),
])
def test_only_cable_peers_and_interface_are_allowed(role, own, other, wifi):
    domain = ET.parse(CONFIG / f'cyclonedds_{role}.xml').find('c:Domain', NS)
    general = domain.find('c:General', NS)
    interfaces = general.findall('c:Interfaces/c:NetworkInterface', NS)
    assert len(interfaces) == 1
    assert interfaces[0].get('name') == 'eth0'
    assert interfaces[0].get('address') == own
    assert interfaces[0].get('presence_required', 'true') == 'true'
    assert general.findtext('c:DontRoute', namespaces=NS) == 'true'
    assert general.findtext('c:AllowMulticast', namespaces=NS) == 'false'
    assert general.findtext('c:MulticastRecvNetworkInterfaceAddresses', namespaces=NS) == 'none'
    # Stock 0.10.5 crashes in wras_cover_locatorset when redundancy is enabled.
    assert general.findtext('c:RedundantNetworking', namespaces=NS) == 'false'
    discovery = domain.find('c:Discovery', NS)
    assert discovery.findtext('c:ParticipantIndex', namespaces=NS) == 'auto'
    assert discovery.findtext('c:SPDPInterval', namespaces=NS) == '1 s'
    assert {peer.get('Address') for peer in discovery.findall('c:Peers/c:Peer', NS)} == {own, other}
