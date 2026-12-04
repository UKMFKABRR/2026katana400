"""network_setup writes a valid Fast DDS peer list and environment file."""
import os
import xml.etree.ElementTree as ET

import pytest

from katana400_ros2 import network_setup as ns

NS = '{http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles}'


def test_xml_lists_localhost_and_both_peers(tmp_path):
    assert ns.main(['--peers', '192.168.1.10', '192.168.1.20', '--domain', '30', '--dir', str(tmp_path)]) == 0
    root = ET.parse(os.path.join(tmp_path, 'katana_fastdds.xml')).getroot()
    part = root.find(NS + 'participant')
    assert part.get('is_default_profile') == 'true'
    addrs = [a.text for a in part.iter(NS + 'address')]
    assert addrs == ['127.0.0.1', '192.168.1.10', '192.168.1.20']
    bash = open(os.path.join(tmp_path, 'katana_network.bash')).read()
    assert 'export ROS_DOMAIN_ID=30' in bash
    assert 'export RMW_IMPLEMENTATION=rmw_fastrtps_cpp' in bash
    assert f"export FASTRTPS_DEFAULT_PROFILES_FILE={os.path.join(tmp_path, 'katana_fastdds.xml')}" in bash


def test_bad_input_is_rejected(tmp_path):
    assert ns.main(['--peers', '192.168.1.300', '--dir', str(tmp_path)]) == 1
    with pytest.raises(ValueError):
        ns.build_bash(150, 'x.xml', ['10.0.0.1'])
