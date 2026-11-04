"""RViz main-node remapping must leave internal ROS nodes independently named."""
import importlib.util
from pathlib import Path

import pytest
from launch.actions import LogInfo
import rclpy
from rclpy.context import Context
from rclpy.node import Node

PACKAGE = Path(__file__).parents[1]


@pytest.mark.parametrize('filename', ['workstation.launch.py', 'telemetry.launch.py'])
def test_rviz_launch_scopes_unique_name_to_main_node(monkeypatch, filename):
    path = PACKAGE / 'launch' / filename
    spec = importlib.util.spec_from_file_location('tested_rviz_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    calls = []
    def capture(**kwargs):
        if kwargs.get('executable') == 'rviz2':
            calls.append(kwargs)
        return LogInfo(msg='ROS process intercepted for test')
    monkeypatch.setattr(module, 'Node', capture)
    module.generate_launch_description()
    module.generate_launch_description()
    assert len(calls) == 2
    assert all('name' not in call for call in calls)  # No global __node remap.
    assert calls[0]['ros_arguments'] != calls[1]['ros_arguments']
    args = calls[0]['ros_arguments']
    assert args[0] == '-r' and args[1].startswith('rviz:__node:=')
    expected = args[1].split(':=', 1)[1]
    monkeypatch.setenv('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
    monkeypatch.setenv('CYCLONEDDS_URI', (PACKAGE / 'config/cyclonedds_notebook.xml').as_uri())
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'SYSTEM_DEFAULT')
    context = Context()
    rclpy.init(args=['--ros-args', *args], context=context, domain_id=217)
    main = auxiliary = None
    try:
        main = Node('rviz', context=context)
        auxiliary = Node('rviz_support', context=context)
        assert main.get_name() == expected
        assert auxiliary.get_name() == 'rviz_support'
    finally:
        if main is not None:
            main.destroy_node()
        if auxiliary is not None:
            auxiliary.destroy_node()
        context.try_shutdown()
