"""Freshness must reject silence, backlogs and future clock errors."""
from bringup.base_network_guard import Freshness


def samples():
    state = Freshness()
    for name in ('scan', 'odom', 'command'):
        state.update(name, 100, 1000)
    return state


def test_missing_inputs_and_command_loss_stop():
    assert not Freshness().ready(100, 1000)
    assert samples().ready(100.2, 1000.2)
    assert not samples().ready(100.4, 1000.4)


def test_replayed_and_future_data_do_not_restore_motion():
    state = samples()
    state.update('command', 95, 1000)
    assert not state.ready(100, 1000)
    state.update('command', 101, 1000)
    assert not state.ready(100, 1000)


def test_scan_or_odometry_loss_blocks_fresh_commands():
    for missing in ('scan', 'odom'):
        state = samples()
        for name in ('scan', 'odom', 'command'):
            if name != missing:
                state.update(name, 101, 1001)
        assert not state.ready(101, 1001)


def test_ros_gate_stops_after_command_scan_or_odom_loss(monkeypatch):
    """Real publishers, subscribers and timer; no controllers or motor drivers."""
    from pathlib import Path
    import time
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from geometry_msgs.msg import TwistStamped
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry
    from bringup.base_network_guard import BaseNetworkGuard

    xml = Path(__file__).parents[1] / 'config/cyclonedds_notebook.xml'
    monkeypatch.setenv('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
    monkeypatch.setenv('CYCLONEDDS_URI', xml.as_uri())
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'SYSTEM_DEFAULT')
    context = Context()
    rclpy.init(context=context, domain_id=213)
    guard = BaseNetworkGuard(context=context)
    peer = Node('synthetic_sensors', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(guard)
    executor.add_node(peer)
    messages = []
    peer.create_subscription(TwistStamped, '/cmd_vel_guarded', messages.append, 1)
    pubs = {
        'command': (peer.create_publisher(TwistStamped, '/cmd_vel', 1), TwistStamped),
        'scan': (peer.create_publisher(LaserScan, '/scan_front', 1), LaserScan),
        'odom': (peer.create_publisher(Odometry, '/wheel/odom', 1), Odometry),
    }
    def spin(duration, omitted=None):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            for name, (publisher, kind) in pubs.items():
                if name == omitted:
                    continue
                msg = kind()
                msg.header.stamp = peer.get_clock().now().to_msg()
                if name == 'command':
                    msg.twist.linear.x = 0.1
                publisher.publish(msg)
            executor.spin_once(timeout_sec=.02)
            time.sleep(.01)
    try:
        for missing in ('command', 'scan', 'odom'):
            spin(.5)
            assert any(msg.twist.linear.x > 0 for msg in messages[-5:])
            spin(1, omitted=missing)
            assert messages[-1].twist.linear.x == 0
    finally:
        executor.shutdown()
        guard.destroy_node()
        peer.destroy_node()
        context.shutdown()
