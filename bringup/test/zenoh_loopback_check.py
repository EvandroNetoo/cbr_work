#!/usr/bin/env python3
"""Opt-in real bridge test, no hardware. Run after sourcing the ROS overlay.

Uses domains 211/212 and TCP 127.0.0.1:17447. Never starts robot launches.
"""
import json
import importlib.util
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import threading
import time

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from interfaces.action import ExecuteMission
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped, TwistStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid


def main():
    share = Path(__file__).resolve().parents[1]
    binary = os.environ.get('CBR_ZENOH_BIN', str(Path.home() / '.local/bin/zenoh-bridge-ros2dds'))
    processes = []
    contexts = []
    nodes = []
    logs = []
    executor = None
    with tempfile.TemporaryDirectory(prefix='cbr-zenoh-check-') as folder:
        env = dict(os.environ, CYCLONEDDS_URI=(share / 'config/cyclonedds_notebook.xml').as_uri(),
                   ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT')
        # rclpy contexts and bridge processes must share the same localhost profile.
        os.environ.update({k: env[k] for k in ('CYCLONEDDS_URI', 'ROS_AUTOMATIC_DISCOVERY_RANGE')})
        os.environ['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
        def bridge(role):
            cfg = json.loads((share / f'config/zenoh/{role}.json5').read_text())
            cfg['plugins']['ros2dds']['domain'] = 211 if role == 'rasp' else 212
            cfg['listen' if role == 'rasp' else 'connect']['endpoints'] = ['tcp/127.0.0.1:17447']
            path = Path(folder) / f'{role}.json'
            path.write_text(json.dumps(cfg))
            log = open(Path(folder) / f'{role}-{len(logs)}.log', 'w+')
            logs.append(log)
            process = subprocess.Popen([binary, '-c', str(path)], env=env, stdout=log, stderr=log)
            processes.append(process)
            return process
        try:
            server_bridge = bridge('rasp')
            # Client mode can exit immediately if started before the router binds.
            deadline = time.monotonic() + 10
            while True:
                assert server_bridge.poll() is None, 'router exited before listening'
                try:
                    with socket.create_connection(('127.0.0.1', 17447), timeout=.2):
                        break
                except OSError:
                    assert time.monotonic() < deadline, 'router did not open listener'
                    time.sleep(.05)
            client_bridge = bridge('notebook')
            for domain in (211, 212):
                context = Context()
                rclpy.init(context=context, domain_id=domain)
                contexts.append(context)
                nodes.append(Node(f'check_{domain}', context=context))
            server, client = nodes
            executor = MultiThreadedExecutor(num_threads=4, context=contexts[0])
            executor.add_node(server)
            executor.add_node(client)
            worker = threading.Thread(target=executor.spin, daemon=True)
            worker.start()
            completed = threading.Event()
            running = threading.Event()
            canceled = threading.Event()
            def execute(handle):
                running.set()
                for i in range(30 if handle.request.plan_id == 'disconnect' else 10):
                    if handle.is_cancel_requested:
                        handle.canceled()
                        canceled.set()
                        return ExecuteMission.Result(code=3, message='canceled')
                    handle.publish_feedback(ExecuteMission.Feedback(current_step_index=i))
                    time.sleep(.1)
                handle.succeed()
                completed.set()
                return ExecuteMission.Result(code=0, completed_steps=1, message='finished')
            action = ActionServer(server, ExecuteMission, '/mission/execute', execute,
                                  callback_group=ReentrantCallbackGroup(),
                                  cancel_callback=lambda _: CancelResponse.ACCEPT,
                                  result_timeout=3600)
            def status(request, response):
                response.success = True
                response.message = 'finished' if completed.is_set() else 'running'
                return response
            service = server.create_service(Trigger, '/mission/get_status', status)
            caller = client.create_client(Trigger, '/mission/get_status')
            action_client = ActionClient(client, ExecuteMission, '/mission/execute')
            def result(future, timeout=20):
                until = time.monotonic() + timeout
                while not future.done() and time.monotonic() < until:
                    assert all(p.poll() is None for p in processes if p not in stopped), 'bridge exited'
                    time.sleep(.02)
                assert future.done(), 'future timed out'
                return future.result()
            client_module_spec = importlib.util.spec_from_file_location(
                'mission_external_client', share / 'scripts/mission_client.py')
            client_module = importlib.util.module_from_spec(client_module_spec)
            client_module_spec.loader.exec_module(client_module)
            stopped = []
            assert action_client.wait_for_server(timeout_sec=25), 'action discovery'
            assert caller.wait_for_service(timeout_sec=10), 'service discovery'
            feedback = []
            goal = result(action_client.send_goal_async(ExecuteMission.Goal(plan_id='normal'), feedback_callback=feedback.append))
            assert goal.accepted
            assert result(goal.get_result_async()).result.code == 0
            assert feedback, 'feedback not routed'
            print('PASS goal / feedback / result via real bridges')
            goal = result(action_client.send_goal_async(ExecuteMission.Goal(plan_id='cancel')))
            assert goal.accepted
            assert result(client_module.goal_handle(action_client, bytes(goal.goal_id.uuid).hex()).cancel_goal_async()).goals_canceling
            assert result(goal.get_result_async()).result.code == 3
            assert canceled.is_set()
            print('PASS cancel via real bridges')
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            received = set()
            publishers = []
            subscriptions = []
            # Publishers appear before remote subscribers: verifies late-join history.
            for topic, kind, msg in [('/tf_static', TFMessage, TFMessage(transforms=[TransformStamped(child_frame_id='laser')])),
                                     ('/map', OccupancyGrid, OccupancyGrid(data=[0]))]:
                pub = server.create_publisher(kind, topic, qos)
                publishers.append(pub)
                time.sleep(.5)
                pub.publish(msg)
                time.sleep(.5)
                subscriptions.append(client.create_subscription(kind, topic, lambda msg, t=topic: received.add(t), qos))
            scan_pub = server.create_publisher(LaserScan, '/scan_front', 1)
            subscriptions.append(client.create_subscription(LaserScan, '/scan_front', lambda msg: received.add('/scan_front'), 1))
            until = time.monotonic()+15
            while len(received) < 3 and time.monotonic() < until:
                scan_pub.publish(LaserScan(ranges=[1.0]))
                time.sleep(.1)
            assert len(received) == 3, received
            print('PASS scan and transient-local late-join tf_static / map')
            # TF is a multiplexed topic: independently published frame chains
            # must remain complete, not be sampled as a single latest message.
            tf_buffer = Buffer(cache_time=Duration(seconds=10))
            def receive_tf(message):
                for transform in message.transforms:
                    tf_buffer.set_transform(transform, 'zenoh_loopback_check')
            subscriptions.append(client.create_subscription(TFMessage, '/tf', receive_tf, 100))
            tf_publishers = [server.create_publisher(TFMessage, '/tf', 100) for _ in range(3)]
            publishers.extend(tf_publishers)
            frame_pairs = [('probe_map', 'probe_odom'), ('probe_odom', 'probe_base'),
                           ('probe_base', 'probe_lidar')]
            periods = [.25, .05, 1 / 15]
            start = time.monotonic()
            next_due = [start] * 3
            checks = successes = 0
            while time.monotonic() - start < 4:
                steady = time.monotonic()
                now = server.get_clock().now()
                for index, (parent, child) in enumerate(frame_pairs):
                    if steady >= next_due[index]:
                        transform = TransformStamped(child_frame_id=child)
                        transform.header.frame_id = parent
                        transform.header.stamp = (
                            now + Duration(seconds=.5) if index == 0 else now).to_msg()
                        transform.transform.rotation.w = 1.0
                        tf_publishers[index].publish(TFMessage(transforms=[transform]))
                        next_due[index] = steady + periods[index]
                if steady - start > 1.5:
                    checks += 1
                    query_time = Time(nanoseconds=now.nanoseconds - 300_000_000)
                    successes += tf_buffer.can_transform('probe_map', 'probe_lidar', query_time)
                time.sleep(.02)
            assert checks and successes / checks > .9, (successes, checks)
            print('PASS transform chain from three TF publishers through bridge')

            # These names were not in the former allowlist. Domains 211/212
            # contain only fake peers: no command can reach physical hardware.
            received_commands = []
            subscriptions.append(server.create_subscription(
                TwistStamped, '/cmd_vel', received_commands.append, 1))
            external_command = client.create_publisher(TwistStamped, '/cmd_vel', 1)
            until = time.monotonic() + 10
            while not received_commands and time.monotonic() < until:
                message = TwistStamped()
                message.twist.linear.x = .123
                external_command.publish(message)
                time.sleep(.05)
            assert received_commands and received_commands[-1].twist.linear.x == .123
            print('PASS unrestricted notebook publisher reaches simulated robot')
            extra_service = server.create_service(Trigger, '/test/unlisted_service', status)
            extra_caller = client.create_client(Trigger, '/test/unlisted_service')
            assert extra_caller.wait_for_service(timeout_sec=10)
            assert result(extra_caller.call_async(Trigger.Request())).success
            extra_action = ActionServer(
                server, ExecuteMission, '/test/unlisted_action', execute,
                callback_group=ReentrantCallbackGroup())
            extra_client = ActionClient(client, ExecuteMission, '/test/unlisted_action')
            assert extra_client.wait_for_server(timeout_sec=10)
            extra_goal = result(extra_client.send_goal_async(ExecuteMission.Goal(plan_id='normal')))
            assert extra_goal.accepted
            assert result(extra_goal.get_result_async()).result.code == 0
            print('PASS service and action without explicit allowlist entries')
            completed.clear()
            goal = result(action_client.send_goal_async(ExecuteMission.Goal(plan_id='disconnect')))
            assert goal.accepted
            client_bridge.send_signal(signal.SIGINT)
            client_bridge.wait(timeout=10)
            stopped.append(client_bridge)
            assert completed.wait(8), 'server did not finish after external bridge loss'
            print('PASS accepted action completes with external bridge stopped')
            client_bridge = bridge('notebook')
            assert caller.wait_for_service(timeout_sec=20)
            # Let graph liveliness settle before the reconnection query.
            time.sleep(3)
            assert result(caller.call_async(Trigger.Request())).message == 'finished'
            print('PASS status query after bridge reconnection')
            recovered = client_module.goal_handle(action_client, bytes(goal.goal_id.uuid).hex())
            assert result(recovered.get_result_async()).result.code == 0
            print('PASS explicit result recovery by UUID after bridge reconnection')
            completed.clear()
            canceled.clear()
            cli_env = dict(env, ROS_DOMAIN_ID='212', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp')
            cli_path = Path(folder) / 'mission-client.log'
            cli_log = open(cli_path, 'w+')
            logs.append(cli_log)
            cli = subprocess.Popen(['python3', str(share / 'scripts/mission_client.py'),
                                    '--plan', 'disconnect'], env=cli_env,
                                   stdout=cli_log, stderr=cli_log)
            processes.append(cli)
            until = time.monotonic() + 20
            accepted = False
            while time.monotonic() < until:
                # A separate descriptor keeps the child's stdout offset intact.
                if 'Goal aceito:' in cli_path.read_text():
                    accepted = True
                    break
                time.sleep(.05)
            assert accepted, 'client did not acknowledge goal'
            cli.send_signal(signal.SIGINT)
            assert cli.wait(timeout=5) == 0
            stopped.append(cli)
            assert completed.wait(8) and not canceled.is_set()
            print('PASS actual mission client SIGINT detaches without canceling')
        except Exception:
            for log in logs:
                log.flush()
                print(Path(log.name).read_text()[-5000:])
            raise
        finally:
            for process in processes:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                    try: process.wait(timeout=10)
                    except subprocess.TimeoutExpired: process.kill(); process.wait()
            if executor:
                executor.shutdown(timeout_sec=3)
            for node in nodes:
                node.destroy_node()
            for context in contexts:
                context.try_shutdown()
            for log in logs:
                log.close()


if __name__ == '__main__':
    main()
