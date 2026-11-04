#!/usr/bin/env python3
"""Mission client: terminal signals detach; cancellation is always explicit."""
import argparse
import signal

import rclpy
from rclpy.action import ActionClient
from rclpy.action.client import ClientGoalHandle
from rclpy.signals import SignalHandlerOptions
from unique_identifier_msgs.msg import UUID
from interfaces.action import ExecuteMission
from rosidl_runtime_py.convert import message_to_ordereddict
import json


def goal_handle(client, uuid):
    """Address a known goal without resending it; no feedback history is replayed."""
    raw = bytes.fromhex(uuid.replace('-', ''))
    if len(raw) != 16:
        raise ValueError('UUID deve ter 32 dígitos hexadecimais')
    response = ExecuteMission.Impl.SendGoalService.Response(accepted=True)
    return ClientGoalHandle(client, UUID(uuid=list(raw)), response)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--plan')
    group.add_argument('--cancel', metavar='UUID')
    group.add_argument('--result', metavar='UUID')
    parser.add_argument('--start-pose', default='')
    parser.add_argument('--detach', action='store_true', help='Sair após aceite sem cancelar')
    args = parser.parse_args()
    def detach(signum, frame):
        raise KeyboardInterrupt
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, detach)
    node = rclpy.create_node('mission_external_client')
    client = ActionClient(node, ExecuteMission, '/mission/execute')
    def await_result(future):
        rclpy.spin_until_future_complete(node, future)
        value = future.result()
        if value is None:
            raise RuntimeError(str(future.exception()))
        return value
    def show(message):
        print(json.dumps(message_to_ordereddict(message)), flush=True)
    try:
        if not client.wait_for_server(timeout_sec=20):
            raise RuntimeError('Servidor indisponível; confira bridge e domínio. Nenhum goal enviado.')
        if args.plan:
            handle = await_result(client.send_goal_async(
                ExecuteMission.Goal(plan_id=args.plan, start_pose=args.start_pose),
                feedback_callback=lambda msg: show(msg.feedback)))
            if not handle.accepted:
                raise RuntimeError('Goal rejeitado')
            print('Goal aceito: ' + bytes(handle.goal_id.uuid).hex(), flush=True)
            if args.detach:
                return
            show(await_result(handle.get_result_async()))
        else:
            handle = goal_handle(client, args.cancel or args.result)
            show(await_result(handle.cancel_goal_async() if args.cancel else handle.get_result_async()))
    except KeyboardInterrupt:
        print('Cliente desconectado; nenhum cancelamento solicitado.', flush=True)
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
