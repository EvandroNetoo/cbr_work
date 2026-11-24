"""OLED da base: snapshot de missão via DDS e animação em um processo separado."""

import math
import fcntl
import time

from interfaces.msg import ManipulationState
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from .mission_face import OPERATION_EXPRESSIONS, expression_for_mission, validate_expression


def create_face(*, i2c_bus, i2c_address, fps):
    # A importação é tardia: dependência ou OLED ausente não derruba a base.
    from .face_animation import ExpressoesFaciais
    from .tela import Tela

    return ExpressoesFaciais(Tela(i2c_bus=i2c_bus, i2c_address=i2c_address), fps=fps)


class MissionFaceNode(Node):
    def __init__(self, face_factory=None, **kwargs):
        super().__init__('mission_face_node', **kwargs)
        self.declare_parameter('mission_state_topic', '/mission/state')
        self.declare_parameter('mission_active_topic', '/mission/active')
        self.declare_parameter('navigation_target_topic', '/mission/navigation_target')
        self.declare_parameter('show_menu_when_idle', False)
        self.declare_parameter('i2c_bus', 0)
        self.declare_parameter('i2c_address', 0x3C)
        self.declare_parameter('fps', 20.0)
        self.declare_parameter('retry_interval_sec', 5.0)
        self._special_expressions = {}
        for state, default in (
            ('idle', 'neutro'), ('unknown_state', 'triste'),
            ('unknown_operation', 'neutro'), ('disconnected', 'neutro'),
        ):
            name = f'expressions.{state}'
            self.declare_parameter(name, default)
            self._special_expressions[state] = validate_expression(
                name, self.get_parameter(name).value)
        self._operation_expressions = {}
        for operation, default in OPERATION_EXPRESSIONS.items():
            name = f'expressions.operations.{operation}'
            self.declare_parameter(name, default)
            self._operation_expressions[operation] = validate_expression(
                name, self.get_parameter(name).value)
        self._fps = float(self.get_parameter('fps').value)
        self._retry_interval = float(self.get_parameter('retry_interval_sec').value)
        for name, value in (('fps', self._fps), ('retry_interval_sec', self._retry_interval)):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} deve ser positivo e finito.')
        self._bus = int(self.get_parameter('i2c_bus').value)
        self._address = int(self.get_parameter('i2c_address').value)
        if self._bus < 0 or not 0x03 <= self._address <= 0x77:
            raise ValueError('Barramento ou endereço I2C inválido.')

        self._factory = face_factory or create_face
        self._face = None
        self._next_attempt = 0.0
        self._expression = self._special_expressions['idle']
        self._recovering = False
        self._mission_recovering = False
        self._state_seen = False
        self._navigating = False
        self._navigation_target = ''
        self._pick_id = None
        self._show_menu_when_idle = bool(self.get_parameter('show_menu_when_idle').value)
        self._mission_active = False
        # The menu probes this advisory lock; a crash releases it automatically.
        self._menu_lock = open('/tmp/cbr_mission_face.lock', 'a')
        qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        topic = str(self.get_parameter('mission_state_topic').value)
        self._subscription = self.create_subscription(
            ManipulationState, topic, self._on_mission_state, qos)
        self._active_subscription = self.create_subscription(
            Bool, str(self.get_parameter('mission_active_topic').value),
            self._on_mission_active, qos)
        self._target_subscription = self.create_subscription(
            String, str(self.get_parameter('navigation_target_topic').value),
            self._on_navigation_target, qos)
        self._pick_subscription = self.create_subscription(
            String, '/mission/pick_target', self._on_pick_target, qos)
        self._recovery_subscription = self.create_subscription(
            String, '/manipulation/motion_recovery', self._on_recovery, qos)
        self._mission_recovery_subscription = self.create_subscription(
            String, '/mission/recovery', self._on_mission_recovery, qos)
        # A tela segue animando mesmo sem novas mensagens ou com /clock parado.
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._animation_timer = self.create_timer(
            1.0 / self._fps, self._animate, clock=self._steady_clock)
        self._discovery_timer = self.create_timer(
            1.0, self._check_publisher, clock=self._steady_clock)
        self.get_logger().info(f'Tela da base acompanha {topic}; aguardando missão.')

    def _on_mission_active(self, message):
        self._mission_active = message.data
        if not self._mission_active:
            self._navigating = False
            self._navigation_target = ''
        if not self._show_menu_when_idle:
            return
        if self._mission_active:
            try:
                fcntl.flock(self._menu_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                self._mission_active = False
                self.get_logger().warning('Outro processo da carinha já está usando o OLED.')
        else:
            # Finish OLED cleanup before allowing the menu to resume drawing.
            self._release_display()
            fcntl.flock(self._menu_lock, fcntl.LOCK_UN)

    def _on_navigation_target(self, message):
        self._navigation_target = message.data.strip()

    def _on_pick_target(self, message):
        self._pick_id = message.data.strip() or None

    def _on_mission_state(self, message):
        self._state_seen = True
        self._navigating = message.active_operation == 'navigate' and message.state_known
        self._set_expression(expression_for_mission(
            message.active_operation, message.state_known,
            operation_expressions=self._operation_expressions,
            idle=self._special_expressions['idle'],
            unknown_state=self._special_expressions['unknown_state'],
            unknown_operation=self._special_expressions['unknown_operation']))

    def _set_expression(self, expression):
        if expression != self._expression:
            self._expression = expression
            self.get_logger().info(f'Expressão da base: {expression}')

    def _on_recovery(self, message):
        self._recovering = bool(message.data)

    def _on_mission_recovery(self, message):
        self._mission_recovering = bool(message.data)

    def _check_publisher(self):
        if self._pick_subscription.get_publisher_count() == 0:
            self._pick_id = None
        if self._target_subscription.get_publisher_count() == 0:
            self._navigation_target = ''
        if (self._show_menu_when_idle and self._mission_active
                and self._active_subscription.get_publisher_count() == 0):
            self._on_mission_active(Bool(data=False))
        # O tópico publica mudanças, não um heartbeat: silêncio não significa falha.
        if self._state_seen and self._subscription.get_publisher_count() == 0:
            self._state_seen = False
            self._navigating = False
            self._navigation_target = ''
            self._set_expression(self._special_expressions['disconnected'])

    def _animate(self):
        if self._show_menu_when_idle and not self._mission_active:
            return
        if not self._show_menu_when_idle:
            try:
                fcntl.flock(self._menu_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                return
        if self._face is None:
            if time.monotonic() < self._next_attempt:
                return
            try:
                self._face = self._factory(
                    i2c_bus=self._bus, i2c_address=self._address, fps=self._fps)
                self.get_logger().info('Display OLED conectado.')
            except Exception as error:
                self._display_failed(error)
                return
        try:
            recovering = self._recovering or self._mission_recovering
            self._face.definir_destino_navegacao(
                self._navigation_target if not recovering and self._navigating
                and self._navigation_target else None)
            self._face.definir_id_coleta(self._pick_id)
            self._face.atualizar('morto' if recovering else self._expression)
        except Exception as error:
            self._display_failed(error)

    def _release_display(self):
        face, self._face = self._face, None
        if face is not None:
            try:
                face.tela.display.cleanup()
            except Exception as error:
                self.get_logger().warning(f'Falha ao liberar OLED: {error}')

    def _display_failed(self, error):
        self._release_display()
        self._next_attempt = time.monotonic() + self._retry_interval
        self.get_logger().warning(
            f'OLED indisponível: {error}. Nova tentativa em {self._retry_interval:g} s.')

    def destroy_node(self):
        self._animation_timer.cancel()
        self._discovery_timer.cancel()
        self._release_display()
        if self._menu_lock is not None:
            self._menu_lock.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MissionFaceNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
