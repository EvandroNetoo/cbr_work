"""Execução de objetivos e movimentos através do MoveIt 2."""

from __future__ import annotations

import math
import threading
import time
from collections.abc import Sequence
from collections.abc import Callable

import rclpy
from action_msgs.msg import GoalStatus
from interfaces.action import AnalyzeScene
from interfaces.msg import (
    AprilTagStampedDetection, ContainerStampedDetection, TableSurfaceGrid,
)
from moveit_msgs.action import MoveGroup
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from .configuracao import (
    ACELERACAO_MAXIMA,
    ACELERACAO_MAXIMA_DA_GARRA,
    AMOSTRAS_ESTAVEIS_NECESSARIAS,
    ESTADOS_DOS_GRUPOS,
    GRUPO_BRACO,
    GRUPO_BRACO_GARRA,
    GRUPO_GARRA,
    REFERENCIAL_BASE,
    TENTATIVAS_DE_PLANEJAMENTO,
    TENTATIVAS_DE_PLANEJAMENTO_ARTICULAR,
    TEMPO_DE_PLANEJAMENTO,
    TEMPO_DE_PLANEJAMENTO_ARTICULAR,
    TEMPO_LIMITE_DE_ASSENTAMENTO,
    TOLERANCIA_DE_ASSENTAMENTO_DA_GARRA,
    TOLERANCIA_DE_ASSENTAMENTO_DO_BRACO,
    TOLERANCIA_DA_JUNTA_DA_GARRA,
    TOLERANCIA_DAS_JUNTAS_DE_ESTADOS,
    VELOCIDADE_DE_ASSENTAMENTO_DA_GARRA,
    VELOCIDADE_DE_ASSENTAMENTO_DO_BRACO,
    VELOCIDADE_MAXIMA,
    VELOCIDADE_MAXIMA_DA_GARRA,
    PosicoesJuntas,
)
from .restricoes import ListaDeRestricoes, restricoes_de_posicao_inicial


class OperacaoCancelada(RuntimeError):
    """A operação pai recebeu uma solicitação de cancelamento."""


class MovimentoIncerto(RuntimeError):
    """A motion has no confirmed terminal result; automatic replay is forbidden."""


class FalhaDoMoveIt(RuntimeError):
    """Falha devolvida pelo MoveIt, preservando o código numérico original."""

    def __init__(self, message: str, error_code: int | None = None) -> None:
        super().__init__(message)
        self.error_code = error_code


class ExecutorDoMoveIt:
    """Encapsula a comunicação com o servidor de ação do MoveIt."""

    def __init__(
        self,
        no: Node | None = None,
        *,
        cancelamento_solicitado: Callable[[], bool] | None = None,
        callback_group=None,
        move_group_action: str = "/move_action",
        vision_action: str = "/vision/analyze_scene",
        joint_states_topic: str = "/joint_states",
        monitorar_estados_continuamente: bool = True,
        recuperacao_por_reposicionamento: Callable[[], bool] | None = None,
        max_attempts: int = 2,
        action_timeout_s: float = 120.0,
    ) -> None:
        if isinstance(max_attempts, bool) or not isinstance(max_attempts, int) or max_attempts < 1:
            raise ValueError('max_attempts deve ser inteiro positivo.')
        if not math.isfinite(action_timeout_s) or action_timeout_s <= 0.0:
            raise ValueError('action_timeout_s deve ser finito e positivo.')
        self._max_attempts = max_attempts
        self._action_timeout_s = action_timeout_s
        self._possui_no = no is None
        self.no = no or rclpy.create_node("pegar_e_colocar")
        self._cancelamento_solicitado = cancelamento_solicitado or (lambda: False)
        self._recuperacao_por_reposicionamento = recuperacao_por_reposicionamento or (lambda: False)
        self._objetivo_ativo = None
        self._recovery_publisher = self.no.create_publisher(
            String, '/manipulation/motion_recovery',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._recovery_publisher.publish(String(data=''))
        self._trava_do_objetivo = threading.Lock()
        self._condicao_dos_estados = threading.Condition()
        self.cliente_do_move_group = ActionClient(
            self.no, MoveGroup, move_group_action, callback_group=callback_group
        )
        self.cliente_da_visao = ActionClient(
            self.no, AnalyzeScene, vision_action, callback_group=callback_group
        )
        self.posicoes_juntas_atuais: dict[str, float] = {}
        self.velocidades_juntas_atuais: dict[str, float] = {}
        self.sequencia_dos_estados_das_juntas = 0
        self._topico_dos_estados_das_juntas = joint_states_topic
        self._grupo_de_callbacks = callback_group
        self._geracao_do_monitoramento = 0
        self.inscricao_nos_estados_das_juntas = None
        if monitorar_estados_continuamente:
            self.iniciar_monitoramento_dos_estados()

    def iniciar_monitoramento_dos_estados(self) -> None:
        """Assina os estados das juntas enquanto uma operação estiver ativa."""
        with self._condicao_dos_estados:
            if self.inscricao_nos_estados_das_juntas is not None:
                return
            self.posicoes_juntas_atuais.clear()
            self.velocidades_juntas_atuais.clear()
            self.sequencia_dos_estados_das_juntas = 0
            self._geracao_do_monitoramento += 1
            geracao = self._geracao_do_monitoramento
            self.inscricao_nos_estados_das_juntas = self.no.create_subscription(
                JointState,
                self._topico_dos_estados_das_juntas,
                lambda mensagem: self._receber_estados_das_juntas(
                    mensagem, geracao
                ),
                10,
                callback_group=self._grupo_de_callbacks,
            )

    def parar_monitoramento_dos_estados(self) -> None:
        """Remove a assinatura para não processar telemetria enquanto ocioso."""
        with self._condicao_dos_estados:
            inscricao = self.inscricao_nos_estados_das_juntas
            if inscricao is None:
                return
            self.inscricao_nos_estados_das_juntas = None
            self._geracao_do_monitoramento += 1
            self._condicao_dos_estados.notify_all()
        self.no.destroy_subscription(inscricao)

    def aguardar_primeiro_estado(self, timeout_sec: float = 1.0) -> bool:
        """Aguarda uma leitura nova após reativar o monitoramento."""
        if timeout_sec < 0.0:
            raise ValueError("O tempo limite não pode ser negativo.")
        prazo = time.monotonic() + timeout_sec
        while True:
            with self._condicao_dos_estados:
                if self.sequencia_dos_estados_das_juntas > 0:
                    return True
                if self.inscricao_nos_estados_das_juntas is None:
                    return False
                restante = prazo - time.monotonic()
                if restante <= 0.0:
                    return False
                if not self._possui_no:
                    self._condicao_dos_estados.wait(min(0.05, restante))
                    self._verificar_cancelamento()
                    continue
            self._verificar_cancelamento()
            rclpy.spin_once(self.no, timeout_sec=min(0.05, restante))

    def _receber_estados_das_juntas(
        self, mensagem: JointState, geracao: int | None = None
    ) -> None:
        with self._condicao_dos_estados:
            if (
                geracao is not None
                and geracao != self._geracao_do_monitoramento
            ):
                return
            self.posicoes_juntas_atuais.update(zip(mensagem.name, mensagem.position))
            self.velocidades_juntas_atuais = dict(zip(mensagem.name, mensagem.velocity))
            self.sequencia_dos_estados_das_juntas += 1
            self._condicao_dos_estados.notify_all()

    def _verificar_cancelamento(self) -> None:
        if self._cancelamento_solicitado():
            self.cancelar_objetivo_ativo()
            raise OperacaoCancelada("Operação de manipulação cancelada.")

    def _aguardar_futuro(self, futuro, timeout_sec: float | None = None):
        """Wait without recursively spinning a node owned by another executor."""
        if timeout_sec is None:
            timeout_sec = getattr(self, '_action_timeout_s', 120.0)
        concluido = threading.Event()
        futuro.add_done_callback(lambda _futuro: concluido.set())
        prazo = time.monotonic() + timeout_sec
        while not futuro.done():
            self._verificar_cancelamento()
            restante = prazo - time.monotonic()
            if restante <= 0.0:
                raise TimeoutError("Operação ROS excedeu o tempo limite.")
            if self._possui_no:
                rclpy.spin_once(self.no, timeout_sec=min(0.05, restante))
            else:
                concluido.wait(min(0.05, restante))
        if futuro.exception() is not None:
            raise futuro.exception()
        return futuro.result()

    def cancelar_objetivo_ativo(self) -> None:
        with self._trava_do_objetivo:
            objetivo = self._objetivo_ativo
        if objetivo is not None:
            objetivo.cancel_goal_async()

    def _definir_objetivo_ativo(self, objetivo) -> None:
        with self._trava_do_objetivo:
            self._objetivo_ativo = objetivo

    def aguardar_o_servidor(self) -> None:
        self.no.get_logger().info("Aguardando o servidor de planejamento do MoveIt...")
        if not self.cliente_do_move_group.wait_for_server(timeout_sec=15.0):
            raise RuntimeError(
                "Servidor /move_action não encontrado. Inicie o real_planning.launch.py na Banana Pi."
            )

    def analisar_cena(
        self,
        duracao_da_analise: float,
        *,
        analisar_apriltags: bool,
        analisar_containers_hsv: bool = False,
        analisar_mesa_branca: bool = False,
        altura_mesa_m: float = 0.0,
        apriltag_max_depth_m: float = 0.0,
        mesa_x_min_m: float = 0.0,
        mesa_x_max_m: float = 0.0,
        mesa_y_min_m: float = 0.0,
        mesa_y_max_m: float = 0.0,
        resolucao_grade_m: float = 0.0,
        pp_reference_z_m: float | None = None,
        pp_reference_z_tolerance_m: float = 0.015,
    ) -> tuple[
        list[AprilTagStampedDetection],
        list[ContainerStampedDetection],
    ]:
        """Run one coherent camera session for the requested detectors."""
        if duracao_da_analise <= 0.0:
            raise ValueError("A duração da análise deve ser positiva.")
        if (
            not analisar_apriltags
            and not analisar_containers_hsv
            and not analisar_mesa_branca
        ):
            raise ValueError("A análise deve solicitar ao menos um detector.")
        if analisar_mesa_branca:
            bounds = (
                mesa_x_min_m, mesa_x_max_m, mesa_y_min_m, mesa_y_max_m,
                resolucao_grade_m,
            )
            if not all(math.isfinite(value) for value in bounds):
                raise ValueError('A grade da mesa deve possuir valores finitos.')
            if (
                mesa_x_min_m > mesa_x_max_m
                or mesa_y_min_m > mesa_y_max_m
                or resolucao_grade_m <= 0.0
            ):
                raise ValueError('Os limites ou a resolução da mesa são inválidos.')

        self.no.get_logger().info(
            "Aguardando /vision/analyze_scene para analisar a cena..."
        )
        if not self.cliente_da_visao.wait_for_server(timeout_sec=10.0):
            raise RuntimeError(
                "A ação /vision/analyze_scene não está disponível. "
                "Inicie o pacote vision antes da sequência."
            )

        objetivo = AnalyzeScene.Goal()
        if pp_reference_z_m is not None:
            objetivo.classify_pp_tags = True
            objetivo.pp_reference_z_m = float(pp_reference_z_m)
            objetivo.pp_reference_z_tolerance_m = float(pp_reference_z_tolerance_m)
        objetivo.requested_detectors = 0
        if analisar_apriltags:
            objetivo.requested_detectors |= AnalyzeScene.Goal.APRILTAGS
        if analisar_containers_hsv:
            objetivo.requested_detectors |= AnalyzeScene.Goal.CONTAINERS_HSV
        if analisar_mesa_branca:
            objetivo.requested_detectors |= AnalyzeScene.Goal.TABLE_SURFACE
        nanossegundos_totais = round(duracao_da_analise * 1_000_000_000)
        segundos, nanossegundos = divmod(nanossegundos_totais, 1_000_000_000)
        objetivo.duration.sec = segundos
        objetivo.duration.nanosec = nanossegundos
        objetivo.work_surface_height_m = float(altura_mesa_m)
        objetivo.apriltag_max_depth_m = float(apriltag_max_depth_m)
        objetivo.table_search_x_min_m = float(mesa_x_min_m)
        objetivo.table_search_x_max_m = float(mesa_x_max_m)
        objetivo.table_search_y_min_m = float(mesa_y_min_m)
        objetivo.table_search_y_max_m = float(mesa_y_max_m)
        objetivo.table_grid_resolution_m = float(resolucao_grade_m)

        futuro_do_envio = self.cliente_da_visao.send_goal_async(objetivo)
        try:
            manipulador_do_objetivo = self._aguardar_futuro(futuro_do_envio, 5.0)
        except TimeoutError as error:
            raise RuntimeError("O detector não respondeu ao pedido de análise.") from error
        if manipulador_do_objetivo is None or not manipulador_do_objetivo.accepted:
            raise RuntimeError("A visão rejeitou o pedido de análise da cena.")

        futuro_do_resultado = manipulador_do_objetivo.get_result_async()
        self._definir_objetivo_ativo(manipulador_do_objetivo)
        try:
            resultado_da_acao = self._aguardar_futuro(
                futuro_do_resultado, duracao_da_analise + 5.0
            )
        except TimeoutError:
            manipulador_do_objetivo.cancel_goal_async()
            raise RuntimeError("O detector excedeu o tempo limite da análise.")
        finally:
            self._definir_objetivo_ativo(None)
        if (
            resultado_da_acao is None
            or resultado_da_acao.status != GoalStatus.STATUS_SUCCEEDED
        ):
            self._verificar_cancelamento()
            estado = (
                resultado_da_acao.status
                if resultado_da_acao is not None
                else "sem resultado"
            )
            detalhe = (
                resultado_da_acao.result.message
                if resultado_da_acao is not None
                and resultado_da_acao.result is not None
                else "sem detalhes"
            )
            raise RuntimeError(
                f"A análise da cena falhou (estado {estado}): {detalhe}"
            )

        apriltags = list(resultado_da_acao.result.best_apriltags_base)
        containers = list(resultado_da_acao.result.best_containers_base)
        table_grid = resultado_da_acao.result.table_surface_grid
        if any(
            not isinstance(item, ContainerStampedDetection)
            for item in containers
        ):
            raise RuntimeError('A visão retornou um contêiner com tipo inválido.')
        referencias_invalidas = sorted({
            item.header.frame_id
            for item in [*apriltags, *containers]
            if item.header.frame_id != REFERENCIAL_BASE
        })
        if referencias_invalidas:
            raise RuntimeError(
                f"A análise retornou detecções fora de {REFERENCIAL_BASE}: "
                f"{referencias_invalidas}."
            )
        if analisar_mesa_branca:
            if not isinstance(table_grid, TableSurfaceGrid):
                raise RuntimeError('A visão retornou uma grade de mesa inválida.')
            if table_grid.header.frame_id != REFERENCIAL_BASE:
                raise RuntimeError(
                    f'A grade da mesa não está em {REFERENCIAL_BASE}.')
            if (
                not math.isfinite(table_grid.resolution_m)
                or table_grid.resolution_m <= 0.0
                or len(table_grid.cells) != table_grid.width * table_grid.height
            ):
                raise RuntimeError('A grade da mesa possui geometria inválida.')
        free_cells = sum(
            value == TableSurfaceGrid.FREE for value in table_grid.cells)
        self.no.get_logger().info(
            f"Análise encontrou {len(apriltags)} AprilTag(s) e "
            f"{len(containers)} container(s) em {REFERENCIAL_BASE}; "
            f"{free_cells} célula(s) livres de mesa branca."
        )
        if analisar_mesa_branca:
            return apriltags, containers, table_grid
        return apriltags, containers

    def obter_deteccoes_de_april_tags(
        self, duracao_da_analise: float
    ) -> list[AprilTagStampedDetection]:
        apriltags, _ = self.analisar_cena(
            duracao_da_analise,
            analisar_apriltags=True,
        )
        return apriltags

    def obter_deteccoes_de_containers(
        self, duracao_da_analise: float, altura_mesa_m: float = 0.0
    ) -> list[ContainerStampedDetection]:
        _, containers = self.analisar_cena(
            duracao_da_analise,
            analisar_apriltags=False,
            analisar_containers_hsv=True,
            altura_mesa_m=altura_mesa_m,
        )
        return containers

    def obter_pose_da_april_tag(
        self,
        tag_id: int,
        duracao_da_analise: float,
        *,
        deteccoes_observadas: list[AprilTagStampedDetection] | None = None,
    ) -> tuple[float, float, float, float]:
        """Devolve posição e yaw da tag no referencial da base."""
        if tag_id < 0:
            raise ValueError("O ID da AprilTag não pode ser negativo.")

        deteccoes = self.obter_deteccoes_de_april_tags(duracao_da_analise)
        if deteccoes_observadas is not None:
            deteccoes_observadas.extend(deteccoes)
        return self.pose_da_april_tag(deteccoes, tag_id, duracao_da_analise)

    def pose_da_april_tag(
        self,
        deteccoes: Sequence[AprilTagStampedDetection],
        tag_id: int,
        duracao_da_analise: float,
    ) -> tuple[float, float, float, float]:
        """Extract one tag pose from an already completed scene analysis."""
        if tag_id < 0:
            raise ValueError("O ID da AprilTag não pode ser negativo.")
        deteccao = self._selecionar_april_tag(deteccoes, tag_id)
        if deteccao is None:
            ids_encontrados = sorted({item.id for item in deteccoes})
            raise RuntimeError(
                f"AprilTag {tag_id} não encontrada em {REFERENCIAL_BASE} durante "
                f"{duracao_da_analise:.1f}s. IDs encontrados: {ids_encontrados}. "
                "Confirme a visibilidade da tag e o TF da câmera."
            )

        posicao = deteccao.pose.position
        orientacao = deteccao.pose.orientation
        xyz = (float(posicao.x), float(posicao.y), float(posicao.z))
        yaw_em_graus = self._yaw_em_graus(
            float(orientacao.x),
            float(orientacao.y),
            float(orientacao.z),
            float(orientacao.w),
        )
        self.no.get_logger().info(
            f"AprilTag {tag_id} localizada em {REFERENCIAL_BASE}: "
            f"x={xyz[0]:.4f}, y={xyz[1]:.4f}, z={xyz[2]:.4f} m, "
            f"yaw={yaw_em_graus:.1f}°."
        )
        return (*xyz, yaw_em_graus)

    def obter_xyz_da_april_tag(
        self, tag_id: int, duracao_da_analise: float
    ) -> tuple[float, float, float]:
        """Mantém a interface anterior para consumidores que usam somente XYZ."""
        x, y, z, _ = self.obter_pose_da_april_tag(tag_id, duracao_da_analise)
        return x, y, z

    @staticmethod
    def _yaw_em_graus(x: float, y: float, z: float, w: float) -> float:
        """Extrai o yaw de um quaternion, normalizando pequenas imprecisões."""
        norma = math.sqrt(x * x + y * y + z * z + w * w)
        if norma == 0.0:
            raise ValueError("A orientação da AprilTag possui quaternion nulo.")
        x, y, z, w = x / norma, y / norma, z / norma, w / norma
        seno = 2.0 * (w * z + x * y)
        cosseno = 1.0 - 2.0 * (y * y + z * z)
        return math.degrees(math.atan2(seno, cosseno))

    @staticmethod
    def _selecionar_april_tag(
        deteccoes: Sequence[AprilTagStampedDetection], tag_id: int
    ) -> AprilTagStampedDetection | None:
        return next((item for item in deteccoes if item.id == tag_id), None)

    def mover_para_estado(
        self,
        grupo: str,
        nome_do_estado: str,
        descricao: str,
        tolerancia: float = TOLERANCIA_DAS_JUNTAS_DE_ESTADOS,
        velocidade: float = VELOCIDADE_MAXIMA,
        aceleracao: float = ACELERACAO_MAXIMA,
    ) -> None:
        """Move um grupo para um estado nomeado definido no SRDF."""
        try:
            posicoes_das_juntas = ESTADOS_DOS_GRUPOS[grupo][nome_do_estado]
        except KeyError as erro_do_estado:
            estados_disponiveis = sorted(ESTADOS_DOS_GRUPOS.get(grupo, {}))
            raise ValueError(
                f"Estado '{nome_do_estado}' não encontrado para o grupo '{grupo}'. "
                f"Estados disponíveis: {estados_disponiveis}"
            ) from erro_do_estado

        self.mover_para_posicoes_das_juntas(
            grupo,
            posicoes_das_juntas,
            descricao,
            tolerancia,
            velocidade,
            aceleracao,
        )

    def mover_braco_e_garra_para_estados(
        self, estado_braco: str, estado_garra: str, descricao: str,
    ) -> None:
        """Usa um único goal para não preemptar movimentos no mesmo MoveGroup."""
        try:
            braco = ESTADOS_DOS_GRUPOS[GRUPO_BRACO][estado_braco]
            garra = ESTADOS_DOS_GRUPOS[GRUPO_GARRA][estado_garra]
        except KeyError as erro:
            raise ValueError(
                f'Estados combinados desconhecidos: {estado_braco}/{estado_garra}.'
            ) from erro
        if (self._estado_articular_ja_atingido(
                GRUPO_BRACO, braco, TOLERANCIA_DAS_JUNTAS_DE_ESTADOS)
                and self._estado_articular_ja_atingido(
                    GRUPO_GARRA, garra, TOLERANCIA_DA_JUNTA_DA_GARRA)):
            self.no.get_logger().info(f'{descricao}: estados já atingidos; movimento omitido.')
            return
        restricoes = restricoes_de_posicao_inicial(braco, TOLERANCIA_DAS_JUNTAS_DE_ESTADOS)
        restricoes[0].joint_constraints.extend(
            restricoes_de_posicao_inicial(garra, TOLERANCIA_DA_JUNTA_DA_GARRA)[0].joint_constraints)
        self.no.get_logger().info(descricao)
        self.executar_objetivo(
            GRUPO_BRACO_GARRA, restricoes,
            min(VELOCIDADE_MAXIMA, VELOCIDADE_MAXIMA_DA_GARRA),
            min(ACELERACAO_MAXIMA, ACELERACAO_MAXIMA_DA_GARRA),
            tentativas_de_planejamento=TENTATIVAS_DE_PLANEJAMENTO_ARTICULAR,
            tempo_de_planejamento=TEMPO_DE_PLANEJAMENTO_ARTICULAR,
        )

    def mover_para_posicoes_das_juntas(
        self,
        grupo: str,
        posicoes_das_juntas: PosicoesJuntas,
        descricao: str,
        tolerancia: float = TOLERANCIA_DAS_JUNTAS_DE_ESTADOS,
        velocidade: float = VELOCIDADE_MAXIMA,
        aceleracao: float = ACELERACAO_MAXIMA,
    ) -> None:
        """Planeja e executa um movimento para as posições das juntas dadas."""
        if not posicoes_das_juntas:
            raise ValueError("Informe ao menos uma posição de junta.")

        if self._estado_articular_ja_atingido(
            grupo, posicoes_das_juntas, tolerancia
        ):
            self.no.get_logger().info(
                f"{descricao}: estado já atingido; movimento omitido."
            )
            return

        self.no.get_logger().info(descricao)
        restricoes = restricoes_de_posicao_inicial(posicoes_das_juntas, tolerancia)
        self.executar_objetivo(
            grupo,
            restricoes,
            velocidade,
            aceleracao,
            tentativas_de_planejamento=TENTATIVAS_DE_PLANEJAMENTO_ARTICULAR,
            tempo_de_planejamento=TEMPO_DE_PLANEJAMENTO_ARTICULAR,
        )

    def _estado_articular_ja_atingido(
        self,
        grupo: str,
        posicoes_das_juntas: PosicoesJuntas,
        tolerancia: float,
    ) -> bool:
        """Confirma posição e repouso antes de omitir um movimento repetido."""
        with self._condicao_dos_estados:
            if self.sequencia_dos_estados_das_juntas == 0:
                return False
            posicoes = dict(self.posicoes_juntas_atuais)
            velocidades = dict(self.velocidades_juntas_atuais)
        if any(nome not in posicoes for nome in posicoes_das_juntas):
            return False
        if any(
            abs(posicoes[nome] - alvo) > tolerancia
            for nome, alvo in posicoes_das_juntas.items()
        ):
            return False
        velocidade_maxima = (
            VELOCIDADE_DE_ASSENTAMENTO_DA_GARRA
            if grupo == GRUPO_GARRA
            else VELOCIDADE_DE_ASSENTAMENTO_DO_BRACO
        )
        return all(
            nome in velocidades
            and abs(velocidades[nome]) <= velocidade_maxima
            for nome in posicoes_das_juntas
        )

    def executar_objetivo(
        self,
        grupo: str,
        restricoes: ListaDeRestricoes,
        velocidade: float = VELOCIDADE_MAXIMA,
        aceleracao: float = ACELERACAO_MAXIMA,
        tentativas_de_planejamento: int = TENTATIVAS_DE_PLANEJAMENTO,
        tempo_de_planejamento: float = TEMPO_DE_PLANEJAMENTO,
    ) -> None:
        """Retry a terminal failure within a finite budget; never replay uncertainty."""
        tentativa = 0
        recuperando = False
        try:
            while tentativa < getattr(self, '_max_attempts', 2):
                self._verificar_cancelamento()
                try:
                    self._reconciliar_movimento_pendente()
                    self._executar_objetivo_uma_vez(
                        grupo, restricoes, velocidade, aceleracao,
                        tentativas_de_planejamento, tempo_de_planejamento)
                    return
                except (OperacaoCancelada, MovimentoIncerto):
                    raise
                except TimeoutError as erro:
                    self.cancelar_objetivo_ativo()
                    raise MovimentoIncerto(
                        f"Movimento '{grupo}' sem resultado confirmado no prazo; "
                        'cancelamento solicitado, repetição automática bloqueada.') from erro
                except Exception as erro:
                    if getattr(self, '_envio_movimento_pendente', None) is not None:
                        self.cancelar_objetivo_ativo()
                        raise MovimentoIncerto(
                            'Comunicação perdida com movimento pendente; repetição bloqueada.') from erro
                    # Este código já aciona o reposicionamento da base no pick.
                    if (isinstance(erro, FalhaDoMoveIt)
                            and erro.error_code == 99999 and not recuperando
                            and getattr(self, '_recuperacao_por_reposicionamento', lambda: False)()):
                        raise
                    tentativa += 1
                    if tentativa >= getattr(self, '_max_attempts', 2):
                        raise
                    recuperando = True
                    mensagem = (f"Recuperando movimento '{grupo}', tentativa {tentativa}: "
                                f'{erro}. Repetindo em 1 s; cancelamento disponível.')
                    self.no.get_logger().error(mensagem)
                    self._publicar_recuperacao(mensagem)
                    self._aguardar_retentativa()
        finally:
            if recuperando:
                self._publicar_recuperacao('')

    def _publicar_recuperacao(self, mensagem: str) -> None:
        publisher = getattr(self, '_recovery_publisher', None)
        if publisher is not None:
            publisher.publish(String(data=mensagem))

    def _reconciliar_movimento_pendente(self) -> None:
        """Nunca reenvia após erro de transporte sem encerrar o goal anterior."""
        envio = getattr(self, '_envio_movimento_pendente', None)
        if envio is None:
            return
        handle = self._aguardar_futuro(envio)
        if handle is None:
            raise RuntimeError('Aceitação do movimento anterior ainda não confirmada.')
        if handle is not None and handle.accepted:
            self._definir_objetivo_ativo(handle)
            resultado = self._aguardar_futuro(handle.get_result_async())
            if resultado is None:
                raise RuntimeError('Movimento anterior ainda sem resultado confirmado.')
        self._envio_movimento_pendente = None
        self._definir_objetivo_ativo(None)

    def _aguardar_retentativa(self) -> None:
        prazo = time.monotonic() + 1.0
        while time.monotonic() < prazo:
            self._verificar_cancelamento()
            if self._possui_no:
                rclpy.spin_once(self.no, timeout_sec=0.05)
            else:
                threading.Event().wait(0.05)

    def _executar_objetivo_uma_vez(
        self, grupo, restricoes, velocidade, aceleracao,
        tentativas_de_planejamento, tempo_de_planejamento,
    ) -> None:
        inicio = time.monotonic()
        objetivo = MoveGroup.Goal()
        objetivo.request.group_name = grupo
        objetivo.request.num_planning_attempts = tentativas_de_planejamento
        objetivo.request.allowed_planning_time = tempo_de_planejamento
        objetivo.request.max_velocity_scaling_factor = velocidade
        objetivo.request.max_acceleration_scaling_factor = aceleracao
        objetivo.request.goal_constraints = restricoes
        objetivo.request.start_state.is_diff = True
        objetivo.planning_options.plan_only = False
        objetivo.planning_options.replan = False
        # Aplica o objetivo sobre a Planning Scene monitorada, preservando os
        # objetos do ambiente para a verificação de colisão de toda a trajetória.
        objetivo.planning_options.planning_scene_diff.is_diff = True
        objetivo.planning_options.planning_scene_diff.robot_state.is_diff = True

        self._verificar_cancelamento()
        futuro_do_envio = self.cliente_do_move_group.send_goal_async(objetivo)
        self._envio_movimento_pendente = futuro_do_envio
        manipulador_do_objetivo = self._aguardar_futuro(futuro_do_envio)
        if manipulador_do_objetivo is None or not manipulador_do_objetivo.accepted:
            if manipulador_do_objetivo is not None:
                self._envio_movimento_pendente = None
            raise FalhaDoMoveIt(f"Objetivo rejeitado pelo MoveIt para o grupo '{grupo}'.")

        self._definir_objetivo_ativo(manipulador_do_objetivo)
        futuro_do_resultado = manipulador_do_objetivo.get_result_async()
        resultado_da_acao = self._aguardar_futuro(futuro_do_resultado)
        if resultado_da_acao is not None:
            self._envio_movimento_pendente = None
            self._definir_objetivo_ativo(None)
        codigo_do_erro = (
            getattr(resultado_da_acao.result, "error_code", None)
            if resultado_da_acao
            else None
        )
        valor_bruto = getattr(codigo_do_erro, "val", None)
        valor_do_erro = (
            int(valor_bruto) if valor_bruto is not None else None
        )
        if (
            resultado_da_acao is None
            or resultado_da_acao.status != GoalStatus.STATUS_SUCCEEDED
            or valor_do_erro not in (None, 1)
        ):
            self._verificar_cancelamento()
            texto_do_erro = (
                str(valor_do_erro)
                if valor_do_erro is not None
                else "desconhecido"
            )
            self.no.get_logger().error(
                f"MoveIt não conseguiu executar o grupo '{grupo}'. "
                f"Código de erro: {texto_do_erro}"
            )
            raise FalhaDoMoveIt(
                f"Movimento falhou no MoveIt (código {texto_do_erro}).",
                valor_do_erro,
            )

        resultado = resultado_da_acao.result
        tempo_do_moveit = float(getattr(resultado, "planning_time", 0.0))
        tempo_total = time.monotonic() - inicio
        texto_tempo_de_planejamento = (
            f"{tempo_do_moveit:.3f}s"
            if tempo_do_moveit > 0.0
            else "não informado pelo move_group"
        )
        self.no.get_logger().info(
            f"MoveIt finalizou o grupo '{grupo}': "
            f"planejamento={texto_tempo_de_planejamento}, "
            f"planejamento+execução={tempo_total:.3f}s."
        )
        self._aguardar_assentamento(grupo, resultado.planned_trajectory)
        self.no.get_logger().info(f"Estado físico parado confirmado para '{grupo}'.")

    def _aguardar_assentamento(self, grupo: str, trajetoria_planejada: object) -> None:
        """Confirma por /joint_states que o robô físico parou de se mover."""
        trajetoria = getattr(trajetoria_planejada, "joint_trajectory", None)
        if trajetoria is None or not trajetoria.points:
            self.no.get_logger().info(
                f"Trajetória planejada para '{grupo}' não contém pontos; "
                "não será possível confirmar o assentamento físico."
            )
            return

        ultimo_ponto = trajetoria.points[-1]
        alvos = dict(zip(trajetoria.joint_names, ultimo_ponto.positions))
        if grupo == GRUPO_GARRA:
            tolerancia = TOLERANCIA_DE_ASSENTAMENTO_DA_GARRA
            velocidade_maxima = VELOCIDADE_DE_ASSENTAMENTO_DA_GARRA
        elif grupo == GRUPO_BRACO_GARRA:
            tolerancia = min(TOLERANCIA_DE_ASSENTAMENTO_DO_BRACO,
                             TOLERANCIA_DE_ASSENTAMENTO_DA_GARRA)
            velocidade_maxima = min(VELOCIDADE_DE_ASSENTAMENTO_DO_BRACO,
                                    VELOCIDADE_DE_ASSENTAMENTO_DA_GARRA)
        else:
            tolerancia = TOLERANCIA_DE_ASSENTAMENTO_DO_BRACO
            velocidade_maxima = VELOCIDADE_DE_ASSENTAMENTO_DO_BRACO

        prazo = time.monotonic() + TEMPO_LIMITE_DE_ASSENTAMENTO
        ultima_sequencia = self.sequencia_dos_estados_das_juntas
        amostras_estaveis = 0
        posicoes_anteriores: dict[str, float] | None = None
        maior_variacao = float("inf")
        maior_velocidade = float("inf")
        maior_erro_no_alvo = float("inf")

        while time.monotonic() < prazo:
            self._verificar_cancelamento()
            if self._possui_no:
                rclpy.spin_once(self.no, timeout_sec=0.05)
                posicoes_lidas = dict(self.posicoes_juntas_atuais)
                velocidades_lidas = dict(self.velocidades_juntas_atuais)
            else:
                with self._condicao_dos_estados:
                    if self.sequencia_dos_estados_das_juntas == ultima_sequencia:
                        self._condicao_dos_estados.wait(timeout=0.05)
                    posicoes_lidas = dict(self.posicoes_juntas_atuais)
                    velocidades_lidas = dict(self.velocidades_juntas_atuais)
            if self.sequencia_dos_estados_das_juntas == ultima_sequencia:
                continue
            ultima_sequencia = self.sequencia_dos_estados_das_juntas

            # A junta esquerda da garra é passiva (mimic) e pode não aparecer
            # em /joint_states. Todas as juntas realmente comandadas são
            # obrigatórias para liberar o próximo movimento.
            juntas_exigidas = [
                nome
                for nome in alvos
                if not (grupo in (GRUPO_GARRA, GRUPO_BRACO_GARRA)
                        and nome == "left_clamp")
            ]
            if not juntas_exigidas or any(
                nome not in posicoes_lidas for nome in juntas_exigidas
            ):
                continue

            posicoes_atuais = {
                nome: posicoes_lidas[nome] for nome in juntas_exigidas
            }
            maior_erro_no_alvo = max(
                abs(posicoes_atuais[nome] - alvos[nome]) for nome in juntas_exigidas
            )
            if posicoes_anteriores is None:
                posicoes_anteriores = posicoes_atuais
                continue

            maior_variacao = max(
                abs(posicoes_atuais[nome] - posicoes_anteriores[nome])
                for nome in juntas_exigidas
            )
            posicoes_estaveis = maior_variacao <= tolerancia

            velocidades_disponiveis = all(
                nome in velocidades_lidas for nome in juntas_exigidas
            )
            if velocidades_disponiveis:
                maior_velocidade = max(
                    abs(velocidades_lidas[nome])
                    for nome in juntas_exigidas
                )
                velocidades_baixas = maior_velocidade <= velocidade_maxima
            else:
                # Alguns publicadores não preenchem JointState.velocity. Nesse
                # caso, a variação entre amostras continua sendo a confirmação.
                maior_velocidade = 0.0
                velocidades_baixas = True

            amostras_estaveis = (
                amostras_estaveis + 1
                if posicoes_estaveis and velocidades_baixas
                else 0
            )
            if amostras_estaveis >= AMOSTRAS_ESTAVEIS_NECESSARIAS:
                if maior_erro_no_alvo > tolerancia:
                    self.no.get_logger().warning(
                        f"O grupo '{grupo}' parou com diferença máxima de "
                        f"{maior_erro_no_alvo:.4f} rad em relação à trajetória; "
                        "o controlador MoveIt declarou a execução concluída."
                    )
                return
            posicoes_anteriores = posicoes_atuais

        raise RuntimeError(
            f"O grupo '{grupo}' não confirmou parada em "
            f"{TEMPO_LIMITE_DE_ASSENTAMENTO:.1f}s "
            f"(variação={maior_variacao:.4f} rad, "
            f"velocidade={maior_velocidade:.4f} rad/s, "
            f"erro no alvo={maior_erro_no_alvo:.4f} rad); "
            "o próximo movimento não será enviado."
        )

    def destruir(self) -> None:
        self.cancelar_objetivo_ativo()
        self.parar_monitoramento_dos_estados()
        if self._possui_no:
            self.no.destroy_node()
