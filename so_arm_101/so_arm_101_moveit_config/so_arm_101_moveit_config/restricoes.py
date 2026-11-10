"""Criação das poses e restrições usadas pelo MoveIt."""

from __future__ import annotations

import math

from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    OrientationConstraint,
    PositionConstraint,
)
from shape_msgs.msg import SolidPrimitive

from .configuracao import (
    LINK_FIM_DA_GARRA,
    LINK_TCP_PROXIMO,
    REFERENCIAL_BASE,
    PosicoesJuntas,
    TOLERANCIA_DAS_JUNTAS_DE_ESTADOS,
    TOLERANCIA_DE_ANGULO,
    TOLERANCIA_DE_INCLINACAO,
    TOLERANCIA_DE_INCLINACAO_DA_PRE_PEGADA,
    TOLERANCIA_DE_POSICAO,
)


ListaDeRestricoes = list[Constraints]


def normalizar_angulo_de_pegada(angulo_em_graus: float) -> float:
    """Escolhe a orientação equivalente que exige no máximo 45 graus.

    Um cubo pode ser segurado por qualquer um dos seus dois pares de faces
    laterais. Como a garra é paralela, girá-la 90 graus produz uma pegada
    equivalente.
    """
    angulo_equivalente = math.fmod(angulo_em_graus, 90.0)
    if angulo_equivalente > 45.0:
        angulo_equivalente -= 90.0
    elif angulo_equivalente < -45.0:
        angulo_equivalente += 90.0
    return angulo_equivalente


def criar_pose(x: float, y: float, z: float, angulo_em_graus: float) -> PoseStamped:
    """Cria uma pose com a garra apontada para baixo."""
    metade_do_angulo = math.radians(angulo_em_graus) / 2.0
    metade_da_raiz = math.sqrt(0.5)

    pose = PoseStamped()
    pose.header.frame_id = REFERENCIAL_BASE
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = z
    pose.pose.orientation.x = metade_da_raiz * math.cos(metade_do_angulo)
    pose.pose.orientation.y = metade_da_raiz * math.sin(metade_do_angulo)
    pose.pose.orientation.z = metade_da_raiz * math.sin(metade_do_angulo)
    pose.pose.orientation.w = metade_da_raiz * math.cos(metade_do_angulo)
    return pose


def _criar_restricao_de_posicao(
    posicao: PoseStamped,
    link_name: str = LINK_FIM_DA_GARRA,
) -> PositionConstraint:
    restricao = PositionConstraint()
    restricao.header = posicao.header
    restricao.link_name = link_name

    primitiva = SolidPrimitive()
    primitiva.type = SolidPrimitive.SPHERE
    primitiva.dimensions = [TOLERANCIA_DE_POSICAO]
    restricao.constraint_region.primitives.append(primitiva)
    restricao.constraint_region.primitive_poses.append(posicao.pose)
    restricao.weight = 1.0
    return restricao


def _criar_restricao_de_orientacao(
    posicao: PoseStamped,
    tolerancia_de_inclinacao: float = TOLERANCIA_DE_INCLINACAO,
) -> OrientationConstraint:
    restricao = OrientationConstraint()
    restricao.header = posicao.header
    restricao.link_name = LINK_FIM_DA_GARRA
    restricao.orientation = posicao.pose.orientation
    restricao.absolute_x_axis_tolerance = tolerancia_de_inclinacao
    restricao.absolute_y_axis_tolerance = TOLERANCIA_DE_ANGULO
    restricao.absolute_z_axis_tolerance = tolerancia_de_inclinacao
    restricao.weight = 1.0
    return restricao


def restricoes_de_deposito_em_container(
    posicao: PoseStamped,
    link3_to_link4_max_deg: float = -10.0,
) -> ListaDeRestricoes:
    """Restringe o TCP e as juntas necessárias ao depósito em contêiner."""
    restricoes = Constraints()
    restricoes.position_constraints.append(
        _criar_restricao_de_posicao(posicao, LINK_TCP_PROXIMO)
    )
    punho = JointConstraint()
    punho.joint_name = 'link4_to_link5'
    punho.position = math.pi / 2.0
    punho.tolerance_above = math.radians(5.0)
    punho.tolerance_below = math.radians(5.0)
    punho.weight = 1.0
    restricoes.joint_constraints.append(punho)

    limite_link4 = math.radians(link3_to_link4_max_deg)
    link4 = JointConstraint()
    link4.joint_name = 'link3_to_link4'
    link4.position = limite_link4
    link4.tolerance_above = 0.0
    # Expressa o intervalo [-pi, limite] como uma restrição do MoveIt. Os
    # limites mais estreitos do URDF continuam sendo aplicados normalmente.
    link4.tolerance_below = limite_link4 + math.pi
    link4.weight = 1.0
    restricoes.joint_constraints.append(link4)
    return [restricoes]


def restricoes_de_deposito_acima(posicao: PoseStamped) -> ListaDeRestricoes:
    """Restringe a posição e duas juntas durante a aproximação superior."""
    restricoes = Constraints()
    restricoes.position_constraints.append(_criar_restricao_de_posicao(posicao))

    for nome_da_junta, valor in (
        ("link3_to_link4", -0.4),
        ("link4_to_link5", 0.0),
    ):
        restricao_de_junta = JointConstraint()
        restricao_de_junta.joint_name = nome_da_junta
        restricao_de_junta.position = valor
        restricao_de_junta.tolerance_above = 0.2
        restricao_de_junta.tolerance_below = 0.2
        restricao_de_junta.weight = 1.0
        restricoes.joint_constraints.append(restricao_de_junta)

    return [restricoes]


def restricoes_de_pre_pegada(
    posicao: PoseStamped,
    *,
    tolerancia_de_inclinacao: float = TOLERANCIA_DE_INCLINACAO_DA_PRE_PEGADA,
) -> ListaDeRestricoes:
    """Permite inclinar a garra na aproximação para ampliar as soluções de IK."""
    restricoes = Constraints()
    restricoes.position_constraints.append(_criar_restricao_de_posicao(posicao))
    restricoes.orientation_constraints.append(
        _criar_restricao_de_orientacao(
            posicao,
            tolerancia_de_inclinacao,
        )
    )
    return [restricoes]


def restricoes_de_pegada(
    posicao: PoseStamped,
    *,
    tolerancia_de_inclinacao: float = TOLERANCIA_DE_INCLINACAO,
) -> ListaDeRestricoes:
    """Mantém a orientação mais precisa durante o contato com o objeto."""
    restricoes = Constraints()
    restricoes.position_constraints.append(_criar_restricao_de_posicao(posicao))
    restricoes.orientation_constraints.append(
        _criar_restricao_de_orientacao(
            posicao, tolerancia_de_inclinacao=tolerancia_de_inclinacao,
        )
    )
    return [restricoes]


def restricoes_de_pegada_frontal(
    posicao: PoseStamped,
    link3_to_link4_deg: float = 90.0,
    joint_tolerance_deg: float = 5.0,
    link4_to_link5_deg: float = 0.0,
) -> ListaDeRestricoes:
    """Restringe a posição do TCP, pitch e roll do punho apenas no alvo."""
    restricoes = Constraints()
    restricoes.position_constraints.append(_criar_restricao_de_posicao(posicao))
    tolerancia = math.radians(joint_tolerance_deg)
    for nome, angulo in (
        ('link3_to_link4', link3_to_link4_deg),
        ('link4_to_link5', link4_to_link5_deg),
    ):
        junta = JointConstraint()
        junta.joint_name = nome
        junta.position = math.radians(angulo)
        junta.tolerance_above = tolerancia
        junta.tolerance_below = tolerancia
        junta.weight = 1.0
        restricoes.joint_constraints.append(junta)
    return [restricoes]


def restricoes_de_posicao_inicial(
    posicoes_das_juntas: PosicoesJuntas,
    tolerancia: float = TOLERANCIA_DAS_JUNTAS_DE_ESTADOS,
) -> ListaDeRestricoes:
    """Cria restrições articulares para um conjunto de juntas."""
    restricoes = Constraints()
    for nome_da_junta, posicao in posicoes_das_juntas.items():
        restricao_de_junta = JointConstraint()
        restricao_de_junta.joint_name = nome_da_junta
        restricao_de_junta.position = posicao
        restricao_de_junta.tolerance_above = tolerancia
        restricao_de_junta.tolerance_below = tolerancia
        restricao_de_junta.weight = 1.0
        restricoes.joint_constraints.append(restricao_de_junta)
    return [restricoes]
