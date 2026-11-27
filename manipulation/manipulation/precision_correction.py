"""Geometry for a horizontal push on the elevated side of a tilted cube.

The tag is centered on the top face; either sign of its normal is supported.
All positions and rotations use the arm base frame; the table is horizontal.
"""

from dataclasses import dataclass
import math

from .errors import ConfigurationError


@dataclass(frozen=True)
class CorrectionConfig:
    tilt_threshold_deg: float = 3.0
    cube_size_m: float = 0.042
    approach_clearance_m: float = 0.015
    push_distance_m: float = 0.006
    pusher_radius_m: float = 0.005
    tcp_z_offset_m: float = 0.0
    velocity_scale: float = 0.1
    acceleration_scale: float = 0.1

    def __post_init__(self):
        if not all(math.isfinite(value) for value in vars(self).values()):
            raise ConfigurationError('precision_correction contém valor não finito.')
        if not 0.0 <= self.tilt_threshold_deg < 90.0:
            raise ConfigurationError('tilt_threshold_deg deve estar em [0, 90).')
        for name in ('cube_size_m', 'approach_clearance_m', 'push_distance_m'):
            if getattr(self, name) <= 0.0:
                raise ConfigurationError(f'precision_correction.{name} deve ser positivo.')
        if self.pusher_radius_m < 0.0:
            raise ConfigurationError('pusher_radius_m não pode ser negativo.')
        for name in ('velocity_scale', 'acceleration_scale'):
            if not 0.0 < getattr(self, name) <= 1.0:
                raise ConfigurationError(f'precision_correction.{name} deve estar em (0, 1].')


@dataclass(frozen=True)
class CorrectionPlan:
    tilt_deg: float
    direction: tuple[float, float, float]
    # x, y, z, gripper yaw in degrees. Empty when already level.
    poses: tuple[tuple[float, float, float, float], ...] = ()


def plan_correction(pose, config: CorrectionConfig) -> CorrectionPlan:
    """Build approach, push and retreat targets, without Cartesian paths."""
    p, q = pose.position, pose.orientation
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
    if not all(math.isfinite(value) for value in values):
        raise ConfigurationError('Pose de correção contém valor não finito.')
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if norm < 1e-6:
        raise ConfigurationError('Pose de correção possui quaternion nulo.')
    x, y, z, w = (value / norm for value in (q.x, q.y, q.z, q.w))
    # Columns of the rotation matrix: cube axes expressed in arm_base_link.
    axes = (
        (1 - 2*(y*y + z*z), 2*(x*y + w*z), 2*(x*z - w*y)),
        (2*(x*y - w*z), 1 - 2*(x*x + z*z), 2*(y*z + w*x)),
        (2*(x*z + w*y), 2*(y*z - w*x), 1 - 2*(x*x + y*y)),
    )
    nx, ny, nz = axes[2]
    if abs(nz) < 1e-6:
        raise ConfigurationError('A tag superior está vertical; direção de correção indefinida.')
    # A plane has two equivalent normals. Detector frame conventions may put
    # tag +Z into the cube. Use the upward normal for tilt, center and direction.
    if nz < 0.0:
        nx, ny, nz = -nx, -ny, -nz
    horizontal = math.hypot(nx, ny)
    tilt = math.degrees(math.atan2(horizontal, nz))
    if tilt <= config.tilt_threshold_deg or horizontal < 1e-12:
        return CorrectionPlan(tilt, (0.0, 0.0, 0.0))

    # The top plane rises opposite to its horizontal normal. Approach that
    # elevated side and push in the normal's XY direction (towards the low side).
    dx, dy = nx / horizontal, ny / horizontal
    half = config.cube_size_m / 2.0
    cx, cy, cz = p.x - half*nx, p.y - half*ny, p.z - half*nz
    # Intersect a horizontal ray through the cube center with the oriented box.
    # Unlike a bounding circle, this also gives contact for diagonal pushes.
    radius = half / max(abs(axis[0]*dx + axis[1]*dy) for axis in axes)
    contact_distance = radius + config.pusher_radius_m
    start_distance = contact_distance + config.approach_clearance_m
    end_distance = contact_distance - config.push_distance_m
    height = cz + config.tcp_z_offset_m
    yaw = math.degrees(math.atan2(axes[0][1], axes[0][0]))
    # Same equivalent top-down gripper yaw convention as tabletop picking.
    yaw = math.fmod(yaw, 90.0)
    if yaw > 45.0:
        yaw -= 90.0
    elif yaw < -45.0:
        yaw += 90.0
    approach = (cx - dx*start_distance, cy - dy*start_distance, height, yaw)
    push = (cx - dx*end_distance, cy - dy*end_distance, height, yaw)
    return CorrectionPlan(tilt, (dx, dy, 0.0), (approach, push, approach))
