"""Joint velocity / acceleration limits as a fraction of the controller's rated values.

User decision 2026-12-11 "把机械臂运行速度提到正常速度的0.5" (field tree 20261210-0ad9b02; the planning and
send limits were the November commissioning envelope 0.10 rad/s and 0.20 rad/s^2 on every joint, about 3 % of
the rated speed). ``motion_limits {mode: CONTROLLER_RATED_FRACTION, fraction, rated_velocity_deg_s,
rated_acceleration_deg_s2, rated_basis, basis}`` (absent = unchanged): every joint's planning and send limit is
``fraction`` times the rated value the controller reports (rm_get_joint_max_speed / rm_get_joint_max_acc, joint_1
.. joint_6 order). The execution still refuses a package whose limits exceed the controller's reported values
(transport.check_limits). The Pilz LIN Cartesian limits (tcp 0.10 m/s, 0.20 m/s^2, 0.30 rad/s) are not changed:
the controller reports no Cartesian rating. ``fraction`` is capped at 0.5 (the user's figure); more needs a new
decision.
"""
from __future__ import annotations

import numpy as np

MODES = ('CONTROLLER_RATED_FRACTION',)
MAX_FRACTION = 0.5
MESSAGE = ('MOTION_LIMITS_INVALID: motion_limits={mode: CONTROLLER_RATED_FRACTION, fraction 0-0.5, rated_velocity_deg_s [6], '
           'rated_acceleration_deg_s2 [6], rated_basis, basis}')


def _six(values, high):
    if not isinstance(values, (list, tuple)) or len(values) != 6 or any(type(x) not in (int, float) for x in values):
        raise ValueError(MESSAGE)
    a = np.asarray(values, float)
    if not np.isfinite(a).all() or np.any(a <= 0) or np.any(a > high):
        raise ValueError(MESSAGE)
    return [float(x) for x in a]


def settings(value):
    """Validated ``motion_limits`` -> dict or None (absent: the commissioning envelope, unchanged)."""
    if value is None:
        return None
    keys = {'mode', 'fraction', 'rated_velocity_deg_s', 'rated_acceleration_deg_s2', 'rated_basis', 'basis'}
    if not isinstance(value, dict) or value.get('mode') not in MODES or set(value) - keys:
        raise ValueError(MESSAGE)
    fraction = value.get('fraction')
    if type(fraction) not in (int, float) or not 0 < fraction <= MAX_FRACTION:
        raise ValueError(MESSAGE)
    if not str(value.get('basis', '')).strip() or not str(value.get('rated_basis', '')).strip():
        raise ValueError(MESSAGE)
    return dict(mode=value['mode'], fraction=float(fraction),
                rated_velocity_deg_s=_six(value.get('rated_velocity_deg_s'), 720.),
                rated_acceleration_deg_s2=_six(value.get('rated_acceleration_deg_s2'), 5000.),
                rated_basis=str(value['rated_basis']), basis=str(value['basis']))


def joint_limits_rad(policy):
    """(velocity rad/s, acceleration rad/s^2) per joint, joint_1 .. joint_6."""
    f = policy['fraction']
    return (tuple(float(np.deg2rad(f * v)) for v in policy['rated_velocity_deg_s']),
            tuple(float(np.deg2rad(f * a)) for a in policy['rated_acceleration_deg_s2']))


def apply(limits, parameters, joint_names, policy, official=None):
    """New Limits with ``policy``'s joint limits (bounds kept); the native planning parameters updated in place.
    ``official`` (the snapshot's official_limits) refuses a velocity above the official URDF velocity."""
    from ..controlled.trajectory import Limits
    velocity, acceleration = joint_limits_rad(policy)
    out = Limits(limits.lower, limits.upper, velocity, acceleration)
    out.arrays()
    if len(joint_names) != 6:
        raise ValueError(MESSAGE)
    if official is not None and any(v > float(official[n]['velocity']) + 1e-12 for n, v in zip(joint_names, velocity)):
        raise ValueError('MOTION_LIMITS_EXCEED_OFFICIAL_URDF_VELOCITY')
    for n, v, a in zip(joint_names, velocity, acceleration):
        parameters[f'robot_description_planning.joint_limits.{n}.max_velocity'] = v
        parameters[f'robot_description_planning.joint_limits.{n}.max_acceleration'] = a
    return out
