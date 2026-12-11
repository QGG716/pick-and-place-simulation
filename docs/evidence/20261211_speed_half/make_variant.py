#!/usr/bin/env python3
"""single_carton.field_obsR_20261211_speed_half.json = grip_retry + half the rated joint speed (user 2026-12-11 "四是把机械臂
运行速度提到正常速度的0.5"; tracking monitor: "0.5 + 允许滞后"). Changes, nothing else (checked):
- motion_limits CONTROLLER_RATED_FRACTION 0.5 of the controller's rated 180/180/225/225/225/225 deg/s, 600 deg/s^2;
- tracking_lag_allowance ALONG_PATH_WITHIN_LAG 0.15 s;
- prepare_implementation PYTHON (the C++ prepare still guards each 5 ms step at 0.002 rad = 0.4 rad/s).
Needs install/moveit-dev21 like grip_retry. Usage: make_variant.py <grip_retry variant> <output>
"""
import json
import sys

src, dst = sys.argv[1:3]
c = json.load(open(src, encoding='utf-8'))
old = json.loads(json.dumps(c))
assert 'variant_basis_20261211_grip_retry' in c and 'motion_limits' not in c and 'tracking_lag_allowance' not in c
assert c['prepare_implementation'] == 'NATIVE_LIBRARY' and not c.get('analytic_send_slowdown')
c['motion_limits'] = dict(
    mode='CONTROLLER_RATED_FRACTION', fraction=0.5, rated_velocity_deg_s=[180, 180, 225, 225, 225, 225],
    rated_acceleration_deg_s2=[600, 600, 600, 600, 600, 600],
    rated_basis=('the controller\'s own report at connection (rm_get_joint_max_speed [180, 180, 225, 225, 225, 225] deg/s, '
                 'rm_get_joint_max_acc [600] x 6 deg/s^2; field tasks of 2026-12-11, tree 20261210-0ad9b02); official URDF '
                 'velocity 3.14 rad/s per joint'),
    basis=('User decision 2026-12-11 "把机械臂运行速度提到正常速度的0.5": planning and send joint limits 0.5 x the rated values '
           '(90/90/112.5/112.5/112.5/112.5 deg/s, 300 deg/s^2), were 0.10 rad/s and 0.20 rad/s^2 (the commissioning envelope, '
           'about 3 % of rated). Pilz LIN Cartesian limits (0.10 m/s, 0.20 m/s^2, 0.30 rad/s) unchanged: the controller '
           'reports no Cartesian rating'))
c['tracking_lag_allowance'] = dict(
    mode='ALONG_PATH_WITHIN_LAG', max_lag_s=0.15,
    basis=('User decision 2026-12-11 "0.5 + 允许滞后" (asked: at half the rated speed the measured feedback lag of the field '
           'tasks of 2026-12-11 - median 17-32 ms, p95 up to 72 ms, max 125 ms - gives 4-8 deg of plain tracking error '
           'against the 3 deg / 0.10 s stop): the tracking error is the smallest deviation from the commands sent within '
           '0.15 s before the feedback receipt; a deviation from the path still stops at 3 deg sustained 0.10 s. 0.15 s is '
           'the implementer\'s value'))
c['prepare_implementation'] = 'PYTHON'
c['prepare_implementation_basis_20261211'] = ('motion_limits above 0.4 rad/s: the C++ native_prepare.h (libm710_prepare) still '
                                              'refuses a 5 ms command step above 0.002 rad; the Python prepare scales that '
                                              'guard with the velocity limit (unchanged at 0.10 rad/s). Back to NATIVE_LIBRARY '
                                              'after a native build with the same rule')
c['variant_basis_20261211_speed_half'] = ('single_carton.field_obsR_20261211_grip_retry.json + motion_limits 0.5 rated + '
                                          'tracking_lag_allowance 0.15 s + prepare_implementation PYTHON (user 2026-12-11); '
                                          'native install/moveit-dev21')
changed = sorted(k for k in set(c) | set(old) if c.get(k) != old.get(k))
assert changed == ['motion_limits', 'prepare_implementation', 'prepare_implementation_basis_20261211', 'tracking_lag_allowance',
                   'variant_basis_20261211_speed_half'], changed
with open(dst, 'w', encoding='utf-8') as f:
    json.dump(c, f, ensure_ascii=False, indent=2); f.write('\n')
print('changed keys:', changed)
