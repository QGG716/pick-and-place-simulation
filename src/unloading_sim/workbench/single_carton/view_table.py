"""Observation view table (task 2026-12-03 step 6f, user decisions B4/B7/B8).

The user supplies the table later ("换视角用离线验证过的观测位表，我稍后提供"). Until
then the job has one view: the operator's manual start (view switching off).
This module only defines the format, validates a table and checks that its
left/right labels agree with "facing the stack" (B8). Nothing here moves the
robot; a view enters a job only after offline validation passes.

Format (JSON):
    {"schema": "eco65_view_table_v1", "basis": "...",
     "views": [{"name": "中", "label": "MIDDLE", "q_deg": [6 joint angles], "source": "...", "basis": "..."}, ...]}
Labels: MIDDLE (中), LEFT (左), RIGHT (右), one MIDDLE at least.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

SCHEMA = 'eco65_view_table_v1'
LABELS = {'MIDDLE': '中', 'LEFT': '左', 'RIGHT': '右'}


def load(path_or_value, joint_bounds_rad):
    """The validated table (dict) or ValueError listing every problem.

    ``joint_bounds_rad``: [(lower, upper)] * 6, the official joint bounds.
    """
    value = json.loads(Path(path_or_value).read_text()) if not isinstance(path_or_value, dict) else path_or_value
    errors = []
    if value.get('schema') != SCHEMA:
        errors.append('VIEW_TABLE_SCHEMA: ' + SCHEMA)
    if not str(value.get('basis', '')).strip():
        errors.append('VIEW_TABLE_BASIS_REQUIRED')
    views = value.get('views')
    if not isinstance(views, list) or not views:
        errors.append('VIEW_TABLE_NO_VIEWS')
        views = []
    names = set()
    for k, v in enumerate(views):
        tag = f'views[{k}]'
        if not isinstance(v, dict):
            errors.append(tag + ': not an object'); continue
        name = str(v.get('name', '')).strip()
        if not name or name in names:
            errors.append(tag + ': name missing or duplicated')
        names.add(name)
        if v.get('label') not in LABELS:
            errors.append(tag + ': label MIDDLE|LEFT|RIGHT')
        q = v.get('q_deg')
        if not isinstance(q, list) or len(q) != 6 or not all(type(x) in (int, float) and math.isfinite(x) for x in q):
            errors.append(tag + ': q_deg six finite numbers'); continue
        for j, (x, (lo, hi)) in enumerate(zip(np.deg2rad(q), joint_bounds_rad)):
            if not lo <= x <= hi:
                errors.append(f'{tag}: J{j + 1} {q[j]:.3f} deg outside the official bounds [{math.degrees(lo):.2f}, {math.degrees(hi):.2f}]')
        for key in ('source', 'basis'):
            if not str(v.get(key, '')).strip():
                errors.append(f'{tag}: {key} required')
    if views and not any(isinstance(v, dict) and v.get('label') == 'MIDDLE' for v in views):
        errors.append('VIEW_TABLE_MIDDLE_VIEW_REQUIRED')
    if errors:
        raise ValueError('VIEW_TABLE_INVALID:\n' + '\n'.join(errors))
    return dict(value, views=[dict(v, q_rad=list(map(float, np.deg2rad(v['q_deg'])))) for v in views])


def camera_heading(T_world_camera):
    """Horizontal unit direction of the optical axis (+Z of the camera) in the base frame."""
    z = np.asarray(T_world_camera, float)[:3, 2]
    h = np.array([z[0], z[1]])
    n = np.linalg.norm(h)
    if n < 1e-9:
        raise ValueError('CAMERA_LOOKS_STRAIGHT_DOWN_NO_HEADING')
    return h / n


def left_right_check(table, camera_at, facing_base_xy):
    """B8: the label of every view must agree with "the left hand facing the stack".

    ``camera_at(q_rad)`` -> T_world_camera; ``facing_base_xy`` = unit direction base -> stack.
    The lateral heading of a view = its optical heading dotted with the left axis (z x facing).
    LEFT views must look further left than every MIDDLE view, RIGHT views further right.
    Returns the per-view evidence; raises VIEW_TABLE_LEFT_RIGHT_MISMATCH (stop and ask the user).
    """
    facing = np.asarray(facing_base_xy, float); facing = facing / np.linalg.norm(facing)
    left = np.array([-facing[1], facing[0]])
    rows = []
    for v in table['views']:
        heading = camera_heading(camera_at(np.asarray(v['q_rad'], float)))
        rows.append(dict(name=v['name'], label=v['label'], heading_base_xy=heading.round(6).tolist(),
                         lateral=float(np.dot(heading, left)), toward_stack=float(np.dot(heading, facing))))
    middle = [r['lateral'] for r in rows if r['label'] == 'MIDDLE']
    lo, hi = min(middle), max(middle)
    bad = [r for r in rows if (r['label'] == 'LEFT' and not r['lateral'] > hi) or (r['label'] == 'RIGHT' and not r['lateral'] < lo)
           or r['toward_stack'] <= 0]
    evidence = dict(left_axis_base_xy=left.round(6).tolist(), facing_base_xy=facing.round(6).tolist(), views=rows,
                    rule='LEFT lateral > every MIDDLE > RIGHT lateral; optical heading toward the stack')
    if bad:
        raise ValueError('VIEW_TABLE_LEFT_RIGHT_MISMATCH: ' + json.dumps([dict(name=r['name'], label=r['label'], lateral=round(r['lateral'], 4),
                                                                                toward_stack=round(r['toward_stack'], 4)) for r in bad],
                                                                               ensure_ascii=False))
    return evidence
