#!/usr/bin/env python3
"""B7 (offline diagnostic, enters no configuration): which screened candidates are PROVABLY out of reach, by a bound that
needs no IK and holds for every joint value.

Bound (triangle inequality along the kinematic chain of the official ECO65-B URDF): the joint_2 origin lies on the circle
of radius |joint_2 xy| = 0.086 m about the base Z axis at height 0.1625 m, whatever q1 is; from it to the link_6 origin the
chain is the rigid offsets joint_3..joint_6 (0.26, 0.2471, 0.11, 0.0795 m), so |p_link6 - p_joint2| <= L = their sum,
whatever q2..q6 are. A target TCP pose whose link_6 origin (TCP pose x inverse tool transform, the planner's own
installation) lies farther than L from every point of that circle has no IK solution at all, inside or outside the joint
limits; collision only removes more. The converse is not claimed: a pose within the bound may still have no solution.
Joint limits are ignored (they only shrink the reachable set), so the bound stays conservative.

For each candidate of screen_conclusions.py (precontact pose for the approach, TCP pose for contact) it reports the margin
d - L; IK_NOT_FOUND candidates with margin > 0 are the ones a conservative offline map may reject without searching; any
candidate with an IK solution must have margin <= 0 (checked: a violation means the bound or the transform is wrong).

    PYTHONPATH=src python reach_bound.py B7_JSON CONFIG [--json OUT]
"""
import argparse
import ast
import collections
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from unloading_sim.workbench.coordinates import Installation
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.ui import URDF

ROOT = Path('/home/jd/eco65-measure/20261218-plan-overhead')


def chain():
    joints = {j.get('name'): np.array([float(v) for v in j.find('origin').get('xyz').split()]) for j in ET.parse(URDF).getroot().findall('joint')}
    j1, j2 = joints['joint_1'], joints['joint_2']
    assert np.allclose(j1[:2], 0.)          # joint_1 axis is the base Z axis (URDF: origin on it, axis 0 0 1, rpy 0)
    radius, height = float(np.hypot(*j2[:2])), float(j1[2] + j2[2])
    length = float(sum(np.linalg.norm(joints[f'joint_{k}']) for k in range(3, 7)))
    return radius, height, length


def as_matrix(value):
    return np.asarray(ast.literal_eval(value) if isinstance(value, str) else value, float).reshape(4, 4)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('b7_json', type=Path)
    ap.add_argument('config')
    ap.add_argument('--json', type=Path)
    a = ap.parse_args()
    radius, height, length = chain()
    tool_inv = np.linalg.inv(np.asarray(Installation.load(load(a.config)['execution']['installation']).tool.matrix, float))
    rows = json.loads(a.b7_json.read_text())['rows']; cache = {}; out = []
    for r in rows:
        if r['candidate'] is None:
            continue
        carton = ROOT / r['label'] / r['frame'] / r['carton']; box = r['folder'].rsplit('-', 1)[0]
        key = (carton, box)
        if key not in cache:
            f = carton / f'{box}-candidates.json'
            cache[key] = {c['index']: c for c in json.loads(f.read_text())} if f.exists() else {}
        c = cache[key].get(r['candidate'])
        if c is None:
            continue
        margins = {}
        for name in ('precontact_pose', 'tcp_pose'):
            p = (as_matrix(c[name]) @ tool_inv)[:3, 3]
            d = float(np.hypot(np.hypot(p[0], p[1]) - radius, p[2] - height))
            margins[name] = d - length
        out.append(dict(r, margin_precontact_m=margins['precontact_pose'], margin_contact_m=margins['tcp_pose']))
    print(f'bound: joint_2 circle r={radius:.4f} m at z={height:.4f} m, chain to link_6 L={length:.4f} m')
    by = collections.defaultdict(list)
    for r in out:
        by[r['kind']].append(r)
    for kind, rs in sorted(by.items()):
        provable = [r for r in rs if r['margin_precontact_m'] > 0. or r['margin_contact_m'] > 0.]
        m = np.array([max(r['margin_precontact_m'], r['margin_contact_m']) for r in rs])
        print(f"{kind:12s} n={len(rs):4d} provably out of reach {len(provable):4d}  screen_s of those "
              f"{sum(r['screen_s'] or 0. for r in provable):7.1f}  margin max {m.max():+.3f} m  median {np.median(m):+.3f} m")
    bad = [r for r in out if r['kind'] in ('CLEAR', 'PATH', 'WORLD', 'SELF') and max(r['margin_precontact_m'], r['margin_contact_m']) > 0.]
    print('candidates with an IK solution beyond the bound (must be 0):', len(bad))
    if a.json:
        a.json.write_text(json.dumps(dict(schema='eco65_plan_overhead_b7_reach_bound_v1', radius_m=radius, height_m=height,
                                          chain_m=length, violations=len(bad), rows=out), indent=1))


if __name__ == '__main__':
    main()
