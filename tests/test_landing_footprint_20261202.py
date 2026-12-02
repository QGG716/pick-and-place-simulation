"""Task P2-10 (2026-12-02): the released carton lands on the highest surface
under its whole bottom footprint, not only under 5 vertical lines."""
import numpy as np

from unloading_sim.workbench.single_carton.cycle_structure import landing_pose


def box(i, centre, size, yaw=0.):
    T = np.eye(4); c, s = np.cos(yaw), np.sin(yaw)
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]; T[:3, 3] = centre
    return dict(id=i, size=list(size), pose=T.tolist())


RELEASE = np.eye(4); RELEASE[:3, 3] = [0., 0., .55]
SIZE = [.20, .15, .10]                                  # bottom at z 0.50
FLOOR = box('floor', [0, 0, -.05], [2, 2, .1])          # top at z 0


def test_narrow_pillar_between_the_old_samples_is_found():
    pillar = box('pillar', [.05, .03, .15], [.008, .008, .30])   # top 0.30, between corner and centre lines
    old_feet = [(-.1, -.075), (.1, -.075), (-.1, .075), (.1, .075), (0., 0.)]
    assert all(not (abs(x - .05) <= .004 and abs(y - .03) <= .004) for x, y in old_feet)
    pose, evidence = landing_pose(RELEASE, SIZE, [FLOOR, pillar])
    assert evidence['support_id'] == 'pillar' and abs(evidence['landing_top_z_m'] - .30) < 1e-9
    assert abs(pose[2, 3] - (.30 + .05)) < 1e-9


def test_rotated_narrow_wall_under_an_edge():
    wall = box('wall', [.099, 0., .1], [.004, .5, .2], yaw=.3)    # thin, rotated, under the +x edge
    pose, evidence = landing_pose(RELEASE, SIZE, [FLOOR, wall])
    assert evidence['support_id'] == 'wall' and evidence['landing_top_z_m'] > .19


def test_never_lower_than_the_five_lines_and_unchanged_without_hidden_objects():
    block = box('block', [.1, .075, .1], [.1, .1, .2])            # under a corner: the old result
    pose, evidence = landing_pose(RELEASE, SIZE, [FLOOR, block])
    assert evidence['support_id'] == 'block' and abs(evidence['landing_top_z_m'] - .2) < 1e-9
    pose, evidence = landing_pose(RELEASE, SIZE, [FLOOR])
    assert evidence['support_id'] == 'floor' and abs(evidence['landing_top_z_m']) < 1e-9


def test_objects_above_the_bottom_are_not_supports():
    beside = box('beside', [.3, 0., .4], [.1, .1, .8])             # outside the footprint, taller
    pose, evidence = landing_pose(RELEASE, SIZE, [FLOOR, beside])
    assert evidence['support_id'] == 'floor'
