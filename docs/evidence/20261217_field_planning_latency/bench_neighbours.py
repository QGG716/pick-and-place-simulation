"""Read saved geometry only. No planner, device, native worker or field writes."""
import argparse
import importlib.util
import json
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.spatial import Delaunay  # warm import for both variants


def read(path):
    return json.loads(path.read_text())


def bounds(world):
    # A conservative broad phase for these field records. Keep the original
    # predicate on all survivors. Unknown shapes must remain in the query.
    lower, upper = [], []
    for obj in world:
        pose = np.asarray(obj.get('pose', np.eye(4)), float)
        rot, centre = pose[:3, :3], pose[:3, 3]
        if 'size' in obj:
            # Original box predicate is abs((x-centre) @ rot) <= half.
            radius = np.abs(np.linalg.inv(rot.T)) @ (np.asarray(obj['size']) / 2)
            lo, hi = centre - radius, centre + radius
        elif obj.get('convex_mesh'):
            vertices = np.asarray(obj['convex_mesh']['vertices']) @ rot.T + centre
            lo, hi = vertices.min(0), vertices.max(0)
        else:
            lo, hi = np.full(3, -np.inf), np.full(3, np.inf)
        lower.append(lo)
        upper.append(hi)
    # Pad only the rough filter, never change the final inside test.
    return np.asarray(lower) - 1e-6, np.asarray(upper) + 1e-6


def indexed(facing, rows, world, box):
    lo, hi = bounds(world)
    results = []
    survivors = 0
    for row in rows:
        policy = row['passive_cup_neighbour']['policy']
        pose = np.asarray(row['tcp_pose'])
        axis = pose[:3, 2] / np.linalg.norm(pose[:3, 2])
        offsets = np.asarray([-policy['toward_tool_m'], policy['into_face_m']])[:, None] * axis
        hits = []
        for cid in row['expected_passively_closed_ids']:
            ring = row['target_lip_rings_tcp'][cid]
            points = ring @ pose[:3, :3].T + pose[:3, 3]
            a, b = points.min(0) + offsets.min(0), points.max(0) + offsets.max(0)
            ids = np.flatnonzero(np.all((hi >= a) & (lo <= b), axis=1))
            nearby = [world[i] for i in ids]
            survivors += sum(obj['id'] != box['id'] for obj in nearby)
            # Delegate the exact 6-depth ring + centre tests to the field code.
            single = dict(row, expected_passively_closed_ids=[cid])
            hits.extend(facing(single, nearby, box, policy)['facing_neighbour'])
        empty = facing(dict(row, expected_passively_closed_ids=[]), [], box, policy)
        results.append(dict(empty, passive_cups=row['expected_passively_closed_ids'],
                            facing_neighbour=hits, count=len(hits)))
    return results, survivors


def run(folder, facing, repeat):
    plan = read(folder / 'complete-plan.json')['plan']
    cycle = plan['binding']['physical_cycle']
    target = cycle['target']['id']
    rings = {cid: np.load(folder / entry['$array']['file'], allow_pickle=False)
             for cid, entry in cycle['candidate']['target_lip_rings_tcp'].items()}
    sub = next(folder.rglob(target + '-' + str(plan['candidate_index']) + '/return_empty-sent-check.json')).parent.parent
    rows = read(sub / (target + '-candidates.json'))
    for row in rows:
        row['target_lip_rings_tcp'] = rings
    paths = [base / name for base in dict.fromkeys([sub, folder])
             for name in ('native-scene-' + target + '.json', 'native-scene.json')]
    fingerprint = read(sub / (target + '-' + str(plan['candidate_index'])) / 'loaded-release-check.json')['request']['scene_fingerprint']
    scene = next(s for s in (read(p) for p in paths if p.exists()) if s['scene_fingerprint'] == fingerprint)
    world = scene['world']
    expected = [row['passive_cup_neighbour'] for row in rows]
    passive = sum(len(row['expected_passively_closed_ids']) for row in rows)
    original, fast = [], []
    for i in range(repeat):
        for variant in (['original', 'indexed'] if i % 2 == 0 else ['indexed', 'original']):
            start = perf_counter()
            if variant == 'original':
                actual = [facing(row, world, cycle['target'], row['passive_cup_neighbour']['policy']) for row in rows]
                original.append(perf_counter() - start)
            else:
                actual, survivors = indexed(facing, rows, world, cycle['target'])
                fast.append(perf_counter() - start)
            if actual != expected:
                raise ValueError((folder.name, variant, [k for k, (x,y) in enumerate(zip(actual, expected)) if x != y]))
    return dict(task=folder.name[:8], candidates=len(rows), passive=passive, world=len(world),
                raw_pairs=passive * (len(world)-1), mesh_pairs=passive*sum('convex_mesh' in o and o['id']!=target for o in world),
                filtered_pairs=survivors, positive_cups=sum(x['count'] for x in expected),
                matches_saved_records=True, original_s=original, indexed_s=fast)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('tree', type=Path)
    parser.add_argument('tasks', nargs='+')
    parser.add_argument('--repeat', type=int, default=1)
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error('repeat must be positive')
    spec = importlib.util.spec_from_file_location('passive_cups', args.tree / 'src/unloading_sim/workbench/single_carton/passive_cups.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    for task in args.tasks:
        (folder,) = (args.tree / 'outputs/single_carton').glob(task+'*')
        print(json.dumps(run(folder, module.facing, args.repeat)), flush=True)
