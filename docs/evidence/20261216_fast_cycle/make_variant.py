"""Field variants of 2026-12-16: no wait for the suction pressure, earlier plans reused, rounded top edge found.

From a field tree's D435i variant SOURCE (default: the worktree's single_carton.field_obsR_20261215_eight_far.json of
tree 20261215-90b7300) writes, into OUTPUT_DIR, single_carton.field_obsR_20261216_fast_cycle.json (D435i) and its Gemini
335L twin <stem>_gemini335l.json (docs/evidence/20261214_gemini335l_single/make_variants.py: camera, extrinsics and the
camera body only). Every other setting of SOURCE is unchanged.
Usage: python make_variant.py [SOURCE [OUTPUT_DIR]]
"""
import importlib.util
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
W = ROOT / 'outputs/workbench'
BASE = W / 'single_carton.field_obsR_20261215_eight_far.json'
NAME = 'single_carton.field_obsR_20261216_fast_cycle.json'
USER = ('User decision 2026-12-16 (on the analysis of field job 252594fe, tree 20261215-90b7300, 5 cartons, vacuum pump off)')


def fast(c):
    c = json.loads(json.dumps(c))
    c['cross_cycle_inheritance'] = dict(
        mode='IK_SEEDS_AND_FAMILY_FIRST', match='GRIP_POSE', release_point='INHERITED_FIRST',
        basis=f'{USER} item 1 "一是"跨轮继承"要生效": the earlier records are matched by the grip pose (the batch starts of one '
              'job differ, so the start-joint match never found one) and the earlier release point is screened first; seeds and '
              'order only, every check runs on the current task. Match distances are the implementer\'s defaults.')
    c['release_side_cache'] = dict(
        mode='ONCE_PER_JOB',
        basis=f'{USER} item 2 "二是释放侧和当前画面无关的计算（释放区逆解、回程线）每次作业只算一次": release IK per region point (J6 '
              'turned for the carton, every solution FK-checked) and the empty-return lines that passed; the planned return and '
              'its full audit still run for every carton.')
    c['vacuum']['pressure_record_only'] = dict(
        mode='RECORD_ONLY_SHORT_DWELL', grip_dwell_s=0.7, release_dwell_s=0.6,
        basis=f'{USER} item 3 "三是现场树要把“每箱等压力的 6–7 s”给省掉，确认成功、判压力和判释放都要做得很快，不用担心箱子没吸住、没释放'
              '的问题" and item 5 "五是本轮吸附的任何问题，都不能影响下一轮的计划": the valve is switched as before, the pressure is '
              'recorded and never judged. 0.7 / 0.6 s are the implementer\'s values (board heartbeat 1 Hz: no reading inside them is '
              'guaranteed).')
    c['geometry']['adjacent_face_edge_policy'] = dict(
        mode='ROUNDED_EDGE_WIDER_BAND', band_m=0.008, min_plane_pixels=900,
        basis=f'{USER} item 4 "四是第三层右箱用顶吸，你去解决"相邻面公共棱"的问题": the depth image rounds the edge between top and front '
              '(nearest samples 2-6 mm away from it in frame d6f64edc), so it is looked for within 8 mm when 4 mm finds too short a '
              'run; values from 245 saved frames (docs/evidence/20261216_fast_cycle).')
    c['candidate_generation_implementation'] = dict(
        mode='PYTHON_BATCHED', kd_workers=4,
        basis=f'{USER} "以提升真机实时规划的效率": nearest-neighbour queries of the contact placements on 4 threads, identical candidates.')
    # The swept volume of every in-batch plan (batch_recheck_sweep, ~3-4 s in the planning process) is read only by the
    # between-carton recheck, which the user took out on 2026-12-14 (between_carton_recheck OFF_START_FROM_LIVE_JOINTS).
    assert c['continuous_job']['batch']['between_carton_recheck']['mode'] == 'OFF_START_FROM_LIVE_JOINTS'
    c.pop('batch_recheck_sweep', None)
    return c


def build(source=BASE, out=W):
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    spec = importlib.util.spec_from_file_location('gemini_variants', ROOT / 'docs/evidence/20261214_gemini335l_single/make_variants.py')
    gemini = importlib.util.module_from_spec(spec); spec.loader.exec_module(gemini)
    c = fast(json.loads(Path(source).read_text(encoding='utf-8')))
    c['field_variant_basis'] = (f'{USER}: {Path(source).name} + cross_cycle_inheritance (grip pose, earlier release point first), '
                                'release_side_cache, vacuum.pressure_record_only, geometry.adjacent_face_edge_policy, '
                                'candidate_generation_implementation, without batch_recheck_sweep (nothing reads it since the recheck is off); camera D435i (the Gemini 335L twin is <this stem>_gemini335l.json).')
    path = out / NAME
    path.write_text(json.dumps(c, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    gemini.main(str(path), str(out))
    (out / f'{path.stem}_gemini_body_analysis.json').unlink(missing_ok=True)   # offline twin of 2026-12-14, not used here
    return [path, out / f'{path.stem}_gemini335l.json']


if __name__ == '__main__':
    for p in build(*sys.argv[1:3]):
        print(p)
