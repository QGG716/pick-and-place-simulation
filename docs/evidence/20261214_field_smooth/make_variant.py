"""Field variants of 2026-12-15 (user "把"连续作业 6"的改进都合进来，相机做成d435和gemini可选，改完后生成现场树"):

- single_carton.field_obsR_20261215_eight_far.json (D435i) = SOURCE (eight_norecheck of field tree 20261214-491d4bb)
  + grip_face_policy.rebound_face_envelope of 连续作业 6 (c098d55, ``topenv`` of 20261213_eight_carton/make_variants.py)
  + the switches of the user decision 2026-12-14 "一是1-5都改，二是到位规则"0.5°、持续 0.4 s"取消，三是吸盘压力读快一点" (``smooth``)
  + no_depth_detection_policy.own_far_returns (``far``; user 2026-12-15 "真机跑了一次，两轮规划都失败": objects on the
    floor 3.3-4.4 m away became camera-ray obstacles through the approach). The 12-15 tree 20261215-eeaae8e ran the same
    without ``far`` under the name …_eight_smooth.json;
- single_carton.field_obsR_20261215_eight_far_gemini335l.json (Gemini 335L) = the D435i one through the Gemini 335L
  variant maker (20261214_gemini335l_single/make_variants.py: camera, extrinsics, camera body only), plus its offline
  ``_gemini_body_analysis`` variant.
Usage: python make_variant.py [SOURCE_VARIANT [OUTPUT_DIR]] (default outputs/workbench/…_eight_norecheck.json, outputs/workbench).
"""
import importlib.util
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
EVIDENCE = ROOT / 'docs' / 'evidence'
W = ROOT / 'outputs' / 'workbench'
BASE = W / 'single_carton.field_obsR_20261214_eight_norecheck.json'
NAME = 'single_carton.field_obsR_20261215_eight_far.json'
USER = ('User decision 2026-12-14 "一是1-5都改，二是到位规则"0.5°、持续 0.4 s"取消，三是吸盘压力读快一点" (on the analysis of the field '
        'jobs of tree 20261214-fbe072a / 12-11: per carton ~9 s at rest, grip-failure path 10-133 s, plan failures)')
USER_1215 = '用户 2026-12-15 "把"连续作业 6"的改进都合进来，相机做成d435和gemini可选，改完后生成现场树"'
USER_FAR = ('用户 2026-12-15 "真机跑了一次，两轮规划都失败" (tree 20261215-eeaae8e, jobs aabf23f0 / c92c1a3e / a6fdda0f: a small '
            'carton and a red bag on the floor 3.3-4.4 m away, detected at 0.27-0.38, every mask pixel returning beyond the 3 m '
            'validity cap and so their rings; the unmodeled-detection camera rays over the whole 0.1-3 m range crossed the '
            'approach, approach end part_027 vs rgbd_neighbor_shadow_15_20_15 every time)')


def _module(rel, name):
    spec = importlib.util.spec_from_file_location(name, EVIDENCE / rel)
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    return mod


def smooth(c):
    c = json.loads(json.dumps(c))
    batch = c['continuous_job']['batch']
    batch['after_grip_failure'] = dict(
        mode='NEW_OBSERVATION',   # continuous.job.AFTER_GRIP_NEW_LOOK (test)
        basis=f'{USER} item 1: a grip-failed round ends the batch; the job looks again (no same-frame preplan from the '
              'observation start: 38a94eaa 116 s, 10-11 s otherwise, then the recheck failed 4/4).')
    batch['preplan_budget'] = dict(
        max_s=20,
        basis=f'{USER} item 1: every in-batch preplan stops 20 s after its start (was the 120 s plan validity); no plan '
              'then ends the batch as NEXT_NOT_PLANNED and the job looks again (implementer\'s value).')
    c['segment_chain'] = dict(
        mode='APPROACH_THEN_CONTACT_QUEUED',   # controlled.engine.CHAIN_MODE (test)
        basis=f'{USER} item 2 "接近和接触合成一段，预接触点不停车": approach and contact are submitted together and the '
              'contact continues at the approach\'s last command without an arrival wait or a submission gap; both keep '
              'their own plans, audits and records (joined at rest, no rounded corner) (implementer\'s construction).')
    c['trajectory_package_record'] = dict(
        mode='BACKGROUND_IN_UI_PROCESS',   # controlled.service.PACKAGE_RECORD_MODE (test)
        basis=f'{USER} item 3: trajectory-package.json is written after the segment was accepted, by a low-priority '
              'thread of the UI process (0.2-0.7 s per segment start before), same bytes.')
    c['grip_face_policy'] = dict(
        c['grip_face_policy'], other_face='SEARCHED_AFTER_THE_PREFERRED', rotated_front_top_deg=45,
        other_face_basis=f'{USER} item 4: the other face of a carton (top or front) is searched after its preferred one; '
                         'a carton whose measured front lies more than 45 deg from base X prefers its top (d47746a3 round 2: '
                         'a carton turned 50 deg, front grip SINGLE_CONTACT_NO_FACE_SPANNING_BASE_Y_Z).')
    c['geometry']['unmodeled_detection_policy'] = dict(
        mode='RAY_SPAN_FROM_RING_DEPTH',   # single_carton.site_scene.UNMODELED_RAY_MODE (test)
        ring_px=8, min_ring_points=20, margin_m=0.05, pixel_step=2,
        basis=f'{USER} item 5 (criterion change "恢复不出的检测改为点云障碍物，不再整帧作废"): a detection without valid '
              'depth that is neither a box nor outside the workspace is its camera rays over its ring\'s depth span + the '
              'maximum carton extent (whole sensor range without a ring) as static obstacle (implementer\'s values).')
    c['arrival_rule'] = dict(
        mode='LAST_COMMAND_SENT_TRACKING',   # controlled.engine.ARRIVAL_RULE_MODE (test)
        basis=f'{USER} "到位规则取消": a segment ends at the first fresh feedback after its last command (tracking monitor '
              'passing), no 0.5 deg goal bound, no stationary speed, no 0.4 s dwell; a continuation of the held command may '
              'start while the arm closes on it (tracking bound); every other start and every stop rule unchanged; the '
              'cycle\'s at-end guards use the 3 deg tracking bound (implementer\'s reading).')
    c['vacuum']['pressure_heartbeat_rule'] = dict(
        mode='TWO_CONSECUTIVE_HEARTBEATS', min_span_s=0.9,
        basis=f'{USER} "吸盘压力读快一点": the board pushes one heartbeat per second (0.979-1.020 s, 48 % under 1.000 s, each '
              'then waiting for a third ~2 s); our code only listens and cannot raise that rate. Two fresh qualifying readings '
              'spanning >= 0.9 s instead of >= 1.0 s (implementer\'s reading; a query command 0x31 is undocumented).')
    return c


def far(c):
    c = json.loads(json.dumps(c))
    c['geometry']['no_depth_detection_policy'] = dict(
        c['geometry']['no_depth_detection_policy'],
        own_far_returns=dict(
            mode='OWN_RETURNS_BEYOND_THE_VALID_RANGE_ALL_OUTSIDE',   # single_carton.perception.OWN_FAR_RETURNS_MODE (test)
            basis=f'{USER_FAR}: a detection without returns in 0.1-3 m whose own returns beyond 3 m number at least '
                  'min_ring_points and cover at least half its mask, all outside the workspace bounds, is outside the '
                  'workspace (no obstacle), judged before its ring; 3 m stays the obstacle validity cap (bug fix of the '
                  '12-14 items D / 5 by the implementer; half the mask is the implementer\'s value).'))
    return c


def build(source=BASE, out=W):
    """{name: path} of the D435i variant, the Gemini 335L variant and its offline analysis variant."""
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    topenv = _module('20261213_eight_carton/make_variants.py', 'eight_variants').topenv
    gemini = _module('20261214_gemini335l_single/make_variants.py', 'gemini_variants')
    c = far(smooth(topenv(json.loads(Path(source).read_text(encoding='utf-8')))))
    c['field_variant_basis'] = (f'{USER_1215}: {Path(source).name} + grip_face_policy.rebound_face_envelope (连续作业 6, c098d55) + '
                                'the switches of the user decision 2026-12-14 (smooth field cycle) + no_depth_detection_policy.'
                                f'own_far_returns ({USER_FAR}); camera D435i '
                                '(the Gemini 335L twin is <this stem>_gemini335l.json; the field tree picks one at start, tools/field_camera.py).')
    path = out / NAME
    if path.is_symlink():
        path.unlink()
    path.write_text(json.dumps(c, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    gemini.main(str(path), str(out))
    stem = path.stem
    return {NAME: path, f'{stem}_gemini335l.json': out / f'{stem}_gemini335l.json',
            f'{stem}_gemini_body_analysis.json': out / f'{stem}_gemini_body_analysis.json'}


if __name__ == '__main__':
    for name, p in build(*sys.argv[1:3]).items():
        print(p)
