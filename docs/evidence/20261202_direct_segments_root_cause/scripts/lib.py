"""Offline probe helpers (diagnostic only: no device, no motion, nothing registered)."""
import json, sys, time, copy
from pathlib import Path
import numpy as np
ROOT = Path('/home/jd/下载/code/eco65 pick and place')
sys.path.insert(0, str(ROOT/'src'))
FIELD = Path('/home/jd/eco65-field/20261130-f931b41-wip')
FIELD_CFG = FIELD/'outputs/workbench/single_carton.field_step_layout_v2_calib20261130_simSR.json'
OUT = ROOT/'outputs/single_carton_development/direct-root-cause-20261202'
DIRECT_ONLY = dict(
    approach_via_point=dict(mode='DISABLED'), loaded_return_retry=dict(mode='DISABLED'),
    loaded_return_above_release=dict(mode='DISABLED'), loaded_return_centre_via=dict(mode='DISABLED'))
deg = lambda q: '[' + ', '.join(f'{x:6.1f}' for x in np.degrees(np.asarray(q, float))) + ']'


def make_config(name, overrides=None, mutate=None):
    cfg = json.loads(FIELD_CFG.read_text(encoding='utf-8'))
    folder = OUT/name; folder.mkdir(parents=True, exist_ok=True)
    cfg['record_root'] = str((folder/'workers').relative_to(ROOT))
    cfg.update(overrides or {})
    if mutate: mutate(cfg)
    path = folder/'config.json'; path.write_text(json.dumps(cfg, ensure_ascii=False, indent=1), encoding='utf-8')
    return path


def build(path):
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton.planner import SinglePlanner
    from unloading_sim.workbench.controlled.trajectory import Authority
    from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    conf = load(path)
    inst = Installation.load(conf['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)
    pl = SinglePlanner(conf, load_mapping(conf['execution']['mapping']), Authority('eco65_single_carton_segment_v1'), model)
    pl.build()
    return pl, model, conf


def load_record(task):
    rec = FIELD/'outputs/single_carton'/task
    if not rec.is_dir():
        rec = next(p for p in (FIELD/'outputs/single_carton').iterdir() if p.name.startswith(task))
    geo = json.loads((rec/'geometry.json').read_text()); scene = json.loads((rec/'site-scene.json').read_text())
    obs = json.loads((rec/'observation.json').read_text())
    return rec, geo['boxes'], scene, np.asarray(obs['q_start'], float)


def base_world(scene, boxes):
    return json.loads(json.dumps(scene['world'])) + [dict(id=b['id'], size=b['size_m'], pose=b['pose'], category='carton') for b in boxes]


class Capture:
    """Records every context the planner builds (stage, q_start, attachment, supports)."""
    def __init__(self, pl):
        self.pl = pl; self.rows = []; self.orig = pl.context
        def wrapped(q, world, box, candidate, stage, attachment=None, supports=()):
            self.rows.append(dict(stage=stage, q=np.asarray(q, float).copy(), attachment=None if attachment is None else np.asarray(attachment, float).copy(),
                                  supports=list(supports), candidate=candidate, box=box, world=world))
            return self.orig(q, world, box, candidate, stage, attachment, supports)
        pl.context = wrapped
    def last(self, stage, loaded=None):
        for r in reversed(self.rows):
            if r['stage'] == stage and (loaded is None or (r['attachment'] is not None) == loaded): return r
        return None


def plan(pl, q, world, boxes, scene, folder, targets=None, budget=120., verbose=True):
    """Production lifecycle of one planning entry; returns (found, box, failures, seconds)."""
    folder.mkdir(parents=True, exist_ok=True)
    failures = []; found = None; box = None; t0 = time.monotonic()
    pl.deadline = t0+budget; pl.deadline_reference = t0
    if hasattr(pl, 'debug_world'): world = pl.debug_world(world, boxes, folder, lambda *_: None)
    pl.start_task_services(world, folder)
    progress = (lambda text: print(f'    [{time.monotonic()-t0:6.1f}s] {text}', flush=True)) if verbose else (lambda text: None)
    try:
        pl.start_main_worker(folder); pl.acquire_workers(folder, boxes)
        order = boxes if targets is None else [boxes[i] for i in targets]
        for box in order:
            w = pl.target_world(world, box, boxes, scene, folder)
            try:
                found = pl.bounded_search(q, w, box, folder, progress, lambda: False, failures, None)
            except Exception as e:
                failures.append(dict(reason=f'{type(e).__name__}: {e}'[:500]))
            if found: break
        if pl.evidence is not None: pl.evidence.flush(timeout=60.)
    finally:
        pl.release_workers(folder)
    return found, box, failures, time.monotonic()-t0


def describe(found):
    rows = []
    for s in found['segments']:
        pr = s['prepared']; pts = pr['points']; ev = s['evidence']['planner']
        via = (ev.get('approach_via') or {}).get('via') or []
        kind = ev.get('pipeline_id') or ev.get('planner') or ''
        rows.append(dict(stage=s['stage'], send_s=round(pr['send_duration_s'], 1), n=len(pts), vias=len(via),
                         q0=np.asarray(pts[0]['q']), q1=np.asarray(pts[-1]['q']),
                         keys=[k for k in ev.keys() if 'via' in k or 'retry' in k or 'ompl' in k.lower() or 'above' in k]))
    return rows
