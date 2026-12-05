"""Round 2 section 4 step 0: native requests per step (0a median / max per record) and span times.
Usage: inventory_4_0.py ROOT --output OUT.json   (ROOT/rep1/<record>/)"""
import argparse, collections, json, re, statistics
from pathlib import Path

STEPS = [  # (step, regex on the record name) - first match wins
    ('scene_upload', r'scene-upload'), ('layout_start_check', r'^layout-q-start'),
    ('record_only_audits_after_plan_ready', r'-(mast|target-cup)-record'),
    ('endpoint_ik', r'-endpoint-ik|release-grasp-reference-ik|release-endpoint-ik'),
    ('endpoint_state_check', r'-endpoint-native|^loaded-release|endpoint-precheck'),
    ('approach_line_screen', r'^approach-line'),
    ('release_region_ik', r'release-region-ik'), ('release_region_loaded_endpoint', r'release-region-loaded'),
    ('release_region_transfer_line', r'release-region-transfer-line'), ('release_region_return_line', r'release-region-return-line'),
    ('detach_end_precheck_5f', r'detach-end-precheck'),
    ('merged_turn_plans', r'detach-transfer-turn'),
    ('sent_path_audit_chunks', r'-sent(-[a-z_]+)?(-p\d+)?$'),
    ('segment_plans', r'(-pilz(-ladder)?|-native|-after-pilz-audit|-pilz-limit-s[\d.]+)$'),
]


def step(name):
    for s, rx in STEPS:
        if re.search(rx, name):
            return s
    return 'other'


ap = argparse.ArgumentParser(); ap.add_argument('root'); ap.add_argument('--output', required=True); a = ap.parse_args()
counts = collections.defaultdict(list); elapsed = collections.defaultdict(list); spans = collections.defaultdict(list); n = 0
for d in sorted(Path(a.root).glob('rep1/*/')):
    if not (d / 'timing-replay.json').exists():
        continue
    n += 1; c = collections.Counter(); e = collections.Counter()
    for f in d.rglob('*-native.json'):
        name = f.name[:-len('-native.json')]
        s = step(name); c[s] += 1
        try:
            j = json.loads(f.read_text()); e[s] += float(j.get('elapsed_s') or 0.)
            if s == 'endpoint_ik' or s == 'release_region_ik':
                c[s + '_seeds'] += len(j.get('seeds') or [])
        except Exception:
            pass
    for k in set(c) | {x for x, _ in STEPS}:
        counts[k].append(c.get(k, 0)); elapsed[k].append(e.get(k, 0.))
    ev = json.loads((d / 'timing-replay.json').read_text())['events']
    acc = collections.Counter()
    for x in ev:
        if x.get('start_monotonic_s') is not None and (x['name'].startswith(('search.', 'plan.', 'plan_cycle.', 'main.', 'lane.', 'pipeline.', 'sent_check', 'native.')) or x['name'] in ('prepare_plan.cycle_ready', 'replay.plan_cycle_entry')):
            acc[x['name']] += x['duration_s']
    for k, v in acc.items():
        spans[k].append(v)
med = lambda v: statistics.median(v) if v else 0.
out = dict(records=n,
           native_requests={k: dict(median=med(v), max=max(v), request_elapsed_median_s=round(med(elapsed[k]), 3), request_elapsed_mean_s=round(sum(elapsed[k]) / n, 3))
                            for k, v in sorted(counts.items(), key=lambda x: -med(x[1]))},
           spans_s={k: dict(median=round(med(v), 3), mean=round(sum(v) / n, 3), present_in=len(v)) for k, v in sorted(spans.items(), key=lambda x: -sum(x[1]))})
Path(a.output).write_text(json.dumps(out, indent=1)); print(json.dumps(out['native_requests'], indent=0)[:3000])
