"""Machine equivalence check (round 4 task 1.3): can this machine run the ECO65 planning / perception code with the
same results as the reference machine? Driven by tools/machine_equivalence_check.sh; every sub-command exits non-zero
and names the library or kernel that differs.

  identity                 CPU model, performance / efficiency core lists, threads, kernel, preemption, numeric libraries
                           (numpy, scipy, their bundled OpenBLAS and core type) against configs/workbench/numeric_lock.txt
  selftests --config CFG   every start-up self-test with every native switch forced on: libm710_kernels load + interface
                           version, tcp_fk (4096 states), the lane slices (LIN retime, merged turn, joined at rest; D9
                           tolerances), libm710_perception (RANSAC kernel, bitwise)
  save-reference --run DIR --records ID... --dest DIR --manifest FILE
                           from a deterministic-mode run on the reference machine: copies each record's replay inputs
                           (field frames: kept out of git under outputs/, only their SHA-256 go into the manifest; kept
                           in place when the run replayed them from DEST) and the reference plans (decisions, segment
                           send points, durations, audit conclusions). Every record must have been replayed alone
                           (cross-cycle inheritance NO_STORE): IK seeds inherited from the record replayed before it
                           move the IK solutions within their tolerance (queue G 2026-12-07: 2 of 5 records, up to
                           2.3e-6 rad, from a reference taken out of queue A's 25-record pass)
  compare --reference DIR --run DIR
                           a deterministic-mode replay of the same records on this machine against the reference: target,
                           candidate index, segment structure, release point and audit conclusions identical, send points
                           |dq| <= 1e-12 rad, segment durations within 1e-9 s (round 3 D9); each replay alone
                           (INHERITANCE_NOT_ISOLATED otherwise)
No device, motion or valve.
"""
import argparse
import hashlib
import json
import os
import platform
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
INPUTS = ('observation.json', 'observation.npz', 'segmentation.npz', 'detections.json', 'geometry.json', 'site-scene.json')
POINT_TOL_RAD = 1e-12
TIME_TOL_S = 1e-9


def inheritance_status(folder):
    """Cross-cycle inheritance of one replay: NO_STORE (replayed alone) or what it found (seeds of earlier records)."""
    f = Path(folder) / 'cross-cycle-inheritance-input.json'
    return json.loads(f.read_text()).get('status') if f.is_file() else 'NO_STORE'


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def machine():
    out = dict(cpu=None, threads=os.cpu_count(), kernel=platform.release(), kernel_version=platform.version(),
               python=platform.python_version())
    try:
        out['cpu'] = next((l.split(':', 1)[1].strip() for l in Path('/proc/cpuinfo').read_text().splitlines()
                           if l.startswith('model name')), None)
    except OSError:
        pass
    for kind, key in (('cpu_core', 'performance_cpus'), ('cpu_atom', 'efficiency_cpus')):
        p = Path(f'/sys/devices/{kind}/cpus')
        out[key] = p.read_text().strip() if p.exists() else None
    if out['performance_cpus'] is None and out['efficiency_cpus'] is None:
        out['core_types'] = 'NOT_HYBRID_OR_NOT_REPORTED (all CPUs one type)'
    version = platform.version()
    out['preemption'] = next((m for m in ('PREEMPT_RT', 'PREEMPT_DYNAMIC', 'PREEMPT') if m in version), 'NONE_REPORTED')
    try:
        cmdline = Path('/proc/cmdline').read_text()
        out['preempt_cmdline'] = next((w for w in cmdline.split() if w.startswith('preempt=')), None)
    except OSError:
        pass
    return out


def numeric_lock():
    want = {}
    for line in (ROOT / 'configs/workbench/numeric_lock.txt').read_text().splitlines():
        line = line.split('#', 1)[0].strip()
        if '==' in line:
            k, v = line.split('==', 1); want[k.strip().lower()] = v.strip()
    return want


def cmd_identity(a):
    from unloading_sim.workbench.single_carton.numeric_versions import identity
    ident = identity(); want = numeric_lock(); failures = []
    for lib in ('numpy', 'scipy'):
        if want.get(lib) and ident.get(lib) != want[lib]:
            failures.append(f'NUMERIC_LIBRARY_VERSION:{lib} {ident.get(lib)} != locked {want[lib]}')
    out = dict(machine=machine(), numeric_libraries=ident, numeric_lock=want, failures=failures,
               verdict='PASS' if not failures else 'FAIL')
    if a.reference_manifest and Path(a.reference_manifest).is_file():
        ref = json.loads(Path(a.reference_manifest).read_text())
        rnum = ref.get('numeric_libraries') or {}
        notes = []
        for key in ('numpy_openblas', 'scipy_openblas'):
            if rnum.get(key) != ident.get(key):
                notes.append(f'{key}: reference {rnum.get(key)} / here {ident.get(key)} (the self-tests and the replay comparison decide)')
        out['differences_from_reference_machine'] = dict(machine=ref.get('machine'), notes=notes)
    write(a.output, out)
    return 0 if not failures else 1


def build_model(config):
    from unloading_sim.workbench.ui import URDF, URDF_SHA
    from unloading_sim.workbench.coordinates import Installation, CoordinateModel
    inst = Installation.load(config['execution']['installation'])
    return CoordinateModel(URDF, URDF_SHA, inst.world_from_base, inst.tool)


def cmd_selftests(a):
    from unloading_sim.workbench.single_carton.config import load
    from unloading_sim.workbench.single_carton import native_kernels as K
    from unloading_sim.workbench.single_carton import perception_native as PN
    config = load(Path(a.config))
    forced = dict(config)
    for name in K.SWITCHES:
        forced[name] = 'NATIVE_LIBRARY'
    model = build_model(config)
    tests = []

    def run(name, kernel, fn):
        try:
            detail = fn()
            tests.append(dict(test=name, kernel=kernel, result='PASS', detail=detail))
        except Exception as e:   # every failure is reported with the kernel it belongs to
            tests.append(dict(test=name, kernel=kernel, result='FAIL', error=f'{type(e).__name__}: {e}'))
    run('libm710_kernels load + interface version', 'libm710_kernels', lambda: K.startup_check(forced))
    run('tcp_fk self-test (4096 states)', 'tcp_fk.h', lambda: (K.tcp_self_test(model), K.self_test_summary('tcp_fk:'))[1])
    run('lane self-test (LIN retime, merged turn, joined at rest)', 'lin_retime.h / loaded_merge.h',
        lambda: dict(checked=K.lane_self_test(model, forced, {'SEGMENT', 'DETACH_TRANSFER', 'REGION_POINT'}),
                     comparison=K.self_test_summary('lane:')))
    run('libm710_perception self-test (RANSAC inner loop, bitwise)', 'perception_ransac.h',
        lambda: {k: v for k, v in PN.load().items() if k in ('path', 'sha256', 'abi_version', 'self_test')})
    failures = [f"{t['kernel']}: {t['error']}" for t in tests if t['result'] == 'FAIL']
    out = dict(prefix=os.environ.get('M710_MOVEIT_INSTALL_PREFIX'), tests=tests,
               self_test_results=dict(getattr(K, 'SELF_TEST_RESULTS', {})), failures=failures,
               verdict='PASS' if not failures else 'FAIL')
    write(a.output, out)
    return 0 if not failures else 1


def plan_reference(folder):
    """Decisions and numbers of one replay's registered plan (None when the record has no plan)."""
    import numpy as np
    f = Path(folder) / 'complete-plan-NOT-EXECUTABLE.json'
    report = json.loads((Path(folder) / 'replay-report.json').read_text())
    failures = [dict(target=x.get('target'), reason=str(x.get('reason', ''))[:160]) for x in report.get('failures') or []]
    if not f.exists():
        return dict(plan=None, failures=failures), {}
    doc = json.loads(f.read_text()); p = doc['plan']; arrays = {}
    arrays_dir = Path(folder) / 'complete-plan-arrays'
    segs = []
    for k, s in enumerate(p['segments']):
        pk = s['package']; pr = pk['prepared']; ev = pk.get('evidence') or {}
        pts = pr.get('points'); q = t = None
        table = pts.get('$table') if isinstance(pts, dict) else None
        if table is not None:   # binary plan record: columns in complete-plan-arrays/*.npy
            cols = table['columns']
            q = np.load(Path(folder) / cols['q']['file']); t = np.load(Path(folder) / cols['t']['file'])
        elif isinstance(pts, list) and pts and isinstance(pts[0], dict) and 'q' in pts[0]:
            q = np.asarray([x['q'] for x in pts], float); t = np.asarray([x['t'] for x in pts], float)
        if q is not None:
            arrays[f's{k}_q'] = q; arrays[f's{k}_t'] = t
        cr = ev.get('collision_result') or {}
        segs.append(dict(stage=s['stage'], points=None if q is None else int(len(q)),
                         send_duration_s=pr.get('send_duration_s'), time_scale=pr.get('time_scale'),
                         native_plan=ev.get('native_plan'), sent_path_collision=ev.get('sent_path_collision'),
                         native_valid=cr.get('native_valid'), holding_valid=(ev.get('holding_capacity') or {}).get('valid'),
                         release_region=(ev.get('planner') or {}).get('release_region'), detach_profile=ev.get('detach_profile'),
                         points_sha256=None if q is None else hashlib.sha256(q.tobytes()).hexdigest()))
    tgt = p['binding']['physical_cycle'].get('target') or {}
    return dict(plan=dict(target=tgt.get('id') or tgt.get('target_id'), candidate_index=p.get('candidate_index'),
                          q_release=p.get('q_release'), segments=segs), failures=failures), arrays


def cmd_save_reference(a):
    import numpy as np
    from unloading_sim.workbench.single_carton.numeric_versions import identity
    dest = Path(a.dest); dest.mkdir(parents=True, exist_ok=True)
    manifest = dict(schema='eco65_machine_reference_v1', created_from=str(a.run), config=a.config, prefix=a.prefix,
                    commit=a.commit, machine=machine(), numeric_libraries=identity(), records=[],
                    note='Field frames stay out of git (outputs/machine_reference); carry that folder to the new machine.')
    previous = {}
    if Path(a.manifest).is_file():
        previous = {r['record']: r for r in json.loads(Path(a.manifest).read_text()).get('records') or []}
    for rid in a.records:
        run = next((d for d in [Path(a.run) / rid] + sorted(Path(a.run).glob('rep*/' + rid + '*')) if d.is_dir()), None)
        if run is None:
            raise SystemExit(f'REFERENCE_RUN_MISSING:{rid}')
        if inheritance_status(run) != 'NO_STORE':
            raise SystemExit(f'REFERENCE_RUN_NOT_ISOLATED:{rid}:{inheritance_status(run)}')
        source = Path(json.loads((run / 'replay-report.json').read_text())['record'])
        out = dest / rid; out.mkdir(exist_ok=True); files = {}
        in_place = source.resolve() == out.resolve()
        if in_place and rid in previous:   # replayed from the saved inputs: keep the original field record as the source
            source = Path(previous[rid]['source'])
        for name in INPUTS:
            if in_place:
                if (out / name).is_file():
                    files[name] = sha256(out / name)
                    if rid in previous and previous[rid]['inputs_sha256'].get(name) != files[name]:
                        raise SystemExit(f'REFERENCE_INPUT_CHANGED:{rid}:{name}')
            elif (source / name).is_file():
                shutil.copyfile(source / name, out / name); files[name] = sha256(out / name)
        ref, arrays = plan_reference(run)
        (out / 'reference-plan.json').write_text(json.dumps(ref, indent=1, ensure_ascii=False))
        np.savez_compressed(out / 'reference-arrays.npz', **arrays)
        rr = json.loads((run / 'replay-report.json').read_text())
        manifest['records'].append(dict(record=rid, source=str(source), inputs_sha256=files,
                                        start_arm_override_deg=rr.get('start_arm_override_deg'),
                                        reference_plan_sha256=sha256(out / 'reference-plan.json'),
                                        reference_arrays_sha256=sha256(out / 'reference-arrays.npz')))
    Path(a.manifest).write_text(json.dumps(manifest, indent=1, ensure_ascii=False) + '\n')
    print(json.dumps(dict(records=len(manifest['records']), manifest=a.manifest)))
    return 0


def cmd_compare(a):
    import numpy as np
    manifest = json.loads(Path(a.manifest).read_text()); rows = []; failures = []
    for entry in manifest['records']:
        rid = entry['record']; ref_dir = Path(a.reference) / rid
        bad_inputs = [n for n, h in entry['inputs_sha256'].items() if not (ref_dir / n).is_file() or sha256(ref_dir / n) != h]
        if bad_inputs:
            failures.append(f'{rid}: REFERENCE_INPUT_CHANGED_OR_MISSING:{bad_inputs}'); continue
        run = Path(a.run) / rid
        if not (run / 'replay-report.json').is_file():
            failures.append(f'{rid}: REPLAY_MISSING'); continue
        ref = json.loads((ref_dir / 'reference-plan.json').read_text())
        with np.load(ref_dir / 'reference-arrays.npz') as z:
            ref_arrays = {k: z[k] for k in z.files}
        got, arrays = plan_reference(run)
        row = dict(record=rid, differences=[])
        if inheritance_status(run) != 'NO_STORE':
            row['differences'].append(f'INHERITANCE_NOT_ISOLATED: {inheritance_status(run)}')
        rp, gp = ref['plan'], got['plan']
        if (rp is None) != (gp is None):
            row['differences'].append('PLAN_PRESENCE')
        elif rp is not None:
            for key in ('target', 'candidate_index'):
                if rp[key] != gp[key]:
                    row['differences'].append(f'{key}: {rp[key]} != {gp[key]}')
            if len(rp['segments']) != len(gp['segments']):
                row['differences'].append('SEGMENT_COUNT')
            for k, (rs, gs) in enumerate(zip(rp['segments'], gp['segments'])):
                for key in ('stage', 'points', 'native_plan', 'sent_path_collision', 'native_valid', 'holding_valid',
                            'release_region', 'detach_profile'):
                    if rs.get(key) != gs.get(key):
                        row['differences'].append(f'segment {k} {rs.get("stage")}: {key}')
                if rs.get('send_duration_s') is not None and gs.get('send_duration_s') is not None and \
                        abs(rs['send_duration_s'] - gs['send_duration_s']) > TIME_TOL_S:
                    row['differences'].append(f'segment {k} {rs.get("stage")}: send_duration beyond 1e-9 s')
                ta, tb = ref_arrays.get(f's{k}_t'), arrays.get(f's{k}_t')
                if ta is not None and tb is not None and ta.shape == tb.shape and ta.size and float(np.max(np.abs(ta - tb))) > TIME_TOL_S:
                    row['differences'].append(f'segment {k} {rs.get("stage")}: send times beyond 1e-9 s')
                qa, qb = ref_arrays.get(f's{k}_q'), arrays.get(f's{k}_q')
                if qa is not None and qb is not None:
                    if qa.shape != qb.shape:
                        row['differences'].append(f'segment {k}: send point count')
                    else:
                        dq = float(np.max(np.abs(qa - qb))) if qa.size else 0.
                        row.setdefault('max_dq_rad', {})[k] = dq
                        if dq > POINT_TOL_RAD:
                            row['differences'].append(f'segment {k} {rs.get("stage")}: |dq| {dq:.3e} > 1e-12 rad')
                        elif dq > 0:
                            row.setdefault('rounding', []).append(k)
            if rp.get('q_release') is not None and gp.get('q_release') is not None:
                d = float(np.max(np.abs(np.asarray(rp['q_release']) - np.asarray(gp['q_release']))))
                if d > POINT_TOL_RAD:
                    row['differences'].append(f'q_release |dq| {d:.3e}')
        if [x['reason'][:80] for x in ref['failures']] != [x['reason'][:80] for x in got['failures']]:
            row['differences'].append('FAILURE_LABELS')
        if row['differences']:
            failures.append(f"{rid}: " + '; '.join(row['differences'][:6]))
        rows.append(row)
    out = dict(reference_machine=manifest.get('machine'), rows=rows, failures=failures,
               verdict='PASS' if not failures else 'FAIL')
    write(a.output, out)
    return 0 if not failures else 1


def write(path, value):
    text = json.dumps(value, indent=1, ensure_ascii=False, default=str)
    if path:
        Path(path).parent.mkdir(parents=True, exist_ok=True); Path(path).write_text(text)
    print(json.dumps(dict(verdict=value.get('verdict'), failures=value.get('failures')), ensure_ascii=False))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('identity'); p.add_argument('--output'); p.add_argument('--reference-manifest')
    p = sub.add_parser('selftests'); p.add_argument('--config', required=True); p.add_argument('--output')
    p = sub.add_parser('save-reference'); p.add_argument('--run', required=True); p.add_argument('--records', nargs='+', required=True)
    p.add_argument('--dest', required=True); p.add_argument('--manifest', required=True); p.add_argument('--config', required=True)
    p.add_argument('--prefix', required=True); p.add_argument('--commit', required=True)
    p = sub.add_parser('compare'); p.add_argument('--reference', required=True); p.add_argument('--manifest', required=True)
    p.add_argument('--run', required=True); p.add_argument('--output')
    a = ap.parse_args()
    return dict(identity=cmd_identity, selftests=cmd_selftests, compare=cmd_compare)[a.cmd](a) if a.cmd != 'save-reference' \
        else cmd_save_reference(a)


if __name__ == '__main__':
    sys.exit(main())
