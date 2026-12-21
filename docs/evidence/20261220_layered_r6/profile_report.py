"""Inclusive timing from workbench probes. Sums across workers are NOT critical-path wall time."""
from collections import Counter
from pathlib import Path
from replay import read, save


def stage(name):
    if 'end-precheck' in name:return 'detach_end'
    if '-sent-' in name:return 'audit'
    if 'endpoint' in name:return 'endpoint'
    if 'release-region' in name:
        if 'transfer-line' in name:return 'transfer_line'
        if 'return-line' in name:return 'return_line'
        return 'release'
    if name.startswith('approach'):
        return 'approach_via_or_ompl' if any(k in name for k in ('via','ompl','blend')) else 'approach'
    if name.startswith('detach-transfer'):return 'transfer'
    if name.startswith('detach'):return 'detach'
    if name.startswith('contact'):return 'contact'
    if name.startswith('withdraw'):return 'withdraw'
    if name.startswith('return'):return 'return'
    return 'setup'


def report(folder):
    c=read(folder/'result.json')
    data=read(folder/'spans.json')
    native=Counter()
    wall=Counter()
    segments=Counter()
    misc=Counter()
    for e in data['events']:
        d=e['duration_s']
        if e['name']!='native.request':
            misc[e['name']]+=d
            continue
        n=e.get('native') or {}
        k=stage(e.get('record') or '')
        wall[k]+=d
        native[k]+=n.get('handled_s',0.)
        misc['request_dumps_s']+=e.get('request_dumps_s') or 0.
        misc['transport_residual_s']+=max(0.,e.get('transport_and_worker_s',d)-n.get('handled_s',0.))
        for key,part in n.get('segments',{}).items():
            segments[key]+=part['seconds']
    raw=max((read(f) for f in (folder/'plan').rglob('*-layered-search.json')),key=lambda a:len(a['candidates']),default={})
    ik=[e for e in raw.get('native_dispatches',[]) if 'ik' in e['operation']]
    return dict(status=c['status'],motion_wall_s=c.get('motion_planning_s'),precheck_s=raw.get('times',{}).get('precheck'),
        ik=len(ik),seeds=sum(r['seed_count'] for r in ik),native_s=native,request_s=wall,native_segments_s=segments,
        python_s={k:misc[k] for k in ('json.dumps','disk.write','request_dumps_s','transport_residual_s',
            'plan.prepare_send_search','pipeline.audit_finish','main.wait_planned_candidate','scene.early_upload')},
        measurement_overhead_s=data['measurement_overhead_s'],
        audit_wall_wait_s=sum(v['wait_s'] for v in c['work']['audit']),
        audit_thread_cpu_s=sum(v['cpu_s'] for v in c['work']['audit']))


if __name__=='__main__':
    import sys
    root=Path(sys.argv[1])
    rows={p.parent.name:report(p.parent) for p in sorted((root/'profile/main').glob('*/spans.json'))}
    assert len(rows)==22
    save(Path(__file__).with_name('profile.json'),rows)
