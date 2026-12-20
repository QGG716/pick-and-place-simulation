"""Check offline results and export compact, non-executable evidence."""
import argparse
import json
from pathlib import Path

import numpy as np
from unloading_sim.workbench import plan_record
from unloading_sim.workbench.coordinates import CoordinateModel, Installation
from unloading_sim.workbench.single_carton.config import load
from unloading_sim.workbench.single_carton.geometry import corners
from unloading_sim.workbench.ui import URDF, URDF_SHA

HERE = Path(__file__).resolve().parent
OUT = HERE.parents[2] / 'outputs'


def read(path):
    return json.loads(path.read_text())


def yz_metrics(folder):
    config = load(OUT/'workbench/layered-r4.json')
    ins = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, ins.world_from_base, ins.tool)
    plan = plan_record.load(folder/'plan/complete-plan-NOT-EXECUTABLE.json')
    segment = next(s['package'] for s in plan['segments'] if s['stage']=='detach_transfer')
    planner = segment['evidence']['planner']
    assert planner['pipeline_id']=='DETACH_LIN_THEN_YZ_SYNCHRONIZED_J1_J5'
    split = planner['loaded_motion']['transfer_part_probe_states'][0]
    qs = segment['prepared']['collision_path'][split:]
    relative = np.linalg.inv(ins.tool.matrix) @ plan['binding']['physical_cycle']['attachment']
    transforms = np.array([model.tcp(q) for q in qs])
    vertices = corners(relative, plan['target']['size_m'])
    tops = ((transforms[:, 2, :3] @ vertices.T).max(axis=1) + transforms[:, 2, 3])*1000
    angle = np.degrees(np.arccos(np.clip(-transforms[:, 0, 2], -1, 1)))
    withdraw = next(s['package']['prepared']['collision_path'] for s in plan['segments'] if s['stage']=='withdraw')
    distance = np.linalg.norm(model.tcp(withdraw[0])[:3,3] - model.tcp(withdraw[-1])[:3,3])
    assert angle[-1] <= .5 and tops.max() < 800 and distance > 0
    return dict(states=len(qs), max_axis_error_deg=float(angle.max()), release_error_deg=float(angle[-1]),
                start_top_mm=float(tops[0]), max_top_mm=float(tops.max()), end_top_mm=float(tops[-1]),
                withdrawal_mm=float(distance*1000))


def summarize(folder):
    case = read(folder/'result.json')
    assert case['physical_acceptance']=='NOT_RUN' and not (folder/'plan/complete-plan.json').exists()
    reports = [read(f) for f in (folder/'plan').rglob('*layered-search.json')]
    report = max(reports, key=lambda o:len(o['candidates']), default={})
    poses = report.get('candidates', [])
    assert len(poses)<=3 and len(case.get('points',[]))<=3 and len(report.get('release_combinations',[]))<=9
    assert not report.get('grid_scans') and not report.get('numerical_reach_estimates')
    entries = [dict(face=p['face'], cups=p['seals'], tcp_mm=[round(r[-1]*1000,2) for r in p['tcp'][:3]],
                    status=p.get('result'), screen=p['screen'], reason=p.get('screen_reason') or p.get('reason')) for p in poses]
    result = dict(key=case['key'], frame=Path(case['task']).name[:8], target=case['target'],
                  status=case['status'], refresh=case.get('refresh_required'), source=case.get('recorded_refresh'),
                  elapsed_s=round(case['elapsed_s'],3), budget_s=case['budget'], poses=entries,
                  motion_planning_s=case.get('motion_planning_s'), initial_mm=case.get('initial_mm'),
                  release_points=len(case.get('points',[])), combinations=len(report.get('release_combinations',[])),
                  reading_mm=case.get('request_mm'), stack_findings=[
                      r['pair'] for e in case.get('board_events',[]) for r in e.get('record_only',[])
                      if r.get('policy')=='LIFT_STACK'])
    if case.get('release_margins'):
        result['release_margins']=case['release_margins']
    if case['status']=='PLAN_READY':
        assert all(status=='PASS' for stage,status in case['stages'])
        assert case['simulation']['state']=='COMPLETE' and case['simulation']['authorized']
        assert case['motion_planning_s'] <= case['budget']+.1
        receiver = case['chosen'].get('receiver')
        result.update(grip=case['grip'], cups=case['seals'], receiver=receiver or 'LONGITUDINAL', stages=case['stages'])
        if receiver:
            result['gap_mm']=case['simulation']['gap_m']*1000
            assert abs(result['gap_mm']-50)<=1
            assert case['chosen']['landing']['support_id']=='site_layout_'+receiver
            mode=case['chosen']['check']['tool_orientation']
            assert mode==('TOOL_DOWN' if case['grip']=='top' else 'TOOL_FACE_PARALLEL_TO_BASE_YZ')
            result['orientation']=mode
        if case['height'].get('upper_followup_transverse'):
            result['transfer']=yz_metrics(folder)
    else:
        result['reason']=case.get('error','')[:500]
    return result


def main():
    arg=argparse.ArgumentParser()
    arg.add_argument('--main',default='layered-r4-verified')
    arg.add_argument('--chain',default='layered-r4-chain')
    arg.add_argument('--baseline',default='layered-r3-verified')
    arg.add_argument('--output',type=Path,default=HERE/'results.json')
    args=arg.parse_args()
    samples = []
    for p in sorted((OUT/args.main).glob('*/result.json')):
        r = summarize(p.parent)
        old = read(OUT/args.baseline/r['key']/'result.json')
        new = read(p)
        assert new['sha256']==old['sha256'] and new['q_start']==old['q_start'] and new['budget']==old['budget']
        r['r3']=old['status']
        samples.append(r)
    assert len(samples)==22
    assert all(r['status']=='PLAN_READY' for r in samples if r['r3']=='PLAN_READY')
    assert all(r['status']=='PLAN_READY' and r['grip']=='top' for r in samples
               if r['key'] in ('470c5790-1','06e49d08-1','e324c69d-0','53f19ce0-2','b3107332-1','02c15f23-2'))
    assert next(r for r in samples if r['key']=='02c15f23-0')['refresh']=='BOTTOM_ENVELOPE'
    chains=[]
    for f in sorted((OUT/args.chain).glob('*-timeline.json')):
        timeline=read(f)
        previous=None
        events=[]
        for event in timeline['events']:
            if previous is not None:
                assert np.allclose(previous,event['q_start'],atol=1e-10,rtol=0)
            if event['status']=='PLAN_READY':
                previous=event['simulation']['q_end']
            events.append(summarize(f.parent/event['key']))
        chains.append(dict(group=f.stem,stop=timeline['stop'],remaining=timeline['remaining'],
                           moves=timeline['simulated_lift_moves'],refreshes=timeline['refreshes'],events=events))
    assert len(chains)==4
    by_group = {c['group'].split('-')[0]: c['events'] for c in chains}
    assert by_group['6264ddda'][1]['transfer']['max_axis_error_deg'] < 5
    for key in ('53f19ce0','b3107332'):
        passed = {(r['frame'],r['target']):r for r in by_group[key] if r['status']=='PLAN_READY'}
        for target in [('b3107332',1), ('b3107332',2), ('43be78df',0)]:
            assert passed[target]['grip']=='top'
        assert passed['43be78df',0]['source']['matched_indices']==[[0,0]]
    assert by_group['53f19ce0'][2]['source']['matched_indices']==[[5,1]]
    evidence=dict(physical_acceptance='NOT_RUN',paired=samples,continuous=chains)
    args.output.write_text(json.dumps(evidence,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    for row in samples:
        print(row['key'],row['r3'],row['status'],row.get('cups'),row.get('receiver'))
    for chain in chains:
        print(chain['group'],chain['stop'],[(r['frame'],r['target'],r.get('cups'),r.get('refresh')) for r in chain['events']])


if __name__=='__main__':
    main()
