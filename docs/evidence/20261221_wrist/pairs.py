"""Check the process deadline separately from offline verification and file output."""
from pathlib import Path
import sys
import json
import numpy as np

from results import read,plan,ledger,compare


def summarize(w):
    rows={}
    cases=['next','escape','escape72','pair1','pair2','pair3','parallel1','parallel2','parallel3','next5','alt4']
    for case in cases:
        root=w/case
        if not root.exists():continue
        events=next(root.glob('*/events.jsonl'))
        entries=[json.loads(x) for x in events.read_text().splitlines()]
        first=entries[0]
        last=entries[-1]
        assert first['kind']=='batch_preplan' and first['deadline_remaining_s']<=20
        duration=last['host_monotonic_s']-first['host_monotonic_s']
        margin=first['deadline_remaining_s']-duration
        rec=rows[case]=dict(observation=first['observation_id'],remaining=first['batch']['remaining'],
             q_start_deg=np.degrees(first['q_start']).tolist(),budget_at_entry_s=first['deadline_remaining_s'],
             journal_span_s=duration,deadline_margin_s=margin,reason=last.get('reason'),result=last['kind'])
        if case not in ('alt4','next5'):
            pre=next(events.parent.glob('*-carton-1-0/endpoint-precheck.json'),None)
            if pre is not None:
                record=read(pre)
                rec['direct_failure']=next(r['failure'] for r in record if r['stage']=='approach_line')
                via=next((r for r in record if r.get('via_wrist')=='TOWARD_HOME'),None)
                if via:
                    rec.update(via_deg=np.degrees(via['via']).tolist(),via_status=via['conclusion'],
                               leg_failures=[(via[k] or {}).get('failure') for k in ['first','second']])
                    if case.startswith('parallel'):
                        assert [len(via[k]['chunks']) for k in ('first','second')]==[4,2]
            if case!='next':
                np.testing.assert_allclose(rec['q_start_deg'],rows['next']['q_start_deg'],atol=1e-8)
        if last['kind']=='rejected':
            assert 'BUDGET_EXHAUSTED' in rec['reason'] and not (root/'checked.json').exists()
            continue
        assert last['kind']=='planning' and last['full_path']=='PASS' and margin>=0
        check=read(root/'checked.json')
        assert check['diagnostic_budget'] is None and abs(check['release']['gap_m']-.05)<1.e-6
        rec.update(planning_s=last['duration_s'],total_with_export_s=check['elapsed_s'],route=check['route_if_ready'],
                   prewarm_s=entries[-2]['process']['info']['ready_after_s'],plan=plan(root),search=ledger(root))
        if case not in ('alt4','next5'):
            from unloading_sim.workbench import plan_record
            p=plan_record.load(root/'complete-plan-NOT-EXECUTABLE.json')
            np.testing.assert_allclose(p['q_start'],first['q_start'],atol=1.e-9)
            gate=p['receiver_drop_assumption']
            assert gate['stages_with_previous_drop']==['approach','contact','detach']
            assert gate['previous_drop']['source_object_id']==first['batch']['taken'][0]
            assert gate['gate']=='TRANSFER_NOT_COMMITTED_BEFORE_T_RELEASE_PLUS_CLEARING_TIME'
            rec.update(gate=gate,identical_to_serial=compare(root,w/'pair1'))
    return rows


if __name__=='__main__':
    print(json.dumps(summarize(Path(sys.argv[1])),indent=2,ensure_ascii=False))
