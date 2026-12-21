"""Counterfactuals only. Actual first handover and real staged plans, never stub success."""
from contextlib import contextmanager
from pathlib import Path
import sys
from unittest.mock import patch
import numpy as np

import chain6
from replay import read,save
from unloading_sim.workbench.single_carton import layered_job as job, layered_roll as roll

FAULTS=('height','reobserve','timeout','no_solution','stale','slow_direct','cancel','small_offset','pressure','may_hold','hard_offset')


@contextmanager
def inject(kind):
    prepare,solve,compare,take=job.prepare,roll.RollingLink.solve_next,roll.RollingLink.compare,roll.RollingLink.take
    pressure,unclaim=job.SimulatedIO.pressure,job.SimulatedIO.unclaim
    fired=[]
    def event(name):
        fired.append(name)
    def preparation(*a,**kw):
        # C follows B. Keep the injected missing observation/height requirement
        # in effect for any attempt to prepare C from this old frame after return.
        if len(a[10].taken)==(1 if kw.get('predict') else 2):
            if kind in ('height','reobserve'):
                event('prediction' if kw.get('predict') else 'formal')
                raise ValueError('HEIGHT_CHANGE_REQUIRES_EMPTY_RETURN' if kind=='height' else 'HIDDEN_TOP_REOBSERVE')
        return prepare(*a,**kw)
    def solve_c(link,*args):
        if len(link.session.taken)==1 and kind in ('timeout','no_solution'):
            event(kind)
            if kind=='timeout':raise TimeoutError('INJECTED_PREPLAN_DEADLINE')
            raise ValueError('INJECTED_NO_SOLUTION')
        return solve(link,*args)
    def rank(link,plan):
        result=compare(link,plan)
        if len(link.session.taken)==1 and kind=='slow_direct':
            event(kind)
            result.update(route='RETURN',reason='INJECTED_UNPROFITABLE_APPROACH')
        return result
    def reading(io):
        sample=pressure(io)
        if kind=='pressure' and io.plan['target']['detection_index']==0 and io.valves[-1:]==['SIMULATED_RELEASE']:
            if not fired:event(kind)
            sample['kpa']=-65.
        return sample
    def still_holding(io,released=False):
        if kind=='may_hold' and released and io.plan['target']['detection_index']==0:
            event(kind)
            return
        return unclaim(io,released=released)
    def transfer(link,q):
        if len(link.session.taken)==2:
            if kind=='stale':
                event(kind)
                link.board.generation+=1
            if kind=='cancel':
                event(kind)
                link.stop.set()
            if kind in ('small_offset','hard_offset'):
                event(kind)
                q=list(q)
                q[0]+=np.deg2rad(.08 if kind=='small_offset' else 5.)
        return take(link,q)
    with patch.object(job,'prepare',preparation),patch.object(roll.RollingLink,'solve_next',solve_c), \
            patch.object(job.SimulatedIO,'pressure',reading),patch.object(job.SimulatedIO,'unclaim',still_holding), \
            patch.object(roll.RollingLink,'compare',rank),patch.object(roll.RollingLink,'take',transfer):
        yield fired


def exercise(root, kinds):
    pool=[]
    rows=[]
    try:
        for kind in kinds:
            folder=root/kind
            folder.mkdir(parents=True)
            print('start',kind,flush=True)
            with inject(kind) as fired:
                chain6.group(folder,'synthetic-3','layered-r6.json',pool)
            file=folder/'synthetic-3-timeline.json'
            file.with_suffix('.sha256').write_text(chain6.SEALED.pop(file)+'\n')
            data=read(file)
            events=data['events']
            a,b=events[:2]
            assert fired and a['link']['route']=='DIRECT' and a['link']['executed']
            assert a['simulation']['ended_at'] and not a['simulation']['may_hold']
            if kind in ('height','reobserve','timeout','no_solution','slow_direct'):
                assert b['link']['route']=='RETURN' and not b['simulation']['ended_at']
                np.testing.assert_allclose(b['simulation']['q_end'],b['anchor'],atol=1e-7,rtol=0)
            if kind in ('height','reobserve'):
                assert fired[0]=='prediction' and not b['link'].get('preplan_started')
                assert all(not e.get('simulation') for e in events[2:])
            if kind in ('stale','cancel','pressure','may_hold','hard_offset'):
                assert len(events)==2 and not b['link'].get('executed')
                assert data['stop']=='SIMULATION_STOP_NO_REGRIP'
            if kind in ('pressure','may_hold'):
                assert b['simulation']['state']!='COMPLETE' and 'taken_after' not in b
                if kind=='pressure':assert not b['simulation']['pressure']['released']
                if kind=='may_hold':assert b['simulation']['may_hold']
            if kind in ('small_offset','slow_direct'):
                assert b['link'].get('approach_replan_s')
                if len(events)==3:
                    c=events[2]
                    assert c['simulation']['authorized'] and not c['simulation']['may_hold']
                    assert all(value=='PASS' for _,value in c['stages'])
            rows.append(dict(kind=kind,injections=fired,stop=data['stop'][:240],a=a['link']['route'],b=b['link']['route'],
                state=b['simulation']['state'],may_hold=b['simulation']['may_hold'],
                pressure_released=b['simulation']['pressure']['released'],
                reason=b['link'].get('discard'),error=a.get('error','')[:320],n=len(events),
                fallback=b['link'].get('fallback'),share=b['link'].get('share'),
                corrected_s=b['link'].get('approach_replan_s'),raw=str(file)))
            save(root/'summary.json',rows)
    finally:
        for worker in pool:
            worker.close()
            worker.wait_closed(60.)

if __name__=='__main__':
    root=Path(sys.argv[1]).resolve()
    assert root.is_relative_to(Path('outputs').resolve())
    exercise(root,sys.argv[2:] or FAULTS)
