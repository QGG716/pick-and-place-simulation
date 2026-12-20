"""Supplement the single-target audits with an actual 6264 continuous withdrawal."""
import argparse
from pathlib import Path
from unittest.mock import patch
from audit import group_audits, quality
from measure import observe
import linked
from replay import read, save


def run(root):
    key='6264ddda-0'
    pool=[]
    rows={}
    original=linked.one

    def instrument(case,*args,**kwargs):
        with observe(case):
            return original(case,*args,**kwargs)

    try:
        for mode,reference in [('off','return'),('r5','linked')]:
            out=root/'withdrawal'/mode
            out.mkdir(parents=True)
            with patch.object(linked,'one',instrument):
                linked.group(out,key,root/'return',pool,baseline=mode=='off')
            current=read(out/(key+'-timeline.json'))['events']
            control=read(root/reference/(key+'-timeline.json'))['events']
            assert len(current)==len(control)==2
            for case,old in zip(current,control):
                for item in ('target','sha256','q_start','request_mm','budget','seals','status','stages'):
                    assert case[item]==old[item],(mode,item)
                assert case['status']=='PLAN_READY'
            b=current[1]
            q=quality(out/b['key'],b)
            assert q['receiver']=='layout_part_387' and abs(q['withdrawal']['withdrawal_mm']-60.)<.1
            audit=group_audits(b['work']['audit'])
            assert audit['withdraw']['dispatch']==audit['withdraw']['complete']>0
            assert not audit['withdraw']['incomplete']
            rows[mode]=dict(key=b['key'],audit=audit,withdrawal=q['withdrawal'],stages=b['stages'],
                physical_acceptance=b['physical_acceptance'])
            print(mode,dict(audit['withdraw']),flush=True)
    finally:
        for worker in pool:
            worker.close()
            worker.wait_closed(60.)
    save(root/'withdrawal.json',rows)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('root',type=Path)
    root=p.parse_args().root.resolve()
    assert root.is_relative_to(Path('outputs').resolve())
    run(root)
