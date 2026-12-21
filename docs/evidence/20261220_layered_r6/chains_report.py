"""Read sealed outputs only after the isolated decisions. Never imported by the planner."""
from collections import Counter
from hashlib import sha256
from pathlib import Path
from statistics import median
import sys
import numpy as np

from audit import quality
from replay import read, save

GROUPS=['e324c69d-0','b3107332-1','6264ddda-0','53f19ce0-2','synthetic-3']
HERE=Path(__file__).resolve().parent


def group(folder,key):
    file=folder/(key+'-timeline.json')
    checksum=sha256(file.read_bytes()).hexdigest()
    assert checksum==file.with_suffix('.sha256').read_text().strip()
    timeline=read(file)
    totals=Counter()
    actions=[]
    failures=[]
    previous=None
    between_rejections=0.
    for e in timeline['events']:
        if e['status']!='PLAN_READY':
            failures.append(dict(key=e['key'],reason=e.get('error','')[:200],wall_s=e['elapsed_s']))
            totals['rejected_wall_s']+=e['elapsed_s']
            between_rejections+=e['elapsed_s']
            continue
        child=bool(previous and previous['link'].get('executed'))
        result=quality(folder/e['key'],e)
        link=e['link']
        motion=e['executed_motion']
        sim=e['simulation']
        assert result['segments_s']==motion
        scene=read(folder/e['key']/'plan/native-scene.json')
        world={x['id'] for x in scene['world']}
        assert not world.intersection(e['taken_before'])
        assert len(e['taken_before'])+1==len(e['taken_after'])
        assert e['taken_after'][-1:] and set(e['taken_before'])<set(e['taken_after'])
        if previous:
            np.testing.assert_allclose(e['q_start'],previous['simulation']['q_end'],atol=1e-7,rtol=0)
        if child:
            old=previous['link']
            assert e['task']==previous['task'] and e['taken_before']==previous['taken_after']
            assert old['share']['limit_s']==20/old['share']['denominator']==e['budget']
            assert old['share']['used_s']<=e['budget']
            assert {'approach','contact'}<=set(old['condition']['stages_with_previous_drop'])
            assert old['gate']['checks'][-1]['remaining_s']==0
            assert old['committed_s']<=old['promoted_s']
            if link.get('preplan_started'):
                assert old['promoted_s']<=link['preplan_started']
            assert list(e['anchor'])==list(previous['anchor'])
        else:
            totals['head_wall_s']+=e['planning_s']
        if link['route']=='DIRECT':
            assert link['executed'] and 'return_empty' not in motion and sim['ended_at']
            assert link['comparison']['saving_s']>0
            assert link['preplan_finished']<=link['decision_s']
        else:
            np.testing.assert_allclose(sim['q_end'],e['anchor'],atol=1e-7,rtol=0)
        ticks=sum(s.startswith('WAIT_NEXT') for s in sim['states'])
        if not link.get('preplan_started'):
            assert ticks==link['wait_plan_s']==0 and not link.get('handover_feedback_s')
        uncovered=max(0.,link.get('preplan_wall_s',link.get('eligibility_s',0.))-
                      link['overlap_wall_s']-link.get('post_return_wait_s',0.))
        totals.update(motion_s=sum(motion.values()),virtual_s=e['total_virtual_s'],
                      feedback_s=e['feedback_virtual_s'],lift_s=e['lift_virtual_s'],
                      clear_s=link['gate']['wait_before_grip_s'],wait_plan_s=link['wait_plan_s'],
                      overlap_s=link['overlap_wall_s'],lookahead_uncovered_s=uncovered,
                      switch_ticks=ticks,direct=int(link['route']=='DIRECT'),returns=int('return_empty' in motion))
        actions.append(dict(key=e['key'],frame=Path(e['task']).name[:8],target=e['target'],cups=e['seals'],
            receiver=result['receiver'],gap_mm=result['gap_mm'],height_mm=e['request_mm'],route=link['route'],
            current_world=scene['scene_fingerprint'],taken=len(e['taken_after']),motion=motion,
            virtual_s=e['total_virtual_s'],feedback_s=e['feedback_virtual_s'],ticks=ticks,
            settle_s=link.get('handover_feedback_s'),eligibility_s=link.get('eligibility_s'),share=link.get('share'),
            predicted_saving_s=link.get('comparison',{}).get('saving_s'),why=link.get('discard'),
            previous_obstacle=(link.get('condition') or {}).get('stages_with_previous_drop'),
            rejected_since_previous_s=between_rejections,head_s=0. if child else e['planning_s'],
            release_s=sim['release_s'],end_s=e['actual_end_s'],uncovered_s=uncovered,
            access=e.get('access',[]),start=e['q_start'],end=sim['q_end'],clear=link['gate']['wait_before_grip_s']))
        previous=e
        between_rejections=0.
    assert not previous or previous['link']['route']=='RETURN'
    totals['uncovered_wall_s']=totals['head_wall_s']+totals['lookahead_uncovered_s']+totals['rejected_wall_s']
    totals['cadence_s']=totals['virtual_s']+totals['uncovered_wall_s']
    return dict(path=str(file),sha256=checksum,stop=timeline['stop'],actions=actions,failures=failures,
                refreshes=timeline['refreshes'],totals=dict(totals))


def compare(rolling,control):
    a,b=rolling['actions'],control['actions']
    same=lambda rows:[(x['frame'],x['target'],x['cups'],x['height_mm'],x['receiver']) for x in rows]
    equal=same(a)==same(b)
    pairs=[]
    if equal:
        for i,(x,y) in enumerate(zip(a,b)):
            if x['route']!='DIRECT':continue
            def between(rows):
                return sum(rows[i]['motion'].get(k,0.) for k in ('withdraw','return_empty'))+rows[i+1]['motion']['approach']
            def pair(rows):
                # Two-box motion only reported where the successor actually returns.
                return sum(sum(r['motion'].values()) for r in rows[i:i+2]) if 'return_empty' in rows[i+1]['motion'] else None
            def remaining(rows):
                # Absolute virtual clock, from the common release through B.
                return rows[i+1]['end_s']-rows[i]['release_s']
            def actual(rows):
                nxt=rows[i+1]
                return remaining(rows)+nxt['rejected_since_previous_s']+nxt['head_s']+nxt['uncovered_s']
            def suffix(rows):
                return sum(v for k,v in rows[i+1]['motion'].items() if k!='approach')
            chained=(i>0 and a[i-1]['route']=='DIRECT') or a[i+1]['route']=='DIRECT'
            pairs.append(dict(pair=[x['frame'],x['target'],a[i+1]['target']],
                between_s=[between(b),between(a)],pair_motion_s=[pair(b),pair(a)],
                estimate_s=x['predicted_saving_s'],observed_virtual_delta_s=remaining(b)-remaining(a),
                observed_cadence_delta_s=None if chained else actual(b)-actual(a),
                observed_suffix_delta_s=None if chained else suffix(b)-suffix(a),
                attribution='CHAIN_ONLY' if chained else
                            'INDEPENDENT_CONTROL_MAY_RESELECT_SUFFIX'))
    delta={k:control['totals'].get(k,0.)-rolling['totals'].get(k,0.) for k in
           ('cadence_s','virtual_s','uncovered_wall_s','motion_s','feedback_s','switch_ticks','lift_s')}
    return dict(comparable=equal,delta=delta,pairs=pairs)


def main(root, repeats):
    out={}
    for key in GROUPS:
        rows=[]
        for i in range(-1,repeats):
            if i<0:
                roll=root/('three' if key=='synthetic-3' else 'blind')/'0/r6'
                back=root/'control/0/r6-return'
            else:
                roll,back=(root/'warm'/str(i)/v for v in ('r6','r6-return'))
            a,b=group(roll,key),group(back,key)
            c=compare(a,b)
            if key=='6264ddda-0':
                assert all(abs(c['delta'][k])<1e-7 for k in ('virtual_s','feedback_s','motion_s','lift_s'))
                assert all(t['totals']['switch_ticks']==0 for t in (a,b))
                assert [x['height_mm'] for x in a['actions']]==[300,645] and 'withdraw' in a['actions'][1]['motion']
                for x,y in zip(read(Path(a['path']))['events'],read(Path(b['path']))['events']):
                    for field in ('states','valves','release_sent','release_confirmed','may_hold'):
                        assert x['simulation'][field]==y['simulation'][field]
                    def operations(row):
                        return [{k:v for k,v in e.items() if k!='geometry_cache'} for e in row['board_events']]
                    assert operations(x)==operations(y)
                    assert x['feedback_virtual_s']==y['feedback_virtual_s']
                    assert not x['link'].get('preplan_started') and not x['link'].get('wait_plan_s')
                c['identical_board_operations_and_state_sequences']=True
            rows.append(dict(trial=i,rolling=a,control=b,comparison=c))
        out[key]=rows
        print(key,[(r['comparison']['comparable'],r['rolling']['totals']['direct'],
                    round(r['comparison']['delta']['cadence_s'],3)) for r in rows])
    out['initial_height_only']=group(root/'blind/0/r6','synthetic-3')
    save(HERE/'chains.json',out)

if __name__=='__main__':
    main(Path(sys.argv[1]),int(sys.argv[2]))
