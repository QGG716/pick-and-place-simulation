"""Compare full sweep evidence before/after the local immutable-envelope cache."""
import json
from pathlib import Path
from statistics import median
from replay import cases,read,save
rows=[]
for c in cases():
 a=read(Path('outputs/layered-r2-belts')/c['key']/'result.json')
 b=read(Path('outputs/layered-r2-verified')/c['key']/'result.json')
 old=[e for e in a.get('board_events',[]) if 'status' in e]
 new=[e for e in b.get('board_events',[]) if 'status' in e]
 assert old==[{k:v for k,v in e.items() if k!='geometry_cache'} for e in new],c['key']
 if old:rows.append(dict(key=c['key'],before_s=a['preparation_s'],after_s=b['preparation_s'],
                         cache=[e['geometry_cache'] for e in new],same_verdict_and_evidence=True))
result=dict(rows=rows,before_median_s=median(r['before_s'] for r in rows),after_median_s=median(r['after_s'] for r in rows),
            basis='SAME_INPUT_PREPARATION_WALL_TIME_ONE_RUN_EACH_NOT_A_BENCHMARK_OR_REAL_LIFT_SPEED')
save(Path(__file__).parent/'preparation_cache.json',result)
print(result['before_median_s'],result['after_median_s'])
