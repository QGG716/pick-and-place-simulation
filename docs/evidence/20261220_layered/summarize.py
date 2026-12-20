"""Audit R2 paired inputs and complete simulated cycles; write portable tables."""
import importlib.util
from collections import Counter
from pathlib import Path
import numpy as np
from replay import cases,read,save
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
spec=importlib.util.spec_from_file_location('round_one_summary',HERE.parent/'20261219_layered/summarize.py')
old=importlib.util.module_from_spec(spec);spec.loader.exec_module(old)

def compact(root,d):
    r=old.layered(root/'plan',d)
    r.update(old.pick(d,'height','layer_preparation','preparation_virtual_s','lift_motion_virtual_s','settle_wait_virtual_s',
                      'motion_budget_s','motion_budget_start_s','motion_deadline_s','motion_planning_s','total_wall_s',
                      'total_virtual_s','serial_cycle_estimate_s','q_start','chain_start_source','disabled_switches'))
    if d['status']=='PLAN_READY':r['outcome']='COMPLETE'
    elif 'SWEEP_' in d.get('error',''):r['outcome']='LIFT_REJECTED'
    elif not r['candidates']:r['outcome']='NOT_SEARCHED'
    elif d.get('error','').startswith('PlanningBudgetExhausted:'):r['outcome']='BUDGET_STOP'
    else:r['outcome']='CANDIDATES_EXHAUSTED'
    if 'motion_deadline_s' in d:
        assert abs((d['motion_deadline_s']-d['motion_budget_start_s'])-d['budget'])<.03
    return r

def main():
    rows=[]
    for c in cases():
        key=c['key'];p=ROOT/'outputs/layered-r2-verified'/key
        d=read(p/'result.json');a=read(ROOT/'outputs/layered'/key/'result.json');b=read(ROOT/'outputs/base'/key/'result.json')
        for other in (a,b):
            for field in ('sha256','q_start','budget','target','queue','return_j1','frozen_lift'):
                assert d[field]==other[field],(key,field)
        row=dict(key=key,layer=d['height']['layer'],base=b['status'],first_round=a['status'],second_round=compact(p,d))
        rows.append(row)
    assert len(rows)==22
    upper=[r for r in rows if r['layer']=='UPPER'];lower=[r for r in rows if r['layer']=='LOWER']
    assert len(upper)==8 and all(r['second_round']['outcome']=='COMPLETE' for r in upper)
    counts={name:dict(Counter(r['second_round']['outcome'] for r in data)) for name,data in [('upper',upper),('lower',lower)]}
    table=['# 22 箱同输入对照','', '| 任务-箱 | 层 | 基线 | 第一轮 | 第二轮 | 准备 / 运动规划 s | 原预算 s | 第二轮停止依据 |', '|---|---|---|---|---|---|---|---|']
    for r in rows:
        x=r['second_round'];reason=old.simple_pair(x.get('error','')).replace('|','/').replace('\n',' ')[:300]
        timing=f"{x.get('preparation_s',0):.2f} / {x.get('motion_planning_s',0):.2f}"
        table.append(f"| {r['key']} | {r['layer']} | {r['base']} | {r['first_round']} | {x['outcome']} | {timing} | {x.get('motion_budget_s','—')} | {reason} |")
    (HERE/'cartons.md').write_text('\n'.join(table)+'\n')
    chain=[];ct=['# 连续离线作业逐层表','','固定历史首帧，只按新模拟成功取箱移除目标与既有预测规则允许移除的对象。接收区清空为假设。下一箱用上一新方案模拟终点，非历史下一轮起点。新层批首 90 s、批内 20 s，分别除以当前层队列箱数。单箱规划失败会按序尝试本层下一箱，失败箱不假装已移走。','', '| 组/目标 | 层 | 沿用 | 读数初值→目标 mm | 本箱升降次数 | 准备 s | 升降 / 停稳（模拟 s） | 规划 / 原预算 s | 串行周期估计 s | 起点来源 | 结果 |', '|---|---|---|---|---|---|---|---|---|---|---|']
    for f in sorted((ROOT/'outputs/layered-r2-chain').glob('*-timeline.json')):
        t=read(f);prior=None;last_success=None;heights={};entries=[]
        for d in t['events']:
            p=ROOT/'outputs/layered-r2-chain'/d['key'];r=compact(p,d)
            if last_success is not None:
                assert d['chain_start_source']=='PREVIOUS_NEW_PLAN_END'
                np.testing.assert_allclose(d['q_start'],last_success['simulation']['q_end'],rtol=0,atol=1e-10)
            l=d.get('layer_preparation') or {}
            if l and 'request_mm' in d:
                assert heights.setdefault(l['sequence'],d['request_mm'])==d['request_mm']
            moves=sum(e.get('kind')=='SIMULATED_MOVE' for e in d.get('board_events',[]))
            if l.get('reuse'):assert moves==0
            def num(k):return '—' if k not in d else f"{d[k]:.2f}"
            ct.append(f"| {d['key']} | {l.get('sequence','上层')} | {l.get('reuse','—')} | {d.get('initial_mm')}→{d.get('request_mm')} | {moves} | {num('preparation_s')} | {num('lift_motion_virtual_s')} / {num('settle_wait_virtual_s')} | {num('motion_planning_s')} / {d['budget']:.2f} | {num('serial_cycle_estimate_s')} | {'上一新终点' if prior else '历史首帧'} | {r['outcome']} |")
            entries.append(dict(key=d['key'],**r));prior=d
            if d['status']=='PLAN_READY':last_success=d
        chain.append(dict(group=f.stem,layers=t['layers'],entries=entries,simulated_lift_moves=t['simulated_lift_moves'],remaining=t['remaining'],stop=t.get('stop')))
    (HERE/'layers.md').write_text('\n'.join(ct)+'\n')
    extra={}
    for mode in ('layered-r2-preset','layered-r2-cap'):
        extra[mode]=[dict(key=read(f)['key'],**compact(f.parent,read(f))) for f in (ROOT/'outputs'/mode).glob('*/result.json')]
    result=dict(counts=counts,records=rows,continuous=chain,diagnostics=extra,physical_acceptance='NOT_RUN')
    save(HERE/'results.json',result)
    print(counts)
    for x in chain:print(x['group'],len(x['entries']),x['simulated_lift_moves'],[v['outcome'] for v in x['entries']])
if __name__=='__main__':main()
