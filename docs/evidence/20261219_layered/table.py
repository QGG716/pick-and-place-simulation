"""Create human-readable tables from the checked compact record."""
from summarize import read, HERE, simple_pair

data=read(HERE/'results.json')
mm=lambda v: '—' if v is None else f'{v*1000:.1f}'
label=lambda v:'顶' if v=='top' else '正'
belt=lambda v:'纵' if v=='longitudinal' else v[-3:]


def verdict(x):
    if 'choice' in x:
        a=x['choice']
        return f"{label(a['face'])}{a['seals']} → {belt(a['receiver'])}"
    msg=x.get('error','')
    if 'SWEEP_STACK_BLOCKED' in msg:
        a,b=x['board_events'][0]['pair']
        b=simple_pair(b).replace('rgbd_resting_support_','支撑').replace('_for_carton-',' / 箱').replace('rgbd_observed_','点云 ')
        return a[-3:]+' × '+b
    if 'PREPLAN_NOT_STARTED' in msg:return '批内剩余不足 5 s'
    if 'PlanningBudget' in msg:return '预算耗尽'
    if 'LAYERED_POLICY_EXHAUSTED' in msg:return '候选用尽'
    return msg[:65]


def process(x):
    if 'choice' not in x:
        return verdict(x)
    c=x['choice']
    return f"{label(c['face'])}{c['seals']} {c['direction']} → {belt(c['receiver'])}"


def candidate(v):
    tag={'CLEAR':'过','NOT_CONCLUSIVE':'未定','REJECTED':'拒','NOT_STARTED':'未检','STARTED':'中断'}
    return f"{label(v['face'])}{v['seals']} {v['direction']} {tag.get(v['screen'],v['screen'])}"


def points(x):
    return '、'.join(f"{belt(p['receiver'])}({p['xy'][0]*1000:.1f},{p['xy'][1]*1000:.1f})" for p in x['points'])


def surface(r):
    if not r.get('receivers'):return '—'
    b=r['receivers'][r.get('choice',{}).get('receiver','layout_part_356')]
    return ' / '.join(mm(b.get(key)) for key in ('requested_m','target_m','feedback_m'))


rows=data['records']
lines=['# 逐箱对照','',
       '同一作业内按记录的尝试顺序排列。任务号末位是检测编号，星号表示按批内下一箱的起点预规划。高度单位为 mm，时间单位为 s。正、顶后的数字是几何密封数。纵为纵带，356 和 387 为横带。成功要求全路径审计通过，新版还要求模拟作业完成。','',
       '测量差为连续作业所用最高实测角点减去分层高度。† 表示没有拟合顶面，直接用实测箱体最高角点。历史一栏只写被选中的箱，停机和跳过不能算实物成功。','',
       '| 作业 / 轮 | 任务-箱 | 顶 / 底 | 测量差 | 历史 | 预算 | 基线 | 用时 | 新版 | 用时 |',
       '|---|---|---:|---:|---|---:|---|---:|---|---:|']
for r in rows:
    h,a,b=r['height'],r['base'],r['layered']
    z=mm(h['top_m'])+('†' if h['source'].endswith('CORNER') else '')
    historical=r['historical']
    old={'COMPLETE':'流程完成','STOP_UNCONFIRMED':'停机未确认'}.get(historical.get('cycle_state'))
    if not old:
        old='未选中' if historical.get('historical_target') is None else '跳过' if historical.get('historical_target')!=r['target'] else '无完成记录'
    key=r['key']+('＊' if r['preplan'] else '')
    lines.append(f"| {r['job']} / {r['round']} | {key} | {z} / {mm(h['bottom_rest_m'])} | {mm(h['corner_minus_centre_m'])} | {old} | {r['budget']:.0f} | {verdict(a)} | {a['elapsed_s']:.2f} | {process(b)} | {b['time_to_plan_or_stop_s']:.2f} |")
lines+=['','## 新版预检和释放','',
        '姿态按稳定编号列出，长边方向带正负号。未检包含提前成功和提前终止。升降被拦时，括号内只列离线几何复算的密封数，无预检派发。顺序列是进入完整规划的编号，从 1 开始。','',
        '各点是带面 XY，纵带采用 TCP，横带采用实测箱底投影中心。未到位的清单是预选点。带面按请求、目标、反馈排列，未选带时列 356。两条带模拟上限分别为 78.90、78.84 mm。间隙取模拟松吸盘前的实测箱体最低角，纵带沿用旧规则。','',
        '| 任务-箱 | 姿态和预检 | 顺序 | 组合数 | 释放点 | 带面 | 间隙 |',
        '|---|---|---|---:|---|---|---:|']
for r in rows:
    b=r['layered']
    s='、'.join(candidate(v) for v in b['candidates']) or '（'+ '、'.join(label(v['face'])+str(v['cups']) for v in r['geometry_only'] if 'cups' in v)+'）'
    order=' → '.join(str(i+1) for i in b['planning_order']) or '—'
    lines.append(f"| {r['key']} | {s} | {order} | {len(b['combos'])} | {points(b) or '—'} | {surface(b)} | {mm(b.get('simulation',{}).get('gap_m'))} |")
lines+=['','## 已在目标高度的独立静态仿真','',
        '这三次没有升降动作，不能证明从记录高度可以升降，不并入前表。','',
        '| 任务-箱 | 预检 | 组合数 | 结果 | 耗时 s |','|---|---|---:|---|---:|']
for r in rows:
    x=r.get('separate_static_diagnostic')
    if x:
        lines.append(f"| {r['key']} | {'、'.join(candidate(v) for v in x['candidates'])} | {len(x['combos'])} | {process(x)} | {x['time_to_plan_or_stop_s']:.2f} |")
lines+=['','完整位姿、落点、升降事件、实测投影、历史压力摘要、模拟阀命令、分段审计、回退明细、逆解和路径记录数见 [results.json](results.json)。物理验收为 `NOT_RUN`。','']
(HERE/'cartons.md').write_text('\n'.join(lines))
