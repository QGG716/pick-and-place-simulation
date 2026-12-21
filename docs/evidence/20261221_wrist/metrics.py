"""Compact human-readable projections of the validated plan and search ledgers."""
import json
from pathlib import Path
import sys

data=json.loads(Path(sys.argv[1]).read_text())
names=dict(evening1='晚 1',evening0='晚 0',afternoon1='午 1',afternoon0='午 0',upper='顶层',third='三层队列',
           third0='三层 0',third1='三层 1',predicted='预测 1',fourth='四层右',fifth='五层中')
groups=dict(field='现场',base='基线',clean='基线',final='改后',straight='无提前转腕',generic='无经验')
labels=dict(pair1='接续 0→1 串行',next5='五层右接续',alt4='四层右另帧',minusZ='午 0 反例')


def title(k):
    if k in labels:return labels[k]
    if '/' not in k:return k
    group,name=k.split('/')
    return names[name]+' '+groups.get(group,group.upper())


def num(x):
    return '—' if x is None else f'{x:.2f}'


def angles(q):
    return ' / '.join(f'{x:.2f}' for x in q)


def joint(p,k):
    return angles(p[k]['joints_deg'][3:])


print('''# 原帧逐箱数据

现场取自原计划，基线取自 f980184f。改后为合并开关的离线复现。P0、P1、P2 与对照组分别运行。每行对应一次独立记录，同一任务的不同组不可相加当作一次搜索。

## 通过完整审计的运动

行程与吸具旋转单位为度，按发送点逐段累加。J5 范围取全程最小和最大值。外拉列为换向前规划器记录的脱垛路径总长，含上升或侧移分量。ZX 的两段合并计长。放点取放区坐标或横带箱底中心，非偏置后的 TCP。单位均为 mm。全段列包含空返，5 段含直退。每条的实际目标、直线部分、运动和审计明细见 [results.json](results.json)。

|样本|抓面、长边、杯数|接近 J4 / J5 / J6|整箱 J4 / J5 / J6|整箱 J5 范围|吸具接近 / 整箱|脱垛总长 / 设定抬升|放点与 XY|全段|运动 s|
|---|---|---|---|---|---|---|---|---|---:|''')
for k,v in data.items():
    p=v.get('plan')
    if not p:continue
    belt=p['receiver'].replace('layout_part_','').replace('longitudinal','纵')
    face='正' if p['face']=='front' else '顶'
    lift='ZX' if p['rise_setting_m'] is None else str(round(p['rise_setting_m']*1000))
    point=' / '.join(f'{x*1000:g}' for x in p['release_xy_m'])
    path='侧移 ' if p['profile']=='SIDE_OUTWARD' else ''
    print(f"|{title(k)}|{face} {p['axis']} × {p['seals']}|{joint(p,'approach')}|{joint(p,'full')}|{angles(p['full']['j5_range_deg'])}|"
          f"{p['approach']['tcp_rotation_deg']:.2f} / {p['full']['tcp_rotation_deg']:.2f}|{path}{p['turn']['pull_m']*1000:.1f} / {lift}|"
          f"{belt} {point}|{len(p['sent_path_pass'])} PASS|{p['duration_s']:.3f}|")
print('''
## 搜索与墙钟

时间均为秒。现场感知为驻留观测 build_s，基线与改后为冻结帧加载及建场总计，不含重新识别。预热另列，现场常驻进程和独立接续缺独立预热数据。现场从分层准备事件计至规划或拒绝，下午旧版从感知事件起算。重放取 entry_to_return_s，接续取含交接和核验的 elapsed_s。队列内两个目标共享同一次墙钟。横线表示未记录。

初值列为接近 / 账本全部批处理 IK 初值。派发列为进入完整规划的不同抓姿数。分支列为开始完整规划链的次数 / 实际接触 LIN 请求次数，旧版未记链数。脱垛列计原生 LIN 请求，单请求内降速不另计。放点列为不同落点 / 抓放组合 / 实际检查次数。四项分时依次为生成、密封、预检、完整派发，含并行工作，阶段之和不等于端到端耗时。

|样本|号|结果|抓姿|初值|派发|分支|脱垛|放点|生成 / 密封 / 预检 / 派发|预热|感知或加载|规划墙钟|
|---|---:|---|---:|---|---:|---|---:|---|---|---:|---:|---:|''')
for k,v in data.items():
    if k=='left5':continue
    for i,x in sorted((v.get('search') or {'—':None}).items()):
        passed='通过' if v.get('plan') else '拒绝'
        cost=v.get('wall_s',v.get('check',{}).get('elapsed_s'))
        m=('|'.join(['—']*7) if not x else
           f"{len(x['candidates'])}|{x['approach_seeds']} / {x['all_batched_ik_seeds']}|{x['full_dispatches']}|"
           f"{x['complete_chain_starts'] if x['complete_chain_starts'] is not None else '—'} / {x['contact_lin_attempts']}|"
           f"{len(x['detach_lin_attempts'])}|{len(x['points'])} / {x['combinations']} / {x['point_visits']}|"+
           ' / '.join(f"{x['times_s'][n]:.3f}" for n in ('direct','seal','precheck','full')))
        print(f"|{title(k)}|{i}|{passed}|{m}|{num(v.get('warm_s'))}|{num(v.get('frozen_load_s',v.get('observation_build_s')))}|{num(cost)}|")
