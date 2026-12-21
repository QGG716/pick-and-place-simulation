"""Render the comparison tables and a content-addressed index, after all runs."""
from collections import Counter
from hashlib import sha256
from pathlib import Path
from statistics import median
import sys

from make_variant import FLAGS,MODES
from replay import read,save
from chains_report import GROUPS
HERE=Path(__file__).resolve().parent


def index(root):
    records={}
    variants={}
    cfg=Path('outputs/workbench')
    baseline=read(cfg/'layered-r5.json')
    for mode,expected in MODES.items():
        file=cfg/('layered-'+mode+'.json')
        data=read(file)
        flags={flag:data['layered_pick'].pop(flag) for flag in FLAGS}
        assert data==baseline and tuple(flags.values())==expected
        variants[mode]=dict(flags=flags,sha256=sha256(file.read_bytes()).hexdigest())
    save(HERE/'variants.json',dict(variants=variants,r5=sha256((cfg/'layered-r5.json').read_bytes()).hexdigest()))
    for part in ('base','profile','study','timing','blind','three','control','warm','faults','background','withdraw','withdraw-verified','strict','permit-recheck','permit-interrupted'):
        for name in ('*/result.json','*-timeline.json','spans.json'):
            for f in sorted((root/part).rglob(name)):
                records[str(f.relative_to(root))]=sha256(f.read_bytes()).hexdigest()
    save(HERE/'raw-index.json',dict(root=str(root.resolve()),files=records))
    for source,target in [('viewer-check.json','viewer-check.json'),('regression.log','regression.txt'),
            ('new-tests.log','new-tests.txt'),('viewer-tests.log','viewer-tests.txt'),('faults/summary.json','faults.json'),
            ('warm/barrier.json','barrier.json'),('withdraw-verified/summary.json','withdraw.json'),('permit-recheck/summary.json','permit-recheck.json')]:
        final=root/source.replace('.log','-final.log') if source.endswith('.log') else None
        path=final if final and final.is_file() else root/source
        (HERE/target).write_bytes(path.read_bytes())


def num(v):
    if isinstance(v,float):return f'{v:.3f}'
    return str(v)


def main(root):
    index(root)
    chains=read(HERE/'chains.json')
    study=read(HERE/'study.json')
    timing=read(HERE/'timing.json')
    profile=read(HERE/'profile.json')
    old,new=(read(HERE/('positions-'+k+'.json')) for k in ('base','r6'))
    out=[]
    def text(s):out.extend((s,''))
    def table(labels,rows):
        out.append('| '+' | '.join(labels)+' |')
        out.append('|'+'---|'*len(labels))
        for row in rows:out.append('| '+' | '.join(num(x) for x in row)+' |')
        out.append('')
    text('# 第六轮离线实测表')
    text('时间单位为秒。初测和预热轮分开保留。节省为同轮强制空返减滚动，正数表示滚动较快。每组统计实际执行段，三箱只计一次中间箱。')
    text('## 连续组')
    overall=[]
    detail=[]
    for k in GROUPS:
        rows=chains[k]
        valid=[r for r in rows[1:] if r['comparison']['comparable']]
        def stat(side,field,fn=median):
            return fn(r[side]['totals'][field] for r in valid) if valid else '—'
        gains=[r['comparison']['delta']['cadence_s'] for r in valid]
        overall.append([k,len(valid),stat('control','cadence_s'),stat('rolling','cadence_s'),
            median(gains) if gains else '—',stat('control','cadence_s',max),stat('rolling','cadence_s',max),
            stat('rolling','direct'),stat('rolling','returns')])
        for r in rows:
            a,b=r['control']['totals'],r['rolling']['totals']
            detail.append([k,'初测' if r['trial']<0 else r['trial']+1,
                *[f"{a[t]:.3f} / {b[t]:.3f}" for t in ('motion_s','virtual_s','uncovered_wall_s','feedback_s','lift_s','cadence_s')],
                r['comparison']['delta']['cadence_s'] if r['comparison']['comparable'] else '集合变化'])
    table(['组','配对轮数','空返中位','滚动中位','配对节省中位','空返最慢','滚动最慢','直达次数','空返次数'],overall)
    text('每格左侧为强制空返，右侧为滚动。未覆盖墙钟计入首箱及重新起算的准备和规划、明确拒绝项及未被运动覆盖的预测。')
    table(['组','轮次','运动','虚拟执行','未覆盖墙钟','板卡反馈','升降','完整节拍','节省'],detail)
    text('### 初测路线与预测偏差')
    text('预测以复用当前后箱轨迹为条件。独立控制组可以重新选择姿态，包含重新准备。虚拟执行差额包括反馈，故与选路下界有差异。三箱首尾互相影响，两次选择只在整组核对。')
    pairs=[]
    for k in GROUPS:
        for r in chains[k][0]['comparison']['pairs']:
            chain=r['attribution']=='CHAIN_ONLY'
            obs=r['observed_cadence_delta_s']
            pairs.append([k,' → '.join(map(str,r['pair'][1:])),*r['between_s'],
                          '整组核对' if chain else ' / '.join(num(v) for v in r['pair_motion_s']),
                          r['estimate_s'],'—' if chain else r['observed_suffix_delta_s'],
                          '—' if chain else r['observed_virtual_delta_s'],'—' if chain else obs,
                          '—' if chain else obs-r['estimate_s']])
    table(['组','箱对','空返箱间运动','直达箱间运动','整对运动','预期节省下界','独立对照后段差','虚拟差额','实测剩余节拍差','差额减预测'],pairs)
    text('后段差为后箱除接近外的实际运动差，负值表示独立空返对照的后段更短。剩余节拍从 A 确认释放至 B 返回，包含期间新发生的拒绝、准备与未覆盖计算。无直退的两组历史箱对可以这样一一核对。估算对照只重算到同一接近终点，实际对照会独立选姿。')
    text('## 故障注入与回退')
    rows=[]
    for r in read(HERE/'faults.json'):
        action='安全停止' if r['stop']=='SIMULATION_STOP_NO_REGRIP' else '空返' if r['b']=='RETURN' else '直达'
        rows.append([r['kind'],action,'是' if r['n']==3 and r['stop']=='ALL_VISIBLE_TARGETS_ATTEMPTED' else '否',
            r['corrected_s'] or '—',r['share']['used_s'] if r.get('share') else '—',
            r['error'] or r['reason'] or r['fallback'] or r['stop']])
    table(['注入','B 后处理','完成 C','重算 s','C 已用份额 s','原因或结果'],rows)
    text('空返后接近复审与小偏差修正均沿用原 C 的 20 秒份额。强制换高、重拍、超时和无解属于注入，不代表原生求解在该场景发生了这些故障。')
    text('## 原帧独立规划')
    cols=[]
    for k,data in study.items():
        t=data['totals']
        m=t['times']
        cols.append([k,t['success'],t['upper'],t['all_elapsed'],m['full_plan'],m['motion_plan'],m['command'],
                     m['wait'],t['audited'],t['groups']['sent']['dispatch'],t['groups']['auxiliary']['dispatch'],
                     t['groups']['precheck']['dispatch'],t['hash_cpu'] if k!='r5' else '未采'])
    table(['配置','通过','上层','全部目标耗时','成功准备至就绪','运动规划','模拟运动','前台审计等待','含辅助审计','发送审计','脱垛辅助','末边预检','摘要线程 CPU'],cols)
    t=read(HERE/'background.json')['totals']
    rec=t['groups']['record']
    text(f"另做全后台复核，{rec['dispatch']} 项中 {rec['complete']} 项完成，复用 {rec['reused']} 块、{rec['reused_edges']:,} 条采样边。仅记录复核对前台的直接阻塞为 {rec['wait_s']:.3f} 秒。该轮摘要线程 CPU 为 {t['hash_cpu']:.3f} 秒。已复用部分与第五轮数量相同。")
    text('### 逐箱结果')
    entries=[]
    for key,r in study['r6']['rows'].items():
        q=r['quality']
        before=study['r5']['rows'][key]
        v=r['counts']
        gap=q.get('gap_mm')
        if gap is None and q.get('longitudinal'):gap=q['longitudinal']['envelope_to_inclined_cad_mm']
        label='纵带' if q.get('receiver')=='LONGITUDINAL' else (q.get('receiver') or '—').split('_')[-1]
        entries.append([key,{'top':'顶','front':'正'}.get(q.get('face'),'待重测' if q.get('refresh') else '支撑碰撞'),
            q.get('cups','—'),label,gap if gap is not None else '—',before['clock']['motion_plan'],r['clock']['motion_plan'],
            r['clock']['wait'],v['audits'],v['poses'],v['releases'],v['combinations'],
            old[key]['calls'],old[key]['distinct'],new[key]['calls'],new[key].get('before_registration',0)])
    text('纵带为名义包络竖直下移到首次接触的估算。横带为测量箱底至带面的距离。位姿统计的原始值见独立跟踪记录。')
    table(['目标','抓面','盘','接收带','间距 mm','R5 规划','R6 规划','R6 等审计','审计','姿态','点','组合','旧解析次数','旧去重','新解析次数','新登记前'],entries)
    text('## 主要耗时')
    hot=[]
    for r in sorted((r for r in study['r5']['rows'].values() if r['status']=='PLAN_READY'),key=lambda r:-r['clock']['motion_plan'])[:5]:
        key=r['key']
        p=profile[key]
        n=Counter(p['native_s'])
        hot.append([key,r['clock']['motion_plan'],p['precheck_s'],n['approach']+n['approach_via_or_ompl'],n['contact'],
                    n['detach'],n['transfer_line'],n['return_line'],n['audit'],p['audit_wall_wait_s']])
    text('按同机 R5 的运动规划墙钟排序。预检和等待来自单独插桩轮次。其余阶段是原生工作进程内部时间之和，含重叠，不可相加为墙钟。')
    table(['目标','R5 墙钟','预检','接近','接触','脱垛','转运线','空返线','审计进程合计','审计等待'],hot)
    text('### 预热交错对照')
    warm=[]
    for name,group in [('五箱顶吸','focus'),('重点八箱','totals')]:
        for mode in ('r6-strict','r6'):
            for metric in ('motion_plan','full_plan','wait'):
                values=[r[group]['times'][metric] for r in timing[mode][1:]]
                warm.append([name,mode,metric,*values,median(values),max(values),sum(r[group]['success'] for r in timing[mode][1:])])
    table(['集合','开关','指标','第一轮','第二轮','第三轮','中位','最慢','累计成功'],warm)
    text('两组都开启严格登记。r6 另开同一释放点并行检查。motion_plan 为运动规划，full_plan 包含准备，wait 为前台等待审计。每轮按目标交错换序，热身记录不计入表中。')
    strict=read(HERE/'strict.json')
    rows=[]
    for mode in ('r6-fast','r6'):
        for metric in ('motion_plan','full_plan','direct','wait'):
            trials=strict[mode][1:]
            values=[r['focus']['times'][metric] for r in trials]
            rows.append([mode,metric,*values,median(values),max(values),sum(r['focus']['success'] for r in trials)])
    text('### 严格登记单独开关')
    text('同样开启首释放点并行检查。五箱顶吸交错复测，r6-fast 使用旧选点，r6 使用严格登记。direct 为纯几何选姿墙钟。')
    table(['配置','指标','第一轮','第二轮','第三轮','中位','最慢','累计成功'],rows)
    (HERE/'report.md').write_text('\n'.join(out).rstrip()+'\n')


if __name__=='__main__':
    main(Path(sys.argv[1]))
