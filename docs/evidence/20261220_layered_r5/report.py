"""Render the compact JSON into the review tables. All durations are seconds."""
import json
from pathlib import Path
from statistics import median
import sys


def num(value,n=2):
    return '—' if value is None else f'{value:.{n}f}'


def span(row):
    return f"{num(row['median'],3)} / {num(row['worst'],3)}"


def table(out,headers,rows):
    out.append('| '+' | '.join(headers)+' |')
    out.append('|'+'---|'*len(headers))
    for values in rows:
        assert len(headers)==len(values)
        out.append('| '+' | '.join(map(str,values))+' |')
    out.append('')


def render(data):
    out=['# 第五轮离线复核数据','']
    names=dict(r4='第四轮',order='仅改序',compact='再加精简',full='第五轮全量计时',tuned='收窄摘要后',off='全部关闭')
    modes=list(names)
    main=data['main']
    totals=data['summary']
    common=data['common']
    def header(text):
        out.extend(['## '+text,''])
    def note(text):
        out.extend([text,''])
    def value(m,k):
        r=main[m][k]
        return r['times_s']['motion_plan'] if r['order'] else None
    header('主对照')
    note('本表每列使用相同的历史输入、起点、初始带高、请求带高和时间份额。连续组另计。运动规划为墙钟秒数，包含预检、完整规划和必要审计等待。')
    tab=[]
    for m in modes:
        a=totals[m]
        t=a['common']['timing']
        tab.append([names[m],a['all']['passed'],a['by_layer']['UPPER']['passed'],a['by_layer']['LOWER']['passed'],
                    num(t['motion_plan']['sum']),num(t['motion_plan']['median']),num(t['prepare']['sum']),
                    num(t['full_plan']['sum']),num(t['command']['sum'])])
    table(out,['模式','通过 / 22','上层 / 8','中下 / 14','规划合计','规划中位','准备合计','准备至计划就绪','模拟指令合计'],tab)
    note(f"合计及时长中位数仅取共同通过的 {len(common)} 箱。准备与运动规划分别计时，阶段间有嵌套，不累加审计进程耗时。")
    rows=[]
    for k,r in main['full'].items():
        q=r['quality']
        name='上' if r['layer']=='UPPER' else '中下'
        if 'cups' in q:
            face=('顶' if q['face']=='top' else '正')+str(q['cups'])
            belt=q['receiver'].split('_')[-1] if q['receiver']!='LONGITUDINAL' else '纵'
            xy=', '.join(num(x*1000,1) for x in q['release_xy'])
            gap=num(q['gap_mm'],2) if q['gap_mm'] is not None else '估 '+num((q.get('longitudinal') or {}).get('envelope_to_inclined_cad_mm'),1)
            tcp=', '.join(num(x[-1]*1000,1) for x in q['tcp'][:3])
            outcome='通过'
        else:
            face=belt=gap=xy=tcp='—'
            outcome='待重测' if q['refresh'] else '脱垛拒绝' if 'ALL_PROFILES_REJECTED' in q['error'] else '未通过'
        rows.append([k,name,outcome,face,tcp,belt,xy,gap,str(r['initial_mm'])+' → '+str(r['target_mm'] or '—'),
                     num(r['budget'],1)]+[num(value(m,k)) for m in modes])
    table(out,['目标','层','结果','吸面及盘数','抓取 TCP，mm','带','释放 XY，mm','落差或估算，mm','带高，mm','预算']+list(names.values()),rows)
    note('每行吸面、盘数、位姿和带面为第五轮结果。横带 XY 指实测箱底投影中心，纵带 XY 指 TCP。横带落差用实测箱体和反馈带面计算。纵带的“估”指释放包络保持姿态竖直下移，与名义斜带 CAD 包络首次接触的距离。它没有实物接收面认证。各版完整 4×4 变换、起始关节、八角点摘要、逐段审计、松吸与输入文件散列保存在 results.json。')
    slow=[]
    for m in modes[1:5]:
        items=[(k,value(m,k)-value('r4',k)) for k in common if value(m,k)>value('r4',k)]
        items.sort(key=lambda x:-x[1])
        slow.append([names[m],len(items),'、'.join(f'{k} +{v:.3f}' for k,v in items) or '无'])
    table(out,['同第四轮相比','变慢数','变慢目标及秒数，主轮单次'],slow)
    note('单次结果会受调度影响。精简组 17d0fe97-3 的主轮在 30 秒预算内未完成。该箱最终版的结果为脱垛拒绝。精简组另有独立复测，见后文。未观察到共同成功箱掉盘或改变落带。')
    note('第五轮全量计时对全部审计请求建摘要。最终版仅对可能匹配的转运分段建摘要，重新跑 22 箱，并在两箱上再核对后台复用。两列的抓姿、释放、发送轨迹和模拟结果均逐项复核。')
    header('5 箱改序')
    note('同机预热后各 3 轮，单元格为中位数 / 最慢值。改序列没有启用精简、批量扫掠或审计复用。')
    tab=[]
    for k in sorted(data['focus']['order']):
        def t(m):return data['focus'][m][k]['timing']['motion_plan']
        tab.append([k,main['full'][k]['quality']['cups'],span(t('r4')),span(t('order')),span(t('full')),
                    num(t('r4')['median']-t('order')['median'],3)])
    table(out,['目标','盘数','第四轮','仅改序','第五轮','仅改序节省'],tab)
    for mode in ('r4','order','full'):
        focus=data['focus'][mode]
        totals_by_trial=[sum(f['records'][i]['times_s']['motion_plan'] for f in focus.values()) for i in range(3)]
        note(f"{names[mode]} 5 箱每轮合计为 "+'、'.join(num(x,3) for x in totals_by_trial)+
            f" 秒，中位 {median(totals_by_trial):.3f} 秒，最慢 {max(totals_by_trial):.3f} 秒。")
    note('五箱改序后的共同顺序为登记首姿、预检、延后、登记后备、预检、派发后备。原生入口没有收到首姿的 Pilz 或 OMPL 规划请求。每箱只进入一次完整抓姿规划。')
    header('选姿和派发')
    tab=[]
    for m in modes:
        a=totals[m]['all']
        v=a['counts']
        w=a['work']
        tab.append([names[m],v['interval_loops'],v.get('mask_intersections','—'),v['unique_intervals'],v['scored'],
            v.get('unique_scored','—'),v['reach_checks'],w.get('solve',0),w.get('valid_cups_many',0),w.get('valid_cups',0),
            w['screen_candidate'],v['dispatch'],w['plan_candidate_segments'],v['ik_requests'],v['ik_seeds'],
            w['segment_detach'],v['releases'],v['combinations']])
    table(out,['模式','区间循环','位掩码交集','可行区间','评分入口','去重位置','解析判断','数值估算','网格批量','精确盘组','预检','抓姿派发','完整路径入口','IK 请求','种子','脱垛路径','实用点','组合'],tab)
    note('第四轮的区间循环为二维窗口组合。精简后按两根轴分别处理投影窗口，位掩码向量交集另计。评分入口包含被解析范围拒绝的项。去重位置按同箱、吸面、平移和完整朝向，取 7 位小数。独立追踪回放校验实际槽位、几何计数、TCP 和盘数。预登记搜索次数不等于完整抓姿数。')
    rows=[]
    for m in modes:
        v=totals[m]['common']['timing']
        rows.append([names[m]]+[num(v[k]['sum'],3) for k in ('direct','seal','precheck','endpoint_ik','full','wait','prepare','motion_plan')])
    table(out,['共同成功箱','几何选姿','精确密封','预检','端点 IK','完整路径规划','等待审计','准备','运动规划'],rows)
    note('端点 IK 计入相应的预检或规划，完整规划包含审计等待。等待为流水线取结果时实际阻塞的墙钟时间。脱垛路径按 plan_segment 的 detach 入口计，原生速度阶梯只改变内部尝试数。')
    header('发送轨迹与仅记录复核')
    stage_names={'approach':'接近','contact':'接触','detach_end_precheck':'脱垛末边预检','detach':'辅助脱垛直线',
                 'detach_transfer':'合并脱垛转运','withdraw':'退离','return_empty':'空返','record_only':'仅记录复核'}
    rows=[]
    for k,name in stage_names.items():
        for m in ('r4','full','tuned'):
            if m=='tuned' and k=='record_only':continue
            a=totals[m]['common']['audit'].get(k)
            if not a:continue
            rows.append([name,names[m],a['dispatch'],a['complete'],a['incomplete'],a['probe_states'],a['chunks'],
                a.get('rejected_chunks','—'),a['reused'],a['reused_edges'],num(a['thread_cpu_s'],3),num(a['wait_s'],3)])
    table(out,['阶段','模式','派发','回齐','未回齐','路径状态','分块','报告问题块','复用块','复用边','协调线程 CPU','等待墙钟'],rows)
    for m in modes:
        v=totals[m]
        note(f"{names[m]}全部 22 箱发送轨迹审计 {v['all']['counts']['audits']} 次，共同成功箱 {v['common']['counts']['audits']} 次。")
    note('派发按一次完整轨迹计，含参与淘汰的辅助脱垛直线。末边预检和仅记录复核单列。回齐表示所有分块有回复，碰撞拒绝可正常回齐。未回齐包括提前结束或取消。状态为提交的检查路径长度，邻接切片共享端点。协调线程 CPU 取 Python 的 thread_time，未计原生子进程 CPU。原生分块墙钟累计含排队与并行，原值另存。')
    a=totals['full']['common']['audit']['record_only']
    affected=[k for k in common if main['full'][k]['reuse']]
    note(f"仅记录复核复用了 {len(affected)} 箱的 {a['reused']} 块，共 {a['reused_edges']} 条采样边。对应目标为 "+'、'.join(affected)+'。')
    note('复用只发生在邻箱复核中与合并发送轨迹完全相同的转运区间。辅助脱垛直线、重新定时后的合并路径、换权限的脱垛区间和末边预检照常运行。相同区间采用原发送审计的切分，源与复核校验探针数组散列、端点、配置、场景、持箱、接触许可、阈值和算法。复用不减少任何否决性审计。')
    rows=[]
    for m in ('record-r4','compact-recheck'):
        for r in data['supplement'][m]:
            a=r['audit'].get('record_only',{})
            rows.append([m,r['key'],r['status'],num(r['times_s']['motion_plan']),a.get('dispatch','—'),
                         a.get('chunks','—'),num(r['record_worker'].get('wall_s'))])
    table(out,['补测','目标','结果','运动规划','仅记录派发','仅记录分块','仅记录墙钟'],rows)
    rows=[]
    for c in data['supplement']['record-r4']:
        k=c['key']
        for mode,case in [('补测第四轮',c),('第五轮',main['full'][k])]:
            record=case['audit']['record_only']
            rows.append([k,mode,record['dispatch'],record['probe_states'],record['reused'],record['reused_edges'],
                        num(case['record_worker']['wall_s'],3)])
    table(out,['同一成功箱','复核配置','派发','提交状态','复用块','复用边','后台墙钟'],rows)
    note('两箱均保留所有复核请求。无复用的一箱也有计时波动，不能把后台时间差全归给复用。第四轮普通回放没有独立复核进程，故单列同环境补测。')
    rows=[]
    for mode,r in data['withdrawal'].items():
        a=r['audit']['withdraw']
        rows.append(['全部关闭' if mode=='off' else '第五轮',num(r['withdrawal']['withdrawal_mm']),
                     a['dispatch'],a['complete'],a['incomplete'],a['probe_states'],a['chunks'],a['reused'],
                     num(a['thread_cpu_s'],3),num(a['wait_s'],3)])
    table(out,['退离补测','直退 mm','派发','回齐','未回齐','路径状态','分块','复用','协调线程 CPU','等待墙钟'],rows)
    note('主对照没有退离段。另用同一观测、带高、预算与新计划终点重跑 6264ddda 连续组，单列后箱横带 387 的强制直退。此处未计入主对照或直达组。')
    header('升降扫掠')
    rows=[]
    for m,v in data['sweeps'].items():
        t=v['times'];s=v['counts']
        rows.append([m,span(t['cpu_s']),span(t['boxes_cpu_s']),span(t['wall_s'])]+[
            f"{s[k]['records']} / {s[k]['samples']}" for k in ('LIFT_STACK','LIFT_PART','ROBOT')])
    table(out,['13 次合计','线程 CPU','其中机构包络 CPU','墙钟','堆箱 记录 / 样本','部件 记录 / 样本','机械臂 记录 / 样本'],rows)
    note('scalar 为逐高度计算，batch 为分批计算并保留三点，normal 只省去仅记录碰撞的额外采样。时间列为热身后 3 轮中位数 / 最慢值。正常模式标注 NOT_SAMPLED。13 次均对照放行、首阻断、碰撞对、机械臂记录、区间及明细。几何量绝对容差 1e−10 m，斜带包络每侧额外向外补 1e−12 m。')
    rows=[]
    for k,t in data['sweep_trials'].items():
        rows.append([k]+[span(t[mode][item]) for item in ('cpu_s','wall_s') for mode in ('scalar','batch','normal')])
    table(out,['升降目标','逐高 CPU','分批 CPU','正常 CPU','逐高墙钟','分批墙钟','正常墙钟'],rows)
    note('逐项目的时间同为中位数 / 最慢值。所有原有阻断继续保留。本组没有机械臂附加采样命中，机器人阻断、上下限、零行程、跨极值及未知障碍由额外测试覆盖。')
    header('连续衔接')
    rows=[]
    for k,g in data['chains'].items():
        for label,x in [('空返',g['control']),('第五轮',g['linked'])]:
            line=[]
            for a in x['actions']:
                q=a['quality']
                dest='纵' if q['receiver']=='LONGITUDINAL' else q['receiver'][-3:]
                via='直达' if a.get('link',{}).get('executed') else '退离空返' if 'withdraw' in q['segments_s'] else '空返'
                line.append(f"{a['frame'][:4]}-{a['target']} {q['cups']}盘 {dest} {via}")
            rows.append([k,label,' → '.join(line),x['moves'],len(x['refreshes']),num(x['motion_s'],3),num(x['estimated_cycle_s']),x['stop']])
    table(out,['组首','路线','实际成功顺序','升降','换帧','运动','估算节拍','停止原因'],rows)
    rows=[]
    for k,g in data['chains'].items():
        if 'seconds' not in g:continue
        v=g['seconds']
        for name,label in [('return','空返'),('joined','直达')]:
            rows.append([k,label,span(v[name+'_between']),span(v[name+'_motion']),span(v[name+'_cycle']),
                span(v['overlap_wall']) if name=='joined' else '—',span(v['wait_plan']) if name=='joined' else '—'])
    table(out,['单独热身后 3 轮','路线','箱间运动','两箱运动','估算节拍','实际重叠墙钟','等计划墙钟'],rows)
    note('箱间运动从第一箱松吸至第二箱接近终点。总运动含必要退离及第二箱最终空返。节拍采用非重叠规划墙钟加模拟板卡时钟，含停稳、反馈复核、真空、清空、升降及等计划。换帧组计入第五轮历史文件读取时间，第四轮脚本未单计读取。无实际拍照、感知延迟或设备节拍数据。')
    rows=[]
    for k,g in data['chains'].items():
        if 'seconds' not in g:continue
        s=g['seconds']
        rows.append([k, num(s['b_budget']['median']),span(s['preplan_wall']),span(s['joined_feedback']),
                     span(s['joined_lift']),span(s['clear_wait'])])
    table(out,['箱对','后箱预算','预规划墙钟','模拟反馈等待','模拟升降','吸取前清空等待'],rows)
    note('两箱节拍比较包括其他第五轮优化。整对运动和箱间运动来自已执行的模拟指令，可单独观察路径变化。反馈等待和升降均已包含在节拍里。')
    return '\n'.join(out).rstrip()+'\n'


if __name__=='__main__':
    Path(sys.argv[2]).write_text(render(json.loads(Path(sys.argv[1]).read_text())))
