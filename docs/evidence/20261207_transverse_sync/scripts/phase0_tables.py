"""Markdown tables of phase 0 (task 2026-12-07) from phase0_geometry.json, phase0_pull_end.json, phase0_home_occlusion.json."""
import json, sys
from pathlib import Path
d = Path(sys.argv[1])
g = json.loads((d / 'phase0_geometry.json').read_text()); p = {r['task']: r for r in json.loads((d / 'phase0_pull_end.json').read_text())['records']}
o = {r['task']: r for r in json.loads((d / 'phase0_home_occlusion.json').read_text())['records']}
mm = lambda v: '—' if v is None else '%.1f' % (v * 1000)
L = ['## 逐条：H_sync、占地、拉出后的差距、相机', '',
     '| 记录 | 包络 X×Y×Z mm | 箱底 z（接触 / 释放）m | H_sync 带面 z m | h m | 顶板离地 mm | 占地 X / Y mm | 宽度放得下 | 拉出后 X 差 mm | 拉出后 −Y 差 mm | 续拉 mm | 横移 +Y mm | 清空到出口 s | 带 / 带上箱入图（/294） |',
     '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
for r in g['records']:
    s = r['envelope_size_m']; sh = r['after_pull']['shortfall_m']
    L.append('| %s | %.0f×%.0f×%.0f | %.3f / %.3f | %.3f | %.3f | %.0f | %.0f / %.0f | %s | %s | %s | %s | %s | %.2f | %d / %d |' % (
        r['task'], s[0] * 1000, s[1] * 1000, s[2] * 1000, r['z_b_contact_m'], r['z_b_release_m'], r['H_sync_belt_top_z_m'], r['h_sync_m'],
        r['top_plate_above_ground_mm'], r['footprint_m']['x'] * 1000, r['footprint_m']['y'] * 1000,
        '是' if r['footprint_m']['fits_belt_width_with_reserve'] else '**否**', mm(sh['x_minus'] + sh['x_plus']), mm(sh['y_minus']),
        mm(r['extra_pull_to_enter_x_m']), mm(r['lateral_shift_y_m']), r['clearing_to_exit_s'],
        r['camera']['belt_at_h_sync_samples_in_image'], r['camera']['carton_on_belt_samples_in_image']))
L += ['', '（包络 X×Y×Z 是包络盒自身三条边；占地是释放点处 8 角点在 base X / Y 上的投影跨度。X 差 = 箱体背面还在有效矩形 −X 边外的距离。）', '',
      '## 逐条：横带升到 H_sync 时机械臂离升降部件的最小距离（mm，GJK，源 URDF 凸体 vs STEP 解析盒）', '',
      '| 记录 | 接触：小臂 l3/l4 | 接触：link_2 | 接触：腕 l5/l6 | 接触：吸具 | 直拉终点：小臂 | 直拉终点：吸具 | 续拉进带：小臂 | 续拉+横移：小臂 | 续拉+横移：吸具 | 下一层支撑正面被挡（H_sync / home） |',
      '|---|---|---|---|---|---|---|---|---|---|---|']
def c(conf, grp):
    if 'clearance_m' not in conf: return 'IK×'
    v = conf['clearance_m'].get(grp)
    return '—' if v is None else '%.1f' % (v['distance_m'] * 1000)
for r in g['records']:
    cc = r['contact_clearance_m']; q = p[r['task']]['configs']
    occ = [x for x in o[r['task']]['supports'] if x['in_image']]
    sync = sum(x['occluded_h_sync'] for x in occ); home = sum(x['occluded_home'] for x in occ); tot = sum(x['in_image'] for x in occ)
    L.append('| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %d / %d（入图 %d） |' % (
        r['task'], mm(cc.get('forearm_link3_link4', {}).get('distance_m')), mm(cc.get('other_link_2', {}).get('distance_m')),
        mm(cc.get('wrist_link5_link6', {}).get('distance_m')), mm(cc.get('tool', {}).get('distance_m')),
        c(q['straight_pull_end'], 'forearm_link3_link4'), c(q['straight_pull_end'], 'tool'),
        c(q['extended_into_belt_x'], 'forearm_link3_link4'), c(q['extended_and_shifted_y'], 'forearm_link3_link4'),
        c(q['extended_and_shifted_y'], 'tool'), sync, home, tot))
L += ['', 'IK× = 从直拉终点沿同一姿态连续延伸的数值 IK 没收敛或越过关节限位（不是不可达的证明，要由规划器的原生 IK 定论）。']
(d / 'tables.md').write_text('\n'.join(L) + '\n', encoding='utf-8')
print('\n'.join(L[:6]))
