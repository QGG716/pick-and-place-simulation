"""Derive only the lift-enabled variants from the current field tree. Keep both camera calibrations."""
from pathlib import Path
import json

ROOT = Path(__file__).resolve().parents[3]
def variant(old):
    cfg = dict(old)
    envelope = cfg.pop('grip_face_policy')['rebound_face_envelope']
    for key in ('cross_cycle_inheritance','release_side_cache','top_grip_screening'):
        cfg.pop(key, None)
    cfg['cross_cycle_inheritance']=None
    contact=cfg['contact_search']=dict(cfg['contact_search'])
    top=contact['top_contact']=dict(contact['top_contact'])
    top['placement']={k:v for k,v in top['placement'].items() if not k.startswith('max_placements')}
    contact.update(max_candidates=3,basis='Layered pose generation. The shared strict ledger caps actual grips at two per target.')
    cfg['layered_pick']=dict(mode='FIELD_LAYERED_PICK', upper_from_m=.33, rebound_face_envelope=envelope,
        lift=dict(mode='LIVE_SETTLED_HEIGHT'),basis='用户 2026-12-21 将 12 月 19–21 日的分层规划接入现场。仅用实测升降状态和现场标定。',
        prepare_per_layer=True,separate_preparation_budget=True,second_top_reachable_max_seals=True,
        direct_lazy_poses=True,upper_followup_transverse=True,refine_top_reach=True,
        low_belt_transfer=True,refresh_hidden_top=True,defer_first_top=True,compact_candidates=True,
        batch_lift_envelope=True,omit_lift_diagnostics=True,reuse_identical_audits=True,direct_layer_pair=True,
        rolling_layer=True,streamline_planning=True,strict_pose_budget=True)
    cfg['field_variant_basis']='2026-12-21 现场分层抓放，继承当前相机、原生库、控制器、停止保护和速度配置'
    return cfg

if __name__=='__main__':
    folder=ROOT/'outputs/workbench'
    for p in sorted(folder.glob('single_carton.field_obsR_20261218_merged_lift*.json')):
        target=p.with_name(p.name.replace('20261218_merged_lift','20261221_layered_lift'))
        target.write_text(json.dumps(variant(json.loads(p.read_text())),ensure_ascii=False,indent=2)+'\n')
        print(target.name)
