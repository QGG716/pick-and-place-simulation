"""Field adapter for bounded layered planning. Never supplies simulated I/O or a motion permit."""
from __future__ import annotations

import time
import numpy as np

from . import layered, layered_release as release, top_grip
from .budget import selected_targets
from .cycle import ReleasePosePending
from .lift_height import LiftHeight, sensor_source
from .lift_sensor import SOURCE, CHECKED, LiftSample, freeze_lift
from ..controlled.trajectory import digest
from ..controlled.planner import ROOT


def enabled(config):
    return ((config or {}).get('layered_pick') or {}).get('mode') == layered.FIELD


def check_settings(config, setting):
    if (not setting.get('basis') or not sensor_source(config) or
            (config.get('lift_control') or {}).get('mode') != 'VACUUM_BOARD_SERIAL' or
            setting.get('lift') != {'mode':'LIVE_SETTLED_HEIGHT'}):
        raise ValueError('FIELD_LAYERED_REAL_SENSOR_REQUIRED')
    if any(setting.get(k) for k in ('lift_187_record_only','lift_transverse_record_only','lift_stack_record_only')):
        raise ValueError('FIELD_LIFT_SWEEP_EXEMPTION_NOT_ALLOWED')
    if not all(setting.get(k) for k in ('strict_pose_budget','direct_lazy_poses','compact_candidates',
                                        'prepare_per_layer','separate_preparation_budget')):
        raise ValueError('FIELD_LAYERED_BUDGET_REQUIRED')
    job=config.get('continuous_job') or {}
    if (not setting.get('rolling_layer') or
            (job.get('receiver_clearing') or {}).get('wait_position') != 'BEFORE_TRANSFER'
            or ((job.get('batch') or {}).get('next_carton_start') or {}).get('mode')!='RELEASE_POSE_DIRECT'
            or (config.get('batch_preplan_process') or {}).get('mode')!='SEPARATE_PROCESS'):
        raise ValueError('FIELD_ROLLING_REQUIRES_ISOLATED_DIRECT_GATE')


def verified_height(config, observation):
    """Verify the frame's real, stationary sensor evidence, not a replay ticket."""
    state = getattr(observation, 'lift_state', None) or {}
    evidence = getattr(observation, 'lift_evidence', None) or {}
    if (getattr(observation, 'simulated_preparation', False) or
            state.get('source') != SOURCE or evidence.get('source') != SOURCE or
            not evidence.get('window_samples') or
            evidence.get('freeze_monotonic_ns') != observation.frame.stamp.received_monotonic_ns):
        raise ValueError('FIELD_LAYERED_FROZEN_SENSOR_REQUIRED')
    height = LiftHeight(config, ROOT)
    if not height.calibrated or 'SIMULATION_ONLY' in str(height.sensor['calibration']):
        raise ValueError('FIELD_LAYERED_CALIBRATION_REQUIRED')
    samples=[LiftSample(x['reading_m'],x['received_monotonic_ns'],CHECKED,x['raw_hex'])
             for x in evidence['window_samples']]
    frozen=freeze_lift(samples,height.sensor,height.mechanism,evidence['freeze_monotonic_ns'],height.range_m)
    if any(evidence.get(k)!=v for k,v in frozen.items()):
        raise ValueError('FIELD_LAYERED_SENSOR_WINDOW_CHANGED')
    mm = round(state['reading_m'] * 1000)
    low, high = config['lift_control']['target_range_mm']
    if (not low <= mm <= high or height.canonical(mm) != state or
            state['config_sha256'] != evidence.get('config_sha256') or
            abs(evidence['reading_m'] - state['reading_m']) > height.sensor['stationary_tolerance_m']):
        raise ValueError('FIELD_LAYERED_LIFT_MISMATCH')
    return height


def centerline_backup(original, faces, setting):
    """A lower carton crossing base Y=0 can crowd the arm during the top pull."""
    if (not setting.get('strict_pose_budget') or not setting.get('defer_first_top') or
            [f['grip_face'] for f in faces]!=['top','front'] or
            faces[0]['layer_measurement']['layer']!='LOWER'):
        return False
    y=np.asarray(original['measured_box']['corners_m'],float)[:,1]
    return bool(y.min()<=0<=y.max())


def binding(observation, scene, targets, followup):
    layout=scene['layout_registration']['identity']
    lift=layout['mechanism']['lift']
    state=observation.lift_state
    if (lift.get('sensor')!=state or lift['h_m']!=state['h_m'] or
            lift['h_interval_m']!=state['h_interval_m'] or layout.get('offline_robot_base_shift')):
        raise ValueError('FIELD_LAYERED_LAYOUT_HEIGHT_MISMATCH')
    return dict(mode=layered.FIELD, observation=observation.frame.observation_id,
                generation=observation.generation, start=list(observation.q_start),
                state=state, layout=layout,
                followup=followup, targets=[dict(id=t['id'], geometry=digest(t)) for t in targets])


def validate(config, observation, scene, targets, followup):
    from .layered_job import validate_bindings
    if not targets or not scene or scene.get('observation_id') != observation.frame.observation_id:
        raise ValueError('FIELD_LAYERED_FRAME_MISMATCH')
    verified_height(config, observation)
    if scene.get('layered_preparation') != binding(observation,scene,targets,followup):
        raise ValueError('FRESH_FIELD_PREPARATION_REQUIRED')
    for item in targets:
        validate_bindings(item, True)
        m=item['layer_measurement']
        if bool(m.get('upper_followup_transverse')) != bool(followup and m['layer']=='UPPER'
                                                             and config['layered_pick'].get('upper_followup_transverse')):
            raise ValueError('FIELD_LAYERED_RECEIVER_MISMATCH')


def prepare(config, policy, observation, boxes, result, scene, selected, cancelled,
            *, prior=None, removed=(), record=None):
    """Rebind only searched faces. Keep all other obstacles and the measured layout intact."""
    from .layered_job import release_margin, front_top_edge, original_binding
    from .site_scene import _valid_world_points
    started=time.monotonic()
    setting=layered.settings(config)
    if not enabled(config) or scene.get('observation_id') != observation.frame.observation_id:
        raise ValueError('FIELD_LAYERED_FRAME_MISMATCH')
    if getattr(result,'observation_id',observation.frame.observation_id)!=observation.frame.observation_id:
        raise ValueError('FIELD_LAYERED_MASK_MISMATCH')
    height=verified_height(config,observation)
    belts=release.surfaces(height,observation.lift_state['h_m'],policy)
    targets=selected_targets(boxes,selected)
    if not targets:
        raise ValueError('FIELD_LAYERED_EMPTY_SELECTION')
    _,_,valid,points=_valid_world_points(observation.frame,np.asarray(observation.world_camera))
    prepared={}
    rows=[]
    ref=prior and prior['layer_measurement']
    for original in targets:
        if cancelled():
            raise ValueError('CANCELLED')
        index=original['detection_index']
        row=dict(index=index)
        rows.append(row)
        try:
            mask=np.asarray(result.masks[index],bool)
            if mask.shape != valid.shape:
                raise ValueError('FIELD_LAYERED_MASK_SHAPE')
            faces,details=layered.bind(original_binding(original),setting,points,valid,mask)
            m=details['height']
            row.update(details)
            if not faces:
                raise ValueError('REQUIRED_MEASURED_FACE_UNAVAILABLE')
            if ref is not None and (m['layer']!=ref['layer'] or abs(m['top_m']-ref['top_m'])>.05):
                raise ValueError('LAYER_CHANGE_REOBSERVE')
            if prior is not None and m['layer']=='UPPER' and setting.get('upper_followup_transverse'):
                m['upper_followup_transverse']=True
            if release.transverse(m):
                if m['bottom_rest_m'] is None:
                    raise ValueError('LAYER_BOTTOM_UNMEASURED_SINGLE_TOP_FACE')
                if setting.get('refresh_hidden_top') and m['layer']=='LOWER' and not any(f['grip_face']=='top' for f in faces):
                    if any(abs(front_top_edge(b)[1]-front_top_edge(original)[1])<.05 and
                           front_top_edge(b)[2]>m['top_m']+.05 for b in removed):
                        raise ValueError('REOBSERVE_EXPOSED_TOP_BEFORE_FRONT_FALLBACK')
                margins=[release_margin(f,height.sensor['uncertainty_m'],config['pair_clearance']['clearance_m']) for f in faces]
                row['margins']=margins
                if setting.get('low_belt_transfer') and all(v['remaining_m']<=0 for v in margins):
                    raise ValueError('REOBSERVE_BOTTOM_ENVELOPE_CONSUMES_RELEASE_GAP')
            if (setting.get('screen_landed_top') and m['layer']=='LOWER' and
                    [f['grip_face'] for f in faces]==['top','front']):
                from .layered_job import landed_top_margin
                check=landed_top_margin(faces[0],margins[0])
                row['landed_top_check']=check
                if check and check['remaining_m']<0 and margins[1]['remaining_m']>0:
                    # Reserve the measured front. Maximize height within the same
                    # sealing interval for a collision-checked YZ withdrawal.
                    row['top_skipped']='INSUFFICIENT_PREDICTED_LIP_GAP_AT_EMPTY_START'
                    faces=[dict(faces[1],high_front_backup=True)]
            shared=release.points(faces,policy,belts,compact=True,nearest=bool(setting.get('nearest_receiver_first')))
            if not shared:
                raise ValueError('NO_TRANSVERSE_POINT_AT_CONFIRMED_HEIGHT')
            chosen=[dict(f,layered_points=shared) for f in faces]
            if centerline_backup(original,chosen,setting):
                for f in chosen:
                    f['centerline_front_backup']=True
                row['centerline_front_backup']=True
            if len(chosen)>1:
                chosen[0][top_grip.ALTERNATE_KEY]=chosen[1]
            prepared[index]=chosen[0]
            row.update(points=shared,faces=[f['grip_face'] for f in chosen])
            if ref is None:
                ref=m
            if prior is not None:
                break  # Only one successor owns the isolated planning budget.
        except ValueError as exc:
            row['rejected']=str(exc)
    rebound=[prepared.get(b['detection_index'],b) for b in boxes]
    ticket=binding(observation,scene,list(prepared.values()),prior is not None)
    if record is not None:
        record(kind='field_layer_preparation',ticket=ticket,targets=rows,seconds=time.monotonic()-started,
               lift_mode=setting['lift']['mode'],motion_budget_started=False)
    if not prepared:
        raise ValueError('FIELD_LAYER_REOBSERVE:'+','.join(r['rejected'] for r in rows))
    return rebound,dict(scene,layered_preparation=ticket),list(prepared)


def low_preplan_deadline(budget, deadline, rows):
    """In the original queue share only among boxes still eligible after this frame's release check."""
    start, count=budget
    rejected={row['index'] for row in rows
              if row.get('rejected')=='REOBSERVE_BOTTOM_ENVELOPE_CONSUMES_RELEASE_GAP'}
    return min(deadline,start+(deadline-start)/max(1,count-len(rejected)))


def configure_cycle(planner,box):
    """A side-facing plate must clear the landed carton before a return or handover."""
    from . import cycle_structure
    cycle=dict(planner.site['cycle_structure'])
    if box['grip_face']=='front' and release.transverse(box['layer_measurement']):
        cycle.update(withdraw='LIN_OFF_RELEASED_CARTON',withdraw_basis='FIELD_YZ_AUDITED_WITHDRAW_BEFORE_EMPTY_RETURN')
    planner.cycle_policy=cycle_structure.settings(dict(cycle_structure=cycle))


def require_live_height(manager):
    lift=getattr(manager,'lift',None)
    if lift is None or lift.height is None or not lift.height.calibrated:
        raise ValueError('FIELD_LAYERED_LIFT_REQUIRED')
    manager._lift_gate()
    if manager.observation.lift_state != lift.height.canonical(lift.settled_mm):
        raise ValueError('FIELD_LAYERED_HEIGHT_CHANGED_REOBSERVE')


def release_geometry(planner, plan, q):
    """Recheck both the planned point and live FK before opening the valve."""
    from . import release_pose as rp
    chosen=plan['release_pose']['evidence']['release_region']['chosen']
    physical=plan['binding']['physical_cycle']
    T=planner.coordinate_model.tcp(np.asarray(q,float))
    goal=np.asarray(chosen['goal_tcp'],float)
    angle=np.degrees(np.arccos(np.clip((np.trace(goal[:3,:3].T@T[:3,:3])-1)/2,-1,1)))
    distance=float(np.linalg.norm(T[:3,3]-goal[:3,3]))
    if not np.isfinite([angle,distance]).all():
        raise ValueError('RELEASE_FK_NOT_FINITE')
    if distance>rp.FK_POSITION_TOLERANCE_M or angle>rp.FK_AXIS_TOLERANCE_DEG:
        raise ReleasePosePending('RELEASE_FK_CHANGED')
    record=dict(distance_m=distance,angle_deg=float(angle))
    box=plan['target']
    if release.transverse(box['layer_measurement']):
        belt=next((p['receiver'] for p in box['layered_points'] if p['receiver']['id']==chosen.get('receiver')
                   and np.allclose(p['xy'],chosen['point'],rtol=0,atol=1e-7)),None)
        if not belt or (chosen.get('landing') or {}).get('support_id')!='site_layout_'+belt['id']:
            raise ValueError('TRANSVERSE_LANDING_UNCONFIRMED')
        m=box['measured_box']
        rel=np.linalg.inv(planner.coordinate_model.tool.matrix)@physical['attachment']@np.linalg.inv(box['pose'])@m['pose']
        fit=rp.footprint_on_belt(T,rel,m['size_m'],belt)
        gap=fit['drop_to_belt_m']
        if not np.isfinite(gap):
            raise ValueError('RELEASE_GAP_NOT_FINITE')
        if not fit['inside'] or abs(gap-release.GAP)>rp.FK_POSITION_TOLERANCE_M:
            raise ReleasePosePending('RELEASE_GAP_OR_FOOTPRINT_CHANGED')
        record.update(gap_m=float(gap),receiver=belt['id'])
    return record


def check_plan(planner, plan):
    if not plan['full_path_validated'] or any(
            s['package']['evidence']['sent_path_collision']!='PASS' for s in plan['segments']):
        raise ValueError('MISSING_FULL_AUDIT')
    target=plan['target']
    if target['grip_face']=='front' and release.transverse(target['layer_measurement']):
        if [s['stage'] for s in plan['segments'][-2:]]!=['withdraw','return_empty']:
            raise ValueError('FIELD_YZ_WITHDRAW_REQUIRED')
    return release_geometry(planner,plan,plan['q_release'])


def is_rolling(config):
    return enabled(config) and config['layered_pick'].get('rolling_layer',False)


def successor_start(plan):
    if plan['segments'][-2]['stage']=='withdraw':
        return plan['segments'][-2]['package']['prepared']['points'][-1]['q']
    return plan['q_release']


def compare_routes(current, following, planner, clear):
    from .layered_roll import cadence, travel_bound
    from .layered_link import durations
    direct=durations(following)
    goal=following['segments'][0]['package']['prepared']['points'][-1]['q']
    bound=travel_bound(current['q_return'],goal,planner.limits,planner.site['time_scale'])
    # Only measured trajectory durations and the same-endpoint lower bound.
    # The offline board's virtual settling time has no role on the real machine.
    # A conditional detach waits empty before starting, so its approach cannot
    # be credited as overlapping the gate.
    ready=clear if (following.get('receiver_drop_assumption') or {}).get('conditional_detach') else 0.
    return cadence(direct,dict(direct,approach=bound),empty=durations(current)['return_empty'],clear=clear,
                   direct_ready=ready,back_ready=ready)


def landing_obstacle(plan, drop):
    if not drop:
        return None
    if plan['segments'][-2]['stage']=='withdraw':
        release=plan['segments'][-1]['package']['evidence']['released_carton']
        landed=release.get('landed',{}).get('released_carton')
        if (not landed or landed['id']!=drop['source_object_id'] or
                landed['size']!=drop['object']['size']):
            raise ValueError('LANDING_ENVELOPE_CHANGED')
        drop=dict(drop,object=dict(drop['object'],pose=landed['pose']))
    return dict(drop,field_layer_pair=True)


def check_handover(manager, head, handle, previous_task, *, preview=False):
    obs=handle['observation']
    if (obs.generation!=manager.backend.observation_generation or
            obs.frame.observation_id!=head['observation'].frame.observation_id or
            obs.lift_state!=head['observation'].lift_state or manager.lift_height_changed(obs)):
        raise ValueError('FIELD_HANDOVER_INVALIDATED')
    pre=handle['preplan']
    if (pre.session!=manager.planner.authority.session or pre.generation!=manager.planner.task_generation):
        raise ValueError('PREPLAN_INVALIDATED')
    plan=pre.preview if preview else pre.plan
    if not plan or (not preview and route_preview(plan)!=pre.preview):
        raise ValueError('PREPLAN_PREVIEW_MISMATCH')
    previous=(plan.get('receiver_drop_assumption') or {}).get('previous_drop')
    if (not previous or previous.get('source_task_id')!=previous_task or
            not previous.get('field_layer_pair') or
            not np.allclose(plan['q_start'],successor_start(manager.plan),rtol=0,atol=1e-8)):
        raise ValueError('FIELD_HANDOVER_PREDECESSOR_CHANGED')
    return plan


def route_preview(plan):
    # Only small decision inputs cross the supervisor thread before COMPLETE.
    stages=[]
    for i,seg in enumerate(plan['segments']):
        prepared=seg['package']['prepared']
        info=dict(send_duration_s=prepared['send_duration_s'])
        via=False
        if not i:
            info['points']=[dict(q=list(prepared['points'][-1]['q']))]
            via=bool((seg['package']['evidence'].get('planner') or {}).get('approach_via'))
        stages.append(dict(stage=seg['stage'],package=dict(prepared=info,evidence=dict(planner=dict(approach_via=via)))))
    return dict(segments=stages,q_start=list(plan['q_start']),target=dict(id=plan['target']['id']),
                receiver_drop_assumption=dict(previous_drop=plan['receiver_drop_assumption']['previous_drop'],
                    conditional_detach=bool(plan['receiver_drop_assumption'].get('conditional_detach'))))
