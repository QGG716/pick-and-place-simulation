"""Offline replay of one saved single-carton task record with the current code.

Re-runs box recovery, the frozen real-site scene and the two-phase native
search (the same SinglePlanner.search_box used by the workbench) on the
record's original RGB-D, SAM masks, q_capture and q_start. With
--detector config, detection and SAM are re-run on the saved RGB with the
configured backend (local or the remote GPU server) and compared with the
record's own masks when available. A capture whose inference failed can be
retried explicitly with --detector config; no mask or box is invented.
--frozen-scene reuses the saved geometry and obstacles
instead, for a planning-policy comparison with unchanged field input.

Development diagnostic only: no device import or connection, no permit is
registered, no motion or valve command exists in this path. A complete plan
found here is NOT an executable plan and NOT physical acceptance; the
operator must re-observe, re-plan and click "执行单箱" in the workbench.
The source record is hashed before and after and must stay unchanged.
"""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import time
import shutil
from types import SimpleNamespace
import numpy as np
from unloading_sim.workbench.single_carton.config import load, STEP4_SWITCHES
from unloading_sim.workbench.single_carton.planner import SinglePlanner, PlanningBudgetExhausted
from unloading_sim.workbench.single_carton.perception import recover_boxes
from unloading_sim.workbench.single_carton.size_policy import size_policy,neighbor_depth_bound,mark_incomplete_scene,unmodeled_cartons,NO_PRIOR_POLICIES
from unloading_sim.workbench.single_carton.site_scene import build_scene
from unloading_sim.workbench.single_carton.self_filter import RobotSelfFilter
from unloading_sim.workbench.controlled.trajectory import Authority
from unloading_sim.workbench.ui import load_mapping, URDF, URDF_SHA, ROOT
from unloading_sim.workbench.coordinates import Installation, CoordinateModel
from unloading_sim.workbench import timing
from unloading_sim.workbench import thread_sampler

INPUTS = ('observation.json', 'observation.npz', 'segmentation.npz', 'geometry.json', 'detections.json')


def digest(folder):
    return {n: hashlib.sha256((folder/n).read_bytes()).hexdigest() for n in INPUTS if (folder/n).is_file()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('record', help='task id under outputs/single_carton, or a record folder')
    parser.add_argument('--config', type=Path, default=ROOT/'configs/workbench/single_carton.example.json')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--candidates', help='comma-separated candidate indices (default: all)')
    parser.add_argument('--scene-only', action='store_true', help='rebuild geometry and scene, no native planning')
    parser.add_argument('--frozen-scene', action='store_true', help='reuse saved geometry and site-scene for a controlled planning-policy comparison')
    parser.add_argument('--detector', choices=('saved', 'config'), default='saved',
                        help="saved: the record's own SAM masks; config: re-run detection + SAM on the saved RGB "
                             "with the configured backend (e.g. the remote GPU server)")
    parser.add_argument('--planning-deadline-s', type=float,
                        help='unified planning deadline from the planning entry (default: the config value; absent: none). With '
                             '--plan-cycle-entry only this explicit value is applied (the config value is not)')
    parser.add_argument('--targets', default=None,
                        help='comma-separated detection indices to search, in this order (the continuous job target order); default: every box')
    parser.add_argument('--prewarm-workers', action='store_true',
                        help='explicitly warm resident workers before the measured planning entry; report this cost separately')
    parser.add_argument('--move-check', type=float, nargs=6, metavar='DEG',
                        help='with --plan-cycle-entry: after planning (success or failure) plan the operator move from the record q_start to these joint angles (plan_move_to, offline, nothing sent)')
    parser.add_argument('--reset-check', action='store_true',
                        help='with --plan-cycle-entry: plan the operator reset (plan_reset) from mid-approach, the contact pose and mid-detach (offline, nothing sent)')
    parser.add_argument('--plan-cycle-entry', action='store_true',
                        help='measurement: run the production plan_cycle (search, binding, registration, complete plan, '
                             'evidence flush, Cycle.ready) with a synthetic in-process LIVE stamp, as '
                             'tools/check_step4_mechanisms.py does; the in-process permits are invalidated at once '
                             '(no device, executor or session exists in this process)')
    parser.add_argument('--start-arm-deg', type=float, nargs=5, metavar='DEG',
                        help='plan from the record\'s J1 with these J2-J6 (degrees) instead of its q_start: an observation '
                             'start whose link_1 camera sees what the record saw (the camera turns with J1 only); offline only')
    parser.add_argument('--stack-closer-m', type=float, default=None, metavar='D',
                        help='offline what-if (user 2026-12-11 "尝试把箱堆拉近后，再测试"): the frozen camera pose is moved D metres '
                             'along base +X before box recovery and the scene, so every measured return (cartons, supports, '
                             'observed obstacles) is D closer to the robot while the STEP layout, the workspace bounds and the '
                             'robot stay; the shifted pose is written to the output observation.json (offline_stack_shift)')
    parser.add_argument('--stack-shift-y-m', type=float, default=None, metavar='DY',
                        help='offline what-if (user 2026-12-13 "将机械臂底座向-y方向移动"): the frozen camera pose is moved DY metres '
                             'along base +Y (with --stack-closer-m: both), so every measured return is DY further along +Y; a '
                             'robot base moved by -DY along Y relative to the machine also needs the variant\'s '
                             'site_layout.offline_robot_base_shift and its shifted machine coordinates (recorded in offline_stack_shift)')
    parser.add_argument('--top-grip', default=None, metavar='DETS',
                        help='offline what-if (user 2026-12-11 "再测试第二层的顶吸"): after the scene is built, the measured cartons '
                             'of these detection indices (comma list or "all") are bound to their measured top face '
                             '(top_grip.rebind_to_top_face) for contact_search.top_contact; the scene is unchanged')
    parser.add_argument('--front-grip', default=None, metavar='DETS',
                        help='offline what-if (user 2026-12-12 "最底层的3箱…试试这3箱的顶吸和正吸"): after the scene is built, the '
                             'measured cartons of these detection indices (comma list or "all") that box recovery bound to their '
                             'top face are bound to their measured front face (top_grip.rebind_to_front_face) for the front '
                             'grip; the scene is unchanged')
    parser.add_argument('--diagnostic-skip-ompl', action='store_true',
                        help='offline diagnostic for user decision E only (never a configuration): an OMPL fallback '
                             'request is not dispatched and answers DIAGNOSTIC_OMPL_FALLBACK_NOT_RUN, so the segment '
                             'fails as if the search found nothing; measures what the fallbacks cost on failure frames')
    parser.add_argument('--predict-taken',type=int,help='Frozen scene only: remove one measured carton with the batch predictor. No handover or reobservation.')
    args = parser.parse_args()
    if args.predict_taken is not None and not (args.frozen_scene and args.plan_cycle_entry and args.targets):
        parser.error('--predict-taken requires --frozen-scene --plan-cycle-entry --targets')
    record = Path(args.record)
    if not record.is_dir(): record = ROOT/'outputs/single_carton'/args.record
    record = record.resolve()
    before = digest(record)
    if args.frozen_scene:
        before['site-scene.json']=hashlib.sha256((record/'site-scene.json').read_bytes()).hexdigest()
        if args.detector!='saved':raise SystemExit('FROZEN_SCENE_REQUIRES_SAVED_DETECTOR')
    required = {'observation.json', 'observation.npz'}
    if args.detector == 'saved': required.add('segmentation.npz')
    if not required <= set(before):
        raise SystemExit('RECORD_HAS_NO_FROZEN_OBSERVATION_AND_MASKS: '+str(record))
    out = (args.output or ROOT/'outputs/single_carton_development'/f'replay-{record.name[:8]}-{datetime.now():%Y%m%dT%H%M%S}').resolve()
    out.mkdir(parents=True, exist_ok=False)
    for name in ('observation.json','observation.npz','segmentation.npz','detections.json'):
        if (record/name).is_file(): shutil.copyfile(record/name,out/name)
    replay_started = timing.now()
    config = load(args.config)
    if args.prewarm_workers and (not config.get('resident_workers') or args.scene_only):
        raise ValueError('PREWARM_REQUIRES_RESIDENT_PLANNING')
    # Replay logs belong to this diagnostic, never the live task record root.
    config['record_root'] = str(out/'workers')
    obs = json.loads((record/'observation.json').read_text())
    # Scissor lift on the main board (lift_control, 2026-12-16): the record's frozen height, or the reference height for
    # a record taken before the lift was connected (marked in the state). None without a measured lift in the configuration.
    from unloading_sim.workbench.single_carton.lift_height import offline_state
    config, lift_state = offline_state(config, ROOT, obs.get('lift_state'))
    if args.stack_closer_m is not None or args.stack_shift_y_m is not None:
        # Offline what-if only: a rigid shift of the measured scene along base +X (towards the robot at the base origin)
        # and/or base +Y. The image, masks, q_capture and q_start are the record's; world = base (identity) for ECO65.
        if args.stack_closer_m is not None and not 0 < abs(args.stack_closer_m) <= 0.6: raise SystemExit('STACK_CLOSER_M_OUT_OF_RANGE (0, 0.6] m')
        if args.stack_shift_y_m is not None and not 0 < abs(args.stack_shift_y_m) <= 0.4: raise SystemExit('STACK_SHIFT_Y_M_OUT_OF_RANGE (0, 0.4] m')
        T = np.asarray(obs['T_world_camera'], float); original = T.copy()
        T[0, 3] += float(args.stack_closer_m or 0.); T[1, 3] += float(args.stack_shift_y_m or 0.)
        obs['T_world_camera'] = T.tolist()
        if args.stack_closer_m is not None:
            obs['offline_stack_shift'] = dict(base_x_m=float(args.stack_closer_m), original_T_world_camera=original.tolist(),
                rule='CAMERA_POSE_MOVED_ALONG_BASE_X_SO_THE_MEASURED_SCENE_MOVES_TOWARDS_THE_ROBOT',
                basis='user 2026-12-11 "尝试把箱堆拉近后，再测试第二层的顶吸和第一层的正吸"; offline what-if, never a field frame',
                not_modelled='the camera would see a nearer stack differently (larger in the image, other occlusions); the same '
                             'image and masks are used')
        else:
            obs['offline_stack_shift'] = dict(original_T_world_camera=original.tolist(),
                not_modelled='the camera would see the moved stack differently; the same image and masks are used')
        if args.stack_shift_y_m is not None:
            obs['offline_stack_shift'].update(base_y_m=float(args.stack_shift_y_m),
                base_y_rule='CAMERA_POSE_MOVED_ALONG_BASE_Y_SO_THE_MEASURED_SCENE_MOVES_ALONG_BASE_Y',
                base_y_basis='user 2026-12-13 "将机械臂底座向-y方向移动，能否解决顶层右箱的直线外拉问题"; the robot base moved by '
                             '-DY relative to the machine and the stack; offline what-if, never a field frame')
        (out/'observation.json').write_text(json.dumps(obs, indent=2, ensure_ascii=False))
    record_q_start = list(obs['q_start'])
    if args.start_arm_deg is not None:
        # Same J1 as the record (its camera view), another arm configuration.
        obs['q_start'] = [float(obs['q_start'][0]), *np.deg2rad(args.start_arm_deg).tolist()]
    with np.load(record/'observation.npz', allow_pickle=False) as saved_rgbd:
        arrays = {k: saved_rgbd[k] for k in ('rgb', 'depth')}
    masks = ()
    if (record/'segmentation.npz').is_file():
        with np.load(record/'segmentation.npz', allow_pickle=False) as saved:
            masks = tuple(saved[f'mask_{i}'].astype(bool) for i in range(len(saved.files)))
    old = json.loads((record/'geometry.json').read_text()) if (record/'geometry.json').is_file() else {}
    if not old and (record/'detections.json').is_file():
        old=json.loads((record/'detections.json').read_text())
        if old.get('observation_id')!=obs['observation_id']:
            raise ValueError('SAVED_DETECTIONS_FRAME_MISMATCH')
    detections = old.get('detections') or [dict(label='saved-mask')]*len(masks)
    frame = SimpleNamespace(observation_id=obs['observation_id'], rgb=arrays['rgb'], depth=arrays['depth'],
                            intrinsics=obs['intrinsics'], depth_scale_m=obs['depth_scale_m'],
                            stamp=SimpleNamespace(source='SAVED_RECORD_OFFLINE_REPLAY'))
    detection_report = None
    if args.detector == 'config':
        from unloading_sim.workbench.single_carton.perception import make_detector
        loading = time.monotonic()
        with timing.span('vision.model_load'): model = make_detector(**config['detector'])
        load_s = time.monotonic()-loading
        try:
            inferring = time.monotonic()
            with timing.span('vision.detect'): boxes_only = model.detect_boxes(frame)
            detect_s = time.monotonic()-inferring
            segmenting = time.monotonic()
            with timing.span('vision.segment'): result = model.segment(frame, boxes_only)
            segment_s = time.monotonic()-segmenting
        finally:
            if hasattr(model, 'close'): model.close()
        field = masks
        def iou(a, b): return float((a & b).sum()/max(1, (a | b).sum()))
        detection_report = dict(backend=config['detector'].get('backend', 'local'), description=getattr(model, 'description', ''),
            model_load_and_verify_s=round(load_s, 2), detect_s=round(detect_s, 3), segment_s=round(segment_s, 3),
            remote=getattr(model, 'info', None), provenance=result.provenance,
            detections=[dict(label=d['label'], score=d['score'], bbox_xyxy=d['bbox_xyxy'], inference=d.get('inference')) for d in result.detections],
            field_detections=[dict(label=d['label'], score=d['score'], bbox_xyxy=d['bbox_xyxy']) for d in old.get('detections', [])],
            field_mask_comparison='AVAILABLE' if field else 'NOT_AVAILABLE',
            mask_iou_vs_field_record=[max(iou(m, f) for f in field) for m in result.masks] if field else None)
        print(json.dumps(dict(detection={k: v for k, v in detection_report.items() if k != 'remote'}), ensure_ascii=False, default=str), flush=True)
        detections, masks = result.detections, tuple(result.masks)
        # The output scene and viewer must use the newly inferred masks, not a
        # copy of older masks used only for the optional comparison above.
        np.savez_compressed(out/'segmentation.npz', **{f'mask_{i}': m for i, m in enumerate(masks)})
        timing.write_json(out/'inference.json', detection_report, 'inference.json', indent=2)
    started = time.monotonic()
    if not args.frozen_scene:
        from unloading_sim.workbench.single_carton.stacked_mask_split import split_lists
        n = len(masks)
        detections, masks, split_records = split_lists(frame, obs['T_world_camera'], detections, masks, config.get('geometry'))
        masks = tuple(masks)
        if split_records:
            print(json.dumps(dict(stacked_mask_split=split_records), ensure_ascii=False, default=str), flush=True)
            (out/'stacked-mask-split.json').write_text(json.dumps(split_records, indent=2, ensure_ascii=False, default=str))
        if len(masks) != n:
            np.savez_compressed(out/'segmentation.npz', **{f'mask_{i}': m for i, m in enumerate(masks)})
    with timing.span('observe.reconstruct'):
        if args.frozen_scene:boxes,rejected=old['boxes'],old.get('rejected',[])
        else:
            from unloading_sim.workbench.single_carton.box_recovery_options import options as box_options
            boxes, rejected = recover_boxes(frame, obs['T_world_camera'], detections, masks, config.get('geometry'),
                                            (config.get('site') or {}).get('workspace_bounds_m'), options=box_options(config))
    installation = Installation.load(config['execution']['installation'])
    model = CoordinateModel(URDF, URDF_SHA, installation.world_from_base, installation.tool)
    authority = Authority('eco65_single_carton_segment_v1')
    planner = SinglePlanner(config, load_mapping(config['execution']['mapping']), authority, model)
    with timing.span('observe.planner_build'): planner.build()
    if args.frozen_scene:scene=json.loads((record/'site-scene.json').read_text())
    else:
        with timing.span('observe.self_filter_construct'):
            self_filter = RobotSelfFilter(planner.init['parameters']['robot_description'], model)
        site = config['site']
        if config.get('site_layout') is not None:
            # Static STEP layer, as the workbench runtime uses it (built once, cached).
            from unloading_sim.workbench.single_carton.site_layout import load_layout, replaced_volumes
            with timing.span('observe.site_layout_cached'):
                layout = load_layout(config, ROOT, lift_state)
            volumes = replaced_volumes(layout, config['site_layout'])
            if volumes: site = dict(site, layout_replaced_volumes=volumes)
        if config.get('scene_build_implementation'):
            site = dict(site, scene_build_implementation=config['scene_build_implementation'])   # round 3 5.5
        with timing.span('observe.build_scene'):
            scene = build_scene(SimpleNamespace(frame=frame, world_camera=obs['T_world_camera'], q_capture=obs['q_capture']),
                                SimpleNamespace(observation_id=obs['observation_id'], masks=masks), boxes, site,
                                self_filter,neighbor_depth_m=neighbor_depth_bound(config.get('geometry')),
                                unresolved_cartons=rejected if size_policy(config.get('geometry')) in NO_PRIOR_POLICIES else (),
                                geometry=config.get('geometry'))
        if config.get('site_layout') is not None:
            from unloading_sim.workbench.single_carton.site_layout import merge_registered_layout
            scene = merge_registered_layout(scene, SimpleNamespace(frame=frame, world_camera=obs['T_world_camera'],
                q_capture=obs['q_capture'], lift_state=lift_state), SimpleNamespace(masks=masks), config, planner, self_filter,
                lambda name, value: timing.write_json(out/name, value, name, indent=2, ensure_ascii=False, default=str), ROOT)
        mark_incomplete_scene(scene,config.get('geometry'),rejected)
    top_grip_records = None
    if config.get('grip_face_policy') is not None and not (args.top_grip or args.front_grip):
        # grip_face_policy (2026-12-13): the field rule, applied where the field flow applies it (after the scene build).
        from unloading_sim.workbench.single_carton.top_grip import apply_grip_face_policy
        from unloading_sim.workbench.single_carton.site_scene import _valid_world_points
        from unloading_sim.workbench.single_carton.geometry import rigid
        _, _, valid_px, world_px = _valid_world_points(frame, rigid(obs['T_world_camera']))
        boxes, grip_records = apply_grip_face_policy(boxes, config['grip_face_policy'], world_px, valid_px, masks)
        scene['grip_face_policy'] = dict(records=grip_records, basis=config['grip_face_policy']['basis'])
        timing.write_json(out/'grip-face-policy.json', dict(records=grip_records, scope='FIELD_RULE_GRIP_FACE_POLICY'),
                          'grip-face-policy.json', indent=2, ensure_ascii=False)
    if args.top_grip:
        from unloading_sim.workbench.single_carton.top_grip import rebind_to_top_face
        from unloading_sim.workbench.single_carton.site_scene import _valid_world_points
        from unloading_sim.workbench.single_carton.geometry import rigid
        _, _, valid_px, world_px = _valid_world_points(frame, rigid(obs['T_world_camera']))
        wanted = None if args.top_grip == 'all' else {int(x) for x in args.top_grip.split(',')}
        top_grip_records = []
        for i, b in enumerate(boxes):
            if wanted is not None and b['detection_index'] not in wanted: continue
            rebound, rec = rebind_to_top_face(b, world_px, valid_px, masks[b['detection_index']])
            top_grip_records.append(rec)
            if rebound is not None: boxes[i] = rebound
        timing.write_json(out/'top-grip-rebinding.json', dict(requested=args.top_grip, records=top_grip_records,
            scope='OFFLINE_WHAT_IF_NOT_A_FIELD_RULE'), 'top-grip-rebinding.json', indent=2, ensure_ascii=False)
    if args.front_grip:
        if args.top_grip: raise SystemExit('--front-grip and --top-grip exclude each other')
        from unloading_sim.workbench.single_carton.top_grip import rebind_to_front_face
        from unloading_sim.workbench.single_carton.site_scene import _valid_world_points
        from unloading_sim.workbench.single_carton.geometry import rigid
        _, _, valid_px, world_px = _valid_world_points(frame, rigid(obs['T_world_camera']))
        wanted = None if args.front_grip == 'all' else {int(x) for x in args.front_grip.split(',')}
        front_grip_records = []
        for i, b in enumerate(boxes):
            if wanted is not None and b['detection_index'] not in wanted: continue
            rebound, rec = rebind_to_front_face(b, world_px, valid_px, masks[b['detection_index']])
            front_grip_records.append(rec)
            if rebound is not None: boxes[i] = rebound
        timing.write_json(out/'front-grip-rebinding.json', dict(requested=args.front_grip, records=front_grip_records,
            scope='OFFLINE_WHAT_IF_NOT_A_FIELD_RULE'), 'front-grip-rebinding.json', indent=2, ensure_ascii=False)
    if args.predict_taken is not None:
        from unloading_sim.workbench.single_carton.batch import predicted_scene
        taken=[b['id'] for b in boxes if b['detection_index']==args.predict_taken]
        if len(taken)!=1 or args.predict_taken in [int(i) for i in args.targets.split(',')]:
            raise ValueError('INVALID_FROZEN_REMOVAL')
        batch=config['continuous_job']['batch']
        scene,boxes,prediction=predicted_scene(scene,boxes,taken,np.asarray(obs['T_world_camera'])[:3,3],
            hidden_behind=batch.get('hidden_behind_taken'),taken_pieces=batch.get('taken_carton_pieces'))
        timing.write_json(out/'prediction.json',prediction,'prediction.json',indent=2)
    timing.write_json(out/'geometry.json', dict(boxes=boxes, rejected=rejected, detections=detections), 'geometry.json', indent=2)
    if lift_state is not None:
        scene['observation_lift_state'] = lift_state   # read by plan_cycle_entry and tools/check_plan_process.py
    timing.write_json(out/'site-scene.json', scene, 'site-scene.json')
    report = dict(scope='OFFLINE_REPLAY_OF_SAVED_RECORD_NOT_EXECUTABLE', record=str(record), task_id=record.name,
                  hardware_execution='NOT_RUN', physical_result='NOT_RUN', permits_issued=0,
                  size_policy=size_policy(config.get('geometry')),
                  prior_size_m=(config['geometry'].get('prior_size_m') if size_policy(config.get('geometry'))=='CONFIGURED_SINGLE_TYPE' else None),
                  boxes=[dict(id=b['id'], size_m=b['size_m'], measured_size_m=b.get('measured_size_m'),
                              collision_envelope_size_m=b['size_m'],
                              geometry_uncertainty_kind=(b.get('uncertainty') or {}).get('kind'),
                              nominal_size_m=b.get('nominal_size_m'),
                              observed_patch_m=b['quality'].get('observed_patch_size_m'),
                              support_plane=b['quality'].get('observed_support_plane')) for b in boxes],
                  rejected=rejected, scene={k: v for k, v in scene.items() if k != 'world'},
                  scene_objects={c: sum(o['category'] == c for o in scene['world']) for c in {o['category'] for o in scene['world']}},
                  perception_and_scene_s=round(time.monotonic()-started, 2), detector=args.detector, detection=detection_report)
    if args.predict_taken is not None:
        report['hypothetical_batch_prediction']=prediction
    report.update(frozen_scene=args.frozen_scene,source_hashes=before,q_start=obs['q_start'],q_capture=obs['q_capture'],
                  record_q_start=record_q_start,start_arm_override_deg=args.start_arm_deg,
                  planning_policy={k:config.get(k) for k in ('wrist_branch_limits','posture_preference','contact_search','tool_robot_clearance','execution_lock','native_solver_budget_s')})
    report['planning_mechanisms'] = dict(
        **{k: config.get(k, False) for k in STEP4_SWITCHES},
        cycle_structure=(config.get('cycle_structure') or {}).get('mode'), sent_path_probe=config.get('sent_path_probe','SENT_GRID'),
        parallel_screening=bool(config.get('parallel_screening')), lane_clients=config.get('lane_clients',1),
        concurrent_audits=bool(config.get('concurrent_audits')),
        pipelined_audits=bool(config.get('pipelined_audits')), pipelined_audit_workers=config.get('pipelined_audit_workers'),
        early_scene_upload=bool(config.get('early_scene_upload')), process_geometry_ref=bool(config.get('process_geometry_ref')),
        native_lin_ladder=bool(config.get('native_lin_ladder')), python_switch_interval_s=config.get('python_switch_interval_s'),
        pipelined_audit_mode=config.get('pipelined_audit_mode'), early_holding_postcheck=bool(config.get('early_holding_postcheck')),
        workspace_pair_cache=bool(config.get('workspace_pair_cache')), prepare_processes=config.get('prepare_processes'),
        adaptive_constraints=config.get('adaptive_constraints','PER_GROUP'),
        structured_plan_digest=bool(config.get('structured_plan_digest')), binary_plan_record=bool(config.get('binary_plan_record')),
        parallel_candidate_lanes=config.get('parallel_candidate_lanes',1), native_check_workers=config.get('native_check_workers',0),
        collision_check_mode=config.get('collision_check_mode', 'EXACT'),
        sent_path_audit=config.get('sent_path_audit', 'SAMPLED'),
        planning_module=config.get('planning_module', 'PYTHON'),
        planning_deadline_s=args.planning_deadline_s if args.planning_deadline_s is not None else config.get('planning_deadline_s'),
        worker_start='PREWARMED' if args.prewarm_workers else 'COLD')
    report['loaded_file_sha256'] = config.get('loaded_file_sha256', {})
    report['replay_tool_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    report['source_commit'] = getattr(planner, 'commit', None)
    if lift_state is not None:
        report['lift_state'] = lift_state
    print(json.dumps(dict(boxes=report['boxes'], rejected=[dict(detection_index=r['detection_index'],reason=r['reason'],
        visibility_bounds=(r.get('evidence') or {}).get('visibility_bounds')) for r in rejected],
        scene_objects=report['scene_objects']), ensure_ascii=False))
    failures = []; found = None
    if args.diagnostic_skip_ompl:
        skip_ompl(planner, report)
    try:
        if unmodeled_cartons(scene):
            report['geometry_status']='GEOMETRY_UNRESOLVED'
            failures.append(dict(reason='UNBOUNDED_INSTANCE_GEOMETRY',searched=0,unsearched='ALL_NOT_GENERATED'))
        elif not args.scene_only and boxes and args.plan_cycle_entry:
            plan_cycle_entry(planner, model, obs, scene, boxes, out, report, failures, args.prewarm_workers, args.reset_check, args.move_check,
                             targets=None if args.targets is None else [int(x) for x in args.targets.split(',')],
                             deadline_s=args.planning_deadline_s)
        elif not args.scene_only and boxes:
            world = json.loads(json.dumps(scene['world']))+[dict(id=b['id'], size=b['size_m'], pose=b['pose'], category='carton') for b in boxes]
            selected = {int(x) for x in args.candidates.split(',')} if args.candidates else None
            if args.prewarm_workers:
                prewarm_started = time.monotonic()
                with timing.span('replay.worker_prewarm'):
                    planner.resident_pool().wait_ready(240.)
                    from unloading_sim.workbench.single_carton.multi_target import prewarm as multi_prewarm
                    report['multi_target_pools_prewarmed'] = multi_prewarm(planner)
                report['worker_prewarm_s'] = time.monotonic()-prewarm_started
            planning_entered = timing.now()
            budget = args.planning_deadline_s if args.planning_deadline_s is not None else config.get('planning_deadline_s')
            deadline = None if budget is None else planning_entered+float(budget)
            planner.deadline = deadline
            planner.deadline_reference = None if deadline is None else time.monotonic()
            # debug_near_target_obstacles (2026-11-24); planner stand-ins without it keep the world.
            if hasattr(planner, 'debug_world'):
                world = planner.debug_world(world, boxes, out, print)
            planner.start_task_services(world, out)
            planning = time.monotonic()  # reset below exactly where it was measured before
            progress = lambda text: print(f'[{time.monotonic()-planning:7.1f}s] {text}', flush=True)
            try:
                # Use the production lifecycle, including capability checks,
                # task resets, scene handles and the selected wire protocol.
                planner.start_main_worker(out)
                planner.acquire_workers(out, boxes)
                report['native_output_check_deferral'] = planner.defer_output_check
                q = np.array(obs['q_start']); planning = time.monotonic()
                sampler = thread_sampler.start(lambda: None if planner.evidence is None else planner.evidence._queue)
                shared_world = world
                from unloading_sim.workbench.single_carton.budget import selected_targets
                for box in selected_targets(boxes, None if args.targets is None else [int(x) for x in args.targets.split(',')]):
                    # Same per-target world as plan_cycle (measured touching neighbours, 2026-11-26).
                    world = planner.target_world(shared_world, box, boxes, scene, out) if hasattr(planner, 'target_world') else shared_world
                    with timing.span('plan_cycle.search_box', target=box['id']):
                        if deadline is None: found = planner.search_box(q, world, box, out, progress, lambda: False, failures, selected)
                        else: found = planner.bounded_search(q, world, box, out, progress, lambda: False, failures, selected)
                    if box['id'] in planner.search_counts:
                        planner.search_counts[box['id']].update(phase='DONE' if found is None else 'SEARCH_SUCCEEDED',
                                                              accepted=None if found is None else found['index'])
                    if found: break
                if deadline is not None:
                    report['planning_budget'] = planner.budget_summary(boxes, failures, None, None)
            except PlanningBudgetExhausted as error:
                report['planning_budget'] = planner.budget_summary(boxes, failures, None, error)
                report['planning_budget']['returned_after_deadline_s'] = time.monotonic()-deadline
                print('PLANNING_BUDGET_EXHAUSTED', json.dumps(report['planning_budget']['targets'], ensure_ascii=False), flush=True)
            report['planning_s'] = round(time.monotonic()-planning, 2)
            if locals().get('sampler') is not None:
                (out/'pysample-replay.json').write_text(json.dumps(sampler.stop(), default=str))
            if found and timing.ENABLED:
                measure_plan_tail(planner, found, box, world, scene, obs, out)
            if planner.evidence is not None:
                with timing.span('plan_cycle.evidence_flush'):
                    planner.evidence.flush(timeout=120. if deadline is None else max(0., deadline-time.monotonic()))
            # The enclosing interval ends after blocking worker cleanup below.
    finally:
        if 'planning_entered' in locals():
            report['native_check_pool'] = planner.pool_status
            report['resident_task_start'] = planner.task_start
            with timing.span('plan_cycle.close_workers'):
                planner.release_workers(out)
            timing.add('replay.planning_entry_to_search_end',planning_entered,timing.now()-planning_entered,scope='PARTIAL_REPLAY_NOT_PREPARE_PLAN')
        # Process exit is not a production resident task boundary. Measure
        # teardown separately and wait for it so runs do not overlap workers.
        with timing.span('replay.process_teardown'):
            resident = planner.resident
            planner.close()
            if resident is not None and not resident.wait_closed(60.):
                raise RuntimeError('OFFLINE_REPLAY_WORKER_CLEANUP_INCOMPLETE')
        if authority._plans: raise SystemExit('OFFLINE_REPLAY_MUST_NOT_REGISTER_PERMITS')
        report['failures'] = failures
        (out/'planning-failures.json').write_text(json.dumps(failures,indent=2,ensure_ascii=False,default=str))
        if found:
            report['complete_plan'] = dict(
                status=('COMPLETE_FOUR_STAGE_NATIVE_PLAN_OFFLINE_NOT_EXECUTABLE' if planner.cycle_policy is None else
                        'COMPLETE_START_RELEASE_CYCLE_NATIVE_PLAN_OFFLINE_NOT_EXECUTABLE'),
                cycle_structure=planner.cycle_policy, q_release=planner.q_release,
                target_id=box['id'], candidate_index=found['index'],
                endpoint_screen=found['screen']['conclusion'], active_seal_ids=found['candidate']['active_ids'],
                candidate_lanes=found.get('lanes', 1),
                detach_profile=found['segments'][2]['evidence'].get('detach_profile'),
                seal_check=found['seal'], release=found['release'],
                segments=[dict(stage=s['stage'], points=len(s['prepared']['points']),
                               send_duration_s=s['prepared']['send_duration_s'],
                               native_plan=s['evidence']['native_plan'], sent_path_collision=s['evidence']['sent_path_collision'],
                               planner=s['evidence']['planner'],
                               native_output_check=s['evidence']['planner'].get('native_output_check'),
                               parallel_checkers=s['evidence']['collision_result'].get('parallel_checkers'),
                               sent_path_audit=s['evidence']['collision_result'].get('sent_path_audit'),
                               sent_check_wall_s=s['evidence']['collision_result'].get('wall_s'),
                               probe_states=len(s['prepared']['collision_path']),
                               probe_grid=s['prepared']['collision_sampling'].get('method','SENT_GRID'),
                               j1_direction=s['evidence'].get('j1_direction'))
                          for s in found['segments']])
        after = digest(record)
        if args.frozen_scene:after['site-scene.json']=hashlib.sha256((record/'site-scene.json').read_bytes()).hexdigest()
        report['source_record_unchanged'] = before == after
        (out/'replay-report.json').write_text(json.dumps(report, indent=2, ensure_ascii=False, default=str))
        print('report', out/'replay-report.json')
        if timing.ENABLED:
            # Measurement only, after the replay: all spans of this run.
            events, overhead = timing.recorder.take(replay_started)
            (out/'timing-replay.json').write_text(json.dumps(dict(
                schema='eco65_timing_v1', phase='offline_replay', clock='time.monotonic', task_id=record.name,
                measurement_overhead_s=overhead, events=events), default=str))
        if before != after: raise SystemExit('SOURCE_RECORD_CHANGED')


def skip_ompl(planner, report):
    """Diagnostic for user decision E (2-second planning, 2026-11-23): OMPL fallbacks are not run.

    Every other request is unchanged. A skipped fallback is recorded before it
    would have been dispatched and answers a non-SUCCESS status, so the segment
    is rejected exactly where an exhausted search would reject it. Replays
    with this option are diagnostics, never a configuration or a plan basis.
    """
    original = planner.native_call
    skipped = []
    def native_call(request, folder, name, timeout, cancelled=None, client=None, record_view=None):
        if request.get('pipeline_id') != 'ompl':
            return original(request, folder, name, timeout, cancelled, client, record_view)
        result = dict(status='DIAGNOSTIC_OMPL_FALLBACK_NOT_RUN', failure='DIAGNOSTIC_OMPL_FALLBACK_NOT_RUN',
                      scope='OFFLINE_DIAGNOSTIC_USER_DECISION_E_NOT_A_CONFIGURATION')
        skipped.append(dict(record=name, stage=request.get('stage'), folder=Path(folder).name))
        timing.write_json(Path(folder)/(name+'-native.json'), dict(status='DIAGNOSTIC_NOT_DISPATCHED', result=result,
            request_summary=dict(stage=request.get('stage'), pipeline_id='ompl',
                                 allowed_planning_time_s=request.get('allowed_planning_time_s'))), 'native-record:diagnostic')
        return result
    planner.native_call = native_call
    report['diagnostic_skip_ompl'] = dict(scope='OFFLINE_DIAGNOSTIC_USER_DECISION_E_NOT_A_CONFIGURATION', skipped=skipped)


def plan_cycle_entry(planner, model, obs, scene, boxes, out, report, failures, prewarm, reset_check=False, move_check=None, targets=None,
                     deadline_s=None):
    """Measurement: the production ``plan_cycle`` from its entry to PLAN_READY.

    Same path as ``runtime.prepare_plan``: lifecycle task copy, search, binding,
    segment registration, complete plan, evidence flush and ``Cycle.ready`` in
    ``finalize``, then the record commit. The observation carries a synthetic
    LIVE stamp of this process's session (tools/check_step4_mechanisms.py does
    the same); this process has no device, executor or operator session, and
    the in-process permits are invalidated as soon as the call returns. The
    task folder's complete-plan.json is renamed to complete-plan-NOT-EXECUTABLE.json.
    """
    from unloading_sim.workbench.contracts import Stamp
    from unloading_sim.workbench.single_carton.cycle import Cycle
    if prewarm:
        started = time.monotonic()
        with timing.span('replay.worker_prewarm'):
            planner.resident_pool().wait_ready(240.)
            from unloading_sim.workbench.single_carton.multi_target import prewarm as multi_prewarm
            report['multi_target_pools_prewarmed'] = multi_prewarm(planner)
        report['worker_prewarm_s'] = time.monotonic()-started
        # A field task finds its layout loaded: its own scene was built with it in the same process (site_layout cache).
        from unloading_sim.workbench.single_carton import site_layout
        with timing.span('replay.layout_loaded_as_after_observation'):
            report['layout_loaded_before_entry'] = site_layout.prebuild(planner.site, ROOT, obs.get('lift_state') or scene.get('observation_lift_state'))
    q = np.asarray(obs['q_start'], float)
    observation = SimpleNamespace(q_start=tuple(q), world_tcp_start=model.tcp(q).tolist(),
        frame=SimpleNamespace(stamp=Stamp.receive(), observation_id=scene['observation_id']),
        robot_sample={'source': 'LIVE'}, lift_state=(scene.get('observation_lift_state')),
        metadata=lambda: dict(observation_id=scene['observation_id'], source='OFFLINE_REPLAY_SYNTHETIC_IN_PROCESS_LIVE_STAMP',
                              q_start=list(q), q_capture=obs.get('q_capture')))
    from unloading_sim.workbench.single_carton import field_layered
    if field_layered.enabled(planner.site):
        # Recorded RGB-D and measured board evidence, never a simulated calibration.
        # This process has no actuator connection. It tears down its authority below.
        from dataclasses import replace
        observation.frame.stamp=replace(observation.frame.stamp,received_monotonic_ns=obs['stamp']['received_monotonic_ns'])
        observation.generation=obs['generation']
        observation.lift_state=obs['lift_state']
        observation.lift_evidence=obs['lift_evidence']
        observation.world_camera=obs['T_world_camera']
        with np.load(out/'observation.npz',allow_pickle=False) as data, np.load(out/'segmentation.npz',allow_pickle=False) as masks:
            observation.frame.rgb=data['rgb']
            observation.frame.depth=data['depth']
            observation.frame.depth_scale_m=obs['depth_scale_m']
            observation.frame.intrinsics=obs['intrinsics']
            result=SimpleNamespace(masks={int(k[5:]):masks[k] for k in masks.files if k.startswith('mask_')})
            boxes,scene,targets=field_layered.prepare(planner.site,planner.release_policy,observation,boxes,result,
                scene,targets,lambda:False,record=lambda **event:report.update(field_preparation=event))
        report['field_replay']='RECORDED_LIFT_AND_RGBD_NO_HARDWARE'
    marks = {}
    class Vacuum:
        holding = False
    def finish(plan, guard):
        guard('CYCLE_READY')
        if field_layered.enabled(planner.site):
            report['field_release_check']=field_layered.check_plan(planner,plan)
        cycle = Cycle(None, Vacuum(), {}, lambda **event: None, None, None)
        with timing.span('prepare_plan.cycle_ready'):
            cycle.ready(out.name, plan, digest_memo=getattr(planner, 'digest_memo', lambda: None)())
        marks['plan_ready'] = timing.now()
    progress = lambda text: print(f'[{time.monotonic()-entered:7.1f}s] {text}', flush=True)
    sampler = thread_sampler.start(lambda: None if planner.evidence is None else planner.evidence._queue)
    entered = timing.now(); plan = None
    try:
        with timing.span('replay.plan_cycle_entry'):
            plan = planner.plan_cycle(observation, boxes, out, progress, targets, lambda: False, scene=scene, finalize=finish,
                                      **({} if deadline_s is None else dict(deadline=time.monotonic()+float(deadline_s))))
    except Exception as error:
        report['plan_cycle_entry_error'] = f'{type(error).__name__}: {error}'[:2000]
    returned = timing.now()
    # record_only_audits AFTER_PLAN_READY_ASYNC (2026-12-03): wait (outside the measured entry) for the
    # deferred record-only audits so their records are complete before teardown.
    if hasattr(planner, 'wait_record_audits'):
        waiting = time.monotonic(); planner.wait_record_audits(600.)
        report['record_only_audits_after_return_s'] = time.monotonic() - waiting
    if reset_check and plan:
        checks = []
        points = lambda k: plan['segments'][k]['package']['prepared']['points']
        for label, q in (('MID_APPROACH', points(0)[len(points(0))//2]['q']), ('CONTACT_POSE', points(1)[-1]['q']),
                         ('MID_DETACH', points(2)[len(points(2))//2]['q'])):
            started = time.monotonic()
            try:
                r = planner.plan_reset(q, plan, out, progress)
                checks.append(dict(start=label, status='PLAN_READY', stages=r['stages'], duration_s=r['duration_s'], planning_s=time.monotonic()-started))
            except Exception as error:
                checks.append(dict(start=label, status='FAILED', error=f'{type(error).__name__}: {error}'[:600], planning_s=time.monotonic()-started))
            print('reset_check', json.dumps(checks[-1], ensure_ascii=False), flush=True)
        report['reset_check'] = checks
    if move_check is not None:
        started = time.monotonic()
        try:
            r = planner.plan_move_to(q, np.deg2rad(move_check), boxes[0], out, progress)
            seg = r['segments'][0]['package']
            report['move_check'] = dict(status='PLAN_READY', duration_s=r['duration_s'], planning_s=time.monotonic()-started,
                                        planner=seg['evidence'].get('planner'), q_now=r['q_now'], goal=r['q_start'])
        except Exception as error:
            report['move_check'] = dict(status='FAILED', error=f'{type(error).__name__}: {error}'[:800], planning_s=time.monotonic()-started)
        print('move_check', json.dumps(report['move_check'], ensure_ascii=False)[:600], flush=True)
    if sampler is not None:
        (out/'pysample-replay.json').write_text(json.dumps(sampler.stop(), default=str))
    permits = len(planner.authority._plans)
    planner.authority.invalidate()
    if (out/'complete-plan.json').is_file():
        (out/'complete-plan.json').replace(out/'complete-plan-NOT-EXECUTABLE.json')
    report['plan_cycle_entry_record_format'] = 'BINARY_PLAN_RECORD' if planner.site.get('binary_plan_record') else 'JSON'
    from unloading_sim.workbench.single_carton import native_kernels
    if native_kernels.verifying():
        report['native_kernel_verification'] = native_kernels.verification()
        from unloading_sim.workbench.single_carton import box_recovery_options
        report['box_recovery_verification'] = box_recovery_options.verification()
    report['plan_cycle_entry'] = dict(
        scope='OFFLINE_MEASUREMENT_SYNTHETIC_IN_PROCESS_LIVE_STAMP_NOT_EXECUTABLE',
        entry_to_plan_ready_s=None if 'plan_ready' not in marks else marks['plan_ready']-entered,
        entry_to_return_s=returned-entered, outcome='PLAN_READY' if plan else 'NO_PLAN',
        permits_registered_in_process=permits, permits_invalidated_before_return=True,
        candidate_index=None if plan is None else plan['candidate_index'],
        segments=None if plan is None else [dict(stage=s['stage'], points=len(s['package']['prepared']['points']),
            send_duration_s=s['package']['prepared']['send_duration_s'], planner=s['package']['evidence']['planner'],
            probe_states=s['package']['evidence']['collision_result']['probe_states'],
            sent_path_audit=s['package']['evidence']['collision_result'].get('sent_path_audit'),
            first_q=s['package']['prepared']['points'][0]['q'], last_q=s['package']['prepared']['points'][-1]['q'])
            for s in plan['segments']])
    pf = out/'planning-failures.json'
    if pf.is_file():
        data = json.loads(pf.read_text()); failures.extend(data['failures'] if isinstance(data, dict) else data)
    else:
        failures.extend(getattr(planner, 'task_failures', None) or [])
    print('plan_cycle_entry', json.dumps({k: v for k, v in report['plan_cycle_entry'].items() if k != 'segments'}), flush=True)


def measure_plan_tail(planner, found, box, world, scene, obs, out):
    """Time what ``plan_cycle`` does after the search, without minting any permit.

    The same binding rehash, the digest that ``Authority.register`` takes of each
    segment package, the ``complete-plan.json`` serialization/write and the
    ``Cycle.ready`` plan digest, on an equivalently shaped plan. Nothing is
    registered; the written measurement file is removed at once. The segments
    are kept for the fake-IO scheduling measurement as NOT_EXECUTABLE data.
    """
    from unloading_sim.workbench.controlled.trajectory import digest as content_digest
    from unloading_sim.workbench.single_carton.config import start_joint_check
    candidate = found['candidate']; attachment = found['attachment']; release = found['release']
    size = np.array(box['size_m']); mass = planner.site['carton_mass_kg']
    planner.cycle_binding = dict(task_id=Path(out).name, observation=obs, target=box, world=content_digest(world),
        candidate=candidate, attachment=np.asarray(attachment).tolist(), release=release,
        expected_attachment='PLANNED_NOT_PHYSICALLY_CONFIRMED', site_scene=scene, release_world=world,
        payload_mass_properties=dict(mass_kg=mass, com_box_m=[0., 0., 0.],
            inertia_box_kg_m2=(mass/12*np.diag([size[1]**2+size[2]**2, size[0]**2+size[2]**2, size[0]**2+size[1]**2])).tolist(),
            basis='USER_CONFIRMED_2_KG_UNIFORM_CUBOID_INERTIA_ESTIMATE'))
    try:
        with timing.span('plan_cycle.binding'): binding = planner.binding()
        segments = []
        for s in found['segments']:
            package = dict(schema=planner.authority.schema, session='MEASUREMENT_ONLY_NO_SESSION', plan_id='0'*32,
                           prepared=s['prepared'], binding=binding, evidence=s['evidence'])
            with timing.span('authority.register_digest', stage=s['stage'], equivalent=True): content_digest(package)
            segments.append(dict(stage=s['stage'], package=package))
        start_policy = start_joint_check(planner.site)
        plan = dict(binding=binding, segments=segments, target=box, candidate=candidate, release=release,
                    start_joint_check=start_policy, q_start=list(obs['q_start']), T_world_tcp_start=obs.get('T_world_tcp_start'),
                    full_path_validated=True, candidate_index=found['index'], endpoint_screen=found['screen']['conclusion'],
                    cycle_structure=planner.cycle_policy, q_release=planner.q_release,
                    candidate_lanes=found.get('lanes', 1), hardware_execution='NOT_RUN',
                    duration_s=sum(s['prepared']['send_duration_s'] for s in found['segments']))
        probe = Path(out)/'tail-measurement-NOT-A-PLAN.json'
        timing.write_json(probe, plan, 'complete-plan.json'); probe.unlink()
        with timing.span('prepare_plan.cycle_ready', equivalent=True): content_digest(plan)
        for s in segments:
            with timing.span('child.submit.trajectory_package_json_dumps', stage=s['stage'], equivalent=True):
                text = json.dumps(s['package'], indent=2, allow_nan=False)
            timing.add('child.submit.trajectory_package_bytes', timing.now(), 0., stage=s['stage'], bytes=len(text), equivalent=True)
        (Path(out)/'measurement-segments-NOT-EXECUTABLE.json').write_text(json.dumps(dict(
            status='MEASUREMENT_INPUT_NOT_EXECUTABLE_NO_PERMIT', binding=binding, candidate=candidate, target=box,
            release=release, q_start=list(obs['q_start']), attachment=np.asarray(attachment).tolist(),
            segments=[dict(stage=s['stage'], prepared=s['prepared'], evidence=s['evidence']) for s in found['segments']]),
            default=str))
    finally:
        planner.cycle_binding = None


if __name__ == '__main__':
    main()
