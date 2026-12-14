"""Fixed base/mast remount, shared by native FK, collision, USD and replay."""
from copy import deepcopy
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

from .model import ROOT, URDF, check_transform, transform
from .camera_installation import pole_axis, installation_fingerprint
from ..moveit2_backend import digest

CONFIG = ROOT/'configs/workcells/eco65_base_mast_remount_v3.yaml'


def remount_transforms(scene, config):
    """World yaw is compared at identical raw J1, not by editing joint angles."""
    incremental = config['schema'] == 'eco65_incremental_mast_remount_v2'
    previous = scene.get('layout_installation')
    if (config['schema'] not in ('eco65_base_mast_remount_v1', 'eco65_incremental_mast_remount_v2')
            or config['enable_hardware'] or (previous and not incremental)):
        raise ValueError('LAYOUT_REMOUNT_CONFIG_OR_SOURCE_INVALID')
    if incremental and (not previous or previous['config']['geometry_revision'] != config['previous_geometry_revision']):
        raise ValueError('LAYOUT_REMOUNT_PREVIOUS_REVISION_MISMATCH')
    old_rpy = np.asarray(scene.get('base_rpy_rad', [0., 0., 0.]), float)
    if not np.allclose(old_rpy[:2], 0.):
        raise ValueError('LAYOUT_REMOUNT_REQUIRES_VERTICAL_J1')
    old_base = Rotation.from_euler('xyz', old_rpy).as_matrix()
    new_base = Rotation.from_euler('z', config['robot_base_yaw_deg'], degrees=True).as_matrix()
    if incremental and not np.allclose(new_base, old_base, atol=1e-12, rtol=0):
        raise ValueError('MAST_ONLY_REMOUNT_CANNOT_MOVE_ROBOT_BASE')
    world_delta = Rotation.from_euler('z', config['mast_world_yaw_delta_deg'], degrees=True).as_matrix()
    mast = scene['mast']; M = check_transform(mast['T_link1_mast'])
    # Rotate about the J1 line through the parent origin. Its vertical location
    # is invariant, so the existing installation height remains unchanged.
    L = transform(rotation=new_base.T@world_delta@old_base)
    new_M = L@M
    axis = pole_axis(mast); p = np.asarray(axis['point_mast_m'])
    C = check_transform(scene['permanent_camera']['T_mast_optical'])
    expected_camera = old_base@M[:3,:3]@C[:3,:3]
    if config['camera_orientation'] == 'WORLD_HEADING_AT_REFERENCE_J1':
        reference = Rotation.from_euler('z', config['camera_reference_raw_j1_rad']).as_matrix()
        before = reference@expected_camera
        forward = before[:, 2]
        pitch = np.radians(config['camera_downward_pitch_deg'])
        heading = np.asarray(config['camera_horizontal_heading_D'], float)
        if (not np.allclose(heading, [0., 1., 0.], atol=1e-12, rtol=0)
                or abs(config['camera_downward_pitch_deg']-30.) > 1e-10
                or abs(forward[2]+np.sin(pitch)) > 1e-10):
            raise ValueError('CAMERA_HEADING_OR_EXISTING_PITCH_INVALID')
        yaw = np.arctan2(heading[1], heading[0])-np.arctan2(forward[1], forward[0])
        desired = Rotation.from_euler('z', yaw).as_matrix()@before
        expected_camera = reference.T@desired
        horizontal_axis = new_base@reference@new_M[:3,:3]@np.array([1., 0., 0.])
        if abs(abs(horizontal_axis[0])-1.) > 1e-10:
            raise ValueError('MAST_HORIZONTAL_AXIS_NOT_PARALLEL_TO_X')
    elif config['camera_orientation'] != 'PRESERVE_WORLD_ORIENTATION_AT_SAME_RAW_J1':
        raise ValueError('CAMERA_ORIENTATION_MODE_INVALID')
    R = new_M[:3,:3].T@new_base.T@expected_camera@C[:3,:3].T
    if not np.allclose(R@[0., 0., 1.], [0., 0., 1.], atol=1e-10):
        raise ValueError('CAMERA_ADJUSTMENT_MUST_ROTATE_ABOUT_POLE_Z')
    A = transform(p-R@p, R)
    switch = new_base@np.asarray(config['switch_face_normal_base'])
    if not np.allclose(switch, config['switch_face_normal_D'], atol=1e-12):
        raise ValueError('SWITCH_FACE_NOT_MINUS_X')
    return dict(old_base=old_base, new_base=new_base, local_mast_delta=L,
                old_mast=M, new_mast=new_M, camera_counterrotation=A, axis=axis,
                expected_camera_world_orientation_at_j1_zero=expected_camera)


def apply_layout_installation(scene, config, output, root=ROOT):
    """Reorient unchanged supplier parts and regenerate only the derived seat."""
    from .native_io import file_hash
    import trimesh
    from eco65_mast_seating import conformal_seat, vertical_seating
    from build_eco65_native_12carton import _convex

    root = Path(root); out = Path(output); out.mkdir(parents=True, exist_ok=False)
    t = remount_transforms(scene, config)
    result = deepcopy(scene); mast = result['mast']; camera = result['permanent_camera']
    M, N, A = t['old_mast'], t['new_mast'], t['camera_counterrotation']
    result['base_rpy_rad'] = [0., 0., float(np.radians(config['robot_base_yaw_deg']))]
    mast['T_link1_mast'] = N.tolist()
    # Part 019 is the round pole with integral upper pocket. Turn it in its
    # circular lower clamp; keep the pocket, pitch adapters and camera rigid.
    # This preserves their actual connections without stretching the risers.
    moving = set(config['camera_counterrotation_part_ids'])
    if moving != {'mast_part_019'}:
        raise ValueError('LAYOUT_CAMERA_COUNTERROTATION_INVENTORY_INVALID')
    for part in mast['parts']:
        if part['id'] in moving:
            part['T_mast'] = (A@check_transform(part.get('T_mast', np.eye(4)))).tolist()
    for key in ('T_mast_CAD', 'T_mast_optical'):
        camera[key] = (A@check_transform(camera[key])).tolist()
    for row in camera['pitch_adapter']:
        row['T_mast'] = (A@check_transform(row['T_mast'])).tolist()
    mount = camera['mount']
    mount['pivot_mast_m'] = (A@np.r_[mount['pivot_mast_m'], 1.])[:3].tolist()
    mount['axis_mast'] = (A[:3,:3]@mount['axis_mast']).tolist()
    camera['T_link1_optical'] = (N@camera['T_mast_optical']).tolist()
    f = np.asarray(camera['T_link1_optical'])[:3,2]
    heading = float(np.degrees(np.arctan2(-f[1], -f[0])))
    mount['heading_from_link1_minus_X_deg'] = heading
    mast['T_mast_camera'] = camera['T_mast_optical']
    mast['relative_heading_deg'] = heading
    camera['layout_remount'] = dict(schema=config['schema'],
        reference=config['rotation_reference'], optical_orientation=config['camera_orientation'],
        old_T_link1_optical=scene['permanent_camera']['T_link1_optical'],
        old_base_rpy_rad=scene.get('base_rpy_rad', [0.,0.,0.]),
        new_base_rpy_rad=result['base_rpy_rad'],
        T_camera_counterrotation_mast=A.tolist(), counterrotated_mast_parts=sorted(moving),
        mechanical_relation='ROUND_POLE_REINDEXED_IN_UNCHANGED_LOWER_CLAMP',
        source_camera_installation_fingerprint=installation_fingerprint(scene['permanent_camera']))
    if config['camera_orientation'] == 'WORLD_HEADING_AT_REFERENCE_J1':
        camera['layout_remount'].update(
            reference_raw_j1_rad=config['camera_reference_raw_j1_rad'],
            horizontal_heading_D=config['camera_horizontal_heading_D'],
            downward_pitch_deg=config['camera_downward_pitch_deg'])
    calibration = camera['calibration']
    calibration.update(T_parent_child=camera['T_link1_optical'], prior_calibration_valid=False,
        installation_fingerprint=installation_fingerprint(camera))
    result['camera_extrinsics'] = deepcopy(calibration)

    # The old seat was fitted to the old bracket yaw. Build a fresh seat from
    # the same official link surface and the rotated original bracket, at the
    # unchanged installation height; do not leave old invisible collision cells.
    part = next(p for p in mast['parts'] if p['id']=='mast_part_001')
    robot_path = URDF.parents[1]/'meshes/link_1.STL'
    robot = trimesh.load(robot_path, force='mesh', process=False)
    bracket = trimesh.load(root/part['visual'], force='mesh', process=False)
    upper = bracket.triangles@N[:3,:3].T+N[:3,3]
    seating = vertical_seating(robot.triangles, upper)
    if seating['upper_z_translation_m'] > 1e-7:
        raise ValueError('REMOUNTED_BRACKET_INTERSECTS_OFFICIAL_LINK')
    v, f, seat_report = conformal_seat(robot.triangles, upper,
                                      max_thickness_m=config['seat_max_thickness_m'])
    seat_mesh = trimesh.Trimesh(v, f, process=False)
    seat_path = out/'mounting_seat.obj'; seat_mesh.export(seat_path, digits=17)
    relative = seat_path.relative_to(root).as_posix(); sha = file_hash(seat_path)
    interface = mast['mount_interface']
    interface.update(source='Original rotated bracket and official link_1 surfaces; unchanged Z',
        contact_witness_link1_m=seating['witness']['contact_m'],
        remount_geometry_revision=config['geometry_revision'])
    interface['seat'].update(mesh=relative, sha256=sha)
    assets = {relative: sha}
    rows = []
    parts = {p['id']:p for p in mast['parts']}
    adapters = {'eco65_camera_'+p['name']:p for p in camera['pitch_adapter']}
    removed_seat_ids = []
    for row in result['moving_attachments']:
        role = row['role']
        if role=='permanent_mounting_seat':
            removed_seat_ids.append(row['id']); continue
        if role=='permanent_mast':
            local = parts[row['source']['part_id']].get('T_mast', np.eye(4))
            row['T_parent_local'] = (N@local).tolist()
        elif role=='permanent_camera':
            row['T_parent_local'] = (N@camera['T_mast_CAD']).tolist()
        elif role=='permanent_camera_adapter':
            definition = adapters[row['id']]
            row['T_parent_local'] = (N@definition['T_mast']).tolist()
            row['source'].update(definition=deepcopy(definition),camera_mount=deepcopy(mount))
        rows.append(row)
    # Spatially local hulls retain the established seat approximation.
    cells = seat_mesh.split(only_watertight=False); groups = {}
    for i, cell in enumerate(cells):
        if not cell.is_watertight or not cell.is_convex:
            raise ValueError('REMOUNT_SEAT_CELL_NOT_CLOSED_CONVEX')
        key = tuple(np.floor(cell.vertices.mean(0)[:2]/.005).astype(int))
        groups.setdefault(key, []).append(i)
    seat_ids = []
    for i, key in enumerate(sorted(groups)):
        indices = groups[key]
        solid, _ = _convex(trimesh.util.concatenate([cells[j] for j in indices]))
        ident = f'eco65_mast_mounting_seat__convex_{i:03d}'
        dest = out/(ident+'.obj'); solid.export(dest, digits=17)
        path = dest.relative_to(root).as_posix(); assets[path] = file_hash(dest); seat_ids.append(ident)
        rows.append(dict(id=ident,parent_link='link_1',T_parent_local=np.eye(4).tolist(),
            mesh=path,mesh_sha256=assets[path],role='permanent_mounting_seat',
            source=dict(mesh=relative,sha256=sha,decomposition='source_cells_local_conservative_hulls',
                        cell_indices=indices,source_cell_count=len(cells),grouping_pitch_m=.005)))
    result['moving_attachments'] = rows
    interfaces = [r for r in result['fixed_attachment_interfaces'] if r['attachment_id'] not in removed_seat_ids]
    for row in interfaces: row['source'] = deepcopy(interface)
    interfaces += [dict(parent_link='link_1',attachment_id=ident,maximum_penetration_m=.0004,
                       source=deepcopy(interface)) for ident in seat_ids]
    result['fixed_attachment_interfaces'] = interfaces
    error = float(np.max(abs(t['new_base']@N[:3,:3]@np.asarray(camera['T_mast_optical'])[:3,:3]
                             -t['expected_camera_world_orientation_at_j1_zero'])))
    if error > 1e-10: raise ValueError('REMOUNT_CAMERA_WORLD_ORIENTATION_INCORRECT')
    result['layout_installation'] = dict(config=deepcopy(config),
        old_base_rpy_rad=scene.get('base_rpy_rad',[0.,0.,0.]),new_base_rpy_rad=result['base_rpy_rad'],
        old_T_link1_mast=M.tolist(),new_T_link1_mast=N.tolist(),
        camera_world_orientation_max_error=error,
        switch_face_normal_D=(t['new_base']@config['switch_face_normal_base']).tolist(),
        seat_geometry=seat_report,bracket_seating=seating,
        replaced_seat_collision_ids=removed_seat_ids,new_seat_collision_ids=seat_ids,
        source_scene_fingerprint=scene['scene_fingerprint'])
    result['scene_fingerprint'] = digest({k:v for k,v in result.items() if k!='scene_fingerprint'})
    return result, assets


BAR_YAW_SCHEMA = 'eco65_mast_bar_yaw_v1'


def apply_bar_yaw(scene, config, output, root=ROOT):
    """User decision 2026-11-25: only the horizontal bar on J1 (mast_part_001)
    turns about the J1 axis by ``yaw_deg``; the vertical pole with its lower
    clamp, the pitch mount and the camera keep their current poses. The derived
    seat between the bar and the official link_1 surface is regenerated at the
    unchanged installation height, exactly as for a whole-mast remount.
    Collision model only.
    """
    from .native_io import file_hash
    import trimesh
    from eco65_mast_seating import conformal_seat, vertical_seating
    from build_eco65_native_12carton import _convex

    yaw = config.get('yaw_deg')
    if (config.get('schema') != BAR_YAW_SCHEMA or config.get('enable_hardware')
            or config.get('part_ids') != ['mast_part_001'] or config.get('pivot') != 'J1_AXIS'
            or type(yaw) not in (int, float) or not np.isfinite(yaw) or not -360. < yaw < 360.
            or not str(config.get('basis', '')).strip()
            or type(config.get('seat_max_thickness_m')) not in (int, float) or not 0 < config['seat_max_thickness_m'] <= .05):
        raise ValueError('MAST_BAR_YAW_CONFIG_INVALID')
    if scene['mast'].get('bar_yaw'):
        raise ValueError('MAST_BAR_YAW_ALREADY_APPLIED')
    root = Path(root); out = Path(output); out.mkdir(parents=True, exist_ok=False)
    result = deepcopy(scene); mast = result['mast']
    M = check_transform(mast['T_link1_mast'])
    # The J1 line (link_1 Z through its origin) expressed in the mast frame.
    point = (np.linalg.inv(M)@np.array([0., 0., 0., 1.]))[:3]
    if not np.allclose(M[:3, :3].T@[0., 0., 1.], [0., 0., 1.], atol=1e-12):
        raise ValueError('MAST_BAR_YAW_REQUIRES_VERTICAL_MAST_FRAME')
    R = Rotation.from_euler('z', yaw, degrees=True).as_matrix()
    B = transform(point-R@point, R)
    part = next(p for p in mast['parts'] if p['id'] == 'mast_part_001')
    old_T = check_transform(part.get('T_mast', np.eye(4)))
    part['T_mast'] = (B@old_T).tolist()
    bar = M@check_transform(part['T_mast'])

    robot_path = URDF.parents[1]/'meshes/link_1.STL'
    robot = trimesh.load(robot_path, force='mesh', process=False)
    bracket = trimesh.load(root/part['visual'], force='mesh', process=False)
    upper = bracket.triangles@bar[:3, :3].T+bar[:3, 3]
    seating = vertical_seating(robot.triangles, upper)
    if seating['upper_z_translation_m'] > 1e-7:
        raise ValueError('ROTATED_BAR_INTERSECTS_OFFICIAL_LINK')
    v, f, seat_report = conformal_seat(robot.triangles, upper, max_thickness_m=config['seat_max_thickness_m'])
    seat_mesh = trimesh.Trimesh(v, f, process=False)
    seat_path = out/'mounting_seat.obj'; seat_mesh.export(seat_path, digits=17)
    relative = seat_path.relative_to(root).as_posix(); sha = file_hash(seat_path)
    interface = mast['mount_interface']
    interface.update(source='Original bar turned about J1 and official link_1 surfaces; unchanged Z',
                     contact_witness_link1_m=seating['witness']['contact_m'], bar_yaw_deg=float(yaw))
    interface['seat'].update(mesh=relative, sha256=sha)
    assets = {relative: sha}
    rows = []; removed_seat_ids = []; moved = 0
    for row in result['moving_attachments']:
        if row['role'] == 'permanent_mounting_seat':
            removed_seat_ids.append(row['id']); continue
        if row['role'] == 'permanent_mast' and row['source']['part_id'] == 'mast_part_001':
            row['T_parent_local'] = bar.tolist(); moved += 1
        rows.append(row)
    if not moved:
        raise ValueError('MAST_BAR_ATTACHMENTS_NOT_FOUND')
    cells = seat_mesh.split(only_watertight=False); groups = {}
    for i, cell in enumerate(cells):
        if not cell.is_watertight or not cell.is_convex:
            raise ValueError('REMOUNT_SEAT_CELL_NOT_CLOSED_CONVEX')
        key = tuple(np.floor(cell.vertices.mean(0)[:2]/.005).astype(int))
        groups.setdefault(key, []).append(i)
    seat_ids = []
    for i, key in enumerate(sorted(groups)):
        indices = groups[key]
        solid, _ = _convex(trimesh.util.concatenate([cells[j] for j in indices]))
        ident = f'eco65_mast_mounting_seat__convex_{i:03d}'
        dest = out/(ident+'.obj'); solid.export(dest, digits=17)
        path = dest.relative_to(root).as_posix(); assets[path] = file_hash(dest); seat_ids.append(ident)
        rows.append(dict(id=ident, parent_link='link_1', T_parent_local=np.eye(4).tolist(),
            mesh=path, mesh_sha256=assets[path], role='permanent_mounting_seat',
            source=dict(mesh=relative, sha256=sha, decomposition='source_cells_local_conservative_hulls',
                        cell_indices=indices, source_cell_count=len(cells), grouping_pitch_m=.005)))
    result['moving_attachments'] = rows
    interfaces = [r for r in result['fixed_attachment_interfaces'] if r['attachment_id'] not in removed_seat_ids]
    for row in interfaces: row['source'] = deepcopy(interface)
    interfaces += [dict(parent_link='link_1', attachment_id=ident, maximum_penetration_m=.0004,
                        source=deepcopy(interface)) for ident in seat_ids]
    result['fixed_attachment_interfaces'] = interfaces
    mast['bar_yaw'] = dict(config=deepcopy(config), T_new_from_old_mast=B.tolist(), old_T_mast=old_T.tolist(),
        moved_attachments=moved, fixed='POLE_LOWER_CLAMP_PITCH_MOUNT_AND_CAMERA_UNCHANGED',
        seat_geometry=seat_report, bracket_seating=seating,
        replaced_seat_collision_ids=removed_seat_ids, new_seat_collision_ids=seat_ids,
        source_scene_fingerprint=scene['scene_fingerprint'])
    result['scene_fingerprint'] = digest({k: v for k, v in result.items() if k != 'scene_fingerprint'})
    return result, assets


POLE_TO_BAR_END_SCHEMA = 'eco65_mast_pole_to_bar_end_v1'


def apply_pole_to_bar_end(scene, config):
    """User decision 2026-11-25: after the bar turn (``apply_bar_yaw``), the
    vertical pole with its pitch mount and camera moves to the bar's far end
    and is connected to it again. The lower clamp is fixed to the bar end, so
    it turns with the bar about J1; the pole, the pitch mount and the camera
    keep their orientation and are translated so that the pole axis is where
    the bar turn took the clamp (the round pole sits in the clamp at any
    index). No seat changes. Collision model only.
    """
    from .camera_installation import pole_axis, installation_fingerprint
    if (config.get('schema') != POLE_TO_BAR_END_SCHEMA or config.get('enable_hardware')
            or config.get('clamp_part_ids') != ['mast_part_010'] or config.get('pole_part_ids') != ['mast_part_019']
            or not str(config.get('basis', '')).strip()):
        raise ValueError('MAST_POLE_TO_BAR_END_CONFIG_INVALID')
    bar = scene['mast'].get('bar_yaw')
    if not bar:
        raise ValueError('MAST_POLE_TO_BAR_END_REQUIRES_BAR_YAW')
    if scene['mast'].get('pole_to_bar_end'):
        raise ValueError('MAST_POLE_TO_BAR_END_ALREADY_APPLIED')
    result = deepcopy(scene); mast = result['mast']; camera = result['permanent_camera']
    B = check_transform(bar['T_new_from_old_mast'])
    parts = {p['id']: p for p in mast['parts']}
    p = np.asarray(pole_axis(mast)['point_mast_m'])
    # pole_axis reads the original CAD face; apply the pole's own placement.
    pole_T = check_transform(parts['mast_part_019'].get('T_mast', np.eye(4)))
    p_now = (pole_T@np.r_[p, 1.])[:3]
    target = (B@np.r_[p_now, 1.])[:3]
    D = transform(target-p_now, np.eye(3))
    clamp_old = check_transform(parts['mast_part_010'].get('T_mast', np.eye(4)))
    parts['mast_part_010']['T_mast'] = (B@clamp_old).tolist()
    parts['mast_part_019']['T_mast'] = (D@pole_T).tolist()
    old_camera = deepcopy(camera)
    for key in ('T_mast_CAD', 'T_mast_optical'):
        camera[key] = (D@check_transform(camera[key])).tolist()
    for row in camera['pitch_adapter']:
        row['T_mast'] = (D@check_transform(row['T_mast'])).tolist()
    mount = camera['mount']
    mount['pivot_mast_m'] = (D@np.r_[mount['pivot_mast_m'], 1.])[:3].tolist()
    M = check_transform(mast['T_link1_mast'])
    camera['T_link1_optical'] = (M@check_transform(camera['T_mast_optical'])).tolist()
    mast['T_mast_camera'] = camera['T_mast_optical']
    mast['pole_to_bar_end'] = dict(config=deepcopy(config), pole_axis_before_mast_m=p_now.tolist(),
        pole_axis_after_mast_m=target.tolist(), translation_mast_m=(target-p_now).tolist(),
        T_clamp_new_from_old_mast=B.tolist(), mechanical_relation='CLAMP_FIXED_TO_BAR_END_ROUND_POLE_KEEPS_ORIENTATION',
        source_scene_fingerprint=scene['scene_fingerprint'])
    camera['pole_to_bar_end'] = dict(translation_mast_m=(target-p_now).tolist(), old_T_link1_optical=old_camera['T_link1_optical'],
        source_camera_installation_fingerprint=installation_fingerprint(old_camera))
    camera['calibration'].update(T_parent_child=camera['T_link1_optical'], prior_calibration_valid=False,
                                 installation_fingerprint=installation_fingerprint(camera))
    result['camera_extrinsics'] = deepcopy(camera['calibration'])
    adapters = {'eco65_camera_'+r['name']: r for r in camera['pitch_adapter']}
    moved = {'mast_part_010': 0, 'mast_part_019': 0, 'camera': 0}
    for row in result['moving_attachments']:
        if row['role'] == 'permanent_mast' and row['source']['part_id'] in ('mast_part_010', 'mast_part_019'):
            row['T_parent_local'] = (M@check_transform(parts[row['source']['part_id']]['T_mast'])).tolist()
            moved[row['source']['part_id']] += 1
        elif row['role'] == 'permanent_camera':
            row['T_parent_local'] = (M@check_transform(camera['T_mast_CAD'])).tolist(); moved['camera'] += 1
        elif row['role'] == 'permanent_camera_adapter':
            definition = adapters[row['id']]
            row['T_parent_local'] = (M@check_transform(definition['T_mast'])).tolist(); moved['camera'] += 1
            row['source'] = dict(row.get('source', {}), definition=deepcopy(definition), camera_mount=deepcopy(mount))
    if not moved['mast_part_010'] or not moved['mast_part_019'] or moved['camera'] != len(camera['parts'])+len(camera['pitch_adapter']):
        raise ValueError('MAST_POLE_TO_BAR_END_ATTACHMENTS_INCOMPLETE')
    mast['pole_to_bar_end']['moved_attachments'] = moved
    result['scene_fingerprint'] = digest({k: v for k, v in result.items() if k != 'scene_fingerprint'})
    return result


CAMERA_DROP_SCHEMA = 'eco65_camera_drop_v1'


def apply_camera_drop(scene, config):
    """User decision 2026-11-25: the mast is rebuilt as modelled except that the
    camera sits lower, moved straight down along link_1 -Z by ``drop_m``. The
    field extrinsics file stays unchanged ("就用现在的标定文件"); the drop is
    taken from its optical-centre height. ``move_pitch_mount`` says whether the
    pitch mount (risers, journals, saddle) moved down with the camera. The pole,
    the bar, the clamp and the seat stay. Collision model only.
    """
    drop = config.get('drop_m')
    if (config.get('schema') != CAMERA_DROP_SCHEMA or config.get('enable_hardware')
            or type(drop) not in (int, float) or not 0 < drop <= 0.5
            or type(config.get('move_pitch_mount')) is not bool or not str(config.get('basis', '')).strip()):
        raise ValueError('CAMERA_DROP_CONFIG_INVALID')
    if scene['permanent_camera'].get('camera_drop'):
        raise ValueError('CAMERA_DROP_ALREADY_APPLIED')
    result = deepcopy(scene); mast = result['mast']; camera = result['permanent_camera']
    M = check_transform(mast['T_link1_mast'])
    # Straight down along link_1 -Z, expressed in the mast frame.
    D = transform(M[:3, :3].T@np.array([0., 0., -float(drop)]), np.eye(3))
    old_camera = deepcopy(camera)
    for key in ('T_mast_CAD', 'T_mast_optical'):
        camera[key] = (D@check_transform(camera[key])).tolist()
    if config['move_pitch_mount']:
        for row in camera['pitch_adapter']:
            row['T_mast'] = (D@check_transform(row['T_mast'])).tolist()
        mount = camera['mount']
        mount['pivot_mast_m'] = (D@np.r_[mount['pivot_mast_m'], 1.])[:3].tolist()
    camera['T_link1_optical'] = (M@check_transform(camera['T_mast_optical'])).tolist()
    mast['T_mast_camera'] = camera['T_mast_optical']
    camera['camera_drop'] = dict(config=deepcopy(config), translation_link1_m=[0., 0., -float(drop)],
        old_T_link1_optical=old_camera['T_link1_optical'],
        source_camera_installation_fingerprint=installation_fingerprint(old_camera),
        source_scene_fingerprint=scene['scene_fingerprint'])
    camera['calibration'].update(T_parent_child=camera['T_link1_optical'], prior_calibration_valid=False,
                                 installation_fingerprint=installation_fingerprint(camera))
    result['camera_extrinsics'] = deepcopy(camera['calibration'])
    adapters = {'eco65_camera_'+r['name']: r for r in camera['pitch_adapter']}
    moved = 0
    for row in result['moving_attachments']:
        if row['role'] == 'permanent_camera':
            row['T_parent_local'] = (M@check_transform(camera['T_mast_CAD'])).tolist(); moved += 1
        elif row['role'] == 'permanent_camera_adapter' and config['move_pitch_mount']:
            definition = adapters[row['id']]
            row['T_parent_local'] = (M@check_transform(definition['T_mast'])).tolist(); moved += 1
            row['source'] = dict(row.get('source', {}), definition=deepcopy(definition), camera_mount=deepcopy(camera['mount']))
    expected = len(camera['parts'])+(len(camera['pitch_adapter']) if config['move_pitch_mount'] else 0)
    if moved != expected:
        raise ValueError('CAMERA_DROP_ATTACHMENTS_INCOMPLETE')
    camera['camera_drop']['moved_attachments'] = moved
    result['scene_fingerprint'] = digest({k: v for k, v in result.items() if k != 'scene_fingerprint'})
    return result


CAMERA_BODY_SCHEMA = 'eco65_camera_body_replace_v1'
CAMERA_BODY_RULE = ('UNION_OF_THE_OLD_BODY_ENVELOPE_AND_THE_NEW_CAMERA_BOX_ON_THE_OLD_LATERAL_CENTRE_'
                    'BOTTOM_PLANE_AND_FRONT_PLANE_PLUS_MARGIN')


def _points(T, points):
    T = np.asarray(T, float); return np.asarray(points, float)@T[:3, :3].T+T[:3, 3]


def _box_corners(lo, hi):
    from itertools import product
    return np.array([[x, y, z] for x, y, z in product(*zip(lo, hi))], float)


def apply_camera_body_replace(scene, config, out, root=ROOT):
    """User decision 2026-12-14: one Orbbec Gemini 335L replaces the field camera on the same
    pitch mount ("D435i 原位置"). The camera parts of the collision model (the XD500 CAD,
    attachments of role ``permanent_camera``) are replaced by one box of the new camera's
    outer size (``size_m``: width along the optical x, height along y, depth along z) grown
    by ``margin_m`` on every side. In the model's optical frame the box is the smallest box
    holding both the old camera body's envelope and the new camera's outer box placed on the
    old body's lateral centre (x), bottom plane (largest y) and front plane (largest z): where
    the new camera sits on this mount is not measured, so every place the old body occupied
    stays covered. Pitch mount, mast, model optical frame and the field extrinsics are
    unchanged. Collision model only.
    """
    import trimesh
    from .native_io import file_hash
    size, margin = config.get('size_m'), config.get('margin_m')
    if (config.get('schema') != CAMERA_BODY_SCHEMA or config.get('enable_hardware')
            or not isinstance(size, list) or len(size) != 3 or any(type(v) not in (int, float) or not 0 < v <= 0.3 for v in size)
            or type(margin) not in (int, float) or not 0 <= margin <= 0.03
            or not str(config.get('model', '')).strip() or not str(config.get('basis', '')).strip()):
        raise ValueError('CAMERA_BODY_CONFIG_INVALID')
    if scene['permanent_camera'].get('body_replace'):
        raise ValueError('CAMERA_BODY_ALREADY_REPLACED')
    result = deepcopy(scene); camera = result['permanent_camera']; mast = result['mast']
    M = check_transform(mast['T_link1_mast'])
    C = check_transform(camera['T_mast_CAD']); O = check_transform(camera['T_mast_optical'])
    cad_to_optical = np.linalg.inv(O)@C
    corners = np.vstack([_points(cad_to_optical, _box_corners(*np.asarray(p['bounds_m'], float))) for p in camera['parts']])
    lo, hi = corners.min(0), corners.max(0)
    width, height, depth = (float(v) for v in size)
    centre_x = (lo[0]+hi[0])/2
    new_lo = np.array([centre_x-width/2, hi[1]-height, hi[2]-depth]); new_hi = np.array([centre_x+width/2, hi[1], hi[2]])
    box_lo = np.minimum(lo, new_lo)-margin; box_hi = np.maximum(hi, new_hi)+margin
    centre = np.eye(4); centre[:3, 3] = (box_lo+box_hi)/2
    box = trimesh.creation.box(extents=box_hi-box_lo, transform=centre)
    box.apply_transform(np.linalg.inv(cad_to_optical))        # vertices in the CAD frame like the replaced parts
    out = Path(out); out.mkdir(parents=True, exist_ok=False)
    ident = 'camera_body_' + str(config['model']).lower()
    path = out/(ident + '.obj'); box.export(path, digits=17)
    relative = path.relative_to(root).as_posix(); sha = file_hash(path)
    replaced = [p['id'] for p in camera['parts']]
    rows, inserted = [], False
    for row in result['moving_attachments']:
        if row['role'] != 'permanent_camera':
            rows.append(row); continue
        if not inserted:
            rows.append(dict(id='eco65_camera_' + ident, parent_link='link_1', T_parent_local=(M@C).tolist(),
                             mesh=relative, mesh_sha256=sha, role='permanent_camera',
                             source=dict(part_id=ident, mesh=relative, sha256=sha)))
            inserted = True
    if not inserted:
        raise ValueError('CAMERA_BODY_NO_CAMERA_ATTACHMENTS')
    result['moving_attachments'] = rows
    cad_bounds = box.bounds
    camera['parts'] = [dict(id=ident, instance='GENERATED_BOX', name=str(config['model']), bounds_m=cad_bounds.tolist(),
                            size_m=(cad_bounds[1]-cad_bounds[0]).tolist(), generated=True,
                            visual=relative, visual_sha256=sha, collision=relative, collision_sha256=sha)]
    camera['body_replace'] = dict(config=deepcopy(config), rule=CAMERA_BODY_RULE, replaced_part_ids=replaced,
        old_body_optical_bounds_m=[lo.tolist(), hi.tolist()], new_body_optical_bounds_m=[box_lo.tolist(), box_hi.tolist()],
        mesh=relative, mesh_sha256=sha, source_scene_fingerprint=scene['scene_fingerprint'],
        source_camera_installation_fingerprint=installation_fingerprint(scene['permanent_camera']))
    result['scene_fingerprint'] = digest({k: v for k, v in result.items() if k != 'scene_fingerprint'})
    return result, {relative: sha}
