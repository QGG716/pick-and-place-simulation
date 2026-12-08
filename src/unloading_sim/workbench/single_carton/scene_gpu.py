"""GPU 3D view of the planning environment (user feedback 2026-11-27: the Tk
canvas view "太卡顿了，没有三维查看器丝滑，且UI也不好看").

The same content as ``scene_view.SceneView3D`` (STEP static layer exactly as
planning loads it, pruned parts, workspace bounds, latest task scene, robot with
tool and mast at the live joints, the 11-26 furthest -Y marker), rendered by
MuJoCo's OpenGL renderer in an off-screen EGL context on the GPU and shown as an
image on a Tk canvas. A separate display model is built here: nothing in it is a
planning or collision object, and nothing here changes a scene, a plan, a
device or a valve. When no EGL GPU context can be created the Tk canvas view is
used instead (``make_scene_view``).
"""
from __future__ import annotations

import threading
from functools import lru_cache
import time
import tkinter as tk
from tkinter import ttk
import xml.etree.ElementTree as ET
from urllib.parse import unquote, urlparse

import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageTk

from .scene_motion import CARTON_COLOURS, MotionDisplay, STAGE_COLOURS
from .scene_view import (FIELD_MIN_Y_REACHED_M, HIGHLIGHT_PART, HIT_COLOUR, display_hits, highlight_part, legacy_markers, PlaybackBar,
                         RECEIVER_COLOUR, receiver_label, ROBOT_LINKS, ROLE_COLOURS, SCENE_COLOURS, SceneView3D, _origin, _panel, display_joints, load_display_layout)
from .transverse_view import layout_args

GROUP_STEP, GROUP_PRUNED, GROUP_TASK, GROUP_ROBOT, GROUP_AUX, GROUP_GHOST = 0, 1, 2, 3, 4, 5
GHOST_RGBA = (.45, .78, 1., .30)   # measured robot during a plan playback
TRAIL_DRAWN = 400
TASK_POOL = 1024
OFFSCREEN = (2560, 1600)
FONT_FILES = ('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc', '/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc',
              '/usr/share/fonts/truetype/wqy/wqy-microhei.ttc')
DEFAULT_CAMERA = dict(lookat=(-.15, -.2, .3), distance=2.4, azimuth=120., elevation=-24.)


def _rgba(colour, alpha=1.):
    return [int(colour[i:i + 2], 16) / 255 for i in (1, 3, 5)] + [alpha]


def _quat(R):
    import mujoco
    q = np.zeros(4); mujoco.mju_mat2Quat(q, np.asarray(R, float).ravel()); return q


@lru_cache(maxsize=8)
def _font(size):
    for path in FONT_FILES:
        try: return ImageFont.truetype(path, size)
        except Exception: continue
    return ImageFont.load_default()


@lru_cache(maxsize=1024)
def _sprite(text, size, colour):
    """Rendered text as an RGBA image (laying out CJK text every frame costs tens of ms)."""
    font = _font(size); x0, y0, x1, y1 = font.getbbox(text)
    im = Image.new('RGBA', (max(1, x1 + 2), max(1, y1 + 3)), colour + (0,))
    ImageDraw.Draw(im).text((0, 0), text, font=font, fill=colour + (255,)); return im


def _put(image, text, size, colour, xy, anchor='la'):
    sp = _sprite(text, size, tuple(colour)); x, y = xy
    if anchor[0] == 'm': x -= sp.width / 2
    elif anchor[0] == 'r': x -= sp.width
    if anchor[1] == 'm': y -= sp.height / 2
    elif anchor[1] == 'd': y -= sp.height
    image.paste(sp, (int(x), int(y)), sp); return sp.width


def _mesh_file(filename):
    import trimesh
    m = trimesh.load(unquote(urlparse(filename).path), force='mesh', process=False)
    return np.asarray(m.vertices, float), np.asarray(m.faces, int)


def robot_parts(urdf):
    """[(robot link, key, display name, vertices in that link's frame, faces, kind)] for the
    robot links (official visual meshes) and every tool/mast collision mesh."""
    u = ET.fromstring(urdf)
    fixed = {j.find('child').get('link'): (j.find('parent').get('link'), _origin(j.find('origin')))
             for j in u.findall('joint') if j.get('type') == 'fixed'}

    def chain(name):
        T = np.eye(4)
        while name not in ROBOT_LINKS:
            if name not in fixed: return None, None
            parent, J = fixed[name]; T = J @ T; name = parent
        return name, T
    out = []; cache = {}
    for link in u.findall('link'):
        name = link.get('name')
        elements = link.findall('visual') if name in ROBOT_LINKS else link.findall('collision')
        root, T = chain(name)
        if root is None: continue
        for k, e in enumerate(elements):
            mesh = e.find('geometry').find('mesh')
            if mesh is None: continue
            key = (mesh.get('filename'), mesh.get('scale', '1 1 1'))
            if key not in cache:
                v, f = _mesh_file(key[0]); cache[key] = (v * np.fromstring(key[1], sep=' '), f)
            v, f = cache[key]; M = T @ _origin(e.find('origin')); v = v @ M[:3, :3].T + M[:3, 3]
            if name in ROBOT_LINKS: kind, label = 'robot', '机器人 ' + name
            elif name.startswith(('eco65_mast', 'eco65_camera')): kind, label = 'mast', '相机支架 ' + name
            elif name.endswith('_lip'): kind, label = 'lip', '吸盘唇 ' + name
            else: kind, label = 'tool', '吸具 ' + name
            out.append((root, 'robot:' + name, label, v, f, kind))
    return out


PART_COLOURS = dict(robot=(.93, .94, .95, 1), tool=(.62, .68, .74, 1), lip=(.16, .17, .19, 1), mast=(.85, .70, .42, 1))


class DisplayModel:
    """MuJoCo display model: static STEP boxes, a pool of task-scene boxes, one mocap
    body per robot link carrying its meshes, auxiliary lines; no physics is ever run."""

    def __init__(self, layout, urdf):
        import mujoco
        self.mj = mujoco
        spec = mujoco.MjSpec(); spec.modelname = 'eco65_display'
        spec.compiler.inertiafromgeom = mujoco.mjtInertiaFromGeom.mjINERTIAFROMGEOM_FALSE
        g = spec.visual.global_; g.offwidth, g.offheight = OFFSCREEN; g.fovy = 40
        spec.visual.quality.shadowsize = 4096; spec.visual.quality.offsamples = 8
        spec.visual.map.znear = .005; spec.visual.map.zfar = 30
        spec.visual.headlight.ambient = [.32, .34, .38]; spec.visual.headlight.diffuse = [.45, .45, .45]
        spec.visual.headlight.specular = [.1, .1, .1]
        spec.add_texture(name='sky', type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                         rgb1=[.17, .23, .30], rgb2=[.04, .06, .09], width=256, height=256)
        spec.add_texture(name='grid', type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                         rgb1=[.12, .15, .19], rgb2=[.10, .12, .16], mark=mujoco.mjtMark.mjMARK_EDGE, markrgb=[.22, .28, .35],
                         width=512, height=512)
        mat = spec.add_material(name='floor', texrepeat=[12, 12], reflectance=.08)
        mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = 'grid'
        world = spec.worldbody; self.keys = {}; self.names = {}
        for pos, direction in (((2, -2, 4), (-.5, .5, -1)), ((-2, 2, 4), (.4, -.3, -1))):
            world.add_light(pos=list(pos), dir=list(direction), type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, castshadow=pos[0] > 0,
                            diffuse=[.45, .45, .45], specular=[.15, .15, .15])

        def add(body, name, key, label, group, **kw):
            geom = body.add_geom(name=name, group=group, contype=0, conaffinity=0, **kw)
            self.keys.setdefault(key, []).append(name); self.names[name] = (key, label); return geom
        bottoms = []; hl = highlight_part(layout); receivers = set((layout or {}).get('receiver_ids') or ())
        for kept, objects in ((True, (layout or {}).get('kept', [])), (False, (layout or {}).get('pruned', []))):
            for o in objects:
                P = np.asarray(o['pose'], float); size = np.asarray(o['size'], float)
                if kept: bottoms.append(P[2, 3] - (abs(P[2, :3]) @ size) / 2)
                if o['id'] in receivers: rgba = _rgba(RECEIVER_COLOUR, .95 if kept else .55)   # shown even outside the workspace
                elif not kept: rgba = [.35, .45, .55, .10]
                elif o['id'] == hl: rgba = _rgba('#ff9f1c', .62)
                else: rgba = _rgba(ROLE_COLOURS.get(o.get('role', 'FIXED'), '#8d99ae'), .30 if _panel(size) else 1.)
                label = (f"STEP {o['id'].replace('site_layout_layout_', '')} {o.get('name', '')} · {o.get('role', 'FIXED')}"
                         + ('' if kept else '（工作空间外，不进入规划）'))
                add(world, 'step:' + o['id'], o['id'], label, GROUP_STEP if kept or o['id'] in receivers else GROUP_PRUNED,
                    type=mujoco.mjtGeom.mjGEOM_BOX, size=list(np.maximum(size / 2, 1e-4)), pos=list(P[:3, 3]),
                    quat=list(_quat(P[:3, :3])), rgba=rgba)
        self.floor_z = min(bottoms) if bottoms else -.7
        world.add_geom(name='floor', type=mujoco.mjtGeom.mjGEOM_PLANE, size=[4, 4, .05], pos=[0, 0, self.floor_z - .002],
                       material='floor', group=GROUP_AUX, contype=0, conaffinity=0)
        # Workspace bounds and the 11-26 furthest -Y reached, as thin lines.
        def line(name, a, b, rgba, radius=.004):
            world.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_CAPSULE, fromto=list(a) + list(b), size=[radius, 0, 0],
                           rgba=rgba, group=GROUP_AUX, contype=0, conaffinity=0)
        if (layout or {}).get('bounds') is not None:
            lo, hi = np.asarray(layout['bounds'], float); corners = lambda i: [(lo, hi)[(i >> k) & 1][k] for k in range(3)]
            for i in range(8):
                for k in range(3):
                    if not (i >> k) & 1: line(f'bounds{i}_{k}', corners(i), corners(i | 1 << k), [.25, .62, .85, .55], .003)
        if legacy_markers(layout):
            y = FIELD_MIN_Y_REACHED_M; ring = [(-.8, y, -.1), (-.8, y, .9), (.3, y, .9), (.3, y, -.1)]
            for i in range(4): line(f'reach{i}', ring[i], ring[(i + 1) % 4], [1, .3, .43, .9])
        for k, rgba in enumerate(([.95, .3, .3, 1], [.35, .9, .5, 1], [.3, .55, 1, 1])):
            line(f'axis{k}', (0, 0, 0), np.eye(3)[k] * .25, rgba, .006)
        # Task scene pool (boxes only; a convex hull is shown by its bounding box).
        for i in range(TASK_POOL):
            add(world, f'task{i}', f'task{i}', '', GROUP_TASK, type=mujoco.mjtGeom.mjGEOM_BOX, size=[.001] * 3,
                pos=[0, 0, -50], rgba=[0, 0, 0, 0])
        # Robot: one mocap body per link.
        # A second, see-through copy of the robot and tool (same meshes): the measured pose
        # while a plan playback moves the solid one. Hidden unless a playback needs it.
        self.links = {}; self.ghost_links = {}
        parts = robot_parts(urdf) if urdf else []
        for link in ROBOT_LINKS:
            self.links[link] = world.add_body(name='body:' + link, mocap=True, mass=1, inertia=[1e-3] * 3)
            self.ghost_links[link] = world.add_body(name='ghost:' + link, mocap=True, mass=1, inertia=[1e-3] * 3, pos=[0, 0, -50])
        for n, (link, key, label, v, f, kind) in enumerate(parts):
            if len(v) < 4 or len(f) < 1: continue
            mesh = spec.add_mesh(name=f'mesh{n}', uservert=list(v.ravel()), userface=list(f.ravel()))
            mesh.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
            add(self.links[link], f'part{n}', key, label, GROUP_ROBOT, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f'mesh{n}',
                rgba=list(PART_COLOURS[kind]))
            if kind != 'mast':
                add(self.ghost_links[link], f'ghost{n}', 'ghost:' + key, '实测位置 ' + label, GROUP_GHOST, type=mujoco.mjtGeom.mjGEOM_MESH,
                    meshname=f'mesh{n}', rgba=list(GHOST_RGBA))
        self.model = spec.compile(); self.data = mujoco.MjData(self.model)
        m = self.model
        self.geom_ids = {name: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, name) for name in self.names}
        self.base_rgba = m.geom_rgba.copy(); self.base_pos = m.geom_pos.copy()
        self.mocap = {link: m.body_mocapid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'body:' + link)] for link in ROBOT_LINKS}
        self.ghost_mocap = {link: m.body_mocapid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'ghost:' + link)] for link in ROBOT_LINKS}
        self.task_names = {}
        self.has_robot = bool(parts)

    def ids(self, key):
        return [self.geom_ids[n] for n in self.keys.get(key, [])]

    def set_robot(self, frames, ghost=False):
        d = self.data
        for link, k in (self.ghost_mocap if ghost else self.mocap).items():
            T = frames.get(link) if frames else None
            if T is None: d.mocap_pos[k] = [0, 0, -50]; continue
            d.mocap_pos[k] = T[:3, 3]; d.mocap_quat[k] = _quat(T[:3, :3])

    def set_task(self, objects):
        """objects: [(key, label, pose 4x4, half extents, rgba)]; the rest of the pool is hidden."""
        m = self.model; self.task_names = {}
        for i in range(TASK_POOL):
            g = self.geom_ids[f'task{i}']
            if i < len(objects):
                key, label, P, half, rgba = objects[i]
                m.geom_pos[g] = P[:3, 3]; m.geom_quat[g] = _quat(P[:3, :3]); m.geom_size[g] = np.maximum(half, 1e-4)
                m.geom_rgba[g] = rgba; self.task_names[g] = (key, label)
            else:
                m.geom_pos[g] = [0, 0, -50]; m.geom_rgba[g] = [0, 0, 0, 0]
        self.base_rgba[[self.geom_ids[f'task{i}'] for i in range(TASK_POOL)]] = \
            m.geom_rgba[[self.geom_ids[f'task{i}'] for i in range(TASK_POOL)]]

    def name_of(self, geom):
        if geom in self.task_names: return self.task_names[geom]
        name = self.mj.mj_id2name(self.model, self.mj.mjtObj.mjOBJ_GEOM, geom)
        return self.names.get(name)


def task_objects(manager, hide=None):
    """``hide``: id of the measured carton drawn elsewhere (carried or released target)."""
    out = []
    scene = getattr(manager, 'scene', None) or {}
    drawn = {b.get('id') for b in getattr(manager, 'boxes', []) or []} | {hide}
    for o in scene.get('world', []):
        cat = o.get('category', '')
        if cat in ('site_layout_cad', 'workspace_boundary'): continue
        if cat == 'carton' and o.get('id') in drawn: continue     # a measured carton drawn from the boxes / the motion
        rgba = _rgba(SCENE_COLOURS.get(cat, '#55606e'), .85)
        P = np.asarray(o['pose'], float)
        if 'size' in o:
            out.append((o['id'], f"任务场景 {cat} · {o['id']}", P, np.asarray(o['size'], float) / 2, rgba))
        elif 'convex_mesh' in o:
            v = np.asarray(o['convex_mesh']['vertices'], float) @ P[:3, :3].T + P[:3, 3]
            lo, hi = v.min(0), v.max(0); B = np.eye(4); B[:3, 3] = (lo + hi) / 2
            out.append((o['id'], f"任务场景 {cat} · {o['id']}（外接盒显示）", B, (hi - lo) / 2, rgba))
    for b in getattr(manager, 'boxes', []) or []:
        if 'pose' in b and 'size_m' in b and (hide is None or b.get('id') != hide):
            out.append((b.get('id', 'box'), f"实测纸箱包络 {b.get('detection_index', '')} · {b.get('id', '')}",
                        np.asarray(b['pose'], float), np.asarray(b['size_m'], float) / 2, _rgba('#ffd166', .9)))
    return out[:TASK_POOL]


SUCTION_OK = '#3ddc84'; SUCTION_NOT = '#ff9f1c'; SUCTION_FACE = '#5ad1ff'


def suction_decor(suction):
    """The planned cup layout on the measured target face (user request 2026-12-01):
    the face outline, each lip ring at the planned contact and the judged contour
    (opening) as a disc - green when it counts as sealing, orange when not."""
    out = []
    if not suction: return out
    f = suction['face']; c, u, v, h = f['center'], f['u'], f['v'], f['half']
    lift = f['normal'] * .0015                     # just in front of the face so it is not hidden by the carton
    corners = [c + su * h[0] * u + sv * h[1] * v + lift for su, sv in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    for a, b in zip(corners, corners[1:] + corners[:1]): out.append(('line', a, b, .0016, _rgba(SUCTION_FACE, 1.)))
    for cup in suction['cups']:
        colour = SUCTION_OK if cup['sealing'] else SUCTION_NOT
        ring = cup['lip_world'] + lift
        for a, b in zip(ring, np.roll(ring, -1, axis=0)): out.append(('line', a, b, .0009, _rgba(colour, .95)))
        out.append(('sphere', cup['centre_world'] + lift, max(cup['judged_radius_m'], .002), _rgba(colour, 1.)))
    return out


def motion_decor(frame, show_path=True):
    """Decorative geoms of one motion frame: [('box', pose, half, rgba) | ('line', a, b, radius, rgba) |
    ('sphere', p, radius, rgba)] - the target carton, the planned TCP traces, the measured trail."""
    out = []
    if frame.get('carton') is not None:
        state, pose, size = frame['carton']
        out.append(('box', np.asarray(pose, float), np.asarray(size, float) / 2, _rgba(CARTON_COLOURS[state], .92)))
    out += suction_decor(frame.get('suction'))
    if not show_path: return out
    for trace in frame.get('traces', ()):
        xyz = trace['xyz']; emphasised = trace['index'] == frame.get('current')
        rgba = _rgba(STAGE_COLOURS.get(trace['stage'], '#ffffff'), 1. if emphasised or frame.get('current') is None else .55)
        for a, b in zip(xyz[:-1], xyz[1:]):
            if np.linalg.norm(b - a) > 1e-6: out.append(('line', a, b, .0045 if emphasised else .003, rgba))
        if len(xyz): out.append(('sphere', xyz[-1], .007, rgba))
    trail = frame.get('trail') or []
    if len(trail) > 1:
        trail = np.asarray(trail, float)[::max(1, int(np.ceil(len(trail) / TRAIL_DRAWN)))]
        for a, b in zip(trail[:-1], trail[1:]): out.append(('line', a, b, .002, [1., 1., 1., .95]))
    if frame.get('marker') is not None:
        out.append(('sphere', np.asarray(frame['marker'], float), .012, [1., 1., 1., 1.] if frame.get('playback') else [1., .92, .25, 1.]))
    return out


class GpuRenderer:
    """Off-screen EGL context + MuJoCo render context, used only from the Tk thread."""

    def __init__(self, model):
        import mujoco
        from mujoco.egl import GLContext
        self.mj = mujoco; self.gl = GLContext(*OFFSCREEN); self.gl.make_current()
        self.ctx = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_100)
        mujoco.mjr_setBuffer(mujoco.mjtFramebuffer.mjFB_OFFSCREEN, self.ctx)
        self.scene = mujoco.MjvScene(model, maxgeom=20000); self.option = mujoco.MjvOption()
        self.option.flags[mujoco.mjtVisFlag.mjVIS_LIGHT] = 0; self.option.geomgroup[GROUP_AUX] = 1
        self.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 1; self.scene.flags[mujoco.mjtRndFlag.mjRND_SKYBOX] = 1

    def add_decor(self, decor):
        """Append display-only geoms to the scene of this frame (after mjv_updateScene)."""
        mj = self.mj; scene = self.scene; eye = np.eye(3).ravel(); zero = np.zeros(3)
        for item in decor:
            if scene.ngeom >= scene.maxgeom: break
            g = scene.geoms[scene.ngeom]; kind = item[0]
            if kind == 'box':
                _, pose, half, rgba = item
                mj.mjv_initGeom(g, mj.mjtGeom.mjGEOM_BOX, np.maximum(half, 1e-4), pose[:3, 3], np.ascontiguousarray(pose[:3, :3]).ravel(),
                                np.asarray(rgba, np.float32))
            elif kind == 'line':
                _, a, b, radius, rgba = item
                mj.mjv_initGeom(g, mj.mjtGeom.mjGEOM_CAPSULE, zero, zero, eye, np.asarray(rgba, np.float32))
                mj.mjv_connector(g, mj.mjtGeom.mjGEOM_CAPSULE, radius, np.asarray(a, float), np.asarray(b, float))
            else:
                _, p, radius, rgba = item
                mj.mjv_initGeom(g, mj.mjtGeom.mjGEOM_SPHERE, np.full(3, radius), np.asarray(p, float), eye, np.asarray(rgba, np.float32))
            scene.ngeom += 1

    def render(self, model, data, camera, w, h, decor=()):
        mj = self.mj; self.gl.make_current()
        w, h = min(w, OFFSCREEN[0]), min(h, OFFSCREEN[1])
        mj.mjv_updateScene(model, data, self.option, None, camera, mj.mjtCatBit.mjCAT_ALL, self.scene)
        if decor: self.add_decor(decor)
        rect = mj.MjrRect(0, 0, w, h); mj.mjr_render(rect, self.scene, self.ctx)
        rgb = np.empty((h, w, 3), np.uint8); mj.mjr_readPixels(rgb, None, rect, self.ctx)
        return np.flipud(rgb)

    def close(self):
        try:
            self.gl.make_current(); self.ctx.free(); self.gl.free()
        except Exception: pass


class SceneViewGPU(ttk.Frame):
    """Orbit (left drag), pan (right drag), zoom (wheel), reset (double click), hover names,
    Ctrl+click see-through. Same constructor and load/refresh/joints as SceneView3D."""

    def __init__(self, parent, *, config, planner, model, manager, backend, log=lambda *_: None, standalone=False):
        super().__init__(parent)
        import mujoco
        self.mj = mujoco
        self._args = dict(config=config, planner=planner, model=model, manager=manager, backend=backend, log=log)
        self.config, self.planner, self.model, self.manager, self.backend = config, planner, model, manager, backend
        self.layout = None; self.layout_note = '正在加载 STEP 静态层与机器人模型…'; self.robot_error = None
        self.display = None; self.renderer = None; self._loading = False; self._pending = None; self._drag = None
        self._sig = None; self._task_sig = None; self._hover_at = 0.; self.hovered = None; self.wire = set()
        self.photo = None; self._frame_ms = 0.; self._hit_geoms = []
        self.motion = MotionDisplay(model); self._frame = None; self._anim = None
        self.camera = mujoco.MjvCamera(); self.reset_view(draw=False)
        bar = ttk.Frame(self); bar.pack(side='top', fill='x', pady=(0, 4))
        self.vis = {}
        for text, group, on in (('STEP 零件', GROUP_STEP, True), ('空间外零件', GROUP_PRUNED, False),
                                ('任务场景', GROUP_TASK, True), ('机器人', GROUP_ROBOT, True)):
            var = tk.BooleanVar(value=on); self.vis[group] = var
            ttk.Checkbutton(bar, text=text, variable=var, command=self.draw).pack(side='left', padx=(0, 10))
        self.show_path = tk.BooleanVar(value=True)
        ttk.Checkbutton(bar, text='路径', variable=self.show_path, command=self.draw).pack(side='left', padx=(0, 10))
        ttk.Label(bar, text='466 ΔY mm').pack(side='left', padx=(8, 3))
        self.offset = tk.StringVar(value='0'); entry = ttk.Entry(bar, textvariable=self.offset, width=6)
        entry.pack(side='left'); entry.bind('<Return>', lambda _: self.apply_offset())
        if not standalone: ttk.Button(bar, text='放大窗口', command=self.open_window).pack(side='right')
        ttk.Button(bar, text='复位视角', command=self.reset_view).pack(side='right', padx=6)
        # Plan playback / live synchronisation (user request 2026-11-29); display only.
        self.playback = PlaybackBar(self, self.motion, self._motion_changed)
        self.playback.pack(side='top', fill='x', pady=(0, 4))
        self.canvas = tk.Canvas(self, bg='#0b121a', highlightthickness=0, width=640, height=300)
        self.canvas.pack(side='top', fill='both', expand=True)
        self._image_item = self.canvas.create_image(0, 0, anchor='nw')
        c = self.canvas
        c.bind('<Configure>', lambda _: self.draw())
        c.bind('<ButtonPress-1>', lambda e: self._start(e, mujoco.mjtMouse.mjMOUSE_ROTATE_V))
        c.bind('<ButtonPress-3>', lambda e: self._start(e, mujoco.mjtMouse.mjMOUSE_MOVE_V))
        c.bind('<Shift-ButtonPress-1>', lambda e: self._start(e, mujoco.mjtMouse.mjMOUSE_MOVE_V))
        c.bind('<B1-Motion>', self._move); c.bind('<B3-Motion>', self._move)
        c.bind('<ButtonRelease-1>', self._end); c.bind('<ButtonRelease-3>', self._end)
        c.bind('<Button-4>', lambda e: self._wheel(1)); c.bind('<Button-5>', lambda e: self._wheel(-1))
        c.bind('<MouseWheel>', lambda e: self._wheel(1 if e.delta > 0 else -1))
        c.bind('<Double-Button-1>', lambda _: self.reset_view())
        c.bind('<Control-Button-1>', self._toggle_wire); c.bind('<Motion>', self._hover)
        c.bind('<Leave>', lambda _: self._set_hover(None))
        self.bind('<Destroy>', self._destroyed, add='+')

    # -- data ------------------------------------------------------------------
    def load(self):
        if self._loading or self.display is not None: return
        self._loading = True

        def run():
            layout, note = load_display_layout(self.config, **layout_args(self.manager)); urdf = None
            try:
                if not getattr(self.planner, 'ready', False): self.planner.build()
                urdf = self.planner.init['parameters']['robot_description']
            except Exception as e:
                self.robot_error = f'{type(e).__name__}: {e}'
            try:
                display = DisplayModel(layout, urdf)
            except Exception as e:
                display = None; note += f' · 三维模型构建失败 {type(e).__name__}: {e}'
            self.layout, self.layout_note = layout, note
            self._built = display
            self._loading = False
        threading.Thread(target=run, daemon=True, name='scene-gpu-load').start()
        self._poll_loaded()

    def _poll_loaded(self):
        # Tk calls stay on the Tk thread: poll for the background build instead of after() from it.
        try:
            if self._loading: self._root().after(100, self._poll_loaded)
            else: self._attach()
        except tk.TclError: pass

    def _attach(self):
        self.display = getattr(self, '_built', None)
        if self.display is not None:
            try:
                self.renderer = GpuRenderer(self.display.model); self.apply_offset(draw=False)
            except Exception as e:
                self.display = None; self.layout_note += f' · GPU 渲染不可用 {type(e).__name__}: {e}'
        self._sig = None; self.refresh()

    def joints(self):
        return display_joints(self.backend, self.manager, self.config)

    def apply_offset(self, draw=True):
        d = self.display
        if d is None: return
        try: dy = float(self.offset.get() or 0) / 1000.
        except ValueError: dy = 0.
        for g in (d.ids(HIGHLIGHT_PART) if highlight_part(self.layout) else ()):
            d.model.geom_pos[g] = d.base_pos[g] + [0, dy, 0]
        if draw: self.draw()

    def motion_frame(self):
        """The motion frame of this instant (plan playback or live following); never raises."""
        try:
            return self.motion.frame(self.manager, self.joints())
        except Exception as e:
            q, source = self.joints()
            return dict(robot_q=q, source=source, ghost_q=None, live_source=source, carton=None, hide_box=None, traces=[], current=None, trail=[], marker=None,
                        lines=[f'运动显示错误 {type(e).__name__}: {e}'], playback=False)

    def refresh(self):
        """Periodic tick: redraw only when the joints, the motion frame, the task scene or a model changed."""
        if self._drag is not None: return
        frame = self.motion_frame(); q = frame['robot_q']; ghost = frame['ghost_q']; carton = frame['carton']
        task = (id(getattr(self.manager, 'scene', None)), id(getattr(self.manager, 'boxes', None)))
        sig = (None if q is None else tuple(np.round(np.rad2deg(q), 2)), None if ghost is None else tuple(np.round(np.rad2deg(ghost), 1)),
               None if carton is None else (carton[0], tuple(np.round(carton[1][:3, 3], 4))), id(self.motion.timeline), frame['current'],
               len(frame['trail']), tuple(frame['lines']), task, self.display is not None, self.robot_error)
        self.playback.sync()
        if sig != self._sig:
            self._sig = sig; self._frame = frame; self.draw()
        self._schedule_animation()

    def _motion_changed(self):
        """A playback control was used: redraw now and keep animating while it plays."""
        self._sig = None; self.refresh()

    def play_plan(self):
        """Replay the manager's current plan from its start (display only)."""
        self.motion.sync(self.manager); self.motion.stop(); self.motion.play(); self._motion_changed()

    def _schedule_animation(self):
        """Own fast tick while a playback runs (~30 Hz) or the robot executes (10 Hz); the host's slow tick covers the rest."""
        if self._anim is not None: return
        playing = self.motion.mode == 'PLAYBACK' and self.motion.playing
        if not playing and not self.motion.executing(self.manager): return

        def tick():
            self._anim = None
            try:
                if self.winfo_exists(): self.refresh()
            except tk.TclError: pass
        try: self._anim = self._root().after(33 if playing else 100, tick)
        except tk.TclError: pass

    def _update_model(self):
        d = self.display; frame = self._frame if self._frame is not None else self.motion_frame(); self._frame = frame
        q, source = frame['robot_q'], frame['source']

        def link_frames(joints):
            if joints is None or self.model is None: return None
            try:
                frames = self.model.frames(joints); frames.setdefault('base_link', np.eye(4)); return frames
            except Exception as e:
                self.robot_error = f'{type(e).__name__}: {e}'; return None
        d.set_robot(link_frames(q)); d.set_robot(link_frames(frame['ghost_q']), ghost=True)
        task = (id(getattr(self.manager, 'scene', None)), id(getattr(self.manager, 'boxes', None)), frame['hide_box'])
        if task != self._task_sig:
            self._task_sig = task; d.set_task(task_objects(self.manager, frame['hide_box']))
        for g in self._hit_geoms: d.model.geom_rgba[g] = d.base_rgba[g]
        for key in self.wire:
            for g in d.ids(key) or [g for g, kv in d.task_names.items() if kv[0] == key]:
                d.model.geom_rgba[g, 3] = min(d.base_rgba[g, 3], .12)
        self._hit_geoms = []
        for key, _ in display_hits(self.manager):                 # parts a failure state names: red
            for g in self.hit_geoms(key):
                d.model.geom_rgba[g] = _rgba(HIT_COLOUR, .3 if key in self.wire else .95); self._hit_geoms.append(g)
        self.mj.mj_kinematics(d.model, d.data); self.mj.mj_camlight(d.model, d.data)
        return q, source

    def hit_geoms(self, key):
        """Geoms of a STEP / task-scene id or a robot link (``link_3``, ``part_002_lip``)."""
        d = self.display
        if d is None: return []
        return d.ids(key) or d.ids('robot:' + key) or [g for g, kv in d.task_names.items() if kv[0] == key]

    # -- drawing ---------------------------------------------------------------
    def draw(self):
        """Coalesce redraw requests into one render at idle time."""
        if self._pending is None:
            try: self._pending = self._root().after_idle(self._draw_now)
            except tk.TclError: pass

    def _draw_now(self):
        self._pending = None
        try:
            if not self.canvas.winfo_exists(): return
        except tk.TclError: return
        w, h = max(self.canvas.winfo_width(), 64), max(self.canvas.winfo_height(), 64)
        t0 = time.perf_counter()
        if self.display is None or self.renderer is None:
            image = Image.new('RGB', (w, h), (11, 18, 26)); q, source = self.joints()
        else:
            q, source = self._update_model(); frame = self._frame
            for group, var in self.vis.items(): self.renderer.option.geomgroup[group] = int(var.get())
            self.renderer.option.geomgroup[GROUP_GHOST] = int(self.vis[GROUP_ROBOT].get() and frame['ghost_q'] is not None)
            decor = motion_decor(frame, self.show_path.get())
            if not (self.vis[GROUP_TASK].get() or frame['playback']): decor = [x for x in decor if x[0] != 'box']
            decor += list(getattr(self.manager, 'display_decor', None) or ())      # failure-state markers (display only)
            image = Image.fromarray(self.renderer.render(self.display.model, self.display.data, self.camera, w, h, decor))
            if image.size != (w, h): image = image.resize((w, h))
        self._overlay(image, q, source)
        if self.photo is None or (self.photo.width(), self.photo.height()) != (w, h):
            self.photo = ImageTk.PhotoImage(image); self.canvas.itemconfigure(self._image_item, image=self.photo)
        else:
            self.photo.paste(image)
        self._frame_ms = (time.perf_counter() - t0) * 1000

    def project(self, points, w, h):
        """Screen pixels of base_link points with the camera of the last render (None behind it)."""
        cam = self.renderer.scene.camera[0]
        # camera[0]/[1] are the stereo eyes; the mono image uses their mean position.
        pos = (np.asarray(cam.pos) + np.asarray(self.renderer.scene.camera[1].pos)) / 2; fwd = np.asarray(cam.forward); up = np.asarray(cam.up); right = np.cross(fwd, up)
        top, bottom, near = cam.frustum_top, cam.frustum_bottom, cam.frustum_near
        half_w = cam.frustum_width or (top - bottom) / 2 * w / h; centre = cam.frustum_center
        out = []
        for p in np.atleast_2d(points):
            v = p - pos; z = v @ fwd
            if z <= 1e-3: out.append(None); continue
            x, y = (v @ right) * near / z, (v @ up) * near / z
            out.append(((x - (centre - half_w)) / (2 * half_w) * w, (top - y) / (top - bottom) * h))
        return out

    @staticmethod
    def _panel(image, box, alpha=.68, colour=(8, 14, 22)):
        """Darken only the rectangle under a text box (a full-image alpha composite costs ~45 ms)."""
        w, h = image.size; x0, y0, x1, y1 = (int(max(0, box[0])), int(max(0, box[1])), int(min(w, box[2])), int(min(h, box[3])))
        if x1 <= x0 or y1 <= y0: return
        region = image.crop((x0, y0, x1, y1))
        image.paste(Image.blend(region, Image.new('RGB', region.size, colour), alpha), (x0, y0))

    def _overlay(self, image, q, source):
        w, h = image.size; dr = ImageDraw.Draw(image)
        if self.display is not None and self.renderer is not None:
            labels = []
            if self.vis[GROUP_STEP].get():
                try: dy = float(self.offset.get() or 0)
                except ValueError: dy = 0.
                for g in (self.display.ids(HIGHLIGHT_PART) if highlight_part(self.layout) else ()):
                    labels.append((self.display.data.geom_xpos[g], '466 侧边1 外部挡板框架' + (f'（显示 ΔY {dy:+.0f} mm）' if dy else '（CAD 位置）'), (255, 196, 120)))
            if legacy_markers(self.layout): labels.append(((-.8, FIELD_MIN_Y_REACHED_M, .9), f'11-26 真机到达的最 −Y  y = {FIELD_MIN_Y_REACHED_M:.3f} m', (255, 110, 140)))
            if self.vis[GROUP_STEP].get():
                for rid in (self.layout or {}).get('receiver_ids') or ():
                    for g in self.display.ids(rid)[:1]:
                        labels.append((self.display.data.geom_xpos[g] - [0, 0, .12], receiver_label(self.layout), (210, 170, 255)))
            for i, (key, label) in enumerate(display_hits(self.manager)):
                geoms = self.hit_geoms(key)
                if geoms:
                    labels.append((self.display.data.geom_xpos[geoms].mean(0) + [0, 0, .06 if i % 2 == 0 else -.06], label, (255, 140, 130)))
            for p, text in getattr(self.manager, 'display_labels', None) or ():
                labels.append((p, text, (255, 214, 140)))
            for p, text, colour in labels:
                xy = self.project(np.asarray(p, float), w, h)[0]
                if xy is None: continue
                sp = _sprite(text, 15, colour)
                self._panel(image, (xy[0] - sp.width / 2 - 7, xy[1] - 13, xy[0] + sp.width / 2 + 7, xy[1] + 13), .6)
                _put(image, text, 15, colour, xy, 'mm')
        lines = [self.layout_note]
        joints = f"  [{', '.join(f'{x:.1f}' for x in np.rad2deg(q))}]°" if q is not None else ''
        robot = ('机器人模型不可用 ' + self.robot_error) if self.robot_error else (
            '' if self.display is None or self.display.has_robot else '机器人模型未加载')
        lines.append(f'机器人：{source}{joints}' + (f' · {robot}' if robot else ''))
        if self.layout:
            lines.append(f"STEP {len(self.layout['kept'])} 件进入规划 · 工作空间外 {len(self.layout['pruned'])} 件 · 蓝线 = 工作空间边界")
        frame = self._frame or {}
        motion_lines = list(frame.get('lines', ()))
        if frame.get('ghost_q') is not None: motion_lines.append(f"半透明蓝色机器人 = {frame.get('live_source', '实测关节')}（不随回放移动）")
        lines += motion_lines
        lines += [str(t) for t in getattr(self.manager, 'display_notes', ()) or ()]
        if self.hovered: lines.append('◆ ' + self.hovered)
        lines = [x for t in lines for x in str(t).split('\n')]
        colours = [(255, 214, 140) if t.startswith('◆') else (255, 170, 120) if t.startswith('▶') else (140, 235, 170) if t.startswith('●')
                   else (120, 230, 205) if t.startswith('◎') else (226, 236, 244) for t in lines]
        pad = 8; widths = [_sprite(t, 13, c).width for t, c in zip(lines, colours)]
        self._panel(image, (8, 8, 8 + 2 * pad + max(widths), 8 + 2 * pad + 20 * len(lines) - 2))
        for i, (t, c) in enumerate(zip(lines, colours)): _put(image, t, 13, c, (8 + pad, 8 + pad + 20 * i))
        _put(image, '左键旋转 · 右键/Shift+左键平移 · 滚轮缩放 · 双击复位 · Ctrl+点击 零件半透明 · 仅显示，不改场景/计划',
             12, (160, 180, 198), (w - 10, h - 34), 'rd')
        self._suction_inset(image, frame.get('suction'))
        legend = [('STEP 零件', '#8d99ae')] + ([('466', '#ff9f1c')] if highlight_part(self.layout) else []) + (
            [('横带（落箱）', RECEIVER_COLOUR)] if (self.layout or {}).get('receiver_ids') else []) + (
            [('撞到的零件', HIT_COLOUR)] if display_hits(self.manager) else []) + [('机器人', '#eef0f2'), ('吸具', '#9eadbd'), ('相机支架', '#d9b26b'),
                  ('RGB-D 障碍', SCENE_COLOURS['observed']), ('实测纸箱', '#ffd166')]
        if frame.get('traces'): legend += [('计划 TCP 路径', '#ffbf69'), ('实测 TCP 轨迹', '#ffffff')]
        if frame.get('carton') is not None: legend += [('随吸具的箱', CARTON_COLOURS['carried']), ('已释放的箱', CARTON_COLOURS['released'])]
        x = 10
        for text, colour in legend:
            dr.rectangle((x, h - 26, x + 12, h - 14), fill=tuple(int(colour[i:i + 2], 16) for i in (1, 3, 5)))
            x += 26 + _put(image, text, 12, (210, 222, 232), (x + 16, h - 20), 'lm')

    def _suction_inset(self, image, suction):
        """Top-right panel: the target face seen from the robot side with every cup
        (lip circle, judged contour, sealing green / not orange), counts, edge
        margins, the cups' live distance to the face plane and the gripper pressure."""
        if not suction: return
        f = suction['face']; up = np.array([0., 0., 1.]) - f['normal'] * f['normal'][2]
        if np.linalg.norm(up) < 1e-6: return
        up /= np.linalg.norm(up); right = np.cross(-f['normal'], up); right /= np.linalg.norm(right)
        def axes(p):                                 # face-plane coordinates seen from the robot (x right, y up)
            d = np.asarray(p, float) - f['center']; return float(d @ right), float(d @ up)
        hu, hv = f['half']; fx = abs(hu * (f['u'] @ right)) + abs(hv * (f['v'] @ right)); fy = abs(hu * (f['u'] @ up)) + abs(hv * (f['v'] @ up))
        cups = suction['cups']
        span_x = max([fx] + [abs(axes(p)[0]) for c in cups for p in c['lip_world']]) + .006
        span_y = max([fy] + [abs(axes(p)[1]) for c in cups for p in c['lip_world']]) + .006
        W, H = image.size; pw = 250; scale = (pw - 24) / (2 * max(span_x, span_y * .8)); ph_draw = int(2 * span_y * scale) + 12
        sealing = [c for c in cups if c['sealing']]; over = [c for c in cups if c['lip_overhang_m'] > 1e-4]
        rule = ('判据：中间通气孔 Ø{:.0f} mm 在箱面内（留边 3 mm），唇边可超出'.format(2000 * sealing[0]['judged_radius_m']) if suction['rule'] == 'CENTRE_OPENING' and sealing
                else '判据：通气孔在箱面内，唇边可超出' if suction['rule'] == 'CENTRE_OPENING' else '判据：唇口圈 Ø41 mm 完整在箱面内（留边 3 mm）')
        texts = [('吸附情况 · 规划接触位（从机械臂一侧看）', (226, 236, 244)), (rule, (170, 190, 205)),
                 (f'算作吸附 {len(sealing)}/{len(cups)} 个' + (f' · 唇边超出箱面 {len(over)} 个（最多 {1000 * max(c["lip_overhang_m"] for c in over):.1f} mm）' if over else ''),
                  (140, 235, 170) if sealing else (255, 150, 120))]
        if sealing: texts.append((f'判据圈离箱边最少 {1000 * min(c["judged_edge_margin_m"] for c in sealing):.1f} mm · 测得箱面 {2000 * hu:.0f}×{2000 * hv:.0f} mm', (170, 190, 205)))
        live = suction.get('live')
        if live and live.get('gaps_m'):
            g = np.asarray(live['gaps_m']) * 1000
            if np.min(np.abs(g)) < 60:
                texts.append((f'实时（{live["source"]}）：吸盘到测得箱面 {np.min(g):+.1f} ~ {np.max(g):+.1f} mm（负 = 压入）', (255, 214, 140)))
        if suction.get('pressure_kpa') is not None:
            texts.append((f'吸具压力 {suction["pressure_kpa"]:.1f} kPa' + ('（只看压力不能证明已吸住箱子）' if suction['pressure_kpa'] < -30 else ''), (255, 214, 140)))
        th = 18 * len(texts) + 6; panel_w = max(pw, 16 + max(_sprite(t, 12, colour).width for t, colour in texts))
        x0, y0 = W - panel_w - 10, 10
        self._panel(image, (x0, y0, W - 10, y0 + th + ph_draw + 8), .75)
        for i, (t, colour) in enumerate(texts): _put(image, t, 12, colour, (x0 + 8, y0 + 6 + 18 * i))
        dr = ImageDraw.Draw(image); cx, cy = x0 + panel_w / 2, y0 + th + ph_draw / 2 + 2
        P = lambda p: (cx + axes(p)[0] * scale, cy - axes(p)[1] * scale)
        corners = [f['center'] + su * hu * f['u'] + sv * hv * f['v'] for su, sv in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        dr.polygon([P(p) for p in corners], fill=(92, 72, 48), outline=(90, 209, 255))
        for cup in cups:
            colour = (61, 220, 132) if cup['sealing'] else (255, 159, 28)
            dr.line([P(p) for p in cup['lip_world']] + [P(cup['lip_world'][0])], fill=colour, width=1)
            x, y = P(cup['centre_world']); r = max(2., cup['judged_radius_m'] * scale)
            dr.ellipse((x - r, y - r, x + r, y + r), fill=colour)
        _put(image, '↑上', 11, (170, 190, 205), (x0 + 8, y0 + th + 4))

    # -- interaction -----------------------------------------------------------
    def reset_view(self, draw=True):
        c = self.camera; c.type = self.mj.mjtCamera.mjCAMERA_FREE; home = getattr(self, 'default_camera', None) or DEFAULT_CAMERA
        c.lookat[:] = home['lookat']; c.distance = home['distance']
        c.azimuth = home['azimuth']; c.elevation = home['elevation']
        if draw: self.draw()

    def _start(self, e, action): self._drag = (action, e.x, e.y)

    def _end(self, _): self._drag = None

    def _move(self, e):
        if self._drag is None or self.display is None: return
        action, x0, y0 = self._drag; h = max(self.canvas.winfo_height(), 1)
        self.mj.mjv_moveCamera(self.display.model, action, (e.x - x0) / h, (e.y - y0) / h, self.camera)
        self._drag = (action, e.x, e.y); self.draw()

    def _wheel(self, direction):
        if self.display is None: return
        self.mj.mjv_moveCamera(self.display.model, self.mj.mjtMouse.mjMOUSE_ZOOM, 0, -.06 * direction, self.camera)
        self.draw()

    def _pick(self, e):
        if self.display is None or self.renderer is None: return None
        w, h = max(self.canvas.winfo_width(), 1), max(self.canvas.winfo_height(), 1)
        sel = np.zeros(3); geom = np.array([[-1]], np.int32); flex = np.array([[-1]], np.int32); skin = np.array([[-1]], np.int32)
        # Field 2026-12-01: a hover before the first render (scene camera
        # frustum still zero) raised mujoco.FatalError "frustum_near too small".
        # Picking is a display nicety: no pick until a frame exists, never raise.
        if not getattr(self.renderer.scene.camera[0], 'frustum_near', 0.) > 0.:
            return None
        try:
            self.mj.mjv_select(self.display.model, self.display.data, self.renderer.option, w / h, e.x / w, 1 - e.y / h,
                               self.renderer.scene, sel, geom, flex, skin)
        except Exception:
            return None
        return self.display.name_of(int(geom[0, 0])) if geom[0, 0] >= 0 else None

    def _hover(self, e):
        if self._drag is not None or time.monotonic() - self._hover_at < .06: return
        self._hover_at = time.monotonic(); picked = self._pick(e)
        self._set_hover(None if picked is None else picked[1] + ('（半透明）' if picked[0] in self.wire else ''))

    def _set_hover(self, text):
        if text != self.hovered: self.hovered = text; self.draw()

    def _toggle_wire(self, e):
        picked = self._pick(e)
        if picked is None: return
        key = picked[0]
        if key in self.wire:
            self.wire.discard(key)
            d = self.display
            for g in d.ids(key) or [g for g, kv in d.task_names.items() if kv[0] == key]: d.model.geom_rgba[g] = d.base_rgba[g]
        else:
            self.wire.add(key)
        self._drag = None; self.draw()

    def open_window(self):
        top = tk.Toplevel(self); top.title('三维仿真环境（只读）'); top.geometry('1400x900')
        view = SceneViewGPU(top, standalone=True, **self._args); view.pack(fill='both', expand=True, padx=6, pady=6)
        view.offset.set(self.offset.get()); view.wire = set(self.wire)
        for attr in ('lookat',): getattr(view.camera, attr)[:] = getattr(self.camera, attr)
        view.camera.distance, view.camera.azimuth, view.camera.elevation = self.camera.distance, self.camera.azimuth, self.camera.elevation
        view.load()

        def tick():
            try:
                if not top.winfo_exists(): return
                view.refresh(); top.after(300, tick)
            except tk.TclError: pass
        tick()

    def _destroyed(self, e):
        if e.widget is not self: return
        if self._anim is not None:
            try: self._root().after_cancel(self._anim)
            except Exception: pass
            self._anim = None
        if self.renderer is not None:
            self.renderer.close(); self.renderer = None


_GPU_OK = None


def gpu_available():
    """True when an EGL context on the GPU can be created in this process (checked once)."""
    global _GPU_OK
    if _GPU_OK is None:
        try:
            import mujoco
            from mujoco.egl import GLContext
            ctx = GLContext(64, 64); ctx.make_current()
            from OpenGL import GL
            vendor = GL.glGetString(GL.GL_RENDERER) or b''
            ctx.free(); _GPU_OK = b'llvmpipe' not in vendor.lower()
        except Exception:
            _GPU_OK = False
    return _GPU_OK


def make_scene_view(parent, **kwargs):
    """GPU view when available, else the Tk canvas view (same interface)."""
    return SceneViewGPU(parent, **kwargs) if gpu_available() else SceneView3D(parent, **kwargs)
