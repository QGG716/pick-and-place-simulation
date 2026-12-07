"""Task 2026-12-07 section 1.2: the top-front overhang, at the target's lateral span, of every support object
under the target in its task world (rest-overlap pieces, interface / beside pieces, shared-lower clips,
observed supports, resting bodies or their parts). Overhang = how far the object's top face reaches toward the
robot past P_upper (the target's measured front face meets its support plane), along f (the horizontal part
of the measured front-face normal), over the target's measured lateral span.
Usage: other_supports.py OUT.json FOLDER [FOLDER ...]"""
import json, sys
from pathlib import Path
import numpy as np

def kind(o, tid):
    i = o['id']
    if o.get('support_front_part'):return 'resting_part_'+o['support_front_part']
    if o.get('rule') == 'UNRESOLVED_REST_OVERLAP_IGNORED' or '_rest_' in i:return 'rest_overlap'
    if o.get('interface_piece_of'):return 'interface_piece'
    if o.get('beside_piece_of'):return 'beside_piece'
    if o.get('shared_lower_clip'):return 'shared_lower_clip'
    if o.get('category') == 'observed_support':return 'observed_support'
    if i.startswith('rgbd_resting_support_') or i.startswith('rgbd_confirmed_stack_support_'):return 'resting_body'
    return o.get('category')

def run(folder):
    f = Path(folder)
    plan_file = f/'complete-plan-NOT-EXECUTABLE.json'
    geometry = json.loads((f/'geometry.json').read_text())
    if plan_file.exists():
        tid = json.loads(plan_file.read_text())['plan']['binding']['physical_cycle']['target']['id']
    else:
        tids = [p.name[len('native-scene-'):-5] for p in f.glob('native-scene-*.json')]
        if not tids:return []
        tid = tids[0]
    wf = f/f'native-scene-{tid}.json'
    world = json.loads((wf if wf.exists() else f/'native-scene.json').read_text())['world']
    box = next(b for b in geometry['boxes'] if b['id'] == tid)
    m = box.get('measured_box') or box
    T = np.asarray(m['pose'], float); R = T[:3, :3]; half = np.asarray(m['size_m'], float)/2; C = T[:3, 3]
    # the support plane under the target: its bottom face (the envelope's lowest face, as detach_supports binds it)
    env = np.asarray(box['corners_m'], float); up = np.array([0, 0, 1.])
    vertical = int(np.argmax(abs(R[2]))); n = R[:, vertical]*np.sign(R[2, vertical]); off = float(np.min(env@n))
    face = R[:, 2]; fh = face-up*(face@up); fh /= np.linalg.norm(fh)
    if fh@(C - np.mean(env, 0)) < 0 and False:fh = -fh
    lat = np.cross(up, fh)
    P = np.linalg.solve(np.array([face, n, lat]), np.array([face@(C+face*half[2]), off, lat@C]))
    span = float(abs(R[:, 0]@lat)*half[0]+abs(R[:, 1]@lat)*half[1]+abs(R[:, 2]@lat)*half[2])
    rows = []
    for o in world:
        if o['id'] == tid:continue
        bound = o.get('supports_target_id') == tid or o.get('category') == 'observed_support' and o['id'].endswith(tid)
        if not bound or o.get('category') == 'adjacent_contact':continue
        Ob = np.asarray(o['pose'], float)
        if 'size' not in o:      # a convex mesh: its vertices within 15 mm of its top, inside the lateral span
            V = np.asarray(o['convex_mesh']['vertices'], float)@Ob[:3, :3].T+Ob[:3, 3]
            V = V[(V@n >= (V@n).max()-.015) & (abs((V-P)@lat) <= span)]
            best = float(((V-P)@fh).max()) if len(V) else None
            rows.append(dict(record=f.name, target=tid[-10:], object=o['id'][-60:], kind=kind(o, tid), mesh=True,
                             overhang_mm=None if best is None else round(best*1e3, 1),
                             top_below_plane_mm=None if not len(V) else round(float(off-(V@n).max())*1e3, 1)))
            continue
        h = np.asarray(o['size'], float)/2
        ax = int(np.argmax(abs(Ob[2, :3]))); s = np.sign(Ob[2, ax])
        others = [a for a in range(3) if a != ax]
        g = np.linspace(-1, 1, 41); best = None; top_below = None
        for a in g:
            for b in g:
                L = np.zeros(3); L[ax] = s*h[ax]; L[others[0]] = a*h[others[0]]; L[others[1]] = b*h[others[1]]
                p = Ob[:3, 3]+Ob[:3, :3]@L
                if abs((p-P)@lat) > span:continue
                v = float((p-P)@fh)
                if best is None or v > best:best, top_below = v, float(off-p@n)
        rows.append(dict(record=f.name, target=tid[-10:], object=o['id'][-60:], kind=kind(o, tid),
                         overhang_mm=None if best is None else round(best*1e3, 1),
                         top_below_plane_mm=None if top_below is None else round(top_below*1e3, 1)))
    return rows

if __name__ == '__main__':
    rows = [r for x in sys.argv[2:] for r in run(x)]
    Path(sys.argv[1]).write_text(json.dumps(rows, ensure_ascii=False, indent=1))
    from collections import defaultdict
    agg = defaultdict(list)
    for r in rows:
        if r['overhang_mm'] is not None:agg[r['kind']].append(r['overhang_mm'])
    for k, v in sorted(agg.items()):
        print(k, 'objects', len(v), 'overhang>5mm', sum(x > 5 for x in v), 'max', max(v), 'median', float(np.median(v)))
