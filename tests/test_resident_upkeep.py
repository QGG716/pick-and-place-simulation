"""resident_upkeep and the caches of the whole-job planning speed round (2026-12-26). Same values, less work."""
import gc
import json
import threading
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from unloading_sim.workbench import binary_frames as B, plan_record as R
from unloading_sim.workbench.single_carton import geometry as G, layered_audit as A, lift_height as H, upkeep as U
from unloading_sim.workbench.single_carton import plan_process as PP, planner as PL

ON = dict(resident_upkeep=dict(mode='OUTSIDE_PLANNING', basis='test'))
REUSE = dict(binding_hash_cache=True,
             binding_track_reuse=dict(mode='REUSE_WHILE_DEV_INO_SIZE_MTIME_NS_CTIME_NS_UNCHANGED', basis='test'))


@pytest.mark.parametrize('value', ['ON', {}, dict(mode='X', basis='b'), dict(mode='OUTSIDE_PLANNING'),
                                   dict(mode='OUTSIDE_PLANNING', basis=' '), dict(mode='OUTSIDE_PLANNING', basis='b', more=1)])
def test_option(value):
    assert U.policy({}) is None and U.policy(None) is None and U.policy(ON) == ON['resident_upkeep']
    assert U.policy(dict(resident_upkeep=dict(mode='OFF', basis='b'))) is None
    with pytest.raises(ValueError, match='RESIDENT_UPKEEP_INVALID'):
        U.policy(dict(resident_upkeep=value))


def test_collection_is_suspended_only_inside_and_only_when_on():
    assert gc.isenabled()
    with U.collection_suspended({}):
        assert gc.isenabled()
    with pytest.raises(KeyError):
        with U.collection_suspended(ON):
            assert not gc.isenabled()
            with U.collection_suspended(ON):
                assert not gc.isenabled()
            assert not gc.isenabled()
            raise KeyError
    assert gc.isenabled()
    gc.disable()
    try:
        with U.collection_suspended(ON):
            pass
        assert not gc.isenabled()      # what was off stays off
    finally:
        gc.enable()


def test_a_long_plan_gets_its_collection_back(monkeypatch):
    monkeypatch.setattr(U, 'SUSPEND_LIMIT_S', .05)
    with U.collection_suspended(ON):
        assert not gc.isenabled()
        end = time.monotonic() + 5
        while not gc.isenabled() and time.monotonic() < end:
            time.sleep(.01)
        assert gc.isenabled()
    assert gc.isenabled()


def test_concurrent_blocks_leave_collection_as_it_was():
    def work():
        for _ in range(300):
            with U.collection_suspended(ON):
                pass
    threads = [threading.Thread(target=work) for _ in range(4)]
    [t.start() for t in threads]; [t.join() for t in threads]
    assert gc.isenabled() and U._paused['count'] == 0


def test_records_wait_for_the_plan_but_not_forever():
    gate = U.PlanningGate(); passed = threading.Event()
    assert gate.wait(0)
    with gate.planning():
        assert not gate.wait(.01)
        t = threading.Thread(target=lambda: (gate.wait(5), passed.set())); t.start()
        assert not passed.wait(.05)
    assert passed.wait(2); t.join()


def test_dedicated_records_yield_before_every_request(tmp_path):
    order = []
    rec = NS(record_worker=lambda: NS(main='w', wait_ready=lambda s: None, begin_task=lambda: 1, end_task=lambda: None),
             native_call=lambda x: order.append(('call', x)) or x, write_evidence=lambda *a, **k: None)
    rec.record_runner = lambda kind: (lambda segment, folder: [rec.native_call(1), rec.native_call(2)])
    owner = NS(record_worker_holder={}, site={}, record_yield=lambda: order.append('hold'))
    PL.SinglePlanner.run_dedicated_record_audits(owner, rec, [('k', dict(stage='s'))], [], tmp_path, 'r.json', 1)
    assert order == ['hold', 'hold', ('call', 1), 'hold', ('call', 2)]


class Tracker:   # SinglePlanner's own methods on a bare object
    track = PL.SinglePlanner.track; prehash = PL.SinglePlanner.prehash
    file_identity = staticmethod(PL.SinglePlanner.file_identity); cacheable = staticmethod(PL.SinglePlanner.cacheable)

    def __init__(self, site): self.site = site; self.files = {}; self.hash_cache = {}
    def enabled(self, name): return self.site.get(name) is True


def test_prehash_and_track_without_a_second_resolve(tmp_path, monkeypatch):
    f = tmp_path/'a.bin'; f.write_bytes(b'one'); g = tmp_path/'b.bin'; g.write_bytes(b'other'); link = tmp_path/'link'; link.symlink_to(f)
    time.sleep(PL.BINDING_RACY_WINDOW_NS/1e9+.05)
    p = Tracker(REUSE); name = str(f.resolve())
    assert p.prehash([f, link, tmp_path/'missing']) == 1 and p.files == {} and list(p.hash_cache) == [name]
    assert p.prehash([f]) == 0 and Tracker(dict(binding_hash_cache=True)).prehash([f]) == 0
    hashed = []; real = PL.file_hash
    monkeypatch.setattr(PL, 'file_hash', lambda path: hashed.append(str(path)) or real(path))
    assert str(p.track(name)) == name and p.files == {name: real(f)} and not hashed
    p.track(link); assert p.files == {name: real(f)} and not hashed       # a link is recorded under its real name
    f.write_bytes(b'two!'); p.track(name)
    assert hashed == [name] and p.files[name] == real(f)                 # changed: hashed again
    link2 = tmp_path/'moved'; f.rename(link2); f.symlink_to(g)            # the same name now leads to another file
    assert str(p.track(name)) == str(g.resolve()) and p.files[str(g.resolve())] == real(g)


def test_mechanism_is_parsed_again_only_after_a_change(tmp_path, monkeypatch):
    a, b = tmp_path/'m.json', tmp_path/'r.yaml'; a.write_text('1'); b.write_text('1'); parsed = []
    monkeypatch.setattr(H, 'load_roles', lambda p: parsed.append(p) or dict(roles=str(p)))
    monkeypatch.setattr(H, 'load_manifest', lambda p: str(p)); monkeypatch.setattr(H, 'LiftMechanism', lambda m, r: (m, r))
    monkeypatch.setattr(H, '_MECHANISMS', {})
    first = H.mechanism_files(a, b); H.mechanism_files(a, b)
    assert len(parsed) == 2                                               # just written: could still change unseen
    monkeypatch.setattr(H, '_RACY_NS', 0)
    second = H.mechanism_files(a, b); assert H.mechanism_files(a, b)[0] is second[0] and len(parsed) == 3 and second == first
    a.write_text('22'); H.mechanism_files(a, b); assert len(parsed) == 4


def test_float_blocks_are_recognised_as_before():
    def vector(v): return isinstance(v, list) and len(v) > 0 and all(type(x) is float for x in v)
    def matrix(v):
        if not isinstance(v, list) or not v or not isinstance(v[0], list) or not v[0]: return False
        return all(isinstance(r, list) and len(r) == len(v[0]) and all(type(x) is float for x in r) for r in v)
    row = [1., 2.]
    for v in ([], None, 'x', (1.,), [1.], [1., 2], [1, 2.], [True, 1.], [np.float64(1.), 1.], [1., None], [1., [1.]], [[]], [[], [1.]],
              [row, row], [row, [1.]], [row, [1., 2]], [row, (1., 2.)], [row, None], [row, 1.], [[1, 2.], row], [[1., [2.]], row],
              [row]*40 + [[1., 'a']], [{}, row], [row, {}], [float('nan')]*70, [[-0., 1e300]]*40):
        assert B._float_vector(v) == vector(v) and B._float_matrix(v) == matrix(v), v
    value = dict(path=[row]*40, mixed=[row]*39+[[1., 2]], v=[.5]*64, short=[.5]*3, deep=[dict(a=[row]*50)])
    header, blocks = B.split(value)
    assert len(blocks) == 3 and json.dumps(B.merge(header, blocks), sort_keys=True) == json.dumps(value, sort_keys=True)


def test_plan_record_keeps_every_value_and_type(tmp_path):
    plan = dict(a=1, b=True, c=None, d='x/y~', e=1.5, f=[1, 2., 'z', None, False], g=dict(h=[dict(i=[])], j={}), q=[[float(i), .5] for i in range(80)])
    R.write(tmp_path/'p.json', plan); back = R.load(tmp_path/'p.json')
    assert json.dumps(back, sort_keys=True) == json.dumps(plan, sort_keys=True)


def request(world, sha='f'*64, **more):
    return dict(dict(op='validate', world=world, scene_fingerprint=sha, stage='transfer', probe_path=[[0.]*6, [.1]*6]), **more)


def test_audit_fingerprint_names_the_registered_scene_only():
    world = [dict(id='a', size=[1., 2., 3.])]; copy = json.loads(json.dumps(world)); scene = (world, 'f'*64); at = ((0, 1, 2, 'X'), 'v')
    known = A.fingerprint(request(world), *at, scene)
    assert known == A.fingerprint(request(world), *at, scene) != A.fingerprint(request(world), *at)
    # Another object, another fingerprint or no scene: the world itself is hashed as before.
    for r, s in ((request(copy), scene), (request(world, 'e'*64), scene), (request(world), (None, None)), (request(world), (world, 'e'*64))):
        assert A.fingerprint(r, *at, s) == A.fingerprint(r, *at)
    assert A.fingerprint(request(world, stage='detach'), *at, scene) != known
    assert A.fingerprint(request(world, probe_path=[[0.]*6, [.2]*6]), *at, scene) != known


def test_many_corners_equal_single_corners():
    rng = np.random.default_rng(1); poses = []
    for _ in range(50):
        q, _r = np.linalg.qr(rng.normal(size=(3, 3))); q *= np.sign(np.linalg.det(q)); T = np.eye(4); T[:3, :3] = q; T[:3, 3] = rng.normal(size=3); poses.append(T.tolist())
    sizes = rng.uniform(.05, 1, (50, 3)).tolist()
    assert np.allclose(G.corners_many(poses, sizes), [G.corners(p, s) for p, s in zip(poses, sizes)], rtol=0, atol=1e-15)
    poses[7][0][0] += .01
    with pytest.raises(ValueError, match='INVALID_RIGID_TRANSFORM'):
        G.corners_many(poses, sizes)


@pytest.mark.parametrize('batched', [False, True])
def test_lift_split_finds_the_first_risen_state(batched, monkeypatch):
    def tcp(q): T = np.eye(4); T[2, 3] = q[0]; return T
    planner = NS(coordinate_model=NS(tcp=tcp))
    if batched:
        monkeypatch.setattr(PL, 'batched_tcp', lambda p: lambda Q: np.array([tcp(q) for q in Q]))
    split = lambda z: PL.SinglePlanner.lift_split(planner, [[v]+[0.]*5 for v in z], [0.]*6, dict(lift_m=.03), .01)
    z = np.linspace(0, .05, 1300); expected = int(np.flatnonzero(z >= .02-1e-9)[0])
    assert split(z) == dict(state=expected, rise_m=pytest.approx(.02))
    assert split(z*0) is None and split(z+1) is None and split([0., 0., 1.]) is None


def test_the_planning_process_is_warmed_once_per_height():
    sent = []; process = object.__new__(PP.PlanProcess)
    process.__dict__.update(keep_warm=True, warmed=None, closed=False, error=None, ready=threading.Event(), send_lock=threading.Lock(), conn=NS(send=sent.append))
    state = dict(h_m=.1)
    assert not process.warm(state)            # not started yet: the first plan loads it as before
    process.ready.set()
    assert process.warm(state) and not process.warm(dict(state)) and process.warm(dict(h_m=.2)) and not process.warm(None)
    assert sent == [('warm', dict(h_m=.1)), ('warm', dict(h_m=.2))]
    process.keep_warm = False; assert not process.warm(state)
    process.keep_warm = True; process.conn = NS(send=lambda m: (_ for _ in ()).throw(OSError())); assert not process.warm(state)
