"""Field 2026-12-16: a capture waits for the joint reading after its frame instead of failing on the race."""
from types import SimpleNamespace as NS

import numpy as np

from unloading_sim.workbench.single_carton.calibration_panel import CalibrationPanel, JOINT_POLL_COUNT


def run(joint_period_ms, moved_deg=0., stops=False):
    """Simulated clock: frames every 33 ms, joints every joint_period_ms."""
    import time
    base = time.monotonic_ns(); clock = [0]; queue = []
    joint = lambda n: NS(sample_id=f'j{n}', q_rad=np.radians([moved_deg*(n > 0)]*6), mapping_id='m',
                         stamp=NS(received_monotonic_ns=base+int(n*joint_period_ms*1e6)))
    frame = lambda n: NS(observation_id=f'f{n}', stamp=NS(received_monotonic_ns=base+int(n*33e6)))
    backend = NS(joint=joint(0), frame=frame(0))
    panel = CalibrationPanel.__new__(CalibrationPanel)
    panel.backend, panel.busy, shown, saved = backend, False, [], []
    panel.show = lambda text, append=False: shown.append(text)
    panel.root = NS(after=lambda ms, fn: queue.append((ms, fn)))
    panel._stationary(lambda f, q, ev: saved.append((f, ev)))
    while queue:
        ms, fn = queue.pop(0); clock[0] += ms
        assert panel.busy
        backend.frame = frame(int(clock[0]//33))
        if not stops:
            backend.joint = joint(int(clock[0]//joint_period_ms))
        fn()
    return panel, shown, saved, clock[0]


def test_every_joint_phase_is_captured():
    for period in np.linspace(20, 150, 60):
        panel, shown, saved, t = run(period)
        assert not shown and len(saved) == 1 and not panel.busy
        f, ev = saved[0]
        assert ev['joint_after_received_ns'] > ev['frame_received_ns'] and f.observation_id == 'f12' and t < 600


def test_rules_still_refuse():
    _, shown, saved, _ = run(67, moved_deg=1.)
    assert not saved and '仍在运动' in shown[0]
    panel, shown, saved, t = run(67, stops=True)
    assert not saved and '没有新的关节读数' in shown[0] and not panel.busy and t == 400+20*JOINT_POLL_COUNT
