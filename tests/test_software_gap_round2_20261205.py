"""Software gap round 2 (task 2026-12-05, user decisions D1-D7): fakes only.

No device, no motion and no valve command exist in these tests.
"""
import numpy as np
import pytest

from unloading_sim.workbench.single_carton.cycle import Cycle, WAIT_RECEIVER
from test_single_carton_cycle import Clock, Robot, Vacuum
from test_detach_transfer_one_segment_20261202 import CONFIG, merged_plan
from test_software_gap_20261203 import Gate


# -- D1: gate after the grip confirmation, before the detach_transfer commit ------------

def test_d1_gate_after_grip_confirmation():
    records = []
    clock = Clock(); robot = Robot(clock); vacuum = Vacuum(clock)
    c = Cycle(robot, vacuum, CONFIG, lambda **e: records.append(e), lambda *a: None, lambda *a: None, clock)
    c.ready('t', merged_plan()); c.transfer_gate = Gate(clock, opens_at=clock() + 30.)()
    c.start(); robot.finish(); c.tick(); robot.finish(); c.tick()
    # The gate is closed, yet approach and contact ran and the vacuum is being established.
    assert c.state == 'ESTABLISH_VACUUM' and len(robot.calls) == 2
    vacuum.kpa = -65; clock.step(); vacuum.stamp = clock(); c.tick(); clock.step(1.1); c.tick(); vacuum.stamp = clock(); c.tick()
    assert c.state == WAIT_RECEIVER and c.gate_index == 2 and len(robot.calls) == 2
    states = [e['state'] for e in records if e.get('kind') == 'stage']
    assert states.index('ESTABLISH_VACUUM') < states.index(WAIT_RECEIVER)
    # Between establishing the vacuum and the gate there is only the grip confirmation (no motion).
    assert states[states.index('ESTABLISH_VACUUM') + 1:states.index(WAIT_RECEIVER)] == ['ATTACHMENT_CONFIRMED']
    clock.step(30.); vacuum.stamp = clock(); c.tick()
    assert c.state == 'DETACH_TRANSFER_LOADED' and len(robot.calls) == 3
