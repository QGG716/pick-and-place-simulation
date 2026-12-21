"""User decisions 2026-12-16 after field job 252594fe (pump off): "一是"跨轮继承"要生效，二是释放侧和当前画面无关的计算（释放区
逆解、回程线）每次作业只算一次，三是现场树要把“每箱等压力的 6–7 s”给省掉，确认成功、判压力和判释放都要做得很快，不用担心箱子没吸住、
没释放的问题。四是第三层右箱用顶吸，你去解决"相邻面公共棱"的问题，五是本轮吸附的任何问题，都不能影响下一轮的计划".

Fakes only: no serial port, SDK connection, motion or valve write; physical acceptance NOT_RUN.
"""
from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from test_single_carton_cycle import Clock, Robot, Vacuum
from test_single_carton_start_release_cycle import separate_plan
from test_observation_release_separate_20261202 import no_withdraw_plan
from unloading_sim.workbench.continuous import job as J
from unloading_sim.workbench.single_carton import vacuum as V
from unloading_sim.workbench.single_carton.cycle import (Cycle, RECORD_ONLY_RESULT, WAIT_NEXT, grip_failure_policy, GRIP_FAILURE_MODE)

ROOT = Path(__file__).resolve().parents[1]
RECORD_ONLY = dict(mode=V.PRESSURE_RECORD_ONLY_MODE, grip_dwell_s=.7, release_dwell_s=.6, basis='user decision 2026-12-16')
VACUUM = dict(grip_below_kpa=-60., hold_below_kpa=-30., release_above_kpa=-10., grip_dwell_s=1., release_dwell_s=1.,
              grip_timeout_s=3., release_timeout_s=3., max_age_s=3.)


# -- item 3 / 5: the pressure is recorded, it never decides --------------------------------

def make(decide=None, **over):
    clock = Clock(); robot = Robot(clock); vacuum = Vacuum(clock); records = []
    c = Cycle(robot, vacuum, dict(VACUUM, pressure_record_only=RECORD_ONLY, **over), lambda **e: records.append(e), lambda *a: None,
              lambda *a: None, clock, physical_io=True, grip_failure=grip_failure_policy(dict(grip_failure_policy=dict(mode=GRIP_FAILURE_MODE, basis='t'))))
    c.ready('one-box', no_withdraw_plan() if decide else separate_plan()); c.after_release = decide
    return c, clock, robot, vacuum, records


def to_vacuum(x):
    c, t, r, v, _ = x
    c.start(); r.finish(); c.tick(); r.finish(); c.tick()
    assert c.state == 'ESTABLISH_VACUUM' and v.commands == ['grip']
    return x


def test_switch_is_explicit_and_validated():
    assert V.pressure_record_only(VACUUM) is None
    assert V.pressure_record_only(dict(VACUUM, pressure_record_only=RECORD_ONLY))['grip_dwell_s'] == .7
    for bad in (dict(RECORD_ONLY, mode='OFF'), dict(RECORD_ONLY, basis=' '), dict(RECORD_ONLY, grip_dwell_s=0.), dict(RECORD_ONLY, release_dwell_s=9.),
                dict(RECORD_ONLY, extra=1), {k: v for k, v in RECORD_ONLY.items() if k != 'release_dwell_s'}, 'on'):
        with pytest.raises(ValueError, match='PRESSURE_RECORD_ONLY_INVALID'):
            V.pressure_record_only(dict(pressure_record_only=bad))


def test_pump_off_round_goes_through_on_the_dwells_and_never_claims_a_physical_cycle():
    seen = []
    c, t, r, v, events = to_vacuum(make(decide=lambda cyc, q: seen.append(cyc.grip_failed) or dict(action='DIRECT')))
    v.kpa = -2.
    t.step(.5); c.tick(); assert c.state == 'ESTABLISH_VACUUM'
    t.step(.21); c.tick(); assert c.state == 'DETACH' and not c.grip_failed          # 0.7 s after the valve, no vacuum
    t.step(1.); c.tick(); r.finish(); c.tick(); assert c.state == 'TRANSFER_LOADED'    # no holding-loss stop
    r.finish(); c.tick(); assert c.state == 'RELEASE' and v.commands == ['grip', 'release']
    t.step(.05); c.tick(); assert c.state == WAIT_NEXT and c.release_confirmed and not v.holding   # -2 kPa meets the release threshold at once
    c.tick()
    assert c.state == 'COMPLETE' and seen == [False]                                # the next carton starts directly
    status = c.status()
    assert events[-1]['result'] == RECORD_ONLY_RESULT and not c.physical_complete and status['physical_result'] == 'NOT_COMPLETE'
    assert status['pressure_evidence']['held'] is False and status['pressure_evidence']['released'] is True
    assert [e['threshold_met'] for e in events if e['kind'] == 'pressure_not_gated'] == [False, True]


def test_a_vacuum_that_builds_ends_the_dwell_early_and_is_recorded_as_held():
    c, t, r, v, events = to_vacuum(make())
    v.stamp = t() - .1; v.kpa = -80.; t.step(.1); c.tick(); assert c.state == 'ESTABLISH_VACUUM'   # reading from before the valve
    v.stamp = None; t.step(.2); c.tick(); assert c.state == 'DETACH'
    t.step(1.); c.tick(); r.finish(); c.tick(); r.finish(); c.tick(); assert c.state == 'RELEASE'
    t.step(.3); c.tick(); assert c.state == 'RELEASE'                                       # still -80 kPa, dwell not over
    t.step(.31); c.tick(); assert c.state == 'WITHDRAW_EMPTY' and not v.holding                # goes on whatever the pressure says
    r.finish(); c.tick(); r.finish(); v.kpa = -1.; t.step(.5); c.tick()
    assert c.state == 'COMPLETE'
    assert c.status()['pressure_evidence']['held'] is True and c.status()['pressure_evidence']['released'] is True


def test_vacuum_lost_while_carrying_is_recorded_not_stopped():
    c, t, r, v, events = to_vacuum(make())
    v.kpa = -80.; t.step(.2); c.tick(); assert c.state == 'DETACH'
    v.kpa = -5.; t.step(1.); c.tick(); assert c.state == 'DETACH'
    assert c.status()['pressure_evidence']['held'] is False


def test_a_dead_board_still_stops():
    c, t, r, v, _ = to_vacuum(make())
    v.stamp = t(); t.step(3.1); c.tick()
    assert c.state == 'STOPPING' and 'PRESSURE' in c.reason


def owner(record_only):
    o = V.VacuumOwner(dict(VACUUM, establish_commands=[0x12], release_commands=[0x13], **(dict(pressure_record_only=RECORD_ONLY) if record_only else {})),
                      open_port=lambda path: None, clock=lambda: 10.)
    sample = NS(integrity='CHECKED_BINARY', kpa=-2., stamp=NS(received_monotonic_ns=int(9.9e9)))
    o.observer = NS(gauges=lambda: {1: sample}, alarms={}, _port=NS(write=len))
    o.connected = True
    return o


def test_gauge_alarm_is_recorded_only_and_a_motor_alarm_still_stops():
    strict, o = owner(False), owner(True)
    strict.observer.alarms = o.observer.alarms = {0xF2: {}, 0x22: {}}
    assert o.pressure()['kpa'] == -2.
    with pytest.raises(ValueError, match='VACUUM_BOARD_ALARM'):
        strict.pressure()
    o.observer.alarms = {0xF1: {}}
    with pytest.raises(ValueError, match='VACUUM_BOARD_ALARM'):
        o.pressure()


def test_job_counts_every_round_and_reports_the_held_ones():
    rounds = [dict(cycle_state='COMPLETE', grip_failed=False, pressure_evidence=dict(held=h)) for h in (True, False, None)]
    assert J._carried(rounds) == 1 and J._flow_completed(rounds) == 3
    assert J._carried([dict(cycle_state='COMPLETE', grip_failed=False)]) == 1                  # the reviewed gate: unchanged


def test_fake_io_batch_with_the_pump_off_keeps_every_preplan_and_goes_direct(tmp_path):
    out = tmp_path / 'fake'
    done = subprocess.run([sys.executable, str(ROOT / 'tools/software_gap_fake_job.py'), '--output', str(out), '--boxes', '3',
                           '--wait-position', 'BEFORE_TRANSFER', '--after-cycle', 'RELEASE_CONFIRMED_SAMPLES_IMMEDIATE_CAPTURE', '--batch',
                           '--direct-next', '--timeout-s', '100', '--grip-fail-at', '1,2,3,4,5', '--pressure-record-only', '0.7,0.6'],
                          capture_output=True, text=True, timeout=240)
    assert done.returncode == 0, done.stderr[-2000:]
    result = json.loads((out / 'fake-job-result.json').read_text())
    ev = [json.loads(line) for f in (out / 'records' / 'jobs').glob('*/events.jsonl') for line in f.read_text().splitlines()]
    log = json.loads((out / 'fake-job-log.json').read_text())
    assert result['end']['reason'] == 'CARTON_COUNT_REACHED' and result['grip_failed_rounds'] == 0 and result['completed'] == 0
    assert [e['plan_source'] for e in ev if e['kind'] == 'round_plan_ready'] == [
        'BATCH_HEAD', 'BATCH_PREPLAN_DIRECT_FROM_RELEASE', 'BATCH_PREPLAN_DIRECT_FROM_RELEASE']
    assert [e['stage'] for e in log if e['kind'] == 'submit'] == ['approach', 'contact', 'detach_transfer'] * 3 + ['return_empty']


def test_fault_value_cannot_prove_grip_or_release_in_record_only_mode():
    c,t,r,v,events=to_vacuum(make())
    v.kpa=-1000.
    t.step(.15);c.tick()
    assert c.state=='ESTABLISH_VACUUM'
    t.step(.60);c.tick()
    assert c.state=='DETACH'
    t.step(.5);c.tick();r.finish();c.tick();r.finish();c.tick()
    t.step(.61);c.tick()
    report=c.pressure_evidence()
    assert report['held'] is None and report['released'] is None
    assert report['grip']['invalid_readings']>0 and report['release']['invalid_readings']>0
    assert all(not row['threshold_met'] for row in events if row['kind']=='pressure_not_gated')
