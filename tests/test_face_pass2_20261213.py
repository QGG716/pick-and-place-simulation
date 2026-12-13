"""2026-12-13 second pass over the cartons a finished 2026-12-12 chain left, the upper-arm gate opened step by step
(user "适当放开上臂门，再试试L5和L4未卸下的箱子"): gate-step parsing, the resumed chain state, linked attempt folders."""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
import simulate_eco65_face_release_layers as sim  # noqa: E402


def _points(q, n):
    return [dict(t=0.005 * k, q=list(q), v=[0.] * 6, a=[0.] * 6) for k in range(n)]


def _fake_run(tmp_path):
    run = tmp_path / 'run'; run.mkdir()
    for name in ('00-sim_L06_C3-a-top', '01-sim_L05_C3-a-top', '02-sim_L05_C1-a-top', 'progress-only'):
        (run / name).mkdir()
    end = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
    plan = dict(segments=[dict(stage='approach', prepared=dict(points=_points([0.] * 6, 3))),
                          dict(stage='withdraw', prepared=dict(points=_points(end, 4))),
                          dict(stage='return_empty', prepared=dict(points=_points([0.] * 6, 200)))])
    (run / '01-sim_L05_C3-a-top' / 'plan.json').write_text(json.dumps(plan))
    rows = [dict(id='sim_L06_C3', layer=6, result='UNLOADED', plan='A', release_to='TRANSVERSE',
                 chain=dict(folder='00-sim_L06_C3-a-top', t_start_s=0., t_release_s=40., t_end_s=45., clearing=dict(clearing_time_s=2.))),
            dict(id='sim_L05_C3', layer=5, result='UNLOADED', plan='A', release_to='TRANSVERSE',
                 chain=dict(folder='01-sim_L05_C3-a-top', t_start_s=45., t_release_s=90., t_end_s=96.5, clearing=dict(clearing_time_s=3.))),
            dict(id='sim_L05_C1', layer=5, result='NOT_UNLOADED'),
            dict(id='sim_L04_C1', layer=4, result='NOT_ATTEMPTED_CARTON_ON_TOP'),
            dict(id='sim_L03_C1', layer=3, result='NOT_ATTEMPTED_USER_SKIPPED_LOW_LAYER')]
    events = [dict(kind='segment', carton='sim_L05_C3', t0=45., t1=96.5),
              dict(kind='return_last', carton='sim_L05_C3', t0=96.5, t1=97.5)]
    rep = dict(results=rows, order=['sim_L06_C3', 'sim_L05_C3', 'sim_L05_C1', 'sim_L04_C1'], seconds=12.,
               chain=dict(complete=True, events=events, lift_h_end_m=-0.087, lift_h_start_m=-0.046))
    (run / 'simulation-report.json').write_text(json.dumps(rep))
    return run, end


def test_gate_steps_ascending_within_bounds():
    assert sim.parse_gate_steps('65,70,75,80,90') == [65., 70., 75., 80., 90.]
    for bad in ('70,65', '65,65', '40,70', '65,200', ''):
        with pytest.raises(SystemExit):
            sim.parse_gate_steps(bad)


def test_resume_state_continues_after_the_last_unloaded_carton(tmp_path):
    run, end = _fake_run(tmp_path)
    st = sim.resume_state(run)
    assert st['done'] == ['sim_L06_C3', 'sim_L05_C3']
    assert st['left'] == ['sim_L05_C1', 'sim_L04_C1']          # the low-layer skip is not a leftover
    assert st['last'] == 'sim_L05_C3'
    np.testing.assert_allclose(st['q'], end)                   # end of the last non-return segment
    assert st['h'] == pytest.approx(-0.087) and st['t'] == pytest.approx(96.5)
    prev = st['prev']
    assert prev['id'] == 'sim_L05_C3' and prev['release_to'] == 'TRANSVERSE' and prev['drop'] is None
    assert prev['clear_at'] == pytest.approx(93.) and prev['return_s'] == pytest.approx(1.0) and prev['return_index'] == 2
    assert prev['folder'] == '01-sim_L05_C3-a-top'
    assert [e['kind'] for e in st['events']] == ['segment']     # the final return is replayed by the new chain's end


def test_resume_needs_a_finished_chain(tmp_path):
    run, _ = _fake_run(tmp_path)
    rep = json.loads((run / 'simulation-report.json').read_text())
    rep['chain']['complete'] = False
    (run / 'simulation-report.json').write_text(json.dumps(rep))
    with pytest.raises(SystemExit):
        sim.resume_state(run)


def test_link_attempts_links_only_attempt_folders(tmp_path):
    run, _ = _fake_run(tmp_path)
    out = tmp_path / 'pass2'; out.mkdir()
    assert sim.link_attempts(run, out) == 3
    assert (out / '01-sim_L05_C3-a-top').is_symlink() and (out / '01-sim_L05_C3-a-top' / 'plan.json').is_file()
    assert not (out / 'progress-only').exists()
    assert not Path((out / '00-sim_L06_C3-a-top').readlink()).is_absolute()


def test_cli_checks():
    p = sim.build_parser()
    a = p.parse_args(['--output', 'x', '--gate-steps-deg', '65,90', '--resume-chain', 'r'])
    assert a.gate_steps_deg == '65,90' and a.resume_chain == 'r' and not a.decisions_20261212
