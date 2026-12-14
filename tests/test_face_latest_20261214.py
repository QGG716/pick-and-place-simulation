"""2026-12-14 review of the transverse-sync work in the full-face viewer (user "全面梳理'放箱改到横带升降同步 1'的工作，
把最新的进展整理到三维查看器里"): the "latest" group, each carton's history over the rounds, the round that first
unloaded it, the evidence's conclusions checked against the saved records, and the review text. Display only."""
import importlib.util
import json
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


def load_tool(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / f'tools/{name}.py')
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    return module


fl = load_tool('view_face_layers_in_sim')
PASS2 = fl.BASE_20261212 / 'pass2-gates' / 'simulation-report.json'


def spec(cid):
    layer, column = int(cid[5:7]), int(cid[-1])
    return dict(id=cid, layer=layer, column=column, centre=[-.56, -.36 + .2 * column, -.7 + .133 * layer], extent_m=[.113, .175, .133])


def run_of(key, rows, folder):
    return dict(key=key, blocked={}, rows={cid: (row, folder) for cid, row in rows.items()}, stack=[spec(c) for c in rows])


def test_latest_group_first_and_same_records_as_the_second_pass():
    assert list(fl.RUNS)[:2] == [fl.LATEST, 'chain-g60-pass2']
    assert fl.RUNS[fl.LATEST][1:] == fl.RUNS['chain-g60-pass2'][1:]
    keys = [k for k, _, _ in fl.HISTORY]
    assert all(k in fl.RUNS for k in keys) and keys[-1] == 'chain-g60-pass2'
    assert list(fl.ROUND_COLOURS) == [k for k, _, c in fl.HISTORY if c] == list(fl.ROUND_SHORT)


def test_first_unloaded_counts_only_continuous_rounds_oldest_first(tmp_path):
    ok = dict(result='UNLOADED', plan='B', grip='FRONT', attempts=[dict(plan='B', grip='FRONT', success=True)])
    on_top = dict(result='NOT_ATTEMPTED_CARTON_ON_TOP')
    runs = {'full20': run_of('full20', {'sim_L05_C1': on_top}, tmp_path),
            'layers20': run_of('layers20', {'sim_L05_C1': ok}, tmp_path),              # layer probe: not a "first"
            'newfull20': run_of('newfull20', {'sim_L05_C1': dict(result='NOT_UNLOADED', attempts=[])}, tmp_path),
            'chain-g60': run_of('chain-g60', {'sim_L05_C1': ok}, tmp_path),
            'chain-g60-pass2': run_of('chain-g60-pass2', {'sim_L05_C1': ok}, tmp_path)}
    assert fl.first_unloaded(runs, 'sim_L05_C1') == 'chain-g60'
    assert fl.first_unloaded(runs, 'sim_L09_C9') is None
    cont, layer = fl.history_lines(runs, spec('sim_L05_C1'))
    assert [x.split()[0] for x in cont] == ['12-09', '12-10', '12-12', '12-13'] and '上有箱' in cont[0] and '✓纵带' in cont[-1]
    assert layer == ['12-09 ✓纵带 正吸']
    assert fl.progress_counts(runs['chain-g60']) == dict(unloaded=1, transverse=0, longitudinal=1, tried=1, rows=1)


def test_carton_status_is_kept_per_run(tmp_path, monkeypatch):
    run = run_of('x', {'sim_L02_C1': dict(result='NOT_ATTEMPTED_USER_SKIPPED_LOW_LAYER')}, tmp_path)
    calls = []
    real = fl._carton_status
    monkeypatch.setattr(fl, '_carton_status', lambda r, s: calls.append(s['id']) or real(r, s))
    a = fl.carton_status(run, spec('sim_L02_C1')); b = fl.carton_status(run, spec('sim_L02_C1'))
    assert a is b and a[0] == 'SKIPPED' and calls == ['sim_L02_C1']
    other = run_of('y', {'sim_L02_C1': dict(result='NOT_ATTEMPTED_CARTON_ON_TOP')}, tmp_path)
    assert fl.carton_status(other, spec('sim_L02_C1'))[0] == 'ON_TOP'         # a different run is not mixed up


def test_review_lines_align_tables_and_drop_markup():
    md = '# 标题\n\n> 原话\n\n| 层 | 结果 |\n|---|---|\n| L11 | **纵带** |\n| L4 | `规划不出` |\n\n```bash\ncmd\n```\n## 2. 节\n正文 `x`'
    lines = fl.review_lines(md)
    assert lines[0] == ('标题', 'h1') and ('原话', 'quote') in lines and ('2. 节', 'h2') in lines and ('正文 x', None) in lines
    table = [t for t, tag in lines if tag in ('table', 'table_head')]
    assert len(table) == 3 and len({fl._width(t.split(' │ ')[0]) for t in table}) == 1 and '纵带' in table[1] and '**' not in table[1]
    assert ('cmd', None) in lines and not any(t.startswith('```') for t, _ in lines)


@pytest.mark.skipif(not PASS2.is_file(), reason='12-13 second-pass records are not in this tree (outputs/ is not in git)')
def test_latest_notes_agree_with_the_records():
    run = fl.load_run(fl.LATEST)
    stack = {s['id']: s for s in run['stack']}
    assert len({mark for mark, _ in fl.LATEST_REASONS.values()}) == len(fl.LATEST_REASONS)
    assert {r for _, r, _ in fl.LATEST_NOTES.values()} == set(fl.LATEST_REASONS)       # every reason used, none unknown
    for cid, (status, reason, line) in fl.LATEST_NOTES.items():
        got = fl.carton_status(run, stack[cid])
        assert got[0] == status, (cid, got[0])
        assert '§' in line                                                  # every conclusion names its evidence section
        row, folder = run['rows'][cid]
        if reason in ('lift_high', 'lift_low', 'approach_072'):
            # every plan A attempt of these cartons stopped at the lift range (LIFT_OUT_OF_RANGE)
            a = [fl.attempt_short(fl.attempt_folder(folder, cid, x), cid, x) for x in row['attempts'] if x['plan'] == 'A']
            assert a and all(x['line'] == '升降超程' for x in a), (cid, {x['line'] for x in a})
    counts = fl.progress_counts(run)
    assert (counts['unloaded'], counts['transverse'], counts['longitudinal']) == (23, 13, 10)
    review = fl.REVIEW.read_text(encoding='utf-8')
    assert '23' in review and 'L4 C1' in review and '1.497' in review


def test_wrap_note_keeps_text_and_bullet():
    text = '● 结论 ⑤：' + '规划不出，横带同步高度低于升降下限；' * 12 + '卡的是路线。'
    lines = fl.wrap_note(text, limit=60)
    assert len(lines) > 1
    assert all(fl._width(line) <= 60 for line in lines)
    assert all(line.startswith('●') for line in lines)
    assert lines[0] + ''.join(line[2:] for line in lines[1:]) == text
    assert fl.wrap_note('● 短', limit=60) == ['● 短']
