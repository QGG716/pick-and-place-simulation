"""User decision 2026-12-01 "把摆放规则从'只用下两排'改成'让尽量多的吸盘完整落在箱面上'".

Standing 12-cup array (4 rows along base Z, 3 columns along base Y), CAD seal
rings of the desktop tool, 3 mm edge band unchanged. Literal face sizes:
171 x 130 mm (the field measurement of the 177 x 134 x 113 mm carton stood up),
104 x 129 mm (an earlier field face) and 200 x 160 mm (larger than the array)."""
import numpy as np
import pytest

from test_single_carton_candidate_strategy import BASIS, front_box, single, tool
from unloading_sim.workbench.single_carton import optimization_defaults
from unloading_sim.workbench.single_carton.geometry import contact_candidates, contact_search_settings, transform


def candidate(height_m, width_m, placement, shift='LATERAL_TOWARD_ROBOT_MAX'):
    c, search = single(side='+Z', vertical_placement=placement, vertical_placement_basis=BASIS,
                       in_face_shift=shift, in_face_shift_basis=BASIS)
    search['single_contact']['mode'] = 'FACE_CENTER_LONG_SIDE_ALONG_BASE_Z'
    box = front_box(half=(width_m/2, height_m/2))
    return box, contact_candidates(box, tool(), c['topology'], search)[0]


@pytest.mark.parametrize('height, width, expected', [(.171, .130, 6), (.104, .129, 4), (.200, .160, 12)])
def test_most_cups_seal_count_literal_faces(height, width, expected):
    _, cand = candidate(height, width, 'MOST_CUPS_ON_FACE')
    assert len(cand['active_ids']) == expected
    _, lower = candidate(height, width, 'LOWER_TWO_ROWS_ON_FACE')
    assert len(cand['active_ids']) >= len(lower['active_ids'])


def test_sealing_rows_are_centred_and_the_free_row_is_on_top():
    box, cand = candidate(.171, .130, 'MOST_CUPS_ON_FACE')
    T = np.asarray(cand['tcp_pose'])
    z = {k: transform(T, np.asarray(r)).mean(0)[2] for k, r in cand['target_lip_rings_tcp'].items()}
    sealing = [z[k] for k in cand['active_ids']]
    assert np.mean([min(sealing), max(sealing)]) == pytest.approx(box['faces'][0]['center_m'][2], abs=1e-6)
    unused_rows = set(np.round(list(z.values()), 4)) - set(np.round(sealing, 4))
    assert len(unused_rows) == 1 and min(unused_rows) > max(sealing)            # the one unused row lies above
    info = cand['contact_search']['single_contact']
    assert info['vertical_placement'] == 'MOST_CUPS_ON_FACE'
    assert info['vertical_search']['rule'] == 'MOST_SEALS_ROW_WINDOW_CENTRED_THEN_HIGHER'


def test_code_default_and_validation():
    c = {}
    optimization_defaults.apply(c)
    single_contact = c['contact_search']['single_contact']
    assert single_contact['vertical_placement'] == 'MOST_CUPS_ON_FACE'
    assert '尽量多的吸盘完整' in single_contact['vertical_placement_basis']
    c2, search = single(vertical_placement='MOST_CUPS_ON_FACE')          # basis required
    with pytest.raises(ValueError):
        contact_search_settings(search)
