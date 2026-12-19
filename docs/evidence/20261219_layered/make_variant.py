"""Derive an OFFLINE ONLY variant from the read-only slow-tree config, without exporting its local files."""
from pathlib import Path
from copy import deepcopy
from replay import CONFIG, read, save


def variant(c):
    out = deepcopy(c)
    old = out.pop('grip_face_policy')
    contact = out['contact_search']
    contact.update(max_candidates=3, basis='Offline layered policy. Upper front 3, lower top 2 plus front 1.')
    place = contact['top_contact']['placement']
    for key in ('max_placements','max_placements_basis'):
        place.pop(key,None)
    out['cross_cycle_inheritance'] = None
    for k in ('release_side_cache','top_grip_screening'):
        out.pop(k,None)
    out['layered_pick'] = dict(mode='OFFLINE_LAYERED_PICK',upper_from_m=.330,
        rebound_face_envelope=old['rebound_face_envelope'],
        lift=dict(mode='SIMULATED_BOARD',safe_overall_m=[.200,.650],
                  calibration=dict(mode='TWO_POINT',points=[dict(reading_m=v,overall_height_m=v) for v in (.18,.8)],
                                   basis='SIMULATION_ONLY_IDENTITY_SCALE_NOT_FIELD_CALIBRATION')),
        basis='User 2026-12-19. Offline comparison only. Simulated safety limits and simulated two-point scale.')
    return out


if __name__=='__main__':
    save(Path('outputs/workbench/layered.json'),variant(read(CONFIG)))
