"""Promote existing profiles only. References contain no paths, IK seeds or permits."""
import numpy as np

from .layered import FIELD, LOW_DETACH

KEY = 'measured_detach_priority'
SHORT = 'TOP_GRIP_FRONT_PULL_060MM'
# Conservative matching tolerances for the 422 mm field captures. A miss
# leaves the search untouched. The contact comparison is branch sensitive.
LIMITS = dict(center_m=.025, size_m=.020, top_m=.020, contact_deg=10.)


def validate(setting):
    refs = setting[KEY]
    if (setting['mode'] != FIELD or not isinstance(refs, list) or not refs
            or not setting.get('low_carton_detach')):
        raise ValueError('INVALID_DETACH_PRIORITY')
    for row in refs:
        if (not isinstance(row, dict) or set(row) != {'source','profile','wait_for_landing',*LIMITS}
                or not isinstance(row['source'], str) or not row['source'].strip()
                or row['profile'] not in (SHORT, LOW_DETACH)
                or type(row['wait_for_landing']) is not bool
                or (row['wait_for_landing'] and row['profile'] != LOW_DETACH)):
            raise ValueError('INVALID_DETACH_REFERENCE')
        for key,n in [('center_m',3),('size_m',3),('contact_deg',6),('top_m',1)]:
            values = [row[key]] if n == 1 else row[key]
            if (not isinstance(values,list) or len(values) != n or
                    any(type(v) not in (float,int) or not np.isfinite(v) for v in values) or
                    (key=='size_m' and min(values)<=0)):
                raise ValueError('INVALID_DETACH_REFERENCE_'+key)


def features(box, contact_q):
    measured = box['measured_box']
    return dict(center_m=np.asarray(measured['pose'])[:3,3].tolist(), size_m=list(measured['size_m']),
                top_m=box['layer_measurement']['top_m'], contact_deg=np.degrees(contact_q).tolist())


def promote(refs, profiles, box, contact_q, previous_landing):
    """Stable move-to-front. Both the goals and the allowed set come from this frame."""
    if box.get('grip_face') != 'top':
        return None
    m = box['layer_measurement']
    if m['frame'] != 'base_link' or m['layer'] != 'LOWER' or m.get('bottom_rest_m') is None:
        return None
    current = features(box, contact_q)
    names = [name for name,_ in profiles]
    matches = []
    for ref in refs:
        # A normal pull may be proposed with or without a predecessor. The
        # landing is still checked. Conditional references require a landing.
        if ref['profile'] not in names or (ref['wait_for_landing'] and not previous_landing):
            continue
        distance = {k:float(np.max(np.abs(np.asarray(current[k])-ref[k]))) for k in LIMITS}
        if all(distance[k] <= LIMITS[k] for k in LIMITS):
            matches.append((ref, distance))
    if len(matches) != 1:
        return None
    ref, distance = matches[0]
    index = names.index(ref['profile'])
    profiles.insert(0, profiles.pop(index))
    return dict(source=ref['source'], profile=ref['profile'], previous_rank=index+1,
                wait_for_landing=ref['wait_for_landing'], differences=distance, limits=LIMITS)


def landing_conflict(error, target_id, previous_id):
    """Match the exact pair reported by this attempt, never text from a historical rejection."""
    result = getattr(error, 'native_result', None) or {}
    failure = result.get('path_failure') or result.get('failure') or {}
    pair = failure.get('pair') or []
    return (getattr(error, 'stage', None) == 'detach' and target_id != previous_id
            and len(pair) == 2 and set(pair) == {target_id, previous_id})


def fresh_check(segment, context):
    # Whitelist motion data from this same call. Give the pipeline a new
    # segment identity, context and audit name. No audit outcome is copied.
    return dict(stage='detach', record='detach-zx-cleared', context=context,
                prepared=segment['prepared'], native_result=segment['native_result'],
                planner=dict(segment['planner'], same_candidate_reaudit=True),
                low_carton_detach=segment['low_carton_detach'])
