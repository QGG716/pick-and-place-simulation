"""The carried carton may touch its neighbouring cartons during the detach (user decision 2026-12-10).

Offline replays of the field frames of 2026-12-09 (docs/evidence/20261209_rest_seam): 4 of the 16 cartons still not
planned were refused before any search because the conservative envelope of the target overlapped or intersected
another measured carton at rest - three times the lower carton behind (its visible top 12-14 mm above the target's
envelope bottom, 13-18 mm into its back corner), once the side-by-side neighbour whose measured face took 30 mm of
the target's (mask leak) - and one more was refused during the detach by a seam piece of the neighbour's returns.

User decision 2026-12-10: "脱垛段允许被抓箱与其临箱接触，这可以解决重叠、相交的问题。现实中的箱子，是不可能出现重叠、相交的".
``payload_neighbour_contact {mode: PAYLOAD_NEIGHBOUR_CONTACT_DETACH_RECORD_ONLY, reach_m, basis}`` (absent = unchanged):

- in the detach stage only (the straight pull off the stack, and the detach part of a detach_transfer segment), the
  carried carton vs every neighbouring carton is an allowed pair (native capability payload_neighbour_record_only_v1);
  robot, tool and cups keep every rule against them; approach, contact, transfer and the returns are unchanged;
- a neighbouring carton is an object that stands for another carton - a measured carton envelope, a clipped
  adjacent-contact piece (a touching neighbour's returns at a contact plane), an unresolved carton volume or a
  neighbour shadow - within ``reach_m`` of the target's envelope at rest (an overlap counts); objects already bound
  to the target as supports or support bodies keep their own rules; observed returns, fixed layout, boundaries and
  every other object keep every rule;
- the at-rest overlap check before the search no longer refuses an overlap with such a neighbour (it is recorded);
- each detach sent path is checked again without the permission, as a record only (``*-payload-neighbour-contact.json``).

reach_m 0.02 m (the measured-neighbour seam gap limit) is the implementer's value.

User decision 2026-12-23 "外拉时允许与邻箱接触，不再设置条件与阈值" (field job cd34177f: the pull ran along the plane toward the
carton beside it and that plane allows 0.4 mm). ``mode: PAYLOAD_NEIGHBOUR_CONTACT_DETACH_NO_LIMIT`` (no ``reach_m``):

- every object that stands for another carton (CATEGORIES) is allowed, whatever its distance;
- the target's own adjacent-contact planes (kind ADJACENT_CONTACT: the plane toward a neighbour, 0.4 mm) are no detach
  rule any more: their pieces join the allowed neighbours and leave ``supports``; the record re-check puts them back;
- unchanged: the detach stage only, the carried carton only; robot, tool and cups keep every rule against them; the
  supports under the target, observed returns, fixed layout and boundaries keep every rule.

User decision 2026-12-23 "与剪叉和横带的重叠，现实中都不存在，全部豁免" (field job aa31c423 round 3: the envelopes of the fourth
layer's cartons reached 12-18 mm into the CAD cross belts). ``lift_layout_basis`` (non-empty text, absent = unchanged):
the site layout parts of the scissor lift and its cross belts (roles LIFT_TOP, LIFT_INTERIOR) join the allowed objects,
whatever their distance: the at-rest check records them, the detach of the carried carton may touch them. Robot, tool and
cups keep every rule against them, so do the later stages; the inclined belt and the fixed frame are not included.
Native capability payload_neighbour_lift_layout_v1.
"""
import numpy as np

MODE = 'PAYLOAD_NEIGHBOUR_CONTACT_DETACH_RECORD_ONLY'
NO_LIMIT = 'PAYLOAD_NEIGHBOUR_CONTACT_DETACH_NO_LIMIT'
MODES = (MODE, NO_LIMIT)
STAGE = 'detach'
CATEGORIES = ('carton', 'adjacent_contact', 'unresolved_carton_volume', 'neighbor_shadow')
LIFT_ROLES = ('LIFT_TOP', 'LIFT_INTERIOR')
DEFAULT_REACH_M = .02
REACH_LIMITS_M = (0., .05)
RECORD_KEY = 'payload_neighbour_record_only'


def policy(site):
    """The setting when on, else None; ValueError when malformed (config.issues reports it first)."""
    value = (site or {}).get('payload_neighbour_contact')
    if value is None or (isinstance(value, dict) and value.get('mode') == 'DISABLED'):
        return None
    problems = issues(value)
    if problems:
        raise ValueError('PAYLOAD_NEIGHBOUR_CONTACT_INVALID: ' + '; '.join(problems))
    lift = {'lift_layout_basis': str(value['lift_layout_basis'])} if 'lift_layout_basis' in value else {}
    if value['mode'] == NO_LIMIT:
        return dict(mode=NO_LIMIT, reach_m=None, basis=str(value['basis']), **lift)
    return dict(mode=MODE, reach_m=float(value.get('reach_m', DEFAULT_REACH_M)), basis=str(value['basis']), **lift)


def issues(value):
    """Configuration problems of ``payload_neighbour_contact`` (empty when valid or absent)."""
    if value is None:
        return []
    if not isinstance(value, dict) or set(value) - {'mode', 'reach_m', 'basis', 'lift_layout_basis'}:
        return ['payload_neighbour_contact: {mode, reach_m, basis, lift_layout_basis}']
    if value.get('mode') == 'DISABLED':
        return []
    out = []
    if value.get('mode') not in MODES:
        out.append(f'payload_neighbour_contact.mode: DISABLED, {MODE} or {NO_LIMIT}')
    if value.get('mode') == NO_LIMIT and 'reach_m' in value:
        out.append(f'payload_neighbour_contact.reach_m does not apply to {NO_LIMIT}')
    if not str(value.get('basis', '')).strip():
        out.append('payload_neighbour_contact.basis required')
    if 'lift_layout_basis' in value and not (isinstance(value['lift_layout_basis'], str) and value['lift_layout_basis'].strip()):
        out.append('payload_neighbour_contact.lift_layout_basis: non-empty text')
    reach = value.get('reach_m', DEFAULT_REACH_M)
    if isinstance(reach, bool) or not isinstance(reach, (int, float)) or not REACH_LIMITS_M[0] <= reach <= REACH_LIMITS_M[1]:
        out.append('payload_neighbour_contact.reach_m 0-0.05 m')
    return out


def _vertices(o):
    from .geometry import corners
    T = np.asarray(o.get('pose', np.eye(4).tolist()), float)
    if 'convex_mesh' in o:
        v = np.asarray(o['convex_mesh']['vertices'], float)
        return v @ T[:3, :3].T + T[:3, 3]
    if 'size' in o:
        return np.asarray(corners(o['pose'], o['size']), float)
    return None


def gap_m(box, o):
    """Distance from the target envelope (its box) to the axis-aligned bounds, in the target frame, of the object's
    vertices: a lower bound of the true distance (0 when they overlap)."""
    v = _vertices(o)
    if v is None:
        return None
    E = np.asarray(box['pose'], float); half = np.asarray(box['size_m'], float) / 2
    local = (v - E[:3, 3]) @ E[:3, :3]
    gap = np.maximum(np.maximum(local.min(0) - half, -half - local.max(0)), 0.)
    return float(np.linalg.norm(gap))


def neighbours(world, box, setting, excluded=()):
    """[(id, category, gap_m)] of the neighbouring cartons of ``box`` (see the module text), in world order."""
    excluded = set(excluded) | {box['id']}
    out = []
    for o in world:
        lift = 'lift_layout_basis' in setting and o.get('category') == 'site_layout_cad' and o.get('role') in LIFT_ROLES
        if o['id'] in excluded or not lift and o.get('category') not in CATEGORIES:
            continue
        g = gap_m(box, o)
        if lift or setting['reach_m'] is None or g is not None and g <= setting['reach_m']:
            out.append((o['id'], o.get('category'), g))
    return out


def without_permission(context):
    """The same request with the unchanged rules (record re-check): no neighbour pairs, no key."""
    r = (context or {}).get(RECORD_KEY)
    if r is None:
        return context
    spec = {k: v for k, v in context['single_carton_contact'].items() if k != RECORD_KEY}
    target = spec['target_id']; named = set(r['object_ids'])
    out = dict(context, single_carton_contact=spec)
    planes = r.get('adjacent_supports') or []  # NO_LIMIT: the contact planes taken out of the supports, back in front
    if planes:
        spec['supports'] = [dict(s) for s in planes] + list(spec['supports'])
    if 'allowed_pairs' in context:  # absent with allowed_pairs_derivation NATIVE_FROM_SPEC (derived natively from spec)
        out['allowed_pairs'] = [p for p in context['allowed_pairs'] if not (p[0] == target and p[1] in named)]
        if planes:
            k = r['pairs_start']
            out['allowed_pairs'][k:k] = [[target, s['id']] for s in planes]
    out.pop(RECORD_KEY, None)
    return out
