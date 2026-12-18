"""Switches of the 2026-12-18 candidate-recovery task (codex_task_20261218_eco65_planning.md); absent = unchanged.

Every switch is ``{mode, basis}`` plus the keys named below; a malformed value raises ValueError
(config.issues reports it). Nothing here changes a threshold, a clearance, an allowed pair or an audit.

* ``top_placement_recovery {mode: FRONT_PULL_THEN_RESUME, max_extra_placements, basis}`` (task 3.2):
  with contact_search.top_contact.placement.max_placements, a top-grip candidate of the kept placements
  first tries only its top-grip front-pull detach profiles. When every candidate of those placements has
  failed them (or failed outright), the next placement in generation order (the next TCP position with a
  CLEAR screen, screened on demand under top_grip_screening) is planned the same way, up to
  ``max_extra_placements`` more placements. Then every deferred candidate resumes its remaining profiles
  (vertical exit, side step, ...) in placement order, from the state it stopped at: nothing is rejected
  that was not tried, nothing tried is tried again. The first complete plan ends the search as before.
  Needs top_grip_screening, pipelined_audits and planning_module PYTHON.
  ``carton_path_failures`` (optional): SKIP_FURTHER_PLACEMENTS (default) or TRY_FURTHER_PLACEMENTS. A top-grip
  front pull moves the TCP along a straight line fixed by the carton (its measured front, its extent along the
  pull, the clearance, the rise), so the carried carton sweeps the same translation from every placement. A
  front-pull profile rejected for the carried carton itself (a payload rule such as
  SINGLE_CARTON_PAYLOAD_SUPPORT_PENETRATION, or a pair of the carried carton with a scene object) is rejected for
  the carton, not for the placement; when every front-pull profile of the target was rejected that way no further
  placement is screened (recorded CARTON_PATH_BLOCKS_EVERY_FRONT_PULL) and the deferred candidates resume at once.
  A pair with a robot or tool solid, an IK / joint-limit failure or a transfer failure depends on the placement and
  keeps the next placement. Implementer's rule (field job d2897573 round 3, 2026-12-18: carton 3's front pulls
  both hit its own resting support).
* ``rejected_detach_audits {mode: SKIP_QUEUED_CHUNKS, basis}`` (task 4.1/4.3): once a detach profile is
  rejected by its own pipelined audit, its audit chunks not yet started are skipped (running ones drain);
  the rejection itself is unchanged, the profile report marks that audit INCOMPLETE.
"""

TOP_PLACEMENT_RECOVERY = 'FRONT_PULL_THEN_RESUME'
FRONT_PULL_PREFIX = 'TOP_GRIP_FRONT_PULL'

CARTON_PATH_SKIP = 'SKIP_FURTHER_PLACEMENTS'
CARTON_PATH_TRY = 'TRY_FURTHER_PLACEMENTS'
# Scene objects of the native world (anything else in a pair, robot links and tool parts included, is placement-bound).
WORLD_PREFIXES = ('site_layout', 'site_boundary', 'rgbd_', 'batch_', 'previous-release', 'workspace')

MODES = {
    'top_placement_recovery': (TOP_PLACEMENT_RECOVERY, {'max_extra_placements', 'carton_path_failures'}),
    'rejected_detach_audits': ('SKIP_QUEUED_CHUNKS', set()),
}


def setting(site, name):
    """The validated switch ``name`` of ``site``, or None when absent."""
    value = (site or {}).get(name)
    if value is None:
        return None
    mode, extra = MODES[name]
    if (not isinstance(value, dict) or value.get('mode') != mode or set(value) - {'mode', 'basis'} - extra
            or not str(value.get('basis', '')).strip()):
        keys = ''.join(f', {k}' for k in sorted(extra))
        raise ValueError(f'{name.upper()}_INVALID: {{mode: {mode}{keys}, basis}}')
    if name == 'top_placement_recovery':
        most = value.get('max_extra_placements', 1)
        if isinstance(most, bool) or not isinstance(most, int) or most < 1:
            raise ValueError('TOP_PLACEMENT_RECOVERY_INVALID: max_extra_placements must be an integer >= 1')
        if value.get('carton_path_failures', CARTON_PATH_SKIP) not in (CARTON_PATH_SKIP, CARTON_PATH_TRY):
            raise ValueError(f'TOP_PLACEMENT_RECOVERY_INVALID: carton_path_failures {CARTON_PATH_SKIP} | {CARTON_PATH_TRY}')
    return value


def enabled(site, name):
    return setting(site, name) is not None


def extra_placements(site):
    value = setting(site, 'top_placement_recovery')
    return 0 if value is None else int(value.get('max_extra_placements', 1))


def skip_on_carton_path(site):
    value = setting(site, 'top_placement_recovery')
    return value is not None and value.get('carton_path_failures', CARTON_PATH_SKIP) == CARTON_PATH_SKIP


def _scene_object(name):
    return str(name).startswith(WORLD_PREFIXES) or '-carton-' in str(name)


def carton_path_failure(reason, carton_id):
    """True when a rejected detach profile's reason text names a failure of the carried carton itself: a payload
    rule (SINGLE_CARTON_PAYLOAD_*) or a pair of the carried carton with a scene object. Anything else (robot or
    tool solid in the pair, IK, limits, transfer, unparsable text) is False."""
    import re
    text = str(reason)
    if not text.startswith('detach:'):
        return False
    m = re.search(r"'reason': '([A-Z0-9_]+)'", text)
    if m and m.group(1).startswith('SINGLE_CARTON_PAYLOAD_'):
        return True
    m = re.search(r"'pair': \[([^\]]*)\]", text)
    if not m:
        return False
    pair = re.findall(r"'([^']*)'", m.group(1))
    other = [x for x in pair if x != carton_id]
    return len(pair) == 2 and len(other) == 1 and _scene_object(other[0])


def carton_blocked_front_pulls(profiles, rejected_lists, carton_id):
    """The front-pull profile names (of ``profiles``) rejected for the carried carton by at least one candidate, and
    whether that is all of them."""
    pulls = [n for n in profiles if preferred_profile(n)]
    blocked = sorted({x.get('profile') for rejected in rejected_lists for x in rejected
                      if preferred_profile(x.get('profile')) and carton_path_failure(x.get('reason'), carton_id)})
    return blocked, bool(pulls) and set(pulls) <= set(blocked)


def preferred_profile(name):
    """A detach profile tried before the next placement (top-grip front pulls)."""
    return str(name).startswith(FRONT_PULL_PREFIX)


def issues(c):
    """config.issues entries of these switches."""
    errors = []
    for name in MODES:
        try:
            setting(c, name)
        except ValueError as e:
            errors.append(f'{name}: {e}')
    try:
        if enabled(c, 'top_placement_recovery'):
            python_flow = c.get('planning_module', 'PYTHON') == 'PYTHON'
            if c.get('top_grip_screening') is None:
                errors.append('top_placement_recovery: NEEDS_TOP_GRIP_SCREENING (the next placement is screened on demand)')
            if not c.get('pipelined_audits') or not python_flow:
                errors.append('top_placement_recovery: NEEDS_PIPELINED_AUDITS_AND_PLANNING_MODULE_PYTHON')
        if enabled(c, 'rejected_detach_audits') and not c.get('pipelined_audits'):
            errors.append('rejected_detach_audits: NEEDS_PIPELINED_AUDITS')
    except ValueError:
        pass
    return errors
