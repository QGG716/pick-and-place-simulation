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
* ``rejected_detach_audits {mode: SKIP_QUEUED_CHUNKS, basis}`` (task 4.1/4.3): once a detach profile is
  rejected by its own pipelined audit, its audit chunks not yet started are skipped (running ones drain);
  the rejection itself is unchanged, the profile report marks that audit INCOMPLETE.
"""

TOP_PLACEMENT_RECOVERY = 'FRONT_PULL_THEN_RESUME'
FRONT_PULL_PREFIX = 'TOP_GRIP_FRONT_PULL'

MODES = {
    'top_placement_recovery': (TOP_PLACEMENT_RECOVERY, {'max_extra_placements'}),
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
    return value


def enabled(site, name):
    return setting(site, name) is not None


def extra_placements(site):
    value = setting(site, 'top_placement_recovery')
    return 0 if value is None else int(value.get('max_extra_placements', 1))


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
