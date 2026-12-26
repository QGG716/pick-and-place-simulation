"""compact_check_context (2026-12-26): native checks read the uploaded scene's own tables. Default off.

``compact_check_context: {basis}``

Every native request built a MoveIt scene of its own (a copy of the 1100-object world with about 33 000 permitted
pairs) and a list of all 780 000 body pairs: 0.15 to 0.2 s before the first state was looked at. With this
option the worker keeps the static solids of an uploaded scene (compact_workspace.h), looks permissions up by
class of pair and queries the trees per body. Pairs, limits, exemptions, collision queries and sample states
are those of the request without the option; a start state that does not pass is judged again by the
unchanged path, whose reply is returned. Equivalence: tools/check_compact_context.py.

The scene of the empty return differs from the uploaded one by the released carton only: it is sent as the
uploaded scene plus that change (``scene_delta``) instead of the whole world.

Applied to validate requests and Pilz plan requests on an uploaded scene; every other request stays as it was.
"""
KEY = 'compact_check_context'
CAPABILITIES = ('compact_check_context_v1', 'compact_scene_delta_v1')
DELTA_MAX = 8            # objects removed or added; a larger change is sent as its own world
FIELDS = dict(check_context='COMPACT')
OTHER_SCOPE = ('allowed_pairs', 'probe_states', 'process_policy')


def enabled(config):
    value = (config or {}).get(KEY)
    if value is None:
        return False
    if not isinstance(value, dict) or set(value) != {'basis'} or not str(value['basis']).strip():
        raise ValueError('COMPACT_CHECK_CONTEXT_INVALID: {basis}')
    return True


def fields(config, request):
    """The request field ({}: request as before). ``request`` is about to be sent with a scene handle."""
    if not enabled(config) or request.get('allowed_pairs_source') != 'NATIVE_FROM_SPEC' or any(k in request for k in OTHER_SCOPE) \
            or not isinstance(request.get('single_carton_contact'), dict) or not isinstance(request.get('clearance_policy'), dict) \
            or request['clearance_policy'].get('schema') != 'eco65_native_single_carton_clearance_v1':
        return {}
    op = request.get('op')
    return dict(FIELDS) if op == 'validate' or (op == 'plan' and request.get('pipeline_id') == 'pilz_industrial_motion_planner') else {}


def scene_delta(uploaded, world):
    """``world`` as a change of the uploaded scene: {remove, add}, or None when it is not a small one.

    The rows both lists share are the same Python objects (the return scene is the task's scene without the target,
    then the released carton); only {uploaded without remove} + add == world, in that order, is accepted.
    """
    kept = {id(o) for o in world}
    remove = [o['id'] for o in uploaded if id(o) not in kept]
    n = len(uploaded)-len(remove)
    if n < 1 or not 0 < len(remove)+len(world)-n <= DELTA_MAX or len(remove) > DELTA_MAX:
        return None
    rows = iter(world)
    if any(next(rows) is not o for o in uploaded if id(o) in kept):
        return None
    return dict(remove=remove, add=world[n:])


def config_issues(config):
    try:
        on = enabled(config)
    except ValueError as error:
        return [f'{KEY}：{error}']
    missing = [] if not on else [text for ok, text in (
        (config.get('planning_module') != 'NATIVE', 'PYTHON 规划流程'), (config.get('scene_handles') is True, 'scene_handles'),
        (config.get('collision_check_mode') == 'TWO_LEVEL', 'collision_check_mode=TWO_LEVEL'),
        (config.get('adaptive_constraints') == 'PER_BODY', 'adaptive_constraints=PER_BODY')) if not ok]
    return [f'{KEY}：需要 '+'、'.join(missing)] if missing else []
