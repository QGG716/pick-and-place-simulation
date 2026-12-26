"""adaptive_near_pairs (2026-12-26): the adaptive audit measures again only the pairs that need it. Default off.

``adaptive_near_pairs: {within_m, basis}``

The adaptive audit (sent_path_audit ADAPTIVE / ADAPTIVE_CONTACT) proves a sample clear from the last
completely checked sample, or checks every pair again. Where the carton travels along a neighbour, one or
two pairs fail that proof at almost every sample: in field job f5c2731f one chunk repeated the check of
all 780 000 pairs 2007 times (10.5 s) for them.

With this option every pair within ``within_m`` of its limit is proven by itself, from its own last exact
distance; a pair whose proof fails is measured again at that sample with the same query, limit and body
poses as the complete check. A finding, an unknown value or an error runs the complete check, which
decides and reports as before. Samples, limits, exemptions and the other rules are unchanged.
"""
KEY = 'adaptive_near_pairs'
CAPABILITY = 'adaptive_near_pairs_v1'
WITHIN_M = (.002, .05)    # the native complete check's own band is 1 mm; its constraints are capped at 50 mm


def fields(config):
    """The request field of a configuration ({} when absent: requests as before)."""
    value = (config or {}).get(KEY)
    if value is None:
        return {}
    if not isinstance(value, dict) or set(value) != {'within_m', 'basis'} or not str(value['basis']).strip():
        raise ValueError('ADAPTIVE_NEAR_PAIRS_INVALID: {within_m, basis}')
    if type(value['within_m']) is not float or not WITHIN_M[0] <= value['within_m'] <= WITHIN_M[1]:
        raise ValueError(f'ADAPTIVE_NEAR_PAIRS_WITHIN_M_INVALID: {WITHIN_M[0]} to {WITHIN_M[1]}')
    return dict(adaptive_near_pair_m=value['within_m'])


def config_issues(config):
    try:
        on = fields(config)
    except ValueError as error:
        return [f'adaptive_near_pairs：{error}']
    if on and (config.get('planning_module') == 'NATIVE' or config.get('adaptive_constraints') != 'PER_BODY'):
        return ['adaptive_near_pairs：需要 adaptive_constraints=PER_BODY（PYTHON 规划流程）']
    return []
