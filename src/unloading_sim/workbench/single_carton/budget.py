"""Pure deadline classification; no IO, waiting or permit mutation."""
import time


def selected_targets(boxes,selected):
    """Targets a planning task searches, in search order.

    ``selected`` None: every box in its given order; an int: that detection
    index only; a list/tuple: those detection indices in that order (the
    continuous job's recorded target order). Every box of ``boxes`` stays a
    world obstacle whatever is selected; this only chooses which are searched.
    """
    if selected is None:return list(boxes)
    if isinstance(selected,(list,tuple)):
        by_index={b['detection_index']:b for b in boxes}
        if len(set(selected))!=len(selected) or any(i not in by_index for i in selected):raise ValueError('TARGET_ORDER_INVALID')
        return [by_index[i] for i in selected]
    return [b for b in boxes if b['detection_index']==selected]

def snapshot(self,boxes,failures,selected,error,deadline=None):
    """Per-target searched / unsearched candidate counts under the unified deadline.

    A candidate is searched when its attempt ended (a recorded failure,
    including a per-solver budget expiry) or it was accepted. A per-solver
    expiry is inconclusive and never counts as infeasible. Candidates screened but not planned, in
    flight at expiry, or never reached are unsearched and are never counted
    as infeasible. A definite target-level verdict concludes every candidate
    of that target. Overlapping uncertainty envelopes do not establish that
    every underlying geometry hypothesis is infeasible; keep those unsearched.
    """
    from .planner import DEADLINE_REPLY_RESERVE_S
    from .planning_early_stop import OMPL_NOT_STARTED
    targets=[]
    for box in selected_targets(boxes,selected):
        ident=box['id'];counts=self.search_counts.get(ident)
        # A row marked ``unsearched`` (a target cut at its time box or time share) is no verdict on the target.
        level=[f for f in failures if f.get('target')==ident and 'candidate' not in f and not f.get('unsearched')]
        unresolved=any(f['reason'].startswith('GEOMETRY_UNCERTAINTY_') for f in level)
        failed={f['candidate'] for f in failures if f.get('target')==ident and 'candidate' in f}
        exhausted={f['candidate'] for f in failures if f.get('target')==ident and 'candidate' in f
                   and ('NATIVE_SOLVER_BUDGET_EXHAUSTED' in f['reason'] or OMPL_NOT_STARTED in f['reason'])}
        # deadline_ompl_fallback NOT_STARTED_WHEN_SHORT (decision E): a candidate
        # with a fallback that was not started is unsearched, whatever its
        # recorded failure says, unless it was accepted.
        skipped={i for i in (counts or {}).get('considered') or () if f'{ident}-{i}' in getattr(self,'fallback_not_started',{})}
        failed-=skipped;exhausted-=skipped
        if counts is None or counts['considered'] is None:
            # Candidates never generated: a target-level verdict, or not reached.
            status='GEOMETRY_UNRESOLVED' if unresolved else 'TARGET_REJECTED' if level else 'NOT_STARTED' if counts is None else (
                'BUDGET_EXHAUSTED_IN_CANDIDATE_GENERATION' if error is not None else 'CANDIDATE_GENERATION')
            targets.append(dict(target=ident,status=status,candidates=None,considered=None,screened=0,
                searched='ALL_BY_TARGET_VERDICT' if level and not unresolved else 0,
                unsearched=None if level and not unresolved else 'ALL_NOT_GENERATED',
                infeasible_candidates=0,target_reason=level[0]['reason'][:300] if level else None))
            continue
        considered=counts['considered']
        accepted=counts.get('accepted')
        if unresolved:
            status,searched,infeasible='GEOMETRY_UNRESOLVED',len(failed&set(considered)),len((failed-exhausted)&set(considered))
        elif level:
            status,searched,infeasible='TARGET_BLOCKED',len(considered),len(considered)
        else:
            infeasible=len((failed-exhausted)&set(considered));searched=len((failed|({accepted} if accepted is not None else set()))&set(considered))
            status=(('SEARCH_SUCCEEDED_FINALIZATION_BUDGET_EXHAUSTED' if error is not None else 'SEARCH_SUCCEEDED') if accepted is not None else
                    ('SEARCH_INCOMPLETE_OMPL_FALLBACK_NOT_STARTED_NO_PLAN' if skipped-{accepted} else
                     'SEARCH_BUDGET_EXHAUSTED_NO_PLAN' if exhausted else 'SEARCHED_NO_PLAN') if counts['phase']=='DONE' else
                    'BUDGET_EXHAUSTED_IN_'+counts['phase'] if error is not None else counts['phase'])
        targets.append(dict(target=ident,status=status,candidates=counts['candidates'],considered=len(considered),
                            screened=counts['screened'],searched=searched,unsearched=len(considered)-searched,
                            infeasible_candidates=infeasible,accepted_candidate=accepted,
                            solver_budget_exhausted_candidates=len(exhausted&set(considered)),
                            ompl_fallback_not_started_candidates=len((skipped-{accepted})&set(considered)),
                            target_reason=level[0]['reason'][:300] if level else None))
    return dict(status='PLANNING_BUDGET_EXHAUSTED' if error is not None else 'SEARCH_FINISHED_WITHIN_DEADLINE',
                where=getattr(error,'where',None),detail=getattr(error,'detail',None),
                deadline_monotonic_s=self.deadline if deadline is None else deadline,classified_monotonic_s=time.monotonic(),
                reply_reserve_s=DEADLINE_REPLY_RESERVE_S,targets=targets,
                rule='UNSEARCHED_CANDIDATES_ARE_NOT_INFEASIBLE; BUDGET_EXHAUSTION_IS_NOT_IPC_FAILURE_OR_INFEASIBILITY')
