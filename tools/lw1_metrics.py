"""The metrics of a run of the arm "Boxels + LW1's planning model" (Plan A,
--lw1), beside tools/episode_metrics.py's (which calls metrics() only when the
ledger holds Plan A rows, so a run of arm R gets no key from here).

Build brief step 4, binding: the column is "deduction steps in plans", never
"deductions".  How many such steps a plan holds depends on the search (step 0:
six of 128 plans held one the plan did not need), so the number says nothing
about how often LW1's rule was needed.  Beside it: the closure's counts per
plan call (the ledger's 'lw1_init' rows, planning/lw1_init.py) and, from the
logged plans, how many picks rest on a "known at" that a deduction step of the
same plan wrote.  look_none is counted as a look; its outcomes are listed.
The ledger records no plan cost; the plans' lengths without the deduction
steps are given instead.
"""
from collections import Counter, OrderedDict

DEDUCE = ('deduce_at_by_elimination', 'deduce_not_elsewhere')


def metrics(rows, steps):
    """rows: the ledger's rows; steps: {(plan, step): 'step' row}."""
    m = OrderedDict()
    plans = [r for r in rows if r.get('kind') == 'plan']
    in_plans = Counter()
    picks_on_deduced = 0
    lengths = []
    for r in plans:
        acts = [a for a in (r.get('actions') or []) if a]
        names = [str(a[0]) for a in acts]
        for n in names:
            if n in DEDUCE:
                in_plans[n] += 1
        lengths.append(sum(1 for n in names if n not in DEDUCE))
        deduced = set()
        for a in acts:
            if a[0] == 'deduce_at_by_elimination' and len(a) >= 3:
                deduced.add((str(a[1]), str(a[2])))
            elif a[0] == 'pick' and len(a) >= 3 and (str(a[1]), str(a[2])) in deduced:
                picks_on_deduced += 1
    m['deduction steps in plans'] = sum(in_plans.values())
    m['deduction steps in plans, by name'] = dict(in_plans) or None
    m['deduction steps dispatched'] = sum(1 for r in rows if r.get('kind') == 'lw1_deduction')
    m['picks resting on a deduction step'] = picks_on_deduced
    m['plan lengths without deduction steps'] = lengths or None
    m['looks'] = sum(1 for s in steps.values() if s.get('action') in ('look', 'look_none'))
    m['look_nones'] = sum(1 for s in steps.values() if s.get('action') == 'look_none')
    reasons = Counter(r.get('reason') for r in rows if r.get('kind') == 'lw1_look_none')
    m['look_none outcomes'] = ', '.join(f"{k} x{v}" for k, v in sorted(reasons.items())) or None
    m['closure per plan call'] = [
        {'plan': r.get('plan_id'), 'call': r.get('call'), 'facts_in': r.get('facts_in'),
         'facts_out': r.get('facts_out'),
         'known_at_by_elimination': r.get('closure_known_at_by_elimination'),
         'known_not_by_exclusion': r.get('closure_known_not_by_exclusion'),
         'conflicts': len(r.get('closure_conflicts') or []),
         'resting_on_not_observed': [c for c in (r.get('closure_concluded') or [])
                                     if c.get('not_observed')],
         'known_not_sources': r.get('known_not_sources')}
        for r in rows if r.get('kind') == 'lw1_init'] or None
    return m
