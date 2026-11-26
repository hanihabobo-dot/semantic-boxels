"""Plan B, step 1: the writer, the reader and the plan check of
planning/ff_seam.py (tracks/lw1boxels/planB/BUILDER_BRIEF.md, section 5).

No simulator and no planner process.  Two kinds of grounded task:

- hand-built stand-ins with the attributes the seam reads (predicate, args,
  negated; name, precondition, add_effects, del_effects; name, condition,
  effect; task.init, task.axioms), so every rule of the writer, every row of
  the reader's table and every rule of the plan check has a case that needs
  no library;
- a real `instantiated` from PDDLStream's own instantiation (the calls of
  plan_streams.py:302-315 short of the search), on arm R's look domain and on
  a small domain with a universal precondition, so the attribute names and
  the constants cases are measured on Fast Downward's own objects.  These
  import pddlstream here, in the test file; planning/ff_seam.py imports none.

The FF texts are FF's own: FF v2.3 (/root/lw1-work/ff/FF-v2.3/ff, sha256
3ecb914f06c908de97add43c14d6585a7a2d4709a3de202bf9d9205fdcf47e83) on eight
tiny hand-written file pairs, 2026-11-25, stdout and stderr together.  Where
a text is written by hand from FF's source instead, the test says so.  Two of
the pairs (PLAN_*, FORMS_*) are in the writer's layout and the writer must
give their bytes, so FF's answers to them are answers to the writer's output.
"""
import itertools
import os
import random
import sys
from collections import namedtuple
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from planning import ff_seam  # noqa: E402


# --- FF's own texts (captured) and the hand-written file pair of the first ---

# FF on the file pair PLAN_DOMAIN / PLAN_PROBLEM below, exit code 0
FF_PLAN = "\n".join([
    '',
    'ff: parsing domain file',
    "domain 'PLANB' defined",
    ' ... done.',
    'ff: parsing problem file',
    "problem 'PLANB-TASK' defined",
    ' ... done.',
    '',
    '',
    'warning: empty con/disjunction in domain definition. simplifying.',
    '',
    '',
    '',
    'Cueing down from goal distance:    2 into depth [1]',
    '                                   1            [1]',
    '                                   0            ',
    '',
    'ff: found legal plan as follows',
    '',
    'step    0: A0',
    '        1: A1',
    '     ',
    '',
    'time spent:    0.00 seconds instantiating 3 easy, 0 hard action templates',
    '               0.00 seconds reachability analysis, yielding 7 facts and 3 actions',
    '               0.00 seconds creating final representation with 7 relevant facts',
    '               0.00 seconds building connectivity graph',
    '               0.00 seconds searching, evaluating 3 states, to a max depth of 1',
    '               0.00 seconds total time',
    '',
    '',
])

# the goal holds in the first state (on an atom an action deletes), exit code 0
FF_ZERO = "\n".join([
    '',
    'ff: parsing domain file',
    "domain 'PLANB' defined",
    ' ... done.',
    'ff: parsing problem file',
    "problem 'PLANB-TASK' defined",
    ' ... done.',
    '',
    '',
    '',
    'ff: found legal plan as follows',
    '',
    'step ',
    '',
    'time spent:    0.00 seconds instantiating 1 easy, 0 hard action templates',
    '               0.00 seconds reachability analysis, yielding 2 facts and 1 actions',
    '               0.00 seconds creating final representation with 2 relevant facts',
    '               0.00 seconds building connectivity graph',
    '               0.00 seconds searching, evaluating 1 states, to a max depth of 0',
    '               0.00 seconds total time',
    '',
    '',
])

# (:goal (and)), exit code 1
FF_GOAL_TRUE = "\n".join([
    '',
    'ff: parsing domain file',
    "domain 'PLANB' defined",
    ' ... done.',
    'ff: parsing problem file',
    "problem 'PLANB-TASK' defined",
    ' ... done.',
    '',
    '',
    'warning: empty con/disjunction in domain definition. simplifying.',
    '',
    '',
    'ff: goal can be simplified to TRUE. The empty plan solves it',
    '',
    '',
])

# a goal atom nothing adds, exit code 1
FF_GOAL_FALSE = "\n".join([
    '',
    'ff: parsing domain file',
    "domain 'PLANB' defined",
    ' ... done.',
    'ff: parsing problem file',
    "problem 'PLANB-TASK' defined",
    ' ... done.',
    '',
    '',
    'ff: goal can be simplified to FALSE. No plan will solve it',
    '',
    '',
])

# relaxed reachable and no plan, exit code 0
FF_UNSOLVABLE = "\n".join([
    '',
    'ff: parsing domain file',
    "domain 'PLANB' defined",
    ' ... done.',
    'ff: parsing problem file',
    "problem 'PLANB-TASK' defined",
    ' ... done.',
    '',
    '',
    '',
    'Cueing down from goal distance:    2 into depth [1]',
    '',
    'Enforced Hill-climbing failed !',
    'switching to Best-first Search now.',
    '',
    'advancing to distance :    2',
    '',
    'best first search space empty! problem proven unsolvable.',
    '',
    '',
    '',
    'time spent:    0.00 seconds instantiating 2 easy, 0 hard action templates',
    '               0.00 seconds reachability analysis, yielding 3 facts and 2 actions',
    '               0.00 seconds creating final representation with 3 relevant facts',
    '               0.00 seconds building connectivity graph',
    '               0.00 seconds searching, evaluating 6 states, to a max depth of 1',
    '               0.00 seconds total time',
    '',
    '',
])

# (:goal (and (or (f1) (f2)))), exit code 0
FF_REACH_GOAL = "\n".join([
    '',
    'ff: parsing domain file',
    "domain 'PLANB' defined",
    ' ... done.',
    'ff: parsing problem file',
    "problem 'PLANB-TASK' defined",
    ' ... done.',
    '',
    '',
    '',
    'Cueing down from goal distance:    2 into depth [1]',
    '                                   1            [1]',
    '                                   0            ',
    '',
    'ff: found legal plan as follows',
    '',
    'step    0: A0',
    '        1: REACH-GOAL',
    '     ',
    '',
    'time spent:    0.00 seconds instantiating 2 easy, 0 hard action templates',
    '               0.00 seconds reachability analysis, yielding 3 facts and 4 actions',
    '               0.00 seconds creating final representation with 4 relevant facts',
    '               0.00 seconds building connectivity graph',
    '               0.00 seconds searching, evaluating 3 states, to a max depth of 1',
    '               0.00 seconds total time',
    '',
    '',
])

# an empty (:init, exit code 1; the last two lines are FF's stderr
FF_SYNTAX = "\n".join([
    '',
    'ff: parsing domain file',
    "domain 'PLANB' defined",
    ' ... done.',
    'ff: parsing problem file',
    "problem.pddl: syntax error in line 4, ')':",
    "'define' expected",
    '',
])

# The file pair FF_PLAN was captured on, written by hand in the writer's
# layout before the writer existed; the writer must give exactly these bytes
# for the stand-in task of plan_task().
PLAN_DOMAIN = "\n".join([
    '(define (domain planb)',
    '  (:requirements :strips :conditional-effects :negative-preconditions)',
    '  (:predicates',
    '    (f0)',
    '    (f1)',
    '    (f2)',
    '    (f3)',
    '    (f4)',
    '  )',
    '  (:action a0',
    '    :parameters ()',
    '    :precondition (and (f0))',
    '    :effect (and',
    '      (not (f0))',
    '      (f1)',
    '    )',
    '  )',
    '  (:action a1',
    '    :parameters ()',
    '    :precondition (and (f1) (not (f2)))',
    '    :effect (and',
    '      (f3)',
    '      (when (and (f1) (not (f4))) (f2))',
    '    )',
    '  )',
    '  (:action a2',
    '    :parameters ()',
    '    :precondition (and)',
    '    :effect (and',
    '      (f4)',
    '    )',
    '  )',
    ')',
    '',
])

PLAN_PROBLEM = "\n".join([
    '(define (problem planb-task)',
    '  (:domain planb)',
    '  (:init',
    '    (f0)',
    '  )',
    '  (:goal (and (f2) (f3)))',
    ')',
    '',
])

# A second pair written by hand in the writer's layout, "forms": the forms a
# written-out derived atom brings that the first pair does not hold (a
# disjunction with a nested conjunction in a precondition, its negation, a
# (when ...) on a negative literal, on a disjunction, and with two effects).
FORMS_DOMAIN = "\n".join([
    '(define (domain planb)',
    '  (:requirements :strips :conditional-effects :negative-preconditions)',
    '  (:predicates',
    '    (f0)',
    '    (f1)',
    '    (f2)',
    '    (f3)',
    '    (f4)',
    '    (f5)',
    '    (f6)',
    '  )',
    '  (:action a0',
    '    :parameters ()',
    '    :precondition (and (f0) (or (f1) (and (f2) (not (f3)))))',
    '    :effect (and',
    '      (f3)',
    '    )',
    '  )',
    '  (:action a1',
    '    :parameters ()',
    '    :precondition (and (not (f1)) (or (not (f2)) (f3)))',
    '    :effect (and',
    '      (when (f0) (and (not (f2)) (f5)))',
    '      (when (not (f1)) (f4))',
    '    )',
    '  )',
    '  (:action a2',
    '    :parameters ()',
    '    :precondition (and (f4))',
    '    :effect (and',
    '      (f1)',
    '      (when (or (f1) (f2)) (f6))',
    '    )',
    '  )',
    ')',
    '',
])

FORMS_PROBLEM = "\n".join([
    '(define (problem planb-task)',
    '  (:domain planb)',
    '  (:init',
    '    (f0)',
    '    (f2)',
    '  )',
    '  (:goal (and (f5) (f6)))',
    ')',
    '',
])

# FF on the file pair FORMS_DOMAIN / FORMS_PROBLEM, exit code 0: FF takes
# every one of those forms, the disjunctions without :adl in the requirements
FF_FORMS = "\n".join([
    '',
    'ff: parsing domain file',
    "domain 'PLANB' defined",
    ' ... done.',
    'ff: parsing problem file',
    "problem 'PLANB-TASK' defined",
    ' ... done.',
    '',
    '',
    '',
    'Cueing down from goal distance:    2 into depth [1]',
    '                                   1            [1]',
    '                                   0            ',
    '',
    'Cueing down from goal distance:    2 into depth [1]',
    '                                   1            [1]',
    '                                   0            ',
    '',
    'ff: found legal plan as follows',
    '',
    'step    0: A0',
    '        1: A1',
    '        2: A2',
    '        3: A2',
    '     ',
    '',
    'time spent:    0.00 seconds instantiating 3 easy, 2 hard action templates',
    '               0.00 seconds reachability analysis, yielding 9 facts and 5 actions',
    '               0.00 seconds creating final representation with 9 relevant facts',
    '               0.00 seconds building connectivity graph',
    '               0.00 seconds searching, evaluating 6 states, to a max depth of 1',
    '               0.00 seconds total time',
    '',
    '',
])


# --- stand-ins: the attributes the seam reads, nothing else -------------------

class Lit(object):
    """The translator's Atom / NegatedAtom (pddl/conditions.py:223-297)."""

    def __init__(self, predicate, args, negated=False):
        self.predicate, self.args, self.negated = predicate, tuple(args), negated

    def __repr__(self):
        return '%s%s%r' % ('not ' if self.negated else '', self.predicate, self.args)


def A(predicate, *args):
    return Lit(predicate, args)


def N(predicate, *args):
    return Lit(predicate, args, negated=True)


class Par(object):
    def __init__(self, name):
        self.name = name


class Lifted(object):
    """The lifted action a ground action keeps (pddl/actions.py:121)."""

    def __init__(self, name, parameters=()):
        self.name = name
        self.parameters = [Par(p) for p in parameters]
        self.num_external_parameters = len(parameters)


class Act(object):
    """The translator's PropositionalAction (pddl/actions.py:103-122)."""

    def __init__(self, pre=(), add=(), dele=(), lifted=None, args=(), cost=1000):
        self.name = None                         # set by task(): '(a<i>)'
        self.precondition = list(pre)
        self.add_effects = [(list(c), e) for c, e in add]
        self.del_effects = [(list(c), e) for c, e in dele]
        self.cost = cost
        self.action = None if lifted is None else Lifted(lifted, ['?x%d' % i for i in range(len(args))])
        self.var_mapping = dict(('?x%d' % i, a) for i, a in enumerate(args))


class Rule(object):
    """The translator's PropositionalAxiom (pddl/axioms.py:46-52)."""

    def __init__(self, body, head):
        self.name = '(%s)' % ' '.join((head.predicate,) + head.args)
        self.condition = list(body)
        self.effect = head


class Derived(object):
    """A lifted axiom of the task: only its name, the derived predicate, is read."""

    def __init__(self, name):
        self.name = name


class Cost(object):
    """The init's cost assignment (pddl.Assign): no predicate, not an atom."""
    fluent, expression = 'total-cost', 0


class Task(object):
    def __init__(self, init, axioms):
        self.init, self.axioms = list(init), list(axioms)


# the library's own field names (pddlstream/algorithms/instantiate_task.py:22-23)
Inst = namedtuple('InstantiatedTask', ['task', 'atoms', 'actions', 'axioms',
                                       'reachable_action_params', 'goal_list'])


def task(actions=(), init=(), goal=(), rules=(), derived=()):
    """A grounded task as the seam gets it: the actions renamed '(a<i>)'
    (plan_streams.py:76), the derived predicates those of the rules' heads
    plus `derived` (a derived predicate may have no ground rule at all)."""
    actions = list(actions)
    for i, action in enumerate(actions):
        action.name = '(a%d)' % i
    names = sorted(set(derived) | set(rule.effect.predicate for rule in rules))
    return Inst(Task(init, [Derived(name) for name in names]), set(), actions,
                list(rules), {}, list(goal))


def plan_task():
    """The task of the hand-written file pair PLAN_DOMAIN / PLAN_PROBLEM."""
    p = [A('p', str(i)) for i in range(5)]
    return task(
        actions=[Act(pre=[p[0]], add=[([], p[1])], dele=[([], p[0])]),
                 Act(pre=[p[1], N('p', '2')], add=[([], p[3]), ([p[1], N('p', '4')], p[2])]),
                 Act(pre=[], add=[([], p[4])])],
        init=[p[0], A('static', 'x'), A('=', 'x', 'x'), Cost()],
        goal=[p[2], p[3]])


def forms_task():
    """The task of the hand-written file pair FORMS_DOMAIN / FORMS_PROBLEM:
    (d) holds through (p 1), or through (p 2) without (p 3); (e) through
    (p 1) or (p 2)."""
    p = [A('p', str(i)) for i in range(7)]
    d, e = A('d'), A('e')
    rules = [Rule([p[1]], d), Rule([p[2], N('p', '3')], d), Rule([p[1]], e), Rule([p[2]], e)]
    return task(
        actions=[Act(pre=[p[0], d], add=[([], p[3])]),
                 Act(pre=[N('d')], add=[([N('p', '1')], p[4]), ([p[0]], p[5])],
                     dele=[([p[0]], p[2])]),
                 Act(pre=[p[4]], add=[([], p[1]), ([e], p[6])])],
        init=[p[0], p[2]], goal=[p[5], p[6]], rules=rules)


def snapshot(inst):
    """Everything of a grounded task the seam could change: the lists (by
    identity and by content) and the objects in them."""
    def lits(literals):
        return (id(literals), [(id(l), repr(l)) for l in literals])

    def effects(pairs):
        return (id(pairs), [(lits(c), id(e), repr(e)) for c, e in pairs])

    return (
        id(inst.task), lits(inst.task.init), id(inst.task.axioms), len(inst.task.axioms),
        id(inst.atoms), sorted(repr(a) for a in inst.atoms),
        id(inst.actions),
        [(id(a), a.name, lits(a.precondition), effects(a.add_effects),
          effects(a.del_effects), a.cost) for a in inst.actions],
        id(inst.axioms),
        [(id(r), r.name, lits(r.condition), id(r.effect), repr(r.effect)) for r in inst.axioms],
        lits(inst.goal_list))


def name_of(written, predicate, *args):
    return written.atom_names[(predicate, tuple(args))]


def action_block(written, index):
    """The lines of '(:action a<index>' in the domain text, or None."""
    text = written.domain_text
    start = text.find('  (:action a%d\n' % index)
    if start < 0:
        return None
    return text[start:text.index('\n  )\n', start)]


def field(block, key):
    return next(line.strip()[len(key):].strip() for line in block.splitlines()
                if line.strip().startswith(key))


# =============================================================================
# the writer
# =============================================================================

def test_the_writer_gives_the_hand_written_file_pair_byte_for_byte():
    written = ff_seam.write_ff_task(plan_task())
    assert written.domain_text == PLAN_DOMAIN
    assert written.problem_text == PLAN_PROBLEM
    assert written.goal_false is False
    assert written.written_actions == [0, 1, 2]
    assert written.atom_names == dict((('p', (str(i),)), 'f%d' % i) for i in range(5))
    assert written.counts['atoms'] == 5 and written.counts['atoms_in_init'] == 1
    assert written.counts['atoms_used_negated'] == 2          # p2 and p4


def test_the_writer_gives_the_second_hand_written_pair_byte_for_byte():
    """So FF's answer to that pair (FF_FORMS) is FF's answer to the writer's
    own bytes: FF v2.3 takes every form a written-out derived atom brings."""
    written = ff_seam.write_ff_task(forms_task())
    assert written.domain_text == FORMS_DOMAIN
    assert written.problem_text == FORMS_PROBLEM
    assert written.counts['disjunctions'] == 3
    assert written.counts['atoms_used_negated'] == 3          # p1, p2, p3


def test_only_names_ffs_lexer_takes_and_no_object_name():
    """FF's NAME is ':?[a-zA-Z][a-zA-Z0-9\\-_]*' (F/lex-ops_pddl.l:91-92);
    PDDLStream's optimistic objects are '#o<i>' and would not pass."""
    inst = task(actions=[Act(pre=[A('at_config', '#o1')], add=[([], A('holding', 'v12'))],
                             dele=[([], A('at_config', '#o1'))])],
                init=[A('at_config', '#o1')], goal=[A('holding', 'v12')])
    written = ff_seam.write_ff_task(inst)
    both = written.domain_text + written.problem_text
    assert '#' not in both and 'v12' not in both and 'holding' not in both
    import re
    tokens = set(re.findall(r'[^\s()]+', both))
    words = {'define', 'domain', 'problem', 'and', 'not', 'when', 'or',
             ':requirements', ':strips', ':conditional-effects', ':negative-preconditions',
             ':predicates', ':action', ':parameters', ':precondition', ':effect',
             ':domain', ':init', ':goal', 'planb', 'planb-task'}
    assert all(re.match(r'^[af][0-9]+$', t) for t in tokens - words), tokens - words


def test_no_cost_reaches_ff():
    """Costs and efforts are dropped as the design declares (4b), not approximated."""
    both = ''.join(ff_seam.write_ff_task(plan_task())[:2])
    for word in ('cost', 'increase', 'metric', 'functions', '1000'):
        assert word not in both


def test_negative_preconditions_is_named_only_where_a_negated_condition_occurs():
    p, q = A('p'), A('q')
    plain = task(actions=[Act(pre=[p], add=[([], q)], dele=[([], p)])], init=[p], goal=[q])
    line = ff_seam.write_ff_task(plain).domain_text.splitlines()[1]
    assert line == '  (:requirements :strips :conditional-effects)'     # LW1's line, L/src/problem.cc:749
    for where in ('pre', 'when', 'goal'):
        inst = task(actions=[Act(pre=[p] + ([N('q')] if where == 'pre' else []),
                                 add=[([N('q')] if where == 'when' else [], q)],
                                 dele=[([], p)])],
                    init=[p], goal=[q, N('p')] if where == 'goal' else [q])
        line = ff_seam.write_ff_task(inst).domain_text.splitlines()[1]
        assert line == '  (:requirements :strips :conditional-effects :negative-preconditions)', where


def test_the_init_holds_the_declared_atoms_of_the_tasks_init_and_nothing_else():
    """task.init also holds static facts, the (= o o) atoms and the cost
    assignment (design 3); none of them is declared, so none is written."""
    written = ff_seam.write_ff_task(plan_task())
    assert written.problem_text.count('\n    (f') == 1
    assert ('static', ('x',)) not in written.atom_names and ('=', ('x', 'x')) not in written.atom_names
    # a declared atom that is false at the start is declared and not in the init
    assert name_of(written, 'p', '1') == 'f1' and '    (f1)\n' not in written.problem_text


def test_a_positive_use_of_a_derived_atom_is_the_disjunction_of_its_rules_a_negative_use_its_negation():
    x, y, z, g, s = A('x'), A('y'), A('z'), A('g'), A('s')
    rules = [Rule([x], A('d')), Rule([y, N('z')], A('d'))]
    inst = task(actions=[Act(pre=[s, A('d')], add=[([], g)], dele=[([], x)]),
                         Act(pre=[s, N('d')], add=[([], g)], dele=[([], y), ([], z)])],
                init=[s, x], goal=[g], rules=rules)
    written = ff_seam.write_ff_task(inst)
    n = lambda name: '(%s)' % name_of(written, name)               # noqa: E731
    assert field(action_block(written, 0), ':precondition') == \
        '(and %s (or %s (and %s (not %s))))' % (n('s'), n('x'), n('y'), n('z'))
    # not (x or (y and not z)) = (not x) and ((not y) or z); the literals of
    # the conjunction in the order of their atoms, s before x
    assert field(action_block(written, 1), ':precondition') == \
        '(and %s (not %s) (or (not %s) %s))' % (n('s'), n('x'), n('y'), n('z'))
    assert ('d', ()) not in written.atom_names
    assert written.counts['disjunctions'] == 2


def test_a_derived_atom_is_written_out_through_lower_derived_atoms():
    """The look domain's shape: look_clear is 'no body stands in the view',
    so a positive use reaches FF as one conjunction of negative literals."""
    at1, at2, g, s = A('at', 'x1', 'b1'), A('at', 'x2', 'b2'), A('g'), A('s')
    rules = [Rule([at1], A('look_blocked', 'q', 'r')), Rule([at2], A('look_blocked', 'q', 'r')),
             Rule([N('look_blocked', 'q', 'r')], A('look_clear', 'q', 'r'))]
    inst = task(actions=[Act(pre=[s, A('look_clear', 'q', 'r')], add=[([], g)],
                             dele=[([], at1), ([], at2)]),
                         Act(pre=[s, N('look_clear', 'q', 'r')], add=[([], g)])],
                init=[s, at1], goal=[g], rules=rules)
    written = ff_seam.write_ff_task(inst)
    a1, a2 = ('(%s)' % name_of(written, 'at', 'x1', 'b1'), '(%s)' % name_of(written, 'at', 'x2', 'b2'))
    s_ = '(%s)' % name_of(written, 's')
    assert field(action_block(written, 0), ':precondition') == '(and (not %s) (not %s) %s)' % (a1, a2, s_)
    assert field(action_block(written, 1), ':precondition') == '(and %s (or %s %s))' % (s_, a1, a2)
    assert not any(p.startswith('look_') for p, _ in written.atom_names)


# --- constants (review 10) --------------------------------------------------

def constants_task(kind, negated_use, goal=('g', 'h')):
    """Three actions; the middle one uses the derived atom (d), which has a
    rule with an empty body ('true'), no rule at all ('false'), or one rule
    over a basic atom ('open').  Only the middle one gives (h)."""
    s, g, h, x = A('s'), A('g'), A('h'), A('x')
    rules = {'true': [Rule([], A('d')), Rule([x], A('d'))], 'false': [],
             'open': [Rule([x], A('d'))]}[kind]
    use = N('d') if negated_use else A('d')
    return task(actions=[Act(pre=[s], add=[([], g)]),
                         Act(pre=[s, use], add=[([], h)]),
                         Act(pre=[s], add=[([], x)], dele=[([], s)])],
                init=[s], goal=[A(name) for name in goal], rules=rules, derived=['d'])


def test_a_literal_that_is_true_in_every_state_is_left_out():
    for kind, negated_use in (('true', False), ('false', True)):
        written = ff_seam.write_ff_task(constants_task(kind, negated_use))
        assert written.written_actions == [0, 1, 2]
        assert field(action_block(written, 1), ':precondition') == '(and (%s))' % name_of(written, 's')
        assert written.counts['actions_false_precondition'] == 0


def test_an_action_whose_precondition_is_false_in_every_state_is_not_written_and_the_numbers_stay():
    for kind, negated_use in (('true', True), ('false', False)):
        written = ff_seam.write_ff_task(constants_task(kind, negated_use, goal=('g',)))
        assert written.written_actions == [0, 2]
        assert action_block(written, 1) is None
        assert action_block(written, 0) is not None and action_block(written, 2) is not None
        assert written.counts['actions_false_precondition'] == 1
        # what only the unwritten action gives is not declared ...
        assert ('h', ()) not in written.atom_names
        # ... and counts as changed by nothing: with (h) in the goal, which
        # the init does not hold, there is no plan, decided without FF
        written = ff_seam.write_ff_task(constants_task(kind, negated_use))
        assert written.goal_false is True and written.domain_text is None
        assert written.written_actions == [0, 2]


def test_an_effect_whose_condition_is_false_in_every_state_is_not_written():
    s, g, h, k = A('s'), A('g'), A('h'), A('k')
    inst = task(actions=[Act(pre=[s], add=[([A('never')], g), ([A('always')], h), ([N('never')], k)],
                             dele=[([N('always')], s)])],
                init=[s], goal=[h, k],
                rules=[Rule([], A('always'))], derived=['never', 'always'])
    written = ff_seam.write_ff_task(inst)
    block = action_block(written, 0)
    # the two effects with a condition that is always true stand without a
    # condition; the two with a condition that never holds are gone
    assert block.splitlines()[4:] == ['      (%s)' % name_of(written, 'h'),
                                      '      (%s)' % name_of(written, 'k'), '    )']
    assert 'when' not in block
    assert ('g', ()) not in written.atom_names
    assert written.counts['effects_false_condition'] == 2


def test_an_action_with_no_effect_left_is_not_written():
    """LW1 writes no action without an effect (L/src/problem.cc:766-767)."""
    s, g = A('s'), A('g')
    inst = task(actions=[Act(pre=[s], add=[([A('never')], g)]),
                         Act(pre=[s], add=[([], g)])],
                init=[s], goal=[g], derived=['never'])
    written = ff_seam.write_ff_task(inst)
    assert written.written_actions == [1]
    assert written.counts['actions_no_effect_left'] == 1


def test_an_add_and_a_delete_of_one_atom_by_one_action_are_both_written_and_counted():
    """The writer adds no rule of its own for the pair; the count shows a run
    whether the case occurs at all (the plan check lets the add win)."""
    p, s, t = A('p'), A('s'), A('t')
    inst = task(actions=[Act(pre=[s], add=[([s], p)], dele=[([t], p), ([], s)])],
                init=[s, t, p], goal=[p])
    written = ff_seam.write_ff_task(inst)
    n = lambda name: '(%s)' % name_of(written, name)               # noqa: E731
    block = action_block(written, 0).splitlines()
    assert '      (when %s %s)' % (n('s'), n('p')) in block
    assert '      (when %s (not %s))' % (n('t'), n('p')) in block
    assert written.counts['add_delete_pairs'] == 1
    assert ff_seam.write_ff_task(plan_task()).counts['add_delete_pairs'] == 0


def test_never_a_helper_atom_or_a_helper_action():
    """Whatever the constants do, the files name only basic atoms of the task
    and actions of the task."""
    import re
    for kind in ('true', 'false', 'open'):
        for negated_use in (False, True):
            inst = constants_task(kind, negated_use, goal=('g',))
            written = ff_seam.write_ff_task(inst)
            assert written.goal_false is False
            assert set(written.atom_names) <= {('s', ()), ('g', ()), ('h', ()), ('x', ())}
            named = set(int(i) for i in re.findall(r'\(:action a(\d+)', written.domain_text))
            assert named == set(written.written_actions) <= set(range(len(inst.actions)))


def test_a_cycle_among_the_rules_stops_with_its_cause():
    s, g = A('s'), A('g')
    for sign in (A, N):
        rules = [Rule([A('d2')], A('d1')), Rule([sign('d1')], A('d2')), Rule([s], A('d1'))]
        inst = task(actions=[Act(pre=[A('d1')], add=[([], g)])], init=[s], goal=[g], rules=rules)
        with pytest.raises(ff_seam.WriterStop) as stop:
            ff_seam.write_ff_task(inst)
        assert '(d1)' in str(stop.value) and '(d2)' in str(stop.value)


def test_an_effect_on_a_derived_atom_stops_with_its_cause():
    s = A('s')
    inst = task(actions=[Act(pre=[s], add=[([], A('d'))])], init=[s], goal=[s],
                rules=[Rule([s], A('d'))])
    with pytest.raises(ff_seam.WriterStop, match='derived atom'):
        ff_seam.write_ff_task(inst)


def test_a_ground_rule_with_a_negated_head_stops_with_its_cause():
    inst = task(actions=[Act(pre=[A('s')], add=[([], A('g'))])], init=[A('s')], goal=[A('g')],
                rules=[Rule([A('s')], N('d'))])
    for call in (lambda: ff_seam.write_ff_task(inst), lambda: ff_seam.check_plan(inst, ['a0'])):
        with pytest.raises(ff_seam.FFSeamError, match='negated head'):
            call()


def test_an_init_without_any_declared_atom_stops_with_its_cause():
    """FF's grammar wants one literal in (:init (F/scan-fct_pddl.y:520-531):
    the captured FF_SYNTAX is FF on an empty one."""
    inst = task(actions=[Act(pre=[N('s')], add=[([], A('g'))])], init=[], goal=[A('g')])
    with pytest.raises(ff_seam.WriterStop, match='init'):
        ff_seam.write_ff_task(inst)


# --- order (review 11) ------------------------------------------------------

def shuffled_task(rng):
    """One task, its lists in an order the generator picks: the rule list,
    every rule body, every precondition, every effect list and condition, the
    goal and the init.  Only the order of the actions is the task's own (it
    numbers them)."""
    def mix(items):
        items = list(items)
        if rng is not None:
            rng.shuffle(items)
        return items

    at = [A('at', 'x%d' % i, 'b%d' % i) for i in range(4)]
    s, g, h, k = A('s'), A('g'), A('h'), A('k')
    blocked, clear, wide = A('blocked', 'q', 'r'), A('clear', 'q', 'r'), A('wide')
    rules = mix([Rule(mix([at[0]]), blocked), Rule(mix([at[1], N('k')]), blocked),
                 Rule(mix([at[2], at[3]]), blocked),
                 Rule(mix([N('blocked', 'q', 'r'), s]), clear),
                 Rule(mix([at[3], k]), wide), Rule(mix([at[0], N('h')]), wide),
                 Rule(mix([clear]), wide)])
    actions = [
        Act(pre=mix([s, clear, N('k')]),
            add=mix([(mix([clear, N('h')]), g), ([], k), (mix([blocked]), h),
                     (mix([N('h'), clear]), at[3])]),
            dele=mix([(mix([wide]), at[0]), ([], at[1]), (mix([k, s]), at[2])])),
        Act(pre=mix([N('wide'), at[2], s]), add=mix([([], h), ([], g)]),
            dele=mix([([], s), ([], at[2])])),
        Act(pre=mix([blocked, wide]), add=mix([([], s)]), dele=mix([([], at[0]), ([], k)])),
    ]
    return task(actions=actions, init=mix([s, at[0], at[2], A('static', 'z'), Cost()]),
                goal=mix([g, h, wide, N('blocked', 'q', 'r')]), rules=rules)


def test_the_same_task_with_its_rule_list_and_every_rule_body_permuted_gives_the_same_two_files():
    reference = ff_seam.write_ff_task(shuffled_task(None))
    assert reference.domain_text and reference.counts['disjunctions'] > 0
    for seed in range(60):
        written = ff_seam.write_ff_task(shuffled_task(random.Random(seed)))
        assert written.domain_text == reference.domain_text, seed
        assert written.problem_text == reference.problem_text, seed
        assert written.atom_names == reference.atom_names


def test_everything_written_stands_in_the_order_of_the_printed_form():
    written = ff_seam.write_ff_task(shuffled_task(random.Random(7)))
    atoms = sorted(written.atom_names, key=lambda atom: int(written.atom_names[atom][1:]))
    assert atoms == sorted(atoms)                    # predicate, then arguments
    import re
    numbers = [int(i) for i in re.findall(r'^    \(f(\d+)\)$', written.domain_text, re.M)]
    assert numbers == list(range(len(atoms)))
    init = [int(i) for i in re.findall(r'^    \(f(\d+)\)$', written.problem_text, re.M)]
    assert init == sorted(init)


# --- the goal ---------------------------------------------------------------

def goal_task(goal, init_extra=()):
    s, g = A('s'), A('g')
    return task(actions=[Act(pre=[s], add=[([], g)], dele=[([], s)])],
                init=[s] + list(init_extra), goal=goal,
                rules=[Rule([s], A('d')), Rule([g], A('d')), Rule([A('fixed')], A('e'))])


def test_a_goal_literal_no_action_changes_is_decided_against_the_init():
    g = A('g')
    # true in the init: left out, and with it its atom
    written = ff_seam.write_ff_task(goal_task([g, A('fixed')], [A('fixed')]))
    assert written.problem_text.splitlines()[-2] == '  (:goal (and (%s)))' % name_of(written, 'g')
    assert ('fixed', ()) not in written.atom_names
    assert written.counts['goal_literals_decided_true'] == 1
    # a negative one that holds: left out as well
    written = ff_seam.write_ff_task(goal_task([g, N('fixed')]))
    assert written.problem_text.splitlines()[-2] == '  (:goal (and (%s)))' % name_of(written, 'g')
    # false in the init: no plan, without calling FF (no files)
    for goal, extra in (([g, A('fixed')], []), ([g, N('fixed')], [A('fixed')])):
        written = ff_seam.write_ff_task(goal_task(goal, extra))
        assert written.goal_false is True
        assert written.domain_text is None and written.problem_text is None


def test_a_goal_every_literal_of_which_is_decided_true_is_the_empty_plan_without_ff():
    """Brief section 8.  The goal holds at the start, so the answer is the
    empty plan and no file is written; it is the answer FF itself gives to
    (:goal (and)) (the captured FF_GOAL_TRUE), without the call."""
    for goal, extra in (([A('fixed')], [A('fixed')]), ([N('fixed')], []),
                        ([A('fixed'), N('other')], [A('fixed')]), ([], [])):
        inst = goal_task(goal, extra)
        written = ff_seam.write_ff_task(inst)
        assert written.goal_true is True and written.goal_false is False
        assert written.domain_text is None and written.problem_text is None
        assert written.counts['goal_literals_decided_true'] == len(goal)
        assert ff_seam.check_plan(inst, []).steps == []        # and the check agrees
    # a goal with something left for FF is neither
    written = ff_seam.write_ff_task(goal_task([A('g'), A('fixed')], [A('fixed')]))
    assert written.goal_true is False and written.goal_false is False
    # a derived goal atom that holds in every state (a rule with an empty body)
    inst = goal_task([A('always')])
    inst.axioms.append(Rule([], A('always')))
    inst.task.axioms.append(Derived('always'))
    assert ff_seam.write_ff_task(inst).goal_true is True
    assert ff_seam.check_plan(inst, []).steps == []


def test_a_goal_that_is_wholly_true_never_meets_the_stop_for_an_empty_init():
    """The corner the addendum closes: nothing declared is in the init (here
    no written action at all), and the goal holds at the start.  Before, the
    writer stopped; the true answer is the empty plan."""
    s = A('s')
    inst = task(actions=[], init=[s], goal=[s])
    written = ff_seam.write_ff_task(inst)
    assert written.goal_true is True and written.counts['atoms_in_init'] == 0
    assert ff_seam.check_plan(inst, []).steps == []
    # with a goal FF would have to search for, the stop stays
    inst = task(actions=[Act(pre=[N('s')], add=[([], A('g'))])], init=[], goal=[A('g')])
    with pytest.raises(ff_seam.WriterStop, match='init'):
        ff_seam.write_ff_task(inst)


def test_the_counts_for_the_record_never_true_atoms_and_ffs_two_parse_time_limits():
    """Brief section 8: the declared atoms that are false in the init and that
    no written effect adds, and the writer's counts beside MAX_PREDICATES
    (one per declared atom plus one per atom used negated) and MAX_OPERATORS."""
    s, g, never, late = A('s'), A('g'), A('never'), A('late')
    inst = task(actions=[Act(pre=[s, never], add=[([], g)]),           # can never apply
                         Act(pre=[s, N('late')], add=[([], g)], dele=[([], s)]),
                         Act(pre=[s], add=[([never], late)])],        # its effect never fires
                init=[s], goal=[g])
    counts = ff_seam.write_ff_task(inst).counts
    assert counts['atoms'] == 4 and counts['atoms_in_init'] == 1
    assert counts['atoms_never_true'] == 1                   # (never); (late) and (g) are added
    assert counts['atoms_used_negated'] == 1                 # (late)
    assert counts['ff_predicates'] == 5 and counts['ff_predicates_limit'] == 10000
    assert counts['ff_operators'] == 3 == counts['actions_written']
    assert counts['ff_operators_limit'] == 20000
    assert (ff_seam.FF_MAX_PREDICATES, ff_seam.FF_MAX_OPERATORS) == (10000, 20000)   # F/ff.h:212, :221
    for make in (plan_task, forms_task):
        assert ff_seam.write_ff_task(make()).counts['atoms_never_true'] == 0
    counts = ff_seam.write_ff_task(forms_task()).counts
    assert (counts['ff_predicates'], counts['ff_operators']) == (7 + 3, 3)
    # the counts are whole also where FF is not called
    counts = ff_seam.write_ff_task(goal_task([A('fixed')], [A('fixed')])).counts
    assert counts['ff_operators'] == 1 and counts['ff_predicates'] == 2


def test_a_derived_goal_atom_is_written_out():
    written = ff_seam.write_ff_task(goal_task([A('d')]))
    assert written.problem_text.splitlines()[-2] == \
        '  (:goal (and (or (%s) (%s))))' % (name_of(written, 'g'), name_of(written, 's'))
    written = ff_seam.write_ff_task(goal_task([N('d')]))
    assert written.problem_text.splitlines()[-2] == \
        '  (:goal (and (not (%s)) (not (%s))))' % (name_of(written, 'g'), name_of(written, 's'))
    # a derived goal atom over an atom nothing changes is still written out
    # (FF simplifies it); one with no rule at all is false: no plan
    written = ff_seam.write_ff_task(goal_task([A('e')]))
    assert written.problem_text.splitlines()[-2] == '  (:goal (and (%s)))' % name_of(written, 'fixed')
    inst = goal_task([A('gone')])
    inst.task.axioms.append(Derived('gone'))
    assert ff_seam.write_ff_task(inst).goal_false is True


# --- the write-out is exact (design 4a), measured on random rule sets --------

def holds(formula, state):
    if formula == ff_seam._TRUE:
        return True
    if formula == ff_seam._FALSE:
        return False
    if formula[0] == 'lit':
        return (formula[1] in state) != formula[2]
    values = [holds(part, state) for part in formula[1]]
    return all(values) if formula[0] == 'and' else any(values)


def test_a_written_out_atom_has_the_value_the_rules_give_it_in_every_state():
    """Two pieces of code that do not share a line: the writer's formulas, and
    the plan check's layer-by-layer evaluation of the original rules.  Rule
    sets without a cycle, with heads that have no rule and rules with an
    empty body among them; every state over the basic atoms."""
    rng = random.Random(20261125)
    basics = [('b', (str(i),)) for i in range(4)]
    for trial in range(300):
        rules = []
        for j in range(5):
            for _ in range(rng.choice((0, 1, 1, 2, 3))):
                body = []
                for _ in range(rng.choice((0, 1, 2, 2, 3))):
                    predicate, args = rng.choice(basics + [('d', (str(i),)) for i in range(j)])
                    body.append(Lit(predicate, args, rng.random() < 0.5))
                rules.append(Rule(body, A('d', str(j))))
        rng.shuffle(rules)
        inst = task(rules=rules, derived=['d'])
        read = ff_seam._Rules(inst)
        out, layers = ff_seam._WriteOut(read), ff_seam._layers(read)
        for size in range(len(basics) + 1):
            for chosen in itertools.combinations(basics, size):
                state = set(chosen)
                true = ff_seam._derived_true(state, read, layers)
                for j in range(5):
                    atom = ('d', (str(j),))
                    assert holds(out.literal(atom, False), state) == (atom in true), (trial, atom)
                    assert holds(out.literal(atom, True), state) == (atom not in true), (trial, atom)


# =============================================================================
# the reader: every row of the design's table (section 5)
# =============================================================================

def test_row_found_legal_plan_the_step_lines_last_field_lower_case():
    answer = ff_seam.read_ff_output(FF_PLAN, 0)
    assert answer.plan == ['a0', 'a1'] and answer.outcome == 'plan'
    assert answer.reach_goal_steps == 0 and answer.ehc_failed is False
    assert answer.info == {
        'instantiating_s': 0.0, 'easy_templates': 3, 'hard_templates': 0,
        'reachability_s': 0.0, 'facts': 7, 'actions': 3,
        'final_representation_s': 0.0, 'relevant_facts': 7, 'connectivity_s': 0.0,
        'searching_s': 0.0, 'evaluated_states': 3, 'max_depth': 1, 'total_s': 0.0}


def test_the_header_and_zero_step_lines_is_the_empty_plan_never_none():
    """The library tests `is None` (plan_streams.py:325).  LW1's reader would
    say NO_SOLUTION here (L/src/classical_planner.cc:165-172)."""
    answer = ff_seam.read_ff_output(FF_ZERO, 0)
    assert answer.plan == [] and answer.plan is not None
    assert answer.outcome == 'plan'


def test_row_reach_goal_is_ffs_marker_and_no_step():
    answer = ff_seam.read_ff_output(FF_REACH_GOAL, 0)
    assert answer.plan == ['a0']
    assert answer.reach_goal_steps == 1


def test_row_goal_can_be_simplified_to_true_is_the_empty_plan():
    """FF exits 1 right after this text (F/inst_pre.c:993-994): the text is
    read before the exit code."""
    answer = ff_seam.read_ff_output(FF_GOAL_TRUE, 1)
    assert answer.plan == [] and answer.outcome == 'goal_true'


def test_row_goal_can_be_simplified_to_false_is_no_plan():
    answer = ff_seam.read_ff_output(FF_GOAL_FALSE, 1)
    assert answer.plan is None and answer.outcome == 'goal_false'


def test_row_best_first_search_space_empty_is_no_plan():
    answer = ff_seam.read_ff_output(FF_UNSOLVABLE, 0)
    assert answer.plan is None and answer.outcome == 'unsolvable'
    assert answer.ehc_failed is True                 # "Enforced Hill-climbing failed !"
    assert answer.info['evaluated_states'] == 6


# FF's size limits, written by hand from the printf of the place named (FF is
# not run into a limit here): each ends FF with exit( 1 ).
SIZE_LIMITS = (
    'too many constants! increase MAX_CONSTANTS (currently 2000)',            # F/inst_pre.c:242
    'too many predicates! increase MAX_PREDICATES (currently 10000)',         # F/inst_pre.c:287
    'too many operators! increase MAX_OPERATORS (currently 20000)',           # F/inst_pre.c:471
    'too many predicates in translation! increase MAX_PREDICATES (currently 10000)',  # :1935
    'too many relevant facts! increase MAX_RELEVANT_FACTS (currently 100000)',  # F/inst_final.c:217
    'increase MAX_RELEVANT_FACTS! (current value: 100000)',                   # F/inst_final.c:662
    'increase MAX_PLAN_LENGTH! currently 2000',                               # F/search.c:634
)


@pytest.mark.parametrize('line', SIZE_LIMITS)
def test_row_a_size_limit_is_a_crash_with_ffs_message_never_no_plan(line):
    text = FF_PLAN.split('warning:')[0] + '\n' + line + '\n\n'
    with pytest.raises(ff_seam.FFCrash) as crash:
        ff_seam.read_ff_output(text, 1)
    assert line in str(crash.value) and 'size limit' in str(crash.value)


def test_row_an_exit_that_is_not_0_without_a_simplified_text_is_a_crash_and_stderr_is_kept():
    with pytest.raises(ff_seam.FFCrash) as crash:
        ff_seam.read_ff_output(FF_SYNTAX, 1)
    # FF writes the parse error to stderr (F/scan-fct_pddl.y:615)
    assert "problem.pddl: syntax error in line 4" in str(crash.value)
    assert "'define' expected" in str(crash.value)
    # also when the text holds a whole plan: a kill (exit code -9) is no answer
    with pytest.raises(ff_seam.FFCrash, match='-9'):
        ff_seam.read_ff_output(FF_PLAN, -9)
    with pytest.raises(ff_seam.FFCrash):
        ff_seam.read_ff_output(FF_UNSOLVABLE, 1)


def test_row_a_search_that_was_ended_gives_no_answer():
    """The table's row "the episode's cap ends the run while FF searches":
    nothing returns then, and the reader is not called.  Should a caller ever
    hand it the text of an ended search (timeout's exit codes 124 and 137, a
    kill's -9, or 0), that is a crash, never "no plan" and never a plan."""
    cut = FF_UNSOLVABLE.split('Enforced')[0]
    assert 'Cueing down' in cut
    for returncode in (124, 137, -9, 0):
        with pytest.raises(ff_seam.FFCrash):
            ff_seam.read_ff_output(cut, returncode)


def test_a_text_with_none_of_the_known_outcomes_is_a_crash():
    for text in ('', FF_PLAN.split('Cueing')[0]):
        with pytest.raises(ff_seam.FFCrash, match='none of the known outcomes'):
            ff_seam.read_ff_output(text, 0)


def test_step_lines_are_taken_only_between_the_header_and_time_spent():
    """LW1's pattern alone ('[0-9]+:') would take the two decoys."""
    text = FF_PLAN.replace('Cueing down', '        7: DECOY-BEFORE\nCueing down') \
        + '        9: DECOY-AFTER\n'
    assert ff_seam.read_ff_output(text, 0).plan == ['a0', 'a1']


def test_a_plan_that_does_not_end_or_a_line_inside_it_that_is_no_step_is_a_crash():
    cut = FF_PLAN.split('time spent')[0]
    with pytest.raises(ff_seam.FFCrash, match='ends inside its plan'):
        ff_seam.read_ff_output(cut, 0)
    for bad in ('        1: A1\n        3: A2', '        1: A1\nsomething else'):
        with pytest.raises(ff_seam.FFCrash, match='no step in order'):
            ff_seam.read_ff_output(FF_PLAN.replace('        1: A1', bad), 0)


def test_every_stop_of_the_seam_is_an_exception_the_bridge_records():
    """tampura_bridge/policy.py:315-319 catches Exception only."""
    for kind in (ff_seam.FFSeamError, ff_seam.WriterStop, ff_seam.FFCrash, ff_seam.PlanRefused):
        assert issubclass(kind, Exception)
        assert not issubclass(kind, (SystemExit, KeyboardInterrupt, GeneratorExit))


# =============================================================================
# the plan check
# =============================================================================

def test_ffs_plan_for_the_hand_written_pair_is_a_plan_of_the_task():
    inst = plan_task()
    check = ff_seam.check_plan(inst, ff_seam.read_ff_output(FF_PLAN, 0).plan)
    assert [name for name, _, _ in check.steps] == ['a0', 'a1']
    assert check.picks == [] and check.deduction_steps == 0


def test_ffs_plan_for_the_second_pair_is_read_and_is_a_plan_of_the_task():
    """Writer, FF, reader and check in a row, on a task with derived atoms:
    the check evaluates the original rules, FF planned over the written-out
    formulas, and the two agree."""
    answer = ff_seam.read_ff_output(FF_FORMS, 0)
    assert answer.plan == ['a0', 'a1', 'a2', 'a2']
    assert answer.info['hard_templates'] == 2 and answer.info['actions'] == 5
    check = ff_seam.check_plan(forms_task(), answer.plan)
    assert [name for name, _, _ in check.steps] == ['a0', 'a1', 'a2', 'a2']
    # one a2 is not enough: its condition (e) is read in the state before it
    with pytest.raises(ff_seam.PlanRefused, match=r'after the 3 steps .*\(p 6\)'):
        ff_seam.check_plan(forms_task(), ['a0', 'a1', 'a2'])
    # a1 before a0: (d) still holds, so (not (d)) does not
    with pytest.raises(ff_seam.PlanRefused, match=r'step 0, a1 .*\(not \(d\)\)'):
        ff_seam.check_plan(forms_task(), ['a1', 'a0', 'a2', 'a2'])


def test_the_zero_step_plan_is_a_plan_exactly_when_the_goal_holds_at_the_start():
    p, q = A('p'), A('q')
    act = [Act(pre=[p], add=[([], q)], dele=[([], p)])]
    assert ff_seam.check_plan(task(actions=act, init=[p], goal=[p]), []).steps == []
    with pytest.raises(ff_seam.PlanRefused, match=r'after the 0 steps .* \(q\)'):
        ff_seam.check_plan(task(actions=act, init=[p], goal=[q]), [])


def test_a_step_whose_precondition_does_not_hold_is_refused_with_the_step():
    with pytest.raises(ff_seam.PlanRefused) as refused:
        ff_seam.check_plan(plan_task(), ['a1', 'a0'])
    assert 'step 0, a1' in str(refused.value) and '(p 1)' in str(refused.value)
    # a negated precondition: a1 a second time, when (p 2) holds
    with pytest.raises(ff_seam.PlanRefused, match=r'step 2, a1 .*\(not \(p 2\)\)'):
        ff_seam.check_plan(plan_task(), ['a0', 'a1', 'a1'])


def test_a_plan_after_which_the_goal_does_not_hold_is_refused():
    with pytest.raises(ff_seam.PlanRefused, match=r'after the 1 steps .*\(p 2\) \(p 3\)'):
        ff_seam.check_plan(plan_task(), ['a0'])
    # a2 first makes (p 4) true, so a1's conditional effect does not fire
    with pytest.raises(ff_seam.PlanRefused, match=r'after the 3 steps .*\(p 2\)'):
        ff_seam.check_plan(plan_task(), ['a2', 'a0', 'a1'])


@pytest.mark.parametrize('name', ['a3', 'a-1', 'b0', 'reach-goal', 'A0', ''])
def test_a_step_that_names_no_action_of_the_task_is_refused(name):
    with pytest.raises(ff_seam.PlanRefused, match='no action of the grounded task'):
        ff_seam.check_plan(plan_task(), ['a0', name])


def test_an_add_wins_over_a_delete_of_the_same_atom_in_one_step():
    """Fast Downward's rule (design 5); the two effects stand under two
    conditions, so the translator's own pruning (pddl/actions.py:118) keeps both."""
    p, s, t = A('p'), A('s'), A('t')
    inst = task(actions=[Act(pre=[s], add=[([s], p)], dele=[([t], p), ([], s)])],
                init=[s, t, p], goal=[p])
    assert len(ff_seam.check_plan(inst, ['a0']).steps) == 1
    inst = task(actions=[Act(pre=[s], add=[([s], p)], dele=[([t], p), ([], s)])],
                init=[s, t], goal=[N('p')])
    with pytest.raises(ff_seam.PlanRefused, match=r'\(not \(p\)\)'):
        ff_seam.check_plan(inst, ['a0'])


def test_every_condition_of_a_step_is_read_in_the_state_before_it():
    p, q, r = A('p'), A('q'), A('r')
    inst = task(actions=[Act(pre=[p], add=[([p], q), ([q], r)], dele=[([], p)])],
                init=[p], goal=[q, N('r'), N('p')])
    assert len(ff_seam.check_plan(inst, ['a0']).steps) == 1


def test_derived_atoms_are_false_unless_a_rule_fires_layer_by_layer():
    """Stricter than the library's own replay, where a negated derived literal
    holds whenever the atom is not in the state (downward.py:521-523)."""
    at, s, g = A('at', 'x', 'b'), A('s'), A('g')
    rules = [Rule([at], A('blocked')), Rule([N('blocked'), s], A('clear')),
             Rule([N('clear')], A('dark'))]
    look = Act(pre=[A('clear')], add=[([], g)])
    away = Act(pre=[at], dele=[([], at)])
    grope = Act(pre=[A('dark')], add=[([], g)])
    inst = task(actions=[look, away, grope], init=[at, s], goal=[g], rules=rules)
    with pytest.raises(ff_seam.PlanRefused, match=r'step 0, a0 .*\(clear\)'):
        ff_seam.check_plan(inst, ['a0'])
    assert len(ff_seam.check_plan(inst, ['a1', 'a0']).steps) == 2
    assert len(ff_seam.check_plan(inst, ['a2']).steps) == 1
    with pytest.raises(ff_seam.PlanRefused, match=r'step 1, a2 .*\(dark\)'):
        ff_seam.check_plan(inst, ['a1', 'a2'])


def test_a_derived_atom_with_no_rule_is_false_and_one_with_an_empty_body_true():
    for kind, negated_use, plan_exists in (('true', False, True), ('true', True, False),
                                           ('false', False, False), ('false', True, True)):
        inst = constants_task(kind, negated_use)
        if plan_exists:
            assert len(ff_seam.check_plan(inst, ['a0', 'a1']).steps) == 2
        else:
            with pytest.raises(ff_seam.PlanRefused, match=r'step 1, a1 .*\(d\)'):
                ff_seam.check_plan(inst, ['a0', 'a1'])


def test_rules_that_read_each_other_positively_get_their_least_fixpoint():
    """Fast Downward takes such a cycle (the writer does not): both atoms are
    false until a rule from outside fires."""
    p, g = A('p'), A('g')
    rules = [Rule([A('d2')], A('d1')), Rule([A('d1')], A('d2')), Rule([p], A('d1'))]
    inst = task(actions=[Act(pre=[A('d2')], add=[([], g)]), Act(pre=[], add=[([], p)])],
                init=[A('s')], goal=[g], rules=rules)
    with pytest.raises(ff_seam.PlanRefused, match=r'\(d2\)'):
        ff_seam.check_plan(inst, ['a0'])
    assert len(ff_seam.check_plan(inst, ['a1', 'a0']).steps) == 2


def test_a_negation_inside_a_cycle_of_rules_is_refused_as_fast_downward_refuses_it():
    rules = [Rule([N('d2')], A('d1')), Rule([A('d1')], A('d2'))]
    inst = task(actions=[Act(pre=[A('d1')], add=[([], A('g'))])], init=[A('s')],
                goal=[A('g')], rules=rules)
    with pytest.raises(ff_seam.FFSeamError, match='not stratifiable'):
        ff_seam.check_plan(inst, ['a0'])


# --- design 9: picks that rest on an elimination -----------------------------

def pick_task():
    """The default form's shape (Plan A 5.3c): look and the elimination both
    give k_at; pick needs it."""
    k, kn_other, held = A('k_at', 'o', 'h'), A('kn_at', 'o', 'b'), A('holding', 'o')
    return task(
        actions=[Act(pre=[N('kn_at', 'o', 'h')], add=[([], k)], lifted='look', args=('o', 'h')),
                 Act(pre=[kn_other, N('kn_at', 'o', 'h')], add=[([], k)],
                     lifted='deduce_at_by_elimination', args=('o', 'h')),
                 Act(pre=[k], add=[([], held), ([], A('kn_at', 'o', 'h'))], dele=[([], k)],
                     lifted='pick', args=('o', 'h')),
                 Act(pre=[k], add=[([], A('kn_at', 'o', 'c'))],
                     lifted='deduce_not_elsewhere', args=('o', 'h'))],
        init=[kn_other], goal=[held])


def test_the_check_reports_per_pick_whether_its_location_held_only_through_an_elimination():
    check = ff_seam.check_plan(pick_task(), ['a0', 'a2'])              # look, pick
    assert check.picks == [{'step': 1, 'action': '(pick o h)', 'location': ['(k_at o h)'],
                            'only_by_elimination': False}]
    assert check.deduction_steps == 0
    check = ff_seam.check_plan(pick_task(), ['a1', 'a3', 'a2'])        # deduce, deduce, pick
    assert check.picks[0]['only_by_elimination'] is True and check.picks[0]['step'] == 2
    assert check.deduction_steps == 2
    assert check.steps[0] == ('a1', '(deduce_at_by_elimination o h)', 'deduce_at_by_elimination')
    # the look gives the same place after the deduction: no longer only the elimination
    check = ff_seam.check_plan(pick_task(), ['a1', 'a0', 'a2'])
    assert check.picks[0]['only_by_elimination'] is False
    # known from the start: no elimination either
    inst = pick_task()
    inst.task.init.append(A('k_at', 'o', 'h'))
    assert ff_seam.check_plan(inst, ['a2']).picks[0]['only_by_elimination'] is False


def test_the_same_report_for_the_variant_where_the_elimination_is_a_derived_atom():
    """Design 4a case 2: obj_known_at has two rule bodies, the second reads
    obj_at_by_elimination."""
    at, kif, held = A('obj_at_boxel', 'o', 'h'), A('obj_at_boxel_kif', 'o', 'h'), A('holding', 'o')
    ruled_out = A('obj_at_boxel_kif', 'o', 'b')
    rules = [Rule([at, kif], A('obj_known_at', 'o', 'h')),
             Rule([A('obj_at_by_elimination', 'o', 'h')], A('obj_known_at', 'o', 'h')),
             Rule([ruled_out, N('obj_at_boxel_kif', 'o', 'h')], A('obj_at_by_elimination', 'o', 'h'))]

    def variant(init):
        return task(actions=[Act(pre=[A('obj_known_at', 'o', 'h')], add=[([], held)],
                                 lifted='pick', args=('o', 'h')),
                             Act(pre=[], add=[([], at), ([], kif)], lifted='look', args=('o', 'h'))],
                    init=init, goal=[held], rules=rules)

    assert ff_seam.check_plan(variant([ruled_out]), ['a0']).picks[0]['only_by_elimination'] is True
    assert ff_seam.check_plan(variant([ruled_out]), ['a1', 'a0']).picks[0]['only_by_elimination'] is False
    assert ff_seam.check_plan(variant([at, kif]), ['a0']).picks[0]['location'] == ['(obj_known_at o h)']


# --- all three only read the task --------------------------------------------

def test_the_task_and_its_lists_are_unchanged_after_a_call():
    for make, plan in ((plan_task, ['a0', 'a1']), (pick_task, ['a1', 'a3', 'a2']),
                       (lambda: shuffled_task(random.Random(3)), None),
                       (lambda: constants_task('true', True), None)):
        inst = make()
        before = snapshot(inst)
        ff_seam.write_ff_task(inst)
        assert snapshot(inst) == before
        if plan is not None:
            ff_seam.check_plan(inst, plan)
            assert snapshot(inst) == before
        with pytest.raises(ff_seam.PlanRefused):
            ff_seam.check_plan(inst, ['a0', 'a0', 'a0', 'a0'])
        assert snapshot(inst) == before


def test_the_module_imports_nothing_of_pddlstream_or_the_translator():
    """Static gate G11(i) (tools/bridge_gates.py:452-469) allows pddlstream
    imports in two files only; this one must need neither, nor Fast
    Downward's translator.  Since step 2 (the FF call and the stand-ins) it
    imports the standard library, and only that."""
    import ast
    tree = ast.parse((ROOT / 'planning' / 'ff_seam.py').read_text(encoding='utf-8'))
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported.update(alias.name.split('.')[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom):
            imported.add((node.module or '').split('.')[0])
    assert not imported & {'pddlstream', 'pddl', 'instantiate', 'translate', 'normalize',
                           'sas_tasks', 'axiom_rules', 'fact_groups', 'simplify', 'timers'}
    assert imported == {'collections', 'contextlib', 'ctypes', 'hashlib', 'io', 'json',
                        'logging', 'math', 'os', 're', 'resource', 'shutil', 'signal',
                        'subprocess', 'tempfile', 'threading', 'time'}


# =============================================================================
# on a real `instantiated`, from PDDLStream's own instantiation
# =============================================================================

PDDLSTREAM = Path(os.environ.get('PDDLSTREAM_PATH', str(ROOT.parent / 'pddlstream_lib')))
needs_library = pytest.mark.skipif(
    not (PDDLSTREAM / 'downward' / 'builds' / 'release' / 'bin' / 'translate').is_dir(),
    reason="pddlstream_lib with Fast Downward's translator is not there")

LOOK_TEXT = (ROOT / 'pddl' / 'domain_pddlstream_look.pddl').read_text(encoding='utf-8')

# The default form's shape in small (Plan A 5.3c; build/step0/domain_f1.pddl):
# a look with the two assumed outcomes, LW1's exhaustive rule with its
# universal over the Places, a pick that needs "known there", and a view that
# a standing body hides.  reach_blind is no action of Plan A: it needs the
# view HIDDEN, so that one ground action has a precondition that is false in
# every state (the place nothing hides).
ELIM_TEXT = """(define (domain elim)
  (:requirements :strips :equality :derived-predicates :conditional-effects)
  (:predicates (Place ?b) (Cand ?h) (Body ?x) (hides ?x ?b)
               (K_at ?b) (Kn_at ?b) (holding) (standing ?x)
               (hidden ?b) (in_view ?b))
  (:derived (hidden ?b) (exists (?x) (and (hides ?x ?b) (standing ?x))))
  (:derived (in_view ?b) (and (Place ?b) (not (hidden ?b))))
  (:action look
    :parameters (?h)
    :precondition (and (Cand ?h) (in_view ?h) (not (Kn_at ?h)))
    :effect (and (K_at ?h)
                 (forall (?r) (when (and (Cand ?r) (in_view ?r) (not (= ?r ?h)) (not (K_at ?r)))
                                    (Kn_at ?r)))))
  (:action look_none
    :parameters (?h)
    :precondition (and (Cand ?h) (in_view ?h) (not (K_at ?h)))
    :effect (forall (?r) (when (and (Cand ?r) (in_view ?r) (not (K_at ?r))) (Kn_at ?r))))
  (:action deduce_at_by_elimination
    :parameters (?h)
    :precondition (and (Cand ?h) (not (holding)) (not (Kn_at ?h))
                       (forall (?b) (imply (and (Cand ?h) (Place ?b) (not (= ?b ?h))) (Kn_at ?b))))
    :effect (K_at ?h))
  (:action take_away
    :parameters (?x)
    :precondition (and (Body ?x) (standing ?x))
    :effect (not (standing ?x)))
  (:action reach_blind
    :parameters (?h)
    :precondition (and (Cand ?h) (not (in_view ?h)))
    :effect (K_at ?h))
  (:action pick
    :parameters (?h)
    :precondition (and (Cand ?h) (K_at ?h) (not (holding)))
    :effect (and (holding) (not (K_at ?h)) (Kn_at ?h)))
)
"""

ELIM_INIT = [('Place', 'p1'), ('Place', 'p2'), ('Place', 'p3'), ('Cand', 'p1'), ('Cand', 'p2'),
             ('Body', 'x'), ('hides', 'x', 'p2'), ('standing', 'x')]


class Real(object):
    """A grounded task as the seam's first stand-in will get it: the lines of
    plan_streams.py:302-315 that our runs take (no optimizers), from a
    problem without streams."""

    def __init__(self, domain_text, init, goal, tmp_path, monkeypatch):
        monkeypatch.chdir(tmp_path)                    # get_problem writes ./temp
        monkeypatch.syspath_prepend(str(PDDLSTREAM))
        from pddlstream.algorithms.algorithm import parse_problem
        from pddlstream.algorithms.downward import get_problem, task_from_domain_problem
        from pddlstream.algorithms.instantiate_task import instantiate_task
        from pddlstream.algorithms.scheduling.plan_streams import rename_instantiated_actions
        from pddlstream.language.constants import PDDLProblem
        from pddlstream.language.object import Object
        from pddlstream.utils import Verbose
        with Verbose(False):
            evaluations, goal_exp, domain, _ = parse_problem(
                PDDLProblem(domain_text, {}, None, {}, list(init), goal))
            problem = get_problem(evaluations, goal_exp, domain)
            self.inst = instantiate_task(task_from_domain_problem(domain, problem))
        assert self.inst is not None
        rename_instantiated_actions(self.inst, True)
        self.pddl = lambda value: Object.from_value(value).pddl
        self.index = dict((ff_seam._printed_name(action), i)
                          for i, action in enumerate(self.inst.actions))

    def atom(self, predicate, *values):
        return (predicate, tuple(self.pddl(v) for v in values))

    def step(self, name, *values):
        """'a<i>' of the ground action the domain names (name values...)."""
        return 'a%d' % self.index['(%s)' % ' '.join([name] + [self.pddl(v) for v in values])]


@needs_library
def test_real_a_rule_with_an_empty_body_and_the_action_it_makes_impossible(tmp_path, monkeypatch):
    """Review 10, measured on the translator's own objects.  Nothing hides p1
    (and p3), so Fast Downward's rule for their in_view has an EMPTY body: the
    atom is true in every state.  The look at p1 loses that literal;
    reach_blind at p1, which needs the view hidden, is not written, and the
    numbers of the other actions stay."""
    real = Real(ELIM_TEXT, ELIM_INIT + [('Kn_at', 'p3')], ('holding',), tmp_path, monkeypatch)
    empty = set(ff_seam._atom(rule.effect) for rule in real.inst.axioms if not rule.condition)
    assert empty == {real.atom('in_view', 'p1'), real.atom('in_view', 'p3')}
    written = ff_seam.write_ff_task(real.inst)
    n = lambda *atom: '(%s)' % written.atom_names[real.atom(*atom)]     # noqa: E731
    blind_p1 = real.index['(reach_blind %s)' % real.pddl('p1')]
    blind_p2 = real.index['(reach_blind %s)' % real.pddl('p2')]
    assert written.written_actions == [i for i in range(len(real.inst.actions)) if i != blind_p1]
    assert written.counts['actions_false_precondition'] == 1
    assert action_block(written, blind_p1) is None
    for index in written.written_actions:
        assert action_block(written, index) is not None
    # where a body can hide the view, "hidden" is that body standing
    assert field(action_block(written, blind_p2), ':precondition') == '(and %s)' % n('standing', 'x')
    look_p1 = action_block(written, real.index['(look %s)' % real.pddl('p1')])
    assert field(look_p1, ':precondition') == '(and (not %s))' % n('kn_at', 'p1')
    assert not any(p.startswith('new-axiom') or p in ('hidden', 'in_view')
                   for p, _ in written.atom_names)
    # the plan check reads the same rules the other way: by evaluation
    with pytest.raises(ff_seam.PlanRefused, match=r'step 0, .*\(not \(in_view '):
        ff_seam.check_plan(real.inst, [real.step('reach_blind', 'p1'), real.step('pick', 'p1')])
    check = ff_seam.check_plan(real.inst, [real.step('reach_blind', 'p2'), real.step('pick', 'p2')])
    assert [p['only_by_elimination'] for p in check.picks] == [False]


@needs_library
def test_real_a_place_without_a_note_leaves_the_elimination_written_and_never_applicable(tmp_path, monkeypatch):
    """Review 10 expects an empty body where a Place's Kn_at "is not among the
    fluent atoms".  Measured here: p3 carries no Kn_at and no ground action
    gives it one, and still (kn_at p3) IS among the fluent atoms, because the
    library's exploration keeps per rule only the conditions that cover its
    variables (downward/.../translate/pddl_to_prolog.py:11, :170-181).  So the
    rule keeps its body, and the elimination is written with (kn_at p3) as a
    positive literal on an atom that is declared, false at the start and
    given by nothing: FF finds that itself, and the plan check refuses it."""
    real = Real(ELIM_TEXT, ELIM_INIT, ('holding',), tmp_path, monkeypatch)
    kn_p3 = real.atom('kn_at', 'p3')
    assert kn_p3 in set(ff_seam._atom(atom) for atom in real.inst.atoms)
    assert not any(ff_seam._atom(effect) == kn_p3
                   for action in real.inst.actions for _, effect in action.add_effects)
    bodies = [rule.condition for rule in real.inst.axioms
              if rule.effect.predicate.startswith('new-axiom@')]
    assert len(bodies) == 4 and all(len(body) == 1 for body in bodies)
    written = ff_seam.write_ff_task(real.inst)
    index = real.index['(deduce_at_by_elimination %s)' % real.pddl('p2')]
    assert index in written.written_actions
    want = sorted([(real.atom('holding'), True), (real.atom('kn_at', 'p1'), False),
                   (real.atom('kn_at', 'p2'), True), (kn_p3, False)])
    assert field(action_block(written, index), ':precondition') == '(and %s)' % ' '.join(
        '(not (%s))' % written.atom_names[a] if neg else '(%s)' % written.atom_names[a]
        for a, neg in want)
    assert '    (%s)\n' % written.atom_names[kn_p3] in written.domain_text        # declared
    assert '    (%s)\n' % written.atom_names[kn_p3] not in written.problem_text   # not in the init
    assert written.counts['atoms_never_true'] == 1          # the record counts it (brief section 8)
    with pytest.raises(ff_seam.PlanRefused, match=r'step 1, .*new-axiom@'):
        ff_seam.check_plan(real.inst, [real.step('look_none', 'p1'),
                                       real.step('deduce_at_by_elimination', 'p2')])


@needs_library
def test_real_the_universal_is_written_as_a_conjunction_of_positive_literals(tmp_path, monkeypatch):
    """Design 4a, the default form: with a note for every other Place the
    precondition reaches FF as 'known not there' for each of them, positive,
    with the two negated literals of the action itself; no disjunction."""
    real = Real(ELIM_TEXT, ELIM_INIT + [('Kn_at', 'p3')], ('holding',), tmp_path, monkeypatch)
    written = ff_seam.write_ff_task(real.inst)
    n = lambda *atom: '(%s)' % written.atom_names[real.atom(*atom)]     # noqa: E731
    index = real.index['(deduce_at_by_elimination %s)' % real.pddl('p2')]
    assert index in written.written_actions
    want = sorted([(real.atom('holding'), True), (real.atom('kn_at', 'p1'), False),
                   (real.atom('kn_at', 'p2'), True), (real.atom('kn_at', 'p3'), False)])
    assert field(action_block(written, index), ':precondition') == '(and %s)' % ' '.join(
        '(not (%s))' % written.atom_names[a] if neg else '(%s)' % written.atom_names[a]
        for a, neg in want)
    assert written.counts['disjunctions'] == 0 and written.counts['atoms_never_true'] == 0
    # the view of p2 is hidden while x stands: the look there needs x gone,
    # written as one negative literal (in_view written out through hidden)
    look_p2 = action_block(written, real.index['(look %s)' % real.pddl('p2')])
    assert '(not %s)' % n('standing', 'x') in field(look_p2, ':precondition')
    # look_none at p1 writes 'not there' for p1 without a condition on the
    # view (in_view p1 is true in every state) and for p2 under 'x is gone'
    none_p1 = action_block(written, real.index['(look_none %s)' % real.pddl('p1')])
    assert '      (when (not %s) %s)' % (n('k_at', 'p1'), n('kn_at', 'p1')) in none_p1.splitlines()
    two = sorted([n('k_at', 'p2'), n('standing', 'x')], key=lambda name: int(name[2:-1]))
    assert '      (when (and (not %s) (not %s)) %s)' % (two[0], two[1], n('kn_at', 'p2')) \
        in none_p1.splitlines()


@needs_library
def test_real_plans_of_the_small_default_form_pass_or_fail_the_check_as_the_rules_say(tmp_path, monkeypatch):
    real = Real(ELIM_TEXT, ELIM_INIT + [('Kn_at', 'p3')], ('holding',), tmp_path, monkeypatch)
    step = real.step
    # LW1's own kind of plan: a look that sees nothing, the elimination, the pick
    check = ff_seam.check_plan(real.inst, [step('look_none', 'p1'),
                                           step('deduce_at_by_elimination', 'p2'),
                                           step('pick', 'p2')])
    assert check.deduction_steps == 1
    assert [p['only_by_elimination'] for p in check.picks] == [True]
    assert check.picks[0]['location'] == ['(k_at %s)' % real.pddl('p2')]
    # the look's own outcome: not an elimination
    check = ff_seam.check_plan(real.inst, [step('look', 'p1'), step('pick', 'p1')])
    assert [p['only_by_elimination'] for p in check.picks] == [False]
    check = ff_seam.check_plan(real.inst, [step('take_away', 'x'), step('look', 'p2'),
                                           step('pick', 'p2')])
    assert [p['only_by_elimination'] for p in check.picks] == [False]
    # the elimination before p1 is ruled out; the look at the hidden p2; a
    # look at p1 after it is known empty
    for plan, cause in (
            ([step('deduce_at_by_elimination', 'p2'), step('pick', 'p2')], 'new-axiom@'),
            ([step('look', 'p2'), step('pick', 'p2')], 'in_view'),
            ([step('look_none', 'p1'), step('look', 'p1')], r'\(not \(kn_at ')):
        with pytest.raises(ff_seam.PlanRefused, match=cause):
            ff_seam.check_plan(real.inst, plan)
    with pytest.raises(ff_seam.PlanRefused, match='the goal does not hold'):
        ff_seam.check_plan(real.inst, [step('look', 'p1')])


LOOK_INIT = [
    ('Boxel', 'home'), ('Boxel', 'cell'), ('Boxel', 'region'), ('Boxel', 'other'),
    ('Obj', 'target'), ('Obj', 'other'),
    ('Config', 'q0'), ('Config', 'qv'), ('at_config', 'q0'), ('handempty',),
    ('config_for_boxel', 'q0', 'home'), ('config_for_boxel', 'qv', 'cell'),
    ('is_free_space', 'cell'),
    ('look_for', 'target', 'region'), ('reveals', 'qv', 'region'),
    # what the motion stream would certify, given as facts: no stream runs here
    ('Trajectory', 't1'), ('motion', 'q0', 'qv', 't1'),
]
LOOK_GOAL = ('and', ('obj_at_boxel', 'target', 'region'),
             ('obj_at_boxel_KIF', 'target', 'region'), ('obj_pose_known', 'target'))


@needs_library
def test_real_arm_rs_look_domain_is_written_without_its_derived_atoms_and_costs(tmp_path, monkeypatch):
    real = Real(LOOK_TEXT, LOOK_INIT, LOOK_GOAL, tmp_path, monkeypatch)
    assert any(action.cost for action in real.inst.actions)          # R's costs are there
    written = ff_seam.write_ff_task(real.inst)
    assert written.goal_false is False and written.written_actions
    assert not any(p in ('look_clear', 'look_blocked') for p, _ in written.atom_names)
    assert 'cost' not in written.domain_text
    # nothing believed hides the view: look_clear is true in every state and
    # the look's precondition is the two fluents of the robot
    look = action_block(written, real.index['(look %s)' % ' '.join(
        real.pddl(v) for v in ('target', 'region', 'cell', 'qv'))])
    assert field(look, ':precondition') == '(and (%s) (%s))' % (
        written.atom_names[real.atom('at_config', 'qv')], written.atom_names[real.atom('handempty')])
    assert 'when' not in look and ':negative-preconditions' not in written.domain_text
    plan = [real.step('move', 'q0', 'qv', 'cell', 't1'),
            real.step('look', 'target', 'region', 'cell', 'qv')]
    assert len(ff_seam.check_plan(real.inst, plan).steps) == 2
    with pytest.raises(ff_seam.PlanRefused, match=r'step 0, .*\(at_config '):
        ff_seam.check_plan(real.inst, list(reversed(plan)))


@needs_library
def test_real_a_body_that_hides_the_view_reaches_ff_as_a_negative_literal(tmp_path, monkeypatch):
    blocked = LOOK_INIT + [('obj_at_boxel', 'other', 'other'),
                           ('blocks_look_at', 'other', 'other', 'qv', 'region')]
    real = Real(LOOK_TEXT, blocked, LOOK_GOAL, tmp_path, monkeypatch)
    written = ff_seam.write_ff_task(real.inst)
    look = action_block(written, real.index['(look %s)' % ' '.join(
        real.pddl(v) for v in ('target', 'region', 'cell', 'qv'))])
    hider = written.atom_names[real.atom('obj_at_boxel', 'other', 'other')]
    assert '(not (%s))' % hider in field(look, ':precondition')
    assert ':negative-preconditions' in written.domain_text
    # nothing can move the body here, so the look is never applicable
    with pytest.raises(ff_seam.PlanRefused, match='look_clear'):
        ff_seam.check_plan(real.inst, [real.step('move', 'q0', 'qv', 'cell', 't1'),
                                       real.step('look', 'target', 'region', 'cell', 'qv')])


@needs_library
def test_real_the_two_files_do_not_depend_on_the_order_the_rules_arrive_in(tmp_path, monkeypatch):
    """The rule list and every rule body permuted, on the translator's own
    rule objects (clones, so the task itself stays as it was)."""
    blocked = LOOK_INIT + [('obj_at_boxel', 'other', 'other'),
                           ('blocks_look_at', 'other', 'other', 'qv', 'region')]
    for text, init, goal in ((LOOK_TEXT, blocked, LOOK_GOAL),
                             (ELIM_TEXT, ELIM_INIT + [('Kn_at', 'p3')], ('holding',))):
        real = Real(text, init, goal, tmp_path, monkeypatch)
        assert real.inst.axioms
        reference = ff_seam.write_ff_task(real.inst)
        for seed in range(20):
            rng = random.Random(seed)
            rules = [rule.clone() for rule in real.inst.axioms]
            for rule in rules:
                rng.shuffle(rule.condition)
            rng.shuffle(rules)
            written = ff_seam.write_ff_task(real.inst._replace(axioms=rules))
            assert written.domain_text == reference.domain_text
            assert written.problem_text == reference.problem_text


@needs_library
def test_real_the_task_and_its_lists_are_unchanged_after_a_call(tmp_path, monkeypatch):
    real = Real(ELIM_TEXT, ELIM_INIT + [('Kn_at', 'p3')], ('holding',), tmp_path, monkeypatch)
    before = snapshot(real.inst)
    first = ff_seam.write_ff_task(real.inst)
    assert snapshot(real.inst) == before
    ff_seam.check_plan(real.inst, [real.step('look', 'p1'), real.step('pick', 'p1')])
    assert snapshot(real.inst) == before
    with pytest.raises(ff_seam.PlanRefused):
        ff_seam.check_plan(real.inst, [real.step('pick', 'p1')])
    assert snapshot(real.inst) == before
    # and a second write gives the same bytes
    again = ff_seam.write_ff_task(real.inst)
    assert (again.domain_text, again.problem_text) == (first.domain_text, first.problem_text)
