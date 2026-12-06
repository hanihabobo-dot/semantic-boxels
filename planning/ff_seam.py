"""Plan B: FF v2.3 as the classical planner inside PDDLStream, the seam's own
code (tracks/lw1boxels/planB: DESIGN.md sections 2 to 5, BUILDER_BRIEF.md).

Step 1 of the build, three plain functions over the grounded task PDDLStream
hands to its classical planner (the `instantiated` namedtuple of
pddlstream/algorithms/instantiate_task.py:22-23, after the renaming of
pddlstream/algorithms/scheduling/plan_streams.py:315):

  write_ff_task(instantiated)        the grounded task as a ground PDDL file
                                     pair in LW1's format (design 3, 4a, 4e;
                                     deviation rows B3, B4)
  read_ff_output(text, returncode)   FF's answer, read from its text first
                                     and from its exit code after that
                                     (design 5, table; row B5)
  check_plan(instantiated, steps)    FF's plan applied to the grounded task
                                     (design 5, change 2; row B6)

All three only read `instantiated`: plan_streams.py:367 hands the same object
to recover_axioms_plans.  This module imports nothing from pddlstream and
nothing from Fast Downward's translator (static gate G11(i),
tools/bridge_gates.py:452-469): the task and its parts are read by attribute.

Step 2 of the build adds the FF call and the two stand-ins for the names of
plan_streams.py that go to Fast Downward, sas_from_instantiated (:318) and
solve_from_task (:324), one pair per value of the switch --task-search
(TASK_SEARCH_VALUES; stand_ins_to_bind).  The lines that bind them, and every
line that touches pddlstream, are in planning/pddlstream_planner.py
(_bind_task_search), which hands in the library's two functions and INF.
"""

import contextlib
import hashlib
import io
import json
import logging
import math
import os
import re
import shutil
import signal
import subprocess
import tempfile
import threading
import time
from collections import namedtuple


class FFSeamError(Exception):
    """Every stop of the seam.  An Exception, never SystemExit: the bridge
    records only those as the episode's error (tampura_bridge/policy.py:315-319)."""


class WriterStop(FFSeamError):
    """The grounded task holds something the writer does not write for FF."""


class FFCrash(FFSeamError):
    """FF ended without an answer: a size limit, an exit that is not 0 without
    one of the two "simplified" texts, or a text the reader does not know.
    Never read as "no plan" (design 5, D7)."""


class PlanRefused(FFSeamError):
    """FF's plan is not a plan of the grounded task (design 5, change 2)."""


# ---------------------------------------------------------------------------
# reading the grounded task
# ---------------------------------------------------------------------------

def _atom(literal):
    """A literal's atom as (predicate, arguments).  This printed form is what
    every order of the writer follows (design 3; brief step 1, ORDER)."""
    return (str(literal.predicate), tuple(str(arg) for arg in literal.args))


def _show(atom, negated=False):
    text = '(%s)' % ' '.join((atom[0],) + atom[1])
    return '(not %s)' % text if negated else text


def _printed_name(action):
    """The ground action as the domain names it, '(pick target region g q)'.
    After plan_streams.py:76 the action's own name is '(a<i>)'; the renamed
    copy still holds the lifted action and its arguments."""
    lifted = getattr(action, 'action', None)
    mapping = getattr(action, 'var_mapping', None)
    if lifted is None or mapping is None:
        return str(action.name)
    try:
        external = lifted.parameters[:lifted.num_external_parameters]
        return '(%s)' % ' '.join([str(lifted.name)] + [str(mapping[par.name]) for par in external])
    except (AttributeError, KeyError, TypeError):
        return str(action.name)


def _lifted_name(action):
    """The lifted action's name in lower case ('pick'), or None."""
    lifted = getattr(action, 'action', None)
    name = getattr(lifted, 'name', None)
    return None if name is None else str(name).lower()


def _init_atoms(instantiated):
    """The atoms of the task's init.  The list also holds the cost assignment
    (an object without a predicate), which is not an atom."""
    atoms = set()
    for element in instantiated.task.init:
        if getattr(element, 'predicate', None) is None or getattr(element, 'negated', False):
            continue
        atoms.add(_atom(element))
    return atoms


class _Rules(object):
    """The ground rules of the derived atoms as `instantiated.axioms` holds
    them: for every head the list of its rule bodies.  A derived atom with no
    rule is false in every state, one with an empty body true (design 4a)."""

    def __init__(self, instantiated):
        self.predicates = set(str(axiom.name) for axiom in instantiated.task.axioms)
        self.bodies = {}
        for rule in instantiated.axioms:
            if getattr(rule.effect, 'negated', False):
                raise FFSeamError("a ground rule with a negated head: %s" % rule.name)
            head = _atom(rule.effect)
            self.predicates.add(head[0])
            self.bodies.setdefault(head, []).append(
                [(_atom(literal), bool(literal.negated)) for literal in rule.condition])

    def is_derived(self, atom):
        return atom[0] in self.predicates


# ---------------------------------------------------------------------------
# the writer (design 3, 4a, 4e)
# ---------------------------------------------------------------------------

# The names in FF's two files.  FF upper-cases every name (F/lex-ops_pddl.l:91)
# and takes ':?[a-zA-Z][a-zA-Z0-9\-_]*' (:91-92); no object name reaches FF.
DOMAIN_NAME = 'planb'
PROBLEM_NAME = 'planb-task'

# A formula over basic atoms: a constant, ('lit', atom, negated),
# ('and', parts) or ('or', parts).  Negations stand on atoms only.
_TRUE = ('true',)
_FALSE = ('false',)


def _order(formula):
    """The fixed order of the parts of a conjunction or a disjunction: a
    literal by its atom's printed form (predicate, then arguments), a positive
    one before its negation; literals before conjunctions before disjunctions."""
    if formula[0] == 'lit':
        return (0, formula[1], formula[2])
    return (1 if formula[0] == 'and' else 2, tuple(_order(part) for part in formula[1]))


def _join(kind, parts):
    """The conjunction ('and') or disjunction ('or') of formulas: constants
    folded, a nested join of the same kind taken in, doubles dropped, the
    parts in the fixed order.  An empty conjunction is true, an empty
    disjunction false."""
    unit, zero = (_TRUE, _FALSE) if kind == 'and' else (_FALSE, _TRUE)
    flat = []
    for part in parts:
        if part == zero:
            return zero
        if part == unit:
            continue
        if part[0] == kind:
            flat.extend(part[1])
        else:
            flat.append(part)
    unique = sorted(set(flat), key=_order)
    if not unique:
        return unit
    if len(unique) == 1:
        return unique[0]
    return (kind, tuple(unique))


def _negation(formula):
    if formula == _TRUE:
        return _FALSE
    if formula == _FALSE:
        return _TRUE
    if formula[0] == 'lit':
        return ('lit', formula[1], not formula[2])
    return _join('or' if formula[0] == 'and' else 'and',
                 [_negation(part) for part in formula[1]])


class _WriteOut(object):
    """Every use of a derived atom written out as the formula of its ground
    rules: a positive use is the disjunction of the rules' bodies, a negative
    use its negation, through lower derived atoms (design 4a).  FF has no
    derived predicates (row B4)."""

    def __init__(self, rules):
        self.rules = rules
        self.done = {}      # derived atom -> its formula over basic atoms
        self.open = []      # the derived atoms being written out right now

    def literal(self, atom, negated):
        if not self.rules.is_derived(atom):
            return ('lit', atom, negated)
        formula = self.atom(atom)
        return _negation(formula) if negated else formula

    def atom(self, atom):
        if atom in self.done:
            return self.done[atom]
        if atom in self.open:
            # A cycle among the rules: not unrolled (brief step 1; Plan A has none).
            cycle = self.open[self.open.index(atom):] + [atom]
            raise WriterStop("a cycle among the ground rules, which the writer does not "
                             "unroll: " + ' <- '.join(_show(a) for a in cycle))
        self.open.append(atom)
        formula = _join('or', [_join('and', [self.literal(a, n) for a, n in body])
                               for body in self.rules.bodies.get(atom, [])])
        self.open.pop()
        self.done[atom] = formula
        return formula

    def conjunction(self, literals):
        return _join('and', [self.literal(_atom(literal), bool(literal.negated))
                             for literal in literals])


def _collect(formula, atoms, negated, counts):
    """The atoms a written formula names, those it names negated, and how many
    disjunctions it holds."""
    if formula[0] == 'lit':
        atoms.add(formula[1])
        if formula[2]:
            negated.add(formula[1])
    elif formula[0] in ('and', 'or'):
        if formula[0] == 'or':
            counts['disjunctions'] += 1
        for part in formula[1]:
            _collect(part, atoms, negated, counts)


def _text(formula, names):
    if formula[0] == 'lit':
        name = '(%s)' % names[formula[1]]
        return '(not %s)' % name if formula[2] else name
    return '(%s %s)' % (formula[0], ' '.join(_text(part, names) for part in formula[1]))


def _conjunction_text(formula, names):
    """A precondition or the goal, always as '(and ...)'; a formula that is
    true is the empty '(and)', which FF takes (F/scan-ops_pddl.y:467-477) and
    LW1 writes (L/src/problem.cc:913-915)."""
    if formula == _TRUE:
        parts = ()
    elif formula[0] == 'and':
        parts = formula[1]
    else:
        parts = (formula,)
    return '(and%s)' % ''.join(' ' + _text(part, names) for part in parts)


# FF's two limits that count at parse time, before FF drops anything: one
# predicate per declared atom and at most one more per atom used negated
# (F/ff.h:212; F/inst_pre.c:286-288, :1934-1941), one operator per written
# action (F/ff.h:221; F/inst_pre.c:470-472).  The writer's counts stand beside
# them in the record (brief section 8); FF itself stops at a limit.
FF_MAX_PREDICATES = 10000
FF_MAX_OPERATORS = 20000

# What write_ff_task returns.  domain_text and problem_text are the two files'
# contents.  Both are None when FF is not to be called: goal_false (the goal
# is false whatever the plan, so there is no plan) or goal_true (the goal
# holds in every state, so at the start: the empty plan).  atom_names maps
# every declared atom (predicate, arguments) to its 'f<i>'; written_actions
# holds the indices i of the actions written as 'a<i>'; counts is for the
# run's record.
FFTask = namedtuple('FFTask', ['domain_text', 'problem_text', 'goal_false', 'goal_true',
                               'atom_names', 'written_actions', 'counts'])


def write_ff_task(instantiated):
    """The grounded task as a ground PDDL file pair in LW1's format
    (L/src/problem.cc:749-760, :897-901): one predicate without arguments per
    ground atom, every action without parameters, no costs (design 4b).

    - Action i of `instantiated.actions` is 'a<i>'; the declared atoms are
      'f<i>' in the order of their printed form.
    - Every use of a derived atom is written out (design 4a).  A precondition
      that is false in every state: the action is not written, and the
      numbers of the others stay.  An effect whose condition is false in
      every state is not written.  An action none of whose effects is left
      is not written either (LW1 writes no action without an effect,
      L/src/problem.cc:766-767).  Never a helper atom.
    - Everything has a fixed order by the printed form: the atoms, the
      literals of a conjunction, the disjuncts of a written-out atom, the
      effects.
    - A goal literal that no written effect changes is decided against the
      init: true, it is left out; false, there is no plan (design 3).  When
      nothing of the goal is left, it holds at the start: the answer is the
      empty plan and no file is written (brief section 8; FF's own answer to
      such a goal is "simplified to TRUE").

    Reads `instantiated`, changes nothing."""
    rules = _Rules(instantiated)
    out = _WriteOut(rules)
    init = _init_atoms(instantiated)
    counts = {'actions': len(instantiated.actions), 'rules': len(instantiated.axioms),
              'actions_false_precondition': 0, 'actions_no_effect_left': 0,
              'effects_false_condition': 0, 'disjunctions': 0,
              'goal_literals_decided_true': 0, 'add_delete_pairs': 0}

    actions = []            # (index, precondition, {condition: set of (atom, negated)})
    changed = set()         # the atoms some written effect adds or deletes
    given = set()           # the atoms some written effect adds
    for index, action in enumerate(instantiated.actions):
        precondition = out.conjunction(action.precondition)
        if precondition == _FALSE:
            counts['actions_false_precondition'] += 1
            continue
        groups = {}
        for negated, effects in ((False, action.add_effects), (True, action.del_effects)):
            for condition, effect in effects:
                atom = _atom(effect)
                if rules.is_derived(atom):
                    raise WriterStop("action a%d %s has an effect on the derived atom %s"
                                     % (index, _printed_name(action), _show(atom)))
                when = out.conjunction(condition)
                if when == _FALSE:
                    counts['effects_false_condition'] += 1
                    continue
                groups.setdefault(when, set()).add((atom, negated))
        if not groups:
            counts['actions_no_effect_left'] += 1
            continue
        for literals in groups.values():
            changed.update(atom for atom, _ in literals)
        # For the record only: the atoms this one action both adds and deletes.
        # Both effects are written as they are.  On one fact FF lets the add
        # win as Fast Downward does (F/search.c:1101-1148); for an atom that is
        # also used negated FF keeps a second fact NOT-p (F/inst_pre.c:1941),
        # which such a pair would make true beside p.  check_plan refuses a
        # plan that rests on that.
        added = set(atom for literals in groups.values() for atom, negated in literals
                    if not negated)
        counts['add_delete_pairs'] += len(added & set(
            atom for literals in groups.values() for atom, negated in literals if negated))
        given.update(added)
        actions.append((index, precondition, groups))

    goal_parts = []
    for literal in instantiated.goal_list:
        atom, negated = _atom(literal), bool(literal.negated)
        if rules.is_derived(atom):
            goal_parts.append(out.literal(atom, negated))
        elif atom not in changed:
            holds = (atom in init) != negated
            counts['goal_literals_decided_true'] += int(holds)
            goal_parts.append(_TRUE if holds else _FALSE)
        else:
            goal_parts.append(('lit', atom, negated))
    goal = _join('and', goal_parts)
    written = [index for index, _, _ in actions]
    counts['actions_written'] = len(written)

    declared, used_negated = set(), set()
    _collect(goal, declared, used_negated, counts)
    for _, precondition, groups in actions:
        _collect(precondition, declared, used_negated, counts)
        for when, literals in groups.items():
            _collect(when, declared, used_negated, counts)
            declared.update(atom for atom, _ in literals)
    ordered = sorted(declared)
    names = dict((atom, 'f%d' % i) for i, atom in enumerate(ordered))
    in_init = [atom for atom in ordered if atom in init]
    counts['atoms'] = len(ordered)
    counts['atoms_in_init'] = len(in_init)
    # FF keeps a second predicate NOT-p for every atom used negated
    # (F/inst_pre.c:1941), so its count is atoms plus these (design 8.3).
    counts['atoms_used_negated'] = len(used_negated)
    # Declared atoms that are false at the start and that no written effect
    # adds: never true.  The library's exploration keeps more fluent atoms
    # than can be reached (REDUCE_CONDITIONS, translate/pddl_to_prolog.py:11),
    # so actions on such atoms are written; FF makes them constants itself
    # (F/inst_pre.c:1325-1326, :1499-1517).  They cost only the two limits.
    counts['atoms_never_true'] = len([atom for atom in ordered
                                      if atom not in init and atom not in given])
    counts['ff_predicates'] = len(ordered) + len(used_negated)
    counts['ff_predicates_limit'] = FF_MAX_PREDICATES
    counts['ff_operators'] = len(written)
    counts['ff_operators_limit'] = FF_MAX_OPERATORS
    if goal == _FALSE:
        return FFTask(None, None, True, False, {}, written, counts)
    if goal == _TRUE:
        # Every goal literal is decided true against the init, or is a derived
        # atom that holds in every state: the goal holds at the start.  FF is
        # not called, so the stop below is met only when FF has to search.
        return FFTask(None, None, False, True, {}, written, counts)
    if not in_init:
        # FF's grammar wants one literal in (:init (literal_name_plus,
        # F/scan-fct_pddl.y:520-531); an empty one is a syntax error.
        raise WriterStop("none of the %d declared atoms is in the init: FF does not "
                         "take an empty (:init" % len(ordered))

    lines = ['(define (domain %s)' % DOMAIN_NAME,
             '  (:requirements :strips :conditional-effects%s)'
             % (' :negative-preconditions' if used_negated else ''),
             '  (:predicates']
    lines.extend('    (%s)' % names[atom] for atom in ordered)
    lines.append('  )')
    for index, precondition, groups in actions:
        lines.extend(['  (:action a%d' % index,
                      '    :parameters ()',
                      '    :precondition ' + _conjunction_text(precondition, names),
                      '    :effect (and'])
        # the effects without a condition first, then one (when ...) per condition
        for when in sorted(groups, key=lambda f: (0,) if f == _TRUE else (1, _order(f))):
            effects = [_text(('lit', atom, negated), names)
                       for atom, negated in sorted(groups[when])]
            if when == _TRUE:
                lines.extend('      ' + effect for effect in effects)
            else:
                lines.append('      (when %s %s)' % (
                    _text(when, names),
                    effects[0] if len(effects) == 1 else '(and %s)' % ' '.join(effects)))
        lines.extend(['    )', '  )'])
    lines.append(')')
    domain_text = '\n'.join(lines) + '\n'

    lines = ['(define (problem %s)' % PROBLEM_NAME,
             '  (:domain %s)' % DOMAIN_NAME,
             '  (:init']
    lines.extend('    (%s)' % names[atom] for atom in in_init)
    lines.extend(['  )',
                  '  (:goal %s)' % _conjunction_text(goal, names),
                  ')'])
    problem_text = '\n'.join(lines) + '\n'
    return FFTask(domain_text, problem_text, False, False, names, written, counts)


# ---------------------------------------------------------------------------
# the reader (design 5, table)
# ---------------------------------------------------------------------------

# FF's own texts, with the place that prints each.
PLAN_HEADER = 'ff: found legal plan as follows'                 # F/output.c:763
PLAN_END = 'time spent'                                         # F/main.c:753
GOAL_TRUE = 'goal can be simplified to TRUE'                    # F/inst_pre.c:993, F/inst_final.c:651
GOAL_FALSE = 'goal can be simplified to FALSE'                  # F/inst_pre.c:997, F/inst_final.c:655
UNSOLVABLE = 'best first search space empty! problem proven unsolvable.'   # F/search.c:843
EHC_FAILED = 'Enforced Hill-climbing failed !'                  # F/main.c:704
REACH_GOAL = 'reach-goal'                                       # F/output.c:727-731
_STEP_LINE = re.compile(r'^(?:step)?\s*(\d+):\s+(\S.*)$')
_SIZE_LIMIT = re.compile(r'too many|increase MAX_')
_INFO = (
    (('instantiating_s', 'easy_templates', 'hard_templates'),
     r'([\d.]+) seconds instantiating (\d+) easy, (\d+) hard action templates'),
    (('reachability_s', 'facts', 'actions'),
     r'([\d.]+) seconds reachability analysis, yielding (\d+) facts and (\d+) actions'),
    (('final_representation_s', 'relevant_facts'),
     r'([\d.]+) seconds creating final representation with (\d+) relevant facts'),
    (('connectivity_s',), r'([\d.]+) seconds building connectivity graph'),
    (('searching_s', 'evaluated_states', 'max_depth'),
     r'([\d.]+) seconds searching, evaluating (\d+) states, to a max depth of (\d+)'),
    (('total_s',), r'([\d.]+) seconds total time'),
)

# What read_ff_output returns.  plan: the step names in lower case, [] for the
# empty plan, None for no plan.  outcome: 'plan', 'goal_true', 'goal_false' or
# 'unsolvable'.  reach_goal_steps: how many REACH-GOAL lines were left out.
# info: FF's own times and counts (F/main.c:749-763), {} where FF printed none.
FFAnswer = namedtuple('FFAnswer', ['plan', 'outcome', 'reach_goal_steps',
                                   'ehc_failed', 'info'])


def _tail(text, lines=6):
    kept = [line.rstrip() for line in text.splitlines() if line.strip()]
    return ' | '.join(kept[-lines:]) or '(no text)'


def _ff_info(text):
    info = {}
    for keys, pattern in _INFO:
        found = re.search(pattern, text)
        if found:
            for key, value in zip(keys, found.groups()):
                info[key] = float(value) if key.endswith('_s') else int(value)
    return info


def read_ff_output(text, returncode):
    """FF's answer from its text (stdout and stderr together: FF writes a parse
    error to stderr, F/scan-ops_pddl.y:769) and, after that, its exit code.
    FF exits 0 after a search, with or without a plan (F/main.c:720, :768),
    and 1 right after either "goal can be simplified" text.

    Returns an FFAnswer; raises FFCrash for a size limit, for an exit that is
    not 0 without one of the two "simplified" texts, and for a text that holds
    none of the known outcomes.  Never maps those to "no plan"."""
    ehc_failed = EHC_FAILED in text
    info = _ff_info(text)
    if GOAL_TRUE in text:
        return FFAnswer([], 'goal_true', 0, ehc_failed, info)
    if GOAL_FALSE in text:
        return FFAnswer(None, 'goal_false', 0, ehc_failed, info)
    if returncode != 0:
        limit = [line.strip() for line in text.splitlines() if _SIZE_LIMIT.search(line)]
        raise FFCrash("FF ended with exit code %s%s: %s" % (
            returncode, ', at a size limit' if limit else '',
            limit[0] if limit else _tail(text)))
    if PLAN_HEADER in text:
        # Step lines are taken only between the plan header and "time spent";
        # LW1's pattern alone ('[0-9]+:', L/src/classical_planner.cc:165) would
        # match other lines too.
        body = text.split(PLAN_HEADER, 1)[1]
        if PLAN_END not in body:
            raise FFCrash("FF's text ends inside its plan: " + _tail(text))
        plan, reach_goal = [], 0
        for line in body.split(PLAN_END, 1)[0].splitlines():
            line = line.strip()
            if line in ('', 'step'):
                continue        # 'step' alone: the header of a plan without steps
            step = _STEP_LINE.match(line)
            if not step or int(step.group(1)) != len(plan) + reach_goal:
                raise FFCrash("a line inside FF's plan that is no step in order: %r" % line)
            # the last field in lower case, as LW1 reads it
            # (L/src/classical_planner.cc:175); FF upper-cases every name
            name = line.split()[-1].lower()
            if name == REACH_GOAL:
                # FF's own marker of the goal action it adds for a disjunctive
                # goal (F/inst_final.c:660), no action of the task: left out.
                reach_goal += 1
                continue
            plan.append(name)
        return FFAnswer(plan, 'plan', reach_goal, ehc_failed, info)
    if UNSOLVABLE in text:
        return FFAnswer(None, 'unsolvable', 0, ehc_failed, info)
    raise FFCrash("FF's text holds none of the known outcomes: " + _tail(text))


# ---------------------------------------------------------------------------
# the plan check (design 5, change 2)
# ---------------------------------------------------------------------------

# Design 9, "picks whose location precondition holds only through the
# elimination".  The names are those of Plan A's texts (design 4a; the look
# domain and tracks/lw1boxels/build/step0/domain_f1.pddl, domain_f2.pddl), in
# lower case as Fast Downward's parser gives them.
PICK_ACTIONS = ('pick',)
LOCATION_PREDICATES = ('k_at', 'obj_at_boxel', 'obj_at_boxel_kif', 'obj_known_at')
ELIMINATION_ACTIONS = ('deduce_at_by_elimination',)
ELIMINATION_PREDICATES = ('obj_at_by_elimination',)
DEDUCTION_ACTIONS = ('deduce_at_by_elimination', 'deduce_not_elsewhere')

# What check_plan returns.  steps: (name 'a<i>', the action as the domain
# names it, the lifted action's name) per step.  picks: per pick step a dict
# with 'step', 'action', 'location' (its location atoms) and
# 'only_by_elimination'.  deduction_steps: how many steps are deductions.
PlanCheck = namedtuple('PlanCheck', ['steps', 'picks', 'deduction_steps'])


def _layers(rules):
    """The derived atoms in the order Fast Downward computes them: groups of
    atoms that depend on each other, every group after the groups it reads
    (the layers of D/axiom_rules.py:226-253).  A negation inside a group is
    the case Fast Downward refuses (:218-219)."""
    bodies = rules.bodies
    reads = dict((head, sorted(set(atom for body in bodies[head] for atom, _ in body
                                   if atom in bodies))) for head in bodies)
    number, low, stack, on_stack, groups = {}, {}, [], set(), []
    for root in sorted(bodies):
        if root in number:
            continue
        number[root] = low[root] = len(number)
        stack.append(root)
        on_stack.add(root)
        work = [(root, iter(reads[root]))]
        while work:
            node, rest = work[-1]
            for nxt in rest:
                if nxt not in number:
                    number[nxt] = low[nxt] = len(number)
                    stack.append(nxt)
                    on_stack.add(nxt)
                    work.append((nxt, iter(reads[nxt])))
                    break
                if nxt in on_stack:
                    low[node] = min(low[node], number[nxt])
            else:
                work.pop()
                if work:
                    low[work[-1][0]] = min(low[work[-1][0]], low[node])
                if low[node] == number[node]:
                    group = []
                    while True:
                        top = stack.pop()
                        on_stack.discard(top)
                        group.append(top)
                        if top == node:
                            break
                    groups.append(group)
    for group in groups:
        members = set(group)
        for head in group:
            for body in bodies[head]:
                for atom, negated in body:
                    if negated and atom in members:
                        raise FFSeamError("the ground rules are not stratifiable: %s reads "
                                          "(not %s) inside its own group"
                                          % (_show(head), _show(atom)))
    return groups


def _derived_true(state, rules, layers):
    """The derived atoms that hold in `state`, from the original ground rules:
    false unless a rule fires, layer by layer."""
    true = set()

    def holds(atom, negated):
        value = (atom in true) if rules.is_derived(atom) else (atom in state)
        return value != negated

    for group in layers:
        again = True
        while again:
            again = False
            for head in group:
                if head not in true and any(all(holds(a, n) for a, n in body)
                                            for body in rules.bodies[head]):
                    true.add(head)
                    again = True
    return true


def check_plan(instantiated, steps):
    """FF's plan applied to the grounded task: at each step the precondition
    holds, with the derived atoms computed from the original ground rules as
    Fast Downward computes them; the effects are applied as Fast Downward
    applies them (every condition read in the state before the step, an add
    wins over a delete of the same atom); at the end the goal holds.

    `steps` are the names the reader returns ('a<i>').  Returns a PlanCheck;
    raises PlanRefused with the failed step as its cause.  The plan is taken
    whole or refused: nothing in it is changed.  This is the seam's own code,
    not the library's apply_action, which tests no precondition
    (pddlstream/algorithms/downward.py:550-559).  Reads `instantiated`,
    changes nothing."""
    rules = _Rules(instantiated)
    layers = _layers(rules)
    state = _init_atoms(instantiated)
    # for the report on picks: which steps made an atom true ('init': the init)
    made_true = dict((atom, set(['init'])) for atom in state)
    lifted_of = {}
    report, picks, deductions = [], [], 0

    def literal_holds(literal, derived):
        atom = _atom(literal)
        value = (atom in derived) if rules.is_derived(atom) else (atom in state)
        return value != bool(literal.negated)

    for k, name in enumerate(steps):
        found = re.match(r'^a(\d+)$', str(name))
        if not found or int(found.group(1)) >= len(instantiated.actions):
            raise PlanRefused("step %d names %r, which is no action of the grounded task "
                              "(%d actions)" % (k, name, len(instantiated.actions)))
        action = instantiated.actions[int(found.group(1))]
        printed, lifted = _printed_name(action), _lifted_name(action)
        derived = _derived_true(state, rules, layers)
        failed = [literal for literal in action.precondition
                  if not literal_holds(literal, derived)]
        if failed:
            raise PlanRefused("step %d, %s %s: its precondition does not hold: %s" % (
                k, name, printed, ' '.join(sorted(_show(_atom(l), bool(l.negated))
                                                  for l in failed))))
        if lifted in PICK_ACTIONS:
            picks.append(_pick_support(k, printed, action, rules, state, derived,
                                       made_true, lifted_of))
        if lifted in DEDUCTION_ACTIONS:
            deductions += 1
        adds = set(_atom(effect) for condition, effect in action.add_effects
                   if all(literal_holds(l, derived) for l in condition))
        deletes = set(_atom(effect) for condition, effect in action.del_effects
                      if all(literal_holds(l, derived) for l in condition))
        for atom in deletes - adds:
            state.discard(atom)
            made_true.pop(atom, None)
        for atom in adds:
            if atom in state:
                made_true[atom].add(k)
            else:
                state.add(atom)
                made_true[atom] = set([k])
        lifted_of[k] = lifted
        report.append((str(name), printed, lifted))

    derived = _derived_true(state, rules, layers)
    failed = [literal for literal in instantiated.goal_list
              if not literal_holds(literal, derived)]
    if failed:
        raise PlanRefused("after the %d steps of the plan the goal does not hold: %s" % (
            len(report), ' '.join(sorted(_show(_atom(l), bool(l.negated)) for l in failed))))
    return PlanCheck(report, picks, deductions)


def _pick_support(k, printed, action, rules, state, derived, made_true, lifted_of):
    """Design 9: does this pick's location precondition hold only through an
    elimination?  A basic location atom: every step that made it true since
    it last was false is an elimination step (LW1's rule as an action, design
    4a case 1).  A derived one (the variant, case 2): it holds, and every rule
    of it that fires reads an elimination atom."""
    location, by_elimination = [], False
    for literal in action.precondition:
        atom = _atom(literal)
        if literal.negated or atom[0].lower() not in LOCATION_PREDICATES:
            continue
        location.append(_show(atom))
        if rules.is_derived(atom):
            firing = [body for body in rules.bodies.get(atom, [])
                      if all(((a in derived) if rules.is_derived(a) else (a in state)) != n
                             for a, n in body)]
            only = bool(firing) and all(
                any(not n and a[0].lower() in ELIMINATION_PREDICATES for a, n in body)
                for body in firing)
        else:
            sources = made_true.get(atom, set())
            only = bool(sources) and all(lifted_of.get(source) in ELIMINATION_ACTIONS
                                         for source in sources)
        by_elimination = by_elimination or only
    return {'step': k, 'action': printed, 'location': location,
            'only_by_elimination': by_elimination}


# ---------------------------------------------------------------------------
# step 2: the FF call and the two stand-ins (design 2, 4c, 5; brief step 2)
# ---------------------------------------------------------------------------

# The values of the switch --task-search (brief step 2, THE SWITCH).  'off'
# never reaches this module: planning/pddlstream_planner.py binds nothing and
# imports nothing for it.
TASK_SEARCH_VALUES = ('off', 'ff', 'ff-30s', 'fd-unit', 'ff+fd')

# FF v2.3 as LW1 runs it, our build (design header; deviation B2): read only,
# the binary path C's arms run too.  SB_FF_BINARY names another copy of the
# same build (the cluster's); the hash check below holds for it too.
FF_BINARY = os.environ.get('SB_FF_BINARY') or '/root/lw1-work/ff/FF-v2.3/ff'

# That build's SHA-256 (brief section 2).  The seam does not call a binary at
# the build's path whose hash differs (review A, R4); a stand-in program that
# a test puts at another path is not compared.
FF_BUILD = FF_BINARY
FF_SHA256 = '3ecb914f06c908de97add43c14d6585a7a2d4709a3de202bf9d9205fdcf47e83'

# A call's own folder holds these three.  FF is started in that folder with
# the bare names: it builds its file paths in buffers of 256 characters
# (F/main.c:533-534; brief section 8).
DOMAIN_FILE = 'domain.pddl'
PROBLEM_FILE = 'problem.pddl'
FF_OUTPUT = 'ff_output.txt'

# What the run's folder receives: the first search call's two files (the
# evidence for check c) and one line per search call, appended as the call
# ends, so a run ended at its hard stop keeps the lines of the calls before.
FIRST_DOMAIN = 'ff_first_domain.pddl'
FIRST_PROBLEM = 'ff_first_problem.pddl'
CALLS_FILE = 'ff_calls.jsonl'

# "Keep everything", for debugging only: with this environment variable set
# to 1 no call folder is deleted.  Never set in the build's episodes.
KEEP_ENV = 'PLANB_KEEP_FF_FILES'

# PDDLStream's own limit per search when none is passed (DEFAULT_MAX_TIME,
# pddlstream/algorithms/downward.py:182); the value 'ff-30s' gives it to FF
# (design 4c, 8.5).
LIBRARY_MAX_PLANNER_TIME = 30

# The keywords of the library's solve_from_task (search.py:19) and of the
# run_search it hands the rest to (downward.py:413-414).
SOLVE_KEYWORDS = ('temp_dir', 'clean', 'debug', 'hierarchy',
                  'planner', 'max_planner_time', 'max_cost')

# Fast Downward's own lines that tell its two ends without a plan apart
# (check f): both come back to the caller as (None, INF).
FD_TIME_LIMIT = 'Time limit reached. Abort search.'               # P/downward/src/search/search_engine.cc:93
FD_EXHAUSTED = 'Completely explored state space -- no solution!'  # P/downward/src/search/search_engines/eager_search.cc:115
_FD_PLAN_COST = re.compile(r'Plan cost: (\d+)')                  # P/downward/src/search/plan_manager.cc:69

PR_SET_PDEATHSIG = 1                                              # linux/prctl.h

# The record's name for each stop of the seam in a search call (each ends
# the episode as a failure with its cause, design 5).
_STOP_OUTCOMES = {FFCrash: 'crash', WriterStop: 'writer stop', PlanRefused: 'plan refused'}

_log = logging.getLogger(__name__)


class TaskHolder(object):
    """What the stand-in for plan_streams.py:318 returns in place of a SAS
    task: the grounded task, and in 'fd-unit' the SAS task the library's own
    translation made of it.  :320 sets `metric` on the holder and nothing
    reads it there (in 'fd-unit' and 'ff+fd' the SAS task's own metric is set
    in the stand-in for :324)."""

    def __init__(self, instantiated, sas_task=None):
        self.instantiated = instantiated
        self.sas_task = sas_task
        self.metric = None


def stand_ins_to_bind(value, current_sas, current_solve, library_sas, library_solve,
                      inf, run_dir=None):
    """The binding's rule, once per process (brief step 2, THE BINDING),
    asked before every plan() with the two names as plan_streams holds them
    now and the library's own two functions:
    - both are the library's own: returns the two new stand-ins, to be bound;
    - both are this module's stand-ins for `value` and the same run folder:
      returns None (bound already; plan() runs once per replan) and counts
      the plan() call for the record;
    - anything else (a missing name, a foreign object, the stand-ins of
      another value, another run folder): FFSeamError with the cause.
    `run_dir` is the run's folder (None: the working directory)."""
    if value == 'off' or value not in TASK_SEARCH_VALUES:
        raise FFSeamError("--task-search %r binds nothing; the values that bind are %s"
                          % (value, ', '.join(TASK_SEARCH_VALUES[1:])))
    seams = [getattr(current, 'ff_seam', None) for current in (current_sas, current_solve)]
    if seams[0] is not None or seams[1] is not None:
        if seams[0] is seams[1] and seams[0].value == value:
            asked = None if run_dir is None else os.path.abspath(str(run_dir))
            if asked != seams[0].run_dir:
                # a second episode in one process would write into the first
                # one's record (review A, R6)
                raise FFSeamError("plan_streams is bound already for --task-search %s with the run "
                                  "folder %s, and this plan() call asks for the run folder %s: one "
                                  "episode per process" % (value, seams[0].run_dir, asked))
            seams[0].next_plan_call()
            return None
        raise FFSeamError("plan_streams is bound already (sas_from_instantiated: %s; "
                          "solve_from_task: %s) and this process asks for --task-search %s: "
                          "one value per process"
                          % (_described(current_sas), _described(current_solve), value))
    for name, current, own in (('sas_from_instantiated', current_sas, library_sas),
                               ('solve_from_task', current_solve, library_solve)):
        if current is None:
            raise FFSeamError("plan_streams has no name %s to bind (moved by the migrated code "
                              "or a library update?): not bound" % name)
        if current is not own:
            raise FFSeamError("plan_streams.%s is %s, not the library's own function: not bound"
                              % (name, _described(current)))
    seam = _Seam(value, library_sas, library_solve, inf, run_dir)
    seam.next_plan_call()
    return seam.stand_ins()


def bound_value(function):
    """The --task-search value whose stand-in `function` is, or None."""
    seam = getattr(function, 'ff_seam', None)
    return None if seam is None else seam.value


def _described(obj):
    seam = getattr(obj, 'ff_seam', None)
    if seam is not None:
        return "the seam's stand-in for --task-search %s" % seam.value
    return '%r of module %s' % (obj, getattr(obj, '__module__', '?'))


def _wait(pid):
    """The kernel's account of FF's end (os.wait4): its status and resource
    use, which give the CPU seconds of that one child.  (Its ru_maxrss is not
    FF's peak memory: it counts the copy of this process that the fork made
    before FF's exec, kernel exec_mmap; see _PeakWatch.)"""
    _, status, usage = os.wait4(pid, 0)
    return status, usage


# How often FF's peak memory is read while it runs (_PeakWatch).
PEAK_READ_S = 0.02


class _PeakWatch(object):
    """FF's own peak resident memory: VmHWM of /proc/<pid>/status, which
    after the exec counts FF's image alone.  A process that has ended has no
    VmHWM, so a thread reads it every PEAK_READ_S while FF runs, through a
    file opened while FF is a child of this process (so never another
    process with a reused PID).  The value is a lower bound that misses at
    most the growth of FF's last PEAK_READ_S; None when no read came.
    `reads` counts the reads that found the value: a call shorter than
    PEAK_READ_S has one, taken right after the exec (review A, R3)."""

    def __init__(self, pid):
        self.kib = None
        self.reads = 0
        self.ended = threading.Event()
        try:
            self.status = open('/proc/%d/status' % pid)
        except OSError:
            self.status = None
            return
        self.read()
        self.thread = threading.Thread(target=self.watch, name='ff-peak-%d' % pid, daemon=True)
        self.thread.start()

    def read(self):
        try:
            self.status.seek(0)
            found = re.search(r'^VmHWM:\s+(\d+) kB', self.status.read(), re.M)
        except OSError:
            found = None
        if found:
            self.kib = int(found.group(1))
            self.reads += 1
        return found is not None

    def watch(self):
        while not self.ended.wait(PEAK_READ_S) and self.read():
            pass

    def stop(self):
        self.ended.set()
        if self.status is not None:
            self.thread.join()
            self.status.close()
        return self.kib


def run_ff_process(folder, cpu_limit=None, binary=None, info=None):
    """FF started directly, not through a shell, in the call's folder with
    the two bare file names and LW1's two arguments, nothing else
    (L/src/classical_planner.cc:144; design 4c, 5); its stdout and stderr go
    to FF_OUTPUT there, not to the console.  It stays in the episode's process
    group (no session of its own), so the harness's cap takes it
    (tools/slip_eval.py:315-322); it gets Linux's parent-death signal, so it
    does not outlive the thread that started it; on a raise while it runs,
    from Popen's return on, it is ended by its own PID.  A raise inside Popen
    itself, after the fork, leaves no Popen object to end: the parent-death
    signal ends FF then, with the thread that started it (the verifier's
    check of review A2).  `cpu_limit` (whole seconds or None): the kernel
    ends FF with SIGXCPU at that much CPU time.  Returns (text, exit code, CPU
    seconds, FF's peak memory in KiB or None, see _PeakWatch).  `info`, a
    dict or None, receives the user and the system CPU seconds apart (their
    sum includes the exec's teardown of the forked copy of this process,
    review A, R2) and the number of peak reads (`peak_reads`, R3)."""
    import ctypes
    import resource
    prctl = ctypes.CDLL('libc.so.6', use_errno=True).prctl
    parent = os.getpid()
    kill = int(signal.SIGKILL)

    def in_child():
        # Runs in the child between fork and exec, in Python: one ctypes call
        # (prctl), getppid, os._exit if the parent has ended already, and one
        # or two setrlimit calls (the second only with a CPU limit).  Python's
        # documentation warns that preexec_fn is not safe in a process with
        # threads; the parent-death signal can be set only here (review B,
        # BR9; review A, round 2, N3).
        prctl(PR_SET_PDEATHSIG, kill, 0, 0, 0)
        if os.getppid() != parent:          # the parent ended before the line above
            os._exit(1)
        resource.setrlimit(resource.RLIMIT_CORE, (0, 0))       # no core file in the call's folder
        if cpu_limit is not None:
            resource.setrlimit(resource.RLIMIT_CPU, (cpu_limit, cpu_limit + 5))

    with open(os.path.join(folder, FF_OUTPUT), 'wb') as output:
        process = subprocess.Popen([binary or FF_BINARY, '-o', DOMAIN_FILE, '-f', PROBLEM_FILE],
                                   cwd=folder, stdin=subprocess.DEVNULL, stdout=output,
                                   stderr=subprocess.STDOUT, preexec_fn=in_child)
        peak = None
        try:
            peak = _PeakWatch(process.pid)  # inside the try: its thread start can raise (review A2)
            status, usage = _wait(process.pid)
        except BaseException:
            process.kill()                  # SIGKILL to FF's own PID (brief section 4)
            process.wait()
            if peak is not None:
                peak.stop()
            raise
        peak_kib = peak.stop()
        process.returncode = os.waitstatus_to_exitcode(status)
    with open(os.path.join(folder, FF_OUTPUT), 'rb') as f:
        text = f.read().decode('utf-8', errors='replace')
    if info is not None:
        info.update(cpu_user_s=round(usage.ru_utime, 3), cpu_sys_s=round(usage.ru_stime, 3),
                    peak_reads=peak.reads)
    return text, process.returncode, round(usage.ru_utime + usage.ru_stime, 3), peak_kib


class _Seam(object):
    """One binding of the process: its value, the library's two functions,
    and the counters of the record."""

    def __init__(self, value, library_sas, library_solve, inf, run_dir):
        self.value = value
        self.library_sas = library_sas
        self.library_solve = library_solve
        self.inf = inf
        self.run_dir = None if run_dir is None else os.path.abspath(str(run_dir))
        self.plan_call = 0          # plan() calls (the binding is asked once per plan())
        self.attempt = 0            # search calls within the current plan() call
        self.search_call = 0        # search calls of the process
        self.first_copied = False
        self.planner_noted = False
        self.ff_sha256 = None

    def next_plan_call(self):
        self.plan_call += 1
        self.attempt = 0

    def stand_ins(self):
        def sas_from_instantiated(instantiated_task):
            """Plan B's stand-in for plan_streams.py:318 (planning/ff_seam.py)."""
            return self.translate(instantiated_task)

        def solve_from_task(sas_task, **keywords):
            """Plan B's stand-in for plan_streams.py:324 (planning/ff_seam.py)."""
            return self.solve(sas_task, keywords)

        sas_from_instantiated.ff_seam = self
        solve_from_task.ff_seam = self
        return sas_from_instantiated, solve_from_task

    def out_dir(self):
        return self.run_dir or os.getcwd()

    # --- :318 ----------------------------------------------------------------

    def translate(self, instantiated):
        """Runs inside the library's `with Verbose(debug)` (plan_streams.py:317).
        'fd-unit' runs the library's own translation here, on the same task,
        so its prints are muted and its time is spent where arm R spends it
        (brief step 2); the other values only hold the task for :324."""
        if self.value == 'fd-unit':
            return TaskHolder(instantiated, self.library_sas(instantiated))
        return TaskHolder(instantiated)

    # --- :324 ----------------------------------------------------------------

    def solve(self, held, keywords):
        """Called as solve_from_task(sas_task, debug=debug, **kwargs) and takes
        the library's keywords.  Returns (plan, cost) as the library's reader
        does, no plan being (None, INF) (downward.py:488-489); a plan is a list
        of pairs ('a<i>', ()), the names :328 looks up, and its cost is not
        read there (:324 drops it, :330 computes arm R's own).  One line goes
        to the run's CALLS_FILE as the search call ends, whatever the end;
        the three checks before it (an unknown keyword, a wrong holder, a
        finite max_cost) raise before the call is counted and write none
        (review B, BR11).  A line that cannot be written stops the run, unless
        the call ends with an exception of its own, which then goes on and the
        failure is logged (review A, R11 and round 2, N1)."""
        unknown = sorted(set(keywords) - set(SOLVE_KEYWORDS))
        if unknown:
            raise TypeError("solve_from_task() got unexpected keyword arguments: %s"
                            % ', '.join(unknown))
        if not isinstance(held, TaskHolder):
            raise FFSeamError("the stand-in for plan_streams.py:324 got a %s, not the holder "
                              "its stand-in for :318 returns" % type(held).__name__)
        max_cost = keywords.get('max_cost', self.inf)
        if max_cost is not None and math.isfinite(max_cost):
            # design 4d; brief section 4: in every value that binds
            raise FFSeamError("a finite cost bound reached the search (max_cost=%r): under "
                              "--task-search %s the search reads no costs or cost 1, so a "
                              "bound in arm R's units would bound nothing" % (max_cost, self.value))
        self.search_call += 1
        self.attempt += 1
        row = {'value': self.value, 'search_call': self.search_call,
               'plan_call': self.plan_call, 'attempt': self.attempt,
               'start': time.strftime('%Y-%m-%d %H:%M:%S'), 'pid': os.getpid(),
               'main_thread': threading.current_thread() is threading.main_thread()}
        started = time.monotonic()
        own_raise = None
        try:
            if self.value == 'fd-unit':
                return self.solve_fd_unit(held, keywords, row)
            return self.solve_ff(held, keywords, row)
        except BaseException as error:
            row.setdefault('outcome', 'error' if isinstance(error, Exception) else 'interrupted')
            row.setdefault('cause', '%s: %s' % (type(error).__name__, error))
            own_raise = type(error).__name__
            raise
        finally:
            row['wall_s'] = round(time.monotonic() - started, 3)
            try:
                self.record(row)
            except FFSeamError as unwritten:
                if own_raise is None:
                    raise
                # the call's own exception goes on, and the record's failure
                # is logged, not put in its place (review A, round 2, N1)
                _log.warning("Plan B: %s; the call's own %s goes on", unwritten, own_raise)

    def solve_fd_unit(self, held, keywords, row):
        """'fd-unit', the middle row of design 8.1 a as amended: the library's
        own search on the SAS task its own translation made in the stand-in
        for :318, with the metric ASSIGNED False right before the search, so
        that Fast Downward reads every operator as cost 1 (cost = use_metric ?
        op_cost : 1, P/downward/src/search/tasks/root_task.cc:210).  The
        translation returns it True (D/translate.py:496-497) and :320 only
        repeats that, on the holder.  Only the search reads cost 1; PDDLStream's
        own cost of a plan stays arm R's (plan_streams.py:309, :330)."""
        if held.sas_task is None:
            raise FFSeamError("--task-search fd-unit: the holder carries no SAS task")
        held.sas_task.metric = False
        row['engine'] = 'fast downward, cost 1'
        plan, cost = self.library_solve(held.sas_task, **keywords)
        # Fast Downward's text is muted here (debug False), so "no plan" and
        # "stopped at its limit" are not told apart in this value.
        row['outcome'] = 'plan' if plan is not None else 'no plan or stopped'
        row['plan_length'] = None if plan is None else len(plan)
        return plan, cost

    def solve_ff(self, held, keywords, row):
        """'ff', 'ff-30s' and 'ff+fd': the grounded task written for FF, FF run
        on it, its text read and its plan checked (design 3 to 5).  In 'ff+fd'
        the library's two own functions then run on the same task and their
        answer goes into the record, also after a stop of the seam, which is
        raised after that; FF's answer is the one returned (check f, brief
        step 5 f)."""
        instantiated = held.instantiated
        if not self.planner_noted:
            self.planner_noted = True
            _log.info("Plan B (--task-search %s): FF ignores the search keyword planner=%r; "
                      "it is called as LW1 calls it (-o, -f, nothing else)",
                      self.value, keywords.get('planner'))
        row['engine'] = 'ff'
        row['cpu_limit_s'] = self.cpu_limit(keywords)
        stop, result = None, (None, self.inf)
        try:
            result = self.run_ff(instantiated, row['cpu_limit_s'], row)
        except FFSeamError as error:
            row['outcome'] = _STOP_OUTCOMES.get(type(error), 'stop')
            row['cause'] = str(error)
            stop = error
        if self.value == 'ff+fd':
            row['fd'] = self.fd_answer(instantiated, keywords)
        if stop is not None:
            raise stop
        return result

    def cpu_limit(self, keywords):
        """FF's CPU seconds per search: an explicit max_planner_time is
        honoured with Fast Downward's meaning, CPU time of the search process
        (design 2, 4c); without one 'ff' and 'ff+fd' set none, as LW1 calls FF
        (Hani, 22 Nov 14:09), and 'ff-30s' takes PDDLStream's own 30 s (design
        8.5).  Whole seconds rounded up, as the library hands Fast Downward its
        limit (convert_value, downward.py:206-209, :425).  The kernel counts
        all of FF's CPU time (RLIMIT_CPU), Fast Downward only its search loop
        (search_engine.cc:89)."""
        if 'max_planner_time' in keywords:
            seconds = keywords['max_planner_time']
        elif self.value == 'ff-30s':
            seconds = LIBRARY_MAX_PLANNER_TIME
        else:
            return None
        if seconds is None or not math.isfinite(seconds):
            return None
        return max(1, int(math.ceil(seconds)))

    def run_ff(self, instantiated, cpu_limit, row):
        written = write_ff_task(instantiated)
        row['counts'] = dict(written.counts)
        if written.goal_false:
            # decided against the init without FF: no plan (design 3)
            row['outcome'] = 'goal_false'
            row['ff_called'] = False
            return None, self.inf
        if written.goal_true:
            # the empty plan without FF (brief section 8), checked like any plan
            check = check_plan(instantiated, [])
            row['outcome'] = 'goal_true'
            row['ff_called'] = False
            row.update(self.plan_fields([], check))
            return [], 0.0
        self.check_ff(row)
        # One new folder per call under the working directory, beside
        # PDDLStream's temp/ and never inside it (brief section 4).
        folder = tempfile.mkdtemp(prefix='ff_call_%04d_' % self.search_call, dir=os.getcwd())
        row['call_folder'] = folder
        row['ff_called'] = True
        row['first_files_copied'] = False
        try:
            for name, text in ((DOMAIN_FILE, written.domain_text),
                               (PROBLEM_FILE, written.problem_text)):
                with open(os.path.join(folder, name), 'w', encoding='ascii', newline='\n') as f:
                    f.write(text)
            if not self.first_copied:
                # the process's first search call with FF files: copied into
                # the run's folder before FF starts (brief step 2)
                shutil.copyfile(os.path.join(folder, DOMAIN_FILE),
                                os.path.join(self.out_dir(), FIRST_DOMAIN))
                shutil.copyfile(os.path.join(folder, PROBLEM_FILE),
                                os.path.join(self.out_dir(), FIRST_PROBLEM))
                self.first_copied = True
                row['first_files_copied'] = True
            text, returncode, cpu_s, peak_kib = self.launch(folder, cpu_limit, row)
            row.update(returncode=returncode, cpu_s=cpu_s, peak_kib=peak_kib)
            if cpu_limit is not None and (returncode == -signal.SIGXCPU or (
                    returncode == -signal.SIGKILL and cpu_s >= cpu_limit)):
                # as Fast Downward at its limit: no plan, PDDLStream samples more
                row['outcome'] = 'stopped at its cpu limit'
                row['text_tail'] = _tail(text)
                return None, self.inf
            answer = read_ff_output(text, returncode)
            row.update(outcome=answer.outcome, ff=answer.info, ehc_failed=answer.ehc_failed,
                       reach_goal_steps=answer.reach_goal_steps)
            if answer.plan is None:
                row['text_tail'] = _tail(text)
                return None, self.inf
            try:
                check = check_plan(instantiated, answer.plan)
            except PlanRefused as refused:
                pairs = written.counts.get('add_delete_pairs', 0)
                if pairs:
                    raise PlanRefused("%s (this task has %d add and delete pairs of one atom: "
                                      "brief section 8)" % (refused, pairs))
                raise
            row.update(self.plan_fields(answer.plan, check))
            return [(name, ()) for name in answer.plan], float(len(answer.plan))
        finally:
            row['call_folder_deleted'] = self.remove(folder)

    def check_ff(self, row):
        """FF's hash once per process, compared with the build's (brief
        section 2), before the call makes its folder, copies the first files
        or counts FF as called (review A, round 2, N2)."""
        if self.ff_sha256 is None:
            with open(FF_BINARY, 'rb') as f:
                self.ff_sha256 = hashlib.sha256(f.read()).hexdigest()
        row['ff_sha256'] = self.ff_sha256
        if FF_BINARY == FF_BUILD and self.ff_sha256 != FF_SHA256:
            raise FFSeamError("FF at %s has the SHA-256 %s, not the build's %s (brief section 2): "
                              "not called" % (FF_BINARY, self.ff_sha256, FF_SHA256))

    def launch(self, folder, cpu_limit, row):
        """The line of the episode's log before the seam waits on FF (brief
        section 4), then FF itself."""
        _log.info("Plan B: FF search call %d (plan() call %d, attempt %d) started %s in %s",
                  self.search_call, self.plan_call, self.attempt,
                  time.strftime('%H:%M:%S'), folder)
        info = {}
        result = run_ff_process(folder, cpu_limit, info=info)
        row.update(info)
        return result

    @staticmethod
    def plan_fields(plan, check):
        """The plan's numbers for the record.  Its length counts every step,
        deduction steps included (arm R's domain has none)."""
        return {'plan_length': len(plan), 'plan_length_counts_deduction_steps': True,
                'deduction_steps': check.deduction_steps, 'picks': check.picks,
                'picks_only_by_elimination': sum(1 for p in check.picks
                                                 if p['only_by_elimination'])}

    def fd_answer(self, instantiated, keywords):
        """Check f's second engine, run after FF (brief step 5 f): the
        library's own translation on the same task, its prints muted here (it
        sorts every rule body in place, D/axiom_rules.py:144-145, which is why
        it comes second), the metric ASSIGNED False as in 'fd-unit', then the
        library's own search with debug=True inside this redirect of
        sys.stdout (with debug False its Verbose sends the text to devnull,
        pddlstream/utils.py:281-289) and with the default temp_dir, since its
        run_search reads the plan from cwd/temp whatever it is told
        (downward.py:433-435 against :455, :473-475).  The answer is read from
        Fast Downward's own text: plan, no plan, stopped at its limit, else
        unknown (never "no plan").  A raise of the library here is recorded,
        not passed on: the diagnostic does not end the run."""
        answer = {}
        started = time.monotonic()
        try:
            with open(os.devnull, 'w') as devnull, contextlib.redirect_stdout(devnull):
                sas_task = self.library_sas(instantiated)
            answer['translate_s'] = round(time.monotonic() - started, 3)
            sas_task.metric = False
            passed = dict((k, v) for k, v in keywords.items() if k not in ('temp_dir', 'debug'))
            captured = io.StringIO()
            searched = time.monotonic()
            with contextlib.redirect_stdout(captured):
                plan, _ = self.library_solve(sas_task, debug=True, **passed)
            answer['search_s'] = round(time.monotonic() - searched, 3)
        except Exception as error:
            answer.update(answer='error', cause='%s: %s' % (type(error).__name__, error))
            return answer
        text = captured.getvalue()
        if plan is not None:
            cost = _FD_PLAN_COST.findall(text)
            answer.update(answer='plan', plan_length=len(plan),
                          plan_cost=int(cost[-1]) if cost else None)
        elif FD_TIME_LIMIT in text:
            answer['answer'] = 'stopped at its limit'
        elif FD_EXHAUSTED in text:
            answer['answer'] = 'no plan'
        else:
            answer.update(answer='unknown', text_tail=_tail(text))
        return answer

    def remove(self, folder):
        """A call's folder goes on every path the process survives (brief
        section 4), unless KEEP_ENV is 1.  Returns whether it went."""
        if os.environ.get(KEEP_ENV) == '1':
            return False
        try:
            shutil.rmtree(folder)
            return True
        except OSError as error:
            _log.warning("Plan B: the FF call folder %s was not deleted: %s", folder, error)
            return False

    def record(self, row):
        """One line per search call in the run's CALLS_FILE, appended as the
        call ends (brief step 2): a run ended by its hard stop writes no
        bridge_episode.json (tampura_bridge/run_bridge_on_finddice.py:378-384).
        The lines are the evidence of checks c and d and of step 5's numbers,
        so a line that cannot be written stops the run, as a first-files copy
        that fails does (review A, R11)."""
        path = os.path.join(self.out_dir(), CALLS_FILE)
        try:
            with open(path, 'a', encoding='utf-8') as f:
                f.write(json.dumps(row, sort_keys=True, default=str) + '\n')
        except OSError as error:
            raise FFSeamError("the line of search call %s was not written to %s: %s"
                              % (row.get('search_call'), path, error))
