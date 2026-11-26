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
"""

import re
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
