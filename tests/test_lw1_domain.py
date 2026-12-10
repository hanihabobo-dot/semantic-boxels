"""Plan A, the arm "Boxels + LW1's planning model": the generated domain
files of the LW1 forms (lw1_domain.generate_lw1, the switch --lw1).

Four things are pinned here.

1. THE NEW TEXTS ARE THE TEXTS THE PLANNER WAS RUN WITH.  tests/lw1_step0/
   holds copies of the two domain texts of step 0 of the build (the trunk's
   tracks/lw1boxels/build/step0/domain_f1.pddl and domain_f2.pddl, run 3: 128
   planner runs on toy problems).  With comments and blank lines stripped the
   same way from both sides, the generated file of form `literals` equals
   domain_f1.pddl.  The one of form `fluents` equals domain_f2.pddl with ONE
   replacement, form 2's exclusive rule written as two universals (build
   brief 7.11, Hani 2026-11-26), and equals the text the step 2 fault
   investigation planned with (tests/lw1_step2/f2_two_foralls_r_s.pddl).  The
   copies are pinned by their hash, so nobody edits the reference.
2. ARM R IS UNTOUCHED.  Its generated file has the hash it had on the base
   commit, the names look_domain exports for it are what they were, and
   look_domain.domain_file is arm R's function of the base commit (no --lw1
   parameter: the LW1 forms have their own lw1_domain.lw1_domain_file; on
   main 1cdbad8 it has arm R's own third parameter, pick_blockers).
3. The new files are current, tight (every declared predicate used, every used
   one declared) and carry comments that are true for them.
4. THE GUARD (brief 7.11): the effects Fast Downward's invariant finder renames
   in place are, in every generated text, exactly pick's clear(?x1), which arm
   R shares.  Needs the library's parser.

No planner runs here; the toy problems are in tests/test_lw1_toys_*.py.
"""
import difflib
import hashlib
import inspect
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from planning import look_domain  # noqa: E402
from planning import lw1_domain  # noqa: E402
from planning import m8_domain  # noqa: E402

STEP0 = Path(__file__).resolve().parent / 'lw1_step0'
STEP0_FILE = {'literals': STEP0 / 'domain_f1.pddl', 'fluents': STEP0 / 'domain_f2.pddl'}
# sha256 of the two step 0 texts with LF line ends, as the trunk holds them.
STEP0_SHA = {
    'literals': '11d971613ce48f9f14a0de37b8da7f0987981eb71e348a3a3a80812484b4addf',
    'fluents': 'b84ac3b8b798817be2530b2b316fdeb79d08caaca1f6523e07a50cc99f1c5605',
}
# Brief 7.11: the form 2 text the step 2 fault investigation planned with (a
# byte copy of the trunk's tracks/lw1boxels/build/step2_fault/texts/
# f2_two_foralls_r_s.pddl), its sha256 with LF line ends, and the one
# replacement that leads from step 0's form 2 text to it: the old three lines
# of deduce_not_elsewhere's effect (tests/lw1_step0/domain_f2.pddl:171-173) by
# the new six, with their leading blanks and line breaks.
STEP2_FILE = Path(__file__).resolve().parent / 'lw1_step2' / 'f2_two_foralls_r_s.pddl'
STEP2_SHA = '7ea82af88d32940ac2e27111f2639c10bfeb2897976c4eba1c790c0858eea2cb'
F2_RULE_OLD = ("      (forall (?r)\n"
               "        (when (and (look_for ?o ?r) (not (= ?r ?h)))\n"
               "          (and (obj_at_boxel_KIF ?o ?r) (not (obj_at_boxel ?o ?r)))))\n")
F2_RULE_NEW = ("      (forall (?r)\n"
               "        (when (and (look_for ?o ?r) (not (= ?r ?h)))\n"
               "          (obj_at_boxel_KIF ?o ?r)))\n"
               "      (forall (?s)\n"
               "        (when (and (look_for ?o ?s) (not (= ?s ?h)))\n"
               "          (not (obj_at_boxel ?o ?s))))\n")
# The one effect Fast Downward's invariant finder renames in place in arm R's
# text, which every form shares: pick's clear(?x1) (step 2 fault report, B).
KNOWN_RENAMED = {('pick', 'Atom clear(?x1)')}
# Arm R's generated look domain on the base commit of the build (3bcfac2, git
# blob 782c53b): look_domain.sha of the text as look_domain.read gives it.  A
# change of arm R's text on purpose changes this pin on purpose; the LW1 modes
# must never change it.
R_LOOK_SHA = '1c49168548ef2f633f7814738eeb4e06c8b8befd4a6e5d83d2cb4afa4b57817f'
R_STREAM_SHA = '9f767855831731a45628532eec985abe17cab21efe71a38706782d3a5545f10b'

LIVE = look_domain.read(look_domain.LIVE_FILE)
STREAM_TEXT = (ROOT / 'pddl' / 'stream.pddl').read_text(encoding='utf-8')
R_TEXT = look_domain.read(look_domain.GENERATED_FILE)
TEXT = {form: look_domain.read(lw1_domain.LW1_FILES[form]) for form in lw1_domain.LW1_FORMS}
FORMS = list(lw1_domain.LW1_FORMS)
R_ACTIONS = {'look', 'move', 'pick', 'place', 'place_hiding', 'stack'}
LW1_ACTIONS = R_ACTIONS | {'look_none', 'deduce_at_by_elimination', 'deduce_not_elsewhere'}
GONE_WORDS = ('sense', 'observe', 'view_clear', 'blocks_view', 'marginally_blocked',
              'is_shadow', 'is_tray', 'is_view', 'look_config', 'view_blocked')


def code_lines(text):
    """The text without comments and blank lines: each line cut at its first
    ';' and stripped of trailing blanks, empty lines dropped.  Leading blanks
    stay, so the layout of the code is compared too."""
    out = []
    for line in text.replace('\r\n', '\n').split('\n'):
        code = line.split(';', 1)[0].rstrip()
        if code:
            out.append(code)
    return out


def _code(text):
    return '\n'.join(line.split(';', 1)[0] for line in text.splitlines())


# --- 1. the new texts are the texts step 0 planned with -----------------------

@pytest.mark.parametrize('form', FORMS)
def test_the_step_0_copy_is_the_text_the_trunk_holds(form):
    text = STEP0_FILE[form].read_text(encoding='utf-8').replace('\r\n', '\n')
    assert hashlib.sha256(text.encode('utf-8')).hexdigest() == STEP0_SHA[form]


def test_the_step_2_reference_is_the_text_the_trunk_holds():
    """Brief 7.11: a copy with another hash fails before any comparison."""
    text = STEP2_FILE.read_bytes().decode('utf-8').replace('\r\n', '\n')
    assert hashlib.sha256(text.encode('utf-8')).hexdigest() == STEP2_SHA


def step_0_text(form):
    """Step 0's text of the form, and for form 2 with the one replacement of
    brief 7.11 (the old three-line effect by the new six lines), which must
    occur exactly once."""
    text = STEP0_FILE[form].read_text(encoding='utf-8').replace('\r\n', '\n')
    if form == 'fluents':
        n = text.count(F2_RULE_OLD)
        assert n == 1, f"the old three lines occur {n} times in step 0's text"
        text = text.replace(F2_RULE_OLD, F2_RULE_NEW)
    return text


@pytest.mark.parametrize('form', FORMS)
def test_the_generated_text_is_the_text_step_0_planned_with(form, capsys):
    want = code_lines(step_0_text(form))
    have = code_lines(lw1_domain.generate_lw1(LIVE, form))
    diff = list(difflib.unified_diff(want, have, 'step 0', 'generated', lineterm='', n=1))
    with capsys.disabled():
        print(f"\n  [lw1 text proof] form {form}: {len(have)} code lines generated, "
              f"{len(want)} in the step 0 text, {len(diff)} diff lines")
    assert have == want, '\n'.join(diff[:60])


def test_form_2_is_the_text_the_fault_investigation_planned_with(capsys):
    """Brief 7.11, acceptance: the generated form 2 file without comments and
    blank lines (lw1_toys.strip_comments) equals f2_two_foralls_r_s.pddl
    stripped the same way."""
    import lw1_toys
    have = lw1_toys.strip_comments(TEXT['fluents'])
    want = lw1_toys.strip_comments(STEP2_FILE.read_bytes().decode('utf-8').replace('\r\n', '\n'))
    with capsys.disabled():
        print(f"\n  [lw1 acceptance] form fluents: {len(have.splitlines())} code lines "
              f"generated, {len(want.splitlines())} in f2_two_foralls_r_s.pddl, "
              f"equal: {have == want}")
    assert have == want
    assert TEXT['fluents'].count(F2_RULE_NEW) == 1 and F2_RULE_OLD not in TEXT['fluents']


def test_the_strip_drops_comments_and_blank_lines_only():
    text = "(a b) ; note\n\n  ;; a comment line\n  (c   d)   \n(e ; (f)\n"
    assert code_lines(text) == ['(a b)', '  (c   d)', '(e']


# --- 2. arm R is untouched ----------------------------------------------------

def test_arm_R_file_has_the_hash_of_the_base_commit():
    assert look_domain.sha(R_TEXT) == R_LOOK_SHA
    assert look_domain.sha(look_domain.generate(LIVE, 'boxel')) == R_LOOK_SHA
    assert look_domain.sha(look_domain.read(m8_domain.STREAM_LIVE_FILE)) == R_STREAM_SHA


def test_arm_R_names_and_choices_are_what_they_were():
    assert look_domain.MODES == ('boxel', 'centred')
    assert set(look_domain.GENERATED_FILES) == {'boxel', 'centred'}
    assert not set(lw1_domain.LW1_FILES.values()) & set(look_domain.GENERATED_FILES.values())
    assert [look_domain.mode_of(v) for v in (None, False, 'off', True, 'on', 'boxel', 'centred')] == \
        ['off', 'off', 'off', 'boxel', 'boxel', 'boxel', 'centred']
    for bad in ('literals', 'fluents', 'lw1'):
        with pytest.raises(ValueError):
            look_domain.mode_of(bad)                 # no LW1 form is a --look value


def test_arm_R_domain_file_is_the_base_commit_function():
    """Review of steps 1 and 2, remark R1, and brief 7.2: look_domain.domain_file
    has its base signature again and knows nothing of LW1; look_domain names
    nothing of the LW1 forms (they are in lw1_domain).  On main 1cdbad8 (the
    port of 6 Dec 2026) arm R's own function has a third parameter, the
    blocked pick's switch (PLAN_BLOCKED_PICK.md Part A); still none of LW1.
    Since 9 Dec 2026 a fourth, the grid of cells only (--grid-scope cells,
    default off); still none of LW1."""
    assert list(inspect.signature(look_domain.domain_file).parameters) == ['look', 'm8_on', 'pick_blockers', 'cells']
    assert look_domain.domain_file('boxel', True) == look_domain.GENERATED_FILE
    assert look_domain.domain_file('centred', True) == look_domain.CENTRED_FILE
    assert look_domain.domain_file('off', True) == m8_domain.domain_file(True)
    assert look_domain.domain_file('off', False) == m8_domain.domain_file(False)
    assert not [n for n in vars(look_domain) if 'lw1' in n.lower()]


def test_the_lw1_delta_leaves_every_other_line_of_arm_R_text():
    """Form `fluents` is arm R's text plus lines: taking the added code lines
    out again gives arm R's code lines, in order."""
    r, f2 = code_lines(R_TEXT), code_lines(TEXT['fluents'])
    it = iter(f2)
    assert all(line in it for line in r), 'arm R code lines are not a subsequence of form fluents'
    assert len(f2) > len(r)


# --- 3. the new files ---------------------------------------------------------

@pytest.mark.parametrize('form', FORMS)
def test_generated_file_is_current(form):
    assert TEXT[form] == lw1_domain.generate_lw1(LIVE, form)


def test_lw1_form_of():
    assert [lw1_domain.lw1_form_of(v) for v in (None, False, 'off', 'literals', 'fluents')] == \
        ['off', 'off', 'off', 'literals', 'fluents']
    for bad in (True, 'on', 'boxel', 'f1', 'derived'):
        with pytest.raises(ValueError):
            lw1_domain.lw1_form_of(bad)


@pytest.mark.parametrize('form', FORMS)
def test_domain_file_chooses_the_form_and_needs_the_boxel_look(form):
    path = lw1_domain.LW1_FILES[form]
    assert lw1_domain.lw1_domain_file(form, 'boxel', True) == path
    assert lw1_domain.lw1_domain_file(form, 'on', True) == path
    assert lw1_domain.lw1_domain_file(form) == path
    for look in ('off', 'centred'):
        with pytest.raises(ValueError):
            lw1_domain.lw1_domain_file(form, look, True)
    with pytest.raises(ValueError):
        lw1_domain.lw1_domain_file(form, 'boxel', False)
    with pytest.raises(ValueError):
        lw1_domain.lw1_domain_file('off')
    with pytest.raises(ValueError):
        lw1_domain.generate_lw1(LIVE, 'off')


@pytest.mark.parametrize('form', FORMS)
def test_a_stale_file_is_refused(form, monkeypatch, tmp_path):
    stale = tmp_path / 'stale.pddl'
    stale.write_text(TEXT[form] + '\n; edited by hand\n', encoding='utf-8')
    monkeypatch.setitem(lw1_domain.LW1_FILES, form, str(stale))
    with pytest.raises(RuntimeError, match='--lw1 ' + form):
        lw1_domain.lw1_domain_file(form)
    monkeypatch.setitem(lw1_domain.LW1_FILES, form, str(tmp_path / 'missing.pddl'))
    with pytest.raises(RuntimeError):
        lw1_domain.lw1_domain_file(form)


@pytest.mark.parametrize('form', FORMS)
def test_generation_refuses_a_moved_anchor(form, monkeypatch):
    real = lw1_domain.generate
    monkeypatch.setattr(lw1_domain, 'generate', lambda live, mode='boxel': real(live, mode).replace(
        "      (look_clear ?q ?h)\n    )\n", "      (look_clear ?q ?h)\n      (handempty)\n    )\n"))
    with pytest.raises(ValueError):
        lw1_domain.generate_lw1(LIVE, form)


@pytest.mark.parametrize('form', FORMS)
def test_actions_and_derived_predicates_are_the_expected_set(form):
    assert set(look_domain.action_specs(TEXT[form])) == LW1_ACTIONS
    assert set(look_domain.derived_specs(TEXT[form])) == {'look_blocked', 'look_clear'}
    assert LW1_ACTIONS - R_ACTIONS == set(lw1_domain.LW1_LOOK_ACTIONS
                                          + lw1_domain.LW1_DEDUCTION_ACTIONS)


@pytest.mark.parametrize('form', FORMS)
def test_every_declared_predicate_is_used_and_every_used_one_declared(form):
    uses = look_domain.predicate_uses(TEXT[form], STREAM_TEXT)
    declared = look_domain.declared_predicates(TEXT[form])
    assert len(declared) == len(set(declared))
    assert sorted(uses) == sorted(declared), \
        f"used but not declared: {sorted(set(uses) - set(declared))}"
    assert [n for n, c in uses.items() if c == 0] == []
    for word in GONE_WORDS:
        assert word not in _code(TEXT[form]), word


def test_the_forms_declare_their_own_knowledge_predicates():
    f1 = set(look_domain.declared_predicates(TEXT['literals']))
    f2 = set(look_domain.declared_predicates(TEXT['fluents']))
    r = set(look_domain.declared_predicates(R_TEXT))
    assert f2 == r                                  # form 2: arm R's predicates, no new one
    assert f1 == (r - {'obj_at_boxel', 'obj_at_boxel_KIF'}) | {'K_at', 'Kn_at', 'Place'}
    assert 'obj_at_boxel' not in _code(TEXT['literals'])


@pytest.mark.parametrize('form', FORMS)
def test_the_requirements_line_is_arm_R_line(form):
    """The planner took forall, imply and or with this line in every run of
    step 0; a "repaired" line is a text nobody planned with."""
    line = "  (:requirements :strips :equality :derived-predicates :conditional-effects :action-costs)"
    assert line in R_TEXT.splitlines() and line in TEXT[form].splitlines()


def test_the_other_actions_of_form_fluents_are_arm_R_actions():
    r = look_domain.action_specs(R_TEXT)
    f2 = look_domain.action_specs(TEXT['fluents'])
    for name in R_ACTIONS - {'look'}:
        assert f2[name] == r[name], name
    # look: one more precondition (the assumed outcome is not known false);
    # the effect is arm R's.
    assert f2['look']['eff'] == r['look']['eff'] and f2['look']['eff_cond'] == r['look']['eff_cond']
    assert f2['look']['pre'] - r['look']['pre'] == {('obj_at_boxel', True), ('obj_at_boxel_KIF', False)}
    assert look_domain.action_specs(TEXT['literals'])['move'] == r['move']


def test_the_rule_ranges_over_places_and_repeats_look_for():
    """The two things step 0 changed against the design's tables, both binding
    (brief, section 1): form 1's rules range over (Place ?b), and the
    universals of deduce_at_by_elimination repeat (look_for ?o ?h) inside."""
    f1, f2 = _code(TEXT['literals']), _code(TEXT['fluents'])
    assert ("(forall (?b) (imply (and (look_for ?o ?h) (Place ?b) (not (= ?b ?h))) "
            "(Kn_at ?o ?b)))") in f1
    assert "(when (and (Place ?b) (not (= ?b ?h)))" in f1
    assert "(Boxel ?b) (not (= ?b ?h))" not in f1
    assert "(forall (?r) (imply (and (look_for ?o ?h) (look_for ?o ?r) (not (= ?r ?h)))" in f2
    assert ("(forall (?b) (imply (and (look_for ?o ?h) (not (= ?b ?h))) "
            "(not (obj_at_boxel ?o ?b))))") in f2


@pytest.mark.parametrize('form', FORMS)
def test_the_comments_are_true_for_the_file(form):
    text = TEXT[form]
    first = text.splitlines()[0]
    assert first == (f";; GENERATED by tools/gen_bridge_domain.py --lw1 {form} "
                     f"from domain_pddlstream.pddl")
    assert 'gen_bridge_domain.py --look ' not in text
    assert 'The one sensing action, look,' not in text       # arm R's sentence: one look action
    assert 'look_none' in text.split('(define (domain', 1)[0]  # the file comment names the new look
    if form == 'literals':
        # arm R's two sentences on its two fluents are not true for this file
        assert 'Know-If' not in text and 'KIF=true AND at=true' not in text
    for dash in ('—', '–'):                         # none in the lines the LW1 delta adds
        added = [line for line in text.splitlines() if line not in R_TEXT.splitlines()]
        assert not [line for line in added if dash in line]


# --- 4. the guard: what the invariant finder renames in place ------------------

def renamed_in_place(text):
    """The universal effects whose variable Fast Downward's invariant finder
    renames in the action's own effect object, as (action, literal before)
    pairs.  The method of the trunk's step2_fault/shape_scan.py: the library's
    parser, the planner's normalisation, one BalanceChecker; no planner run."""
    import lw1_toys
    if str(lw1_toys.PDDLSTREAM) not in sys.path:
        sys.path.insert(0, str(lw1_toys.PDDLSTREAM))
    from pddlstream.algorithms import downward as d
    import pddl
    import normalize
    import invariant_finder
    domain = d.parse_sequential_domain(text)
    task = pddl.Task(domain.name, 'guard', pddl.Requirements([]), domain.types, list(domain.constants),
                     domain.predicates, domain.functions, [], pddl.Truth(),
                     domain.actions, domain.axioms, True)
    normalize.normalize(task)
    before = [(a.name, e, [p.name for p in e.parameters], str(e.literal))
              for a in task.actions for e in a.effects if e.parameters]
    invariant_finder.BalanceChecker(task, None)
    return {(name, lit) for name, e, names, lit in before if [p.name for p in e.parameters] != names}


def _guard_texts():
    import lw1_toys
    return lw1_toys, {'arm R': R_TEXT, **{f'lw1 {f}': TEXT[f] for f in FORMS},
                      'step 0 form 2 (old wording)': STEP0_FILE['fluents'].read_text(encoding='utf-8')}


def test_the_invariant_finder_renames_only_picks_clear(capsys):
    lw1_toys, texts = _guard_texts()
    if not (lw1_toys.PDDLSTREAM / 'downward' / 'builds').is_dir():
        pytest.skip("FastDownward is not built")
    found = {name: renamed_in_place(text) for name, text in texts.items()}
    with capsys.disabled():
        for name, hits in found.items():
            print(f"\n  [lw1 guard] {name}: renamed in place {sorted(hits)}")
    for name in ['arm R'] + [f'lw1 {f}' for f in FORMS]:
        assert found[name] == KNOWN_RENAMED, f"{name}: {sorted(found[name] - KNOWN_RENAMED)} renamed in place"
    # the check can fail: step 0's form 2 wording, the one of the fault
    assert {a for a, _ in found['step 0 form 2 (old wording)']} == {'pick', 'deduce_not_elsewhere'}
