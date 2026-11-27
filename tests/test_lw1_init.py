"""Plan A, step 3: the init translation and the closure (planning/lw1_init.py).

Unit tests on plain fact lists (build brief section 4, "before step 4"):
both cases of design 5.3c's init bullet, the held object, the all-known-not
case, a Place with no note, one fact of every source, the home pseudo-boxel,
the closure's two rules, and that both forms are closed to the same
knowledge.  Then through the real builder path (PDDLStreamPlanner.
_build_init, the world of tests/test_look_views.py): one candidate left, the
init closed, look_for and reveals for it still there, in both forms.
"""
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from planning import look_domain  # noqa: E402
from planning import lw1_domain  # noqa: E402
from planning import lw1_init as li  # noqa: E402

FORMS = li.FORMS
AT, KIF = li.AT, li.KIF


def kinds(**kw):
    """{boxel: kind} from keyword lists: hidden=[...], obj=[...], free=[...]."""
    out = {}
    for b in kw.get('hidden', ()):
        out[b] = li.HIDDEN
    for b in kw.get('obj', ()):
        out[b] = li.OBJECT
    for b in kw.get('free', ()):
        out[b] = li.FREE
    return out


def knowledge(form, facts):
    """(known at, known not) of an init of either form."""
    if form == 'literals':
        return ({(f[1], f[2]) for f in facts if f[0] == 'K_at'},
                {(f[1], f[2]) for f in facts if f[0] == 'Kn_at'})
    at = {(f[1], f[2]) for f in facts if f[0] == AT}
    kif = {(f[1], f[2]) for f in facts if f[0] == KIF}
    return at & kif, kif - at


def scene():
    """R's init in the shape its builder writes for find_dice: a hidden
    target `die`, three hidden regions s1 to s3, a registered body `cup` at
    its own boxel, a free cell, the home pseudo-boxel.  s1 is handed over as
    known empty (seen empty); s2 and s3 are candidates."""
    k = kinds(hidden=['s1', 's2', 's3'], obj=['cup'], free=['f1'])
    init = [('Boxel', b) for b in ('s1', 's2', 's3', 'cup', 'f1')] + [
        (KIF, 'die', 's1'),                               # known empty region x target
        ('Obj', 'cup'), (AT, 'cup', 'cup'), (KIF, 'cup', 'cup'),
        (KIF, 'die', 'cup'),                              # object boxel observed clear
        ('is_free_space', 'f1'), (KIF, 'die', 'f1'),      # free cell observed clear
        (KIF, 'cup', 's1'), (KIF, 'cup', 's2'), (KIF, 'cup', 's3'),   # registered body x region
        ('Obj', 'die'), ('Boxel', 'home'), ('config_for_boxel', 'q_home', 'home'),
        ('look_for', 'die', 's2'), ('look_for', 'die', 's3'), ('handempty',)]
    return init, k, {'s1': li.SEEN_EMPTY}


# ----- the translation --------------------------------------------------------

def test_a_pair_becomes_known_at_and_a_lone_know_if_known_not():
    init, k, src = scene()
    out, _ = li.translate_and_close(init, 'literals', k, src)
    assert ('K_at', 'cup', 'cup') in out and ('Kn_at', 'cup', 'cup') not in out
    assert ('Kn_at', 'die', 's1') in out and ('Kn_at', 'die', 'f1') in out
    assert not [f for f in out if f[0] in (AT, KIF)]
    # one K_at for the pair, written where the pair stood
    assert out.count(('K_at', 'cup', 'cup')) == 1


def test_place_is_every_registry_boxel_and_not_home():
    init, k, src = scene()
    out, stats = li.translate_and_close(init, 'literals', k, src)
    assert sorted(f[1] for f in out if f[0] == 'Place') == ['cup', 'f1', 's1', 's2', 's3']
    assert ('Place', 'home') not in out and stats['places'] == 5
    # home carries no note of any kind (R's _check_home_pseudo_boxel holds)
    assert sorted(f[0] for f in out if 'home' in f[1:]) == ['Boxel', 'config_for_boxel']


def test_form_2_keeps_R_facts_and_only_adds():
    init, k, src = scene()
    out, _ = li.translate_and_close(init, 'fluents', k, src)
    assert out[:len(init)] == init
    assert not [f for f in out if f[0] in ('K_at', 'Kn_at', 'Place')]


def test_a_tray_or_an_unknown_boxel_is_refused():
    init, k, src = scene()
    with pytest.raises(li.BoxelNotAPlace, match='tray'):
        li.translate_and_close(init + [('Boxel', 'tray')], 'literals', k, src, tray='tray')
    with pytest.raises(li.BoxelNotAPlace, match='neither'):
        li.translate_and_close(init + [('Boxel', 'mystery')], 'literals', k, src)


def test_at_without_know_if_is_refused():
    init, k, src = scene()
    with pytest.raises(ValueError, match='without its Know-If'):
        li.translate_and_close(init + [(AT, 'die', 's2')], 'literals', k, src)


# ----- the sources ------------------------------------------------------------

def test_one_fact_of_every_source():
    init, k, _ = scene()
    init = init + [(KIF, 'die', 's4'), (KIF, 'die', 's5'), ('Boxel', 's4'), ('Boxel', 's5'),
                   (KIF, 'die', 'nowhere'), ('Boxel', 'nowhere'),
                   # R's body rule writes the body for every hidden region
                   (KIF, 'cup', 's4'), (KIF, 'cup', 's5'), (KIF, 'cup', 'nowhere')]
    k = dict(k, s4=li.HIDDEN, s5=li.HIDDEN, nowhere=li.HIDDEN)
    src = {'s1': li.SEEN_EMPTY, 's4': li.BLOCKED_THREE, 's5': li.SUSPENDED}
    _, stats = li.translate_and_close(init, 'literals', k, src)
    c = stats['known_not_sources']
    assert c[li.SEEN_EMPTY] == 1 and c[li.BLOCKED_THREE] == 1 and c[li.SUSPENDED] == 1
    assert c[li.OBSERVED_CLEAR] == 2                     # die x cup, die x f1
    assert c[li.UNATTRIBUTED] == 1                       # die x nowhere: no writer explains it
    assert c[li.REGISTERED_BODY] == 6                    # cup x s1..s5 and nowhere
    assert c[li.EXCLUSIVE] == 1                          # the closure: cup x f1
    assert set(c) == set(li.SOURCES)


def test_sources_from_the_belief():
    from sensing.belief import BeliefState
    b = BeliefState(['s1', 's2', 's3', 's4'], 'die')
    b.mark_sensed('s1', found=False)
    b.mark_unresolved('s2')
    b.suspend('s3', bodies={'cup': 3}, now=0.0, seconds=120.0)
    assert li.sources_from_belief(b) == {'s1': li.SEEN_EMPTY, 's2': li.BLOCKED_THREE,
                                         's3': li.SUSPENDED}
    # exactly the regions the loop hands the planner as known empty
    assert set(li.sources_from_belief(b)) == set(b.get_known_empty_shadows()
                                                 + b.get_parked_shadows())


# ----- the closure --------------------------------------------------------------

@pytest.mark.parametrize('form', FORMS)
def test_one_candidate_left_is_concluded_known_at(form):
    init, k, src = scene()
    init = init + [(KIF, 'die', 's3')]                   # s3 seen empty as well
    src = dict(src, s3=li.SEEN_EMPTY)
    out, stats = li.translate_and_close(init, form, k, src)
    at, nat = knowledge(form, out)
    assert ('die', 's2') in at
    assert stats['closure_known_at_by_elimination'] == 1
    assert stats['closure_concluded'] == [{'object': 'die', 'place': 's2', 'not_observed': []}]
    # the candidate and its look stay (nothing of look_for is touched)
    assert ('look_for', 'die', 's2') in out


@pytest.mark.parametrize('form', FORMS)
def test_known_at_gives_known_not_at_every_other_place(form):
    init, k, src = scene()
    out, stats = li.translate_and_close(init, form, k, src)
    at, nat = knowledge(form, out)
    assert {('cup', b) for b in ('s1', 's2', 's3', 'f1')} <= nat
    assert ('cup', 'cup') in at and ('cup', 'cup') not in nat
    assert stats['closure_known_not_by_exclusion'] == 1   # cup x f1; R wrote the others


@pytest.mark.parametrize('form', FORMS)
def test_two_open_candidates_conclude_nothing(form):
    init, k, src = scene()
    _, stats = li.translate_and_close(init, form, k, src)
    assert stats['closure_known_at_by_elimination'] == 0


@pytest.mark.parametrize('form', FORMS)
def test_a_held_object_is_never_concluded_at_a_place(form):
    init, k, src = scene()
    init = [f for f in init if f != ('handempty',)] + [('holding', 'die'), (KIF, 'die', 's3')]
    src = dict(src, s3=li.SEEN_EMPTY)
    out, stats = li.translate_and_close(init, form, k, src)
    at, _ = knowledge(form, out)
    assert not [p for p in at if p[0] == 'die']
    assert stats['closure_known_at_by_elimination'] == 0 and stats['all_places_known_not'] == []


@pytest.mark.parametrize('form', FORMS)
def test_every_place_known_not_writes_nothing_and_is_logged(form):
    init, k, src = scene()
    init = init + [(KIF, 'die', 's2'), (KIF, 'die', 's3')]
    src = dict(src, s2=li.SEEN_EMPTY, s3=li.SEEN_EMPTY)
    out, stats = li.translate_and_close(init, form, k, src)
    at, _ = knowledge(form, out)
    assert not [p for p in at if p[0] == 'die']
    assert stats['all_places_known_not'] == ['die']
    assert "every place known-not: ['die']" in li.log_line(stats)


def builder_shape(init):
    """The init as arm R's builder writes it: no look_for fact for a pair
    that has a Know-If fact (PDDLStreamPlanner._look_for skips the pair)."""
    kif = {(f[1], f[2]) for f in init if f[0] == KIF}
    return [f for f in init if not (f[0] == 'look_for' and (f[1], f[2]) in kif)]


NO_NOTE_NONE = {li.FREE: 0, li.OBJECT: 0, 'hidden_region_without_look_for': 0}


@pytest.mark.parametrize('form', FORMS)
def test_every_place_known_not_is_logged_in_the_builder_shape(form):
    """Review s3456, finding A, case A.  Every region of the die is handed
    over as known empty, so the builder writes no look_for fact for the die
    at all.  The case is logged all the same, and nothing is written."""
    init, k, _ = scene()
    init = builder_shape(init + [(KIF, 'die', 's2'), (KIF, 'die', 's3')])
    assert not [f for f in init if f[0] == 'look_for']
    src = {'s1': li.SEEN_EMPTY, 's2': li.BLOCKED_THREE, 's3': li.SUSPENDED}
    out, stats = li.translate_and_close(init, form, k, src)
    at, _ = knowledge(form, out)
    assert not [p for p in at if p[0] == 'die']
    assert stats['all_places_known_not'] == ['die']
    assert stats['closure_known_at_by_elimination'] == 0
    assert stats['no_note_places'] == NO_NOTE_NONE
    assert li.log_line(stats, 1, 1).endswith("every place known-not: ['die']")


@pytest.mark.parametrize('form', FORMS)
def test_a_place_with_no_note_is_counted_for_an_object_without_a_candidate(form):
    """Finding A, case C.  s1 and s2 are parked (blocked three times,
    suspended); s3 is unknown but no candidate (it fails R's hide test, so it
    has no look_for) and carries no note.  The die has no candidate at all:
    s3 is counted all the same, nothing is concluded, and the die is not in
    the list "every place known not"."""
    init, k, _ = scene()
    init = [f for f in init if f[0] != 'look_for'] + [(KIF, 'die', 's2')]
    src = {'s1': li.BLOCKED_THREE, 's2': li.SUSPENDED}
    out, stats = li.translate_and_close(init, form, k, src)
    at, nat = knowledge(form, out)
    assert not [p for p in at if p[0] == 'die'] and ('die', 's3') not in nat
    assert stats['no_note_places'] == dict(NO_NOTE_NONE, hidden_region_without_look_for=1)
    assert stats['all_places_known_not'] == []
    assert ("places with no note {'free_cell': 0, 'object_boxel': 0, "
            "'hidden_region_without_look_for': 1}") in li.log_line(stats, 1, 1)


@pytest.mark.parametrize('form', FORMS)
def test_a_held_object_and_a_registered_body_are_not_in_these_counts(form):
    """The two ranges are the objects that are not held and not known at a
    place: the held die (no candidate, s2 and s3 without a note) and the cup
    at its own boxel add nothing."""
    init, k, src = scene()
    init = [f for f in init if f[0] != 'look_for' and f != ('handempty',)] + [('holding', 'die')]
    _, stats = li.translate_and_close(init, form, k, src)
    assert stats['no_note_places'] == NO_NOTE_NONE and stats['all_places_known_not'] == []


@pytest.mark.parametrize('form', FORMS)
def test_a_place_with_no_note_stops_the_rule_and_is_counted(form):
    init, k, src = scene()
    # a second free cell without a note for the die, and a hidden region that
    # is no candidate and carries no note
    init = init + [('Boxel', 'f2'), ('is_free_space', 'f2'), ('Boxel', 's9'),
                   (KIF, 'die', 's3'), (KIF, 'cup', 's9')]
    k = dict(k, f2=li.FREE, s9=li.HIDDEN)
    src = dict(src, s3=li.SEEN_EMPTY)
    out, stats = li.translate_and_close(init, form, k, src)
    at, nat = knowledge(form, out)
    assert not [p for p in at if p[0] == 'die']           # s2 is not concluded
    assert ('die', 'f2') not in nat and ('die', 's9') not in nat   # nothing written for them
    assert stats['no_note_places'] == {li.FREE: 1, li.OBJECT: 0,
                                       'hidden_region_without_look_for': 1}


@pytest.mark.parametrize('form', FORMS)
def test_a_conclusion_resting_on_regions_nobody_saw_empty_is_named(form):
    init, k, _ = scene()
    init = init + [(KIF, 'die', 's3')]
    src = {'s1': li.BLOCKED_THREE, 's3': li.SUSPENDED}
    _, stats = li.translate_and_close(init, form, k, src)
    assert stats['closure_concluded'] == [
        {'object': 'die', 'place': 's2', 'not_observed': [li.BLOCKED_THREE, li.SUSPENDED]}]
    assert 'resting on blocked_three_times+suspended' in li.log_line(stats)


def test_a_body_known_at_two_places_is_a_conflict_and_writes_nothing():
    init, k, src = scene()
    init = init + [(AT, 'cup', 'f1'), (KIF, 'cup', 'f1')]
    for form in FORMS:
        out, stats = li.translate_and_close(init, form, k, src)
        at, nat = knowledge(form, out)
        assert ('cup', 'f1') in at and ('cup', 'f1') not in nat and ('cup', 'cup') not in nat
        assert sorted(map(tuple, stats['closure_conflicts'])) == [('cup', 'cup', 'f1'),
                                                                  ('cup', 'f1', 'cup')]


@pytest.mark.parametrize('variant', ['open', 'one_left', 'held', 'all_not', 'no_note'])
def test_both_forms_are_closed_to_the_same_knowledge(variant):
    init, k, src = scene()
    if variant == 'one_left':
        init, src = init + [(KIF, 'die', 's3')], dict(src, s3=li.SEEN_EMPTY)
    if variant == 'held':
        init = [f for f in init if f != ('handempty',)] + [('holding', 'die'), (KIF, 'die', 's3')]
    if variant == 'all_not':
        init = init + [(KIF, 'die', 's2'), (KIF, 'die', 's3')]
    if variant == 'no_note':
        init, k = init + [('Boxel', 'f2'), (KIF, 'die', 's3')], dict(k, f2=li.FREE)
    o1, s1 = li.translate_and_close(init, 'literals', k, src)
    o2, s2 = li.translate_and_close(init, 'fluents', k, src)
    assert knowledge('literals', o1) == knowledge('fluents', o2)
    drop = ('form', 'facts_out')
    assert {a: b for a, b in s1.items() if a not in drop} == \
        {a: b for a, b in s2.items() if a not in drop}


def test_the_form_1_init_names_only_what_its_file_declares():
    init, k, src = scene()
    out, _ = li.translate_and_close(init, 'literals', k, src)
    declared = set(look_domain.declared_predicates(
        look_domain.read(lw1_domain.LW1_FILES['literals'])))
    assert {f[0] for f in out} - declared == set()


# ----- the planner's attribute and the ledger -----------------------------------

def test_the_knowledge_object_logs_one_line_and_one_ledger_row(tmp_path, capsys):
    from console import run_logger
    from sensing.belief import BeliefState
    init, k, _ = scene()
    b = BeliefState(['s1', 's2', 's3'], 'die')
    b.mark_sensed('s1', found=False)
    reg = SimpleNamespace(boxels={n: SimpleNamespace(id=n, boxel_type=t) for n, t in (
        ('s1', li.BoxelType.SHADOW), ('s2', li.BoxelType.SHADOW), ('s3', li.BoxelType.SHADOW),
        ('cup', li.BoxelType.OBJECT), ('f1', li.BoxelType.FREE_SPACE))})
    kn = li.Lw1Knowledge('literals', b, plan=7)
    run_logger.ledger_open(tmp_path)
    try:
        out = kn.translate(SimpleNamespace(registry=reg, tray_name=None), init)
    finally:
        run_logger.ledger_close()
    assert ('Kn_at', 'die', 's1') in out
    lines = [ln for ln in capsys.readouterr().out.splitlines() if '[lw1] init' in ln]
    assert len(lines) == 1 and 'plan 7 call 1' in lines[0]
    rows = [json.loads(ln) for ln in (tmp_path / 'ledger.jsonl').read_text(encoding='utf-8').splitlines()]
    rows = [r for r in rows if r['kind'] == 'lw1_init']
    assert len(rows) == 1 and rows[0]['plan_id'] == 7 and rows[0]['call'] == 1
    assert rows[0]['known_not_sources'][li.SEEN_EMPTY] == 1
    with pytest.raises(ValueError):
        li.Lw1Knowledge('off', b)


# ----- through the real builder path ------------------------------------------

from test_look_correspondence import _home  # noqa: E402
from test_look_views import world  # noqa: E402,F401  (fixture)


def _lw1_planner(world, form):
    from planning.pddlstream_planner import PDDLStreamPlanner
    import numpy as np
    from sensing.belief import BeliefState
    objects = {n: world.env.objects[n].object_id for n in ('occluder', 'die')}
    pl = PDDLStreamPlanner(
        world.reg, robot_id=world.robot, shadow_occluder_map={}, physics_client=world.cid,
        object_body_ids=objects, support_body_ids=frozenset(),
        camera_pos=np.array([0.5, 0.0, 1.0]), domain_file=lw1_domain.LW1_FILES[form])
    pl.m8_views = world.views
    pl.look_views = world.lv
    pl.look_on = True
    pl.goal_config = None
    pl.lw1_knowledge = li.Lw1Knowledge(form, BeliefState(['shadow_a'], 'blue'), plan=1)
    return pl


@pytest.mark.parametrize('form', FORMS)
def test_one_candidate_left_keeps_its_look_through_the_builder(world, form):
    """Brief 4, "candidates and views first": the hidden target `blue` has
    one candidate region, shadow_a; every other place is observed clear, so
    the closure concludes it known at shadow_a.  look_for and reveals for
    shadow_a are still in the init, and the init names only what the form's
    file declares (the builder's own check ran)."""
    pl = _lw1_planner(world, form)
    init = pl._build_init(['blue'], _home(), known_empty_shadows=[],
                          moved_occluders={}, observed_clear_regions=None)
    at, nat = knowledge(form, init)
    assert ('blue', 'shadow_a') in at
    assert ('look_for', 'blue', 'shadow_a') in init
    assert any(f[0] == 'reveals' and f[2] == 'shadow_a' for f in init)
    stats = pl.lw1_knowledge.calls[-1]
    assert stats['closure_concluded'] == [{'object': 'blue', 'place': 'shadow_a',
                                           'not_observed': []}]
    if form == 'literals':
        assert ('Place', 'shadow_a') in init and not [f for f in init if f[0] in (AT, KIF)]


@pytest.mark.parametrize('form', FORMS)
def test_every_place_known_not_is_logged_through_the_builder(world, form, capsys):
    """Finding A through PDDLStreamPlanner._build_init.  The one hidden
    region is parked after three strikes and handed over as known empty, so
    R's builder writes the Know-If fact and no look_for for the pair; the log
    line and the row of the plan call still name the target."""
    from sensing.belief import BeliefState
    pl = _lw1_planner(world, form)
    belief = BeliefState(['shadow_a'], 'blue')
    belief.mark_unresolved('shadow_a')
    pl.lw1_knowledge = li.Lw1Knowledge(form, belief, plan=1)
    init = pl._build_init(['blue'], _home(), known_empty_shadows=['shadow_a'],
                          moved_occluders={}, observed_clear_regions=None)
    assert not [f for f in init if f[0] == 'look_for' and f[1] == 'blue']
    at, nat = knowledge(form, init)
    assert ('blue', 'shadow_a') in nat and not [p for p in at if p[0] == 'blue']
    stats = pl.lw1_knowledge.calls[-1]
    assert stats['all_places_known_not'] == ['blue']
    assert stats['known_not_sources'][li.BLOCKED_THREE] == 1
    assert stats['no_note_places'] == NO_NOTE_NONE
    assert "every place known-not: ['blue']" in capsys.readouterr().out


def _by_name(facts):
    """The facts with every configuration named, sorted: two builds make
    their own configuration objects and shuffle the list."""
    return sorted(repr((f[0],) + tuple(getattr(x, 'name', x) for x in f[1:])) for f in facts)


def test_without_the_attribute_the_builder_is_arm_R(world):
    """With --lw1 off the planner has no attribute lw1_knowledge.  The
    builder's hook reads the attribute with getattr and tests it against
    None, so the init of a planner without the attribute and of one with the
    attribute set to None are the same facts; none of them names LW1's
    predicates."""
    from test_look_correspondence import _planner

    def build(pl):
        return pl._build_init(['blue'], _home(), known_empty_shadows=[],
                              moved_occluders={}, observed_clear_regions=None)
    pl = _planner(world)
    assert not hasattr(pl, 'lw1_knowledge')
    init = build(pl)
    pl_none = _planner(world)
    pl_none.lw1_knowledge = None
    assert _by_name(build(pl_none)) == _by_name(init)
    assert not [f for f in init if f[0] in ('K_at', 'Kn_at', 'Place')]
    assert ('obj_at_boxel', 'die', 'die') in init
