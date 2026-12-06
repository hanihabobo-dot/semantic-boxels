"""Plan A, step 4: the executor's part (acting/lw1_steps.py and its lines in
test_full_pipeline.py), tools/lw1_metrics.py and the gate G15L.

Build brief 7.5: the dispatcher has no `else`, so a step name without a
branch closes 'ok' unseen.  These tests therefore assert the log line, the
ledger row and the counter of the deduction steps, that look_none reaches the
look handler (through do_look, with look_none's own decision), and the
at-home tuple.  The dispatcher runs for real (test_full_pipeline.
dispatch_step) on a stand-in loop state, with the real ledger; only the
snapshot, the telemetry and the look handler's render are stood in for.

The fix round after review s3456 adds: a look_none whose planned region the
executor's assumed set does not hold (never look_none_ok); look_none through
the REAL look handler on the world of tests/test_look_views.py, with the
gates of tools/bridge_gates.py run on the rows the dispatcher wrote; the
action counts of tools/_bridge_campaign.py; tools/episode_metrics.py on a run
of an LW1 form beside a run of arm R, in both orders.

Its second part (REVIEW_fix_s3456, required change 1) adds the two cases of
design 7.2's rule that the plan's own region ?h alone cannot show: an assumed
set of two regions of which ?h is cleared and the other stays, and the target
found in a named region other than ?h.
"""
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from acting import lw1_steps  # noqa: E402
from console import run_logger  # noqa: E402
from sensing.look_action import LookResult  # noqa: E402


class Cfg:
    def __init__(self, name):
        self.name = name


@pytest.fixture
def tfp(monkeypatch):
    import test_full_pipeline as tfp
    monkeypatch.setattr(tfp.world_eye, 'snapshot', lambda *a, **k: None)
    monkeypatch.setattr(tfp.telemetry, 'phase', lambda *a, **k: None)
    return tfp


class Registry:
    def __init__(self, ids):
        self.ids = set(ids)

    def get_boxel(self, n):
        return SimpleNamespace(id=n) if n in self.ids else None


def _st(plan, init, registry):
    planner = SimpleNamespace(last_init=init, streams=SimpleNamespace(), m8_views=None,
                              look_views=None)
    setup = SimpleNamespace(planner=planner, registry=registry, belief=None, viz=None,
                            robot_id=0, support_body_ids=(), shadows=[], occluders=[],
                            shadow_occluder_map={}, boxel_centers={}, boxel_to_pybullet={},
                            object_body_ids={}, target_name='die', look_mode='boxel',
                            body_id_to_name={}, on_relations={}, lw1_form='literals',
                            pick_blockers=False)     # main 1cdbad8: a form runs with the switch off
    return SimpleNamespace(
        setup=setup, round=SimpleNamespace(plan=plan),
        counts=SimpleNamespace(plan_count=3, look_count=0, observe_strikes={}),
        strikes=SimpleNamespace(blocked_counts={}, blocked_giveup_shadows=set()),
        hand=SimpleNamespace(held_body_id=None), arm=SimpleNamespace(at_home_ok=True),
        opts=SimpleNamespace(gui=False))


def _ledger(tmp_path, fn):
    run_logger.ledger_open(tmp_path)
    try:
        out = fn()
    finally:
        run_logger.ledger_close()
    rows = [json.loads(ln) for ln in (tmp_path / 'ledger.jsonl').read_text(encoding='utf-8').splitlines()]
    return out, rows


# ----- the deduction steps --------------------------------------------------------

@pytest.mark.parametrize('name', lw1_steps.DEDUCE)
def test_a_deduction_step_is_logged_counted_and_closed_ok(tfp, tmp_path, capsys, name):
    plan = [(name, 'die', 's2')]
    st = _st(plan, [], Registry([]))
    before = lw1_steps.COUNTS[name]
    ended, rows = _ledger(tmp_path, lambda: tfp.dispatch_step(st, None, 0, plan[0]))
    assert not ended                                       # the plan goes on
    assert lw1_steps.COUNTS[name] == before + 1
    out = capsys.readouterr().out
    assert f"[lw1] deduction step (planned, not executed): {name}(die, s2)" in out
    ded = [r for r in rows if r['kind'] == 'lw1_deduction']
    assert len(ded) == 1 and ded[0]['action'] == name and ded[0]['args'] == ['die', 's2']
    ends = [r for r in rows if r['kind'] == 'step_end']
    assert [e['status'] for e in ends] == ['ok']
    assert st.arm.at_home_ok is True                       # the arm did not move


def test_the_at_home_tuple(tfp):
    """The at-home line (design 7.5 b) names look_none and both deduction
    steps; the dispatch tests above and below see the flag kept."""
    src = Path(tfp.__file__).read_text(encoding='utf-8')
    assert ("    if action_name not in ('sense', 'observe', 'look', 'look_none') + "
            "lw1_steps.DEDUCE:\n        st.arm.at_home_ok = False\n") in src


# ----- look_none ---------------------------------------------------------------------

def _init(q):
    return [('look_for', 'die', 's1'), ('look_for', 'die', 's2'), ('look_for', 'die', 's3'),
            ('reveals', q, 's1'), ('reveals', q, 's2'), ('reveals', q, 'cup'),
            ('K_at', 'cup', 'cup'),
            ('blocks_look_at', 'cup', 'cup', q, 's2'),
            ('blocks_look_at', 'cup', 'f1', q, 's1')]


def test_the_assumed_set_follows_the_plan_state():
    q = Cfg('qv')
    init = _init(q)
    plan = [('look_none', 'die', 's1', 'v', q)]
    # cup stands at cup and hides s2; s3 is not shown from qv
    assert lw1_steps.assumed_regions(init, plan, 0, 'die', 'qv') == ['s1']
    # the plan picks cup and puts it into f1 first: now s2 is clear, s1 hidden
    plan = [('pick', 'cup', 'cup', 'g', Cfg('qk')), ('place', 'cup', 'f1', 'g', Cfg('qk')),
            ('look_none', 'die', 's2', 'v', q)]
    assert lw1_steps.assumed_regions(init, plan, 2, 'die', 'qv') == ['s2']


def _look_none_through_dispatch(tfp, monkeypatch, tmp_path, result, left_after, before=()):
    """Dispatch `look_none(die, s1, v, q)` as the last step of a plan whose
    earlier steps are `before`.  Only the look_none is dispatched: the
    executor reads the steps before it from the plan (lw1_steps.believed_at)."""
    q = Cfg('qv')
    plan = list(before) + [('look_none', 'die', 's1', 'v', q)]
    i = len(plan) - 1
    reg = Registry(['s1', 's2', 'cup'])
    st = _st(plan, _init(q), reg)
    seen = {}

    def handler(**kw):
        seen['params'] = kw['action_params']
        seen['named'] = kw['named']
        seen['assumed'] = lw1_steps._CURRENT
        reg.ids -= set(left_after)          # the render clears these regions
        return result
    monkeypatch.setattr(tfp, 'handle_look_action', handler)
    ended, rows = _ledger(tmp_path, lambda: tfp.dispatch_step(st, None, i, plan[i]))
    return st, seen, ended, rows


def test_look_none_reaches_the_look_handler_and_goes_on(tfp, monkeypatch, tmp_path, capsys):
    res = LookResult(False, 'look_not_found')             # the handler's own verdict for it
    st, seen, ended, rows = _look_none_through_dispatch(tfp, monkeypatch, tmp_path, res, ['s1'])
    assert seen['params'][0] == 'die' and seen['assumed'] == ['s1']
    assert sorted(seen['named']) == ['cup', 's1', 's2']   # the reveals set, as for look
    assert not ended and st.counts.look_count == 1        # counted as a look
    assert st.arm.at_home_ok is True                       # a look does not move the arm
    assert lw1_steps._CURRENT is None
    lr = [r for r in rows if r['kind'] == 'look_result']
    assert lr[0]['reason'] == lw1_steps.LOOK_NONE_OK and lr[0]['continue_'] is True
    assert [r['reason'] for r in rows if r['kind'] == 'lw1_look_none'] == ['look_none_ok']
    assert [e['status'] for e in rows if e['kind'] == 'step_end'] == ['ok']
    assert '[lw1] look_none: assumed' in capsys.readouterr().out


def test_look_none_that_sees_the_target_ends_the_plan(tfp, monkeypatch, tmp_path):
    res = LookResult(False, 'look_not_found', found_in='s1')
    _st_, _seen, ended, rows = _look_none_through_dispatch(tfp, monkeypatch, tmp_path, res, [])
    assert ended
    assert [r['reason'] for r in rows if r['kind'] == 'look_result'] == ['look_none_found']
    assert [e['status'] for e in rows if e['kind'] == 'step_end'] == ['look_outcome']


def test_look_none_with_a_region_left_ends_the_plan(tfp, monkeypatch, tmp_path):
    res = LookResult(False, 'look_blocked', blocked=['s1'])
    _st_, _seen, ended, rows = _look_none_through_dispatch(tfp, monkeypatch, tmp_path, res, [])
    assert ended
    assert [r['reason'] for r in rows if r['kind'] == 'look_result'] == ['look_none_blocked']


def test_look_none_with_another_assumed_region_left_ends_the_plan(tfp, monkeypatch, tmp_path):
    """REVIEW_fix_s3456, required change 1 a (design 7.2: EVERY region of the
    assumed set left the registry).  The plan takes the cup away before it
    looks, so the assumed set at the look is two regions: s1, the plan's own
    ?h, and s2.  The render clears s1 alone; s2 stays in the registry.  The
    plan ends, although the plan's own region was cleared.  (judge does not
    read the handler's reason, only found_in and the registry.)"""
    before = [('pick', 'cup', 'cup', 'g', Cfg('qk')), ('place', 'cup', 'f2', 'g', Cfg('qk'))]
    res = LookResult(False, 'look_blocked', blocked=['s2'])
    _st_, seen, ended, rows = _look_none_through_dispatch(tfp, monkeypatch, tmp_path, res, ['s1'],
                                                         before=before)
    assert seen['assumed'] == ['s1', 's2']
    assert ended
    assert [r['reason'] for r in rows if r['kind'] == 'look_result'] == ['look_none_blocked']
    assert [(e['step'], e['status']) for e in rows if e['kind'] == 'step_end'] == \
        [(3, 'look_outcome')]
    (row,) = [r for r in rows if r['kind'] == 'lw1_look_none']
    assert (row['assumed'], row['planned'], row['left']) == (['s1', 's2'], 's1', ['s2'])
    assert row['reason'] == 'look_none_blocked'


def test_look_none_that_sees_the_target_in_another_region_ends_the_plan(tfp, monkeypatch,
                                                                       tmp_path):
    """REVIEW_fix_s3456, required change 1 b (design 7.2: the target found in
    NO region).  The assumed set is the plan's own region s1 alone and the
    render clears it, but the handler found the target in s2, a named region
    that is not ?h.  A sighting in any region ends the plan."""
    res = LookResult(False, 'look_not_found', found_in='s2')
    _st_, seen, ended, rows = _look_none_through_dispatch(tfp, monkeypatch, tmp_path, res, ['s1'])
    assert seen['assumed'] == ['s1']
    assert ended
    assert [r['reason'] for r in rows if r['kind'] == 'look_result'] == ['look_none_found']
    assert [e['status'] for e in rows if e['kind'] == 'step_end'] == ['look_outcome']
    (row,) = [r for r in rows if r['kind'] == 'lw1_look_none']
    assert (row['assumed'], row['planned'], row['left'], row['found_in']) == \
        (['s1'], 's1', [], 's2')
    assert row['reason'] == 'look_none_found'


def test_look_none_that_registered_a_body_ends_the_plan_by_R_rule(tfp, monkeypatch, tmp_path):
    res = LookResult(False, 'look_not_found', registered=['mug'])
    _st_, _seen, ended, rows = _look_none_through_dispatch(tfp, monkeypatch, tmp_path, res, ['s1'])
    assert ended
    assert [e['status'] for e in rows if e['kind'] == 'step_end'] == ['look_outcome']


def test_a_stale_look_none_stays_the_handler_s(tfp, monkeypatch, tmp_path):
    res = LookResult(False, 'look_stale_precondition', stale='the hand is not empty')
    _st_, _seen, ended, rows = _look_none_through_dispatch(tfp, monkeypatch, tmp_path, res, [])
    assert ended
    assert [e['status'] for e in rows if e['kind'] == 'step_end'] == ['stale_precondition']
    assert not [r for r in rows if r['kind'] == 'lw1_look_none']


def test_a_look_is_judged_by_the_handler_alone():
    res = LookResult(False, 'look_not_found')
    assert lw1_steps._CURRENT is None
    assert lw1_steps.judge(res, Registry([])) is res and res.reason == 'look_not_found'


def test_a_look_none_whose_region_is_not_assumed_ends_as_a_stale_look(tfp, monkeypatch, tmp_path,
                                                                    capsys):
    """Review s3456, optional 1.  The plan's region s3 is a candidate but the
    executor's assumed set does not hold it (no reveals fact for it from qv),
    so the executor's reading of the plan's state is not the planner's.  The
    render clears the one assumed region, s1, and finds nothing: without the
    rule this is look_none_ok and the plan goes on.  It ends the way a stale
    look ends, with the handler's reason and no new one, and the deduction
    step after it is never dispatched."""
    q = Cfg('qv')
    plan = [('look_none', 'die', 's3', 'v', q), ('deduce_at_by_elimination', 'die', 's2')]
    reg = Registry(['s1', 's2', 's3', 'cup'])
    st = _st(plan, _init(q), reg)

    def handler(**kw):
        reg.ids -= {'s1'}
        return LookResult(False, 'look_not_found')
    monkeypatch.setattr(tfp, 'handle_look_action', handler)

    def run():
        for i, action in enumerate(plan):
            if tfp.dispatch_step(st, None, i, action):
                return i
    before = lw1_steps.COUNTS['deduce_at_by_elimination']
    ended_at, rows = _ledger(tmp_path, run)
    assert ended_at == 0
    assert lw1_steps.COUNTS['deduce_at_by_elimination'] == before
    assert [(r['step'], r['status']) for r in rows if r['kind'] == 'step_end'] == \
        [(1, 'stale_precondition')]
    (lr,) = [r for r in rows if r['kind'] == 'look_result']
    assert lr['reason'] == 'look_stale_precondition' and lr['continue_'] is False
    (row,) = [r for r in rows if r['kind'] == 'lw1_look_none']
    assert row['reason'] == 'look_stale_precondition'
    assert row['assumed'] == ['s1'] and row['planned'] == 's3'
    out = capsys.readouterr().out
    assert out.count("[lw1] look_none: stale precondition: the executor's assumed set ['s1'] "
                     "does not hold the plan's region s3") == 1
    assert 'look_none_ok' not in out and lw1_steps._CURRENT is None and lw1_steps._PLANNED is None


# ----- look_none through the REAL look handler, and the gates on its rows ----------------
# (review s3456, required change 3).  The world of tests/test_look_views.py: our Panda, an
# occluder, the hidden region shadow_a behind it, no episode.  Nothing of the look is stood
# in for: the planner's own look facts (LookViews.facts), the arm at a configuration that
# reveals shadow_a, sensing.look_action.handle_look_action with its one wrist render, the
# real registry and belief, the real dispatcher and ledger.  Stood in for: the snapshot and
# the telemetry (the fixture tfp) and monitor rule M-1 (the fixture m1_calls of
# tests/test_look_correspondence.py: this world's plane and robot have no boxel, so M-1
# would register them).

from test_look_correspondence import _add_body, _home, m1_calls  # noqa: E402,F401  (fixture)
from test_look_views import _boxel, world  # noqa: E402,F401  (fixture)


def _tool(name):
    import importlib.util
    spec = importlib.util.spec_from_file_location(name, ROOT / 'tools' / f'{name}.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _real_look_none(tfp, world, run_dir, blue_xy):
    """A plan `look_none(blue, shadow_a, v, q)` then
    `deduce_at_by_elimination(blue, shadow_b)`, dispatched as the loop
    dispatches a plan, with the body `blue` at `blue_xy`.  shadow_b is the
    target's other candidate, far from the view and not revealed from q.
    Returns (loop state, index of the step the plan ended at or None, the
    ledger's rows)."""
    from sensing.belief import BeliefState
    from world.boxel_data import BoxelType
    reg = world.reg
    reg.add_boxel(_boxel('shadow_b', BoxelType.SHADOW, [0.9, 0.9, 0.0], [0.95, 0.95, 0.05]))
    facts, _ = world.lv.facts(reg, [reg.get_boxel('shadow_a')], [], _home())
    q = next(f[1] for f in facts if f[0] == 'reveals' and f[2] == 'shadow_a')
    v = next(f[2] for f in facts if f[0] == 'config_for_boxel' and f[1] is q)
    world.views._set_arm(q.joint_positions)
    _add_body(world, 'blue', blue_xy)
    init = list(facts) + [('look_for', 'blue', 'shadow_a'), ('look_for', 'blue', 'shadow_b')]
    plan = [('look_none', 'blue', 'shadow_a', v, q),
            ('deduce_at_by_elimination', 'blue', 'shadow_b')]
    planner = SimpleNamespace(last_init=init, m8_views=None, look_views=None,
                              streams=SimpleNamespace(GRASP_MAX_SPAN=0.076,
                                                      GRASP_SQUARE_TOL=0.005))
    setup = SimpleNamespace(
        planner=planner, registry=reg, belief=BeliefState(['shadow_a', 'shadow_b'], 'blue'),
        viz=None, robot_id=world.robot, support_body_ids=frozenset(),
        shadows=['shadow_a', 'shadow_b'], occluders=['occluder', 'die'],
        shadow_occluder_map={'shadow_a': ['occluder']},
        boxel_centers={b.id: b.center for b in reg.boxels.values()}, boxel_to_pybullet={},
        object_body_ids={}, target_name='blue', look_mode='boxel', body_id_to_name={},
        on_relations={}, lw1_form='literals',
        pick_blockers=False)     # main 1cdbad8: a form runs with the switch off
    st = SimpleNamespace(
        setup=setup, round=SimpleNamespace(plan=plan),
        counts=SimpleNamespace(plan_count=3, look_count=0, observe_strikes={}),
        strikes=SimpleNamespace(blocked_counts={}, blocked_giveup_shadows=set()),
        hand=SimpleNamespace(held_body_id=None), arm=SimpleNamespace(at_home_ok=True),
        opts=SimpleNamespace(gui=False))

    def run():
        # the plan row as the loop writes it, then the loop's own for and its closing call
        run_logger.ledger_event('plan', plan_id=3, call='mission',
                                actions=run_logger.ledger_plan(plan), plan_obj=id(plan))
        ended_at = None
        for i, action in enumerate(plan):
            if tfp.dispatch_step(st, world.env, i, action):
                ended_at = i
                break
        run_logger.dispatch_end('unlabelled')
        return ended_at
    run_dir.mkdir()
    ended_at, rows = _ledger(run_dir, run)
    return st, ended_at, rows


def _gates(run_dir):
    bg = _tool('bridge_gates')
    rep = bg.Report()
    bg.run_ledger(rep, str(run_dir), 'on')
    return {g: (s, msg) for g, s, msg in rep.rows}


def test_look_none_through_the_real_handler_sees_nothing_and_the_plan_goes_on(
        tfp, world, m1_calls, tmp_path, capsys):
    before = lw1_steps.COUNTS['deduce_at_by_elimination']
    st, ended_at, rows = _real_look_none(tfp, world, tmp_path / 'run', (0.33, -0.25))  # out of view
    assert ended_at is None                                # the plan went on to its end
    assert world.reg.get_boxel('shadow_a') is None         # the render cleared it: gone
    assert world.reg.get_boxel('shadow_b') is not None     # not in view: untouched
    assert st.setup.belief.shadow_status['shadow_a'] != 'unknown'
    assert len(m1_calls) == 1                              # one render, M-1 once
    (lr,) = [r for r in rows if r['kind'] == 'look_result']
    assert lr['reason'] == 'look_none_ok' and lr['continue_'] is True
    assert lr['outcomes'] == {'shadow_a': 'clear_but_empty'} and lr['found_in'] is None
    (row,) = [r for r in rows if r['kind'] == 'lw1_look_none']
    assert (row['reason'], row['assumed'], row['planned'], row['left']) == \
        ('look_none_ok', ['shadow_a'], 'shadow_a', [])
    assert [(r['step'], r['status']) for r in rows if r['kind'] == 'step_end'] == \
        [(1, 'ok'), (2, 'ok')]
    assert lw1_steps.COUNTS['deduce_at_by_elimination'] == before + 1
    assert [r['args'] for r in rows if r['kind'] == 'lw1_deduction'] == [['blue', 'shadow_b']]
    assert st.counts.look_count == 1 and st.arm.at_home_ok is True
    out = capsys.readouterr().out
    assert 'look shadow_a: clear_but_empty' in out          # the handler's own line
    assert "[lw1] look_none: assumed ['shadow_a'], still in the registry [], found in None" in out

    # required change 3 b: the gates on the rows the dispatcher wrote
    g = _gates(tmp_path / 'run')
    assert g['ledger'][0] == 'PASS'
    assert g['G3'] == ('PASS', '2 steps over 1 plans, all as planned; 0 labelled early ends')
    assert g['G5'][0] == 'PASS' and 'planned_look_render' in g['G5'][1]
    assert g['G15L'] == ('PASS', '1 looks, each with its named set and its result')
    # the same ledger without the step's look_result row: G15L fails, G3 does not
    cut = tmp_path / 'cut'
    cut.mkdir()
    (cut / 'ledger.jsonl').write_text(
        '\n'.join(json.dumps(r) for r in rows if r['kind'] != 'look_result'), encoding='utf-8')
    g = _gates(cut)
    assert g['G15L'][0] == 'FAIL' and 'plan 3 step 1' in g['G15L'][1]
    assert g['G3'][0] == 'PASS'


def test_look_none_through_the_real_handler_sees_the_target_and_the_plan_ends(
        tfp, world, m1_calls, tmp_path, capsys):
    before = lw1_steps.COUNTS['deduce_at_by_elimination']
    st, ended_at, rows = _real_look_none(tfp, world, tmp_path / 'run', (0.21, 0.0))   # in shadow_a
    assert ended_at == 0                                   # the plan ended at the look
    assert world.reg.get_boxel('shadow_a') is not None     # the region with the target stays
    assert world.reg.get_boxel('blue') is not None         # the handler registered the target
    (lr,) = [r for r in rows if r['kind'] == 'look_result']
    assert lr['reason'] == 'look_none_found' and lr['continue_'] is False
    assert lr['found_in'] == 'shadow_a' and lr['outcomes'] == {'shadow_a': 'found_target'}
    assert [r['reason'] for r in rows if r['kind'] == 'lw1_look_none'] == ['look_none_found']
    assert [(r['step'], r['status']) for r in rows if r['kind'] == 'step_end'] == \
        [(1, 'look_outcome')]
    assert lw1_steps.COUNTS['deduce_at_by_elimination'] == before      # never dispatched
    assert not [r for r in rows if r['kind'] == 'lw1_deduction']
    g = _gates(tmp_path / 'run')
    assert g['G3'] == ('PASS', '1 steps over 1 plans, all as planned; 1 labelled early ends')
    assert g['G5'][0] == 'PASS' and g['G15L'][0] == 'PASS'


# ----- the metrics and G15L -------------------------------------------------------------

def test_the_metrics_count_deduction_steps_apart(tmp_path):
    import importlib.util
    spec = importlib.util.spec_from_file_location('episode_metrics', ROOT / 'tools' / 'episode_metrics.py')
    em = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(em)
    rows = [{'kind': 'ledger_open', 't': 0.0},
            {'kind': 'plan', 'plan_id': 1, 't': 1.0,
             'actions': [['move', 'q0', 'qv', 'b', 't'], ['look_none', 'die', 's1', 'v', 'qv'],
                         ['deduce_at_by_elimination', 'die', 's2'], ['move', 'qv', 'qk', 'b', 't'],
                         ['pick', 'die', 's2', 'g', 'qk']]},
            {'kind': 'lw1_init', 'plan_id': 1, 'call': 1, 'facts_in': 10, 'facts_out': 12,
             'closure_known_at_by_elimination': 0, 'closure_known_not_by_exclusion': 2,
             'closure_conflicts': [], 'closure_concluded': [], 'known_not_sources': {}}]
    names = ['move', 'look_none', 'deduce_at_by_elimination', 'move', 'pick']
    for k, n in enumerate(names, 1):
        rows += [{'kind': 'step', 'plan': 1, 'step': k, 'action': n, 't': 2.0 + k, 'args': ['', '', '']},
                 {'kind': 'step_end', 'plan': 1, 'step': k, 'status': 'ok', 't': 2.5 + k}]
    rows += [{'kind': 'lw1_deduction', 'plan_id': 1, 'step': 3},
             {'kind': 'lw1_look_none', 'reason': 'look_none_ok'},
             {'kind': 'ledger_close', 't': 9.0}]
    (tmp_path / 'ledger.jsonl').write_text('\n'.join(json.dumps(r) for r in rows), encoding='utf-8')
    m = em.metrics(str(tmp_path))
    assert m['steps'] == 4                                  # the deduction step is no action
    assert m['deduction steps in plans'] == 1 and m['deduction steps dispatched'] == 1
    assert m['picks resting on a deduction step'] == 1
    assert m['plan lengths without deduction steps'] == [4]
    assert m['looks'] == 1 and m['look_nones'] == 1
    assert m['look_none outcomes'] == 'look_none_ok x1'
    assert m['closure per plan call'][0]['facts_out'] == 12
    assert 'deductions' not in m


def test_the_metrics_of_arm_R_get_no_lw1_key(tmp_path):
    import importlib.util
    spec = importlib.util.spec_from_file_location('episode_metrics', ROOT / 'tools' / 'episode_metrics.py')
    em = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(em)
    rows = [{'kind': 'ledger_open', 't': 0.0}, {'kind': 'ledger_close', 't': 1.0}]
    (tmp_path / 'ledger.jsonl').write_text('\n'.join(json.dumps(r) for r in rows), encoding='utf-8')
    m = em.metrics(str(tmp_path))
    assert not [k for k in m if 'deduction' in k or 'look_none' in k or 'closure' in k]


def test_G15L_takes_look_none():
    src = (ROOT / 'tools' / 'bridge_gates.py').read_text(encoding='utf-8')
    assert "look_steps = [s for s in steps if s['action'] in ('look', 'look_none')]" in src


# ----- the campaign's action counts (review s3456, required change 2) --------------------

def _step_rows(names, plan=1):
    rows = []
    for k, n in enumerate(names, 1):
        rows += [{'kind': 'step', 'plan': plan, 'step': k, 'action': n, 't': 2.0 + k,
                  'args': ['', '', '']},
                 {'kind': 'step_end', 'plan': plan, 'step': k, 'status': 'ok', 't': 2.5 + k}]
    return rows


def test_the_campaign_counts_leave_the_deduction_steps_out():
    """tools/_bridge_campaign.ledger_stats feeds the table rows
    t4_macro_actions_success and t4_dispatched_success of
    tools/_bridge_report.py.  A plan of an LW1 form with deduction steps
    counts the actions of the same physical plan without them."""
    bc = _tool('_bridge_campaign')
    lw1 = ['move', 'look_none', 'deduce_at_by_elimination', 'move', 'pick',
           'deduce_not_elsewhere', 'move']
    physical = [n for n in lw1 if n not in lw1_steps.DEDUCE]
    s = bc.ledger_stats(_step_rows(lw1))
    assert s['n_dispatched'] == 5 and s['n_macro_actions'] == 2      # look_none and pick
    assert len(s['actions']) == 7          # the list of what was dispatched keeps every step
    p = bc.ledger_stats(_step_rows(physical))
    assert (p['n_dispatched'], p['n_macro_actions']) == (s['n_dispatched'], s['n_macro_actions'])
    # arm R's names: the counts are what they were (every step; every step but a move)
    arm_r = ['move', 'look', 'move', 'pick', 'move', 'place', 'move', 'sense', 'observe', 'stack']
    r = bc.ledger_stats(_step_rows(arm_r))
    assert r['n_dispatched'] == len(arm_r)
    assert r['n_macro_actions'] == sum(1 for n in arm_r if n != 'move')


# ----- episode_metrics on a form beside arm R (review s3456, required change 4) ----------

def _run_dir(tmp_path, name, rows):
    d = tmp_path / name
    d.mkdir()
    (d / 'ledger.jsonl').write_text('\n'.join(json.dumps(r) for r in rows), encoding='utf-8')
    return str(d)


def _two_runs(tmp_path):
    """A hand-made ledger of an LW1 form and one of arm R."""
    lw1 = ([{'kind': 'ledger_open', 't': 0.0},
            {'kind': 'plan', 'plan_id': 1, 't': 1.0,
             'actions': [['move', 'q0', 'qv', 'b', 't'], ['look_none', 'die', 's1', 'v', 'qv'],
                         ['deduce_at_by_elimination', 'die', 's2'], ['pick', 'die', 's2', 'g', 'qk']]},
            {'kind': 'lw1_init', 'plan_id': 1, 'call': 1, 'facts_in': 10, 'facts_out': 12,
             'closure_known_at_by_elimination': 1, 'closure_known_not_by_exclusion': 2,
             'closure_conflicts': [],
             'closure_concluded': [{'object': 'die', 'place': 's2', 'not_observed': ['suspended']}],
             'known_not_sources': {'seen_empty': 1, 'suspended': 1, 'unattributed': 0}}]
           + _step_rows(['move', 'look_none', 'deduce_at_by_elimination', 'pick'])
           + [{'kind': 'lw1_deduction', 'plan_id': 1, 'step': 3},
              {'kind': 'lw1_look_none', 'reason': 'look_none_ok'},
              {'kind': 'ledger_close', 't': 9.0}])
    arm_r = ([{'kind': 'ledger_open', 't': 0.0},
              {'kind': 'plan', 'plan_id': 1, 't': 1.0,
               'actions': [['move', 'q0', 'qv', 'b', 't'], ['look', 'die', 's1', 'v', 'qv'],
                           ['pick', 'die', 's1', 'g', 'qk']]}]
             + _step_rows(['move', 'look', 'pick'])
             + [{'kind': 'ledger_close', 't': 8.0}])
    return _run_dir(tmp_path, 'run_form', lw1), _run_dir(tmp_path, 'run_armR', arm_r)


def _table(out, ms):
    """(header, {metric: its cells as text}, the lines under the table) of
    what episode_metrics.main printed for the runs with the metrics `ms`."""
    lines = out.splitlines()
    head, body = lines[0], lines[1:]
    width = max(len(k) for m in ms for k in m if k != 'closure per plan call')
    rows, under = {}, []
    for k, ln in enumerate(body):
        if ln.startswith('closure per plan call, '):
            under = body[k:]
            break
        rows[ln[:width].rstrip()] = ln[width:]
    return head, rows, under


@pytest.mark.parametrize('order', ['form first', 'arm R first'])
def test_a_form_beside_arm_R_prints_one_column_per_run(tmp_path, capsys, order):
    em = _tool('episode_metrics')
    form, arm_r = _two_runs(tmp_path)
    runs = [form, arm_r] if order == 'form first' else [arm_r, form]
    ms = [em.metrics(r) for r in runs]
    plan_a = [k for k in em.metrics(form) if k not in em.metrics(arm_r)]
    assert 'deduction steps in plans' in plan_a and 'closure per plan call' in plan_a
    em.main(runs)                                           # no KeyError
    head, rows, under = _table(capsys.readouterr().out, ms)
    assert head.split() == ['metric'] + [m['run'] for m in ms] + ['last', 'vs', 'first']
    # no dropped row: every key of either run but the run's name and the
    # closure's list, the first run's keys first
    want = []
    for m in ms:
        want += [k for k in m if k not in want and k not in ('run', 'closure per plan call')]
    assert list(rows) == want
    i_form = runs.index(form)
    for k in plan_a:
        if k == 'closure per plan call':
            continue
        cells = rows[k].split('  ')
        cells = [c.strip() for c in cells if c.strip()]
        assert cells[1 - i_form] == '-', (k, cells)         # arm R's column
        assert cells[i_form] != '-' or em.metrics(form)[k] is None, (k, cells)
    assert rows['deduction steps in plans'].split() == (['1', '-'] if i_form == 0 else ['-', '1'])
    assert rows['steps'].split()[:2] == (['3', '3'])        # the deduction step is no action
    # optional 5: the closure's list is under the table, one line per plan call
    assert under == [
        'closure per plan call, run_form:',
        "  plan 1 call 1: 10 facts in, 12 out; 1 known-at by elimination, 2 known-not by "
        "exclusion, 0 conflicts; resting on a source nobody observed: die at s2 (suspended); "
        "known-not sources {'seen_empty': 1, 'suspended': 1}"]


def test_runs_of_arm_R_alone_print_arm_R_table(tmp_path, capsys):
    """One run of arm R, and two of them: the keys of the first run in its
    order, no Plan A row, nothing under the table (what the tool printed
    before the fix round)."""
    em = _tool('episode_metrics')
    _form, arm_r = _two_runs(tmp_path)
    m = em.metrics(arm_r)
    for runs in ([arm_r], [arm_r, arm_r]):
        em.main(runs)
        out = capsys.readouterr().out
        head, rows, under = _table(out, [m])
        assert head.split()[:2] == ['metric', 'run_armR']
        assert list(rows) == [k for k in m if k != 'run'] and under == []
        assert 'deduction' not in out and 'closure' not in out and 'look_none' not in out


# ----- the console (review s3456, optional 6) ---------------------------------------------

def _console():
    """The console's two real halves (ConsoleNarration decides the words and
    keeps the counts, ConsoleScreen chooses the drawing) on an object that
    draws nothing and takes over no terminal.  _step_begin and _step_end are
    called directly: on_ledger_event swallows every error."""
    from console.console_narration import ConsoleNarration
    from console.console_phrases import describe_step
    from console.console_screen import ConsoleScreen

    class Quiet(ConsoleNarration, ConsoleScreen):
        def __init__(self):
            self._task = None
            self._plan_len = {}
            self._dispatched = self._completed = self._failed = 0
            self._step = None
            self._reasons = []
            self._sense_text = self._observe_text = None
            self._holding = None
            self.sprites = []

        def g(self, key):
            return ''

        def _tw(self, name, *args):
            return None

        def _describe(self, action, args):
            return describe_step(action, args)

        def _start_live(self, kind, head, info, sprite=None):
            self.sprites.append(sprite)

        def _end_live(self, completion=None):
            pass

        def _music(self, *a):
            pass

        def _sfx(self, *a):
            pass

        def _say(self, *a, **k):
            pass
    return Quiet()


_STEP_ARGS = {'move': ['cfg:q0', 'cfg:q1', 'free_001', 'Trajectory@1'],
              'look': ['die', 's1', 'free_001', 'cfg:q1'],
              'look_none': ['die', 's1', 'free_001', 'cfg:q1'],
              'pick': ['die', 's2', 'Grasp@1', 'cfg:q2'],
              'place': ['cup', 'free_002', 'Grasp@2', 'cfg:q3'],
              'place_hiding': ['cup', 'free_002', 'Grasp@2', 'cfg:q3'],
              'stack': ['cup', 'mug', 'Grasp@2', 'cfg:q3'],
              'sense': ['die', 's1', 'cfg:q1'], 'observe': ['cup', 'cfg:q1'],
              'deduce_at_by_elimination': ['die', 's2'], 'deduce_not_elsewhere': ['die', 's2']}


def _play(con, names, statuses=None):
    for k, n in enumerate(names, 1):
        con._step_begin({'plan': 1, 'step': k, 'action': n, 'args': _STEP_ARGS[n], 't': float(k)})
        con._step_end({'plan': 1, 'step': k, 't': k + 0.5,
                       'status': (statuses or {}).get(k, 'ok')})


def test_the_console_draws_a_deduction_step_as_itself_and_does_not_count_it():
    from console import console_art
    assert 'think' in console_art.SPRITES                   # the drawing exists in the art
    con = _console()
    _play(con, ['move', 'look_none', 'deduce_at_by_elimination', 'pick', 'deduce_not_elsewhere'])
    assert con.sprites == ['move', 'sense', 'think', 'pick', 'think']  # not a move
    assert (con._dispatched, con._completed, con._failed) == (3, 3, 0)
    assert con._holding == 'die'                            # the pick after the deduction step


def test_the_console_draws_and_counts_arm_R_steps_as_before():
    """Arm R's eight action names: each is one step in the counts, and the
    drawing of each is the one the console's table gives (a `look` draws the
    sense picture, the launcher's rule; on the base it fell to 'move')."""
    con = _console()
    names = ['move', 'look', 'pick', 'place', 'place_hiding', 'stack', 'sense', 'observe']
    _play(con, names, statuses={3: 'pick_failure', 6: 'stack_failure'})
    assert con.sprites == ['move', 'sense', 'pick', 'place', 'hide', 'stack', 'sense', 'observe']
    assert (con._dispatched, con._completed, con._failed) == (8, 6, 2)
