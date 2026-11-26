"""Plan A, step 4: the executor's part (acting/lw1_steps.py and its lines in
test_full_pipeline.py), tools/lw1_metrics.py and the gate G15L.

Build brief 7.5: the dispatcher has no `else`, so a step name without a
branch closes 'ok' unseen.  These tests therefore assert the log line, the
ledger row and the counter of the deduction steps, that look_none reaches the
look handler (through do_look, with look_none's own decision), and the
at-home tuple.  The dispatcher runs for real (test_full_pipeline.
dispatch_step) on a stand-in loop state, with the real ledger; only the
snapshot, the telemetry and the look handler's render are stood in for.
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
                            body_id_to_name={}, on_relations={}, lw1_form='literals')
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


def _look_none_through_dispatch(tfp, monkeypatch, tmp_path, result, left_after):
    q = Cfg('qv')
    plan = [('look_none', 'die', 's1', 'v', q)]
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
    ended, rows = _ledger(tmp_path, lambda: tfp.dispatch_step(st, None, 0, plan[0]))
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
