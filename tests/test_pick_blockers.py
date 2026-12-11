"""Part A of tracks/shadows/PLAN_BLOCKED_PICK.md (--pick-blockers, off by
default): a pick is blocked while a body stands in the hand's way down, and a
plan that needs the pick moves the body first.

1. The switch: the parser, the run record, the ledger's domain row, the
   domain each choice loads, G10 and G10r, and the generator.
2. The domain: the generated file is the boxel look's text plus exactly the
   delta (planning/pick_domain.py), and PDDLStream plans with it (toy
   problems with dummy streams, as tests/test_look_domain.py has them;
   skipped while FastDownward is not built).
3. The hand test in a plan twin of our own (a DIRECT client with
   pybullet_data's Panda, every body where its box is): a block 5, 15, 25 and
   40 mm from the target, along and across the grip, as tall as the target
   and as tall as a hiding block; the facts in the cases the plan names; the
   twin put back.
4. The same descents in an executing world of their own, with gravity and
   motors, as execute_pick moves the arm (marked simulator): wherever the
   real hand touches the block, or pushes it 3 mm or more, the twin test says
   blocked.
5. The loop and the outcome: a look that registers the target counts it with
   the switch on; a no-plan that a blocked pick explains ends as
   pick_blocked, with one sentence that names the blocker.
"""
import argparse
import ast
import contextlib
import importlib.util
import json
import math
import os
import random
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pybullet as p
import pybullet_data
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import pipeline_args  # noqa: E402
from acting import robot_utils  # noqa: E402
from acting import slip_fixes  # noqa: E402
from console import run_logger  # noqa: E402
from planning import look_domain  # noqa: E402
from planning import lw1_domain  # noqa: E402  (the loaded-domain check reads the LW1 form too)
from planning import m8_domain  # noqa: E402
from planning import pick_blockers  # noqa: E402
from planning import pick_domain  # noqa: E402
from planning.streams import BoxelStreams, Grasp  # noqa: E402
from sensing import look_action  # noqa: E402
from sensing import pose_belief  # noqa: E402
from sensing.belief import BeliefState  # noqa: E402
from sensing.look_views import LOOK_OBJECT_GROW_MAX_M  # noqa: E402
from world.boxel_data import BoxelData, BoxelRegistry, BoxelType  # noqa: E402
from world import uniform_grid  # noqa: E402  (the loaded-domain check reads --grid-scope too)
from test_look_views import world  # noqa: E402,F401  (fixture)
from test_look_correspondence import (_Loop, _add_body, _home, _known,  # noqa: E402
                                      _look_setup, m1_calls)  # noqa: F401  (fixture)
from test_bridge_corridor_passthrough import _driver, _pipeline_argv  # noqa: E402

PICK_TEXT = look_domain.read(look_domain.PICKBLOCK_FILE)
LOOK_TEXT = look_domain.read(look_domain.GENERATED_FILE)
STREAM_TEXT = (ROOT / 'pddl' / 'stream.pddl').read_text(encoding='utf-8')

BASE = (-0.4, 0.0)                    # the Panda's base, as the other twin tests have it
TARGET_XY = (0.10, 0.0)               # 0.5 m in front of the base
TARGET_HALF = (0.02, 0.02, 0.02)      # a 40 mm cube
LOW_HALF = (0.025, 0.025, 0.02)       # a block as tall as the target
TALL_HALF = (0.025, 0.025, 0.06)      # a block as tall as a hiding block (120 mm)
RADIUS = 0.002                        # every body's pose radius here: 4 mm for two
GAPS = (0.005, 0.015, 0.025, 0.040)   # the plan's distances, face to face
DIRECTIONS = ('along', 'across')      # the block along the grip (the pinch axis) or across it
HEIGHTS = ('low', 'tall')
CASES = [(d, h, g) for d in DIRECTIONS for h in HEIGHTS for g in GAPS]
CASE_IDS = [f'{d}-{h}-{round(g * 1000)}mm' for d, h, g in CASES]
PUSH_M = 0.003                        # the smallest push the plan counts


def _function(path, name):
    """The source text of a repository file and its one function ``name``."""
    text = (ROOT / path).read_text(encoding='utf-8')
    (fn,) = [n for n in ast.walk(ast.parse(text))
             if isinstance(n, ast.FunctionDef) and n.name == name]
    return text, fn


def _compiled(path, name, names):
    """The function ``name`` of a repository file, compiled alone and run
    with ``names`` as its globals."""
    _text, fn = _function(path, name)
    exec(compile(ast.Module(body=[fn], type_ignores=[]), str(ROOT / path), 'exec'), names)
    return names[name]


def _bridge_gates():
    sys.path.insert(0, str(ROOT / 'tools'))
    import bridge_gates
    return bridge_gates


# ----- 1. the switch -----------------------------------------------------------

def test_the_switch_is_off_by_default_with_every_look():
    """Hani, 6 Dec 2026: "blocked pick off on main".  A plain start (the
    boxel look) and the reference look (centred) both have it off."""
    assert pipeline_args.parse_pipeline_args(['--no-gui']).pick_blockers == 'off'
    assert pipeline_args.parse_pipeline_args(['--no-gui', '--look', 'centred']).pick_blockers == 'off'


@pytest.mark.parametrize('look', ['boxel', 'on'])
def test_the_switch_is_off_by_default_with_the_boxel_look(look):
    assert pipeline_args.parse_pipeline_args(['--no-gui', '--look', look]).pick_blockers == 'off'
    assert pipeline_args.parse_pipeline_args(
        ['--no-gui', '--look', look, '--pick-blockers', 'off']).pick_blockers == 'off'


@pytest.mark.parametrize('look', ['boxel', 'on'])
def test_on_takes_the_boxel_look(look):
    args = pipeline_args.parse_pipeline_args(['--no-gui', '--look', look, '--pick-blockers', 'on'])
    assert args.pick_blockers == 'on'


@pytest.mark.parametrize('look', ['centred'])
def test_on_without_the_boxel_look_is_refused_with_a_sentence(look, capsys):
    with pytest.raises(SystemExit):
        pipeline_args.parse_pipeline_args(['--no-gui', '--look', look, '--pick-blockers', 'on'])
    assert f'--pick-blockers on needs --look boxel (got --look {look})' in capsys.readouterr().err


def test_an_unknown_value_is_refused():
    with pytest.raises(SystemExit):
        pipeline_args.parse_pipeline_args(['--no-gui', '--pick-blockers', 'maybe'])


def test_every_run_record_holds_the_switch():
    """Inside the run_config literal, written at its default too."""
    tree = ast.parse((ROOT / 'test_full_pipeline.py').read_text(encoding='utf-8'))
    (rc,) = [n.value for n in ast.walk(tree) if isinstance(n, ast.Assign)
             and [ast.unparse(t) for t in n.targets] == ['run_config']
             and isinstance(n.value, ast.Dict)]
    entries = {k.value: ast.unparse(v) for k, v in zip(rc.keys, rc.values)
               if isinstance(k, ast.Constant)}
    assert entries['pick_blockers'] == "getattr(args, 'pick_blockers', 'off')"


def test_the_ledger_domain_row_names_the_switch_only_when_on():
    """A row of a run with the switch off is the row it was before."""
    text, fn = _function('planning/planner_setup.py', 'build_planner')
    assert ast.get_source_segment(text, fn).count(
        "**({'pick_blockers': 'on'} if st.setup.pick_blockers else {})") == 1


DRIVER = ROOT / 'tampura_bridge' / 'run_bridge_on_finddice.py'
# The driver's argv of the cases in tracks/fdblock/FACTS.md, after --global-seed 0,
# with the value its switch resolves to (the default look is boxel).
DRIVER_CASES = [
    ((), 'off'),                                                       # C1
    (('--pick-blockers', 'off'), 'off'),                               # C2
    (('--look', 'centred'), 'off'),                                    # C4
    (('--look', 'on'), 'off'),                                         # C6
    (('--pick-blockers', 'on'), 'on'),                                 # C7
    (('--look', 'centred', '--pick-blockers', 'off'), 'off'),
]


def _driver_main():
    (main,) = [n for n in ast.parse(DRIVER.read_text(encoding='utf-8')).body
               if isinstance(n, ast.FunctionDef) and n.name == 'main']
    return main


def _driver_args(monkeypatch, *argv):
    """The driver's parsed arguments for argv: its main()'s statements from
    'ap = argparse.ArgumentParser()' through the pipeline's switch rules
    right after 'a = ap.parse_args()' (every pipeline_args._check_ call
    there: the blocked pick and the pick fixes), run from its source, so
    without their trees (bridge_policy stands in by DRAW_KINDS, which feeds
    one help text)."""
    main = _driver_main()
    texts = [ast.unparse(s) for s in main.body]
    start = texts.index('ap = argparse.ArgumentParser()')
    end = texts.index('a = ap.parse_args()')
    while texts[end + 1].startswith('pipeline_args._check_'):
        end += 1
    ns = {'argparse': argparse, 'os': os, 'time': time, 'pipeline_args': pipeline_args,
          'bridge_policy': SimpleNamespace(DRAW_KINDS=('boxels', 'cameras'))}
    monkeypatch.setattr(sys, 'argv', [DRIVER.name, '--global-seed', '0', *argv])
    exec(compile(ast.Module(body=main.body[start:end + 1], type_ignores=[]), str(DRIVER), 'exec'), ns)
    return ns['a']


def _driver_switches(monkeypatch, *argv):
    """The episode's switches as the driver builds them for argv: its one
    EpisodeConfig(switches=...) literal and the 'eye' entry set after it."""
    a = _driver_args(monkeypatch, *argv)
    (cfg,) = [n for n in ast.walk(_driver_main()) if isinstance(n, ast.Call)
              and ast.unparse(n.func) == 'bridge_policy.EpisodeConfig']
    (literal,) = [k.value for k in cfg.keywords if k.arg == 'switches']
    switches = eval(compile(ast.Expression(body=literal), str(DRIVER), 'eval'),
                    {'a': a, 'slip_fixes': slip_fixes})
    switches['eye'] = a.eye
    return switches


def _policy_domain(switches):
    """The domain file policy.py hands main() and G10's runtime pin for these
    switches: its one 'if look_domain.mode_of(...)' statement, run alone."""
    text = (ROOT / 'tampura_bridge' / 'policy.py').read_text(encoding='utf-8')
    (node,) = [n for n in ast.walk(ast.parse(text)) if isinstance(n, ast.If)
               and ast.unparse(n.test).startswith('look_domain.mode_of(')]
    ns = {'look_domain': look_domain, 'm8_domain': m8_domain,
          'cfg': SimpleNamespace(switches=switches)}
    exec(compile(ast.Module(body=[node], type_ignores=[]), 'tampura_bridge/policy.py', 'exec'), ns)
    return ns['domain_file']


def test_the_driver_takes_the_switch_unset_and_resolves_it_with_the_tables_rule():
    """Hani, 4 Dec 2026: find_dice takes the rule of our own table
    (pipeline_args._check_pick_blockers; off unless asked since 6 Dec 2026),
    applied right after the driver's
    parser and before any scene is loaded; the switch is recorded as parsed."""
    tree = ast.parse(DRIVER.read_text(encoding='utf-8'))
    (flag,) = [c for c in ast.walk(tree) if isinstance(c, ast.Call)
               and ast.unparse(c.func) == 'ap.add_argument' and c.args
               and isinstance(c.args[0], ast.Constant) and c.args[0].value == '--pick-blockers']
    assert {k.arg: ast.literal_eval(k.value) for k in flag.keywords} == {
        'choices': ('off', 'on'), 'default': None}
    assert 'import pipeline_args' in [ast.unparse(n) for n in tree.body]
    texts = [ast.unparse(s) for s in _driver_main().body]
    assert texts[texts.index('a = ap.parse_args()') + 1] == 'pipeline_args._check_pick_blockers(a, ap)'
    assert "'pick_blockers': a.pick_blockers" in DRIVER.read_text(encoding='utf-8')


@pytest.mark.parametrize('argv,want', DRIVER_CASES)
def test_the_drivers_value_is_the_tables_for_the_same_look(monkeypatch, argv, want):
    a = _driver_args(monkeypatch, *argv)
    assert a.pick_blockers == want
    given = list(argv[argv.index('--pick-blockers'):][:2]) if '--pick-blockers' in argv else []
    assert pipeline_args.parse_pipeline_args(['--no-gui', '--look', a.look] + given).pick_blockers == want


@pytest.mark.parametrize('look', ['centred'])
def test_the_driver_refuses_on_without_the_boxel_look(monkeypatch, capsys, look):
    with pytest.raises(SystemExit) as e:
        _driver_args(monkeypatch, '--look', look, '--pick-blockers', 'on')
    assert e.value.code == 2
    assert f'--pick-blockers on needs --look boxel (got --look {look})' in capsys.readouterr().err


def test_policy_passes_the_switch_to_the_domain_choice():
    text = (ROOT / 'tampura_bridge' / 'policy.py').read_text(encoding='utf-8')
    (call,) = [n for n in ast.walk(ast.parse(text)) if isinstance(n, ast.Call)
               and ast.unparse(n.func) == 'look_domain.domain_file']
    assert [ast.unparse(x) for x in call.args] == [
        "cfg.switches.get('look')", "cfg.switches.get('m8', 'on') == 'on'",
        "cfg.switches.get('pick_blockers', 'off') == 'on'"]


@pytest.mark.parametrize('argv,want', DRIVER_CASES)
def test_policy_and_main_agree_on_the_domain_for_every_driver_case(monkeypatch, argv, want):
    """The value the episode records (bridge_episode.json writes
    dict(cfg.switches)) is the resolved one, the pipeline parses the same
    value from policy's argv, and the domain policy hands main() passes
    main()'s own check of the loaded domain against the switches."""
    switches = _driver_switches(monkeypatch, *argv)
    assert switches['pick_blockers'] == want
    domain = _policy_domain(switches)
    assert (os.path.abspath(domain) == os.path.abspath(look_domain.PICKBLOCK_FILE)) == (want == 'on')
    args = pipeline_args.parse_pipeline_args(_pipeline_argv(switches))
    assert args.pick_blockers == want
    monkeypatch.setitem(pose_belief.SWITCHES, 'M8', args.m8 == 'on')
    # (lw1_domain and lw1_form: the check also reads the form of LW1's planning
    # model since the port of 6 Dec 2026; 'off' is our own arm, every case here.
    # uniform_grid: and --grid-scope since 9 Dec, the grid of cells only.)
    check = _compiled('test_full_pipeline.py', 'check_domain_matches_switches',
                      {'os': os, 'm8_domain': m8_domain, 'look_domain': look_domain,
                       'lw1_domain': lw1_domain, 'pose_belief': pose_belief,
                       'uniform_grid': uniform_grid})
    check(SimpleNamespace(setup=SimpleNamespace(
        domain_file=domain, look_mode=look_domain.mode_of(args.look),
        pick_blockers=args.pick_blockers == 'on', lw1_form='off')))


def test_empty_switches_load_the_m8_domain_as_before():
    """EpisodeConfig without switches (tampura_bridge/tests/test_draw_*.py)."""
    domain = _policy_domain({})
    assert domain == m8_domain.domain_file(True)
    # Empty switches parse to the blocked pick off, its default with every
    # look since 6 Dec 2026.
    assert pipeline_args.parse_pipeline_args(_pipeline_argv({})).pick_blockers == 'off'


def test_m8_off_with_the_boxel_look_is_refused_as_before(monkeypatch):
    switches = _driver_switches(monkeypatch, '--m8', 'off', '--pick-blockers', 'on')
    assert switches['pick_blockers'] == 'on'
    with pytest.raises(ValueError, match='needs --m8 on'):
        _policy_domain(switches)


def test_the_real_driver_refuses_on_without_the_boxel_look(tmp_path):
    pytest.importorskip('tampura')      # the driver imports their trees (WSL)
    rc, out = _driver(tmp_path, '--global-seed', '0', '--look', 'centred', '--pick-blockers', 'on')
    assert rc == 2, out
    assert '--pick-blockers on needs --look boxel (got --look centred)' in out, out
    assert 'Loading scene from' not in out, out


def test_the_paper_recordings_carry_the_switch_themselves():
    """The seven recordings made again on Hani's word of 4 Dec 2026 were made
    with the switch in their records (on with the boxel look on our table,
    off on the bridge), so a replay holds it as its live recording does and
    the replay test's tables accept no pick_blockers entry.  Catches an entry
    left there, under which a replay could differ from its recording in the
    switch."""
    tree = ast.parse((ROOT / 'tests' / 'readable' / 'test_pin_replay.py').read_text(encoding='utf-8'))
    (node,) = [n for n in tree.body if isinstance(n, ast.Assign)
               and [ast.unparse(t) for t in n.targets] == ['ACCEPTED_OFF_ENTRIES']]
    accepted = ast.literal_eval(node.value)
    for table in ('run_config', 'bridge_episode.json', 'domain_row'):
        assert 'pick_blockers' not in accepted[table], table


def test_off_loads_the_domain_of_today():
    for mode, path in look_domain.GENERATED_FILES.items():
        assert look_domain.domain_file(mode, True) == path
        assert look_domain.domain_file(mode, True, False) == path
    assert look_domain.PICKBLOCK_FILE not in look_domain.GENERATED_FILES.values()


def test_on_loads_the_pick_blocker_domain():
    assert look_domain.domain_file('boxel', True, True) == look_domain.PICKBLOCK_FILE
    assert look_domain.domain_file(True, True, True) == look_domain.PICKBLOCK_FILE


@pytest.mark.parametrize('look', ['off', 'centred'])
def test_on_needs_the_boxel_look(look):
    with pytest.raises(ValueError):
        look_domain.domain_file(look, True, True)
    with pytest.raises(ValueError):
        look_domain.generate(look_domain.read(look_domain.LIVE_FILE), look, pick_blockers=True)


def test_a_stale_file_is_refused(monkeypatch):
    real = look_domain.read

    def stale(path):
        text = real(path)
        if os.path.abspath(path) == os.path.abspath(look_domain.PICKBLOCK_FILE):
            return text + ';; edited\n'
        return text

    monkeypatch.setattr(look_domain, 'read', stale)
    with pytest.raises(RuntimeError, match='--pick-blockers'):
        look_domain.domain_file('boxel', True, True)


@pytest.mark.parametrize('domain,look,pick,ok', [
    (look_domain.PICKBLOCK_FILE, 'boxel', True, True),
    (look_domain.GENERATED_FILE, 'boxel', False, True),
    (look_domain.GENERATED_FILE, 'boxel', True, False),
    (look_domain.PICKBLOCK_FILE, 'boxel', False, False),
    (look_domain.PICKBLOCK_FILE, 'centred', True, False),
])
def test_the_loaded_domain_must_match_the_switch(monkeypatch, domain, look, pick, ok):
    monkeypatch.setitem(pose_belief.SWITCHES, 'M8', True)
    check = _compiled('test_full_pipeline.py', 'check_domain_matches_switches',
                      {'os': os, 'm8_domain': m8_domain, 'look_domain': look_domain,
                       'lw1_domain': lw1_domain, 'pose_belief': pose_belief,
                       'uniform_grid': uniform_grid})
    st = SimpleNamespace(setup=SimpleNamespace(domain_file=domain, look_mode=look,
                                               pick_blockers=pick, lw1_form='off'))
    if ok:
        check(st)
    else:
        with pytest.raises(ValueError):
            check(st)


def test_g10_regenerates_the_pick_blocker_domain():
    bg = _bridge_gates()
    report = bg.Report()
    bg.run_domain(report)
    rows = [r for r in report.rows if 'domain_pddlstream_look_pickblock.pddl' in r[2]]
    assert len(rows) == 1 and rows[0][1] == 'PASS', rows


def test_g10r_takes_the_expected_text_from_the_recorded_switches():
    bg = _bridge_gates()
    live = look_domain.read(look_domain.LIVE_FILE)
    look_sha = look_domain.sha(look_domain.generate(live, 'boxel'))
    pick_sha = look_domain.sha(look_domain.generate(live, 'boxel', pick_blockers=True))

    def g10r(sha, **switches):
        row = {'kind': 'domain', 'file': 'loaded.pddl', 'sha': sha,
               'switches': dict({'M8': True, 'look': 'boxel'}, **switches)}
        report = bg.Report()
        bg.ledger_domain(report, [row])
        ((gate, status, _detail),) = report.rows
        assert gate == 'G10r'
        return status

    assert g10r(look_sha) == 'PASS'                        # a row from before, or with the switch off
    assert g10r(look_sha, pick_blockers='off') == 'PASS'
    assert g10r(pick_sha, pick_blockers='on') == 'PASS'
    assert g10r(pick_sha) == 'FAIL'                        # the variant loaded, the switch not recorded
    assert g10r(look_sha, pick_blockers='on') == 'FAIL'
    assert g10r(pick_sha, look='centred', pick_blockers='on') == 'FAIL'


def _generator(monkeypatch, *args):
    spec = importlib.util.spec_from_file_location(
        'gen_bridge_domain_under_test', ROOT / 'tools' / 'gen_bridge_domain.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    monkeypatch.setattr(sys, 'argv', ['gen_bridge_domain.py', *args])
    with pytest.raises(SystemExit) as stop:
        mod.main()
    return stop.value.code


def test_the_generator_makes_the_variant_with_the_boxel_look_only(monkeypatch, capsys):
    # --check in every call: a test never writes a domain file
    assert _generator(monkeypatch, '--pick-blockers', '--check') == 2
    assert _generator(monkeypatch, '--look-centred', '--pick-blockers', '--check') == 2
    assert 'refused' in capsys.readouterr().err
    assert _generator(monkeypatch, '--look', '--pick-blockers', '--check') == 0
    assert 'up to date' in capsys.readouterr().out


# ----- 2. the domain -----------------------------------------------------------

def test_the_generated_file_is_current():
    assert PICK_TEXT == look_domain.generate(look_domain.read(look_domain.LIVE_FILE), 'boxel',
                                             pick_blockers=True)


def test_the_file_says_it_is_generated_and_from_what():
    assert PICK_TEXT.startswith(pick_domain.HEADER)
    for words in ('GENERATED by tools/gen_bridge_domain.py --look --pick-blockers',
                  'domain_pddlstream.pddl', 'look_domain.py', 'pick_domain.py', 'Do not edit'):
        assert words in pick_domain.HEADER, words


def test_it_is_the_boxel_look_plus_exactly_the_delta():
    body = PICK_TEXT[len(pick_domain.HEADER):]
    for anchor, text, where in pick_domain.EDITS:
        inserted = text + anchor if where == 'before' else anchor + text
        assert body.count(inserted) == 1, anchor
        body = body.replace(inserted, anchor)
    assert look_domain.HEADER + body == LOOK_TEXT


def test_two_predicates_one_derived_rule_and_one_condition_of_pick():
    declared = look_domain.declared_predicates(LOOK_TEXT)
    k = declared.index('look_clear') + 1
    assert look_domain.declared_predicates(PICK_TEXT) == \
        declared[:k] + ['blocks_pick', 'pick_blocked'] + declared[k:]
    assert look_domain.derived_specs(PICK_TEXT) == dict(
        look_domain.derived_specs(LOOK_TEXT), pick_blocked={'obj_at_boxel', 'blocks_pick'})
    look_actions = look_domain.action_specs(LOOK_TEXT)
    pick_actions = look_domain.action_specs(PICK_TEXT)
    assert set(pick_actions) == set(look_actions)
    for name, spec in look_actions.items():
        want = dict(spec)
        if name == 'pick':
            want['pre'] = spec['pre'] | {('pick_blocked', False)}
        assert pick_actions[name] == want, name


def test_every_declared_predicate_is_used_and_every_used_one_declared():
    uses = look_domain.predicate_uses(PICK_TEXT, STREAM_TEXT)
    declared = look_domain.declared_predicates(PICK_TEXT)
    assert len(declared) == len(set(declared))
    assert sorted(uses) == sorted(declared), sorted(set(uses) - set(declared))
    assert [n for n, c in uses.items() if c == 0] == []


@pytest.mark.parametrize('k', range(len(pick_domain.EDITS)))
def test_the_delta_refuses_an_anchor_that_moved(k):
    anchor = pick_domain.EDITS[k][0]
    with pytest.raises(ValueError):
        pick_domain.apply(LOOK_TEXT.replace(anchor, '', 1), look_domain.HEADER)
    with pytest.raises(ValueError):
        pick_domain.apply(LOOK_TEXT + anchor, look_domain.HEADER)


def test_the_delta_refuses_a_text_without_the_looks_header():
    with pytest.raises(ValueError):
        pick_domain.apply(LOOK_TEXT[1:], look_domain.HEADER)


PDDLSTREAM = Path(os.environ.get('PDDLSTREAM_PATH', str(ROOT.parent / 'pddlstream_lib')))
needs_solver = pytest.mark.skipif(not (PDDLSTREAM / 'downward' / 'builds').is_dir(),
                                  reason="FastDownward is not built")


def _solve(init, goal, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)                    # pddlstream writes ./temp
    monkeypatch.syspath_prepend(str(PDDLSTREAM))
    from pddlstream.algorithms.meta import solve
    from pddlstream.language.constants import PDDLProblem
    from pddlstream.language.generator import from_gen_fn
    stream_map = {
        'sample-grasp': from_gen_fn(lambda o: iter([('g_' + o,)])),
        'plan-motion': from_gen_fn(lambda q1, q2: iter([(f't_{q1}_{q2}',)])),
        'compute-kin': from_gen_fn(lambda o, b, g: iter([(f'q_{o}_{b}',)])),
        'compute-stack-kin': from_gen_fn(lambda o, on, g: iter([])),
    }
    problem = PDDLProblem(PICK_TEXT, {}, STREAM_TEXT, stream_map, init, goal)
    plan, _cost, _cert = solve(problem, algorithm='adaptive', max_time=60, verbose=False)
    return None if plan is None else [(a.name, tuple(a.args)) for a in plan]


def _pick_toy(extra=(), skip=()):
    """The arm at q0 over home; the target t and the body b stand on their
    own boxels, posed and clear; one free cell c on the surface, where b
    fits."""
    init = [
        ('Boxel', 'home'), ('Boxel', 't'), ('Boxel', 'b'), ('Boxel', 'c'),
        ('Obj', 't'), ('Obj', 'b'),
        ('Config', 'q0'), ('at_config', 'q0'), ('handempty',),
        ('config_for_boxel', 'q0', 'home'),
        ('is_free_space', 'c'), ('on_surface', 'c'), ('boxel_fits', 'b', 'c'),
    ]
    for o in ('t', 'b'):
        init += [('obj_at_boxel', o, o), ('obj_at_boxel_KIF', o, o), ('obj_pose_known', o),
                 ('clear', o), ('on_table', o)]
    return [f for f in init if f not in skip] + list(extra)


def _steps(plan):
    """The plan without its moves: (action, object, boxel)."""
    return [(name, args[0], args[1]) for name, args in plan if name != 'move']


@needs_solver
def test_a_free_pick_is_planned_as_before(tmp_path, monkeypatch):
    plan = _solve(_pick_toy(), ('holding', 't'), tmp_path, monkeypatch)
    assert plan is not None and _steps(plan) == [('pick', 't', 't')]


@needs_solver
def test_a_blocked_pick_moves_the_blocker_first(tmp_path, monkeypatch):
    init = _pick_toy([('blocks_pick', 'b', 'b', 't', 't')])
    plan = _solve(init, ('holding', 't'), tmp_path, monkeypatch)
    assert plan is not None
    assert _steps(plan) == [('pick', 'b', 'b'), ('place', 'b', 'c'), ('pick', 't', 't')]


@needs_solver
def test_a_body_that_stands_elsewhere_does_not_block(tmp_path, monkeypatch):
    init = _pick_toy([('Boxel', 'c2'), ('obj_at_boxel', 'b', 'c2'), ('obj_at_boxel_KIF', 'b', 'c2'),
                      ('blocks_pick', 'b', 'b', 't', 't')],
                     skip=[('obj_at_boxel', 'b', 'b'), ('obj_at_boxel_KIF', 'b', 'b')])
    plan = _solve(init, ('holding', 't'), tmp_path, monkeypatch)
    assert plan is not None and _steps(plan) == [('pick', 't', 't')]


@needs_solver
def test_no_plan_when_the_only_free_cell_blocks_again(tmp_path, monkeypatch):
    init = _pick_toy([('blocks_pick', 'b', 'b', 't', 't'), ('blocks_pick', 'b', 'c', 't', 't')])
    assert _solve(init, ('holding', 't'), tmp_path, monkeypatch) is None


@needs_solver
def test_the_blocker_goes_to_a_cell_where_it_does_not_block(tmp_path, monkeypatch):
    init = _pick_toy([('blocks_pick', 'b', 'b', 't', 't'), ('blocks_pick', 'b', 'c', 't', 't'),
                      ('Boxel', 'c2'), ('is_free_space', 'c2'), ('on_surface', 'c2'),
                      ('boxel_fits', 'b', 'c2')])
    plan = _solve(init, ('holding', 't'), tmp_path, monkeypatch)
    assert plan is not None
    assert _steps(plan) == [('pick', 'b', 'b'), ('place', 'b', 'c2'), ('pick', 't', 't')]


@needs_solver
def test_two_bodies_that_block_each_other_have_no_plan(tmp_path, monkeypatch):
    """What the rules give when each body stands in the way of the other's
    pick (the build notes' first doubt): neither can be picked first."""
    init = _pick_toy([('blocks_pick', 'b', 'b', 't', 't'), ('blocks_pick', 't', 't', 'b', 'b')])
    assert _solve(init, ('holding', 't'), tmp_path, monkeypatch) is None


# ----- 3. the hand test in the plan twin -----------------------------------------

def _body(cid, centre, half, mass=0.0):
    """A box body (a collision shape only) with its centre at ``centre``."""
    shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=[float(v) for v in half],
                                   physicsClientId=cid)
    return p.createMultiBody(baseMass=mass, baseCollisionShapeIndex=shape,
                             basePosition=[float(v) for v in centre], physicsClientId=cid)


def _object(name, centre, half, on_table=True, radius=RADIUS):
    """The registered OBJECT boxel of a body: its true box, ``radius`` as its
    pose radius."""
    c, h = np.asarray(centre, dtype=float), np.asarray(half, dtype=float)
    return BoxelData(id=name, boxel_type=BoxelType.OBJECT, min_corner=c - h, max_corner=c + h,
                     object_name=name, on_surface='table' if on_table else None,
                     surface_z=0.0, pose_radius=radius)


@contextlib.contextmanager
def _twin(aperture=False):
    """A plan twin of our own: a DIRECT client with the plane and
    pybullet_data's Panda at BASE, the fingers open, the pose switches off
    (``aperture``: execute_pick's aperture rule on, as the table runs have
    it).  The twin puts every body at its believed box; here the boxes are the
    true ones, so the twin is exact.  ``w.add`` puts a box on the plane (or
    at a height) and registers it, ``w.cell`` registers a free cell on the
    table, ``w.planner`` is what add_facts reads of the planner."""
    cid = p.connect(p.DIRECT)
    saved = dict(pose_belief.SWITCHES)
    pose_belief.SWITCHES.update({k: False for k in saved})
    pose_belief.SWITCHES['pick_aperture_from_pose'] = bool(aperture)
    try:
        p.setAdditionalSearchPath(pybullet_data.getDataPath(), physicsClientId=cid)
        plane = p.loadURDF('plane.urdf', physicsClientId=cid)
        robot = p.loadURDF('franka_panda/panda.urdf', [BASE[0], BASE[1], 0.0],
                           useFixedBase=True, physicsClientId=cid)
        for j in robot_utils.robot_model().finger_joints:
            p.resetJointState(robot, j, 0.04, physicsClientId=cid)
        reg = BoxelRegistry()
        bodies = {}
        s = BoxelStreams(reg, robot_id=robot, physics_client=cid, object_body_ids=bodies,
                         support_body_ids=frozenset({plane}))
        s.object_body_ids = bodies          # an empty dict passed in is replaced by a new one
        w = SimpleNamespace(cid=cid, robot=robot, plane=plane, reg=reg, bodies=bodies,
                            streams=s,
                            planner=SimpleNamespace(streams=s, registry=reg, tray_name=None))

        def add(name, xy, half, z=None, registered=True, radius=RADIUS):
            centre = (float(xy[0]), float(xy[1]), half[2] if z is None else z)
            bodies[name] = _body(cid, centre, half)
            if registered:
                reg.add_boxel(_object(name, centre, half, on_table=z is None, radius=radius))
            return bodies[name]

        def cell(name, xy, half_xy=(0.03, 0.03)):
            lo = np.array([xy[0] - half_xy[0], xy[1] - half_xy[1], 0.0])
            reg.add_boxel(BoxelData(id=name, boxel_type=BoxelType.FREE_SPACE, min_corner=lo,
                                    max_corner=lo + np.array([2 * half_xy[0], 2 * half_xy[1], 0.25]),
                                    on_surface='table', surface_z=0.0))

        w.add, w.cell = add, cell
        yield w
    finally:
        pose_belief.SWITCHES.clear()
        pose_belief.SWITCHES.update(saved)
        p.disconnect(cid)


def _run(w, init=None, held=None, on=None):
    """add_facts on the twin: (the facts it appended, its stats)."""
    init = list(init or [])
    n = len(init)
    stats = pick_blockers.add_facts(w.planner, init, held, on)
    return init[n:], stats


def _grip_axis(w, name='target'):
    """The world axis (0: x, 1: y) the one grip direction of ``name`` pinches along."""
    (grasp,) = pick_blockers.directions(w.streams, name)
    return robot_utils.pinch_axis(grasp.orientation)


def _beside(axis, gap, half, target_half=TARGET_HALF):
    """The centre of a block ``gap`` from the target's face on ``axis``."""
    xy = list(TARGET_XY)
    xy[axis] += target_half[axis] + gap + half[axis]
    return tuple(xy)


def _hand_case(direction, height, gap, r_target=RADIUS, r_block=RADIUS, aperture=False):
    """One case of the hand test: the target and one block ``gap`` from its
    face, along the grip or across it, with the two pose radii given.  The
    block's own pick is not this test's (given up on), it stays a body in the
    way."""
    half = LOW_HALF if height == 'low' else TALL_HALF
    with _twin(aperture) as w:
        w.add('target', TARGET_XY, TARGET_HALF, radius=r_target)
        along = _grip_axis(w)
        xy = _beside(along if direction == 'along' else 1 - along, gap, half)
        w.add('block', xy, half, radius=r_block)
        w.streams.ungraspable_objects.add('block')
        facts, stats = _run(w)
        _r, ways = stats['ways']['target']
        return dict(blocked='target' in stats['blocked'], facts=facts,
                    ways=[(np.array(wy.configs, dtype=float), float(wy.opening)) for wy in ways],
                    block=(xy, half))


@pytest.fixture(scope='module')
def hand_table():
    return {case: _hand_case(*case) for case in CASES}


def test_the_hand_test_at_5_15_25_40_mm_along_and_across_the_grip(hand_table):
    for case, r in hand_table.items():
        assert r['ways'], f'{case}: the target has no way down (no IK)'
    blocked = {case: r['blocked'] for case, r in hand_table.items()}
    for d in DIRECTIONS:
        for h in HEIGHTS:
            print(f"  {d:6s} {h:4s} " + "  ".join(
                f"{round(g * 1000):2d} mm {'blocked' if blocked[(d, h, g)] else 'clear'}"
                for g in GAPS))
    # nearer never frees what farther blocks, and a tall block blocks
    # wherever a low one of the same footprint does
    for d in DIRECTIONS:
        for h in HEIGHTS:
            row = [blocked[(d, h, g)] for g in GAPS]
            assert row == sorted(row, reverse=True), (d, h, row)
        for g in GAPS:
            assert blocked[(d, 'tall', g)] or not blocked[(d, 'low', g)], (d, g)
    # along the grip an open finger comes down inside the block at 5 to 25 mm,
    # and the palm (100 mm to either side) over a tall block at every gap
    assert all(blocked[('along', 'tall', g)] for g in GAPS)
    assert all(blocked[('along', 'low', g)] for g in (0.005, 0.015, 0.025))
    # across the grip a low block stays beside the fingers (10.5 mm to either
    # side) and below the palm; the palm (31.6 mm to either side) meets a tall
    # block at 5 mm and passes it at 25 mm and more
    assert not any(blocked[('across', 'low', g)] for g in GAPS)
    assert blocked[('across', 'tall', 0.005)]
    assert not blocked[('across', 'tall', 0.025)] and not blocked[('across', 'tall', 0.040)]


def test_a_free_target_gets_no_fact():
    with _twin() as w:
        w.add('target', TARGET_XY, TARGET_HALF)
        axis = _grip_axis(w)
        facts, stats = _run(w)
    assert facts == [] and stats['blocked'] == []
    assert (stats['objects'], stats['directions'], stats['no_ik']) == (1, 1, 0)
    r_o, ways = stats['ways']['target']
    assert r_o == pytest.approx(RADIUS)
    (way,) = ways
    assert way.hits == set()
    assert float(way.grasp.position[2]) == pytest.approx(0.10)        # the higher approach
    assert way.opening == pytest.approx(TARGET_HALF[axis] + 0.008)     # execute_pick's opening
    # the motion check's own resolution
    q = np.asarray(way.configs, dtype=float)
    span = float(np.max(np.abs(q[-1] - q[0])))
    want = max(BoxelStreams.RRT_EDGE_CHECKS,
               min(math.ceil(span / robot_utils.PATH_CHECK_MAX_STEP_RAD) + 1,
                   robot_utils.PATH_CHECK_MAX_SAMPLES))
    assert len(q) == want


def test_a_block_in_the_hands_way_gives_a_fact_where_it_stands():
    with _twin() as w:
        w.add('target', TARGET_XY, TARGET_HALF)
        w.add('block', _beside(_grip_axis(w), 0.005, LOW_HALF), LOW_HALF)
        facts, stats = _run(w)
    assert ('blocks_pick', 'block', 'block', 'target', 'target') in facts
    assert 'target' in stats['blocked']
    # The block's own pick, along the same axis, has the target in its way:
    # two bodies this close along one grip axis block each other, so no plan
    # picks either (the build notes' first doubt).
    assert ('blocks_pick', 'target', 'target', 'block', 'block') in facts


def test_a_target_still_hidden_gets_no_fact():
    with _twin() as w:
        # a body without a box: the twin parks it out of the way
        w.add('target', (5.0, 5.0), TARGET_HALF, z=-5.0, registered=False)
        w.add('block', TARGET_XY, LOW_HALF)
        facts, stats = _run(w)
    assert not [f for f in facts if 'target' in f]
    assert 'target' not in stats['ways'] and stats['objects'] == 1


def test_a_pick_is_blocked_only_when_every_grip_direction_is():
    rect = (0.015, 0.025, 0.02)               # 30 by 50 mm: the sampler offers both yaws
    with _twin() as w:
        w.add('target', TARGET_XY, rect)
        dirs = pick_blockers.directions(w.streams, 'target')
        assert sorted(robot_utils.pinch_axis(g.orientation) for g in dirs) == [0, 1]
        w.streams.ungraspable_objects |= {'block1', 'block2'}
        w.add('block1', _beside(1, 0.005, LOW_HALF, rect), LOW_HALF)    # beside the y face
        facts1, stats1 = _run(w)
        w.add('block2', _beside(0, 0.005, LOW_HALF, rect), LOW_HALF)    # beside the x face
        facts2, stats2 = _run(w)
    _r, ways = stats1['ways']['target']
    assert sorted(sorted(wy.hits) for wy in ways) == [[], ['block1']]
    assert 'target' not in stats1['blocked']
    assert [f for f in facts1 if f[3] == 'target'] == []
    assert 'target' in stats2['blocked']
    assert sorted(f for f in facts2 if f[3] == 'target') == [
        ('blocks_pick', 'block1', 'block1', 'target', 'target'),
        ('blocks_pick', 'block2', 'block2', 'target', 'target')]


def test_the_target_its_support_the_held_body_and_the_tray_are_left_out(monkeypatch):
    seen = []
    monkeypatch.setattr(pick_blockers, '_run_way',
                        lambda robot, cid, rm, links, way, candidates, gaps=None:
                        seen.append((way, sorted(c[0] for c in candidates))))
    with _twin() as w:
        w.add('target', TARGET_XY, TARGET_HALF)
        w.add('base', (TARGET_XY[0], TARGET_XY[1] + 0.20), LOW_HALF)
        w.add('other', (TARGET_XY[0], TARGET_XY[1] - 0.20), LOW_HALF)
        w.add('tray', (TARGET_XY[0] + 0.15, TARGET_XY[1]), LOW_HALF)
        w.add('h', (TARGET_XY[0], TARGET_XY[1] - 0.25), LOW_HALF, z=0.30)
        w.planner.tray_name = 'tray'
        w.streams.ungraspable_objects.add('other')
        facts, stats = _run(w, held='h', on={'target': 'base'})
    owner = {id(wy): o for o, (_r, ways) in stats['ways'].items() for wy in ways}
    candidates = {owner[id(wy)]: names for wy, names in seen}
    assert set(stats['ways']) == {'target', 'base'}      # not h (held), other (given up on), tray
    assert candidates['target'] == ['other']             # not itself, base (its support), h, tray
    assert candidates['base'] == ['other', 'target']
    assert facts == []


@contextlib.contextmanager
def _placement_scene(held):
    """The target, the body b (held at the hand, or standing far off on the
    table) and two free cells: one where b would stand 5 mm beside the
    target along its grip, one far off.  Yields the twin and the init facts
    a place needs."""
    with _twin() as w:
        w.add('target', TARGET_XY, TARGET_HALF)
        axis = _grip_axis(w)
        far = list(TARGET_XY)
        far[axis] += 0.30
        home = (TARGET_XY[0], TARGET_XY[1] - 0.25)
        w.add('b', home, LOW_HALF, z=0.30 if held else None)
        w.cell('cell_near', _beside(axis, 0.005, LOW_HALF))
        w.cell('cell_far', tuple(far))
        init = [(kind, *args) for c in ('cell_near', 'cell_far')
                for kind, args in (('boxel_fits', ('b', c)), ('is_free_space', (c,)),
                                   ('on_surface', (c,)))]
        yield w, init


@pytest.mark.parametrize('held', [True, False])
def test_a_place_that_would_block_the_pick_gives_a_fact_for_that_cell(held):
    with _placement_scene(held) as (w, init):
        facts, stats = _run(w, init, held='b' if held else None)
    assert facts == [('blocks_pick', 'b', 'cell_near', 'target', 'target')]
    assert stats['now'] == 0 and stats['placement'] == 1
    assert (stats['cells_tested'], stats['cells_skipped']) == (1, 1)
    assert ('b' in stats['ways']) is (not held)          # a held body's own pick is not tested


def _twin_state(w):
    rm = robot_utils.robot_model()
    joints = [tuple(p.getJointState(w.robot, j, physicsClientId=w.cid)[:2])
              for j in list(rm.arm_joints) + list(rm.finger_joints)]
    poses = {n: p.getBasePositionAndOrientation(b, physicsClientId=w.cid)
             for n, b in w.bodies.items()}
    return joints, poses


def _same_poses(a, b):
    return set(a) == set(b) and all(
        np.allclose(a[n][0], b[n][0], rtol=0.0, atol=1e-12)
        and np.allclose(a[n][1], b[n][1], rtol=0.0, atol=1e-12) for n in a)


def _moving_joints(w):
    """Every arm and finger joint with a velocity of its own, so that a
    restore that zeroes velocities shows."""
    rm = robot_utils.robot_model()
    for k, (j, q) in enumerate(zip(rm.arm_joints, robot_utils.REST_POSES)):
        p.resetJointState(w.robot, j, float(q), targetVelocity=0.01 * (k + 1), physicsClientId=w.cid)
    for j in rm.finger_joints:
        p.resetJointState(w.robot, j, 0.04, targetVelocity=-0.02, physicsClientId=w.cid)


def test_the_twin_is_put_back_and_nothing_random_is_drawn():
    with _placement_scene(held=True) as (w, init):
        _moving_joints(w)
        joints, poses = _twin_state(w)
        counter = w.streams._grasp_counter
        py_state, np_state = random.getstate(), np.random.get_state()
        facts, _stats = _run(w, init, held='b')
        assert facts                                     # the placement pass moved b and back
        joints_after, poses_after = _twin_state(w)
        assert joints_after == joints
        assert _same_poses(poses_after, poses)
        assert w.streams._grasp_counter == counter
    assert random.getstate() == py_state
    np_after = np.random.get_state()
    assert np_after[0] == np_state[0] and np.array_equal(np_after[1], np_state[1])
    assert tuple(np_after[2:]) == tuple(np_state[2:])


def test_the_twin_is_put_back_after_an_error(monkeypatch):
    def boom(*_args, **_kw):
        raise RuntimeError('boom')

    with _placement_scene(held=True) as (w, init):
        _moving_joints(w)
        joints, poses = _twin_state(w)
        kept = list(init)
        monkeypatch.setattr(pick_blockers, '_way_meets', boom)    # inside the placement pass
        with pytest.raises(RuntimeError, match='boom'):
            pick_blockers.add_facts(w.planner, init, 'b')
        joints_after, poses_after = _twin_state(w)
        assert joints_after == joints
        assert _same_poses(poses_after, poses)
        assert init == kept                              # no fact on a failed test


def test_a_robot_without_a_shaped_gripper_link_is_refused(monkeypatch):
    with _twin() as w:
        w.add('target', TARGET_XY, TARGET_HALF)
        joints, _poses = _twin_state(w)
        monkeypatch.setattr(pick_blockers, '_shaped', lambda body, cid, links: [])
        with pytest.raises(ValueError, match='gripper link'):
            pick_blockers.add_facts(w.planner, [])
        assert _twin_state(w)[0] == joints


def test_the_margins_come_from_the_belief():
    cap = LOOK_OBJECT_GROW_MAX_M
    bd = _object('t', (0.0, 0.0, 0.02), TARGET_HALF)
    for r, want in ((0.003, 0.003), (math.inf, cap), (float('nan'), cap), (1.0, cap), (-1.0, 0.0)):
        bd.pose_radius = r
        assert pick_blockers.grown_radius(bd) == want, r
    s = SimpleNamespace(GRASP_MAX_SPAN=BoxelStreams.GRASP_MAX_SPAN,
                        GRASP_SQUARE_TOL=BoxelStreams.GRASP_SQUARE_TOL)
    bd.pose_radius = 0.03                # beyond the 40 mm cube's commit margin (10 mm)
    assert pick_blockers.target_radius(bd, s) == pytest.approx(0.01)
    bd.pose_radius = RADIUS
    assert pick_blockers.target_radius(bd, s) == pytest.approx(RADIUS)


def test_the_finger_opening_is_the_executors():
    src = (ROOT / 'acting' / 'execution.py').read_text(encoding='utf-8')
    for line in ('_open = robot_model().finger_limits[0][1]',
                 'pregrasp_aperture = min(_open, pinch_half + float(pose.pose_radius) + 0.008)',
                 'pregrasp_aperture = min(_open, pinch_half + 0.008)'):
        assert src.count(line) == 1, line
    assert pick_blockers.EXECUTOR_APERTURE_CLEARANCE_M == 0.008
    half = (0.015, 0.025, 0.02)
    bd = _object('t', (0.0, 0.0, 0.02), half)
    yaw0 = Grasp(position=np.array([0.0, 0.0, 0.10]),
                 orientation=np.array(p.getQuaternionFromEuler([0, np.pi, 0])), name='g')
    pinch_half = half[robot_utils.pinch_axis(yaw0.orientation)]
    saved = dict(pose_belief.SWITCHES)
    try:
        pose_belief.SWITCHES.update({k: False for k in saved})
        assert pick_blockers.aperture(bd, yaw0, 0.003) == pytest.approx(pinch_half + 0.008)
        pose_belief.SWITCHES['pick_aperture_from_pose'] = True
        assert pick_blockers.aperture(bd, yaw0, 0.003) == pytest.approx(pinch_half + 0.003 + 0.008)
        assert pick_blockers.aperture(bd, yaw0, 0.04) == pytest.approx(0.04)   # the finger limit
    finally:
        pose_belief.SWITCHES.clear()
        pose_belief.SWITCHES.update(saved)


def test_the_hand_test_works_in_the_plan_twin_only():
    """No simulator object is read, every pybullet call names its client,
    and the only writes are the two helpers the static gate lists."""
    tree = ast.parse((ROOT / 'planning' / 'pick_blockers.py').read_text(encoding='utf-8'))
    names = ({n.id for n in ast.walk(tree) if isinstance(n, ast.Name)}
             | {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)})
    assert not names & {'env', 'client_id', '_gui_to_plan', 'plan_body_id', 'detect_objects'}
    imported = ({a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
                | {n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)})
    assert not imported & {'world.boxel_env', 'acting.execution', 'test_full_pipeline'}
    calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call)
             and isinstance(n.func, ast.Attribute) and isinstance(n.func.value, ast.Name)
             and n.func.value.id == 'p']
    assert calls
    for c in calls:
        assert 'physicsClientId' in {k.arg for k in c.keywords}, ast.unparse(c)
    writes = {'resetJointState', 'resetBasePositionAndOrientation'}
    holders = {fn.name for fn in ast.walk(tree) if isinstance(fn, ast.FunctionDef)
               for c in ast.walk(fn) if any(c is w for w in calls) and c.func.attr in writes}
    assert holders == {'_set_joints', '_put_body'}


def _look_planner(world, pick):
    from planning.pddlstream_planner import PDDLStreamPlanner
    objects = {n: world.env.objects[n].object_id for n in ('occluder', 'die')}
    pl = PDDLStreamPlanner(
        world.reg, robot_id=world.robot, shadow_occluder_map={}, physics_client=world.cid,
        object_body_ids=objects, support_body_ids=frozenset(),
        camera_pos=np.array([0.5, 0.0, 1.0]),
        domain_file=look_domain.PICKBLOCK_FILE if pick else look_domain.GENERATED_FILE)
    pl.m8_views = world.views
    pl.look_views = world.lv
    pl.look_on = True
    pl.goal_config = None
    pl.pick_blockers = pick
    return pl


@pytest.mark.parametrize('pick', [False, True])
def test_the_planner_tests_the_picks_with_the_switch_on_only(world, capsys, pick):
    pl = _look_planner(world, pick)
    init = pl._build_init(['blue'], _home(), known_empty_shadows=[], moved_occluders={},
                          observed_clear_regions=None)
    assert ('[pick] init:' in capsys.readouterr().out) is pick
    assert {f[0] for f in init} <= set(look_domain.declared_predicates(pl.domain_pddl))
    if not pick:
        assert not [f for f in init if f[0] == 'blocks_pick']


# ----- 4. the same descents in an executing world (simulator) ----------------------

SETTLE_STEPS = 60                     # the arm holds the approach, the bodies settle


def _real_descent(block, configs, opening):
    """The pick's descent in an executing world of its own (not the twin):
    gravity, the target and the block as bodies with mass, the arm at the
    way's approach joints and the fingers held at the way's opening by their
    motors (close_gripper's 60 N), then move_robot_smooth's schedule to the
    contact joints (240 N m position control, at least 60 steps, no joint
    past its velocity limit, then the hold until the arm is within 2 mrad).
    Returns (a gripper link touched the block, how far the block moved)."""
    cid = p.connect(p.DIRECT)
    try:
        p.setAdditionalSearchPath(pybullet_data.getDataPath(), physicsClientId=cid)
        p.setGravity(0, 0, -9.81, physicsClientId=cid)
        p.loadURDF('plane.urdf', physicsClientId=cid)
        robot = p.loadURDF('franka_panda/panda.urdf', [BASE[0], BASE[1], 0.0],
                           useFixedBase=True, physicsClientId=cid)
        _body(cid, (TARGET_XY[0], TARGET_XY[1], TARGET_HALF[2]), TARGET_HALF, mass=0.1)
        xy, half = block
        start = np.array([xy[0], xy[1], half[2]], dtype=float)
        blk = _body(cid, start, half, mass=0.5)
        rm = robot_utils.robot_model()
        q_top, q_down = np.asarray(configs[0], dtype=float), np.asarray(configs[-1], dtype=float)
        for j, v in zip(rm.arm_joints, q_top):
            p.resetJointState(robot, j, float(v), physicsClientId=cid)
        for j in rm.finger_joints:
            p.resetJointState(robot, j, float(opening), physicsClientId=cid)
        touched = False

        def step(q):
            nonlocal touched
            for j, v in zip(rm.arm_joints, q):
                p.setJointMotorControl2(robot, j, p.POSITION_CONTROL, targetPosition=float(v),
                                        force=240, physicsClientId=cid)
            for j in rm.finger_joints:
                p.setJointMotorControl2(robot, j, p.POSITION_CONTROL,
                                        targetPosition=float(opening), force=60,
                                        physicsClientId=cid)
            p.stepSimulation(physicsClientId=cid)
            touched = touched or any(
                c[3] in rm.gripper_links
                for c in p.getContactPoints(bodyA=robot, bodyB=blk, physicsClientId=cid))

        for _ in range(SETTLE_STEPS):
            step(q_top)
        needed = int(np.ceil(np.max(np.abs(q_down - q_top)
                                    / (robot_utils.JOINT_VELOCITY_LIMITS
                                       * robot_utils.SIM_TIMESTEP))))
        n = min(max(60, needed), robot_utils.MAX_INTERP_STEPS)
        for t in range(n):
            a = (t + 1) / n
            step((1.0 - a) * q_top + a * q_down)
        for _ in range(120):
            now = np.array([p.getJointState(robot, j, physicsClientId=cid)[0]
                            for j in rm.arm_joints])
            if np.max(np.abs(now - q_down)) < 2e-3:
                break
            step(q_down)
        end = np.asarray(p.getBasePositionAndOrientation(blk, physicsClientId=cid)[0])
        return touched, float(np.linalg.norm(end - start))
    finally:
        p.disconnect(cid)


@pytest.mark.simulator
@pytest.mark.parametrize('case', CASES, ids=CASE_IDS)
def test_simulator_the_twin_says_blocked_where_the_real_hand_touches_or_pushes(hand_table, case):
    r = hand_table[case]
    configs, opening = r['ways'][0]
    touched, moved = _real_descent(r['block'], configs, opening)
    print(f"  {case}: twin {'blocked' if r['blocked'] else 'clear'}; the real hand "
          f"{'touched' if touched else 'did not touch'} the block, which moved "
          f"{moved * 1000:.1f} mm")
    if touched or moved >= PUSH_M:
        assert r['blocked'], (case, touched, moved)


@pytest.mark.simulator
def test_simulator_the_real_hand_meets_a_block_5_mm_along_the_grip(hand_table):
    """The comparison above is not empty: there the real finger comes down
    on the block."""
    r = hand_table[('along', 'low', 0.005)]
    configs, opening = r['ways'][0]
    touched, moved = _real_descent(r['block'], configs, opening)
    assert touched or moved >= PUSH_M
    assert r['blocked']


# The pose radii of real table runs (27 Nov 2026), (target, block): the target
# 3.6 mm from an arm camera view and 1.4 mm after a wrist view (the
# pose_radius_keep lines of the count's logs); a hiding block about 5.5 mm
# after a whole view (pose_belief.pose_radius, estimated, not logged) and at
# most its commit margin, 12.5 mm for a 50 mm block; the target at most its
# own, 10 mm.
RUN_RADII = [(0.0036, 0.0055), (0.0014, 0.0055), (0.0036, 0.0125), (0.010, 0.0125)]


@pytest.mark.simulator
@pytest.mark.parametrize('r_target,r_block', RUN_RADII,
                         ids=[f'target{t * 1e3:.1f}-block{b * 1e3:.1f}mm' for t, b in RUN_RADII])
def test_simulator_at_the_runs_radii_a_touch_means_blocked_and_both_ways_are_reported(
        r_target, r_block):
    """The same 16 descents with the pose radii of real runs and execute_pick's
    aperture rule on, as the table runs have it.  Asserted: wherever the real
    hand touches the block or pushes it 3 mm or more, the twin said blocked.
    Reported, not asserted: where the twin says blocked and the real hand
    stays clear, which is what the margin costs."""
    missed, cautious = [], []
    for case in CASES:
        r = _hand_case(*case, r_target=r_target, r_block=r_block, aperture=True)
        assert r['ways'], f'{case}: the target has no way down (no IK)'
        configs, opening = r['ways'][0]
        touched, moved = _real_descent(r['block'], configs, opening)
        met = touched or moved >= PUSH_M
        print(f"  target {r_target * 1e3:.1f} mm, block {r_block * 1e3:.1f} mm, {case}: twin "
              f"{'blocked' if r['blocked'] else 'clear'}; the real hand "
              f"{'touched' if touched else 'did not touch'} the block, which moved "
              f"{moved * 1000:.1f} mm; fingers open {opening * 1e3:.1f} mm")
        if met and not r['blocked']:
            missed.append(case)
        if r['blocked'] and not met:
            cautious.append(case)
    print(f"  target {r_target * 1e3:.1f} mm, block {r_block * 1e3:.1f} mm: twin clear where "
          f"the real hand met the block: {missed}; twin blocked where the real hand stayed "
          f"clear: {cautious}")
    assert not missed


# ----- 5. the loop and the outcome --------------------------------------------------

class _CountingLoop(_Loop):
    """test_look_correspondence's loop state, with the switch's keyword."""

    def look(self, params, named, held=None, count_target=False):
        w = self.world
        return look_action.handle_look_action(
            action_params=params, named=named, env=w.env, registry=self.reg,
            belief=self.belief, viz=None, robot_id=w.robot, held_body_id=held,
            support_body_ids=frozenset(), shadows=self.shadows,
            occluders=self.occluders, shadow_occluder_map=self.som,
            blocked_counts=self.blocked_counts,
            blocked_giveup_shadows=self.giveup, boxel_centers=self.centres,
            boxel_to_pybullet=self.b2p, object_body_ids=self.obj_ids,
            pose_known=_known, target_name=self.target, count_target=count_target)


@pytest.mark.parametrize('count_target', [False, True])
def test_a_look_that_registers_the_target_counts_it_with_the_switch_on(world, m1_calls,
                                                                       count_target, monkeypatch):
    # cc_segfix: this synthetic world (grey boxes on the floor, no table, no
    # object colors) cannot be named from object models; the count is checked
    # on the simulator's mask, so the world opts out of the own segmentation
    # as the find_dice bridge does (own_eye.uses_own).  The own segmentation:
    # test_own_segmentation.
    monkeypatch.setattr(world.env, 'OWN_SEGMENTATION', False, raising=False)
    loop = _CountingLoop(world)
    q, v, named = _look_setup(world)
    _add_body(world, 'blue', (0.21, 0.0))
    res = loop.look(('blue', 'shadow_a', v, q), named, count_target=count_target)
    assert res.continue_ and res.reason == 'look_ok' and res.found_in == 'shadow_a'
    assert world.reg.get_boxel('blue') is not None
    assert res.registered == (['blue'] if count_target else [])


def test_the_look_counts_the_target_only_when_asked():
    _text, fn = _function('sensing/look_action.py', 'handle_look_action')
    defaults = {a.arg: ast.unparse(d) for a, d in zip(fn.args.kwonlyargs, fn.args.kw_defaults)
                if d is not None}
    assert defaults['count_target'] == 'False'


def test_the_loop_passes_the_switch_to_the_look():
    _text, fn = _function('test_full_pipeline.py', 'do_look')
    (call,) = [n for n in ast.walk(fn) if isinstance(n, ast.Call)
               and ast.unparse(n.func) == 'handle_look_action']
    keywords = {k.arg: ast.unparse(k.value) for k in call.keywords}
    assert keywords['count_target'] == 'st.setup.pick_blockers'


def test_the_planner_gets_the_switch_with_the_boxel_look_only():
    _text, fn = _function('planning/planner_setup.py', 'arm_observe_views')
    (branch,) = [n for n in ast.walk(fn) if isinstance(n, ast.If)
                 and ast.unparse(n.test) == "st.setup.look_mode == 'boxel'"]
    assert 'st.setup.planner.pick_blockers = st.setup.pick_blockers' in \
        [ast.unparse(s) for s in branch.body]


BLOCKED_INIT = [('obj_at_boxel', 'b', 'b'), ('obj_at_boxel', 't', 't'),
                ('blocks_pick', 'b', 'b', 't', 't')]


def test_active_blockers_needs_both_bodies_where_the_fact_says():
    init = BLOCKED_INIT + [('blocks_pick', 'b', 'cell_1', 't', 't'),   # b is not on cell_1
                           ('blocks_pick', 'c', 'c', 't', 't')]        # c is not at c
    assert pick_blockers.active_blockers(init, ['t']) == {'t': ['b']}
    assert pick_blockers.active_blockers(init, ['b']) == {}
    assert pick_blockers.active_blockers(BLOCKED_INIT[:1] + BLOCKED_INIT[2:], ['t']) == {}
    assert pick_blockers.active_blockers([], ['t']) == {}


def test_the_sentence_names_the_blocker():
    s = pick_blockers.no_plan_sentence({'t': ['a', 'b']})
    assert s.startswith('ERROR: No plan found, and in the last start state the pick of t '
                        'is blocked by a, b ')
    assert s.endswith('(--pick-blockers on).')
    assert 'could' not in s                               # it names a state, not a cause
    assert chr(0x2014) not in s and ' - ' not in s       # no dash as punctuation


def _no_plan_state(switch, init, giveups=(), binding_death=None):
    setup = SimpleNamespace(
        planner_target_objects=['t'],
        planner=SimpleNamespace(last_init=init, last_no_plan_binding_death=binding_death))
    if switch is not None:
        setup.pick_blockers = switch
    return SimpleNamespace(round=SimpleNamespace(plan=None),
                           strikes=SimpleNamespace(pick_giveup_objects=set(giveups)),
                           setup=setup, ending=SimpleNamespace(exit_reason=None))


@pytest.mark.parametrize('switch,init,giveups,death,reason', [
    (True, BLOCKED_INIT, (), None, 'pick_blocked'),
    (True, BLOCKED_INIT[1:], (), None, 'planner_failed'),        # b is not where the fact says
    (False, BLOCKED_INIT, (), None, 'planner_failed'),           # the switch off: as before
    (None, BLOCKED_INIT, (), None, 'planner_failed'),            # a stand-in without the field
    (True, BLOCKED_INIT, (), {'skeletons': 2, 'sample_time': 0.0}, 'no_plan_binding_death'),
    (True, BLOCKED_INIT, ('t',), None, 'pick_giveup'),
    (True, BLOCKED_INIT, ('b',), None, 'pick_giveup'),           # the blocker was given up (seed 98)
    (True, BLOCKED_INIT, ('c',), None, 'pick_blocked'),          # another body given up
    (True, [('obj_at_boxel', 'b', 'b'), ('obj_at_boxel', 'c', 'c'),
            ('blocks_pick', 'b', 'b', 'c', 'c')], (), None, 'planner_failed'),   # not a goal object
])
def test_a_no_plan_a_blocked_pick_explains_ends_as_pick_blocked(capsys, switch, init, giveups,
                                                                death, reason):
    no_plan_ends_episode = _compiled('test_full_pipeline.py', 'no_plan_ends_episode', {})
    st = _no_plan_state(switch, init, giveups, death)
    assert no_plan_ends_episode(st) is True
    assert st.ending.exit_reason == reason
    sentence = pick_blockers.no_plan_sentence({'t': ['b']})
    assert (sentence in capsys.readouterr().out) is (
        reason == 'pick_blocked' or (reason == 'pick_giveup' and 'b' in giveups))


def test_the_run_summary_names_the_outcome(tmp_path, capsys):
    run_logger.report_run_outcome(
        success=False, exit_reason='pick_blocked', goal_kind='holding', goal=None,
        target_name='t', on_relations={}, belief=BeliefState(['s1', 's2'], 't'), plan_count=3,
        shadows=['s1', 's2'], blocked_giveup_shadows=set(), plan_times=[0.5],
        total_plan_time=0.5, physical_failures=[], physics_failures=[], run_config={'seed': 1},
        run_logger=SimpleNamespace(run_dir=tmp_path, log_path=None))
    out = capsys.readouterr().out
    assert ("FAILED: No plan, and a goal object's pick was blocked by a body in the hand's way "
            "down in the last start state (pick_blocked; 2 unsearched shadows remaining)") in out
    summary = json.loads((tmp_path / 'timing_summary.json').read_text(encoding='utf-8'))
    assert summary['exit_reason'] == 'pick_blocked' and summary['success'] is False
