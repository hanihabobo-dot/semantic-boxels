"""Plan A, the arm "Boxels + LW1's planning model": the wiring of the switch
--lw1, on its OFF side above all (review of steps 1 and 2, risk K2, change 6;
build brief 7.2 and 7.12 "every switch in every record").  No episode.

1. modes_from_args: arm R's flags give lw1 'off' and arm R's file; each form
   gives its own file (the refusal of brief 7.2 point 1 came out with step 4).
   On main 1cdbad8 (the port of 6 Dec 2026) arm R's file with the boxel look
   is the pick-blocker domain, the switch being on by default; a form is
   refused with that switch on (pipeline_args._check_lw1, and main()'s own
   check of the loaded domain) and gives its own file with it off.
2. The records name lw1 always, 'off' too (main's rule): the ledger's
   'domain' row, the bridge's switches and run_config write the key under no
   condition (read from the syntax tree, in the manner of
   tests/test_eye_wiring.py).
3. G10r on hand-made ledger rows (in the manner of
   tampura_bridge/tests/test_ledger_reader.py): a row of arm R is judged as
   before, with no key `lw1` and with `lw1: 'off'`; a row that names a form
   is judged against that form's regenerated file; a value that is no form
   fails.
"""
import ast
import importlib.util
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from planning import look_domain  # noqa: E402
from planning import lw1_domain  # noqa: E402
from planning import m8_domain  # noqa: E402


def _tree(*parts):
    return ast.parse((ROOT.joinpath(*parts)).read_text(encoding='utf-8'))


def _ifs_with_test(tree, text):
    return [n for n in ast.walk(tree) if isinstance(n, ast.If) and text in ast.unparse(n.test)]


def _inside(node, tree_if):
    return any(node is sub for sub in ast.walk(tree_if))


# ----- 1. modes_from_args -----------------------------------------------------

@pytest.fixture
def tfp(monkeypatch):
    import test_full_pipeline as tfp
    from sensing import pose_belief
    # main() binds M8; a copy keeps the switch table of other tests as it is
    monkeypatch.setattr(pose_belief, 'SWITCHES', dict(pose_belief.SWITCHES, M8=True))
    return tfp


def _modes(tfp, monkeypatch, argv):
    from pipeline_args import parse_pipeline_args
    monkeypatch.setattr(tfp, 'args', parse_pipeline_args(['--no-gui', '--goal', 'holding'] + argv),
                        raising=False)
    st = SimpleNamespace(setup=SimpleNamespace(domain_file=None, home_joints=None))
    tfp.modes_from_args(st)
    return st.setup


def test_arm_R_flags_give_lw1_off_and_arm_R_file(tfp, monkeypatch):
    # Main 1cdbad8: the blocked pick is on by default with the boxel look, so
    # arm R's file is the pick-blocker domain; with the switch off it is the
    # boxel look's file, as on the base of the build.  --lw1 off changes neither.
    for pick, want in (([], look_domain.PICKBLOCK_FILE),
                       (['--pick-blockers', 'on'], look_domain.PICKBLOCK_FILE),
                       (['--pick-blockers', 'off'], look_domain.GENERATED_FILE)):
        for argv in (['--look', 'boxel', '--eye', 'arm'],
                     ['--look', 'boxel', '--eye', 'arm', '--lw1', 'off']):
            s = _modes(tfp, monkeypatch, argv + pick)
            assert s.lw1_form == 'off'
            assert s.domain_file == want
            tfp.check_domain_matches_switches(SimpleNamespace(setup=s))


def test_no_form_is_refused_after_step_4():
    assert lw1_domain.LW1_REFUSED == {}


@pytest.mark.parametrize('form', lw1_domain.LW1_FORMS)
def test_a_form_gives_its_own_file(tfp, monkeypatch, form):
    s = _modes(tfp, monkeypatch, ['--look', 'boxel', '--eye', 'arm', '--lw1', form,
                                  '--pick-blockers', 'off'])
    assert s.lw1_form == form
    assert s.domain_file == lw1_domain.LW1_FILES[form]
    assert s.pick_blockers is False
    tfp.check_domain_matches_switches(SimpleNamespace(setup=s))


@pytest.mark.parametrize('form', lw1_domain.LW1_FORMS)
@pytest.mark.parametrize('pick', [[], ['--pick-blockers', 'on']])
def test_a_form_with_the_blocked_pick_on_is_refused_by_the_parser(form, pick, capsys):
    """The port onto main 1cdbad8: the LW1 texts carry no pick-blocker delta
    and the switch is on by default with the boxel look, so a form is refused
    unless the switch is off (an open choice, PORT_LW1.md), before any scene
    is loaded.  Arm R (--lw1 off) parses with the switch on as before."""
    from pipeline_args import parse_pipeline_args
    base = ['--no-gui', '--goal', 'holding', '--look', 'boxel', '--eye', 'arm']
    with pytest.raises(SystemExit) as e:
        parse_pipeline_args(base + ['--lw1', form] + pick)
    assert e.value.code == 2
    assert f'--lw1 {form} with --pick-blockers on is refused' in capsys.readouterr().err
    assert parse_pipeline_args(base + ['--lw1', form, '--pick-blockers', 'off']).pick_blockers == 'off'
    assert parse_pipeline_args(base + ['--lw1', 'off'] + pick).pick_blockers == 'on'
    assert parse_pipeline_args(base + pick).pick_blockers == 'on'


@pytest.mark.parametrize('form', lw1_domain.LW1_FORMS)
def test_a_form_with_the_blocked_pick_on_does_not_pass_mains_domain_check(tfp, monkeypatch, form):
    """The backstop behind the parser's rule: arguments that reach
    modes_from_args with a form and the switch on (not through the parser)
    load the form's file, which main()'s check of the loaded domain refuses."""
    from pipeline_args import parse_pipeline_args
    args = parse_pipeline_args(['--no-gui', '--goal', 'holding', '--look', 'boxel', '--eye', 'arm',
                                '--lw1', form, '--pick-blockers', 'off'])
    args.pick_blockers = 'on'
    monkeypatch.setattr(tfp, 'args', args, raising=False)
    st = SimpleNamespace(setup=SimpleNamespace(domain_file=None, home_joints=None))
    tfp.modes_from_args(st)
    assert st.setup.domain_file == lw1_domain.LW1_FILES[form] and st.setup.pick_blockers is True
    with pytest.raises(ValueError, match='does not match --pick-blockers on'):
        tfp.check_domain_matches_switches(st)


def test_the_driver_runs_the_lw1_rule_right_after_the_two_that_resolve_the_switch():
    """The find_dice driver applies pipeline_args._check_lw1 with the rules
    right after its parser (before any scene is loaded), after
    _check_pick_blockers, which resolves an unset switch."""
    (main,) = [n for n in _tree('tampura_bridge', 'run_bridge_on_finddice.py').body
               if isinstance(n, ast.FunctionDef) and n.name == 'main']
    texts = [ast.unparse(s) for s in main.body]
    after = texts[texts.index('a = ap.parse_args()') + 1:]
    rules = after[:[t.startswith('pipeline_args._check_') for t in after].index(False)]
    assert 'pipeline_args._check_lw1(a, ap)' in rules
    assert rules.index('pipeline_args._check_pick_blockers(a, ap)') < rules.index('pipeline_args._check_lw1(a, ap)')


def test_a_form_without_the_boxel_look_is_refused_first(tfp, monkeypatch):
    # (The default look is the boxel look on main 1cdbad8, so the other look is named.)
    with pytest.raises(ValueError, match='needs --look boxel'):
        _modes(tfp, monkeypatch, ['--look', 'centred', '--lw1', 'literals'])


# ----- 2. the records: lw1 is written always, 'off' too (main's rule) ----------

def test_the_domain_row_names_lw1_always():
    tree = _tree('planning', 'planner_setup.py')
    spreads = [ast.unparse(d) for d in ast.walk(tree) if isinstance(d, ast.IfExp)
               and "'lw1'" in ast.unparse(d.body)]
    assert spreads == []
    keywords = [ast.unparse(k.value) for c in ast.walk(tree) if isinstance(c, ast.Call)
                for k in c.keywords if k.arg == 'lw1']
    assert keywords == ['st.setup.lw1_form']


def test_the_bridge_passes_lw1_always():
    tree = _tree('tampura_bridge', 'run_bridge_on_finddice.py')
    (flag,) = [c for c in ast.walk(tree) if isinstance(c, ast.Call)
               and ast.unparse(c.func).endswith('add_argument') and c.args
               and isinstance(c.args[0], ast.Constant) and c.args[0].value == '--lw1']
    assert {k.arg: ast.literal_eval(k.value) for k in flag.keywords} == {
        'choices': ('off', 'literals', 'fluents'), 'default': 'off'}
    writes = [n for n in ast.walk(tree) if isinstance(n, ast.Assign)
              and "'lw1'" in ast.unparse(n.targets[0])]
    assert [ast.unparse(w) for w in writes] == ["cfg.switches['lw1'] = a.lw1"]
    assert _ifs_with_test(tree, "a.lw1 != 'off'") == []


def test_run_config_names_lw1_always():
    tree = _tree('test_full_pipeline.py')
    writes = [n for n in ast.walk(tree) if isinstance(n, ast.Assign)
              and ast.unparse(n.targets[0]) == "run_config['lw1']"]
    assert len(writes) == 1
    assert ast.unparse(writes[0].value) == "lw1_domain.lw1_form_of(getattr(args, 'lw1', 'off'))"
    assert _ifs_with_test(tree, "lw1_domain.lw1_form_of(getattr(args, 'lw1', 'off')) != 'off'") == []


# ----- 3. G10r on hand-made rows ----------------------------------------------

_spec = importlib.util.spec_from_file_location('bridge_gates', ROOT / 'tools' / 'bridge_gates.py')
bg = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(bg)

LIVE = m8_domain.read(m8_domain.LIVE_FILE)
R_SHA = look_domain.sha(look_domain.generate(LIVE, 'boxel'))


def _g10r(tmp_path, switches, sha, file='domain_pddlstream_look.pddl'):
    rows = [{'kind': 'ledger_open'},
            {'kind': 'domain', 'file': file, 'sha': sha, 'switches': switches},
            {'kind': 'ledger_close', 'write_errors': 0}]
    with open(tmp_path / 'ledger.jsonl', 'w') as f:
        for r in rows:
            f.write(json.dumps(r) + '\n')
    rep = bg.Report()
    bg.run_ledger(rep, str(tmp_path), 'on')
    (res,) = [(s, msg) for g, s, msg in rep.rows if g == 'G10r']
    return res


def test_g10r_judges_a_row_of_arm_R_as_before(tmp_path):
    for sw in ({'M8': True, 'look': 'boxel'}, {'M8': True, 'look': 'boxel', 'lw1': 'off'}):
        assert _g10r(tmp_path, sw, R_SHA)[0] == 'PASS', sw
        assert _g10r(tmp_path, sw, 'f' * 64)[0] == 'FAIL', sw
    m8_sha = m8_domain.sha(m8_domain.generate(LIVE))
    assert _g10r(tmp_path, {'M8': True, 'lw1': 'off'}, m8_sha, 'domain_pddlstream_m8.pddl')[0] == 'PASS'


@pytest.mark.parametrize('form', lw1_domain.LW1_FORMS)
def test_g10r_judges_a_form_against_its_own_file(tmp_path, form):
    sw = {'M8': True, 'look': 'boxel', 'lw1': form}
    want = look_domain.sha(lw1_domain.generate_lw1(LIVE, form))
    assert _g10r(tmp_path, sw, want, Path(lw1_domain.LW1_FILES[form]).name)[0] == 'PASS'
    status, msg = _g10r(tmp_path, sw, R_SHA)                   # arm R's file under a form
    assert status == 'FAIL' and f'lw1 {form}' in msg


def test_g10r_fails_a_value_that_is_no_form(tmp_path):
    status, msg = _g10r(tmp_path, {'M8': True, 'look': 'boxel', 'lw1': 'derived'}, R_SHA)
    assert status == 'FAIL' and "no form of LW1's planning model" in msg


# ----- 4. G10 static: a raise of the LW1 generator (review s3456, optional 4) ---

def _g10_static(monkeypatch, moved_anchor):
    """The rows of bridge_gates.run_domain, the gate arm R's static check
    runs.  With `moved_anchor` the gate's own copy of planning/lw1_domain.py
    sees arm R's text with one more line at the end of look's precondition,
    so the real _lw1_swap raises for both forms; arm R's generator (the
    gate's own copy of look_domain) is not touched."""
    if moved_anchor:
        gate_lw1 = bg._lw1_domain()
        real = gate_lw1.generate
        monkeypatch.setattr(gate_lw1, 'generate', lambda live, mode='boxel': real(live, mode).replace(
            "      (look_clear ?q ?h)\n    )\n", "      (look_clear ?q ?h)\n      (handempty)\n    )\n"))
        monkeypatch.setattr(bg, '_lw1_domain', lambda: gate_lw1)
    rep = bg.Report()
    bg.run_domain(rep)
    return rep.rows


def test_g10_static_makes_a_fail_row_of_a_raise_of_the_lw1_generator(monkeypatch):
    whole = _g10_static(monkeypatch, moved_anchor=False)
    n_forms = len(lw1_domain.LW1_FORMS)
    assert [s for _g, s, _m in whole] == ['INFO'] + ['PASS'] * (4 + n_forms)
    moved = _g10_static(monkeypatch, moved_anchor=True)     # no raise out of the gate
    # arm R's rows (the info row, M8, the boxel look, the centred look and, on
    # main 1cdbad8, the pick-blocker domain) are the rows of the untouched
    # gate, word for word; the LW1 rows come last
    assert moved[:-n_forms] == whole[:-n_forms]
    for form, (gate, status, msg) in zip(lw1_domain.LW1_FILES, moved[-n_forms:]):
        assert (gate, status) == ('G10', 'FAIL')
        assert Path(lw1_domain.LW1_FILES[form]).name in msg and f'the LW1 {form} delta' in msg
        assert 'ValueError: LW1 delta anchor occurs 0 times' in msg
