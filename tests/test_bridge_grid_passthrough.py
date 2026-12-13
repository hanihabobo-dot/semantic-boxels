"""The full grid and voxbox on Find Die (Hani, 13 Dec 2026): the bridge
driver passes the pipeline's flags of the grid of cells only through.

--baseline, --grid-scope, --grid-merge and --grid-cell-cm are flags of the
pipeline (pipeline_args).  The find_dice driver
(tampura_bridge/run_bridge_on_finddice.py) takes them with the pipeline's
defaults and writes them among the episode's switches, the cell size only
when given; policy.py turns every switch into a pipeline flag, hands main()
the baseline (main()'s refusals of the grid of cells only test that
argument) and the domain choice the cells switch, and writes grid_scope
'cells' into the episode's ledger row, where G10r (tools/bridge_gates.py)
reads that the run had to load the cells domain.  No simulator and no
episode: the driver and policy.py are read from their source; the domain
files, main()'s domain check and the ledger gate are the real ones.
"""
import ast
import importlib.util
import os
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from console import run_logger  # noqa: E402
from planning import look_domain  # noqa: E402
from planning import lw1_domain  # noqa: E402
from planning import m8_domain  # noqa: E402
from sensing import pose_belief  # noqa: E402
from world import uniform_grid  # noqa: E402
from test_bridge_corridor_passthrough import SWITCH_VALUES, _pipeline_argv  # noqa: E402

DRIVER = ROOT / 'tampura_bridge' / 'run_bridge_on_finddice.py'
POLICY = ROOT / 'tampura_bridge' / 'policy.py'

_spec = importlib.util.spec_from_file_location(
    'bridge_gates_grid', os.path.join(ROOT, 'tools', 'bridge_gates.py'))
bg = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(bg)

# The two arms as the Find Die kit runs them: 5 cm cells, the interior
# regions off (coordinator, 13 Dec 2026 01:3x).
FULL_GRID = {'baseline': 'uniform', 'grid_scope': 'cells', 'grid_merge': 'off',
             'grid_cell_cm': '5', 'interior_regions': 'off'}
VOXBOX = dict(FULL_GRID, grid_merge='on')

LIVE = m8_domain.read(m8_domain.LIVE_FILE)
CELLS_TEXT = look_domain.generate(LIVE, 'boxel', cells=True)
LOOK_TEXT = look_domain.generate(LIVE, 'boxel')


def _tree(path):
    return ast.parse(path.read_text(encoding='utf-8'))


def _add_argument(flag):
    """The keywords of the driver's ap.add_argument(flag, ...) call (a
    keyword that is no literal, as type=float, by its source text)."""
    found = []
    for node in ast.walk(_tree(DRIVER)):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                and node.func.attr == 'add_argument' and node.args
                and isinstance(node.args[0], ast.Constant)
                and node.args[0].value == flag):
            kw = {}
            for k in node.keywords:
                try:
                    kw[k.arg] = ast.literal_eval(k.value)
                except ValueError:
                    kw[k.arg] = ast.unparse(k.value)
            found.append(kw)
    assert len(found) == 1, f"{flag}: {len(found)} add_argument calls"
    return found[0]


def _one_call(path, func):
    (call,) = [n for n in ast.walk(_tree(path))
               if isinstance(n, ast.Call) and ast.unparse(n.func) == func]
    return call


@pytest.mark.parametrize('flag,dest,choices', [
    ('--baseline', 'baseline', ('semantic', 'uniform')),
    ('--grid-scope', 'grid_scope', ('free', 'cells')),
    ('--grid-merge', 'grid_merge', ('off', 'on')),
])
def test_the_driver_takes_the_pipeline_flag_with_its_default(flag, dest, choices):
    kw = _add_argument(flag)
    assert tuple(kw['choices']) == choices
    # The pipeline's own default: a bridge run without the flag runs as
    # every bridge run before it did.
    assert kw['default'] == getattr(run_logger.parse_pipeline_args(['--no-gui']), dest)
    for value in choices:
        assert getattr(run_logger.parse_pipeline_args(['--no-gui', flag, value]), dest) == value


def test_the_driver_takes_the_cell_size_unset_by_default():
    kw = _add_argument('--grid-cell-cm')
    assert kw['type'] == 'float' and kw['default'] is None
    assert run_logger.parse_pipeline_args(['--no-gui']).grid_cell_cm is None


def test_the_driver_writes_the_switches_and_the_record_carries_them():
    src = DRIVER.read_text(encoding='utf-8')
    for line in ("    cfg.switches['baseline'] = a.baseline\n",
                 "    cfg.switches['grid_scope'] = a.grid_scope\n",
                 "    cfg.switches['grid_merge'] = a.grid_merge\n",
                 # the cell size only when asked: a None is no pipeline flag
                 "    if a.grid_cell_cm is not None:\n"
                 "        cfg.switches['grid_cell_cm'] = f\"{a.grid_cell_cm:g}\"\n"):
        assert src.count(line) == 1, line
    # bridge_episode.json is the record of a bridge run's switches (BF#41).
    assert "'switches': dict(cfg.switches)" in src


@pytest.mark.parametrize('arm,merge', [(FULL_GRID, 'off'), (VOXBOX, 'on')])
def test_the_pipeline_parses_the_bridge_argv_of_each_arm(arm, merge):
    args = run_logger.parse_pipeline_args(_pipeline_argv(dict(SWITCH_VALUES, **arm)))
    assert (args.baseline, args.grid_scope, args.grid_merge) == ('uniform', 'cells', merge)
    assert args.grid_cell_cm == 5.0
    assert args.interior_regions == 'off'
    # what main() needs beside them: the boxel look, no LW1 form, no pick blockers
    assert (args.look, args.lw1, args.pick_blockers) == ('boxel', 'off', 'off')


def test_the_cell_size_is_written_as_the_pipeline_reads_it():
    for given, written in ((5.0, '5'), (10.0, '10'), (3.0, '3'), (2.5, '2.5')):
        assert f"{given:g}" == written
        assert float(written) == given


def test_policy_hands_main_the_baseline():
    call = _one_call(POLICY, 'test_full_pipeline.main')
    kw = {k.arg: ast.unparse(k.value) for k in call.keywords}
    assert kw['baseline'] == "cfg.switches.get('baseline', 'semantic')"


def test_policy_hands_the_domain_choice_the_cells_switch():
    call = _one_call(POLICY, 'look_domain.domain_file')
    # the three positional arguments stay as tests/test_pick_blockers.py pins them
    assert len(call.args) == 3
    assert {k.arg: ast.unparse(k.value) for k in call.keywords} == {
        'cells': "cfg.switches.get('grid_scope', 'free') == 'cells'"}
    # the file a cells run then loads: the cells domain, regenerated
    assert look_domain.domain_file('boxel', True, False, cells=True) == look_domain.CELLS_FILE
    assert look_domain.read(look_domain.CELLS_FILE) == CELLS_TEXT


def test_policy_names_cells_in_the_episode_row_only_then():
    (call,) = [n for n in ast.walk(_tree(POLICY))
               if isinstance(n, ast.Call) and ast.unparse(n.func) == 'ledger_event'
               and n.args and isinstance(n.args[0], ast.Constant)
               and n.args[0].value == 'episode']
    kw = {k.arg: ast.unparse(k.value) for k in call.keywords}
    assert kw == {'seed': 'cfg.seed', 'scene_file': 'cfg.scene_file',
                  None: "{'grid_scope': 'cells'} if cfg.switches.get('grid_scope') == 'cells' else {}"}


@pytest.mark.parametrize('scope,domain,ok', [
    ('cells', look_domain.CELLS_FILE, True),
    ('cells', look_domain.GENERATED_FILES['boxel'], False),
    ('free', look_domain.CELLS_FILE, False),
    ('free', look_domain.GENERATED_FILES['boxel'], True),
])
def test_main_checks_the_loaded_domain_against_the_scope(monkeypatch, scope, domain, ok):
    """main()'s own check (test_full_pipeline.check_domain_matches_switches),
    compiled alone as tests/test_pick_blockers.py does it."""
    monkeypatch.setitem(pose_belief.SWITCHES, 'M8', True)
    monkeypatch.setattr(uniform_grid, 'SCOPE', scope)
    text = (ROOT / 'test_full_pipeline.py').read_text(encoding='utf-8')
    (fn,) = [n for n in ast.walk(ast.parse(text)) if isinstance(n, ast.FunctionDef)
             and n.name == 'check_domain_matches_switches']
    names = {'os': os, 'm8_domain': m8_domain, 'look_domain': look_domain,
             'lw1_domain': lw1_domain, 'pose_belief': pose_belief,
             'uniform_grid': uniform_grid}
    exec(compile(ast.Module(body=[fn], type_ignores=[]), 'test_full_pipeline.py', 'exec'), names)
    st = SimpleNamespace(setup=SimpleNamespace(domain_file=domain, look_mode='boxel',
                                               pick_blockers=False, lw1_form='off'))
    if ok:
        names['check_domain_matches_switches'](st)
    else:
        with pytest.raises(ValueError, match='does not match --grid-scope'):
            names['check_domain_matches_switches'](st)


def _rows(domain, text, cells):
    """An episode's ledger rows as G10r reads them: the bridge's episode row
    and the planner's domain row (planning/planner_setup.py)."""
    return [{'kind': 'episode', 'seed': 165, 'scene_file': 'scene',
             **({'grid_scope': 'cells'} if cells else {})},
            {'kind': 'domain', 'file': os.path.basename(domain),
             'sha': look_domain.sha(text),
             'switches': {'M8': True, 'look': 'boxel', 'lw1': 'off'}}]


def _g10r(rows):
    report = bg.Report()
    bg.ledger_domain(report, rows)
    (row,) = [r for r in report.rows if r[0] == 'G10r']
    return row[1], row[2]


def test_g10r_passes_a_cells_run_that_loaded_the_cells_domain():
    status, detail = _g10r(_rows(look_domain.CELLS_FILE, CELLS_TEXT, cells=True))
    assert status == 'PASS', detail


def test_g10r_fails_a_cells_run_that_loaded_the_look_domain():
    status, detail = _g10r(_rows(look_domain.GENERATED_FILES['boxel'], LOOK_TEXT, cells=True))
    assert status == 'FAIL' and 'cells' in detail, detail


def test_g10r_judges_a_run_without_cells_as_before():
    assert _g10r(_rows(look_domain.GENERATED_FILES['boxel'], LOOK_TEXT, cells=False))[0] == 'PASS'
    assert _g10r(_rows(look_domain.CELLS_FILE, CELLS_TEXT, cells=False))[0] == 'FAIL'
