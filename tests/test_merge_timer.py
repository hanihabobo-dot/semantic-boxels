"""The merge timer (Hani 13 Dec 2026, measurement only): voxbox's merge of the
cells into boxels runs before each plan call, outside the planner's time.  It is
timed per plan call (world/voxbox.py MERGE_TIMES), summed per episode and
written into the run's summary beside the planning time (total_merge_time_s,
per_call_merge_time_s); the sweeps read it as merge_s.  What a run does is as
before."""
import json
import types
from pathlib import Path

import pytest

from console import run_logger
from world import uniform_grid as ug
from world import voxbox
from world import world_counts as wc
from test_voxbox import _scene

REPO = Path(__file__).resolve().parent.parent


@pytest.fixture(autouse=True)
def _reset():
    yield
    voxbox.configure('off')
    ug.configure('free')
    ug.configure_cell(None)


def test_each_merge_is_timed_once_and_a_run_starts_empty():
    grid, reg = _scene()
    voxbox.configure('on')
    assert voxbox.MERGE_TIMES == []
    first = voxbox.regions(reg, grid)
    second = voxbox.regions(reg, grid)
    assert len(voxbox.MERGE_TIMES) == 2 and all(t >= 0.0 for t in voxbox.MERGE_TIMES)
    assert sorted(first.boxels) == sorted(second.boxels)      # the merge is as before
    voxbox.configure('off')
    assert voxbox.MERGE_TIMES == []
    assert voxbox.regions(reg, grid) is reg and voxbox.MERGE_TIMES == []   # no merge, no time


def _summary(tmp_path):
    belief = types.SimpleNamespace(get_unknown_shadows=lambda: [],
                                   get_parked_shadows=lambda: [])
    run_logger.report_run_outcome(
        success=True, exit_reason='success', goal_kind='stack', goal=[], target_name=None,
        on_relations={}, belief=belief, plan_count=2, shadows=[],
        blocked_giveup_shadows=set(), plan_times=[0.5, 1.5], total_plan_time=2.0,
        physical_failures=[], physics_failures=[], run_config={'seed': 0},
        run_logger=types.SimpleNamespace(run_dir=tmp_path, log_path=None))
    return json.loads((tmp_path / wc.SUMMARY_FILE).read_text())


def test_the_summary_writes_the_merge_beside_the_planning_time(tmp_path, capsys):
    voxbox.configure('on')
    voxbox.MERGE_TIMES.extend([0.25, 0.125])
    s = _summary(tmp_path)
    assert s['total_planning_time_s'] == 2.0                  # the planner's time as it was
    assert s['total_merge_time_s'] == 0.375
    assert s['per_call_merge_time_s'] == [0.25, 0.125]
    assert 'Cumulative merge time    : 0.375s' in capsys.readouterr().out


def test_without_the_merge_the_summary_says_zero(tmp_path, capsys):
    s = _summary(tmp_path)
    assert s['total_merge_time_s'] == 0.0 and s['per_call_merge_time_s'] == []
    assert 'merge time' not in capsys.readouterr().out


def test_the_sweeps_read_it_as_merge_s():
    batch = (REPO / 'tampura_on_sb' / 'batch.py').read_text(encoding='utf-8')
    assert "row['merge_s'] = s.get('total_merge_time_s')" in batch
    campaign = (REPO / 'tools' / '_bridge_campaign.py').read_text(encoding='utf-8')
    assert "rec['merge_s'] = ts.get('total_merge_time_s')" in campaign
