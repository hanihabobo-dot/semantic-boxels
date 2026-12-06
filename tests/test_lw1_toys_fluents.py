"""Plan A, form 2 (arm R's two fluents obj_at_boxel / obj_at_boxel_KIF):
PDDLStream with Fast Downward plans with the generated file as LW1's rules
say.  The 30 cases of step 0 of the build for this form, the two cases the
brief adds, and "switch off leaves R untouched": the same toys on arm R's own
generated text (tests/lw1_toys.py has the cases, the solve call and the check).

One process, about 20 s of solves; every case prints its row (its plan):

    python -m pytest -q tests/test_lw1_toys_fluents.py

The ids say where a case comes from: run1__ and run2__ are step 0's two
batches, added__ the brief's additions, switchoff__ arm R's own text.
"""
import pytest

import lw1_toys as toys

FORM = 'fluents'
CASES = toys.cases(FORM)
EXTRA = toys.extra_cases(FORM)
SWITCH_OFF = toys.switch_off_cases()


def test_the_cases_are_the_30_of_step_0():
    assert len(CASES) == 30
    assert [n for n in toys.OLD if n in CASES] == [n for n in toys.OLD
                                                    if n != 'one_view_never_known_both']


def test_the_pipeline_solve_arguments():
    """What every toy passes to solve(): the pipeline's own values, read from
    its code (the defaults of an episode)."""
    assert toys.pipeline_solve_kwargs() == {
        'algorithm': 'adaptive', 'unit_costs': False, 'planner': 'ff-astar2',
        'search_sample_ratio': 0.25, 'effort_weight': 1.0, 'initial_complexity': 3}


@toys.needs_solver
@pytest.mark.parametrize('name', [n for n in toys.OLD if n in CASES],
                         ids=lambda n: 'run1__' + n)
def test_step_0_case_of_run_1(name, tmp_path, monkeypatch, capsys):
    toys.run_case(FORM, name, CASES[name], tmp_path, monkeypatch, capsys)


@toys.needs_solver
@pytest.mark.parametrize('name', [n for n in CASES if n not in toys.OLD],
                         ids=lambda n: 'run2__' + n)
def test_step_0_case_of_run_2(name, tmp_path, monkeypatch, capsys):
    toys.run_case(FORM, name, CASES[name], tmp_path, monkeypatch, capsys)


@toys.needs_solver
@pytest.mark.parametrize('name', list(EXTRA), ids=lambda n: 'added__' + n)
def test_case_the_brief_adds(name, tmp_path, monkeypatch, capsys):
    toys.run_case(FORM, name, EXTRA[name], tmp_path, monkeypatch, capsys)


@toys.needs_solver
@pytest.mark.parametrize('name', list(SWITCH_OFF), ids=lambda n: 'switchoff__' + n)
def test_switch_off_leaves_R_untouched(name, tmp_path, monkeypatch, capsys):
    toys.run_case(FORM, name, SWITCH_OFF[name], tmp_path, monkeypatch, capsys)
