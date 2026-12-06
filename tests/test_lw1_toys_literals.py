"""Plan A, form 1 (real knowledge literals K_at / Kn_at, the arm's default):
PDDLStream with Fast Downward plans with the generated file as LW1's rules
say.  The 34 cases of step 0 of the build for this form, plus the two cases
the brief adds (tests/lw1_toys.py has the cases, the solve call and the check).

One process, about 20 s of solves; every case prints its row (its plan):

    python -m pytest -q tests/test_lw1_toys_literals.py

The ids say where a case comes from: run1__ and run2__ are step 0's two
batches, added__ the brief's additions.
"""
import pytest

import lw1_toys as toys

FORM = 'literals'
CASES = toys.cases(FORM)
EXTRA = toys.extra_cases(FORM)


def test_the_cases_are_the_34_of_step_0():
    assert len(CASES) == 34
    assert [n for n in toys.OLD if n in CASES] == toys.OLD and len(toys.OLD) == 17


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
