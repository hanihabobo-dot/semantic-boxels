"""Plan A, step 4: the two looks of each LW1 form and their Python say the same
thing (sensing/lw1_look_spec.py), in the manner of
tests/test_look_correspondence.py's test of arm R's LOOK_SPEC.  A PDDL edit
without a spec entry, or an entry without a PDDL line, fails."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from planning import look_domain  # noqa: E402
from planning import lw1_domain  # noqa: E402
from sensing import lw1_look_spec  # noqa: E402
from sensing import look_action  # noqa: E402

CASES = [(f, a) for f in lw1_domain.LW1_FORMS for a in ('look', 'look_none')]


@pytest.mark.parametrize('form,action', CASES)
def test_the_spec_is_the_pddl_action(form, action):
    have = look_domain.action_specs(look_domain.read(lw1_domain.LW1_FILES[form]))[action]
    spec = lw1_look_spec.LW1_LOOK_SPECS[form][action]
    assert have['parameters'] == spec['parameters']
    assert have['pre'] == set(spec['pre'])
    assert have['eff'] == set(spec['eff'])
    assert have['eff_cond'] == spec['eff_cond']


@pytest.mark.parametrize('form,action', CASES)
def test_every_entry_says_what_python_does(form, action):
    spec = lw1_look_spec.LW1_LOOK_SPECS[form][action]
    for key, (kind, text) in spec['pre'].items():
        assert kind in ('static', 'check', 'render', 'model') and text, key
    for key, (kind, text) in spec['eff'].items():
        assert kind == 'write' and text, key


def test_arm_R_spec_is_untouched():
    """The LW1 specs are built from LOOK_SPEC; LOOK_SPEC itself still holds
    arm R's look exactly (the test of test_look_correspondence.py, here once
    more beside the new specs)."""
    have = look_domain.action_specs(look_domain.read(look_domain.GENERATED_FILE))['look']
    assert have['pre'] == {(n, True) for n in look_action.LOOK_SPEC['pre']}
    assert have['eff'] == set(look_action.LOOK_SPEC['eff'])
