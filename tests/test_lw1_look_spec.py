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


# The whole look_none action as each generated file holds it, read as text
# and not through look_domain.action_specs (review s3456, required change 5;
# review s12, T5: the contract must not rest on action_specs alone).  The
# two lines the review names are the last line of the precondition (the
# model line: the assumed outcome is not known false) and the `when` line.
LOOK_NONE_PRE = """\
  (:action look_none
    :parameters (?o ?h ?v ?q)
    :precondition (and
      (look_for ?o ?h)
      (Config ?q)
      (Boxel ?v)
      (handempty)
      (at_config ?q)
      (config_for_boxel ?q ?v)
      (look_clear ?q ?h)
"""
LOOK_NONE_TEXT = {
    'literals': LOOK_NONE_PRE + """\
      (not (K_at ?o ?h))
    )
    :effect (and
      (forall (?r)
        (when (and (look_for ?o ?r) (look_clear ?q ?r) (not (K_at ?o ?r)))
          (Kn_at ?o ?r)))
      (increase (total-cost) 1)
    )
  )
""",
    'fluents': LOOK_NONE_PRE + """\
      (not (obj_at_boxel ?o ?h))
    )
    :effect (and
      (forall (?r)
        (when (and (look_for ?o ?r) (look_clear ?q ?r))
          (obj_at_boxel_KIF ?o ?r)))
      (increase (total-cost) 1)
    )
  )
""",
}


def _action_text(text, name):
    """The lines of one action of a domain text, from its `(:action` line to
    the line that closes it."""
    lines = text.splitlines()
    start = lines.index(f"  (:action {name}")
    end = lines.index("  )", start)
    return lines[start:end + 1]


@pytest.mark.parametrize('form', lw1_domain.LW1_FORMS)
def test_look_none_is_this_text_in_the_generated_file(form):
    text = Path(lw1_domain.LW1_FILES[form]).read_text(encoding='utf-8')
    have, want = _action_text(text, 'look_none'), LOOK_NONE_TEXT[form].splitlines()
    assert have[10] == want[10]                 # the precondition's model line
    assert have[14] == want[14]                 # the `when` line
    assert want[10].strip() in ('(not (K_at ?o ?h))', '(not (obj_at_boxel ?o ?h))')
    assert want[14].strip().startswith('(when (and (look_for ?o ?r) (look_clear ?q ?r)')
    assert have == want                         # and every other line of the action


def test_arm_R_spec_is_untouched():
    """The LW1 specs are built from LOOK_SPEC; LOOK_SPEC itself still holds
    arm R's look exactly (the test of test_look_correspondence.py, here once
    more beside the new specs)."""
    have = look_domain.action_specs(look_domain.read(look_domain.GENERATED_FILE))['look']
    assert have['pre'] == {(n, True) for n in look_action.LOOK_SPEC['pre']}
    assert have['eff'] == set(look_action.LOOK_SPEC['eff'])
