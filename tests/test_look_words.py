"""The look's step in plain words on the console, like every other step.

A run with the look printed the step raw ("look blue_object
shadow_of_red_object free_000") where the other steps read as sentences.
look ?o ?h ?v ?q names the target, the hidden space and the boxel the
camera looks from; the centred look has no ?v.
"""
from console import console_ui


def test_the_look_from_a_boxel_reads_as_a_sentence():
    said = console_ui.describe_step(
        'look', ['blue_object', 'shadow_of_red_object', 'free_000', 'cfg:q3'])
    assert said == ('Looking into the space behind `red_object` for `blue_object` '
                    'from a free spot')


def test_the_centred_look_reads_as_a_sentence():
    said = console_ui.describe_step('look', ['dice', 'interior_of_cup', 'cfg:q3'])
    assert said == 'Looking into the space under `cup` for `dice`'


def test_a_look_in_the_plan_reads_like_a_sense_and_its_move_is_implied():
    plan = [('move', 'free_000'),
            ('look', 'blue_object', 'shadow_of_red_object', 'free_000', 'cfg:q3')]
    assert console_ui.intention(plan) == 'look behind `red_object` for `blue_object`'


def test_a_look_without_its_names_stays_as_it_was():
    assert console_ui.describe_step('look', ['blue_object']) == 'look blue_object'


def test_a_look_that_ran_counts_as_done_and_says_so():
    # it printed the raw status 'look_outcome' and counted the look as failed
    assert 'look_outcome' in console_ui._COMPLETED
    assert console_ui._STATUS_TEXT['look_outcome'] == 'replanning on what I saw'


def test_lw1s_look_none_reads_as_the_same_look_planned_as_not_there():
    said = console_ui.describe_step(
        'look_none', ['dice', 'shadow_of_b_cups_ud', 'free_004', 'cfg:q3'])
    assert said == ('Looking into the space behind `b_cups_ud` for `dice` from a free spot; '
                    'the plan assumes it is not there')
    plan = [('move', 'free_004'), ('look_none', 'dice', 'shadow_of_b_cups_ud', 'free_004', 'cfg:q3')]
    assert console_ui.intention(plan) == 'check that `dice` is not behind `b_cups_ud`'
