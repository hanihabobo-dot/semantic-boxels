"""Partial success beside clean success in every episode record.

Hani, 2026-12-01: "we need to log such cases in every eval we make as a
partial succes, i.e. goal achieved but such istances where held obejcts
droped suddenly or ran into another object".  world_counts.py builds
partial_success and partial_success_why in one place; wumpus/incidents.py
calls it.  Pure functions and small files: no simulator, no episode.
"""
import json

import pytest

from world import world_counts as wc
from wumpus import incidents as inc

DROP = {'object': 'green_object', 'phase': 'move', 't': 12.5,
        'how': 'left the finger pads with no release commanded'}
LOAD_HIT = {'object': 'red_object', 'phase': 'move', 't': 12.4,
            'moved_mm': 8.0, 'by': 'held blue_object'}
ARM_HIT = {'object': 'red_object', 'phase': 'pick', 't': 3.1,
           'moved_mm': 5.0, 'by': 'arm link 6'}
CHAIN = {'object': 'yellow_object', 'phase': 'move', 't': 12.6,
         'moved_mm': 4.0, 'by': 'knocked red_object'}


def _fields(success, drops=(), collisions=()):
    return wc.episode_fields(success, {'drops': list(drops),
                                       'collisions': list(collisions)})


# ----- the cases of the two fields ---------------------------------------

def test_a_failure_is_never_a_partial_success():
    for f in (_fields(False), _fields(False, [DROP], [LOAD_HIT]),
              wc.not_detected(False), wc.kinematic_arm_fields(False)):
        assert f['partial_success'] is False
        assert f['partial_success_why'] == []


def test_a_clean_success_is_not_partial():
    f = _fields(True)
    assert (f['clean_success'], f['partial_success']) == (True, False)
    assert f['partial_success_why'] == []


def test_a_drop_only():
    f = _fields(True, [DROP])
    assert (f['clean_success'], f['partial_success']) == (False, True)
    assert f['partial_success_why'] == ['held object dropped']


def test_the_load_hit_another_object():
    f = _fields(True, [], [LOAD_HIT])
    assert (f['clean_success'], f['partial_success']) == (False, True)
    assert f['partial_success_why'] == ['held object hit another object']


def test_the_arm_hit_an_object():
    f = _fields(True, [], [ARM_HIT])
    assert f['partial_success'] is True
    assert f['partial_success_why'] == ['arm hit an object']


def test_a_chain_or_a_monitor_event_cannot_tell_load_from_arm():
    assert _fields(True, [], [CHAIN])['partial_success_why'] == ['object knocked']
    f = wc.episode_fields(True, {'drops': [], 'collisions': []},
                          integrity_events=[{'kind': 'knocked_off_table',
                                             'object': 'blue_object',
                                             'label': 'place'}])
    assert f['partial_success'] is True
    assert f['partial_success_why'] == ['object knocked']


def test_every_word_once_in_a_fixed_order():
    f = _fields(True, [DROP, DROP], [CHAIN, ARM_HIT, LOAD_HIT, ARM_HIT])
    assert f['partial_success_why'] == [
        'held object dropped', 'held object hit another object',
        'arm hit an object', 'object knocked']


def test_unknown_counts_are_not_known_never_false():
    f = wc.not_detected(True)
    assert f['partial_success'] is None and f['partial_success_why'] == []
    # TAMPURA's planner arm: the carry is kinematic (no drop), their
    # execution reports no collision
    k = wc.kinematic_arm_fields(True)
    assert (k['drops'], k['collisions'], k['partial_success']) == (0, None, None)
    # with their own collision report the count is known
    assert wc.kinematic_arm_fields(True, collisions=0)['partial_success'] is False
    assert wc.kinematic_arm_fields(True, collisions=2)['partial_success'] is True


def test_a_counted_event_is_enough_beside_an_unknown_count():
    assert wc.partial(True, 1, None) is True
    assert wc.partial(True, None, 2) is True
    assert wc.partial(True, 0, None) is None
    assert wc.partial(True, None, 0) is None


@pytest.mark.parametrize('success', [True, False])
@pytest.mark.parametrize('drops', [0, 1, 3])
@pytest.mark.parametrize('collisions', [0, 1, 2])
def test_known_counts_success_is_clean_or_partial_never_both(success, drops,
                                                              collisions):
    clean = wc.clean(success, drops, collisions)
    partial = wc.partial(success, drops, collisions)
    assert success == (clean or partial)
    assert not (clean and partial)


def test_the_two_fields_are_in_every_builder():
    for f in (wc.not_detected(True), _fields(True),
              wc.kinematic_arm_fields(True),
              wc.with_success(_fields(True, [DROP]), False),
              wc.of_record(_fields(True, [DROP]), True)):
        assert set(wc.PARTIAL_FIELDS) <= set(f)


# ----- partial_only_empty_hand_hit (Hani, 2026-12-01) ----------------------

EMPTY_HIT = {**ARM_HIT, 'hand': []}
LOADED_HIT = {**ARM_HIT, 'object': 'cup', 'hand': ['blue_object']}
EMPTY_CHAIN = {**CHAIN, 'hand': []}


def _empty(f):
    return f[wc.EMPTY_HAND_FIELD]


def test_empty_hand_hits_only():
    assert _empty(_fields(True, [], [EMPTY_HIT])) is True
    # what the empty arm's hit knocked on follows it
    assert _empty(_fields(True, [], [EMPTY_HIT, EMPTY_CHAIN])) is True
    f = _fields(True, [], [EMPTY_HIT, EMPTY_HIT])
    assert f['partial_success_why'] == ['arm hit an object'] and _empty(f) is True


def test_any_other_reason_is_false():
    assert _empty(_fields(True, [DROP], [EMPTY_HIT])) is False
    assert _empty(_fields(True, [DROP])) is False
    assert _empty(_fields(True, [], [EMPTY_HIT, LOAD_HIT])) is False
    # an arm link hit with a load in the hand is no empty-hand hit
    f = _fields(True, [], [LOADED_HIT])
    assert f['partial_success_why'] == ['arm hit an object'] and _empty(f) is False


def test_not_partial_is_none_and_unrecorded_is_not_known():
    for f in (_fields(True), _fields(False, [], [EMPTY_HIT]), wc.not_detected(True)):
        assert _empty(f) is None
    # an arm hit recorded before telemetry noted the hand
    assert _empty(_fields(True, [], [ARM_HIT])) is None
    assert _empty(_fields(True, [], [EMPTY_HIT, ARM_HIT])) is None
    # a monitor event and a chain with no root say nothing of the hand
    mon = wc.episode_fields(True, {'drops': [], 'collisions': [EMPTY_HIT]},
                            integrity_events=[{'kind': 'knocked_off_table',
                                               'object': 'blue_object'}])
    assert _empty(mon) is None
    assert _empty(_fields(True, [], [EMPTY_CHAIN])) is None


def test_the_field_survives_a_flat_row_and_another_verdict():
    rec = _fields(True, [], [EMPTY_HIT])
    row = wc.of_record(rec, True)
    assert _empty(row) is True
    flat = {k: row[k] for k in wc.FIELDS + wc.PARTIAL_FIELDS}
    assert _empty(wc.of_record(flat, True)) is True
    assert _empty(wc.of_record(flat, False)) is None
    assert _empty(wc.with_success(rec, False)) is None
    # a row from before the field: from its events, else not known
    old = {'success': True, **{k: v for k, v in rec.items() if k != wc.EMPTY_HAND_FIELD}}
    assert _empty(wc.with_partial(old)) is True
    assert _empty(wc.with_partial({'success': True, 'drops': 0, 'collisions': 1,
                                   'partial_success_why': ['arm hit an object']})) is None


def test_the_count_line_says_how_many_only_from_empty_hand_hits():
    rows = [{'seed': 1, 'success': True, **_fields(True, [], [EMPTY_HIT])},
            {'seed': 2, 'success': True, **_fields(True, [], [LOADED_HIT])},
            {'seed': 3, 'success': True, **_fields(True, [], [EMPTY_HIT, EMPTY_CHAIN])},
            {'seed': 4, 'success': True, **_fields(True)}]
    assert wc.partial_line(rows) == (
        'partial success 3 of 4: 1 (arm hit an object), 2 (arm hit an object), '
        '3 (arm hit an object; object knocked); of which 2 only from empty-hand '
        'arm hits: 1, 3')


def test_wumpus_empty_hand_is_false_or_not_known():
    class Env:
        drops, collisions = 0, 1
        incidents = [{'kind': 'collision', 'how': 'the arm touched it'}]
    assert _empty(inc.record(Env(), True)) is None
    Env.incidents = [{'kind': 'collision', 'how': 'the chassis entered its box'}]
    assert _empty(inc.record(Env(), True)) is False
    assert _empty(inc.fields(True, 1, 0)) is False


# ----- another success verdict, and old records ---------------------------

def test_another_success_verdict_recomputes_partial_success():
    f = _fields(True, [DROP], [LOAD_HIT])
    g = wc.with_success(f, False)
    assert (g['partial_success'], g['partial_success_why']) == (False, [])
    h = wc.with_success(_fields(False, [DROP], [LOAD_HIT]), True)
    assert h['partial_success'] is True
    assert h['partial_success_why'] == ['held object dropped',
                                        'held object hit another object']


def test_of_record_keeps_the_words_without_the_events():
    rec = _fields(True, [], [ARM_HIT])
    row = wc.of_record(rec, True)
    assert 'collision_events' not in row and 'drop_events' not in row
    assert row['partial_success_why'] == ['arm hit an object']
    # a flat row (no events) under another verdict and back keeps its words
    flat = {k: row[k] for k in wc.FIELDS + wc.PARTIAL_FIELDS}
    assert wc.of_record(flat, True)['partial_success_why'] == ['arm hit an object']


def test_an_old_record_without_the_fields_is_derived():
    old = {'success': True, 'drops': 1, 'collisions': 1,
           'drop_events': [DROP], 'collision_events': [LOAD_HIT],
           'clean_success': False}
    got = wc.with_partial(old)
    assert got['partial_success'] is True
    assert got['partial_success_why'] == ['held object dropped',
                                          'held object hit another object']
    assert 'partial_success' not in old                 # a copy
    # counts only, no events: it cannot tell what knocked
    flat = wc.with_partial({'success': True, 'drops': 0, 'collisions': 2})
    assert flat['partial_success_why'] == ['object knocked']
    # an old clean success, an old failure, an old success nobody watched
    assert wc.with_partial({'success': True, 'drops': 0, 'collisions': 0}
                           )['partial_success'] is False
    assert wc.with_partial({'success': False, 'drops': 2, 'collisions': 0}
                           )['partial_success'] is False
    assert wc.with_partial({'success': True, 'drops': None,
                            'collisions': None})['partial_success'] is None
    # a record that carries the fields is returned as it is
    new = _fields(True, [DROP])
    assert wc.with_partial(new) is new


def test_an_old_summary_in_a_run_directory_still_loads(tmp_path):
    fields = _fields(True, [DROP], [ARM_HIT])
    old = {k: v for k, v in fields.items() if k not in wc.PARTIAL_FIELDS}
    (tmp_path / wc.SUMMARY_FILE).write_text(
        json.dumps({'success': True, **old}), encoding='utf-8')
    got = wc.from_run_dir(str(tmp_path))
    assert got['partial_success'] is True
    assert got['partial_success_why'] == ['held object dropped',
                                          'arm hit an object']
    # the bridge campaign's read of a driver record from before the fields
    got = wc.from_bridge_episode({'success': True, **old}, str(tmp_path), True)
    assert got['partial_success'] is True


# ----- the count line of a summary ----------------------------------------

def test_the_count_line_names_the_partial_seeds():
    rows = [{'seed': 3, 'success': True, **_fields(True, [DROP])},
            {'seed': 4, 'success': True, **_fields(True)},
            {'seed': 5, 'success': False, **_fields(False, [DROP])},
            {'seed': 7, 'success': True, 'drops': 0, 'collisions': 1},   # old
            {'seed': 8, 'success': True, **wc.kinematic_arm_fields(True)}]
    assert wc.partial_line(rows) == (
        'partial success 2 of 5: 3 (held object dropped), 7 (object knocked); '
        'of which 0 only from empty-hand arm hits (1 not known: whether the '
        'hand was empty was not recorded) (1 success(es) not known: drops or '
        'collisions not detected)')
    assert wc.partial_line([]) == 'partial success 0 of 0'
    assert wc.partial_line(rows[:1], label=lambda r: f"s{r['seed']}") == (
        'partial success 1 of 1: s3 (held object dropped); of which 0 only '
        'from empty-hand arm hits')


def test_the_count_line_follows_the_summarys_own_success():
    # a row recorded as a success that the summary's own test fails
    row = {'seed': 1, 'ok': False, **_fields(True, [DROP])}
    assert wc.partial_line([row], success='ok') == 'partial success 0 of 1'


# ----- Wumpus --------------------------------------------------------------

def test_wumpus_fields_carry_the_same_two_fields():
    assert inc.fields(True, 0, 0)['partial_success'] is False
    assert inc.fields(False, 1, 1)['partial_success'] is False
    assert inc.fields(True, None, None)['partial_success'] is None
    f = inc.fields(True, 1, 0)
    assert (f['partial_success'], f['partial_success_why']) == \
        (True, ['held object dropped'])


def test_wumpus_words_come_from_the_incidents():
    class Env:
        drops, collisions = 1, 3
        incidents = [
            {'kind': 'collision', 'how': 'the arm touched it'},
            {'kind': 'drop', 'how': 'the bar left the gripper (pads [], bar z 0.1)'},
            {'kind': 'collision', 'how': 'the chassis entered its box'},
            {'kind': 'collision', 'how': 'the bar moved 9 mm, never held'},
            {'kind': 'collision', 'how': 'the arm touched it'}]
    r = inc.record(Env(), True)
    assert r['partial_success'] is True
    assert r['partial_success_why'] == [
        'arm hit an object', 'held object dropped', 'robot base hit an object',
        'object knocked']
    assert inc.record(Env(), False)['partial_success_why'] == []


def test_wumpus_old_records_and_the_count_line():
    old = [{'block': 1, 'outcome': 'success', 'drops': 0, 'collisions': 1,
            'clean_success': False,
            'incidents': [{'kind': 'collision', 'how': 'the arm touched it'}]},
           {'block': 2, 'outcome': 'death', 'drops': 0, 'collisions': 1,
            'clean_success': False, 'incidents': []},
           {'block': 3, 'passed': True, 'drops': 0, 'collisions': 0,
            'clean_success': True, 'incidents': []},
           {'block': 4, 'outcome': {'outcome': 'success', 'reason': ''},
            'drops': None, 'collisions': None, 'clean_success': None}]
    got = [inc.with_partial(r)['partial_success'] for r in old]
    assert got == [True, False, False, None]
    assert inc.count_line(old, lambda r: 'h%03d' % r['block']) == (
        'partial success 1 of 4: h001 (arm hit an object); of which 0 only from '
        'empty-hand arm hits (1 not known: whether the hand was empty was not '
        'recorded) (1 success(es) not known: drops or collisions not detected)')
    assert inc.line(old[0]).endswith('partial success yes (arm hit an object)')


# ----- the wiring: runners and summaries ----------------------------------

def test_with_partial_takes_the_fields_again_under_a_given_success():
    f = _fields(True, [DROP])
    assert wc.with_partial(f, success=False)['partial_success'] is False


def _sweep_cell(sweep, tag, summary):
    d = sweep / 'cells' / tag
    d.mkdir(parents=True)
    (d / 'timing_summary.json').write_text(json.dumps(summary), encoding='utf-8')


def test_eval_runner_aggregate_writes_the_columns_and_derives_old_rows(tmp_path, capsys):
    import csv
    from evaluation import eval_runner as er
    base = {'scene': 'random-pairs', 'goal': 'holding', 'baseline': 'semantic'}
    _sweep_cell(tmp_path, 'new', {**base, 'seed': 1, 'success': True,
                                  **_fields(True, [DROP], [LOAD_HIT])})
    old = {k: v for k, v in _fields(True, [], [ARM_HIT]).items()
           if k not in wc.PARTIAL_FIELDS}
    _sweep_cell(tmp_path, 'old', {**base, 'seed': 2, 'success': True, **old})
    _sweep_cell(tmp_path, 'clean', {**base, 'seed': 3, 'success': True, **_fields(True)})
    _sweep_cell(tmp_path, 'before_counts', {**base, 'seed': 4, 'success': True})
    er.aggregate(tmp_path)
    for name in ('partial_success', 'partial_success_why'):
        assert name in er.PRIMARY_COLUMNS
    with (tmp_path / 'aggregated.csv').open(encoding='utf-8') as f:
        rows = {r['seed']: r for r in csv.DictReader(f)}
    assert rows['1']['partial_success'] == 'True'
    assert rows['1']['partial_success_why'] == \
        'held object dropped; held object hit another object'
    assert (rows['2']['partial_success'], rows['2']['partial_success_why']) == \
        ('True', 'arm hit an object')
    assert (rows['3']['partial_success'], rows['3']['clean_success']) == ('False', 'True')
    assert rows['4']['partial_success'] == ''           # not known: never False
    jl = [json.loads(x) for x in
          (tmp_path / 'aggregated.jsonl').read_text(encoding='utf-8').splitlines()]
    assert all(isinstance(r['partial_success_why'], list) for r in jl)
    out = capsys.readouterr().out
    assert 'success 4 of 4, clean success 1 of 4, partial success 2 of 4' in out
    assert 'seed 1 (held object dropped; held object hit another object)' in out
    assert '1 success(es) not known' in out


def test_bridge_campaign_lines_per_arm_and_the_planner_arm_is_not_known():
    import sys
    sys.path.insert(0, 'tools')
    import _bridge_campaign as bc
    recs = [{'arm': 'O', 'rep': 1, 'seed': 0, 'success': True, **_fields(True, [DROP])},
            {'arm': 'O', 'rep': 1, 'seed': 1, 'success': True, **_fields(True)},
            {'arm': 'T', 'rep': 1, 'seed': 0, 'success': True,
             **wc.kinematic_arm_fields(True)},
            {'arm': 'T', 'rep': 1, 'seed': 1, 'success': False,
             **wc.kinematic_arm_fields(False)}]
    assert bc.partial_lines(recs) == [
        'O rep 1: success 2 of 2, clean success 1 of 2, partial success 1 of 2: '
        '0 (held object dropped); of which 0 only from empty-hand arm hits',
        'T rep 1: success 1 of 2, clean success 0 of 2, partial success 0 of 2 '
        '(1 success(es) not known: drops or collisions not detected)']


def test_gen_scene_eval_takes_partial_success_under_each_views_success():
    import sys
    sys.path.insert(0, 'tools')
    import gen_scene_eval as gse
    rec = _fields(True, [], [LOAD_HIT])
    row = {'seed': 5, 'rep': 0, 'success': False, 'capped_success': True, 'rec': rec,
           **wc.of_record(rec, False)}
    assert row['partial_success'] is False              # the row's own verdict: a failure
    got = gse.partial_of(row, row['capped_success'])
    assert got['partial_success'] is True
    assert got['partial_success_why'] == ['held object hit another object']
    assert gse.partial_of(row, False)['partial_success'] is False