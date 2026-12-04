"""tampura_on_sb/compare_cameras.py: the look counts and the three-column table
(standard library only; runs under any interpreter)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tampura_on_sb'))
import compare_cameras as cc  # noqa: E402


def test_look_stats_counts_repeats_and_the_longest_run():
    acts = ['pick(a)', 'place(a)', 'look(x)', 'look(y)', 'look(y)', 'look(y)', 'no-op()']
    assert cc.look_stats(acts) == (4, 2, 3)


def test_a_look_after_another_action_is_not_a_repeat():
    assert cc.look_stats(['look(x)', 'pick(a)', 'look(x)']) == (2, 0, 1)
    assert cc.look_stats([]) == (0, 0, 0)
    assert cc.look_stats(None) == (0, 0, 0)


def test_saw_target_reads_the_looks_log_or_says_none():
    assert cc.saw_target({}) is None
    assert cc.saw_target({'looks': [{'target_seen': True}, {'target_seen': False}, {'target_seen': True}]}) == 2


def row(arm, seed, success, actions=('pick(a)',), wall=100.0, camera=None, looks=None):
    r = {'arm': arm, 'seed': seed, 'status': 'success' if success else 'failure', 'success': success,
         'wall_s': wall, 'actions': list(actions), 'n_actions_executed': len(actions),
         'tampura_reward': success, 'world_held_and_home': success, 'target': 'orange_object',
         'target_source': 'S record', 'planning_s': 50.0, 'loadavg': {'start': [1.0, 1.0, 1.0]},
         't_equiv': 5, 't_first_reward': 4 if success else None}
    if camera:
        r['camera'] = camera
    if looks is not None:
        r['looks'] = looks
    return r


def test_the_table_pairs_the_three_columns_on_the_same_seeds():
    final1 = {}
    for s in range(4):
        final1[('S', s)] = row('S', s, True)
        final1[('T', s)] = row('T', s, s < 2, ['look(x)'] * 5 if s >= 2 else ['pick(a)'])
    final_hand = {('T', s): row('T', s, s < 3, ['look(x)'], camera='hand',
                                looks=[{'target_seen': s < 3}]) for s in range(4)}
    text = '\n'.join(cc.summarize(final1, final_hand))
    assert 'VARIANT B' not in text                                                      # no B rows given
    assert 'counted in all three columns: 4' in text
    assert 'PAIRS, SB vs TAMPURA hand camera: 4 pairs: both 3, only SB 1, only T-hand 0, neither 0' in text
    assert 'PAIRS, TAMPURA fixed vs hand camera: 4 pairs: both 2, only T-fixed 0, only T-hand 1, neither 1' in text
    assert 'CAVEAT FIRST' in text and 'DEVIATION D-1' in text
    assert 'seeds with a loop of 3 or more identical looks: 2 of 4 [2, 3]' in text      # T fixed
    assert 'looks whose image showed the target: 3 of 4 looks; seeds where some look showed it: 3 of 4' in text


def test_the_b_rows_get_a_table_of_their_own_and_stay_out_of_the_pairs():
    final1 = {(arm, s): row(arm, s, True) for s in range(3) for arm in ('S', 'T')}
    final_hand = {('T', s): row('T', s, s != 1, ['look(x)'], camera='hand', looks=[{'target_seen': True}])
                  for s in range(3)}
    final_b = {('T', s): row('T', s, True, ['look(x)'], camera='hand_looks', looks=[{'target_seen': True}])
               for s in range(2)}
    text = '\n'.join(cc.summarize(final1, final_hand, final_b))
    assert 'VARIANT B (camera hand_looks' in text
    assert 'Held(T): 2/2 = 1.00' in text and 'over seeds [0, 1]' in text
    assert 'same seeds, T fixed (batch 1): 2 of 2; T hand (camera hand): 1 of 2 run' in text
    assert 'PAIRS, SB vs TAMPURA hand camera: 3 pairs: both 2, only SB 1, only T-hand 0, neither 0' in text


def test_the_b_table_counts_the_hand_column_over_the_seeds_that_ran():
    final1 = {(arm, s): row(arm, s, True) for s in range(5) for arm in ('S', 'T')}
    final_hand = {('T', s): row('T', s, True, ['look(x)'], camera='hand', looks=[{'target_seen': True}])
                  for s in range(2)}                                    # a partial C batch: seeds 0 and 1 only
    final_b = {('T', s): row('T', s, True, ['look(x)'], camera='hand_looks', looks=[{'target_seen': True}])
               for s in range(5)}
    text = '\n'.join(cc.summarize(final1, final_hand, final_b))
    assert 'Held(T): 5/5 = 1.00' in text and 'over seeds [0, 1, 2, 3, 4]' in text
    assert 'same seeds, T fixed (batch 1): 5 of 5; T hand (camera hand): 2 of 2 run' in text     # not 2 of 5


def test_the_first_image_columns_read_the_scene_record():
    r = row('T', 0, True)
    r['scene'] = {'objects_in_first_image': ['a', 'b'], 'target_in_first_image': True, 'grid_cells_unseen': 289}
    assert cc.first_image(r) == (2, True, 289)
    assert cc.first_image({}) == (0, False, None)
