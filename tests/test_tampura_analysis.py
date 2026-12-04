"""tampura_on_sb/analysis.py: the tables of a batch of both arms on our table
(card C2), on hand-made rows.  Standard library only; runs under any
interpreter."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tampura_on_sb'))
import analysis  # noqa: E402

SCENE = {'target_replica': 'blue_object', 'target_matches_replica': True, 'grid_cells': 4020,
         'objects_below_grid_x': [], 'footprints_below_grid_x': [], 'start_conf_touches': [],
         'hidden_by_generator': ['orange_object', 'blue_object'],
         'hidden_by_oracle': ['orange_object', 'blue_object'],
         'target_pixels_in_first_image': 0, 'target_pixels_in_our_first_image': 0,
         'start_view': {'position_gap_mm': 0.2, 'axis_gap_deg': 0.01}}


def s_row(seed, success, status=None, target='blue_object', wall=100.0, **kw):
    r = {'arm': 'S', 'seed': seed, 'status': status or ('success' if success else 'failure'),
         'success': success, 'wall_s': wall, 'target': target, 'cap_s': 1800, 'code': 'x',
         'loadavg': {'start': [1.5, 1.0, 1.0]}, 'planning_s': 20.0, 'exit_reason': 'goal' if success else 'no_plan',
         'plan_count': 3, 'steps_by_action': {'move': 6, 'pick': 2, 'place': 1, 'look': 1}, 'looks': 1,
         'clean_success': bool(success), 'partial_success': False, 'partial_success_why': []}
    r.update(kw)
    return r


def t_row(seed, success, status=None, target='blue_object', wall=400.0, actions=('look(a, b, q)', 'pick(a, g)'),
          reward=None, scene=SCENE, **kw):
    r = {'arm': 'T', 'seed': seed, 'status': status or ('success' if success else 'failure'),
         'success': success, 'world_held': success, 'tampura_reward': success if reward is None else reward,
         'wall_s': wall, 'target': target, 'target_source': 'S record', 'cap_s': 1800, 'code': 'x',
         'loadavg': {'start': [2.5, 1.0, 1.0]}, 'planning_s': 300.0, 'actions': list(actions),
         'n_actions_executed': len([a for a in actions if not a.startswith('no-op')]), 'max_steps': 20,
         't_first_reward': 2 if success else None, 'scene': scene,
         'target_replica': (scene or {}).get('target_replica'),
         'target_matches_replica': (scene or {}).get('target_matches_replica'),
         'setup_resolved': {'sb_goal': 'held'}, 'partial_success': None if success else False}
    r.update(kw)
    return r


def final_of(*rows):
    return {(r['arm'], r['seed']): r for r in rows}


def text_of(*rows):
    return '\n'.join(analysis.summarize(final_of(*rows), []))


def test_wilson_matches_a_known_interval():
    lo, hi = analysis.wilson(17, 20)
    assert abs(lo - 0.6396) < 5e-4 and abs(hi - 0.9476) < 5e-4
    assert analysis.fmt_ci(17, 20).startswith('17 of 20 = 0.85 (Wilson 95 %: 0.64 to 0.95)')


def test_rates_pairs_and_outcomes_count_every_first_attempt():
    text = text_of(s_row(1, True), t_row(1, True),
                   s_row(2, True), t_row(2, False),
                   s_row(3, False, status='crashed', crash='Traceback\nValueError: boom'),
                   t_row(3, True),
                   s_row(4, False, status='cap'), t_row(4, False, status='cap'))
    assert 'ours:            2 of 4 = 0.50' in text
    assert 'TAMPURA planner: 2 of 4 = 0.50' in text
    assert 'PAIRS: both 1, only ours 1 [2], only the TAMPURA planner 1 [3], neither 1' in text
    assert 'ours by outcome: cap 1, crashed 1, success 2' in text
    assert 'ours            s3: crash: ValueError: boom' in text
    assert 's4: wall cap (1800 s)' in text


def test_a_pair_whose_targets_differ_is_void_and_left_out():
    text = text_of(s_row(1, True), t_row(1, True),
                   s_row(3, True, target='orange_object'), t_row(3, True))    # the arms differ
    assert 'VOID PAIRS (left out of every count below): [3]' in text
    assert 'SUCCESS: target held at the episode\'s end, each arm in its own world (1 pairs)' in text
    assert 'ours:            1 of 1' in text and 'TAMPURA planner: 1 of 1' in text
    assert "(seed, ours, its): [(3, 'orange_object', 'blue_object')]" in text
    assert 'CHECKS NOT CLEAN, not empty: target differs' in text


def test_a_replica_that_names_another_target_voids_only_when_the_target_is_not_our_drivers():
    odd = dict(SCENE, target_replica='orange_object', target_matches_replica=False)
    text = text_of(s_row(1, True), t_row(1, True),
                   s_row(2, True), t_row(2, True, scene=odd),      # our driver drew it: the pair counts
                   s_row(4, False, status='crashed', target=None, crash='x'),
                   t_row(4, True, scene=odd, target_source='given (targets file)'))
    assert "ran with our driver's (seed, target, replica, source): " \
           "[(2, 'blue_object', 'orange_object', 'S record')]" in text
    assert "our own driver (seed, target, replica, source): " \
           "[(4, 'blue_object', 'orange_object', 'given (targets file)')]" in text
    assert 'VOID PAIRS (left out of every count below): [4]' in text and '(2 pairs)' in text
    assert 'CHECKS NOT CLEAN, not empty: replica' in text


def test_a_scene_whose_ray_hidden_targets_are_not_the_generators_is_listed():
    one = dict(SCENE, hidden_by_oracle=['blue_object'])
    text = text_of(s_row(1, True), t_row(1, True, scene=one), s_row(2, True), t_row(2, True))
    assert "(seed, by ray, by generator): [(1, ['blue_object'], ['orange_object', 'blue_object'])]" in text
    assert 'VOID' not in text and 'CHECKS: clean' in text


def test_a_first_attempt_the_batch_was_stopped_in_voids_its_pair_and_is_listed():
    stopped = t_row(2, False, status='interrupted', scene=None, own_record=None, wall=None, actions=())
    text = text_of(s_row(1, True), t_row(1, True), s_row(2, True), stopped)
    assert "(seed, arm, what it had written itself): [(2, 'TAMPURA planner', None)]" in text
    assert 'VOID PAIRS (left out of every count below): [2]' in text and '(1 pairs)' in text
    assert 'CHECKS NOT CLEAN, not empty: interrupted' in text
    assert 'TAMPURA planner by outcome: success 1' in text          # the stopped one is in no count


def test_a_target_from_the_setup_only_pass_is_listed_and_not_void():
    text = text_of(s_row(1, False, status='crashed', target=None, crash='x'),
                   t_row(1, True, target_source='derived from the SB setup'))
    assert "(seed, source): [(1, 'derived from the SB setup')]" in text
    assert 'VOID' not in text and '(1 pairs)' in text


def test_a_target_the_glue_chose_itself_is_listed_with_its_name_and_not_void():
    text = text_of(s_row(1, False, status='crashed', target=None, crash='x'),
                   t_row(1, True, target_source='scene default (replicated draw)'))
    assert "(seed, source): [(1, 'scene default (replicated draw)')]" in text
    assert 'VOID' not in text and '(1 pairs)' in text
    assert '| blue_object' in text          # the per-seed line names the object, not None


def test_what_must_be_empty_is_listed_when_it_is_not():
    bad = dict(SCENE, objects_below_grid_x=['red_object'], footprints_below_grid_x=['red_object'],
               start_conf_touches=['green_object'])
    text = text_of(s_row(1, True), t_row(1, True, scene=bad), s_row(2, True), t_row(2, True))
    assert "by centre (seed, names): [(1, ['red_object'])]" in text
    assert "by footprint (seed, names): [(1, ['red_object'])]" in text
    assert "touches a body (seed, names): [(1, ['green_object'])]" in text
    assert 'position gap up to 0.2 mm, optical axis gap up to 0.01 deg' in text
    # the planner did not get the task the declaration describes: the pair leaves the counts
    assert 'VOID PAIRS (left out of every count below): [1]' in text and '(1 pairs)' in text
    assert 'CHECKS NOT CLEAN, not empty: grid by centre, grid by footprint, start pose' in text


def test_a_clean_batch_says_so_in_one_line():
    text = text_of(s_row(1, True), t_row(1, True))
    assert 'CHECKS: clean (every list that must be empty is empty)' in text
    assert 'VOID' not in text and 'NOT CLEAN' not in text


def test_a_run_of_ours_that_found_stream_statistics_of_an_earlier_run_is_listed_and_still_counts():
    found = {'moved': ['logs'], 'unexpected': [], 'statistics_found_before': True}
    clean = dict(found, statistics_found_before=False)
    text = text_of(s_row(1, True, harvest=clean), t_row(1, True), s_row(2, True, harvest=found), t_row(2, True))
    assert 'moved aside before it started) (seed): [2]' in text
    assert 'CHECKS NOT CLEAN, not empty: statistics' in text
    assert 'VOID' not in text and '(2 pairs)' in text       # it ran without them: its pair counts
    assert 'moved aside before it started) (seed): []' in text_of(s_row(1, True), t_row(1, True))


# ---- the scene of both arms, per seed, from their own records --------------------------------------

VIEW = {'tag': 'initial observation (phase 2-4)', 'camera_position': [-0.2202, 0.0595, 0.6656],
        'q': [0.0] * 7,
        'objects': {'red_object': {'pos': [0.1745, 0.0065, 0.3927], 'px': 10653},
                    'blue_object': {'pos': [0.2431, -0.0001, 0.3445], 'px': 0}}}
SAME = dict(SCENE, frame_shift=[0.4, 0.0, -0.325],
            object_positions_our_frame={'red_object': [0.17452, 0.00649, 0.39271],
                                        'blue_object': [0.24313, -0.00012, 0.34449]},
            pixels_in_our_first_image={'red_object': 10653, 'blue_object': 0},
            start_view={'position_gap_mm': 0.2, 'axis_gap_deg': 0.01,
                        'our_arm_camera_position': [0.1798, 0.05955, 0.34058]})


def test_a_scene_that_agrees_between_the_arms_lists_nothing():
    assert analysis.scene_gaps(s_row(1, True, first_view=VIEW), t_row(1, True, scene=SAME)) == \
        ([], [], 0.05, None)                     # this scene record carries no start joints
    same = dict(SAME, start_conf=[0.0] * 7)
    assert analysis.scene_gaps(s_row(1, True, first_view=VIEW), t_row(1, True, scene=same))[3] == 0.0
    text = text_of(s_row(1, True, first_view=VIEW), t_row(1, True, scene=same))
    assert 'its scene record (seed, object, mm): []' in text
    assert '(seed, object, glue, ours): []' in text
    assert 'built the scene for (seed, mm): []' in text
    assert "start joints (seed, rad): []" in text
    assert 'no scene record (seed): []' in text
    assert 'CHECKS: clean' in text


def test_a_moved_object_a_missing_one_another_camera_and_other_start_joints_void_the_pair():
    odd = dict(SAME,
               object_positions_our_frame={'red_object': [0.1745, 0.0085, 0.3927],      # 2 mm in y
                                           'green_object': [0.1, 0.1, 0.35]},          # ours has no such object
               pixels_in_our_first_image={'red_object': 10650, 'blue_object': 0},
               start_view={'our_arm_camera_position': [0.1798, 0.06055, 0.34058]},     # 1 mm in y
               start_conf=[0.0] * 6 + [0.01])                                          # 0.01 rad in joint 7
    positions, pixels, camera, joints = analysis.scene_gaps(s_row(1, True, first_view=VIEW),
                                                            t_row(1, True, scene=odd))
    assert positions == [('blue_object', None), ('green_object', None), ('red_object', 2.0)]
    assert pixels == [('red_object', 10650, 10653)] and camera == 1.05 and joints == 0.01
    text = text_of(s_row(1, True, first_view=VIEW), t_row(1, True, scene=odd))
    assert "(seed, object, mm): [(1, 'blue_object', None), (1, 'green_object', None), (1, 'red_object', 2.0)]" in text
    assert "(seed, object, glue, ours): [(1, 'red_object', 10650, 10653)]" in text
    assert 'built the scene for (seed, mm): [(1, 1.05)]' in text
    assert 'start joints (seed, rad): [(1, 0.01)]' in text
    assert 'VOID PAIRS (left out of every count below): [1]' in text
    assert 'CHECKS NOT CLEAN, not empty: object position, camera, start joints, pixels' in text


def test_other_pixel_counts_alone_are_listed_and_the_pair_counts():
    px = dict(SAME, pixels_in_our_first_image={'red_object': 10650, 'blue_object': 0})
    text = text_of(s_row(1, True, first_view=VIEW), t_row(1, True, scene=px))
    assert "(seed, object, glue, ours): [(1, 'red_object', 10650, 10653)]" in text
    assert 'VOID' not in text and '(1 pairs)' in text
    assert 'CHECKS NOT CLEAN, not empty: pixels' in text


def test_a_pair_without_one_of_the_two_records_is_listed_as_not_compared():
    assert analysis.scene_gaps(s_row(1, False, status='crashed'), t_row(1, True, scene=SAME)) is None
    assert analysis.scene_gaps(s_row(1, True, first_view=VIEW), t_row(1, True)) is None
    later = dict(VIEW, tag='after pick')           # not the image the run started with
    assert analysis.scene_gaps(s_row(1, True, first_view=later), t_row(1, True, scene=SAME)) is None
    text = text_of(s_row(1, False, status='crashed', crash='x'), t_row(1, True, scene=SAME))
    assert 'no scene record (seed): [1]' in text
    assert 'VOID' not in text and '(1 pairs)' in text       # a crash is that arm's failure, not a void


def test_counts_over_the_scene_record_leave_out_a_pair_that_has_none():
    text = text_of(s_row(1, True), t_row(1, True),
                   s_row(2, True), t_row(2, False, status='crashed', crash='x', scene=None))
    assert 'target with pixels in its first image: 0 of 1 seeds []' in text
    assert 'hidden targets per scene: 2 target(s): 1 seeds' in text
    assert 'pairs without a scene record, not in the three lines above: [2]' in text
    assert 'listed: TAMPURA planner rows without a scene record (seed): [2]' in text


def test_reward_and_world_test_that_disagree_are_listed():
    text = text_of(s_row(1, True), t_row(1, False, reward=True))
    assert '(seed, reward, held): [(1, True, False)]' in text
    assert 'its own reward at the end (belief): 1 of 1' in text


def test_partial_success_of_ours_and_not_recorded_for_the_tampura_planner():
    text = text_of(s_row(1, True, clean_success=False, partial_success=True,
                         partial_success_why=['arm hit an object'], partial_only_empty_hand_hit=True),
                   t_row(1, True), s_row(2, True), t_row(2, True))
    assert 'ours, of 2 successes: clean 1, partial 1, not known 0' in text
    assert 's1: arm hit an object (only from empty-hand arm hits: True)' in text
    assert 'TAMPURA planner: not recorded' in text


def test_how_a_failure_of_the_tampura_planner_ends():
    looks = ['look(a, b, q1)'] + ['look(a, b, q2)'] * 19
    r = t_row(1, False, actions=looks)
    end = analysis.ending_theirs(r)
    assert 'step limit (20 steps, all executed)' in end and 'repeated 19x: look(a, b, q2)' in end
    assert 'by kind: look 20' in end
    idle = t_row(1, False, actions=['pick(a, g)'] + ['no-op()'] * 19)
    assert 'step limit (20 steps, 19 of them no-op: no plan)' in analysis.ending_theirs(idle)
    # its policy also answers no-op once its reward is true: not "no plan" when the world test disagrees
    done = t_row(1, False, reward=True, actions=['pick(a, g)'] + ['no-op()'] * 19)
    assert 'step limit (20 steps, 19 of them no-op: after its reward)' in analysis.ending_theirs(done)
    held_other = t_row(1, False, world_held_detail={'reason': 'the executor holds another body'})
    assert 'at the end: the executor holds another body' in analysis.ending_theirs(held_other)
    assert analysis.ending_theirs(t_row(1, False, status='cap', record_written_before_cap=True)) == \
        'wall cap (1800 s), its record was written before'
    assert analysis.ending_theirs(t_row(1, False, status='crashed', crash='a\nKeyError: 3\n')) == \
        'crash: KeyError: 3'


def test_how_a_failure_of_ours_ends():
    assert analysis.ending_ours(s_row(1, False)) == \
        'no_plan; plan calls 3, picks 2, places 1, looks 1, moves 6'
    assert analysis.ending_ours(s_row(1, False, status='cap')) == 'wall cap (1800 s)'


def test_actions_time_and_the_per_seed_lines():
    text = text_of(s_row(33045, True, wall=120.0), t_row(33045, True, wall=600.0,
                                                           loop_s_at_first_reward=350.0,
                                                           planning_s_at_first_reward=300.0,
                                                           loop_s=590.0, setup_s=7.5))
    assert 'scene build and its record): 10.0 (10.0 to 10.0) s; of it measured in the process before the ' \
           'loop: 7.5 (7.5 to 7.5) s' in text
    assert 'ours, all episodes: moves 6 (6 to 6), picks 2 (2 to 2), places 1 (1 to 1), looks 1 (1 to 1), ' \
           'plan calls 3 (3 to 3)' in text
    assert 'TAMPURA planner, all episodes: steps executed 2 (2 to 2), picks 1 (1 to 1), places 0 (0 to 0), ' \
           'looks 1 (1 to 1), go-home 0 (0 to 0)' in text
    assert 'up to its first reward: loop 350.0 (350.0 to 350.0) s' in text
    assert 'load average (1 min) at the start: 1.5 (1.5 to 1.5)' in text
    assert 'hidden targets per scene: 2 target(s): 1 seeds' in text
    assert 'target with pixels in its first image: 0 of 1 seeds []' in text
    line = [ln for ln in text.splitlines() if ln.startswith('  s33045')][0]
    assert 'blue_object' in line and '| 0 / 0 | 4020 |' in line and 'success' in line


def test_a_second_row_of_the_same_arm_and_seed_is_listed_and_not_used(tmp_path):
    import json
    p = tmp_path / 'results.jsonl'
    rows = [s_row(1, False, status='crashed', crash='x'), t_row(1, True), s_row(1, True)]
    p.write_text('\n'.join(json.dumps(r) for r in rows) + '\n', encoding='utf-8')
    final, extra = analysis.load([str(tmp_path)])
    assert extra == [('S', 1)] and final[('S', 1)]['status'] == 'crashed'
    assert "ROWS BEYOND THE FIRST of an (arm, seed), not used: [('S', 1)]" in \
        '\n'.join(analysis.summarize(final, extra))
