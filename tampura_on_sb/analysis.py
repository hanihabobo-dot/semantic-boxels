#!/usr/bin/env python3
"""The tables of a batch of both arms on the same seeds of `run boxels`: ours
and the TAMPURA planner on our table (card C2).  Standard library only;
python3 -I -B analysis.py OUT [OUT ...]

Reads OUT/results.jsonl (tampura_on_sb/batch.py), writes OUT/summary.txt and
prints it.  What it reports is what tracks/paper_jobs/C2_DECLARATION.md,
section 6, names:

  success   "target held" at the episode's end, in each arm's own world: ours
            by the pipeline's own verdict (pad contact forces), the TAMPURA
            planner's by `world_held` (its world is kinematic).  Its own reward
            beside it, and every seed where reward and world test disagree.
  counting  one result per seed and arm, the first attempt; a crash, a hang
            and an episode over the wall cap are failures of that arm.  Wilson
            95 % intervals.  Pairs per seed: wins and losses.
  partial   ours: clean and partial success from the run's drop and collision
            counts; the TAMPURA planner: not recorded (kinematic carry).
  time      wall per episode and the load average at its start; episodes that
            ended at the cap named apart.
  actions   ours: moves, picks, places, looks and plan calls; the TAMPURA
            planner: its steps, by kind.  A look is one action on both sides.
  failures  how each one ends, with the action it repeated.
  per seed  hidden targets (1 or 2), the target's pixels in either first image.

Before the tables it lists what must be empty, and ends that part with one
line: CHECKS: clean, or CHECKS NOT CLEAN with the lists that are not empty.
A pair (a seed's two episodes) is void, left out of every count and named,
when the two arms did not have the same task or one of them has no first
attempt to count:
  the target differs between the arms; the target is not the replica draw's
  and did not come from our own driver; an object's position, our camera or
  our arm's start joints differ between our run's first record and the scene
  the TAMPURA planner ran on; an object stands in front of its grid; its start
  pose touches a body; the batch was stopped in one of the two episodes.
Lists that must be empty and leave the pair in the counts: the two renders of
our first image give an object different pixel counts (same positions and
camera); our run found stream statistics of an earlier run (they were moved
aside, it ran without them).  Listed only, an arm's own outcome or a known
property: where the target came from, a replica draw that names another
hidden target than our driver drew, a pair without a scene comparison (an
arm that crashed before its first record; a crash is that arm's failure).
"""
import json
import math
import os
import statistics
import sys
from collections import Counter

Z = 1.959964
OURS, THEIRS = 'ours', 'TAMPURA planner'


def wilson(k, n):
    if n == 0:
        return (float('nan'), float('nan'))
    p = k / n
    d = 1 + Z * Z / n
    c = (p + Z * Z / (2 * n)) / d
    h = Z * math.sqrt(p * (1 - p) / n + Z * Z / (4 * n * n)) / d
    return (c - h, c + h)


def fmt_ci(k, n):
    lo, hi = wilson(k, n)
    return '%d of %d = %.2f (Wilson 95 %%: %.2f to %.2f)' % (k, n, k / n if n else float('nan'), lo, hi)


def load(paths):
    """{(arm, seed): row}: the first row of an (arm, seed) is its result; a
    later row of the same pair (which batch.py never writes) is listed, not used."""
    final, extra = {}, []
    for p in paths:
        f = p if p.endswith('.jsonl') else os.path.join(p, 'results.jsonl')
        with open(f, encoding='utf-8') as fh:
            for line in fh:
                if line.strip():
                    r = json.loads(line)
                    k = (r['arm'], r['seed'])
                    if k in final:
                        extra.append(k)
                    else:
                        final[k] = r
    return final, extra


def med(xs, digits=1):
    xs = [x for x in xs if isinstance(x, (int, float)) and not isinstance(x, bool)]
    return round(statistics.median(xs), digits) if xs else None


def span(xs, digits=0):
    """median (min to max) of the numbers in xs."""
    xs = [x for x in xs if isinstance(x, (int, float)) and not isinstance(x, bool)]
    if not xs:
        return 'none'
    return '%s (%s to %s)' % (round(statistics.median(xs), digits), round(min(xs), digits),
                              round(max(xs), digits))


def load1(r):
    return ((r.get('loadavg') or {}).get('start') or [None])[0]


def action_kind(text):
    """The action's name from its text ('pick(o1, g3)' -> 'pick')."""
    return str(text).split('(')[0].strip()


def ending_theirs(r):
    """How a failed episode of the TAMPURA planner ends."""
    if r['status'] == 'cap':
        return 'wall cap (%s s)%s' % (r.get('cap_s'), ', its record was written before'
                                      if r.get('record_written_before_cap') else '')
    if r['status'] == 'crashed':
        tail = (r.get('crash') or '').strip().splitlines()
        return 'crash: %s' % (tail[-1][:160] if tail else 'no record')
    actions = [a for a in (r.get('actions') or [])]
    executed = [a for a in actions if action_kind(a) != 'no-op']
    kinds = Counter(action_kind(a) for a in executed)
    words = []
    if len(executed) >= (r.get('max_steps') or 20):
        words.append('step limit (%s steps, all executed)' % r.get('max_steps'))
    elif len(actions) >= (r.get('max_steps') or 20):
        # its policy answers no-op when it has no plan, and also once its reward is true
        words.append('step limit (%s steps, %d of them no-op: %s)'
                     % (r.get('max_steps'), len(actions) - len(executed),
                        'after its reward' if r.get('tampura_reward') else 'no plan'))
    else:
        words.append('ended after %d steps' % len(actions))
    same = Counter(executed).most_common(1)
    if same and same[0][1] > 1:
        words.append('repeated %dx: %s' % (same[0][1], same[0][0]))
    if kinds:
        words.append('by kind: ' + ', '.join('%s %d' % kv for kv in sorted(kinds.items())))
    detail = r.get('world_held_detail') or {}
    if detail.get('reason'):
        words.append('at the end: ' + detail['reason'])
    return '; '.join(words)


def ending_ours(r):
    """How a failed episode of ours ends."""
    if r['status'] == 'cap':
        return 'wall cap (%s s)%s' % (r.get('cap_s'), ', its summary was written before'
                                      if r.get('record_written_before_cap') else '')
    if r['status'] == 'crashed':
        tail = (r.get('crash') or '').strip().splitlines()
        return 'crash: %s' % (tail[-1][:160] if tail else 'no record')
    return '%s; plan calls %s, picks %s, places %s, looks %s, moves %s' % (
        r.get('exit_reason'), r.get('plan_count'), ours_steps(r, 'pick'), ours_steps(r, 'place'),
        r.get('looks'), ours_steps(r, 'move'))


SCENE_TOL_MM = 0.1      # our eye record rounds a position to 0.1 mm
JOINT_TOL_RAD = 1e-3    # both records carry the start joints unrounded
INITIAL_TAG = 'initial observation'     # how our run's eye record names its first image
# target sources that are our own driver's draw: its episode, or its set-up-only pass
OWN_DRAW = ('S record', 'derived from the SB setup')


def scene_gaps(s_row, t_row):
    """Our run's first eye record against the scene record of the TAMPURA planner's episode of
    the same seed.  Returns None when one of the two is missing or our record is not of the
    initial observation, else (positions, pixels, camera, joints): objects whose position
    differs by more than SCENE_TOL_MM on an axis, as (name, largest gap in mm, or None when only
    one side has the object); objects whose pixel count in our first image differs between our
    run and the glue's own render of it, as (name, the glue's count, our run's); the gap in mm
    between our run's camera and the arm camera the glue built its scene for; and the largest
    gap in rad between our arm's joints at that image and the TAMPURA planner's start joints
    (the last two None when not recorded)."""
    view = (s_row or {}).get('first_view')
    sc = (t_row or {}).get('scene') or {}
    theirs = sc.get('object_positions_our_frame')
    if (not view or not view.get('objects') or theirs is None
            or not str(view.get('tag') or '').startswith(INITIAL_TAG)):
        return None
    ours = view['objects']
    positions, pixels = [], []
    for name in sorted(set(ours) | set(theirs)):
        a, b = (ours.get(name) or {}).get('pos'), theirs.get(name)
        if a is None or b is None:
            positions.append((name, None))
            continue
        gap = max(abs(x - y) for x, y in zip(a, b)) * 1000.0
        if gap > SCENE_TOL_MM:
            positions.append((name, round(gap, 2)))
    glue_px = sc.get('pixels_in_our_first_image') or {}
    for name in sorted(set(ours) & set(glue_px)):
        if ours[name].get('px') != glue_px[name]:
            pixels.append((name, glue_px[name], ours[name].get('px')))
    cam, shift = view.get('camera_position'), sc.get('frame_shift')
    arm = (sc.get('start_view') or {}).get('our_arm_camera_position')      # in its frame
    camera = None
    if cam and shift and arm:
        camera = round(max(abs(c + d - e) for c, d, e in zip(cam, shift, arm)) * 1000.0, 2)
    q, start = view.get('q'), sc.get('start_conf')
    joints = None
    if q and start and len(q) == len(start):
        joints = round(max(abs(a - b) for a, b in zip(q, start)), 5)
    return positions, pixels, camera, joints


def ours_steps(r, action):
    """Our run's dispatched steps of one action, from its ledger's count (None without a ledger)."""
    by = (r or {}).get('steps_by_action')
    return None if by is None else by.get(action, 0)


def summarize(final, extra):
    out = []
    seeds = sorted({s for (_, s) in final})
    S = lambda s: final.get(('S', s))
    T = lambda s: final.get(('T', s))
    both = [s for s in seeds if S(s) and T(s)]
    order = []
    for (_, s) in final:        # the file's own order: the run order
        if s not in order:
            order.append(s)
    out.append('seeds in run order: %s' % order)
    out.append('code: %s' % sorted({r.get('code') or '(not recorded)' for r in final.values()}))
    out.append('wall cap(s): %s s; TAMPURA planner set-up: %s'
               % (sorted({r.get('cap_s') for r in final.values() if r.get('cap_s')}),
                  sorted({json.dumps(T(s).get('setup_resolved'), sort_keys=True)
                          for s in seeds if T(s)})))
    if extra:
        out.append('ROWS BEYOND THE FIRST of an (arm, seed), not used: %s' % sorted(extra))
    lone = [s for s in seeds if s not in both]
    if lone:
        out.append('SEEDS WITH ONE ARM ONLY (not in the pairs): %s' % lone)

    # ----- what must be empty before the batch counts -------------------------
    out.append('')
    out.append('CHECKS')
    sc = lambda s: (T(s) or {}).get('scene') or {}
    gaps_of = {s: scene_gaps(S(s), T(s)) for s in both}
    gap = lambda s, i: gaps_of[s][i] if gaps_of[s] else None
    not_s = [(s, T(s).get('target_source')) for s in both if T(s).get('target_source') != 'S record']
    mismatch = [(s, T(s).get('target'), T(s).get('target_replica'), T(s).get('target_source'))
                for s in both if T(s).get('target_matches_replica') is False]
    pools = [(s, sc(s).get('hidden_by_oracle'), sc(s)['hidden_by_generator']) for s in seeds
             if sc(s).get('hidden_by_generator') is not None
             and sorted(sc(s).get('hidden_by_oracle') or []) != sorted(sc(s)['hidden_by_generator'])]
    no_scene = [s for s in seeds if T(s) and not sc(s)]
    out.append('  listed: the TAMPURA planner\'s target is not from our run\'s `Target:` line, because '
               'our run printed none (seed, source): %s' % not_s)
    out.append('  listed: the replica draw names another hidden target than our own driver drew; the '
               'TAMPURA planner ran with our driver\'s (seed, target, replica, source): %s'
               % [m for m in mismatch if m[3] in OWN_DRAW])
    out.append('  listed: the targets the ray check calls hidden are not the ones the generator hid '
               '(seed, by ray, by generator): %s' % pools)
    out.append('  listed: no scene comparison, our run has no first eye record of its initial '
               'observation or its row no scene record (seed): %s' % [s for s in both if gaps_of[s] is None])
    out.append('  listed: TAMPURA planner rows without a scene record (seed): %s' % no_scene)
    # (short name, the line's text, its entries with the seed first, whether an entry voids the pair)
    checks = [
        ('target differs', 'target differs between the arms (seed, ours, its)',
         [(s, S(s).get('target'), T(s).get('target')) for s in both
          if S(s).get('target') is not None and S(s).get('target') != T(s).get('target')], True),
        ('replica', 'target is not the replica draw\'s and did not come from our own driver '
         '(seed, target, replica, source)', [m for m in mismatch if m[3] not in OWN_DRAW], True),
        ('interrupted', 'a first attempt the batch was stopped in, never run again; whether it counts '
         'is Hani\'s call (seed, arm, what it had written itself)',
         [(s, arm, row(s).get('own_record')) for s in seeds for arm, row in ((OURS, S), (THEIRS, T))
          if row(s) and row(s).get('status') == 'interrupted'], True),
        ('grid by centre', 'objects in front of its grid, by centre (seed, names)',
         [(s, sc(s)['objects_below_grid_x']) for s in seeds if sc(s).get('objects_below_grid_x')], True),
        ('grid by footprint', 'objects in front of its grid, by footprint (seed, names)',
         [(s, sc(s)['footprints_below_grid_x']) for s in seeds if sc(s).get('footprints_below_grid_x')], True),
        ('start pose', 'its start pose touches a body (seed, names)',
         [(s, sc(s)['start_conf_touches']) for s in seeds if sc(s).get('start_conf_touches')], True),
        ('object position', 'the scene differs between the arms: an object\'s position, our run against '
         'its scene record (seed, object, mm)', [(s, n, g) for s in both for n, g in gap(s, 0) or []], True),
        ('camera', 'our run\'s camera at its first image is not where the glue built the scene for '
         '(seed, mm)', [(s, gap(s, 2)) for s in both if (gap(s, 2) or 0) > SCENE_TOL_MM], True),
        ('start joints', 'our arm\'s joints at its first image are not the TAMPURA planner\'s start '
         'joints (seed, rad)', [(s, gap(s, 3)) for s in both if (gap(s, 3) or 0) > JOINT_TOL_RAD], True),
        ('pixels', 'an object\'s pixels in our first image: the glue\'s render differs from our run\'s '
         'own (seed, object, glue, ours)', [(s, n, a, b) for s in both for n, a, b in gap(s, 1) or []], False),
        ('statistics', 'our run found stream statistics of an earlier run in its snapshot (moved aside '
         'before it started) (seed)',
         [(s,) for s in seeds if ((S(s) or {}).get('harvest') or {}).get('statistics_found_before')], False),
    ]
    for voids, head in ((True, '  each list below must be empty; an entry voids its pair:'),
                        (False, '  each list below must be empty; the pair still counts:')):
        out.append(head)
        for _, text, entries, v in checks:
            if v == voids:
                out.append('  %s: %s' % (text, [e[0] if len(e) == 1 else e for e in entries]))
    gaps = [(sc(s).get('start_view') or {}) for s in seeds]
    out.append('  the two start views (its hand camera, our arm camera): position gap up to %s mm, '
               'optical axis gap up to %s deg'
               % (max([g['position_gap_mm'] for g in gaps if 'position_gap_mm' in g], default=None),
                  max([g['axis_gap_deg'] for g in gaps if 'axis_gap_deg' in g], default=None)))
    void = sorted({e[0] for _, _, entries, v in checks if v for e in entries})
    pairs = [s for s in both if s not in void]
    if void:
        out.append('  VOID PAIRS (left out of every count below): %s' % void)
    dirty = [name for name, _, entries, _ in checks if entries]
    out.append('  CHECKS: clean (every list that must be empty is empty)' if not dirty else
               '  CHECKS NOT CLEAN, not empty: %s' % ', '.join(dirty))

    # ----- success -------------------------------------------------------------
    ok = lambda r: bool(r and r.get('success'))
    out.append('')
    out.append('=' * 78)
    out.append('SUCCESS: target held at the episode\'s end, each arm in its own world (%d pairs)' % len(pairs))
    out.append('=' * 78)
    out.append('  %-16s %s' % (OURS + ':', fmt_ci(sum(ok(S(s)) for s in pairs), len(pairs))))
    out.append('  %-16s %s' % (THEIRS + ':', fmt_ci(sum(ok(T(s)) for s in pairs), len(pairs))))
    out.append('  its own reward at the end (belief): %s'
               % fmt_ci(sum(bool(T(s).get('tampura_reward')) for s in pairs), len(pairs)))
    out.append('  its reward and its world test disagree (seed, reward, held): %s'
               % [(s, T(s).get('tampura_reward'), T(s).get('world_held')) for s in pairs
                  if T(s)['status'] in ('success', 'failure')
                  and bool(T(s).get('tampura_reward')) != bool(T(s).get('world_held'))])
    for arm, rows in ((OURS, [S(s) for s in pairs]), (THEIRS, [T(s) for s in pairs])):
        c = Counter(r['status'] for r in rows)
        out.append('  %s by outcome: %s' % (arm, ', '.join('%s %d' % kv for kv in sorted(c.items()))))
    won = [s for s in pairs if ok(S(s)) and not ok(T(s))]
    lost = [s for s in pairs if ok(T(s)) and not ok(S(s))]
    out.append('  PAIRS: both %d, only ours %d %s, only the TAMPURA planner %d %s, neither %d'
               % (sum(ok(S(s)) and ok(T(s)) for s in pairs), len(won), won, len(lost), lost,
                  sum(not ok(S(s)) and not ok(T(s)) for s in pairs)))

    # ----- partial success -----------------------------------------------------
    out.append('')
    out.append('PARTIAL SUCCESS (goal reached with a drop or a collision)')
    ours_ok = [S(s) for s in pairs if ok(S(s))]
    out.append('  ours, of %d successes: clean %d, partial %d, not known %d'
               % (len(ours_ok), sum(r.get('clean_success') is True for r in ours_ok),
                  sum(r.get('partial_success') is True for r in ours_ok),
                  sum(r.get('partial_success') is None and r.get('clean_success') is not True
                      for r in ours_ok)))
    for r in ours_ok:
        if r.get('partial_success'):
            out.append('    s%d: %s (only from empty-hand arm hits: %s)'
                       % (r['seed'], '; '.join(r.get('partial_success_why') or []),
                          r.get('partial_only_empty_hand_hit')))
    out.append('  TAMPURA planner: not recorded (its carry is kinematic: no drop can happen, and its '
               'execution reports no collision)')

    # ----- time and load -------------------------------------------------------
    out.append('')
    out.append('WALL TIME per episode, s: median (min to max); each arm\'s whole process from its start '
               'to its end, the wait for the lock is not in it')
    for arm, row in ((OURS, S), (THEIRS, T)):
        rows = [row(s) for s in pairs]
        out.append('  %-16s all %s | successes %s | at the cap: %s'
                   % (arm + ':', span([r.get('wall_s') for r in rows]),
                      span([r.get('wall_s') for r in rows if ok(r)]),
                      [r['seed'] for r in rows if r['status'] == 'cap']))
        out.append('  %-16s load average (1 min) at the start: %s'
                   % ('', span([load1(r) for r in rows], 2)))
    num = lambda x: isinstance(x, (int, float)) and not isinstance(x, bool)
    out.append('  TAMPURA planner, wall time outside its own loop (the interpreter\'s start, the imports, '
               'the glue\'s scene build and its record): %s s; of it measured in the process before the '
               'loop: %s s'
               % (span([T(s)['wall_s'] - T(s)['loop_s'] for s in pairs
                        if num(T(s).get('wall_s')) and num(T(s).get('loop_s'))], 1),
                  span([T(s).get('setup_s') for s in pairs], 1)))
    out.append('  TAMPURA planner, up to its first reward: loop %s s, planning %s s'
               % (span([T(s).get('loop_s_at_first_reward') for s in pairs]),
                  span([T(s).get('planning_s_at_first_reward') for s in pairs])))
    out.append('  planning time, whole episode: ours %s s, TAMPURA planner %s s'
               % (span([S(s).get('planning_s') for s in pairs]), span([T(s).get('planning_s') for s in pairs])))

    # ----- actions -------------------------------------------------------------
    out.append('')
    out.append('ACTIONS per episode: median (min to max); a look is one action on both sides')
    for label, sel in (('all episodes', pairs), ('successes', [s for s in pairs if ok(S(s))])):
        out.append('  ours, %s: moves %s, picks %s, places %s, looks %s, plan calls %s'
                   % (label, span([ours_steps(S(s), 'move') for s in sel]),
                      span([ours_steps(S(s), 'pick') for s in sel]),
                      span([ours_steps(S(s), 'place') for s in sel]),
                      span([S(s).get('looks') for s in sel]),
                      span([S(s).get('plan_count') for s in sel])))
    kinds = lambda s: Counter(action_kind(a) for a in (T(s).get('actions') or [])
                              if action_kind(a) != 'no-op')
    for label, sel in (('all episodes', pairs), ('successes', [s for s in pairs if ok(T(s))])):
        out.append('  TAMPURA planner, %s: steps executed %s, picks %s, places %s, looks %s, go-home %s'
                   % (label, span([T(s).get('n_actions_executed') for s in sel]),
                      span([kinds(s).get('pick', 0) for s in sel if T(s).get('actions') is not None]),
                      span([kinds(s).get('place', 0) for s in sel if T(s).get('actions') is not None]),
                      span([kinds(s).get('look', 0) for s in sel if T(s).get('actions') is not None]),
                      span([kinds(s).get('go-home', 0) for s in sel if T(s).get('actions') is not None])))
    out.append('  TAMPURA planner, steps to its first reward (successes by its reward): %s'
               % span([T(s).get('t_first_reward') for s in pairs if T(s).get('tampura_reward')]))

    # ----- failures ------------------------------------------------------------
    out.append('')
    out.append('HOW EACH FAILURE ENDS')
    for s in pairs:
        if not ok(S(s)):
            out.append('  ours            s%d: %s' % (s, ending_ours(S(s))))
        if not ok(T(s)):
            out.append('  TAMPURA planner s%d: %s' % (s, ending_theirs(T(s))))

    # ----- per seed ------------------------------------------------------------
    out.append('')
    out.append('PER SEED: hidden targets | target | its pixels in our first image / in its first image | '
               'grid cells | ours: outcome, wall s | TAMPURA planner: outcome, held, reward, steps, wall s | '
               'load at start ours/its')
    for s in order:
        sr, tr, c = S(s), T(s), sc(s)
        out.append('  s%-6d %s | %-14s | %s / %s | %s | %-8s %7s | %-8s %-5s %-5s %-3s %7s | %s/%s%s'
                   % (s, len(c.get('hidden_by_generator') or []) or '?',
                      (sr or {}).get('target') or (tr or {}).get('target'),
                      c.get('target_pixels_in_our_first_image'), c.get('target_pixels_in_first_image'),
                      c.get('grid_cells'),
                      sr['status'] if sr else '-', sr.get('wall_s') if sr else '-',
                      tr['status'] if tr else '-', tr.get('world_held') if tr else '-',
                      tr.get('tampura_reward') if tr else '-',
                      tr.get('n_actions_executed') if tr else '-', tr.get('wall_s') if tr else '-',
                      load1(sr or {}), load1(tr or {}), '  VOID' if s in void else ''))
    # the three counts below are over the pairs whose TAMPURA planner row has a scene record
    known = [s for s in pairs if sc(s)]
    seen = lambda key: [s for s in known if (sc(s).get(key) or 0) > 0]
    out.append('  target with pixels in our first image: %d of %d seeds %s'
               % (len(seen('target_pixels_in_our_first_image')), len(known),
                  seen('target_pixels_in_our_first_image')))
    out.append('  target with pixels in its first image: %d of %d seeds %s'
               % (len(seen('target_pixels_in_first_image')), len(known),
                  seen('target_pixels_in_first_image')))
    n_hidden = Counter(len(sc(s).get('hidden_by_generator') or []) for s in known)
    out.append('  hidden targets per scene: %s' % ', '.join('%d target(s): %d seeds' % kv
                                                           for kv in sorted(n_hidden.items())))
    if len(known) < len(pairs):
        out.append('  pairs without a scene record, not in the three lines above: %s'
                   % [s for s in pairs if s not in known])
    return out


def main():
    paths = sys.argv[1:]
    if not paths:
        raise SystemExit(__doc__)
    final, extra = load(paths)
    text = '\n'.join(summarize(final, extra))
    print(text)
    out_dir = paths[0] if os.path.isdir(paths[0]) else os.path.dirname(paths[0])
    with open(os.path.join(out_dir, 'summary.txt'), 'w', encoding='utf-8') as f:
        f.write(text + '\n')


if __name__ == '__main__':
    main()
