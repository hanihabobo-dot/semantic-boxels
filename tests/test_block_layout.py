"""SB_BLOCK_LAYOUT and batch.py --block-layout (Hani 11 Dec 2026: crowded scenes
laid out to do the most damage to free space; "try to place them in a places
that do maximum damage to the avaiabitly of free spaces ... force the need for
higher res to find a plan at all").

Unset (or 'uniform') the blocks are today's uniform draw, unchanged.  'damage'
puts them one at a time where each takes away the most places to set a block
down at 20, then 10, then 5 cm (world_placement._damage_xy_positions) and
widens the hidden cubes' window to 2 cm.  'middle' stands one block on a centre
line near the middle of each 20 cm cell in reach, the blocks that hide the most
nearest the base, and the rest by the damage rule
(world_placement._middle_xy_positions).  The variable is read once at import,
so each case runs in a fresh interpreter.  Whole scenes under 'middle':
test_block_layout_scene.py."""
import argparse
import json
import os
import subprocess
import sys

import pytest

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

PROBE = '''
import json
import numpy as np
from world import world_placement as wp
from world.boxel_env import BoxelTestEnv as E

class Stub(wp.WorldPlacement):
    _SAFE_TABLE_X_RANGE, _SAFE_TABLE_Y_RANGE = E._SAFE_TABLE_X_RANGE, E._SAFE_TABLE_Y_RANGE
    _TABLE_PLACE_X_RANGE, _TABLE_PLACE_Y_RANGE = E._TABLE_PLACE_X_RANGE, E._TABLE_PLACE_Y_RANGE
    _ROBOT_BASE_XY, _PANDA_REACH_RADIUS = E._ROBOT_BASE_XY, E._PANDA_REACH_RADIUS
    _tray_xy = None

s = Stub()
places = s._damage_places()

def free_left(xys):
    out = []
    for cen, hp in places:
        free = np.ones(len(cen), dtype=bool)
        for x, y in xys:
            free &= ~((np.abs(cen[:, 0] - x) < hp + 0.03 - 1e-3) & (np.abs(cen[:, 1] - y) < hp + 0.03 - 1e-3))
        out.append(int(free.sum()))
    return out

same = []          # the switch's own draw, through the callers' entry point, at the default spacing
for seed in range(5):
    block = s._block_xy_positions(4, np.random.RandomState(seed), constrain_to_reach=True)
    again = s._block_xy_positions(4, np.random.RandomState(seed), constrain_to_reach=True)
    today = s._random_xy_positions(4, np.random.RandomState(seed), constrain_to_reach=True)
    damage = (s._damage_xy_positions(4, np.random.RandomState(seed))
              if wp.BLOCK_LAYOUT == 'damage' else None)
    same.append({'block': block, 'again': again, 'today': today, 'damage': damage})
rows = []          # the crowded counts at the gradient spacing: the damage layout against the spread draw
for n in (6, 8, 10):
    margin = round(max(0.09, 0.15 - 0.01 * (n - 5)), 3)
    for seed in range(5):
        spread = s._random_xy_positions(n, np.random.RandomState(seed), margin=margin,
                                        edge_margin=0.03, constrain_to_reach=True)
        damage = (s._damage_xy_positions(n, np.random.RandomState(seed), margin=margin)
                  if wp.BLOCK_LAYOUT == 'damage' else None)
        rows.append({'n': n, 'margin': margin, 'damage': damage, 'free_spread': free_left(spread),
                     'free_damage': free_left(damage) if damage else None})
print(json.dumps({'layout': wp.BLOCK_LAYOUT, 'window': wp.hidden_window_margin(0.10),
                  'places': [len(c) for c, _ in places], 'same': same, 'rows': rows}))
'''


def _run(probe, **env_set):
    """``probe`` in a fresh interpreter with no SB_ placement variable but ``env_set``."""
    pytest.importorskip('pybullet')     # world_placement imports it
    env = dict(os.environ)
    for k in ('SB_BLOCK_LAYOUT', 'SB_EDGE_MARGIN', 'SB_OBJECT_SPACING', 'SB_SCENE_SCALE'):
        env.pop(k, None)
    env.update(env_set)
    out = subprocess.run([sys.executable, '-c', probe], cwd=REPO, env=env,
                         capture_output=True, text=True, check=True).stdout
    return json.loads(out.strip().splitlines()[-1])


def _probe(value):
    return _run(PROBE, **({} if value is None else {'SB_BLOCK_LAYOUT': value}))


def _in_reach(x, y):
    return ((x + 0.4) ** 2 + y ** 2) ** 0.5 <= 0.65 + 1e-9


def test_unset_is_todays_draw_unchanged():
    r = _probe(None)
    assert r['layout'] == 'uniform'
    assert r['window'] == 0.10                     # the cubes' window margin is their spacing
    for row in r['same']:
        assert row['block'] == row['today']        # the same draw, number for number


def test_damage_layout_keeps_the_rules_and_takes_more_places():
    r = _probe('damage')
    assert r['layout'] == 'damage'
    assert r['window'] == 0.02
    assert r['places'] == [8, 28, 88]              # 20, 10 and 5 cm places within the set-down reach
    for row in r['same']:
        assert row['block'] == row['damage'] == row['again']   # deterministic in the seed
        assert row['block'] != row['today']
    tot = {'spread': [0, 0, 0], 'damage': [0, 0, 0]}
    for row in r['rows']:
        xys = row['damage']
        assert len(xys) == row['n']
        assert all(-0.07 <= x <= 0.67 and -0.37 <= y <= 0.37 and _in_reach(x, y) for x, y in xys)
        assert all(((x1 - x2) ** 2 + (y1 - y2) ** 2) ** 0.5 >= row['margin'] - 1e-9
                   for i, (x1, y1) in enumerate(xys) for (x2, y2) in xys[i + 1:])
        for k in range(3):
            tot['spread'][k] += row['free_spread'][k]
            tot['damage'][k] += row['free_damage'][k]
    # over the 15 layouts, fewer places left at every size than the spread draw leaves
    assert all(d < s for d, s in zip(tot['damage'], tot['spread'])), tot


# Instance 33005 of the damage family (8 blocks, spacing 0.12, built without a redraw): its
# blocks' places as the family's certification stored them (placement thread, damage\cert\
# probe.jsonl, rounded to 0.1 mm), in the blocks' order.
PLACES_33005 = [[0.1225, 0.2273], [0.0752, -0.1955], [0.0248, 0.0246], [0.1717, -0.0282],
                [0.0178, -0.3041], [-0.0207, 0.2783], [0.2251, -0.1752], [0.2324, 0.1229]]

PIN_PROBE = PROBE.split('same = []')[0] + '''
print(json.dumps({'layout': wp.BLOCK_LAYOUT, 'spacing': wp.OBJECT_SPACING_M,
                  'xys': s._block_xy_positions(8, np.random.RandomState(33005), constrain_to_reach=True)}))
'''


def test_damage_layout_still_draws_the_stored_places():
    """Review M7: the damage rule, which the middle layout now also runs (with the middles
    standing), still draws the places the damage family was certified on."""
    r = _run(PIN_PROBE, SB_BLOCK_LAYOUT='damage', SB_OBJECT_SPACING='0.12')
    assert r['layout'] == 'damage' and r['spacing'] == 0.12
    assert len(r['xys']) == len(PLACES_33005)
    for (x, y), (px, py) in zip(r['xys'], PLACES_33005):
        assert abs(x - px) <= 1e-4 and abs(y - py) <= 1e-4, (x, y, px, py)


MIDDLE_PROBE = PROBE.split('same = []')[0] + '''
rows = []
for n in (6, 8, 10, 12):
    margin = round(max(0.09, 0.15 - 0.01 * (n - 5)), 3)
    for seed in range(5):
        g = np.random.RandomState(100 + seed)        # sizes as the scenes draw them: 5 to 6 cm wide, 10 to 15 cm tall
        ext = [(float(w), float(w), float(h)) for w, h in zip(g.uniform(0.05, 0.06, n), g.uniform(0.10, 0.15, n))]
        a = s._middle_xy_positions(n, np.random.RandomState(seed), margin=margin, extents=ext)
        b = s._middle_xy_positions(n, np.random.RandomState(seed), margin=margin, extents=ext)
        # the callers' entry point at the default spacing (6 blocks fit it)
        entry = (s._block_xy_positions(n, np.random.RandomState(seed), extents=ext, constrain_to_reach=True)
                 if n == 6 else None)
        direct = s._middle_xy_positions(n, np.random.RandomState(seed), extents=ext) if n == 6 else None
        rows.append({'n': n, 'margin': margin, 'xys': a, 'again': b, 'entry': entry, 'direct': direct,
                     'extents': ext})
cells = [[float(x), float(y)] for x, y in places[list(wp.DAMAGE_SIZES_M).index(wp.MIDDLE_SIZE_M)][0]]
g0 = np.random.RandomState(1)
none = s._middle_xy_positions(0, g0)
untouched = int(g0.randint(1 << 30)) == int(np.random.RandomState(1).randint(1 << 30))   # no blocks, no draw
print(json.dumps({'layout': wp.BLOCK_LAYOUT, 'window': wp.hidden_window_margin(0.10), 'rows': rows,
                  'cells': cells, 'jitter': wp.MIDDLE_JITTER_M, 'reach': float(E._PANDA_REACH_RADIUS),
                  'base': [float(v) for v in E._ROBOT_BASE_XY],
                  'min_h': wp.MIDDLE_MIN_HEIGHT_M, 'min_w': wp.MIDDLE_MIN_WIDTH_M,
                  'none': none, 'none_untouched': untouched}))
'''


def middle_aims(cells, base, reach):
    """The middle layout's aims, worked out here again: (x, y, pulled in) per 20 cm cell, the
    middle, or for a middle past the reach the point on the cell's centre line along x (y the
    middle's) 5 mm inside the reach."""
    bx, by = base
    r = reach - 0.005
    aims = []
    for mx, my in cells:
        if ((mx - bx) ** 2 + (my - by) ** 2) ** 0.5 <= r:
            aims.append((mx, my, False))
        else:
            aims.append((bx + (r ** 2 - (my - by) ** 2) ** 0.5, my, True))
    return aims


def blocks_at_aims(xys, aims, jitter, tol):
    """aim index -> the blocks standing on one of its centre lines within ``jitter`` of it (on
    the line y = the aim's only, for an aim pulled in)."""
    at = {}
    for i, (x, y) in enumerate(xys):
        for k, (ax, ay, pulled) in enumerate(aims):
            on_x_line = abs(y - ay) <= tol and abs(x - ax) <= jitter + tol
            on_y_line = abs(x - ax) <= tol and abs(y - ay) <= jitter + tol and not pulled
            if on_x_line or on_y_line:
                at.setdefault(k, []).append(i)
    return at


def hand_out(at, aims, base, extents, min_h, min_w):
    """(the blocks at the aims from the nearest to the base, the blocks in the rule's order:
    those at least min_h tall and min_w wide first, then the taller, the wider, the earlier)."""
    bx, by = base
    near = sorted(at, key=lambda k: (round(((aims[k][0] - bx) ** 2 + (aims[k][1] - by) ** 2) ** 0.5, 9),
                                     aims[k][0], aims[k][1]))
    ranked = sorted(range(len(extents)), key=lambda i: (
        not (extents[i][2] >= min_h and min(extents[i][:2]) >= min_w),
        -extents[i][2], -min(extents[i][:2]), i))
    return [at[k][0] for k in near], ranked[:len(at)]


def test_middle_layout_stands_the_blocks_that_hide_in_the_middles():
    """SB_BLOCK_LAYOUT=middle (coordinator 11 Dec 23:0x; the review of the middle layout, M2, M3,
    N4): one block on a centre line of each 20 cm cell in reach, within the jitter of its aim,
    the two far aims pulled in along x only; the blocks at least 12.5 cm tall and 5.5 cm wide,
    then the taller, nearest the base; the window, reach and spacing hold; no blocks, no draw."""
    r = _run(MIDDLE_PROBE, SB_BLOCK_LAYOUT='middle')
    assert r['layout'] == 'middle' and r['window'] == 0.02
    assert len(r['cells']) == 8
    assert r['none'] == [] and r['none_untouched']                # no blocks: nothing drawn from the stream
    aims = middle_aims(r['cells'], r['base'], r['reach'])
    assert sorted((round(ax, 3), round(ay, 3)) for ax, ay, pulled in aims if pulled) == [(0.171, -0.3), (0.171, 0.3)]
    for row in r['rows']:
        xys, ext, n = row['xys'], row['extents'], row['n']
        assert xys == row['again']                                # deterministic in the seed
        assert row['entry'] == row['direct']                      # the entry point is the middle layout
        assert len(xys) == n
        assert all(-0.07 <= x <= 0.67 and -0.37 <= y <= 0.37 and _in_reach(x, y) for x, y in xys)
        assert all(((x1 - x2) ** 2 + (y1 - y2) ** 2) ** 0.5 >= row['margin'] - 1e-9
                   for i, (x1, y1) in enumerate(xys) for (x2, y2) in xys[i + 1:])
        at = blocks_at_aims(xys, aims, r['jitter'], 1e-12)
        assert all(len(v) == 1 for v in at.values())             # one block an aim
        assert len(at) == min(n, 8)                               # every aim has one (all 8 from 8 blocks)
        got, wanted = hand_out(at, aims, r['base'], ext, r['min_h'], r['min_w'])
        assert got == wanted                                      # the blocks that hide nearest the base


def _batch():
    pytest.importorskip('fcntl')    # batch.py runs in WSL and on the cluster, not on Windows
    sys.path.insert(0, os.path.join(REPO, 'tampura_on_sb'))
    import batch
    return batch


def test_batch_gives_our_arms_the_layout(tmp_path, monkeypatch):
    batch = _batch()
    monkeypatch.delenv('SB_BLOCK_LAYOUT', raising=False)
    ns = dict(no_lock=True, glue='/g', wait_max=1, sb_snapshot='/s', out=str(tmp_path), occluders=2,
              cap=60, setup='c2', camera='fixed', code='test', min_avail_gb=0.0, peak_report_gb=6.0,
              seeds='3', targets=None)
    damage = argparse.Namespace(block_layout='damage', **ns)
    for arm in ('S', 'U', 'C'):
        assert batch.sb_command(damage, 7, arm)[1]['SB_BLOCK_LAYOUT'] == 'damage'
    plain = argparse.Namespace(**ns)
    assert 'SB_BLOCK_LAYOUT' not in batch.sb_command(plain, 7)[1]


def test_batch_shell_layout_reaches_no_arm(tmp_path, monkeypatch):
    """Review D1: a layout left in the batch's own shell reaches no arm; only the flag sets it."""
    batch = _batch()
    monkeypatch.setenv('SB_BLOCK_LAYOUT', 'damage')
    ns = dict(no_lock=True, glue='/g', wait_max=1, sb_snapshot='/s', out=str(tmp_path), occluders=2,
              cap=60, setup='c2', camera='fixed', code='test', min_avail_gb=0.0, peak_report_gb=6.0,
              seeds='3', targets=None)
    plain = argparse.Namespace(**ns)
    for arm in ('S', 'U', 'C'):
        assert 'SB_BLOCK_LAYOUT' not in batch.sb_command(plain, 7, arm)[1]
    assert batch.sb_command(argparse.Namespace(block_layout='uniform', **ns), 7)[1]['SB_BLOCK_LAYOUT'] == 'uniform'
    assert 'SB_BLOCK_LAYOUT' not in batch.t_command(plain, str(tmp_path), 7, None)[1]


@pytest.mark.parametrize('flags', [['--block-layout', 'damage'], ['--block-layout', 'middle'],
                                   ['--edge-margin', '0.03']])
def test_batch_refuses_these_families_with_tampura(flags, tmp_path):
    _batch()
    p = subprocess.run([sys.executable, os.path.join(REPO, 'tampura_on_sb', 'batch.py'),
                        '--out', str(tmp_path / 'out'), '--glue', '/g', '--arms', 'S,T'] + flags,
                       cwd=REPO, capture_output=True, text=True)
    assert p.returncode != 0
    assert "TAMPURA's belief grid" in p.stderr
