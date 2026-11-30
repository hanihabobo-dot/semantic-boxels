"""The Doors window without a window (tracks rule 13): the run is the same with and without the
view, the view's board is the console's text grid, the walls look alike without --show-truth, the
pictures are written and hold nothing that is parked, a refused move is shown, LW1's printed PLAN
is read and replayed, the window's camera fills the window and its text lines stand apart.  Builds
DIRECT clients and uses a breadth-first stand-in for the planner (as tests/test_doors.py), so no
planner runs here; run under `flock /root/sb_pipeline.lock` with the other env tests."""
import collections
import json
import os
import subprocess
import sys
import time

import numpy as np
import pytest

from doors import sb_doors
from doors import show_doors as sd
from doors import view as dv
from doors.gridenv import DoorsEnv
from doors.world import DoorsWorld, cell_name

S2 = {2: 1, 4: 2}                          # the doors of LW1's 5x5 hidden state 2
S1_9 = {2: 1, 4: 3, 6: 9, 8: 3}            # the doors of LW1's 9x9 hidden state 1

LW1_SAID = """solving problem for 1 hidden state(s)
hidden[0]=[s={(need-start),(at_p1-3),(normal-execution),(opened_p2-1),(opened_p4-2)}]
calling ff (n=1, acc-time=0)...
calling ff (n=2, acc-time=0.027989)...
calling ff (n=3, acc-time=0.048567)...
PLAN:    0 : start_p1-3
         1 : post-action-4
         2 : move_p1-3_p1-2
         3 : post-action-1
         4 : move_p1-2_p1-1
         5 : post-action-3
         6 : move_p1-1_p2-1
         7 : move_p2-1_p3-1
         8 : post-action-9
         9 : move_p3-1_p3-2
        10 : post-action-7
        11 : move_p3-2_p4-2
        12 : move_p4-2_p5-2
        13 : move_p5-2_p5-3
stats: ff (action-selection) 9 (plan-size) 3 (as-calls) 0.008846 (preprocessing-time) 0.069938 (as-time)
"""                                        # show_doors.py --system lw1, 5x5 state 2, 22 Nov 2026


def _p_pddl(n):
    adj, opened = [], []
    for c in range(1, n + 1):
        for r in range(1, n + 1):
            if r < n:
                adj += [f'(adj p{c}-{r} p{c}-{r + 1})', f'(adj p{c}-{r + 1} p{c}-{r})']
            if c < n:
                adj.append(f'(adj p{c}-{r} p{c + 1}-{r})')
            if c % 2 == 1:
                opened.append(f'(opened p{c}-{r})')
    mid = (n + 1) // 2
    return (f"(define (problem p) (:domain doors) (:objects) (:init {' '.join(adj)} "
            f"(need-start) (at p1-{mid}) {' '.join(opened)}) (:goal (at p{n}-{mid})))")


@pytest.fixture
def world(tmp_path):
    def make(n, doors):
        pf = tmp_path / f'p{n}.pddl'
        pf.write_text(_p_pddl(n))
        hf = tmp_path / f'h{n}.pddl'
        hf.write_text('(define (problem x) (:hidden ' +
                      ' '.join(f'(opened p{c}-{r})' for c, r in doors.items()) + '))')
        return DoorsWorld.from_files(str(pf), str(hf))
    return make


def _bfs(log):
    """The planner's stand-in; `log` gets every call's start, passable cells and plan."""
    def solve(init, goal, max_time):
        at = next(f[1] for f in init if f[0] == 'at')
        ok = {f[1] for f in init if f[0] == 'passable'}
        nb = collections.defaultdict(list)
        for f in init:
            if f[0] == 'adj':
                nb[f[1]].append(f[2])
        prev = {at: None}
        q = collections.deque([at])
        plan = None
        while q:
            c = q.popleft()
            if c == goal[1]:
                plan = []
                while prev[c] is not None:
                    plan.append(('move', prev[c], c))
                    c = prev[c]
                plan = plan[::-1]
                break
            for d in nb[c]:
                if d in ok and d not in prev:
                    prev[d] = c
                    q.append(d)
        log.append((at, sorted(ok), plan))
        return plan, 0.0, ''
    return solve


def _view(w, truth=False, **kw):
    return dv.DoorsView(w.n, w.start, w.goal, w.door_cols,
                        truth=dict(w.doors) if truth else None, **kw)


def _record(res, env):
    sb = res['sb']
    return {'outcome': res['outcome'], 'reason': res['reason'], 'trace': sb['trace'],
            'percepts': sb['percepts'], 'moves': sb['moves'], 'blocked': sb['blocked'],
            'actions': sb['actions'], 'plans': [(q['n'], q['here'], q['length']) for q in sb['plans']],
            'found_rule_cells': sb.get('found_rule_cells'), 'region_sizes': sb['region_sizes'],
            'env': (env.pos, env.n_moves, env.n_blocked, env.n_perceives)}


class _Spy(sd.ShownEnv):
    """ShownEnv that keeps, after every drawing, its own text grid and the view's."""

    def __init__(self, *a):
        super().__init__(*a)
        self.pairs = []

    def draw(self, line, event='sense'):
        super().draw(line, event)
        self.pairs.append((event, self.rows(), self.view.rows()))


@pytest.mark.parametrize('n, doors', [(5, S2), (9, S1_9)])
def test_the_run_is_the_same_with_and_without_the_view(world, monkeypatch, tmp_path, n, doors):
    """Display only: the moves, the bits, the planner's inputs and plans, the counts and the env's
    state are equal for the plain env and for the shown env with a view (DIRECT, pictures on for
    5x5)."""
    plain_calls, seen_calls = [], []
    env0 = DoorsEnv(world(n, doors))
    monkeypatch.setattr(sb_doors, 'solve', _bfs(plain_calls))
    plain = _record(sb_doors.run_sb_doors(env0), env0)
    w = world(n, doors)
    view = _view(w, truth=True, frames_dir=str(tmp_path / 'frames') if n == 5 else None)
    try:
        env1 = sd.ShownEnv(w, 0.0, view)
        monkeypatch.setattr(sb_doors, 'solve', sd.viewed_solve(view, _bfs(seen_calls)))
        seen = _record(sb_doors.run_sb_doors(env1), env1)
        assert plain['outcome'] == 'success'
        assert seen == plain
        assert seen_calls == plain_calls
        assert not view.off
        assert view.pos == w.goal and view.calls == len(plain['plans'])
        assert view.walked == [w.start] + [t.split()[1] for t, c in zip(
            plain['trace'], _arrivals(plain, w)) if c]
    finally:
        view.close()


def _arrivals(rec, w):
    """Per traced move, whether it arrived (a move into a closed cell is refused)."""
    return [w.is_open(t.split()[1]) for t in rec['trace']]


def test_without_a_view_nothing_is_wrapped_and_no_view_is_made():
    solve = object()
    assert sd.viewed_solve(None, solve) is solve
    ns = type('A', (), {'vis': 0, 'paint_frames': None, 'show_truth': False, 'system': 'sb', 'state': 1})()
    assert sd.make_view(ns, 'no such file', 'no such file') is None


@pytest.mark.parametrize('truth', [True, False])
def test_the_view_shows_the_console_grid_at_every_step(world, monkeypatch, tmp_path, truth):
    """After every move and percept the view's board (read from the same state it paints from) is
    the console's text grid; without the truth the real door's d is a ? like any other cell."""
    w = world(5, S2)
    out = str(tmp_path / 'frames')
    view = _view(w, truth=truth, frames_dir=out)
    try:
        env = _Spy(w, 0.0, view)
        monkeypatch.setattr(sb_doors, 'solve', sd.viewed_solve(view, _bfs([])))
        assert sb_doors.run_sb_doors(env)['outcome'] == 'success'
        assert len(env.pairs) > 5
        for event, console, shown in env.pairs:
            want = console if truth else [r.replace('d', '?') for r in console]
            assert shown == want, event
            assert truth or not any('d' in r for r in shown)
        snap = view.snapshot()
        for cell in view.block:                       # the painted bodies follow the same state
            st = view.state(cell)
            pos, rgba = snap[f'block:{cell}']
            assert (pos[2] > 0) == (st != 'door'), cell
            if st != 'door':
                assert rgba == tuple(round(v, 3) for v in dv.RGBA[st]), cell
            else:
                assert snap[f'tile:{cell}'][1] == tuple(round(v, 3) for v in dv.RGBA['door']), cell
        x, y = view.center(w.goal)
        assert snap['robot'][0][:2] == (round(x, 3), round(y, 3))
        book = json.load(open(os.path.join(out, 'frames.json')))
        frames = book['frames']
        assert book['show_truth'] is truth and frames[0]['event'] == 'start'
        assert [f['png'] for f in frames] == [f'frame_{k:03d}.png' for k in range(len(frames))]
        assert all(os.path.isfile(os.path.join(out, f['png'])) for f in frames)
        assert 'move' not in {f['event'] for f in frames}          # an arrived move has no picture
        drawn = [(e, s) for e, _c, s in env.pairs if e != 'move']
        assert [(f['event'], f['rows']) for f in frames if f['event'] in ('sense', 'refused')] == drawn
        assert sum(1 for f in frames if f['event'] == 'plan') == view.calls
    finally:
        view.close()


def test_the_walls_look_alike_until_the_robot_finds_a_door(world):
    """Without --show-truth the view is not given the doors: two hidden states start as the same
    scene.  With it, one marker stands on each real door cell and on no other."""
    a, b = _view(world(5, S2)), _view(world(5, {2: 5, 4: 4}))
    try:
        assert a.truth is None and a.mark == {} and a.snapshot() == b.snapshot()
        assert {rgba for name, (_pos, rgba) in a.snapshot().items() if name.startswith('block:')} == \
            {tuple(round(v, 3) for v in dv.RGBA['possible'])}
        assert not any('d' in r for r in a.rows())
    finally:
        a.close()
        b.close()
    t = _view(world(5, S2), truth=True)
    try:
        assert sorted(t.mark) == ['p2-1', 'p4-2']
        assert all(pos[2] > dv.WALL_H for name, (pos, _c) in t.snapshot().items() if name.startswith('mark:'))
        t.show('p1-1', {'p2-1': 'D', 'p2-2': 'x'}, 'found', 'sense')
        snap = t.snapshot()
        assert snap['mark:p2-1'][0][2] < 0 and snap['mark:p4-2'][0][2] > dv.WALL_H   # found: no marker
    finally:
        t.close()


def test_the_plan_and_the_walked_cells(world):
    w = world(5, S2)
    v = _view(w)
    try:
        v.show_plan(1, 'p1-3', ['p1-2', 'p2-2', 'p3-2', 'p4-2', 'p5-2', 'p5-3'])
        snap = v.snapshot()
        up = [snap[f'dot:{i}'][0] for i in range(6)]
        assert [d[:2] for d in up] == [tuple(round(q, 3) for q in v.dot_xy(c)) for c in v.plan]
        assert up[1][2] > dv.WALL_H and up[3][2] > dv.WALL_H          # on top of the blocks it crosses
        assert 0 < up[0][2] < 0.1
        v.show('p1-2', {'p2-3': 'x', 'p2-2': 'x'}, 'moved', 'sense')
        assert v.plan == ['p2-2', 'p3-2', 'p4-2', 'p5-2', 'p5-3'] and v.walked == ['p1-3', 'p1-2']
        v.show_plan(2, 'p1-2', ['p1-1', 'p2-1'])
        snap = v.snapshot()
        assert snap['dot:0'][0][2] > 0 and snap['dot:1'][0][2] > 0
        assert all(snap[f'dot:{i}'][0][2] < 0 for i in range(2, 6))   # the old plan's squares are parked
        assert snap['tile:p1-3'][1] == tuple(round(c, 3) for c in dv.RGBA['walked'])
        assert snap['tile:p5-3'][1] == tuple(round(c, 3) for c in dv.RGBA['goal'])
        v.show_plan(3, 'p1-2', None)
        assert v.plan == [] and 'no plan' in v.status
        v.show('p1-1', {'p2-1': 'D'}, 'found', 'sense')
        v.show_plan(4, 'p1-1', ['p2-1', 'p3-1'])
        snap = v.snapshot()
        assert snap['block:p2-1'][0][2] < 0                           # the found door has no block
        assert snap['dot:0'][0][2] > dv.WALL_H                        # its square clears the blocks in front
        assert 0 < snap['dot:1'][0][2] < 0.1
    finally:
        v.close()


def test_the_picture_holds_the_robot_and_a_found_door(world, tmp_path):
    w = world(5, S2)
    out = str(tmp_path / 'frames')
    v = _view(w, frames_dir=out)
    try:
        v.show('p3-1', {'p2-1': 'D', 'p2-2': 'x', 'p2-3': 'x', 'p2-4': 'x', 'p2-5': 'x'}, 'at p3-1', 'sense')
        from PIL import Image
        img = Image.open(os.path.join(out, 'frame_001.png'))
        assert img.size == (dv.W, dv.H + dv.BAND)
        board = v.board()
        cam = dv.camera(w.n)
        x, y = v.center('p3-1')
        r, g, b = board.getpixel(tuple(int(c) for c in dv.project(*cam, [x, y, 0.62])))
        assert r > g + 50 and r > b + 50                               # the robot's red
        x, y = v.center('p2-1')
        r, g, b = board.getpixel(tuple(int(c) for c in dv.project(*cam, [x, y, 0.02])))
        assert g > r + 50 and g > b + 50                               # the found door's green tile
    finally:
        v.close()
    with pytest.raises(ValueError, match='frames of another run'):
        _view(w, frames_dir=out)


@pytest.mark.parametrize('n', [5, 19])
def test_the_board_fits_the_picture(world, n):
    v = _view(world(n, {c: 1 for c in range(2, n + 1, 2)}))
    try:
        cam = dv.camera(n)
        for x in (0.0, n * dv.S):
            for y in (0.0, n * dv.S):
                for z in (0.0, dv.WALL_H + 0.2):
                    px, py = dv.project(*cam, [x, y, z])
                    assert 0 < px < dv.W and dv.HEAD < py < dv.H, (n, x, y, z)
        assert dv.camera_pose(n) == {'distance': 1.5 * n + 2, 'yaw': 0, 'pitch': -60,
                                     'target': [n / 2, n / 2, 0]}       # wumpus/env.py's camera
    finally:
        v.close()


SB_TITLE = 'Doors 5x5, LW1 hidden state 2, our arm'
LW1_TITLE = ('Doors 5x5, LW1 hidden state 2, LW1, its printed PLAN replayed after its run '
             '(no percepts in its output)')                        # show_doors.py's make_view


def _box(n):
    return [(x, y, z) for x in (-0.1, n + 0.1) for y in (-0.1, n + 0.1) for z in (0.0, dv.TALL)]


@pytest.mark.parametrize('n', [5, 7, 9, 13, 19])
@pytest.mark.parametrize('rows', [1, 2])
def test_the_window_camera_fills_the_window_under_the_text(n, rows):
    """PyBullet's window (1024 x 768, 90 degree lens): the whole board lies under the text band and
    inside the edges, as near as it fits, and is more than half the window wide and high; the
    pictures' camera through the same lens leaves it under a third of the width."""
    wide, high, proj = dv.GUI_LENS
    top = dv.text_band(rows)
    pose = dv.gui_camera(n, dv.GUI_LENS, top)
    assert pose['yaw'] == 0 and pose['pitch'] == dv.GUI_PITCH and pose['target'][0] == n / 2
    view = dv.view_of(pose)
    at = [dv.project(view, proj, c, wide, high) for c in _box(n)]
    xs, ys = [a[0] for a in at], [a[1] for a in at]
    assert dv.EDGE <= min(xs) and max(xs) <= wide - dv.EDGE and top <= min(ys) and max(ys) <= high - dv.EDGE
    assert abs((min(ys) + max(ys)) / 2 - (top + high - dv.EDGE) / 2) < 1          # in the middle of the height
    assert max((max(ys) - min(ys)) / (high - dv.EDGE - top),
               (max(xs) - min(xs)) / (wide - 2 * dv.EDGE)) > 0.98                 # nearer would not fit
    near_l, near_r, far_l = (dv.project(view, proj, c, wide, high) for c in ([0, 0, 0], [n, 0, 0], [0, n, 0]))
    assert near_r[0] - near_l[0] > 0.55 * wide and near_l[1] - far_l[1] > 0.6 * high
    old = dv.view_of(dv.camera_pose(n))
    old_l, old_r = (dv.project(old, proj, c, wide, high) for c in ([0, 0, 0], [n, 0, 0]))
    assert old_r[0] - old_l[0] < 0.3 * wide


def test_a_window_pixel_and_its_world_point():
    pose = dv.gui_camera(9, dv.GUI_LENS, dv.text_band(1))
    wide, high, proj = dv.GUI_LENS
    for px, py in ((12, 38), (512, 384), (1000, 700)):
        x, y = dv.project(dv.view_of(pose), proj, dv.gui_anchor(pose, dv.GUI_LENS, px, py), wide, high)
        assert abs(x - px) < 0.01 and abs(y - py) < 0.01


def test_the_title_in_lines():
    assert dv.title_rows(SB_TITLE, 93) == [SB_TITLE]
    assert dv.title_rows(LW1_TITLE, 93) == [
        'Doors 5x5, LW1 hidden state 2, LW1,',
        'its printed PLAN replayed after its run (no percepts in its output)']
    for chars in (93, 40, 20):
        rows = dv.title_rows(LW1_TITLE, chars)
        assert ' '.join(rows) == LW1_TITLE and all(len(r) <= chars for r in rows)
    assert dv.title_rows('', 93) == []


@pytest.mark.parametrize('n, title, status, rows', [
    (5, SB_TITLE, '[  7] sense at p3-2: the door to the right IS in my row', 1),
    (19, 'Doors 19x19, LW1 hidden state 1, our arm',
     '[160] sense at p17-10: the door to the right is not in my row', 1),
    (5, LW1_TITLE, 'move 8 of 8: to p5-3  (3 planner calls in all)', 2)])
def test_the_window_text_lines_are_apart_and_inside(world, monkeypatch, n, title, status, rows):
    """The title and the status of the window (no window here: the flag only): one line under the
    other from the top left corner, a line's height apart, none wider than the window, all above
    the board."""
    put = {}

    def add(text, pos, **kw):
        put[text] = (list(pos), kw.get('textSize'))
        return len(put)

    monkeypatch.setattr(dv.p, 'addUserDebugText', add)
    monkeypatch.setattr(dv.p, 'removeUserDebugItem', lambda i, **kw: None)
    v = _view(world(n, {c: 1 for c in range(2, n + 1, 2)}), title=title)
    try:
        v.gui = True
        v.show(v.start, {}, status, 'sense')
        wide, high, proj = v.lens
        assert v.lens == dv.GUI_LENS and len(v.title_lines) == rows and ' '.join(v.title_lines) == title
        lines = v.title_lines + [status]
        cam = dv.view_of(v.cam)
        at = [dv.project(cam, proj, put[t][0], wide, high) for t in lines]
        assert all(abs(x - dv.EDGE) < 0.5 for x, _y in at)                        # from the left edge
        assert [round(y) for _x, y in at] == [dv.EDGE + dv.LINE_PX * (k + 1) for k in range(len(lines))]
        assert all(put[t][1] == dv.TEXT_SIZE for t in lines)
        assert all(dv.EDGE + len(t) * dv.CHAR_PX <= wide for t in lines)          # no line leaves the window
        board = [dv.project(cam, proj, c, wide, high) for c in _box(n)]
        assert at[-1][1] < v.top <= min(y for _x, y in board)                     # the board starts under them
    finally:
        v.gui = False
        v.close()


def test_the_window_lens_as_reported(monkeypatch):
    """The window's size and vertical scale are taken as PyBullet reports them, the horizontal
    scale follows from them; a report without a usable size or scale gives the window as it opens."""
    said = [800, 600, (0.0,) * 16, (1.0, 0, 0, 0, 0, 1.0, 0, 0, 0, 0, -1.0, -1.0, 0, 0, -0.02, 0)]
    monkeypatch.setattr(dv.p, 'getDebugVisualizerCamera', lambda **kw: tuple(said))
    wide, high, proj = dv.gui_lens(0)
    assert (wide, high) == (800, 600) and proj[0] == 0.75 and proj[5] == 1.0 and len(proj) == 16
    assert abs(dv.GUI_LENS[2][0] - 0.75) < 1e-6 and abs(dv.GUI_LENS[2][5] - 1.0) < 1e-6
    said[0] = 0
    assert dv.gui_lens(0) == dv.GUI_LENS
    said[0], said[3] = 800, (0.0,) * 16
    assert dv.gui_lens(0) == dv.GUI_LENS

    def gone(**kw):
        raise dv.p.error('Not connected to physics server.')
    monkeypatch.setattr(dv.p, 'getDebugVisualizerCamera', gone)
    assert dv.gui_lens(0) == dv.GUI_LENS


def test_a_view_off_screen_works_out_no_window_camera(world, monkeypatch):
    monkeypatch.setattr(dv, 'gui_camera', lambda *a: pytest.fail('the window camera was asked for'))
    v = _view(world(5, S2), title='T')
    try:
        v.show('p1-2', {'p2-2': 'x'}, 'one', 'sense')
        v.show_plan(1, 'p1-2', ['p1-1'])
    finally:
        v.close()


@pytest.mark.skipif(not sys.platform.startswith('linux'), reason='run_procs.sh reads /proc')
def test_run_procs_lists_and_ends_a_doors_run(tmp_path):
    """run.ps1 ends a run whose window was closed with `run_procs.sh kill-mine TEXT`, TEXT being the
    doors line up to the state: a stand-in show_doors.py is listed and ended by it (state 77 is no
    state of LW1's, so no real run has this text)."""
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    with open(os.path.join(root, 'tools', 'run_procs.sh'), encoding='utf-8') as f:
        procs = f.read().replace('\r', '')                  # run.ps1 feeds it through tr -d '\r'
    (tmp_path / 'doors').mkdir()
    (tmp_path / 'doors' / 'show_doors.py').write_text('import time\ntime.sleep(120)\n')
    proc = subprocess.Popen([sys.executable, 'doors/show_doors.py', '--size', '05', '--state', '77',
                             '--vis', '1'], cwd=str(tmp_path))
    try:
        def run_procs(*args):
            return subprocess.run(['bash', '-s', '--', *args], input=procs,
                                  capture_output=True, text=True, timeout=60).stdout
        line = ''
        for _ in range(50):
            mine = [ln for ln in run_procs('list').splitlines() if ln.startswith(f'pid {proc.pid} ')]
            if mine:
                line = mine[0]
                break
            time.sleep(0.2)
        assert 'doors N=05 state 77, GUI' in line, line
        run_procs('kill-mine', 'doors/show_doors.py --size 05 --state 77', '100')
        assert proc.wait(timeout=20) is not None
    finally:
        if proc.poll() is None:
            proc.kill()


def test_the_gui_labels_without_a_window(world, monkeypatch):
    """The GUI's debug text with no GUI connected (the flag only, as tests/test_wumpus_paint.py):
    D, x and G where the board has them, the title and the status, and only changed texts are
    replaced."""
    calls, removed = [], []

    def add(text, pos, **kw):
        calls.append((text, kw.get('textColorRGB')))
        return len(calls)

    monkeypatch.setattr(dv.p, 'addUserDebugText', add)
    monkeypatch.setattr(dv.p, 'removeUserDebugItem', lambda i, **kw: removed.append(i))
    v = _view(world(5, S2), title='T')
    try:
        v.gui = True
        v.show('p1-3', {'p2-3': 'x'}, 'one', 'sense')
        assert sorted(t for t, _c in calls) == ['G', 'T', 'one', 'x']
        assert ('x', [1, 1, 1]) in calls and removed == []
        v.show('p1-3', {'p2-3': 'x'}, 'two', 'sense')
        assert [t for t, _c in calls][4:] == ['two'] and len(removed) == 1         # the status only
    finally:
        v.gui = False
        v.close()


def test_lw1_printed_plan_is_read_and_replayed(world):
    acts = sd.lw1_actions(LW1_SAID.splitlines(keepends=True))
    assert len(acts) == 14 and acts[0] == 'start_p1-3' and acts[1] == 'post-action-4'
    assert acts[-1] == 'move_p5-2_p5-3'
    assert sd.lw1_actions(['calling ff (n=1, acc-time=0)...\n']) == []
    w = world(5, S2)
    v = _view(w, knows=False)
    try:
        assert sd.replay_lw1(v, acts, '3', 0.0) is True
        assert v.walked == ['p1-3', 'p1-2', 'p1-1', 'p2-1', 'p3-1', 'p3-2', 'p4-2', 'p5-2', 'p5-3']
        assert v.pos == 'p5-3' and v.known == {} and 'move 8 of 8' in v.status
        snap = v.snapshot()
        assert snap['block:p2-1'][0][2] < 0 and snap['block:p4-2'][0][2] < 0     # it walked through
        assert snap['block:p2-2'][0][2] > 0
        assert snap['tile:p2-1'][1] == tuple(round(c, 3) for c in dv.RGBA['walked'])
        assert '#' in v.rows()[2] and '?' not in ''.join(v.rows())               # no knowledge drawn
        assert v.rows()[0] == '. . . # .' and v.rows()[1] == '. # . . .'         # walked through: no #
        assert 'p2-1' not in v.labels() and v.where() == 'robot at p5-3'         # no planner line
    finally:
        v.close()
    v = _view(w, knows=False)
    try:
        assert sd.replay_lw1(v, ['start_p1-3', 'move_p1-1_p2-1'], '1', 0.0) is False
        assert 'replay stopped' in v.status and v.pos == 'p1-3'
        assert sd.replay_lw1(v, [], '0', 0.0) is False
    finally:
        v.close()


def test_a_refused_move_is_shown(world, tmp_path, capsys):
    """A move into a closed cell (the arm's loop makes none on these layouts): the env's answer
    is the plain env's, the cell turns x, the robot stays and the picture's event is 'refused'."""
    w = world(5, S2)
    plain = DoorsEnv(world(5, S2)).move('p2-3')
    v = _view(w, frames_dir=str(tmp_path / 'frames'))
    try:
        env = sd.ShownEnv(w, 0.0, v)
        v.show_plan(1, 'p1-3', ['p2-3', 'p3-3'])
        res = env.move('p2-3')
        assert res == plain and res['blocked'] and env.pos == 'p1-3'
        assert 'REFUSED' in capsys.readouterr().out
        last = v.frames[-1]
        assert last['event'] == 'refused' and last['robot_cell'] == 'p1-3' and last['rows'][2] == 'R x . ? G'
        assert v.known == {'p2-3': 'x'} and v.plan == ['p2-3', 'p3-3']      # the plan stays until the next call
        assert v.snapshot()['block:p2-3'][1] == tuple(round(c, 3) for c in dv.RGBA['ruled_out'])
    finally:
        v.close()


@pytest.mark.parametrize('n', [5, 9, 19])
def test_nothing_parked_is_in_the_picture(world, n):
    """A found door's block and marker and an old plan's squares are parked under the board: with
    the doors in the nearest row (the worst case for the camera) the picture holds nothing below
    the board's near edge or above its far edge."""
    w = world(n, {c: n for c in range(2, n + 1, 2)})
    v = _view(w, truth=True)
    try:
        v.show_plan(1, w.start, [cell_name(c, n) for c in range(1, n + 1)])
        known = {cell_name(c, r): 'x' for c in w.door_cols for r in range(1, n + 1)}
        known.update({cell_name(c, n): 'D' for c in w.door_cols})
        v.show(cell_name(1, n), known, 'all found', 'sense')
        v.show_plan(2, cell_name(1, n), None)
        snap = v.snapshot()
        assert all(pos[2] < 0 for name, (pos, _c) in snap.items() if name.startswith(('dot:', 'mark:')))
        assert all(snap[f'block:{cell_name(c, n)}'][0][2] < 0 for c in w.door_cols)
        img = np.asarray(v.board())
        cam = dv.camera(n)
        near = int(dv.project(*cam, [n / 2, -0.1, -0.05])[1]) + 4
        far = int(dv.project(*cam, [n / 2, n + 0.1, dv.WALL_H + 0.02])[1]) - 4
        ground = img[-1, 0]
        assert (img[near:] == ground).all() and (img[:far] == ground).all()
    finally:
        v.close()
