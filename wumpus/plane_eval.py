"""Episodes of the two planner arms on the continuous diagonal Wumpus
(tracks/wumpus3d/PLANNERS_DESIGN.md, D5), headless, one process per episode.

    python wumpus/plane_eval.py one  --arm ours|lw1 --size N --state S [--merge on|off]
    python wumpus/plane_eval.py run  --arm ... --size N --states 1-8 [--merge ..] --out-dir DIR
                                     [--budget-s 150]   (exit 76: states still pending)
    python wumpus/plane_eval.py table --out-dir DIR [DIR ...]

`one` prints the episode's row as one line "ROW <json>".  `run` starts every
episode as a process of its own, appends its row to DIR/results.jsonl and
skips the rows already there (a state that was tried stays as it ended; a
crash or a timeout is a row with outcome 'crash').  arm ours = our planner
with the K1d domain (wumpus/sb_driver.py, unchanged from the grid) over the
boxels; arm lw1 = LW1 over the same boxels (wumpus/plane_lw1.py).
"""
import argparse
import json
import os
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# The root first, always: wumpus/world.py shares its name with the package
# world/, and a script started as a file has its own folder ahead of a root
# that came in through PYTHONPATH.
if ROOT in sys.path:
    sys.path.remove(ROOT)
sys.path.insert(0, ROOT)

from wumpus import plane                                     # noqa: E402
from wumpus.plane_boxels import Partition, PlaneBoxelEnv     # noqa: E402

EPISODE_TIMEOUT_S = 1800       # ours: run_sb's own limit; the process gets 200 s more
LW1_MAX_TIME_S = 120            # as the grid runs of LW1 alone (diag/DECLARATION.md)


def ids(text):
    out = []
    for part in str(text).split(','):
        a, _, b = part.partition('-')
        out += list(range(int(a), int(b or a) + 1))
    return out


def make(size, state, places='free', merge=True, half=1.0, on_step=None):
    """(world, the planner's places, the episode, the env).  places 'free': a free
    robot with a smell box of half side half (wumpus/plane_spots.py); 'cells':
    the first version, which walks boxel to boxel with the stench rule 'edge'
    (wumpus/plane_boxels.py; Hani, 30 Nov: wrong, still discrete; kept for the
    record)."""
    if places == 'free':
        from wumpus.plane_spots import PlaneSpotEnv, Spots
        world = plane.PlaneWorld(size, state, stench_rule='box', stench_radius=half)
        part = Spots(size, half=half, body=world.body_radius)
        ep = plane.Episode(world, sense_half=half, on_step=on_step)
        return world, part, ep, PlaneSpotEnv(ep, part)
    world = plane.PlaneWorld(size, state)
    part = Partition(size, merge=merge)
    ep = plane.Episode(world, on_step=on_step)
    return world, part, ep, PlaneBoxelEnv(ep, part)


def episode(arm, size, state, merge=True, on_step=None, env_hook=None, max_steps=500, decoy_side=0,
            places='free', half=1.0):
    """Run one episode; returns its row (a dict)."""
    world, part, ep, env = make(size, state, places=places, merge=merge, half=half, on_step=on_step)
    free = places == 'free'
    if env_hook is not None:
        env_hook(env)
    t0 = time.time()
    row = {'arm': arm, 'places': places, 'merge': ('-' if free else 'on' if merge else 'off'),
           'half': half if free else None, 'size': size, 'state': state,
           'boxels': len(part.names()), 'cells': size * size,
           'moves_offered': len(part.adjacent)}
    if arm == 'ours':
        from wumpus import sb_driver
        res = sb_driver.run_sb(env, max_steps=max_steps, log=lambda *_: None, arm='k1d', seed=state,
                               source=('plane-free' if free else f"plane-{'m' if merge else 'u'}"),
                               declared=part.declared(), near=(part.near if free else None),
                               max_time=EPISODE_TIMEOUT_S)
        sb = res['sb']
        row.update(outcome=res['outcome'], reason=res['reason'], actions=sb['actions'],
                   moves=sb['moves'], senses=sb['senses'], planner_calls=sb['planner_calls'],
                   planning_s=sb['planning_s'], domain_sha=sb['domain_sha'], trace=sb['trace'],
                   percepts=sb['percepts_log'],
                   plans=[{k: p[k] for k in ('n', 'time_s', 'here', 'known_safe', 'actions')}
                          for p in sb['plans']])
    elif arm == 'lw1':
        from wumpus import plane_lw1
        res = plane_lw1.run_lw1(env, part, max_steps=max_steps, max_time=LW1_MAX_TIME_S,
                                decoy_side=decoy_side)
        st = res['lw1']['stats'] or {}
        row.update(outcome=res['outcome'], reason=res['reason'], actions=len(res['steps']),
                   moves=sum(1 for s in res['steps'] if s['action'][0] == 'move'),
                   senses=sum(1 for s in res['steps'] if s['obs'] is not None),
                   planner_calls=st.get('calls'), plan_size=st.get('plan'),
                   planning_s=st.get('as_time'), inference_s=st.get('inference'),
                   lw1_total_s=st.get('total'), lw1_stats=st, decoy_side=decoy_side,
                   trace=[' '.join(s['action']) for s in res['steps']],
                   percepts=[[s['k'], s['cell'], s['obs']['stench']] for s in res['steps']
                             if s['obs'] is not None],
                   plans=res['plans'], lw1_exit=res['lw1']['exit'], lw1_unsolved=res['lw1']['unsolved'],
                   lw1_external=res['lw1']['external'], lw1_out_tail=res['lw1']['out_tail'])
    else:
        raise ValueError(f'unknown arm {arm!r} (ours, lw1)')
    # after the episode, for the record only: the truth and the percepts against it
    wum = set(world.wumpus_cells)
    wrong = []
    for p in row['percepts']:
        cell, stench = (p[1], p[2])
        if free:
            truth = bool(set(part.by_name[cell].reach) & {plane.cell_name(c) for c in wum})
        else:
            truth = bool(part.signature[(part.by_name[cell].i0, part.by_name[cell].j0)] & wum)
        if bool(stench) != truth:
            wrong.append(p[0])
    row.update(solved=bool(row['outcome'] == 'success' and ep.held), alive=ep.alive,
               driven=round(env.driven, 4), drive_steps=ep.steps, wall_s=round(time.time() - t0, 3),
               wumpus_cells=[plane.cell_name(c) for c in world.wumpus_cells],
               percepts_wrong=wrong, legs=len(env.legs),
               end=[round(ep.x, 4), round(ep.y, 4)], end_boxel=env.here)
    return row


def episode_classic(arm, size, state, half=1.0, on_step=None, say=None, on_know=None, env_hook=None,
                    gold='touch', lw1_inference='up'):
    """One episode on the continuous classic Wumpus (wumpus/plane_classic.py): a
    free robot, one wumpus, one pit and one gold at real positions, told nothing
    but that the start is safe.  state k = LW1's hidden state k of p<NN>-1f,
    carried to the plane."""
    from wumpus import plane_classic as pcl
    from wumpus import plane_classic_arms as arms
    if gold != 'touch':                          # it senses only where it stands, so a gold "seen in the box" is touch
        raise ValueError(f'the classic world finds the gold by touch only, not {gold!r} (1 Dec meeting)')
    world = pcl.ClassicWorld.from_lw1_state(size, state, half=half)
    ep = pcl.ClassicEpisode(world, sense_half=0.0, on_step=on_step)   # it senses only where it stands
    env = pcl.ClassicEnv(ep, gold=gold)
    if env_hook is not None:
        env_hook(env)
    t0, n = time.time(), world.n                 # n: the board's side (an LW1 cell is pcl.CELL wide)
    if arm == 'ours':                            # ours: K1, the percept rules
        res = arms.run_ours(env, n, half=half, seed=state, say=say, on_know=on_know)
    elif arm == 'oursg':                         # ours on a fixed grid (LW1 alone's points), K1 the same
        res = arms.run_ours(env, n, half=half, seed=state, say=say, on_know=on_know, grid=True)
    elif arm == 'lw1':                         # lw1: told one wumpus, one pit (Hani, 2 Dec)
        res = arms.run_lw1(env, n, half=half, seed=state, say=say, on_know=on_know, inference=lw1_inference)
    elif arm in ('lw1a', 'lw1p'):                # LW1 alone: lw1a on fixed points, lw1p as published
        res = arms.run_lw1_alone(env, n if arm == 'lw1a' else size, half=half, seed=state, say=say, on_know=on_know,
                                 model='points' if arm == 'lw1a' else 'published')
    else:
        raise ValueError(f'unknown arm {arm!r} (ours, oursg, lw1, lw1a, lw1p)')
    row = {'arm': arm, 'places': 'classic', 'merge': gold, 'half': half, 'size': size, 'state': state,
           'side': pcl.SIDE, 'cell': pcl.CELL, 'board': world.n,
           'ff_calls': res.get('ff_calls'), 'lw1_inference': res.get('lw1_inference'),
           'cells': size * size, 'boxels': len(res.get('readings', [])),
           'outcome': res['outcome'], 'reason': res['reason'], 'actions': res['actions'],
           'moves': res['moves'], 'senses': res['senses'], 'planner_calls': res['planner_calls'],
           'planning_s': res['planning_s'], 'trace': res['trace'], 'readings': res['readings'],
           'plans': res['plans'], 'domain_sha': res.get('domain_sha'),
           'solved': bool(res['outcome'] == 'success' and ep.held), 'alive': ep.alive,
           'dead_kind': world.dead_kind if not ep.alive else None,
           'driven': round(env.driven, 4), 'drive_steps': ep.steps, 'wall_s': round(time.time() - t0, 3),
           'world': world.to_dict(), 'end': [round(ep.x, 4), round(ep.y, 4)]}
    wrong = [r['name'] for r in res['readings']
             if r['stench'] != world.stench(r['x'], r['y']) or r['breeze'] != world.breeze(r['x'], r['y'])]
    row['percepts_wrong'] = wrong
    return row


def _load(out_dir):
    path = os.path.join(out_dir, 'results.jsonl')
    rows = []
    if os.path.isfile(path):
        with open(path) as f:
            rows = [json.loads(x) for x in f if x.strip()]
    return rows


def _inf(r):
    """LW1's inference option of a row of the classic arm lw1 ('up' for the rows made before the
    option was recorded, 3 Dec), '-' for every other arm."""
    if r.get('arm') != 'lw1' or r.get('places', 'cells') != 'classic':
        return '-'
    return r.get('lw1_inference') or 'up'


def _geo(r):
    """The world's sizes of a classic row: (box side, LW1 cell width, stench reach past the edge).  Rows made
    before the whole numbers of 3 Dec have boxes of 0.4 on cells of 1; '-' for the other places."""
    if r.get('places', 'cells') != 'classic':
        return '-'
    return (r.get('side', 0.4), r.get('cell', 1), r.get('half', 1.0))


def cmd_run(a):
    from wumpus import plane_classic as pcl
    os.makedirs(a.out_dir, exist_ok=True)
    mkey = a.gold if a.places == 'classic' else '-' if a.places == 'free' else a.merge
    inf = _inf({'arm': a.arm, 'places': a.places, 'lw1_inference': a.lw1_inference})
    geo = _geo({'places': a.places, 'side': pcl.SIDE, 'cell': pcl.CELL, 'half': a.half})
    if a.places == 'classic' and a.half + pcl.HAZARD / 2 - pcl.contact() <= 1e-9:
        print(f'the stench reach {a.half:g} past the edge leaves no safe step for boxes of {pcl.SIDE:g}', flush=True)
        return 2
    if a.places == 'classic' and a.gold != 'touch':
        print('the classic world finds the gold by touch only (it senses only where it stands)', flush=True)
        return 2
    have = {(r['arm'], r.get('places', 'cells'), r['merge'], r['size'], r['state'], _inf(r), _geo(r))
            for r in _load(a.out_dir)}
    todo = [s for s in ids(a.states) if (a.arm, a.places, mkey, a.size, s, inf, geo) not in have]
    t0 = time.time()
    for k, s in enumerate(todo):
        if a.budget_s and time.time() - t0 >= a.budget_s:
            print(f'BUDGET: {len(todo) - k} states pending (exit 76)', flush=True)
            return 76
        t1 = time.time()
        cmd = [sys.executable, '-B', os.path.abspath(__file__), 'one', '--arm', a.arm, '--size',
               str(a.size), '--state', str(s), '--merge', a.merge, '--places', a.places,
               '--half', str(a.half), '--gold', a.gold, '--lw1-inference', a.lw1_inference]
        row, err = None, ''
        try:
            p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=EPISODE_TIMEOUT_S + 200)
            for line in p.stdout.splitlines():
                if line.startswith('ROW '):
                    row = json.loads(line[4:])
            if row is None:
                err = f'exit {p.returncode}: ' + (p.stderr or p.stdout)[-600:]
        except subprocess.TimeoutExpired:
            err = f'no row within {EPISODE_TIMEOUT_S + 200} s'
        if row is None:
            row = {'arm': a.arm, 'places': a.places, 'merge': mkey, 'size': a.size, 'state': s, 'half': a.half,
                   **({'side': pcl.SIDE, 'cell': pcl.CELL} if a.places == 'classic' else {}),
                   'lw1_inference': None if inf == '-' else inf, 'outcome': 'crash',
                   'reason': err, 'solved': False, 'wall_s': round(time.time() - t1, 3)}
        with open(os.path.join(a.out_dir, 'results.jsonl'), 'a') as f:
            f.write(json.dumps(row, default=float) + '\n')
        print(f"{a.arm} {a.places} {a.size}x{a.size} state {s}: {row['outcome']} "
              f"({str(row['reason'])[:90]}), {row.get('actions')} actions, "
              f"{row.get('planner_calls')} calls, driven {row.get('driven')}, {row['wall_s']} s", flush=True)
    return 0


def _mean(xs):
    xs = [x for x in xs if x is not None]
    return sum(xs) / len(xs) if xs else float('nan')


def table(rows):
    """Markdown lines: one per (size, arm, merge)."""
    for r in rows:
        r.setdefault('places', 'cells')
    keys = sorted({(r['size'], r['arm'], r['places'] + ':' + r['merge'], _inf(r), _geo(r)) for r in rows}, key=str)
    out = ['| size | arm | boxels or readings of the first row (cells) | states | solved | died | no plan | out of time | other | driven, mean over solved '
           '| actions, mean over solved | planner calls, mean over solved | planning s, mean over solved |',
           '|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for size, arm, merge, inf, geo in keys:
        rs = [r for r in rows if (r['size'], r['arm'], r['places'] + ':' + r['merge'], _inf(r), _geo(r)) == (size, arm, merge, inf, geo)]
        ok = [r for r in rs if r.get('solved')]
        died = sum(1 for r in rs if r['outcome'] == 'death')
        stuck = sum(1 for r in rs if r['outcome'] == 'stuck')
        late = sum(1 for r in rs if r['outcome'] == 'time_limit')
        other = len(rs) - len(ok) - died - stuck - late
        bx = next((r['boxels'] for r in rs if 'boxels' in r), '?')
        classic = merge.startswith('classic:')
        name = {'ours': 'ours (K1)' if classic else 'ours (K1d)', 'oursg': 'ours (K1) on a fixed grid', 'lw1':'boxels + LW1' + (', told one of each' if classic else ''),
                'lw1a': 'LW1 alone, fixed points', 'lw1p': 'LW1 alone, as published (unit cells)'}[arm] + {
            'classic:-': '', 'classic:touch': ', glitter on touch', 'classic:box': ', gold seen in the box',
            'free:-': ', pairs told', 'cells:on': ', cell version', 'cells:off': ', cell version unmerged'}[merge] + {
            '-': '', 'up': ', LW1 unit resolution', 'ac3': ', LW1 AC3'}[inf]
        where = f'{size}x{size}' if geo == '-' else f'{size}x{size} on cells of {geo[1]:g} (board {size * geo[1]:g}), boxes {geo[0]:g}, stench {geo[2]:g} past'
        out.append(f"| {where} | {name} | {bx} ({size * size}) | {len(rs)} | {len(ok)} | {died} | "
                   f"{stuck} | {late} | {other} | {_mean([r['driven'] for r in ok]):.2f} | "
                   f"{_mean([r['actions'] for r in ok]):.2f} | {_mean([r['planner_calls'] for r in ok]):.2f} | "
                   f"{_mean([r['planning_s'] for r in ok]):.3f} |")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    sub = ap.add_subparsers(dest='cmd', required=True)
    for name in ('one', 'run'):
        sp = sub.add_parser(name)
        sp.add_argument('--arm', required=True, choices=['ours', 'oursg', 'lw1', 'lw1a', 'lw1p'])
        sp.add_argument('--gold', choices=['touch', 'box'], default='touch', help='places classic: how the gold is found (touch only since 3 Dec; box is the old rows)')
        sp.add_argument('--size', type=int, required=True)
        sp.add_argument('--merge', choices=['on', 'off'], default='on', help='places cells only')
        sp.add_argument('--places', choices=['classic', 'free', 'cells'], default='classic')
        sp.add_argument('--half', type=float, default=1.0, help='places free: the smell box half side; places classic: '
                        'how far the stench box reaches past the wumpus box')
        sp.add_argument('--lw1-inference', choices=['up', 'ac3'], default='up',
                        help="places classic, arm lw1: LW1's own inference option (up = unit resolution, "
                             'its default; ac3 = lw1:inference:ac3 with its own groups)')
        if name == 'one':
            sp.add_argument('--state', type=int, required=True)
            sp.add_argument('--decoy-side', type=int, choices=[0, 1], default=0)
        else:
            sp.add_argument('--states', required=True)
            sp.add_argument('--out-dir', required=True)
            sp.add_argument('--budget-s', type=float, default=0)
    sp = sub.add_parser('table')
    sp.add_argument('--out-dir', nargs='+', required=True)
    a = ap.parse_args(argv)
    if a.cmd == 'one':
        if a.places == 'classic':
            row = episode_classic(a.arm, a.size, a.state, half=a.half, gold=a.gold, lw1_inference=a.lw1_inference)
        else:
            row = episode(a.arm, a.size, a.state, merge=a.merge == 'on', decoy_side=a.decoy_side,
                          places=a.places, half=a.half)
        print('ROW ' + json.dumps(row, default=float), flush=True)
        return 0
    if a.cmd == 'run':
        return cmd_run(a)
    rows = [r for d in a.out_dir for r in _load(d)]
    print('\n'.join(table(rows)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
