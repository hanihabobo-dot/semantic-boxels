"""The planner arms on the continuous classic Wumpus (wumpus/plane_classic.py).

Every arm gets the same things: the env behind plane_classic.Blind (pose,
reading, drive, grab), the same maker of places (plane_classic.places_now: the
reading points, real rim points around them, drives of at most keep + HOP),
the same limits.  What differs is the planner and what it may conclude.

ours   our determinise-and-replan loop with the K1 domain, byte for byte the
       grid's (wumpus/sb_domain.py, pddl/domain_wumpus_k1.pddl).  The init is
       written by the grid's writer (sb_problem.InitWriter): a visited place
       is free space, a frontier place a shadow to sense, `adj c b` says that
       a reading at c tells about a robot standing at b (b within REACH - SIDE
       of c), the motions are the straight drives that are safe by the
       one-step rule (exact test).  The planner's own derived rule `safe`
       decides where it may go; the optimistic outcome of a sense is "the gold
       is here", and a reading that refutes it ends the plan.

lw1    boxels + LW1: a fresh, fully ground LW1 problem at every replan, one
       multi-valued variable per hazard: LW1 is told there is exactly one
       wumpus and one pit (Hani, 2 Dec: the standard Wumpus tells the count).
       On a map with several wumpuses (the wall maps copied from the 2D
       thread, Hani 4 Dec) the model `count`: yes/no values and the number of
       wumpuses told by the 2D thread's counter (lw1_problem).

Returns {'outcome': 'success' | 'death' | 'stuck' | 'step_limit' | 'error',
'reason', and the record}.
"""
import math
import random
import time

from wumpus import lw1_count
from wumpus import plane_classic as pc
from wumpus import sb_domain, sb_driver, sb_problem

CAP = 16             # frontier places offered per planner call; all of them before an arm is called stuck
# an episode ends as step_limit after this many readings, counted as sense actions (st['senses']): ours, oursg and
# lw1 sense once per stop, lw1a after every move LW1 makes, revisits included.  600 was set for the 0.4 world; with boxes of 1 on a board of 10 the boxel arms need about
# (9 / 0.375)^2 = 576 readings to cover it (review of 3 Dec), so the cap is raised until it no longer binds and the
# 1800 s per episode is the limit for every arm
MAX_READINGS = 2000
# one planner call (ours, oursg) or one LW1 run (lw1) may take this long; the call that reaches it ends the
# episode as time_limit.  60 s until 4 Dec, our own number; 300 s on Hani's word of 4 Dec ("make it 5 min")
PLAN_MAX_TIME = 300.0


def _here(places, pose):
    for name, p in places.items():
        if p['kind'] == 'visited' and pc.bdist(p['xy'], pose) < 1e-6:
            return name
    raise RuntimeError(f'the robot at {pose} stands on no visited place')


def _reader(env, know, st, say, on_know):
    def read():
        r = env.perceive()
        if not r['ok']:
            return None
        rec = know.add(r['x'], r['y'], r['stench'], r['breeze'], r['gold'])
        st['senses'] += 1
        if on_know is not None:
            on_know(know, rec)
        say(f"reading {rec['name']} at ({r['x']:.2f}, {r['y']:.2f}): stench {'yes' if r['stench'] else 'no'}, "
            f"breeze {'yes' if r['breeze'] else 'no'}" + (', gold seen' if r['gold'] else '')
            + (', glitter' if r['gold_in_reach'] else ''))
        return r
    return read


def grid_places(know: pc.Knowledge, n: int, half: float = pc.HALF):
    """Ours on a fixed grid (arm oursg; the meeting of 1 Dec: "knowledge fluents ... with a static
    discretization"): every point of LW1 alone's grid (alone_grid: 0.5 + pitch * i per axis, the
    same points as arm lw1a) is a place in every planner call, no cap and no filter.  'visited':
    a reading was taken there; every other point is a place to sense, and K1's own derived `safe`
    decides which of them the robot may enter.  Drives: between grid neighbours, four directions
    (as lw1a), not checked against the hazards: a neighbour is at most SIDE away, so the robot's
    boxes at the two ends cover the whole drive and K1's (safe ?b) on the end is the whole test.
    Points whose robot box meets a wall and drives through a wall are left out (the walls are
    told).  Returns (places, moves, reading name -> place name)."""
    m, xy, _, _ = alone_grid(n, half)
    at = {}
    for i in range(m):
        for j in range(m):
            q = xy(i, j)
            if know.walls and pc.wall_hit(q[0], q[1], pc.SIDE / 2, know.walls):
                continue
            at[(i, j)] = q
    of = {}                                         # a reading -> its grid point (the robot stands on points only)
    for r in know.readings:
        i, j = (int(round((v - 0.5) / alone_pitch(half))) for v in (r['x'], r['y']))
        if (i, j) not in at or pc.bdist(at[(i, j)], (r['x'], r['y'])) > 1e-6:
            raise RuntimeError(f"ours on a grid: the reading {r['name']} at ({r['x']}, {r['y']}) is on no grid point")
        of[r['name']] = f'g{i}-{j}'
    seen = set(of.values())
    places = {f'g{i}-{j}': {'xy': q, 'kind': 'visited' if f'g{i}-{j}' in seen else 'frontier'}
              for (i, j), q in at.items()}
    moves = []
    for (i, j), q in at.items():
        for di, dj in ((1, 0), (0, 1)):
            q2 = at.get((i + di, j + dj))
            if q2 is None or (know.walls and not pc.wall_free_line(q, q2, pc.SIDE / 2, know.walls)):
                continue
            a, b = f'g{i}-{j}', f'g{i + di}-{j + dj}'
            moves += [(a, b), (b, a)]
    return places, moves, of


def run_ours(env, n: int, half: float = pc.HALF, seed=0, max_readings=MAX_READINGS,
             max_time=1800.0, plan_max_time=PLAN_MAX_TIME, say=None, on_know=None, grid: bool = False):
    """Our determinise-and-replan loop with the K1 domain (the percept rules).
    grid: the places are the fixed grid of grid_places (arm oursg) instead of the
    places made from the readings (places_now, arm ours); nothing else changes."""
    arm = 'k1'
    say = say or (lambda *_: None)
    env = pc.Blind(env)
    know = pc.Knowledge(n, half, rule='one-step')
    domain_text, domain_sha = sb_domain.domain_text(arm)
    rng = random.Random(f'classic:ours{"g" if grid else ""}:{n}:{seed}')
    st = {'actions': 0, 'moves': 0, 'senses': 0, 'trace': [], 'plans': []}
    t0 = time.time()
    read = _reader(env, know, st, say, on_know)

    def done(outcome, reason):
        st.update(wall_s=time.time() - t0, planner_calls=len(st['plans']),
                  planning_s=sum(p['time_s'] for p in st['plans']), domain_sha=domain_sha,
                  readings=know.readings, gold_seen=know.gold, places_kind='grid' if grid else 'boxels')
        return dict(st, outcome=outcome, reason=reason)

    def plan_once(cap, gold_only):
        if grid:
            places, moves, of = grid_places(know, n, half)
        else:
            places, moves = pc.places_now(know, env.pose(), cap=cap)
            of = {r['name']: r['name'] for r in know.readings}
        names = list(places)
        targets = [x for x in names if places[x]['kind'] != 'visited']
        if not targets:
            return places, None, 0, False
        gold_only = gold_only and ('gold' in places or (grid and know.gold is not None))
        near = [(c, b) for c in names if places[c]['kind'] == 'visited' for b in names
                if b != c and pc.bdist(places[c]['xy'], places[b]['xy']) <= know.keep + 1e-9]
        writer = sb_problem.InitWriter(names, moves, arm, near_pairs=near if arm == 'k1' else None)
        types = {x: ('free_space' if places[x]['kind'] == 'visited' else 'shadow') for x in names}
        known_empty = [x for x in names if places[x]['kind'] == 'visited']
        if gold_only and grid:                      # the gold was seen: it can be grabbed only where it is touched
            known_empty = [x for x in names if pc.bdist(places[x]['xy'], know.gold) >= pc.SIDE - 1e-9]
        elif gold_only:                             # the gold was seen: it is nowhere else
            known_empty = [x for x in names if x != 'gold']
        by = {r['name']: r for r in know.readings}
        init = writer.init(types, known_empty, _here(places, env.pose()),
                           no_breeze=sorted({of[x] for x in by if by[x]['breeze'] is False}),
                           no_stench=sorted({of[x] for x in by if not by[x]['stench']}))
        rng.shuffle(init)
        plan, dt, _summary = sb_driver.solve_plan(domain_text, init, max_time=plan_max_time)
        st['plans'].append({'n': len(st['plans']) + 1, 'time_s': dt, 'places': len(names),
                            'frontier': len(targets), 'moves_offered': len(moves), 'cap': cap,
                            'gold_only': gold_only,
                            'actions': None if plan is None else [' '.join(map(str, a)) for a in plan]})
        return places, plan, len(targets), gold_only

    r = read()
    if r is None:
        return done('error', 'no first reading')
    if r['gold_in_reach']:
        return done('success', 'the gold is held') if env.grab().get('held') else done('error', 'grab failed')
    while True:
        if st['senses'] >= max_readings:
            return done('step_limit', f'{max_readings} readings')
        if time.time() - t0 > max_time:
            return done('time_limit', f'reached the episode time limit ({max_time:.0f} s)')
        places, plan, offered = None, None, 0
        for cap in (CAP, None):
            for gold_only in (True, False):         # second try: without "the gold is nowhere else"
                places, plan, offered, used = plan_once(cap, gold_only)
                if plan is not None or offered == 0 or not used:
                    break
            if plan is not None or offered < CAP or grid:
                break                               # the cap cut nothing off (on the grid there is none): asking for all changes nothing
        if plan is None:
            if offered and st['plans'] and st['plans'][-1]['time_s'] >= plan_max_time - 1.0:
                return done('time_limit', f'the planner call reached its limit ({plan_max_time:.0f} s)')
            return done('stuck', 'no place left to sense: nothing more is known safe' if offered == 0
                        else 'the planner found no plan')
        say(f"plan {len(st['plans'])} over {len(places)} places: " + ', '.join(
            f'{x[0]} {x[1]}' for x in sb_driver._console_actions(plan)))
        for a in plan:
            st['actions'] += 1
            if a[0] == 'move':
                dest = a[3]
                x, y = places[dest]['xy']
                st['trace'].append(f'move ({x:.3f}, {y:.3f})')
                st['moves'] += 1
                r = env.move_to(x, y)
                if r.get('dead'):
                    return done('death', str(r['dead']))
                if not r['ok']:
                    return done('error', f"move to {dest} failed: {r['why']}")
            elif a[0] == 'sense':
                st['trace'].append(f'sense {a[2]}')
                r = read()
                if r is None:
                    return done('error', 'perceive failed')
                if not r['gold_in_reach']:
                    break                           # the optimistic outcome is refuted: replan
            elif a[0] == 'pick':
                st['trace'].append('grab')
                r = env.grab()
                if r.get('held'):
                    return done('success', 'the gold is held')
                return done('error', f"grab failed: {r.get('why')}")
            else:
                return done('error', f'an action the loop does not know: {a!r}')


# ===================================================================== LW1
LW1_EXT = '/root/lw1-work/lw1-ext/src/lw1'
FF_DIR = '/root/lw1-work/ff/FF-v2.3'
# LW1 alone only: the same FF source built with MAX_PREDICATES 100000 instead of 10000 (checks/ff_big_build.sh);
# its ground problem at 10x10 passes FF's table limit (measured: "too many predicates!" at the first call)
FF_BIG_DIR = '/root/lw1-work/ff/FF-v2.3-big'
RUNS = '/root/lw1-work/runs/classic'
OPTIONS = 'lw1:strict,lw1:external-observations'
# LW1's own inference options: up = unit resolution (its default); ac3 = arc consistency over the
# variables (lw1:inference:ac3, as their d3 Wumpus runs), the groups made by LW1 itself (the
# problem has no var-group lines; the hazard variables' values are static atoms)
INFERENCE = {'up': OPTIONS,
             'ac3': OPTIONS + ',lw1:inference:ac3,lw1:inference:ac3:create-ad-hoc-groups'}
# the LW1 model -> the rule that says which places are offered.  count (several wumpuses): no rule, as the
# 2D thread's arm offers every frontier cell: every rim point is offered, the nearest first, and LW1 decides
# from its belief which of them it may drive to
MODELS = {'position': 'exact', 'count': 'none'}


def lw1_places(know: pc.Knowledge, here, cap=CAP):
    """The places LW1 may name at this moment: the shared maker's, with the
    frontier points offered by the rule of LW1's model and every drive of at
    most keep + HOP offered unchecked: LW1 itself decides, from its belief,
    which drives it may make."""
    return pc.places_now(know, here, cap=cap, drive_checked=False)


def _zones(know: pc.Knowledge, bit: str, places, moves):
    """The hazard's possible places as LW1's values.  The hazard's centre lies
    somewhere on the board outside every quiet reading's reach box and outside
    the robot's own boxes where it stood (that much every arm reads off a quiet
    reading).  That ground is cut along every box that matters and grouped: two
    points are one value when no offered reading tells them apart and no
    offered drive is blocked by one and not the other.  Returns (number of
    values, per stench/breeze reading its values, per place its values in
    reach, per drive the values that block it).

    Only the pieces still possible are carried, and no table of all features
    is kept: one pass groups the pieces, a second reads each feature's values."""
    import numpy as np
    lo, hi = know.lo, know.n - know.lo
    cx_, cy_ = {lo, hi}, {lo, hi}
    pts = [(r['x'], r['y']) for r in know.readings] + [p['xy'] for p in places.values()]
    for x, y in pts:
        for rad in (know.reach, know.contact):
            cx_ |= {min(max(x - rad, lo), hi), min(max(x + rad, lo), hi)}
            cy_ |= {min(max(y - rad, lo), hi), min(max(y + rad, lo), hi)}
    if know.walls:                                # the walls are told: no hazard stands in one (as Knowledge.feasible)
        wx, wy = pc.wall_cuts(know.hazard / 2, know.walls)
        cx_ |= {min(max(v, lo), hi) for v in wx}
        cy_ |= {min(max(v, lo), hi) for v in wy}
    # the pieces between the cuts and the cuts themselves as lines of width 0 (pc.samples): the true hazard
    # can sit on a line where closed bounds meet, with both pieces beside it ruled out (review of 3 Dec)
    lox, hix, lnx = pc.samples(cx_)
    loy, hiy, lny = pc.samples(cy_)
    cx, cy = (lox + hix) / 2, (loy + hiy) / 2
    grow = know.contact - 1e-9
    alive = np.ones((len(cx), len(cy)), dtype=bool)
    if know.walls:
        alive &= ~pc.wall_mask_at(cx, cy, know.hazard / 2, know.walls)
    line = lnx[:, None] | lny[None, :]

    def box(x, y, rad):
        return (slice(np.searchsorted(cx, x - rad, 'left'), np.searchsorted(cx, x + rad, 'right')),
                slice(np.searchsorted(cy, y - rad, 'left'), np.searchsorted(cy, y + rad, 'right')))
    for r in know.readings:                       # each reading rules out one box: only that box's samples are touched
        if r[bit] is False:                       # quiet: its reach box, edges included; a line within EPS of
            alive[box(r['x'], r['y'], know.reach)] = False   # the edge too (two equal cuts can differ by a rounding)
            b = box(r['x'], r['y'], know.reach + pc.EPS)
            alive[b] &= ~line[b]
        else:                                     # where it stood (None: nothing sensed of it)
            alive[box(r['x'], r['y'], grow)] = False
    # Every alive piece between the cuts is kept.  A line (or a point where two lines cross) is kept only
    # where no alive piece beside it, holding it in its closure, is in reach of exactly the same stench
    # (breeze) readings and offered places: such a piece stands in for it (it blocks at least the line's
    # drives).  So a line counts where closed bounds meet on it: two stench boxes edge to edge, or a box
    # the robot stood in edge to edge with another bound (reviews of 3 Dec).
    gi, gj = np.nonzero(alive)
    at = np.full(alive.shape, -1, dtype=np.int32)
    at[gi, gj] = np.arange(len(gi), dtype=np.int32)
    L = np.nonzero(lnx[gi] | lny[gj])[0]
    li, lj = gi[L], gj[L]
    xl, yl, pt = lnx[li] & ~lny[lj], ~lnx[li] & lny[lj], lnx[li] & lny[lj]
    nbs = []
    for di, dj in ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)):
        holds = pt | (xl if dj == 0 else False) | (yl if di == 0 else False)    # the pieces whose closure holds it
        ni, nj = li + di, lj + dj
        ok = holds & (ni >= 0) & (ni < alive.shape[0]) & (nj >= 0) & (nj < alive.shape[1])
        nb = np.full(len(L), -1, dtype=np.int64)
        nb[ok] = at[ni[ok], nj[ok]]
        nbs.append(nb)
    # the marks each sample is in reach of, for the lines and their neighbours only, from per-axis tables
    marks = [(r['x'], r['y']) for r in know.readings if r[bit]] + [p['xy'] for p in places.values() if p['kind'] != 'visited']
    need = np.unique(np.concatenate([L] + [nb[nb >= 0] for nb in nbs]))
    if marks and len(need):
        M = np.array(marks, dtype=float)
        tx = np.abs(cx[:, None] - M[None, :, 0]) <= know.reach + pc.EPS
        ty = np.abs(cy[:, None] - M[None, :, 1]) <= know.reach + pc.EPS
        rows = np.ascontiguousarray(np.packbits(tx[gi[need]] & ty[gj[need]], axis=1))
    else:
        rows = np.zeros((len(need), 1), dtype=np.uint8)
    key = rows.view(np.dtype((np.void, rows.shape[1]))).ravel()
    pos = np.full(len(gi), -1, dtype=np.int64)
    pos[need] = np.arange(len(need))
    same = np.zeros(len(L), dtype=bool)
    for nb in nbs:
        has = nb >= 0
        same[has] |= key[pos[nb[has]]] == key[pos[L[has]]]
    keep = np.ones(len(gi), dtype=bool)
    keep[L] = ~same
    ia, ib = gi[keep], gj[keep]
    ax, ay = cx[ia], cy[ib]                       # the centres of the pieces still possible

    def within(p):
        return np.maximum(np.abs(ax - p[0]), np.abs(ay - p[1])) <= know.reach + pc.EPS

    def slab(p0, d, lows, highs):
        """Per cut interval the stretch of the drive (t in 0..1) inside the interval grown by SIDE."""
        a, b = lows - grow, highs + grow
        if abs(d) < 1e-12:
            inside = (p0 > a) & (p0 < b)
            return np.where(inside, -np.inf, np.inf), np.where(inside, np.inf, -np.inf)
        u, v = (a - p0) / d, (b - p0) / d
        return np.minimum(u, v), np.maximum(u, v)

    def blocked(a, b):
        # exact: a piece blocks when the drive passes the piece grown by SIDE (some robot box on
        # the drive would overlap a hazard box centred in the piece)
        pa, pb = places[a]['xy'], places[b]['xy']
        tx0, tx1 = slab(pa[0], pb[0] - pa[0], lox, hix)
        ty0, ty1 = slab(pa[1], pb[1] - pa[1], loy, hiy)
        return np.maximum(np.maximum(tx0[ia], ty0[ib]), 0.0) < np.minimum(np.minimum(tx1[ia], ty1[ib]), 1.0)

    feats = [('positive', r['name'], (r['x'], r['y'])) for r in know.readings if r[bit]]
    feats += [('reach', name, p['xy']) for name, p in places.items() if p['kind'] != 'visited']
    seen = set()
    for a, b in moves:
        if (b, a) not in seen:
            seen.add((a, b))
            feats.append(('block', (a, b), None))

    def feature(f):
        return blocked(*f[1]) if f[0] == 'block' else within(f[2])

    out = {'positive': {}, 'reach': {}, 'block': {}}
    if len(ia) == 0:
        for kind, key, _ in feats:
            out[kind][key] = []
            if kind == 'block':
                out[kind][(key[1], key[0])] = []
        return 0, out['positive'], out['reach'], out['block']
    inv = np.zeros(len(ia), dtype=np.int64)
    for f in feats:                               # pass 1: group the pieces by all features
        m = feature(f)
        if m.any() and not m.all():
            _, inv = np.unique(inv * 2 + m, return_inverse=True)
            inv = np.asarray(inv).reshape(-1)
    for f in feats:                               # pass 2: each feature's values
        vals = sorted(set(inv[feature(f)].tolist()))
        out[f[0]][f[1]] = vals
        if f[0] == 'block':
            out['block'][(f[1][1], f[1][0])] = vals
    return int(inv.max()) + 1, out['positive'], out['reach'], out['block']

def _any_of(pred, zs, zl):
    lits = [f'({pred} {zl[z]})' for z in zs]
    return lits[0] if len(lits) == 1 else '(or ' + ' '.join(lits) + ')'


def _none_of(pred, zs, zl):
    lits = [f'(not ({pred} {zl[z]}))' for z in zs]
    return lits[0] if len(lits) == 1 else '(and ' + ' '.join(lits) + ')'


def _reading_models(obs, place, pred, zs, zl):
    """The two models LW1 gets for a reading at `place`: stench (breeze) = the hazard is in one of the values
    in reach (zs, indices into the variable's values zl); no stench = it is in one of the other values.
    Under the one-value variable that says the same as "it is in none of the values in reach".  LW1's own
    Wumpus files have this form only for the multi-valued gold variable of d3.pddl ("no glitter here" = "the
    gold is at another place"; d3v2.pddl is the same file with the other form); their wumpus and pit are
    yes/no per cell with no count.  The form matters for both of LW1's inferences (REVIEW_LW1_MODELS.md, 4 Dec):
    * unit resolution reads a stench as "the no-stench model is false".  Only this form turns that into facts
      it can use ("the wumpus is in none of the values out of reach"); the form "in none of the values in
      reach" leaves only rules of the kind "known not in b => known in a", and LW1 then found no plan below
      the stench of the sketch map (smoke of 4 Dec).
    * AC3 filters the same under either form, but it makes its group for a variable only when all its values
      are atoms the problem names (base.cc, static atoms); with a value named nowhere it ended "there is no
      group to filter observation" at the first stench (probe of 4 Dec).
    Cost: the no-stench model lists every value out of reach, so the text grows with places x values.
    Every value in reach: the `(not ..)` form is kept (no stench cannot happen then).  No value in reach: no
    model, the reading tells LW1 nothing."""
    if not zs:
        return []
    inside = set(zs)
    rest = [z for z in range(len(zl)) if z not in inside]
    return [f'            (model-for ({obs}-var {place}) ({obs} {place}) {_any_of(pred, zs, zl)})',
            f'            (model-for ({obs}-var {place}) (not ({obs} {place})) '
            f'{_any_of(pred, rest, zl) if rest else _none_of(pred, zs, zl)})']


def _count_models(obs, place, pred, zs, zl):
    """The two models of a reading under the model count (several hazards of a kind; the 2D thread's form,
    lw1_boxels2d.py there): stench (breeze) = a hazard in one of the values in reach, no stench = in none of
    them.  The "one of the other values" form of _reading_models holds for one hazard only: with two, one in
    reach and one out of reach would make both of its models true.  No value in reach: no model."""
    if not zs:
        return []
    return [f'            (model-for ({obs}-var {place}) ({obs} {place}) {_any_of(pred, zs, zl)})',
            f'            (model-for ({obs}-var {place}) (not ({obs} {place})) {_none_of(pred, zs, zl)})']


def lw1_problem(know: pc.Knowledge, places, moves, here, model: str = 'position', told=None):
    """(domain text, problem text, hidden text, the action table, counts) of one
    replan.  Everything is ground.  The stench and breeze readings so far are
    given to LW1 again as observations (the recall actions); LW1 itself
    concludes where the wumpus and the pit can be, and so which drives are safe.
    model position: one variable per hazard whose values are the pieces of
    ground (LW1 is told exactly one wumpus and one pit).
    model count (several wumpuses; the 2D thread's text, wumpus/lw1_boxels2d.py
    there, copied on Hani's word of 4 Dec): the same pieces of ground as yes/no
    values, for the wumpuses and for the pits; LW1 is told "at most `told`
    wumpuses" by the 2D thread's counter over all wumpus values (lw1_count),
    given as the sensing models of an action `count` that runs once after the
    recalls and is answered "every clause holds".  The pits are not counted."""
    if model not in MODELS:
        raise ValueError(f'the LW1 model is one of {sorted(MODELS)}, not {model!r}')
    count = model == 'count'
    if count and (told is None or told < 1):
        raise ValueError('the model count needs the number of wumpuses LW1 is told')
    zw = _zones(know, 'stench', places, moves)
    zp = _zones(know, 'breeze', places, moves)
    names = list(places)
    W = [f'w{i}' for i in range(zw[0])]
    P = [f'q{i}' for i in range(zp[0])]
    sense = _count_models if count else _reading_models
    catoms, clauses = [], []
    if count and len(W) > told:                  # the number: at most `told` of the wumpus values hold one
        catoms, clauses = lw1_count.counter([f'(wumpus-in {z})' for z in W], told)
    acts, table = [], {}
    gold_known = 'gold' in places                # gold mode box: the gold was seen, its place is known
    gold_vars = set() if gold_known else {x for x in names if places[x]['kind'] == 'frontier'}
    recalls = [r for r in know.readings if r['stench'] or r['breeze']]
    steps = len(recalls) + (1 if clauses else 0)
    for k, r in enumerate(recalls):
        body = []
        if r['stench']:
            body += sense('stench', r['name'], 'wumpus-in', zw[1][r['name']], W)
        if r['breeze']:
            body += sense('breeze', r['name'], 'pit-in', zp[1][r['name']], P)
        nxt = '(ready)' if k == steps - 1 else f'(todo{k + 1})'
        acts.append(f'    (:action rc{k}\n        :parameters ()\n        :precondition (todo{k})\n'
                    f'        :effect (and (not (todo{k})) {nxt})\n'
                    + ('        :sensing\n' + '\n'.join(body) + '\n' if body else '') + '    )')
        table[f'rc{k}'] = ('recall', r['name'])
    if clauses:                                  # after the recalls, as the 2D thread's count action
        acts.append(f'    (:action count\n        :parameters ()\n        :precondition (todo{len(recalls)})\n'
                    f'        :effect (and (not (todo{len(recalls)})) (ready))\n        :sensing\n'
                    + '\n'.join('            ' + x for x in lw1_count.sensing_lines(clauses)) + '\n    )')
        table['count'] = ('count', len(clauses))
    for k, (a, b) in enumerate(moves):
        pre = ['(ready)', f'(at {a})']
        pre += [f'(not (wumpus-in {W[z]}))' for z in zw[3][(a, b)]]
        pre += [f'(not (pit-in {P[z]}))' for z in zp[3][(a, b)]]
        body = []
        if places[b]['kind'] == 'frontier':
            body += sense('stench', b, 'wumpus-in', zw[2][b], W)
            if pc.BREEZE:                       # no breeze: LW1 is not told the pit can be sensed
                body += sense('breeze', b, 'pit-in', zp[2][b], P)
            if b in gold_vars:
                body += [f'            (model-for (glitter-var {b}) (glitter {b}) (gold-at {b}))',
                         f'            (model-for (glitter-var {b}) (not (glitter {b})) (not (gold-at {b})))']
        acts.append(f'    (:action mv{k}\n        :parameters ()\n        :precondition (and {" ".join(pre)})\n'
                    f'        :effect (and (not (at {a})) (at {b}))\n'
                    + ('        :sensing\n' + '\n'.join(body) + '\n' if body else '') + '    )')
        table[f'mv{k}'] = ('move', a, b)
    # The grab deletes nothing (as their d3 file): a deleted (gold-at x) is not static, and LW1's AC3
    # then finds no group for the glitter observation; the goal is the same.  A gold variable only
    # where the gold can still be (the frontier places; in gold mode box the seen gold's place alone,
    # known, so no variable): a variable over a place known empty has its one atom removed as static
    # false by LW1's grounding, and AC3 then stops at once (probe of 3 Dec: "GET FAILED: gold-at_v0").
    for x in names:
        if x in gold_vars or (gold_known and x == 'gold'):
            acts.append(f'    (:action grab-{x}\n        :parameters ()\n'
                        f'        :precondition (and (ready) (at {x})' + (f' (gold-at {x})' if x in gold_vars else '')
                        + ')\n        :effect (got-the-treasure)\n    )')
            table[f'grab-{x}'] = ('grab', x)
    variables = ['    (:variable agent-pos ' + ' '.join(f'(at {x})' for x in names) + ')']
    if W:
        variables.append('    (:variable (wumpus-var ?z - wz) (wumpus-in ?z))' if count else
                         '    (:variable wumpus-pos ' + ' '.join(f'(wumpus-in {z})' for z in W) + ')')
    if clauses:
        variables += ['    ' + x for x in lw1_count.variable_lines(catoms)]
        variables.append('    (:obs-variable (ok-var ?c - cl) (ok ?c))')
    if P:
        variables.append('    (:variable (pit-var ?z - pz) (pit-in ?z))' if count else
                         '    (:variable pit-pos ' + ' '.join(f'(pit-in {z})' for z in P) + ')')
    variables += [f'    (:variable gold-{x} (gold-at {x}))' for x in names if x in gold_vars]
    variables += ['    (:obs-variable (stench-var ?p - pos) (stench ?p))',
                  '    (:obs-variable (breeze-var ?p - pos) (breeze ?p))',
                  '    (:obs-variable (glitter-var ?p - pos) (glitter ?p))']
    todo = [f'(todo{k})' for k in range(steps)]
    domain = '\n'.join(
        ['(define (domain classic-wumpus-plane)', '    (:requirements :strips :typing)',
         '    (:types pos wz pz' + (' cl' if clauses else '') + ')', '    (:constants',
         '        ' + ' '.join(names) + ' - pos']
        + (['        ' + ' '.join(W) + ' - wz'] if W else [])
        + (['        ' + ' '.join(P) + ' - pz'] if P else [])
        + (['        ' + ' '.join(f'c{i}' for i in range(1, len(clauses) + 1)) + ' - cl'] if clauses else [])
        + ['    )', '    (:predicates', '        (at ?p - pos)', '        (wumpus-in ?z - wz)',
           '        (pit-in ?z - pz)', '        (gold-at ?p - pos)', '        (got-the-treasure)',
           '        (stench ?p - pos)', '        (breeze ?p - pos)', '        (glitter ?p - pos)',
           '        (ready)']
        + (['        (ok ?c - cl)'] + [f'        {x}' for x in catoms] if clauses else [])
        + [f'        {t}' for t in todo] + ['    )', '']
        + variables + [''] + acts + [')', ''])
    init = [f'(at {here})', '(todo0)' if steps else '(ready)']
    problem =('(define (problem classic)\n    (:domain classic-wumpus-plane)\n    (:init\n        '
               + '\n        '.join(init) + '\n    )\n    (:goal (got-the-treasure))\n)\n')
    # The hidden file is a placeholder, not the truth: with lw1:external-observations LW1 takes every
    # observation from the executor and never reads it (lw1_solver.cc); it names each variable's first value.
    hidden = ('(define (problem x)\n    (:hidden ' + (f'(wumpus-in {W[0]}) ' if W else '')
              + (f'(pit-in {P[0]})' if P and not count else '') + ')\n)\n')
    meta = {'places': len(names), 'moves': len(moves), 'wumpus_values': len(W), 'pit_values': len(P),
            'recalls': len(recalls), 'model': model}
    if count:
        meta.update(told=told, count_clauses=len(clauses))
    return domain, problem, hidden, table, meta

# LW1 calls "<planner path>/ff" and keeps only FF's exit code and plan; when FF exits non-zero LW1 says
# "error during action/plan computation", for a proof that no plan exists ("goal can be simplified to
# FALSE", exit 1) as for a real failure (a table limit, a parse error).  This wrapper calls the same FF
# with the same arguments, passes its output and exit code on unchanged, and keeps the tail of the last
# call's output in $FFLOG, so the arm can tell the two apart.
FF_WRAP = """#!/bin/bash
out=$(mktemp "$FFLOG.XXXXXX")
"@FF@" "$@" > "$out" 2>&1
rc=$?
cat "$out"
{ echo "ff exit $rc"; tail -n 6 "$out"; } > "$FFLOG"
rm -f "$out"
exit $rc
"""
FF_NO_PLAN = 'goal can be simplified to FALSE'


def _lw1_once(texts, on_exec, max_time, run_dir, ff_dir=None, options=None):
    """One LW1 process over one problem; on_exec(action name) -> the answer
    lines.  The pipe loop is wumpus/lw1_driver.py's.  Returns (exit code, stdout
    lines, seconds spent inside on_exec, wall seconds, the tail of FF's last output)."""
    import os
    import select
    import shutil
    import subprocess
    os.makedirs(os.path.join(run_dir, 'tmp'))
    paths = {k: os.path.join(run_dir, f'{k}.pddl') for k in ('d', 'p', 'h')}
    for k, text in zip(('d', 'p', 'h'), texts):
        with open(paths[k], 'w') as f:
            f.write(text)
    wrap_dir, ff_log = os.path.join(run_dir, 'ffw'), os.path.join(run_dir, 'ff_last.txt')
    os.makedirs(wrap_dir)
    with open(os.path.join(wrap_dir, 'ff'), 'w') as f:
        f.write(FF_WRAP.replace('@FF@', os.path.join(ff_dir or FF_DIR, 'ff')))
    os.chmod(os.path.join(wrap_dir, 'ff'), 0o755)
    exec_fifo, obs_fifo = os.path.join(run_dir, 'exec.fifo'), os.path.join(run_dir, 'obs.fifo')
    os.mkfifo(exec_fifo)
    os.mkfifo(obs_fifo)
    exec_fd = os.open(exec_fifo, os.O_RDWR | os.O_NONBLOCK)
    obs_fd = os.open(obs_fifo, os.O_RDWR)
    cmd = [LW1_EXT, '--max-time', str(int(max_time)), '--planner-path', wrap_dir, '--tmpfile-path',
           os.path.join(run_dir, 'tmp'), f'--options={options or OPTIONS}', paths['d'], paths['p'], paths['h']]
    # its own process group, so that ending LW1 also ends the FF call it is waiting for
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                            cwd=run_dir, env=dict(os.environ, LW1_EXEC_FIFO=exec_fifo, LW1_OBS_FIFO=obs_fifo,
                                                  FFLOG=ff_log),
                            start_new_session=True)

    def end_group():
        import signal
        try:
            os.killpg(proc.pid, signal.SIGKILL)       # our own child and its children only
        except ProcessLookupError:
            pass
    out_fd = proc.stdout.fileno()
    os.set_blocking(out_fd, False)
    bufs, out_lines, out_open, t0, mine = {exec_fd: b'', out_fd: b''}, [], True, time.time(), 0.0
    try:
        while True:
            ready, _, _ = select.select([exec_fd] + ([out_fd] if out_open else []), [], [], 0.5)
            for fd in sorted(ready, key=lambda x: x != out_fd):
                try:
                    data = os.read(fd, 1 << 16)
                except BlockingIOError:
                    continue
                if not data:
                    if fd == out_fd:
                        out_open = False
                    continue
                bufs[fd] += data
                *lines, bufs[fd] = bufs[fd].split(b'\n')
                for raw in lines:
                    line = raw.decode('utf-8', 'replace')
                    if fd == out_fd:
                        out_lines.append(line)
                    elif line.startswith('EXEC '):
                        t1 = time.time()
                        answer = on_exec(line[5:].strip())
                        mine += time.time() - t1
                        os.write(obs_fd, ('\n'.join(answer) + '\n').encode())
            if proc.poll() is not None and not out_open:
                break
            if time.time() - t0 > max_time + 5:
                end_group()                      # LW1 checks its own limit only between FF calls
    finally:
        end_group()
        proc.wait()
        os.close(exec_fd)
        os.close(obs_fd)
        try:
            with open(ff_log) as f:
                ff_tail = f.read()
        except OSError:
            ff_tail = ''
        shutil.rmtree(run_dir, ignore_errors=True)
    return proc.returncode, out_lines, mine, time.time() - t0, ff_tail


def run_lw1(env, n: int, half: float = pc.HALF, seed=0, max_readings=MAX_READINGS,
            max_time=1800.0, plan_max_time=PLAN_MAX_TIME, say=None, on_know=None, keep_texts=False,
            model: str = 'position', inference: str = 'up', told=None):
    """Boxels + LW1 on the continuous classic Wumpus: a fresh LW1 problem over
    the places of the moment at every replan (after every new reading).
    inference: LW1's own inference option (INFERENCE).  told: the number of
    wumpuses LW1 is told under the model count (lw1_problem)."""
    import os
    import re
    if inference not in INFERENCE:
        raise ValueError(f'the LW1 inference is one of {sorted(INFERENCE)}, not {inference!r}')
    say = say or (lambda *_: None)
    env = pc.Blind(env)
    know = pc.Knowledge(n, half, rule=MODELS[model])   # the readings; its rule only chooses the offered places
    st = {'actions': 0, 'moves': 0, 'senses': 0, 'trace': [], 'plans': []}
    t0 = time.time()
    read = _reader(env, know, st, say, on_know)

    def done(outcome, reason):
        st.update(wall_s=time.time() - t0, planner_calls=len(st['plans']),
                  ff_calls=sum(p['ff_calls'] for p in st['plans']),
                  planning_s=sum(p['time_s'] for p in st['plans']), domain_sha=None,
                  readings=know.readings, gold_seen=know.gold, lw1_runs=len(st['plans']), lw1_model=model,
                  lw1_inference=inference)
        return dict(st, outcome=outcome, reason=reason)

    r = read()
    if r is None:
        return done('error', 'no first reading')
    if r['gold_in_reach']:
        return done('success', 'the gold is held') if env.grab().get('held') else done('error', 'grab failed')
    run_no, cap = 0, CAP
    while True:
        if st['senses'] >= max_readings:
            return done('step_limit', f'{max_readings} readings')
        if time.time() - t0 > max_time:
            return done('time_limit', f'reached the episode time limit ({max_time:.0f} s)')
        places, moves = lw1_places(know, env.pose(), cap=cap)
        offered = sum(1 for p in places.values() if p['kind'] != 'visited')
        if offered == 0:
            return done('stuck', 'no place left to sense: nothing more is safe by the model')
        here = _here(places, env.pose())
        domain, problem, hidden, table, meta = lw1_problem(know, places, moves, here, model, told)
        flag = {'new': False, 'end': None}
        by = {r['name']: r for r in know.readings}

        def on_exec(name):
            act = table.get(name.lower())
            if act is None:
                flag['end'] = ('error', f'LW1 sent an action the table does not know: {name!r}')
                return ['FAIL unknown action']
            if act[0] == 'recall':
                r = by[act[1]]
                return ([f"OBS stench {act[1]} {int(r['stench'])}"]
                        + ([f"OBS breeze {act[1]} {int(r['breeze'])}"] if r['breeze'] is not None else []) + ['END'])
            if act[0] == 'count':                       # the number is told: every clause of the counter holds
                return [f'OBS ok c{i} 1' for i in range(1, act[1] + 1)] + ['END']
            st['actions'] += 1
            if act[0] == 'move':
                x, y = places[act[2]]['xy']
                st['trace'].append(f'move ({x:.3f}, {y:.3f})')
                st['moves'] += 1
                r = env.move_to(x, y)
                if r.get('dead'):
                    flag['end'] = ('death', str(r['dead']))
                    return [f"DEAD {r['dead']}"]
                if not r['ok']:
                    flag['end'] = ('error', f"move to {act[2]} failed: {r['why']}")
                    return ['FAIL move failed']
                if places[act[2]]['kind'] == 'frontier':
                    st['trace'].append(f'sense {act[2]}')
                    r = read()
                    if r is None:
                        flag['end'] = ('error', 'perceive failed')
                        return ['FAIL perceive failed']
                    if r['gold_in_reach']:              # glitter: LW1 gets the reading and goes on to the grab
                        return [f"OBS stench {act[2]} {int(r['stench'])}"] + (
                                [f"OBS breeze {act[2]} {int(r['breeze'])}"] if r['breeze'] is not None else []) + [
                                f"OBS glitter {act[2]} 1", 'END']
                    flag['new'] = True
                    return ['FAIL a new reading: the problem is written again']
                return ['END']
            st['trace'].append('grab')
            r = env.grab()
            if not r.get('held'):
                flag['end'] = ('error', f"grab failed: {r.get('why')}")
                return ['FAIL grab failed']
            flag['end'] = ('success', 'the gold is held')
            return ['END']

        run_no += 1
        run_dir = os.path.join(RUNS, f'n{n:02d}_{os.getpid()}_{run_no}')
        code, out, mine, wall, ff_tail = _lw1_once((domain, problem, hidden), on_exec, plan_max_time, run_dir,
                                                   options=INFERENCE[inference])
        text = '\n'.join(re.sub(r'\x1b\[[0-9;]*m', '', x) for x in out)
        rec = dict(meta, n=run_no, exit=code, time_s=max(wall - mine, 0.0), wall_s=wall, cap=cap,
                   ff_calls=len(re.findall(r'^calling \S+ \(n=', text, flags=re.M)))
        if 'error during' in text:
            rec['ff_last'] = ff_tail[-300:]
        if keep_texts:
            rec.update(domain=domain, problem=problem)
        st['plans'].append(rec)
        say(f"LW1 run {run_no}: {meta['places']} places, {meta['moves']} drives, wumpus in one of "
            f"{meta['wumpus_values']} boxes, pit in one of {meta['pit_values']}, exit {code}")
        if flag['end'] is not None:
            return done(*flag['end'])
        if flag['new']:
            cap = CAP
            continue
        tail = ' | '.join(text.strip().splitlines()[-10:])   # LW1's last ten lines go into the reason
        if wall >= plan_max_time - 1.0:
            return done('time_limit', f'the LW1 run reached its limit ({plan_max_time:.0f} s)')
        # FF proved at instantiation that the translated problem has no plan: LW1 has no plan, as for
        # "no solution" (LW1 itself reports both as an error; the wrapper's tail tells them apart)
        ff_no_plan = 'error during' in text and FF_NO_PLAN in ff_tail
        if 'error during' in text and not ff_no_plan:   # FF itself failed (a table limit, a parse error)
            return done('error', 'the planner inside LW1 failed: ' + tail[-600:] + ' | FF: ' + ' '.join(ff_tail.split())[-200:])
        if ff_no_plan or 'no solution' in text or 'unable to solve' in text:
            if cap is not None and offered >= CAP:
                cap = None                              # before "stuck": once more with every place
                continue
            return done('stuck', 'LW1 found no plan: ' + ('FF: goal can be simplified to FALSE' if ff_no_plan
                                                          else tail[-600:]))
        return done('error', f'LW1 ended with exit {code}: ' + tail[-600:])

def alone_grid(n: int, half: float = pc.HALF):
    """LW1 alone (Hani, 30 Nov: "their file form, our places"): the fixed places,
    given before the run.  Points 0.5 + pitch * i per axis (the start is point
    0-0), up to n - SIDE/2.  The wumpus and the pit are told apart by the squares
    BETWEEN the points (and the two rims): square a of an axis is the stretch
    from point a-1 to point a.  With boxes of 1, a reach of 1.5 and the pitch 0.5
    (alone_pitch) both rules are exact on these squares: a robot at point i smells
    a box centred in squares i-2 .. i+3 and is killed by one in squares i-1 .. i+2.
    Returns (m points per axis, xy of a point, squares in smell reach of a
    point, squares that kill at a point)."""
    pitch = alone_pitch(half)
    r, s = int(round((half + pc.HAZARD / 2) / pitch)), int(round(pc.contact() / pitch))
    m = int(math.floor((n - pc.SIDE / 2 - 0.5) / pitch + 1e-9)) + 1

    def xy(i, j):
        return 0.5 + pitch * i, 0.5 + pitch * j

    def span(i, lo, hi):
        return [a for a in range(i + lo, i + hi + 1) if 0 <= a <= m]

    def smell(i, j):                        # a box centred in these squares reaches the sensing box
        return [(a, b) for a in span(i, 1 - r, r) for b in span(j, 1 - r, r)]

    def kill(i, j):                         # a box centred in these squares overlaps the robot
        return [(a, b) for a in span(i, 1 - s, s) for b in span(j, 1 - s, s)]
    return m, xy, smell, kill


def alone_pitch(half: float = pc.HALF) -> float:
    """The spacing of LW1 alone's points: the largest of SIDE, SIDE/2, SIDE/4 that divides both
    the smell reach (half + SIDE/2) and SIDE, so that both rules are exact on the squares
    between the points.  Boxes of 1, the stench 1 past the edge (reach 1.5): SIDE/2 = 0.5 (reach 3
    pitches, touch 2)."""
    reach, touch = half + pc.HAZARD / 2, pc.contact()
    for k in (1, 2, 4, 5, 10):
        p = pc.SIDE / k
        if all(abs(v / p - round(v / p)) < 1e-9 for v in (reach, touch)):
            return p
    raise ValueError(f'LW1 alone: no point spacing fits a sensing half side of {half:g}')


def alone_texts(n: int, half: float = pc.HALF):
    """(domain, problem, hidden, action table) of LW1 alone on its fixed points:
    LW1's own classic Wumpus (d2.pddl of p<NN>-1f) written ground for these
    places: start / move with the stench, breeze and glitter models, grab; a
    yes/no variable per square for the wumpus and for the pit, no count; told
    only that the start is safe.  (gold-at p) reads "the gold can be grabbed
    from p", which is exactly the glitter there."""
    m, xy, smell, kill = alone_grid(n, half)
    P = lambda i, j: f'g{i}-{j}'            # noqa: E731
    C = lambda a, b: f'c{a}-{b}'            # noqa: E731

    def sensing(i, j):
        p, cs = P(i, j), smell(i, j)
        out = []
        for obs, pred in (('stench', 'wumpus-in'),) + ((('breeze', 'pit-in'),) if pc.BREEZE else ()):
            out += [f'            (model-for ({obs}-var {p}) ({obs} {p}) (or '
                    + ' '.join(f'({pred} {C(*c)})' for c in cs) + '))',
                    f'            (model-for ({obs}-var {p}) (not ({obs} {p})) (and '
                    + ' '.join(f'(not ({pred} {C(*c)}))' for c in cs) + '))']
        return out + [f'            (model-for (glitter-var {p}) (glitter {p}) (gold-at {p}))',
                      f'            (model-for (glitter-var {p}) (not (glitter {p})) (not (gold-at {p})))']

    acts, table = [], {}
    acts.append('    (:action start\n        :parameters ()\n        :precondition (and (need-start) (alive) (at g0-0))\n'
                '        :effect (not (need-start))\n        :sensing\n' + '\n'.join(sensing(0, 0)) + '\n    )')
    table['start'] = ('start', (0, 0))
    k = 0
    for i in range(m):
        for j in range(m):
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                i2, j2 = i + di, j + dj
                if not (0 <= i2 < m and 0 <= j2 < m):
                    continue
                pre = [f'(at {P(i, j)})', '(alive)', '(not (need-start))']
                for c in kill(i2, j2):
                    pre += [f'(not (wumpus-in {C(*c)}))', f'(not (pit-in {C(*c)}))']
                acts.append(f'    (:action mv{k}\n        :parameters ()\n        :precondition (and {" ".join(pre)})\n'
                            f'        :effect (and (not (at {P(i, j)})) (at {P(i2, j2)}))\n        :sensing\n'
                            + '\n'.join(sensing(i2, j2)) + '\n    )')
                table[f'mv{k}'] = ('move', (i2, j2))
                k += 1
            acts.append(f'    (:action grab{i}-{j}\n        :parameters ()\n'
                        f'        :precondition (and (at {P(i, j)}) (alive) (gold-at {P(i, j)}) (not (need-start)))\n'
                        f'        :effect (and (got-the-treasure) (not (gold-at {P(i, j)})))\n    )')
            table[f'grab{i}-{j}'] = ('grab', (i, j))
    points = [P(i, j) for i in range(m) for j in range(m)]
    cells = [C(a, b) for a in range(m + 1) for b in range(m + 1)]
    domain = '\n'.join(
        ['(define (domain wumpus-plane-points)', '    (:requirements :strips :typing)', '    (:types pos cell)',
         '    (:constants', '        ' + ' '.join(points) + ' - pos', '        ' + ' '.join(cells) + ' - cell', '    )',
         '    (:predicates', '        (need-start)', '        (at ?p - pos)', '        (wumpus-in ?c - cell)',
         '        (pit-in ?c - cell)', '        (gold-at ?p - pos)', '        (got-the-treasure)',
         '        (stench ?p - pos)', '        (breeze ?p - pos)', '        (glitter ?p - pos)', '        (alive)', '    )', '',
         '    (:variable agent-pos ' + ' '.join(f'(at {p})' for p in points) + ')',
         '    (:variable (wumpus-in-cell ?c - cell) (wumpus-in ?c))',
         '    (:variable (pit-in-cell ?c - cell) (pit-in ?c))',
         '    (:obs-variable (stench-var ?p - pos) (stench ?p))',
         '    (:obs-variable (breeze-var ?p - pos) (breeze ?p))',
         '    (:obs-variable (glitter-var ?p - pos) (glitter ?p))', ''] + acts + [')', ''])
    init = ['(need-start)', '(at g0-0)', '(alive)']
    for c in kill(0, 0):
        init += [f'(not (wumpus-in {C(*c)}))', f'(not (pit-in {C(*c)}))']
    problem = ('(define (problem points)\n    (:domain wumpus-plane-points)\n    (:init\n        '
               + '\n        '.join(init) + '\n    )\n    (:goal (got-the-treasure))\n)\n')
    hidden = f'(define (problem x)\n    (:hidden (wumpus-in {C(m, m)}) (pit-in {C(m, 0)}) (gold-at {P(m - 1, m - 1)}))\n)\n'
    return domain, problem, hidden, table

def run_lw1_alone(env, n: int, half: float = pc.HALF, seed=0, max_readings=MAX_READINGS,
                  max_time=1800.0, say=None, on_know=None, bench: str = pc.BENCH, model: str = 'points'):
    """LW1 alone, no boxels, one LW1 process for the episode.

    model points (Hani's pick A): LW1's classic Wumpus in its own form on fixed points
    alone_pitch() apart with the right smell reach (alone_texts).  A deviation from the published files:
    the places and the reach are ours.

    model published (B, kept for the record, in no run unless asked): its own classic Wumpus files of p<NN>-1f (d2.pddl, p.pddl),
    unchanged, in one LW1 process.  No boxels.  Its places are the n x n unit cells; the robot
    drives to a cell's centre and answers with what it senses there.  LW1's model (a stench
    means a wumpus in one of the four next cells) is the grid's, not this world's: the sensing
    box also reaches the diagonal cells and the boxes sit off their cell centres.  The hidden
    file LW1 must be given is always state 1's (LW1 does not read it with external
    observations); the truth of the episode never enters."""
    import os
    import re
    say = say or (lambda *_: None)
    env = pc.Blind(env)
    know = pc.Knowledge(n, half, rule='none')           # the store of readings, for the record and the view
    st = {'actions': 0, 'moves': 0, 'senses': 0, 'trace': [], 'plans': []}
    t0 = time.time()
    read = _reader(env, know, st, say, on_know)
    d = os.path.join(bench, f'p{n:02d}-1f')
    texts, table, grid = [], None, None
    if model == 'points':
        dom, prob, hid, table = alone_texts(n, half)
        texts, grid = [dom, prob, hid], alone_grid(n, half)
    elif model != 'published':
        raise ValueError(f'model is points or published, not {model!r}')
    elif pc.CELL != 1:
        raise ValueError(f'model published needs cells of 1 (its unit cells); the world has cells of {pc.CELL:g}')
    for name in () if texts else ('d2.pddl', 'p.pddl', os.path.join('broken-hidden', sorted(x for x in os.listdir(os.path.join(d, 'broken-hidden')) if x.endswith('.pddl'))[0])):
        with open(os.path.join(d, name)) as f:
            texts.append(f.read())
    flag = {'end': None}

    def centre(cell):
        m = re.fullmatch(r'p(\d+)-(\d+)', cell)
        return int(m.group(1)) - 0.5, int(m.group(2)) - 0.5

    def obs(cell):
        r = read()
        if r is None:
            flag['end'] = ('error', 'perceive failed')
            return ['FAIL perceive failed']
        return [f"OBS stench {cell} {int(r['stench'])}"] + (
                [f"OBS breeze {cell} {int(r['breeze'])}"] if r['breeze'] is not None else []) + [
                f"OBS glitter {cell} {int(r['gold_in_reach'])}", 'END']

    def on_exec(name):
        parts = [x.lower() for x in re.findall(r'[^\s()_]+', name)]
        st['actions'] += 1
        if st['senses'] >= max_readings:
            flag['end'] = ('step_limit', f'{max_readings} readings')
            return ['FAIL reading limit']
        if table is not None:                        # model points
            act = table.get(name.strip().lower())
            if act is None:
                flag['end'] = ('error', f'LW1 sent an action the table does not know: {name!r}')
                return ['FAIL unknown action']
            cell = 'g%d-%d' % act[1]
            if act[0] == 'start':
                return obs(cell)
            if act[0] == 'move':
                x, y = grid[1](*act[1])
                st['trace'].append(f'move ({x:.3f}, {y:.3f})')
                st['moves'] += 1
                r = env.move_to(x, y)
                if r.get('dead'):
                    flag['end'] = ('death', str(r['dead']))
                    return [f"DEAD {r['dead']}"]
                if not r['ok']:
                    flag['end'] = ('error', f"move to {cell} failed: {r['why']}")
                    return ['FAIL move failed']
                return obs(cell)
            st['trace'].append('grab')
            r = env.grab()
            flag['end'] = ('success', 'the gold is held') if r.get('held') else ('error', f"grab failed: {r.get('why')}")
            return ['END'] if r.get('held') else ['FAIL grab failed']
        if parts[:1] == ['start'] and len(parts) == 2:
            return obs(parts[1])
        if parts[:1] == ['move'] and len(parts) == 3:
            x, y = centre(parts[2])
            st['trace'].append(f'move ({x:.3f}, {y:.3f})')
            st['moves'] += 1
            r = env.move_to(x, y)
            if r.get('dead'):
                flag['end'] = ('death', str(r['dead']))
                return [f"DEAD {r['dead']}"]
            if not r['ok']:
                flag['end'] = ('error', f"move to {parts[2]} failed: {r['why']}")
                return ['FAIL move failed']
            return obs(parts[2])
        if parts[:1] == ['grab'] and len(parts) == 2:
            st['trace'].append('grab')
            r = env.grab()
            flag['end'] = ('success', 'the gold is held') if r.get('held') else ('error', f"grab failed: {r.get('why')}")
            return ['END'] if r.get('held') else ['FAIL grab failed']
        flag['end'] = ('error', f'LW1 sent an action this driver does not know: {name!r}')
        return ['FAIL unknown action']

    run_dir = os.path.join(RUNS, f'alone_n{n:02d}_{os.getpid()}')
    code, out, mine, wall, ff_tail = _lw1_once(tuple(texts), on_exec, max_time, run_dir,
                                               ff_dir=os.environ.get('LW1A_FF', FF_BIG_DIR) if model == 'points' else None)
    text = '\n'.join(re.sub(r'\x1b\[[0-9;]*m', '', x) for x in out)
    st['plans'].append({'n': 1, 'exit': code, 'time_s': max(wall - mine, 0.0), 'wall_s': wall,
                        'ff_calls': len(re.findall(r'^calling \S+ \(n=', text, flags=re.M))})
    st.update(wall_s=time.time() - t0, planner_calls=1, ff_calls=st['plans'][0]['ff_calls'],
              planning_s=st['plans'][0]['time_s'], domain_sha=None, readings=know.readings,
              gold_seen=None, lw1_runs=1,
              lw1_model=f'points {alone_pitch(half):g} apart, LW1 form' if model == 'points' else 'published d2, unit cells')
    if flag['end'] is None:
        tail = ' | '.join(text.strip().splitlines()[-4:])
        ff_no_plan = 'error during' in text and FF_NO_PLAN in ff_tail      # LW1 has no plan (see FF_WRAP)
        kind = ('time_limit' if wall >= max_time - 1.0 else 'stuck' if ff_no_plan else
                'error' if 'error during' in text else
                'stuck' if 'no solution' in text or 'unable to solve' in text else 'error')
        flag['end'] = (kind, f'LW1 ended with exit {code}: ' + tail[-300:]
                       + (' | FF: ' + ' '.join(ff_tail.split())[-200:] if 'error during' in text else ''))
    return dict(st, outcome=flag['end'][0], reason=flag['end'][1])