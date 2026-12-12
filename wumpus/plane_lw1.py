"""Boxels + LW1 on the continuous diagonal Wumpus (PLANNERS_DESIGN.md, D4).

LW1 plans over the boxels of wumpus/plane_boxels.py.  The domain is LW1's own
diagonal domain (benchmarks/lw1/wumpus/p<NN>d/d.pddl) with two changes: the
constants are the boxels, and each pair's variable names the pair's two
candidate boxels.  The problem is their p.pddl's, written for the boxels: the
adj facts, need-start, the start, the gold's boxel, and (not (wumpus-at b))
for every boxel that is no candidate.  The sensing model keeps `adj`: on this
partition a boxel is adjacent to a candidate exactly when the candidate is in
its smell signature, and every other boxel is declared free.

LW1 runs once per episode as the patched binary (option
lw1:external-observations, tracks/wumpus/lw1/lw1_external.patch): each action
it executes comes here as an EXEC line, the robot runs it on the plane
(lw1_exec.execute over PlaneBoxelEnv) and the stench it sensed goes back.  The
hidden block LW1 gets is a decoy (the wumpus in the first cell of every pair,
whatever the state); the patch never reads it.

    run_lw1(env, part, max_steps=500)  ->  {'outcome', 'reason', 'steps', 'plans', 'lw1'}
"""
import os
import select
import shutil
import subprocess
import time

from wumpus import lw1_exec
from wumpus.plane_boxels import Partition

W = '/root/lw1-work'
LW1_EXT = f'{W}/lw1-ext/src/lw1'
FF_DIR = f'{W}/ff/FF-v2.3'
RUNS = f'{W}/runs/plane'
OPTIONS = 'lw1:strict,lw1:external-observations,solver:print:sensed-literals'

_DOMAIN = """(define (domain diagonal-wumpus-{n}x{n})
    (:requirements :strips :typing)
    (:types pos)
    (:constants
{constants} - pos
    )
    (:predicates
        (adj ?p ?q - pos)
        (need-start)
        (at ?p - pos)
        (wumpus-at ?p - pos)
        (gold-at ?p - pos)
        (got-the-treasure)
        (stench ?p - pos)
    )

    (:variable agent-pos (forall (?p - pos) (at ?p)))
{variables}
    (:obs-variable (stench-var ?p - pos) (stench ?p))          ; binary variable

    (:action start
        :parameters (?j - pos)
        :precondition (and (need-start) (at ?j))
        :effect (not (need-start))
        :sensing
            (model-for (stench-var ?j) (stench ?j) (exists (?p - pos) (and (adj ?j ?p) (wumpus-at ?p))))
            (model-for (stench-var ?j) (not (stench ?j)) (forall (?p - pos) (or (not (adj ?j ?p)) (not (wumpus-at ?p)))))
    )

    (:action move
        :parameters (?i ?j - pos)
        :precondition (and (adj ?i ?j) (at ?i) (not (wumpus-at ?j)) (not (need-start)))
        :effect (and (not (at ?i)) (at ?j))
        :sensing
            (model-for (stench-var ?j) (stench ?j) (exists (?p - pos) (and (adj ?j ?p) (wumpus-at ?p))))
            (model-for (stench-var ?j) (not (stench ?j)) (forall (?p - pos) (or (not (adj ?j ?p)) (not (wumpus-at ?p)))))
    )

    (:action grab
        :parameters (?i - pos)
        :precondition (and (at ?i) (gold-at ?i) (not (need-start)))
        :effect (and (got-the-treasure) (not (gold-at ?i)))
    )
)
"""


def domain_text(part) -> str:
    """part: a plane_boxels.Partition, or the places of plane_spots.Spots.  The
    places have a smell relation of their own (
ear: the candidate squares
    the smell box reaches from a place), so their domain is LW1's text with
    one more change: a static predicate 
ear in the two sensing models where
    theirs reads dj."""
    names = part.names()
    rows = ['        ' + ' '.join(names[k:k + 5]) for k in range(0, len(names), 5)]
    variables = '\n'.join(f'    (:variable wumpus-{k} (wumpus-at {a}) (wumpus-at {b}))'
                          for k, (a, b) in enumerate(part.pair_names, 1))
    text = _DOMAIN.format(n=part.n, constants='\n'.join(rows), variables=variables)
    if getattr(part, 'near', None) is not None:
        assert text.count('(adj ?j ?p)') == 8
        text = text.replace('(adj ?j ?p)', '(near ?j ?p)')
        text = text.replace('        (adj ?p ?q - pos)\n',
                            '        (adj ?p ?q - pos)\n        (near ?p ?q - pos)\n')
    return text


def problem_text(part) -> str:
    cand = set(part.candidates)
    lines = [f'(define (problem wumpus{part.n})', f'    (:domain diagonal-wumpus-{part.n}x{part.n})',
             '    (:init']
    done = set()
    for a, b in part.adjacent:
        if (b, a) in done:
            continue
        done.add((a, b))
        lines.append(f'        (adj {a} {b}) (adj {b} {a})')
    if getattr(part, 'near', None) is not None:
        lines.append('')
        lines += [f'        (near {a} {b})' for a, b in part.near]
    lines += ['', '        (need-start)', f'        (at {part.start})', f'        (gold-at {part.gold})', '']
    lines += [f'        (not (wumpus-at {x}))' for x in part.names() if x not in cand]
    lines += ['    )', '    (:goal (got-the-treasure))', ')']
    return '\n'.join(lines) + '\n'


def decoy_text(part, side: int = 0) -> str:
    """The hidden block LW1 is started with: the wumpus in the first (side 0) or
    the second (side 1) cell of every pair, whatever the state."""
    return ('(define (problem x)\n    (:hidden '
            + ' '.join(f'(wumpus-at {pair[side]})' for pair in part.pair_names) + ')\n)\n')


class _Blind:
    """What LW1's executor may touch of the env; everything else raises."""
    _ALLOWED = frozenset(('robot_cell', 'move', 'perceive', 'grab'))

    def __init__(self, env):
        object.__setattr__(self, '_e', env)

    def __getattr__(self, name):
        if name in _Blind._ALLOWED:
            return getattr(self._e, name)
        raise AttributeError(f'the LW1 executor has no access to {name!r}')

    def __setattr__(self, name, value):
        raise AttributeError('the LW1 executor may not change its env')


def run_lw1(env, part, max_steps=500, max_time=120, lw1=LW1_EXT, ff=FF_DIR,
            runs_dir=RUNS, options=OPTIONS, keep_run_dir=False, log=print, decoy_side=0):
    """The LW1 controller over a PlaneBoxelEnv.  The pipe loop is
    wumpus/lw1_driver.py's (run_lw1 there), without its grid-only parts."""
    from wumpus import lw1_driver as L            # parse_stdout, classify
    env = _Blind(env)
    steps, plans, out_lines, other = [], [], [], []
    state = {'call': 0, 'think_t': None, 'beliefs': 0, 'stop': None}
    run_dir = os.path.join(runs_dir, f'n{part.n:02d}_{time.strftime("%Y%m%d_%H%M%S")}_{os.getpid()}')
    os.makedirs(os.path.join(run_dir, 'tmp'))
    dom, prob, hid = (os.path.join(run_dir, f) for f in ('d.pddl', 'p.pddl', 'h.pddl'))
    texts = {'domain': domain_text(part), 'problem': problem_text(part), 'hidden': decoy_text(part, decoy_side)}
    for path, key in ((dom, 'domain'), (prob, 'problem'), (hid, 'hidden')):
        with open(path, 'w') as f:
            f.write(texts[key])

    def on_stdout(line):
        out_lines.append(line)
        m = L._CALL.match(L._ANSI.sub('', line).strip())
        if m:
            state['call'], state['think_t'] = int(m.group(2)), time.time()

    def on_pipe(line):
        tag, _, text = line.partition(' ')
        if tag == 'PLAN':
            acts = [a.strip() for a in text.split(';') if a.strip()]
            dt = time.time() - state['think_t'] if state['think_t'] is not None else 0.0
            state['think_t'] = None
            plans.append({'call': state['call'], 'actions': acts, 'time_s': dt, 'at_step': len(steps)})
            return None
        if tag == 'BELIEF':
            state['beliefs'] += 1
            return None
        if tag != 'EXEC':
            other.append(line)
            return None
        if len(steps) >= max_steps:
            state['stop'] = ('step_limit', f'{max_steps} actions')
            return ['FAIL step limit']
        try:
            action = lw1_exec.parse_action(text)
        except ValueError as ex:
            state['stop'] = ('error', str(ex))
            return [f'FAIL {ex}']
        r = lw1_exec.execute(env, action)
        steps.append({'k': len(steps), 'action': list(r['action']), 'status': r['status'],
                      'why': r['why'], 'cell': r['cell'], 'obs': r['obs'], 'dead': r['dead'],
                      'held': r['held']})
        return lw1_exec.protocol_lines(r)

    exec_fifo, obs_fifo = os.path.join(run_dir, 'exec.fifo'), os.path.join(run_dir, 'obs.fifo')
    os.mkfifo(exec_fifo)
    os.mkfifo(obs_fifo)
    exec_fd = os.open(exec_fifo, os.O_RDWR | os.O_NONBLOCK)
    obs_fd = os.open(obs_fifo, os.O_RDWR)
    cmd = [lw1, '--max-time', str(int(max_time)), '--planner-path', ff,
           '--tmpfile-path', os.path.join(run_dir, 'tmp'), f'--options={options}', dom, prob, hid]
    penv = dict(os.environ, LW1_EXEC_FIFO=exec_fifo, LW1_OBS_FIFO=obs_fifo)
    t0 = time.time()
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            stdin=subprocess.DEVNULL, cwd=run_dir, env=penv)
    out_fd = proc.stdout.fileno()
    os.set_blocking(out_fd, False)
    bufs = {exec_fd: b'', out_fd: b''}
    out_open, killed = True, None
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
                        on_stdout(line)
                        continue
                    answer = on_pipe(line)
                    if answer is not None:
                        os.write(obs_fd, ('\n'.join(answer) + '\n').encode())
            if proc.poll() is not None and not out_open:
                break
            if killed is None and time.time() - t0 > max_time + 60:
                killed = f'wall time over {max_time + 60} s'
                proc.kill()                   # our own child
        for line in filter(None, bufs[exec_fd].decode('utf-8', 'replace').split('\n')):
            on_pipe(line) if not line.startswith('EXEC') else other.append(line)
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()
        os.close(exec_fd)
        os.close(obs_fd)
        if not keep_run_dir:
            shutil.rmtree(run_dir, ignore_errors=True)
    wall = time.time() - t0
    parsed = L.parse_stdout(out_lines)
    outcome, reason = L.classify(steps, proc.returncode, parsed)
    if killed:
        outcome, reason = 'stuck', killed
    elif state['stop'] and state['stop'][0] == 'step_limit':
        outcome, reason = state['stop']
    tail = [L._ANSI.sub('', x) for x in out_lines[-12:]] if outcome != 'success' else []
    return {'outcome': outcome, 'reason': reason, 'steps': steps, 'plans': plans,
            'lw1': {'exit': proc.returncode, 'stats': parsed['stats'], 'unsolved': parsed['unsolved'],
                    'external': parsed['external'], 'calls': parsed['calls'],
                    'beliefs': state['beliefs'], 'other_lines': other, 'wall_s': wall,
                    'cmd': cmd, 'texts': texts, 'out_tail': tail,
                    'run_dir': run_dir if keep_run_dir else None}}
