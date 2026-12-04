"""scripted_tapes.py: the scripted tapes of pin 47 (PLAN 5.2 row 47,
REVIEW_PHASE0 B3): branches of the episode loop that no live episode is
sure to reach.

A scripted tape is made from a live tape of ``record_episode.py
--record-set`` (READABLE_TAPES) by rules over the live episode's normalised
ledger, never by hand-written stream objects: every action a scripted call
returns is one the live search returned (replay_stub.scripted_solution).
A scripted tape holds, in call order:

  live calls      copied as they are (solution, text, RNG, facts), so the
                  replay reaches the same world state as the live episode;
  scripted calls  a live call's plan cut to some of its actions (a plan
                  up to a pick, a pick alone, a plan without its final
                  move), or no plan at all (the episode's end: one row,
                  and one more for each try of the loop's dead-end
                  reboxelize, which plans again after a no plan).

Some scenarios also name executor stubs (tests/readable/executor_stubs.py,
test-level, allowed by pin 47) that force a physical failure no live
episode is sure to reach.  The rules choose their source by the live
ledger (the first plan with a look into a hiding region, the first look
at the goal object that found it and went on, in a plan that picks the
object after the look, the first plan with a place, the last plan that
ends with a move to q_home after a pick), so a fresh ``--record-set``,
whose searches differ from run to run, still gives each scenario its
branch; a set that has no source for a rule makes the pin error with the
rule's name, never pass.

    python tools/readable/scripted_tapes.py --tapes TAPES --scenario NAME --out DIR
    python tools/readable/scripted_tapes.py --list
"""
import argparse
import ast
import hashlib
import json
import pickle
import shutil
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]

# Candidate sources: episodes ``record_episode.py --record-set`` records by
# default (ARM_R_EPISODES, the seven runs made again on Hani's word of 4 Dec
# 2026), in the order a rule tries them.
BOXELS = ('rpP0_look', 'rpP1o3_look')
STACK = 'stackP0_look'
BRIDGE = ('rP140', 'rP141', 'rP204', 'rP293')
# A scenario that needs a reached pick, place or carry tries the tabletop's
# recordings first and then the bridge's: the first that holds one is its source.
ANY = BOXELS + BRIDGE
# Recordings made only to give pick_giveup its source (a look at the goal
# object that found it, in a plan that picks the object after it), tried after
# ANY and by that scenario alone, so no other scenario takes its source here.
PICK_GIVEUP_ONLY = ()
# The look's result a rule asks for (look_action.LookResult: the object is
# where the plan named and its pose is known, the plan goes on).
LOOK_OK = 'look_ok'


class NoSource(RuntimeError):
    """No live episode of the tape set gives this scenario its source."""


def dead_end_tries(tfp=None):
    """DEAD_END_REBOXELIZE_MAX of test_full_pipeline.py, read from its syntax
    tree (the module is not imported): after a no plan, the episode loop may
    cut the free space again and plan again that many times
    (dead_end_reboxelize: pick blockers on, a pick of the goal object
    blocked) before a no plan ends the episode."""
    path = Path(tfp) if tfp else REPO / 'test_full_pipeline.py'
    tree = ast.parse(path.read_text(encoding='utf-8'))
    vals = [ast.literal_eval(n.value) for n in tree.body if isinstance(n, ast.Assign)
            and [getattr(t, 'id', None) for t in n.targets] == ['DEAD_END_REBOXELIZE_MAX']]
    if len(vals) != 1 or type(vals[0]) is not int or vals[0] < 0:
        raise ValueError(f'{path}: DEAD_END_REBOXELIZE_MAX is not one count at module level: {vals}')
    return vals[0]


class Live:
    """One live episode of a tape set: its tape rows and its plans."""

    def __init__(self, root, name):
        self.name = name
        self.dir = Path(root) / name
        tape = self.dir / 'tape'
        if not (tape / 'calls.jsonl').exists():
            raise NoSource(f'no live tape {tape}')
        self.tape = tape
        self.calls = [json.loads(x) for x in (tape / 'calls.jsonl').read_text(encoding='utf-8').splitlines()
                      if x.strip()]
        ledger = json.loads((self.dir / 'norm' / 'ledger.json').read_text(encoding='utf-8'))
        self.plans = []
        cur = None
        for r in ledger:
            kind = r.get('kind')
            if kind == 'plan':
                cur = {'k': len(self.plans), 'plan_id': r.get('plan_id'), 'call': r.get('call'),
                       'actions': r.get('actions') or [], 'steps': {}}
                self.plans.append(cur)
            elif cur is not None and kind == 'step':
                cur['steps'][r['step']] = {'action': r.get('action'), 'args': r.get('args'),
                                           'status': None, 'look': None}
            elif cur is not None and kind == 'step_end' and r.get('step') in cur['steps']:
                cur['steps'][r['step']]['status'] = r.get('status')
            elif cur is not None and kind == 'look_result' and r.get('step') in cur['steps']:
                cur['steps'][r['step']]['look'] = r.get('reason')
            elif cur is not None and kind == 'at_home_test' and r.get('step') in cur['steps']:
                cur['steps'][r['step']]['at_home'] = r.get('passed')
        if len(self.plans) != len(self.calls):
            raise NoSource(f'{name}: {len(self.plans)} plan rows but {len(self.calls)} solver calls')


def _sources(root, names):
    out = []
    for n in names:
        try:
            out.append(Live(root, n))
        except NoSource:
            continue
    return out


class Builder:
    """Writes a scripted tape folder call by call."""

    def __init__(self, out_dir, live):
        self.out = Path(out_dir)
        if self.out.exists():
            shutil.rmtree(self.out)
        self.out.mkdir(parents=True)
        self.live = live
        self.rows = []
        self.restored = set()

    def _copy(self, k_src, k, rng):
        src = self.live.tape
        shutil.copyfile(src / f'solution_{k_src:04d}.pkl', self.out / f'solution_{k:04d}.pkl')
        if rng and (src / f'rng_{k_src:04d}.pkl').exists():
            shutil.copyfile(src / f'rng_{k_src:04d}.pkl', self.out / f'rng_{k:04d}.pkl')

    def live_call(self, k_src):
        """Live call k_src as it is (its facts, goal and RNG are checked)."""
        k = len(self.rows)
        self._copy(k_src, k, rng=True)
        shutil.copyfile(self.live.tape / f'text_{k_src:04d}.json', self.out / f'text_{k:04d}.json')
        row = dict(self.live.calls[k_src], k=k, source_call=k_src, source=self.live.name)
        self.restored.add(k_src)
        self.rows.append(row)

    def cut(self, k_src, actions, replace_args=None, why=''):
        """Live call k_src's plan cut to `actions` (indices).  The first
        scripted call made from a live call restores that call's RNG and
        stream counters (the live state after it); later ones keep the
        replay's own."""
        k = len(self.rows)
        rng = k_src not in self.restored
        self.restored.add(k_src)
        self._copy(k_src, k, rng=rng)
        (self.out / f'text_{k:04d}.json').write_text('[]\n', encoding='utf-8', newline='\n')
        live = self.live.calls[k_src]
        names = [self.live.plans[k_src]['actions'][i][0] for i in actions]
        self.rows.append({
            'k': k, 'scripted': why or f'call {k_src} cut to actions {list(actions)} ({", ".join(names)})',
            'source': self.live.name, 'source_call': k_src, 'actions': [int(i) for i in actions],
            'replace_args': {str(p): {str(j): t for j, t in r.items()} for p, r in (replace_args or {}).items()},
            'action_names': names, 'plan_len': len(actions), 'facts': None, 'goal': None,
            'rng_before': None, 'stream_ints_before': None,
            'stream_ints_after': live.get('stream_ints_after') if rng else None})

    def no_plan(self, why='no plan: the episode ends'):
        """No plan, as often as the episode loop may ask before it ends: one
        row, and one more for each try of its dead-end reboxelize
        (dead_end_tries).  An episode that ends at an earlier no plan leaves
        the later rows unused."""
        tries = dead_end_tries()
        for n in range(1 + tries):
            k = len(self.rows)
            (self.out / f'solution_{k:04d}.pkl').write_bytes(pickle.dumps((None, float('inf'), None)))
            (self.out / f'text_{k:04d}.json').write_text('[]\n', encoding='utf-8', newline='\n')
            self.rows.append({'k': k, 'scripted': why if n == 0 else f'{why} (again, after dead-end reboxelize '
                                                                     f'try {n}/{tries})',
                              'no_plan': True, 'plan_len': None, 'facts': None, 'goal': None,
                              'rng_before': None, 'stream_ints_before': None, 'stream_ints_after': None})

    def close(self, scenario, stubs=None):
        with open(self.out / 'calls.jsonl', 'w', encoding='utf-8', newline='\n') as f:
            for r in self.rows:
                f.write(json.dumps(r, ensure_ascii=False, allow_nan=True) + '\n')
        info = {'scenario': scenario, 'episode': self.live.name, 'stubs': stubs or {'stubs': []},
                'calls': [{k: r.get(k) for k in ('k', 'scripted', 'source_call', 'action_names', 'no_plan')}
                          for r in self.rows],
                'source_tape_sha256': hashlib.sha256(
                    (self.live.tape / 'calls.jsonl').read_bytes()).hexdigest()}
        (self.out / 'SCRIPT.json').write_text(json.dumps(info, indent=1) + '\n', encoding='utf-8',
                                             newline='\n')
        return info


def _steps(plan, action):
    return [i for i, a in enumerate(plan['actions']) if a and a[0] == action]


def _search_looks(plan):
    """Indices of the plan's looks into a hiding region: look(?o ?h ?v ?q)
    with ?h another region than the object itself (a look with ?h = ?o is a
    pose look of a visible object).  Only the goal object is searched for,
    so ?o of such a look is the goal object."""
    return [i for i, a in enumerate(plan['actions'])
            if a and a[0] == 'look' and len(a) > 2 and a[2] != a[1]]


def _goal_objects(live):
    """The objects the live episode's looks into a hiding region search for:
    only the goal object is searched for, so they name it."""
    return {plan['actions'][i][1] for plan in live.plans for i in _search_looks(plan)}


def _look_ok_plan(root, names):
    """(live, plan, index of the look action) of the first live look at the
    goal object whose result was LOOK_OK, whose step ended ok (the object
    found where the plan named, its pose known, the plan went on) and whose
    plan picks that object after it.  The look is a look into a hiding
    region, or a pose look (?h = ?o) of the goal object, which the episode
    searched for with a look into a hiding region: once a move has seen the
    goal object and registered it, the plan fixes its place with a pose
    look."""
    for live in _sources(root, names):
        goals = _goal_objects(live)
        for plan in live.plans:
            search = _search_looks(plan)
            for step, s in sorted(plan['steps'].items()):
                if not (s['action'] == 'look' and s['look'] == LOOK_OK and s['status'] == 'ok'):
                    continue
                i, a = step - 1, plan['actions'][step - 1]
                if not (i in search or (len(a) > 2 and a[2] == a[1] and a[1] in goals)):
                    continue
                if any(j > i and plan['actions'][j][1] == a[1] for j in _steps(plan, 'pick')):
                    return live, plan, i
    raise NoSource(f'no live look at the goal object (into a hiding region, or a pose look) with result '
                   f'{LOOK_OK} that ended ok and was followed by its pick in {list(names)}')


def _first_look_at_start(root, names):
    """(live, first plan, index of its first look into a hiding region)."""
    for live in _sources(root, names):
        if live.plans:
            idx = _search_looks(live.plans[0])
            if idx:
                return live, live.plans[0], idx[0]
    raise NoSource(f'no first plan with a look into a hiding region in {list(names)}')


def _first_ok_step(root, names, actions, need_look=False):
    """(live, plan, step) of the first live step of one of `actions` that
    ended ok (step is 1-based, as in the ledger); with need_look, only in a
    plan that also holds a look into a hiding region (its object is the goal
    object)."""
    for live in _sources(root, names):
        for plan in live.plans:
            if need_look and not _search_looks(plan):
                continue
            for step, s in sorted(plan['steps'].items()):
                if s['action'] in actions and s['status'] == 'ok':
                    return live, plan, step
    raise NoSource(f'no live {"/".join(actions)} that ended ok in {list(names)}'
                   + (' (in a plan with a look into a hiding region)' if need_look else ''))


def build(scenario, tapes_root, out):
    """Write the scripted tape of `scenario` to `out`; returns the SCRIPT
    info dict (episode, stubs, calls)."""
    root = Path(tapes_root)
    stubs = None
    if scenario in ('empty_hand_place', 'empty_hand_carry'):
        want = 'place' if scenario == 'empty_hand_place' else 'carry'
        found = None
        for live in _sources(root, ANY):
            for plan in live.plans:
                steps = plan['steps']
                for step in sorted(steps):
                    a = steps[step]['action']
                    if want == 'place' and a in ('place', 'place_hiding'):
                        found = (live, plan)
                    if (want == 'carry' and a == 'move' and step > 1
                            and steps.get(step - 1, {}).get('action') == 'pick'
                            and steps[step - 1]['status'] == 'ok'):
                        found = (live, plan)
                    if found:
                        break
                if found:
                    break
            if found:
                break
        if not found:
            raise NoSource(f'no live plan with a reached {want} in {list(ANY)}')
        live, plan = found
        b = Builder(out, live)
        for k in range(plan['k'] + 1):
            b.live_call(k)
        b.no_plan()
        stubs = {'stubs': [{'name': 'place_empty_hand' if want == 'place' else 'carry_loss'}]}
    elif scenario == 'empty_hand_stack':
        live = Live(root, STACK)
        if not any(_steps(p, 'stack') for p in live.plans):
            raise NoSource(f'{STACK} has no plan with a stack')
        k = next(p['k'] for p in live.plans if _steps(p, 'stack'))
        b = Builder(out, live)
        for j in range(k + 1):
            b.live_call(j)
        b.no_plan()
        stubs = {'stubs': [{'name': 'stack_empty_hand'}]}
    elif scenario in ('integrity_replan', 'knocked_off_table'):
        live, plan, i = _first_look_at_start(root, BOXELS)
        b = Builder(out, live)
        b.live_call(0)
        target = plan['actions'][i][1]
        if scenario == 'integrity_replan':
            b.no_plan()
            stubs = {'stubs': [{'name': 'integrity_event', 'kind': 'disturbed'}]}
        else:
            stubs = {'stubs': [{'name': 'integrity_event', 'kind': 'knocked_off_table',
                                'object': target}]}
    elif scenario in ('integrity_after_place', 'integrity_after_stack', 'knocked_after_pick'):
        want = {'integrity_after_place': ('place', 'place_hiding'),
                'integrity_after_stack': ('stack',), 'knocked_after_pick': ('pick',)}[scenario]
        names = (STACK,) if scenario == 'integrity_after_stack' else ANY
        live, plan, step = _first_ok_step(root, names, want,
                                          need_look=scenario == 'knocked_after_pick')
        b = Builder(out, live)
        for k in range(plan['k'] + 1):
            b.live_call(k)
        label = f'plan#{plan["plan_id"]} {plan["actions"][step - 1][0]}('
        if scenario == 'knocked_after_pick':
            target = plan['actions'][_search_looks(plan)[0]][1]
            stubs = {'stubs': [{'name': 'integrity_event', 'kind': 'knocked_off_table',
                                'object': target, 'after': label}]}
        else:
            b.no_plan()
            stubs = {'stubs': [{'name': 'integrity_event', 'kind': 'disturbed', 'after': label}]}
    elif scenario == 'pick_giveup':
        live, plan, i = _look_ok_plan(root, ANY + PICK_GIVEUP_ONLY)
        target = plan['actions'][i][1]
        picks = [j for j in _steps(plan, 'pick') if j > i and plan['actions'][j][1] == target]
        if not picks:
            raise NoSource(f'{live.name}: no pick of {target} after its look')
        j = picks[0]
        b = Builder(out, live)
        for k in range(plan['k']):
            b.live_call(k)
        b.cut(plan['k'], range(j + 1), why=f'call {plan["k"]}: up to the pick of {target}')
        b.cut(plan['k'], [j], why=f'call {plan["k"]}: the pick of {target} alone (strike 2)')
        b.cut(plan['k'], [j], why=f'call {plan["k"]}: the pick of {target} alone (strike 3)')
        b.no_plan('no plan after the give-up (exit pick_giveup)')
        stubs = {'stubs': [{'name': 'pick_fail', 'object': target}]}
    elif scenario in ('home_split', 'home_not_reached'):
        found = None
        for live in _sources(root, BRIDGE):
            for plan in reversed(live.plans):
                acts = plan['actions']
                if (len(acts) >= 2 and acts[-1][0] == 'move' and 'q_home' in str(acts[-1][2])
                        and any(a[0] == 'pick' for a in acts[:-1])):
                    found = (live, plan)
                    break
            if found:
                break
        if not found:
            raise NoSource(f'no live plan ending with a move to q_home after a pick in {list(BRIDGE)}')
        live, plan = found
        n = len(plan['actions'])
        b = Builder(out, live)
        for k in range(plan['k']):
            b.live_call(k)
        if scenario == 'home_split':
            b.cut(plan['k'], range(n - 1), why=f'call {plan["k"]}: all but its final move to q_home')
            b.cut(plan['k'], [n - 1], why=f'call {plan["k"]}: its final move to q_home alone')
            b.no_plan('guard: no plan')
        else:
            b.cut(plan['k'], range(n), why=f'call {plan["k"]} as it is')
            b.cut(plan['k'], [n - 1], why=f'call {plan["k"]}: its final move to q_home again')
            b.cut(plan['k'], [n - 1], why=f'call {plan["k"]}: its final move to q_home again')
            b.no_plan('guard: no plan')
            stubs = {'stubs': [{'name': 'home_offset', 'offset_rad': 0.01}]}
    else:
        raise SystemExit(f'unknown scenario {scenario!r}; known: {list(SCENARIOS)}')
    return b.close(scenario, stubs)


SCENARIOS = {
    'empty_hand_place': 'the first plan with a place, the place entry raising EmptyHandError (stub)',
    'empty_hand_carry': 'the first plan with a move after a pick, the carry check reporting a loss (stub)',
    'empty_hand_stack': f'{STACK}, the stack entry raising EmptyHandError (stub)',
    'integrity_replan': 'the first plan, a disturbed bystander after its first move (stub)',
    'knocked_off_table': 'the first plan, the goal object knocked off the table after its first move (stub)',
    'integrity_after_place': 'the first plan with a place that ended ok, a disturbed bystander '
                             'after that place (stub)',
    'integrity_after_stack': f'{STACK}, a disturbed bystander after its stack (stub)',
    'knocked_after_pick': 'the first plan with a look into a hiding region and a pick that ended ok, '
                          'the goal object knocked off the table after that pick, while holding (stub)',
    'pick_giveup': 'a plan whose look at the goal object (into a hiding region, or a pose look) found it and '
                   'went on, three failed picks of that object (stub), then no plan',
    'home_split': 'the last bridge plan split before its final move to q_home (at_home_ok)',
    'home_not_reached': 'the last bridge plan with every at-home readback off by 0.01 rad (stub)',
}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--tapes')
    ap.add_argument('--scenario')
    ap.add_argument('--out')
    ap.add_argument('--list', action='store_true')
    a = ap.parse_args(argv)
    if a.list:
        for k, v in SCENARIOS.items():
            print(f'{k}: {v}')
        return 0
    info = build(a.scenario, a.tapes, a.out)
    print(json.dumps(info, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
