"""How LW1 is told the number of wumpuses (Hani, 4 Dec 2026: "the number of wumpuses is known to her").

LW1's unit resolution works on clauses over K-literals: the clauses of its variables' domains and the
clauses of the sensing models of what it has observed (static observations stay as literals and their
clauses as axioms: lw1:boost:literals-for-observables, on by default under lw1:strict, lw1.cc:170-177).
It ignores (invariant ...) and (or ...) in :init (lw1_problem.cc:99-103), and k position variables are of
no use to unit resolution for k > 1 (which wumpus is the one found is never a unit fact).  So the count is
given in the one form LW1's inference takes: "at most k of these are true" as a counter (a totalizer: a
balanced tree over the items, each node with unary counts 1..min(its items, k)), its clauses given as
sensing models of an action `count` that the robot executes once at the start; the executor answers every
clause observable with 1.  Checked by brute force (tracks/wumpus2d/checks/count_up_check.py and the
reviewer's review_scratch2/up_vs_count.py): the clauses admit exactly the worlds with at most k items true;
under unit resolution k items known true force every other item false, fewer force nothing.

    counter(items, k) -> (count atoms, clauses)
        items: PDDL literals (strings such as '(wumpus-at p1-1)'), in a fixed order
        count atoms: the 0-ary atoms '(cnt-t<node>-<j>)' the clauses use ("node t has at least j true items")
        clauses: lists of (literal text, positive?) over the items and the count atoms
"""
from typing import List, Tuple

Lit = Tuple[str, bool]


def counter(items: List[str], k: int):
    atoms: List[str] = []
    clauses: List[List[Lit]] = []
    n_nodes = [0]

    def build(lo, hi):
        if hi - lo == 1:
            return ('leaf', items[lo], 1)
        mid = (lo + hi) // 2
        a, b = build(lo, mid), build(mid, hi)
        n_nodes[0] += 1
        v = ('node', f't{n_nodes[0]}', min(hi - lo, k))
        atoms.extend(f'(cnt-{v[1]}-{j})' for j in range(1, v[2] + 1))

        def lit(n, i):
            return n[1] if n[0] == 'leaf' else f'(cnt-{n[1]}-{i})'
        for i in range(0, min(a[2], k) + 1):
            for j in range(0, min(b[2], k) + 1):
                if i == 0 and j == 0:
                    continue
                body = ([(lit(a, i), False)] if i else []) + ([(lit(b, j), False)] if j else [])
                if i + j <= k:
                    clauses.append(body + [(lit(v, i + j), True)])
                elif i + j == k + 1:
                    clauses.append(body)
        return v

    if len(items) > 1:
        build(0, len(items))
    return atoms, clauses


def _pddl(l: Lit, negate: bool = False) -> str:
    text, pos = l
    return text if pos != negate else f'(not {text})'


def sensing_lines(clauses: List[List[Lit]], first: int = 1) -> List[str]:
    """Two model-for lines per clause c<i>: observed true = the clause, observed false = its negation."""
    out = []
    for n, c in enumerate(clauses, first):
        if len(c) == 1:
            yes, no = _pddl(c[0]), _pddl(c[0], True)
        else:
            yes = '(or ' + ' '.join(_pddl(x) for x in c) + ')'
            no = '(and ' + ' '.join(_pddl(x, True) for x in c) + ')'
        out.append(f'(model-for (ok-var c{n}) (ok c{n}) {yes})')
        out.append(f'(model-for (ok-var c{n}) (not (ok c{n})) {no})')
    return out


def variable_lines(atoms: List[str]) -> List[str]:
    """One yes/no state variable per count atom the clauses use (no atom is declared that no clause uses)."""
    return [f'(:variable v{a[1:-1]} {a})' for a in atoms]
