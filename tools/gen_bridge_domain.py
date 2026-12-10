"""Write M8's generated domain (m8_domain.GENERATED_FILE) from the live
pddl/domain_pddlstream.pddl plus M8's declared delta (m8_domain.EDITS,
OBSERVE_ACTION).  The live file is never written.  With --look, write the
boxel look's domain (look_domain.GENERATED_FILE) instead: M8's domain with the
look delta (path 9); with --look-centred, the object-centred look's
(look_domain.CENTRED_FILE).  With --lw1 FORM, write the domain of that form of
LW1's planning model on the boxel look (lw1_domain.LW1_FILES; Plan A of the
arm "Boxels + LW1's planning model"); arm R's files are not written by it.

  python tools/gen_bridge_domain.py                 write M8's file
  python tools/gen_bridge_domain.py --check         exit 1 if it is missing or stale
  python tools/gen_bridge_domain.py --look          write the boxel look's file
  python tools/gen_bridge_domain.py --look --check  exit 1 if it is missing or stale
  python tools/gen_bridge_domain.py --look-centred [--check]   the same for the centred look
  python tools/gen_bridge_domain.py --look --pick-blockers [--check]
                                                    the boxel look with the pick-blocker
                                                    delta (look_domain.PICKBLOCK_FILE)
  python tools/gen_bridge_domain.py --look --cells [--check]
                                                    the boxel look with the delta of the grid
                                                    of cells only (look_domain.CELLS_FILE;
                                                    --grid-scope cells)
  python tools/gen_bridge_domain.py --lw1 literals [--check]   LW1's model, real knowledge literals
  python tools/gen_bridge_domain.py --lw1 fluents [--check]    LW1's model, arm R's two fluents
                                                    (--lw1 with --pick-blockers is refused:
                                                    no LW1 text carries that delta)
"""
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)

from planning import look_domain  # noqa: E402
from planning import lw1_domain  # noqa: E402
from planning import m8_domain  # noqa: E402


def _lw1_form(argv):
    """The form named after --lw1, or None without the flag."""
    if '--lw1' not in argv:
        return None
    i = argv.index('--lw1')
    form = argv[i + 1] if i + 1 < len(argv) else None
    if form not in lw1_domain.LW1_FORMS:
        sys.exit(f"--lw1 takes one of {', '.join(lw1_domain.LW1_FORMS)}, not {form!r}")
    return form


def main():
    argv = sys.argv[1:]
    lw1 = _lw1_form(argv)
    mode = 'centred' if '--look-centred' in argv else 'boxel' if '--look' in argv else None
    # Part A of PLAN_BLOCKED_PICK.md: the pick-blocker variant is the boxel look's.
    pick = '--pick-blockers' in argv
    if pick and lw1 is not None:
        # Plan A: the LW1 forms are made from the boxel look's text without the delta.
        print("--lw1 has no pick-blocker variant; refused", file=sys.stderr)
        sys.exit(2)
    if pick and mode != 'boxel':
        print("--pick-blockers needs --look (the boxel look); refused", file=sys.stderr)
        sys.exit(2)
    # The grid of cells only (--grid-scope cells): a variant of the boxel look.
    cells = '--cells' in argv
    if cells and (mode != 'boxel' or pick or lw1 is not None):
        print("--cells needs --look (the boxel look) without --pick-blockers "
              "and without --lw1; refused", file=sys.stderr)
        sys.exit(2)
    if lw1 is not None:
        text = lw1_domain.generate_lw1(look_domain.read(look_domain.LIVE_FILE), lw1)
        path, sha = lw1_domain.LW1_FILES[lw1], look_domain.sha
        rd = look_domain.read
    elif mode is None:
        text = m8_domain.generate(m8_domain.read(m8_domain.LIVE_FILE))
        path, sha = m8_domain.GENERATED_FILE, m8_domain.sha
        rd = m8_domain.read
    else:
        text = look_domain.generate(look_domain.read(look_domain.LIVE_FILE), mode, pick, cells)
        path, sha = (look_domain.PICKBLOCK_FILE if pick else look_domain.CELLS_FILE if cells
                     else look_domain.GENERATED_FILES[mode]), look_domain.sha
        rd = look_domain.read
    if '--check' in argv:
        ok = os.path.isfile(path) and rd(path) == text
        print(f"{'up to date' if ok else 'MISSING OR STALE'}: {path} sha {sha(text)[:16]}")
        sys.exit(0 if ok else 1)
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write(text)
    print(f"wrote {path} sha {sha(text)[:16]}")


if __name__ == '__main__':
    main()
