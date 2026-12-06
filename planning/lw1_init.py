"""
lw1_init.py: the init of a plan call of the arm "Boxels + LW1's planning
model" (Plan A, tracks/lw1boxels; the switch --lw1).  Step 3 of the build.

Arm R's builder (PDDLStreamPlanner._build_init) makes its facts as always;
this module takes them at the end of the builder, after R's look facts
(look_for, reveals, ...) and before the declared-facts check and the shuffle,
and does two things (design 5.3c; build brief section 4):

1. THE TRANSLATION (form 1, `literals`, only).  A pair of R's two fluents,
   (obj_at_boxel o b) with (obj_at_boxel_KIF o b), becomes (K_at o b) and
   nothing else; a Know-If fact alone becomes (Kn_at o b).  (Place b) is
   written beside (Boxel b) for every Boxel an object can be at: every
   registry boxel; not the home pseudo-boxel.  Form 2 (`fluents`) keeps R's
   facts as they are.
2. THE CLOSURE (both forms, the same code on the same knowledge), as LW1
   closes its first state by inference (L/src/new_solver.h:137): LW1's two
   rules for the variable "place of o", over the Places, to a fixed point.
     exclusive: o known at h  ->  o known not at every other Place;
     exhaustive: o not held, (look_for o h), h not known false, and every
       other Place known not to hold o  ->  o known at h.
   These are the two rules as the form 1 text writes them
   (deduce_not_elsewhere, deduce_at_by_elimination).  The hand is a value of
   the variable (Hani R43): a held object is never concluded at a place.  A
   Place with no note stops the exhaustive rule (brief 4: nothing is written
   for it).  If every Place is known not to hold an object that is not held,
   nothing is written and the case is logged.  LW1 would stop with a
   contradiction there only where its inference finds one
   (L/src/lw1_solver.cc:139-143): forward chaining cannot
   (L/src/inference_engine.h:180); the shipped default is unit propagation,
   and that it finds this case is concluded, not shown by a run (review
   s3456, question 3).  In our arm R's own exits decide.  The case and the
   count of places with no note range over every object that is not held and
   not known at a place, with or without a candidate: R writes no look_for
   for a pair that has a Know-If fact (pddlstream_planner._look_for), so an
   object whose every region is known not has no look_for fact at all.  A
   concluded "known at" never removes a candidate: R's look facts were made
   before this runs, and this module never touches look_for or reveals.

THE SOURCE OF EVERY "KNOWN NOT THERE" FACT (brief 4, 7.6).  The planner gets
the regions handed over as known empty in one merged list; the loop sets the
belief's per-region source once per plan call (Lw1Knowledge, the planner's
attribute lw1_knowledge, only with --lw1 on), and R's other writers are read
from the kind of the boxel and of the object.  The sources:
  seen_empty            a hidden region the belief holds 'not_here': a render
                        saw it without the target (a look, or the check after
                        an action; the belief does not tell them apart)
  blocked_three_times   a hidden region parked 'unresolved' after three
                        strikes (still blocked or unlocalizable) and not
                        suspended; nobody saw it empty (Hani R53, R54: handed
                        over as "known not there" as arm R does, temporary,
                        on the project's to-do list)
  suspended             a hidden region suspended at M7's F9 give-up; nobody
                        saw it empty (Hani R53, R54 as above; R49: a suspended
                        region becomes unknown again later, for now)
  observed_clear        an object boxel or a free cell observed clear (R's
                        rule, audit #67)
  registered_body       a registered body and a hidden region (R's note: a
                        body with its own boxel is in no hidden region)
  closure_exclusive     written by the closure's exclusive rule
  unattributed          a fact none of the above explains (none is expected;
                        counted, never folded into another source)
The source "withheld by the interior rule" does not exist on this base: the
withholding was removed at 3bcfac2 (BF#65 (d), BF#75); nothing of this arm
rests on that rule (Hani R56, R57).

MODEL and IMPLEMENTATION (Hani R50): the two rules are LW1's model; the
sources blocked_three_times and suspended are our pipeline's workarounds,
named so that every plan call in which LW1's rule rested on one of them can
be found in the log ([lw1] line) and in the ledger (row 'lw1_init').
"""

from console.run_logger import ledger_event
from planning.streams import HOME_PSEUDO_BOXEL
from world.boxel_data import BoxelType

SEEN_EMPTY = 'seen_empty'
BLOCKED_THREE = 'blocked_three_times'
SUSPENDED = 'suspended'
OBSERVED_CLEAR = 'observed_clear'
REGISTERED_BODY = 'registered_body'
EXCLUSIVE = 'closure_exclusive'
UNATTRIBUTED = 'unattributed'
SOURCES = (SEEN_EMPTY, BLOCKED_THREE, SUSPENDED, OBSERVED_CLEAR, REGISTERED_BODY,
           EXCLUSIVE, UNATTRIBUTED)
# The sources of a "known not there" that nobody observed (brief 4: whether a
# concluded "known at" rested on one of them is logged).
NOT_OBSERVED = (BLOCKED_THREE, SUSPENDED)

HIDDEN, OBJECT, FREE = 'hidden_region', 'object_boxel', 'free_cell'
_KINDS = {BoxelType.SHADOW: HIDDEN, BoxelType.OBJECT: OBJECT, BoxelType.FREE_SPACE: FREE}
NO_NOTE_KINDS = (FREE, OBJECT, 'hidden_region_without_look_for')

AT, KIF = 'obj_at_boxel', 'obj_at_boxel_KIF'
FORMS = ('literals', 'fluents')


def sources_from_belief(belief) -> dict:
    """{region: source} for every region the loop hands the planner as known
    empty (test_full_pipeline.plan_or_stop: get_known_empty_shadows() +
    get_parked_shadows()).  A suspended region is parked too; it is named
    suspended."""
    out = {s: SEEN_EMPTY for s in belief.get_known_empty_shadows()}
    suspended = set(belief.get_suspended_shadows())
    for s in belief.get_parked_shadows():
        out[s] = SUSPENDED if s in suspended else BLOCKED_THREE
    return out


def registry_kinds(registry) -> dict:
    """{boxel id: hidden_region, object_boxel or free_cell} of the registry.
    A registry boxel of a type outside these three is left out, so that its
    Boxel fact is refused by translate_and_close (BoxelNotAPlace); the
    registry has no such type today (world.boxel_data.BoxelType)."""
    return {b.id: _KINDS[b.boxel_type] for b in registry.boxels.values()
            if b.boxel_type in _KINDS}


class BoxelNotAPlace(ValueError):
    """A Boxel fact for something that is neither a hidden region, an object
    boxel or a free cell of the registry nor the home pseudo-boxel (brief 4:
    "If you find a Boxel that is neither, stop and ask").  The tray is one:
    open question to Hani, not decided here.  A registry boxel of a type
    outside the three would be one too."""


def translate_and_close(init, form, kinds, sources, home=HOME_PSEUDO_BOXEL, tray=None):
    """R's init (a list of fact tuples) -> (the init of the form, stats).

    `kinds`: {boxel id: kind} of the registry (registry_kinds).  `sources`:
    {region: source} of the regions handed over as known empty
    (sources_from_belief).  Pure: no planner, no belief, no world."""
    if form not in FORMS:
        raise ValueError(f"translate_and_close: form must be one of {FORMS}, not {form!r}")
    places, seen = [], set()
    for f in init:
        if f[0] != 'Boxel' or f[1] in seen:
            continue
        b = f[1]
        seen.add(b)
        if b == home:
            continue
        if tray is not None and b == tray:
            raise BoxelNotAPlace(f"the tray {b!r} is a Boxel: is it a Place? (open question "
                                 f"to Hani; build report, open question 2)")
        if b not in kinds:
            raise BoxelNotAPlace(f"Boxel {b!r} is neither a registry boxel of one of the "
                                 f"three kinds ({HIDDEN}, {OBJECT}, {FREE}) nor the home "
                                 f"pseudo-boxel: not in the registry, or of another type")
        places.append(b)
    place_set = set(places)

    at = {(f[1], f[2]) for f in init if f[0] == AT}
    kif = {(f[1], f[2]) for f in init if f[0] == KIF}
    if at - kif:
        raise ValueError(f"obj_at_boxel without its Know-If fact: {sorted(at - kif)}")
    known_at = set(at)                       # R's pairs: K
    known_not = kif - at                     # R's lone Know-If facts: K not
    look_for = sorted({(f[1], f[2]) for f in init if f[0] == 'look_for'})
    held = {f[1] for f in init if f[0] == 'holding'}
    bodies = {b for b, k in kinds.items() if k == OBJECT}

    # the source of each of R's "known not there" facts
    src = {}
    for (o, b) in known_not:
        s = set()
        k = kinds.get(b)
        if k == HIDDEN:
            # R writes a region's known-empty note for the targets only; a
            # body with its own boxel has its note from R's body rule, which
            # fires for every region (a body that is also a target gets the
            # same fact from both writers; it is named by the body rule).
            if o in bodies:
                s.add(REGISTERED_BODY)
            elif b in sources:
                s.add(sources[b])
        elif k in (OBJECT, FREE):
            s.add(OBSERVED_CLEAR)
        src[(o, b)] = s or {UNATTRIBUTED}

    # a Place with no note, before the closure: per object that is not held
    # and not known at a place (the hidden targets), with or without a
    # candidate region.  The objects are those of the Obj facts and the first
    # arguments of look_for and Know-If facts: an object whose every region
    # is known not has no look_for fact (review s3456, required change 1).
    no_note = {k: 0 for k in NO_NOTE_KINDS}
    cand = {}
    for o, h in look_for:
        cand.setdefault(o, set()).add(h)
    located = {o for o, _ in known_at}
    objects = {f[1] for f in init if f[0] == 'Obj'} | set(cand) | {o for o, _ in kif}
    open_objects = sorted(o for o in objects if o not in held and o not in located)
    for o in open_objects:
        for b in places:
            if (o, b) in known_not or b in cand.get(o, ()):
                continue
            k = kinds[b]
            no_note['hidden_region_without_look_for' if k == HIDDEN else k] += 1

    # the closure, to a fixed point
    new_at, new_not, conflicts, concluded = [], [], [], []
    changed = True
    while changed:
        changed = False
        for (o, h) in sorted(known_at):                        # exclusive
            for b in places:
                if b == h or (o, b) in known_not:
                    continue
                if (o, b) in known_at:
                    if (o, b, h) not in conflicts:
                        conflicts.append((o, b, h))
                    continue
                known_not.add((o, b))
                src[(o, b)] = {EXCLUSIVE}
                new_not.append((o, b))
                changed = True
        for (o, h) in look_for:                                # exhaustive
            if o in held or h not in place_set or (o, h) in known_at or (o, h) in known_not:
                continue
            if all((o, b) in known_not for b in places if b != h):
                known_at.add((o, h))
                new_at.append((o, h))
                prem = set()
                for b in places:
                    if b != h:
                        prem |= src[(o, b)]
                concluded.append({'object': o, 'place': h,
                                  'not_observed': sorted(prem & set(NOT_OBSERVED))})
                changed = True
    # every Place known not: the same objects (not held, not known at a place
    # before the closure), and still not known at one after it
    all_not = [o for o in open_objects
               if not any((o, b) in known_at for b in places)
               and all((o, b) in known_not for b in places)]

    # the facts of the form
    if form == 'literals':
        out, done, placed = [], set(), set()
        for f in init:
            if f[0] == 'Boxel':
                out.append(f)
                if f[1] in place_set and f[1] not in placed:
                    placed.add(f[1])
                    out.append(('Place', f[1]))
            elif f[0] in (AT, KIF):
                pair = (f[1], f[2])
                if pair in done:
                    continue
                done.add(pair)
                out.append(('K_at',) + pair if pair in at else ('Kn_at',) + pair)
            else:
                out.append(f)
        out += [('K_at', o, h) for o, h in new_at]
        out += [('Kn_at', o, b) for o, b in new_not]
    else:
        out = list(init)
        for o, h in new_at:
            out += [(AT, o, h), (KIF, o, h)]
        out += [(KIF, o, b) for o, b in new_not]

    counts = {s: 0 for s in SOURCES}
    for pair in known_not:
        for s in src[pair]:
            counts[s] += 1
    stats = {
        'form': form, 'facts_in': len(init), 'facts_out': len(out),
        'places': len(places),
        'known_at': len(known_at), 'known_not': len(known_not),
        'known_not_sources': counts,
        'known_not_more_than_one_source': sum(1 for p in known_not if len(src[p]) > 1),
        'no_note_places': no_note,
        'closure_known_at_by_elimination': len(new_at),
        'closure_known_not_by_exclusion': len(new_not),
        'closure_concluded': concluded,
        'closure_conflicts': [list(c) for c in conflicts],
        'all_places_known_not': all_not,
    }
    return out, stats


def log_line(stats, plan=None, call=None) -> str:
    """The one log line of a plan call (brief 4)."""
    srcs = {k: v for k, v in stats['known_not_sources'].items() if v}
    found = ', '.join(f"{c['object']} at {c['place']}"
                      + (f" (resting on {'+'.join(c['not_observed'])})" if c['not_observed'] else '')
                      for c in stats['closure_concluded']) or 'none'
    return (f"  [lw1] init ({stats['form']}, plan {plan} call {call}): "
            f"{stats['facts_in']} facts in, {stats['facts_out']} out, {stats['places']} places; "
            f"known-not sources {srcs} ({stats['known_not_more_than_one_source']} with more "
            f"than one); places with no note {stats['no_note_places']}; closure: "
            f"{stats['closure_known_at_by_elimination']} known-at by elimination [{found}], "
            f"{stats['closure_known_not_by_exclusion']} known-not by exclusion, "
            f"{len(stats['closure_conflicts'])} conflicts; every place known-not: "
            f"{stats['all_places_known_not']}")


class Lw1Knowledge:
    """What a plan call of an LW1 form needs beyond arm R's arguments: the
    form and the source of each region handed over as known empty.  The loop
    sets it as the planner's attribute `lw1_knowledge`, once per round, only
    with --lw1 on (brief 7.6); no signature of the planner changes, and a run
    of arm R never has the attribute.  _build_init calls translate."""

    def __init__(self, form, belief, plan=None):
        if form not in FORMS:
            raise ValueError(f"Lw1Knowledge: form must be one of {FORMS}, not {form!r}")
        self.form = form
        self.sources = sources_from_belief(belief)
        self.plan = plan
        self.calls = []                     # the stats of every plan call of the round

    def translate(self, planner, init):
        """R's init at the end of the builder -> the form's init; one log
        line and one ledger row 'lw1_init' per call."""
        out, stats = translate_and_close(init, self.form, registry_kinds(planner.registry),
                                         self.sources, HOME_PSEUDO_BOXEL,
                                         getattr(planner, 'tray_name', None))
        self.calls.append(stats)
        print(log_line(stats, self.plan, len(self.calls)))
        ledger_event('lw1_init', plan_id=self.plan, call=len(self.calls), **stats)
        return out
