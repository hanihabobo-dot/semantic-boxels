"""Drops and collisions in every Wumpus episode record (tracks rule 18).

Hani, 2026-11-07, to Go: "you should always save in the eval if there was at
least one drop or coalisons".  Every record carries, per episode, `drops`,
`collisions`, `drop_detector`, `collision_detector` and `clean_success`
(success with no drop and no collision).  A detector names how it saw the
event, or says "not detected": never a 0 where nothing could see it.

WumpusEnv (wumpus/env.py) detects both and only records them: no detector
changes an action, a pose or a simulation step (tests/test_wumpus_incidents.py
plays the same episodes with and without them).  What counts:

- a drop: the gold bar was held by the grab's own test (both finger pads on
  the bar, the bar more than 5 cm above its pedestal) and later fails that
  test: after the stow inside grab, or at the end of a later move or grab.  A
  grasp whose lift fails never held the bar: a failed grab, not a drop.
- a collision: a body the robot touched or moved without meaning to, counted
  once per action and body:
  - the arm touching a body (PyBullet's contact points within 0.5 mm, the
    grab's own pad threshold, read after every simulation step); touching the
    bar is meant during a grab and while the bar is held;
  - the chassis, which has no collision shape, entering a fixed body's box or
    the bar's (box against box after every base step; a held bar rides along);
  - the bar, never held, moved more than 3 mm since the last check, or lying
    more than 5 cm below its rest height (telemetry.py's DISTURB_MM and
    OFF_TABLE_DROP), checked at the end of every move and grab; its small
    shifts in a grasp that touched it are part of that grasp.
- deaths stay deaths (the outcome), counted apart: no drop or collision.

Partial success (Hani, 2026-12-01; world/world_counts.py is the one place that
builds it): `partial_success` is the gold fetched with at least one drop or
collision, `partial_success_why` says what happened.  The words come from each
incident's `how`: a drop is "held object dropped"; "the arm touched it" is "arm
hit an object"; "the chassis entered its box" is "robot base hit an object" (a
word of this env only: our table robot has no base that moves); the bar moved
or fallen without ever being held is "object knocked".  "held object hit
another object" cannot appear here: the env reads the arm's contacts and the
chassis box, not the held bar's contacts.  `partial_only_empty_hand_hit` is
False with a drop or a base hit and otherwise not known (None): an incident
does not say whether the bar was in the hand when the arm touched a body.

No PyBullet import here: fields(), record() and line() are pure.
"""
from world import world_counts

DISTURB_M = 0.003          # telemetry.py DISTURB_MM: an unheld body moved this much
OFF_PEDESTAL_M = 0.05      # telemetry.py OFF_TABLE_DROP: this far below its rest height
CONTACT_M = 0.0005         # a contact point this close is a touch (grab's own pad test)

WHY_BASE_HIT = 'robot base hit an object'
NOT_DETECTED = 'not detected'
DROP_DETECTOR = ("wumpus/env.py: the grab's held test (both finger pads on the bar, the bar 5 cm "
                 "over its pedestal) after the stow and at the end of every later move or grab")
COLLISION_DETECTOR = ("wumpus/env.py: the arm's PyBullet contacts with any body (the bar is meant in "
                      "a grab and while held) after every sim step; the chassis box against the fixed "
                      "boxes and the bar after every base step; the bar, never held, moved 3 mm or "
                      "fell 5 cm")


def fields(success, drops, collisions):
    """The five rule 18 fields of one episode and the two partial success
    fields.  drops or collisions None: no detector ran ('not detected'), and a
    success's clean_success and partial_success are then None (not known); a
    failure is never a clean or a partial success.  Without the incidents a
    collision reads "object knocked" (record() has them)."""
    if not success:
        clean = False
    elif drops is None or collisions is None:
        clean = None
    else:
        clean = drops == 0 and collisions == 0
    return {'drops': drops, 'collisions': collisions,
            'drop_detector': NOT_DETECTED if drops is None else DROP_DETECTOR,
            'collision_detector': NOT_DETECTED if collisions is None else COLLISION_DETECTOR,
            'clean_success': clean,
            **world_counts.partial_fields(success, drops, collisions)}


def why_word(incident):
    """The plain words for one incident (the module's text says which)."""
    if incident.get('kind') == 'drop':
        return world_counts.WHY_DROP
    how = str(incident.get('how') or '')
    if how.startswith('the arm touched'):
        return world_counts.WHY_ARM_HIT
    if how.startswith('the chassis entered'):
        return WHY_BASE_HIT
    return world_counts.WHY_KNOCKED


def with_partial(rec):
    """A record with the two partial fields, derived from its success (its
    `success`, else its outcome 'success'), counts and incidents when it does
    not carry them (a record from before 2026-12-01)."""
    if all(k in rec for k in world_counts.PARTIAL_FIELDS):
        return rec
    out = dict(rec)
    out.update(world_counts.partial_fields(_success(rec), rec.get('drops'), rec.get('collisions')))
    _why_from_incidents(out)
    return out


def _success(rec):
    """A record's success: its `success`, a replay's `passed` (a pass is the
    success there), else its outcome (run_wumpus.py keeps it as a dict)."""
    if 'success' in rec:
        return bool(rec['success'])
    if 'passed' in rec:
        return bool(rec['passed'])
    outcome = rec.get('outcome')
    return (outcome.get('outcome') if isinstance(outcome, dict) else outcome) == 'success'


def _why_from_incidents(out):
    if out['partial_success'] and out.get('incidents'):
        words = [why_word(i) for i in out['incidents']]
        out['partial_success_why'] = [w for k, w in enumerate(words) if w not in words[:k]]
        # partial_only_empty_hand_hit (2026-12-01): a drop or the base's hit
        # makes it False; this env's incidents do not say whether the bar was
        # in the hand when the arm touched a body, so otherwise not known.
        out[world_counts.EMPTY_HAND_FIELD] = (
            False if {world_counts.WHY_DROP, WHY_BASE_HIT} & set(words) else None)


def count_line(rows, label):
    """A batch's count line: "partial success N of M" and which episodes
    (label: a function from a row to its name), world_counts.partial_line on
    rows that carry the fields or get them derived."""
    return world_counts.partial_line([{**with_partial(r), 'success': _success(r)} for r in rows],
                                     label=label)


def record(env, success):
    """fields() of an episode on `env` from its counters, plus `incidents`
    (one entry per counted event); the partial words come from the incidents.
    An env without detectors (a test's stand-in, or WumpusEnv(detect=False))
    gives 'not detected'."""
    out = fields(success, getattr(env, 'drops', None), getattr(env, 'collisions', None))
    out['incidents'] = list(getattr(env, 'incidents', None) or [])
    _why_from_incidents(out)
    return out


def line(rec):
    """Success as before, with clean success beside it: the counts for a
    console or report line."""
    def n(v):
        return NOT_DETECTED if v is None else str(v)
    words = {True: 'yes', False: 'no', None: 'not known'}
    rec = with_partial(rec)
    partial = words[rec['partial_success']]
    if rec['partial_success']:
        partial += ' (' + '; '.join(rec['partial_success_why']) + ')'
    return (f"drops {n(rec['drops'])}, collisions {n(rec['collisions'])}, clean success "
            f"{words[rec['clean_success']]}, partial success {partial}")
