"""Drops, collisions and clean success in every episode record (TB-22).

Tracks rule 18 (Hani, 2026-11-07: "you should always save in the eval if
there was at least one drop or coalisons"; 2026-11-08: "Record, decide on
counts"): every eval record, of every arm, carries per episode

  drops               how often a held object left the gripper outside a
                      place, or None when nothing could see it;
  collisions          objects knocked (a bystander that the arm or its
                      load touched and moved in an action), or None;
  drop_detector       how each count was detected, or "cannot happen", or
  collision_detector  "not detected".  A 0 is never written where nothing
                      could see the event;
  clean_success       success with no drop and no collision: False for a
                      failure, None for a success whose counts are unknown.

and (Hani, 2026-12-01: "we need to log such cases in every eval we make as a
partial succes, i.e. goal achieved but such istances where held obejcts
droped suddenly or ran into another object")

  partial_success      the goal achieved with at least one drop or collision:
                       True then; False for a failure and for a success with
                       no drop and no collision; None for a success with a
                       count nobody could take and no counted event (never
                       False where nothing could see the event).
  partial_success_why  what happened, in plain words, from the events:
                       "held object dropped", "held object hit another
                       object", "arm hit an object", "object knocked".  An
                       empty list when partial_success is not True.
  partial_only_empty_hand_hit
                       (Hani, 2026-12-01: empty-hand arm hits count as partial
                       success "but reported seprtatly") True for a partial
                       success whose only events are the arm running into a
                       body with nothing in the hand; False for one with a
                       drop, a held object's hit or a loaded arm's hit; None
                       when not partial, or when the record does not say
                       whether the hand was empty (only_empty_hand_hits).

When both counts are known, a success is either clean or partial, never
both: success == (clean_success or partial_success).  With one count known
and above zero and the other unknown, clean_success stays None (as before)
and partial_success is True: the counted event is enough.

Beside them, for our pipeline: drop_events and collision_events (what was
counted), drops_noticed (the losses the robot itself noticed: the place and
stack entry check, the check after the lift, the carry check) and
collisions_reported (the moves after which the executor's own contact
report named a contact).  The two "noticed" numbers are what the robot saw;
drops and collisions are the simulator's ground truth, read by telemetry's
counts mode (telemetry.py), which nothing in the pipeline decides on.
counts_cost_s is the wall time that counting took in the episode, by the
observer's own clock.

This module builds and reads the fields and keeps the two numbers the robot
itself notices during a run.  It imports no simulator, so the runner, the
bridge driver and the harnesses can use it anywhere.
"""
import json
import os

FIELDS = ('drops', 'collisions', 'drop_detector', 'collision_detector',
          'clean_success')
# Partial success beside clean success (2026-12-01).  Kept out of FIELDS:
# FIELDS is the test for "this record carries the counts", and a record from
# before these two must still pass it; the readers below derive them then.
# Which partial successes came only from the empty arm running into a body
# (2026-12-01; only_empty_hand_hits).
EMPTY_HAND_FIELD = 'partial_only_empty_hand_hit'
PARTIAL_FIELDS = ('partial_success', 'partial_success_why', EMPTY_HAND_FIELD)
WHY_DROP = 'held object dropped'
WHY_LOAD_HIT = 'held object hit another object'
WHY_ARM_HIT = 'arm hit an object'
WHY_KNOCKED = 'object knocked'
# Lists and texts kept out of a flat CSV (eval_runner.LIST_VALUED).
DETAIL_FIELDS = ('drop_events', 'collision_events')
# What the robot itself saw, and the wall time the counting took (s).
EXTRA_FIELDS = ('drops_noticed', 'collisions_reported', 'counts_cost_s')
COUNTS_FILE = 'world_counts.json'
SUMMARY_FILE = 'timing_summary.json'

NOT_DETECTED = 'not detected'
CANNOT_HAPPEN = 'cannot happen'
DROP_DETECTOR = ('telemetry counts: a carried body left both finger pads, '
                 'or the gripper opened on it, outside the release of a place')
COLLISION_DETECTOR = ('telemetry counts: distinct (action, body) pairs of a '
                      'body the gripper did not hold in that action that '
                      'moved over 3 mm after the arm, a body in its grip or '
                      'a body so knocked touched it, plus the '
                      "monitor's knocked_off_table bodies not among them; "
                      'limit: a body that rides on a held body would count '
                      'as knocked (no task picks a loaded body: pick '
                      'requires clear, the tray is fixed)')


# ----- what the robot itself notices during a run ------------------------
# The losses of a held body that the pipeline's own checks notice, by the
# check: 'entry' (the place and stack entry assert), 'lift' (the re-verify
# after the post-pick lift), 'carry' (carry_hold_check); and the moves and
# picks after which the executor's own contact report named a contact.
# They are counted where they happen (execution.py, robot_utils.py) and
# stand in the record beside the simulator's counts, so a report can show a
# drop the robot missed.  Counted only: nothing reads them before the run's
# summary is written.
_noticed = {'entry': 0, 'lift': 0, 'carry': 0}
_reported = {'collisions': 0}


def run_reset():
    """A new run in this process: test_full_pipeline.main calls this
    before it arms the counts."""
    for k in _noticed:
        _noticed[k] = 0
    _reported['collisions'] = 0


def notice_drop(check):
    """One of the robot's three checks found the held body gone."""
    _noticed[check] += 1


def report_collision():
    """The executor's contact report named at least one contact."""
    _reported['collisions'] += 1


def noticed_drops():
    """The run's noticed losses by check (a copy)."""
    return dict(_noticed)


def collisions_reported():
    """How many of the run's contact reports named a contact."""
    return _reported['collisions']


# ----- the fields ---------------------------------------------------------

def wanted(mode, gui):
    """Whether a run arms the counts: --world-counts on, off, or auto (the
    default: every run, so every eval, and under the GUI as well since
    2026-12-01: Hani, "sure", "but dont ruin the smart gui").  gui is kept
    for the callers; auto no longer reads it."""
    return mode in ('on', 'auto')


def clean(success, drops, collisions):
    """Success with no drop and no collision.  A failure is never clean;
    a success with a count nobody could take is unknown (None)."""
    if not success:
        return False
    if drops is None or collisions is None:
        return None
    return drops == 0 and collisions == 0


def partial(success, drops, collisions):
    """The goal achieved with at least one drop or collision.  A failure is
    never a partial success, and neither is a success with both counts 0.
    A counted event is enough for True, also beside a count nobody could
    take; a success with an unknown count and no counted event is unknown
    (None), never False."""
    if not success:
        return False
    if (drops or 0) > 0 or (collisions or 0) > 0:
        return True
    if drops is None or collisions is None:
        return None
    return False


def collision_word(event):
    """The plain words for one collision event, from its 'by' entry.

    telemetry.py's _touch writes 'by' as the first toucher of the knocked
    body in that action: "arm link <n>" (a robot link, fingers included),
    "held <body>" (a body both pads held) or "knocked <body>" (a body
    already counted as knocked in that action ran into it).  The first is
    the arm, the second the load.  The third does not say whether the arm
    or the load started the chain, and an event the monitor added
    (source 'knocked_off_table') has no 'by' at all: both read
    "object knocked"."""
    by = str((event or {}).get('by') or '')
    if by.startswith('held '):
        return WHY_LOAD_HIT
    if by.startswith('arm link'):
        return WHY_ARM_HIT
    return WHY_KNOCKED


def only_empty_hand_hits(is_partial, drops, collision_events=None, why=(),
                         known=None):
    """partial_only_empty_hand_hit of one episode (Hani, 2026-12-01: "i want
    the statsics to tell me how many of those partials where only becuase of
    empty hitting").

    None when the episode is not a partial success.  For a partial one:
    True when it had no drop and every collision is the arm itself running
    into a body with nothing in the hand (by "arm link <n>", 'hand' empty);
    False when a drop, a hit by the held body, or an arm hit with a load in
    the hand is among them.  An arm link touch alone does not say whether
    the hand was loaded: a finger's outside can strike a body while the pads
    hold another (test_telemetry_counts), so the event's 'hand' (telemetry
    notes it since 2026-12-01) decides, and an event without it is not
    known.  An event "knocked <body>" follows another counted event of the
    same action (what a knocked body ran into) and is judged by those; an
    event with no 'by' (the monitor's knocked_off_table) has no known cause.
    Not known (None) whenever no event decides it either way.

    collision_events: the counted events when the caller has them; else
    known (the field a record already carries) and else the words: a drop or
    a held object's hit among them is False, anything else not known."""
    if is_partial is not True:
        return None
    if (drops or 0) > 0:
        return False
    if collision_events:
        roots = [e for e in collision_events
                 if not str(e.get('by') or '').startswith('knocked ')]
        if any(collision_word(e) == WHY_LOAD_HIT
               or (collision_word(e) == WHY_ARM_HIT and e.get('hand'))
               for e in roots):
            return False
        if not roots or any(collision_word(e) != WHY_ARM_HIT
                            or 'hand' not in e for e in roots):
            return None
        return True
    if known is not None:
        return known
    if any(w in (WHY_DROP, WHY_LOAD_HIT) for w in why or ()):
        return False
    return None


def partial_fields(success, drops, collisions, collision_events=None,
                   known_why=None, known_empty=None):
    """partial_success, partial_success_why and partial_only_empty_hand_hit
    of one episode.

    collision_events: what was counted, when the caller has it.
    known_why: the words a record already carries, used for its collisions
    when the events are not at hand (a flat row built from another record).
    With neither, a collision reads "object knocked".  known_empty: the
    empty-hand field such a record carries."""
    is_partial = partial(success, drops, collisions)
    why = []
    if is_partial:
        if (drops or 0) > 0:
            why.append(WHY_DROP)
        if (collisions or 0) > 0:
            if collision_events:
                words = [collision_word(e) for e in collision_events]
            else:
                words = [w for w in (known_why or []) if w != WHY_DROP] \
                    or [WHY_KNOCKED]
            for w in (WHY_LOAD_HIT, WHY_ARM_HIT, WHY_KNOCKED):
                if w in words:
                    why.append(w)
            why.extend(w for w in words if w not in why)
    return {'partial_success': is_partial, 'partial_success_why': why,
            EMPTY_HAND_FIELD: only_empty_hand_hits(
                is_partial, drops, collision_events, why, known_empty)}


def with_partial(rec, success=None):
    """The record with the partial fields, derived from its own success (or
    the one given), counts and events when it does not carry them all: a
    record from before 2026-12-01.  A record that has them is returned as
    it is, unless another success is given: then they are taken again under
    it."""
    if success is None and all(k in rec for k in PARTIAL_FIELDS):
        return rec
    out = dict(rec)
    out.update(partial_fields(
        rec.get('success') if success is None else success,
        rec.get('drops'), rec.get('collisions'), rec.get('collision_events'),
        rec.get('partial_success_why'), rec.get(EMPTY_HAND_FIELD)))
    return out


def partial_line(rows, label=None, success='success'):
    """The count line of a summary: "partial success N of M" with the
    episodes that were partial, "of which K only from empty-hand arm hits"
    with those episodes, and how many successes had counts nobody could
    take.  rows: the records; label: a function from a row to what names it
    in the list (its seed by default); success: the row's success key.
    Partial success is taken here under that success from the row's counts,
    events and words, so a summary whose success test is its own, and a
    record from before the field, read the same way."""
    def name(r):
        return str(label(r) if label else r.get('seed'))
    rows = [partial_fields(bool(r.get(success)), r.get('drops'),
                           r.get('collisions'), r.get('collision_events'),
                           r.get('partial_success_why'),
                           r.get(EMPTY_HAND_FIELD)) | {'_row': r}
            for r in rows]
    hit = [r for r in rows if r.get('partial_success') is True]
    unknown = sum(r.get('partial_success') is None for r in rows)
    text = f"partial success {len(hit)} of {len(rows)}"
    if hit:
        text += ': ' + ', '.join(
            f"{name(r['_row'])} ({'; '.join(r['partial_success_why'])})"
            for r in hit)
        empty = [r for r in hit if r[EMPTY_HAND_FIELD] is True]
        text += (f"; of which {len(empty)} only from empty-hand arm hits"
                 + (': ' + ', '.join(name(r['_row']) for r in empty)
                    if empty else ''))
        not_known = sum(r[EMPTY_HAND_FIELD] is None for r in hit)
        if not_known:
            text += (f" ({not_known} not known: whether the hand was empty "
                     f"was not recorded)")
    if unknown:
        text += (f" ({unknown} success(es) not known: drops or collisions "
                 f"not detected)")
    return text


def not_detected(success, why=None, drops_noticed=None,
                 collisions_reported=None):
    """The fields of an episode nothing watched."""
    text = NOT_DETECTED + (f' ({why})' if why else '')
    return {'drops': None, 'collisions': None, 'drop_detector': text,
            'collision_detector': text,
            'clean_success': clean(success, None, None),
            **partial_fields(success, None, None),
            'drop_events': [], 'collision_events': [],
            'drops_noticed': drops_noticed,
            'collisions_reported': collisions_reported,
            'counts_cost_s': None}


def episode_fields(success, counts, integrity_events=None,
                   drops_noticed=None, collisions_reported=None, note=None):
    """The fields of one episode of our pipeline.

    counts: telemetry's run counts (WorldTelemetry.counts(): 'drops' and
    'collisions' as lists of events), or None when telemetry did not watch.
    integrity_events: the monitor's verdicts; a knocked_off_table body that
    telemetry counted neither as knocked nor as dropped adds one collision.
    note: appended to both detector texts (a run that ended early)."""
    if counts is None:
        return not_detected(success, drops_noticed=drops_noticed,
                            collisions_reported=collisions_reported)
    drop_events = list(counts.get('drops') or [])
    collision_events = list(counts.get('collisions') or [])
    seen = ({e.get('object') for e in collision_events}
            | {e.get('object') for e in drop_events})
    for e in integrity_events or []:
        if e.get('kind') == 'knocked_off_table' and e.get('object') not in seen:
            seen.add(e.get('object'))
            collision_events.append({'object': e.get('object'),
                                     'phase': e.get('label'),
                                     'source': 'knocked_off_table'})
    tail = f' ({note})' if note else ''
    return {'drops': len(drop_events), 'collisions': len(collision_events),
            'drop_detector': DROP_DETECTOR + tail,
            'collision_detector': COLLISION_DETECTOR + tail,
            'clean_success': clean(success, len(drop_events),
                                   len(collision_events)),
            **partial_fields(success, len(drop_events),
                             len(collision_events), collision_events),
            'drop_events': drop_events, 'collision_events': collision_events,
            'drops_noticed': drops_noticed,
            'collisions_reported': collisions_reported,
            # the observer's own clock: what its checks cost this run
            'counts_cost_s': counts.get('check_s')}


def with_success(fields, success):
    """The same fields under another success verdict (a harness whose
    success test is its own, such as the bridge's outcome)."""
    out = dict(fields)
    out['clean_success'] = clean(success, out.get('drops'),
                                 out.get('collisions'))
    out.update(partial_fields(success, out.get('drops'),
                              out.get('collisions'),
                              out.get('collision_events'),
                              out.get('partial_success_why'),
                              out.get(EMPTY_HAND_FIELD)))
    return out


def kinematic_arm_fields(success, collisions=None, collision_detector=None):
    """An arm whose carry is kinematic (TAMPURA's): a drop cannot happen.
    Its collisions are what its own execution reports; with no such report
    they are not detected."""
    if collisions is None:
        collision_detector = collision_detector or (
            NOT_DETECTED + ' (their execution reports no collision)')
    return {'drops': 0, 'collisions': collisions,
            'drop_detector': CANNOT_HAPPEN + ' (kinematic carry)',
            'collision_detector': collision_detector or 'their execution',
            'clean_success': clean(success, 0, collisions),
            # no collision count: None for a success ("not known"), since
            # nothing could see a collision; never False there
            **partial_fields(success, 0, collisions),
            'drop_events': [], 'collision_events': [],
            'drops_noticed': None, 'collisions_reported': None,
            'counts_cost_s': None}


def _read_json(path):
    try:
        with open(path, 'r', encoding='utf-8') as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def from_run_dir(run_dir, success=None):
    """The fields of the pipeline run in run_dir.

    From its timing_summary.json when the run wrote one; else from the
    counts file telemetry keeps while it runs (a run killed at the cap, or
    one that crashed: the counts up to its end, and a failure); else not
    detected.  success, when given, replaces the summary's own verdict."""
    summary = _read_json(os.path.join(run_dir, SUMMARY_FILE)) if run_dir else None
    if summary is not None and all(k in summary for k in FIELDS):
        fields = {k: summary.get(k)
                  for k in FIELDS + DETAIL_FIELDS + EXTRA_FIELDS}
        return with_success(fields, summary.get('success') if success is None
                            else success)
    counts = _read_json(os.path.join(run_dir, COUNTS_FILE)) if run_dir else None
    if counts is not None:
        return episode_fields(bool(success), counts,
                              note='the run wrote no summary: counts up to '
                                   'its end')
    return not_detected(bool(success),
                        why='no summary and no counts file')


def from_bridge_episode(episode, save_dir, success):
    """The fields of one bridge episode (our arm on their world) under a
    harness's own success test.

    episode: the driver's bridge_episode.json, which carries the fields, or
    None when the driver wrote none (a kill at the cap, a crash): then from
    the pipeline run the driver kept under <save_dir>/ours (its summary,
    else its counts file: the counts up to the kill)."""
    if episode is not None and all(k in episode for k in FIELDS):
        keys = FIELDS + DETAIL_FIELDS + EXTRA_FIELDS
        return with_success({k: episode.get(k) for k in keys}, success)
    try:
        runs = sorted(n for n in os.listdir(os.path.join(save_dir, 'ours'))
                      if n.startswith('run_'))
    except OSError:
        runs = []
    return from_run_dir(os.path.join(save_dir, 'ours', runs[-1]) if runs
                        else None, success=success)


def of_record(rec, success):
    """A record's five fields and its two partial fields under another
    success test (a harness row built on an episode record that already
    carries the five; the partial words come from the record's events, else
    from the words it carries)."""
    out = with_success({k: rec.get(k) for k in FIELDS + DETAIL_FIELDS
                        + ('partial_success_why', EMPTY_HAND_FIELD)}, success)
    for k in DETAIL_FIELDS:
        del out[k]
    return out


def newest_counts_dir(logs_dir, before):
    """The newest run directory under logs_dir that is not in ``before``
    (names) and holds a counts file, or None: where a run that ended
    without a summary left its counts."""
    best = None
    try:
        names = sorted(os.listdir(logs_dir))
    except OSError:
        return None
    for name in names:
        path = os.path.join(logs_dir, name, COUNTS_FILE)
        if name in before or not name.startswith('run_') \
                or not os.path.isfile(path):
            continue
        mtime = os.path.getmtime(path)
        if best is None or mtime > best[0]:
            best = (mtime, os.path.join(logs_dir, name))
    return best[1] if best else None
