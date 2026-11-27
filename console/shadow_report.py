"""
Every change of the shadow boxels, told (2026-11-27: "just report when the
shadow changes").  Display and logging only.

A run with the page beside our own window (--gui-page on) keeps a list of the
changes of its registry's shadow boxels: when (the plan and the step under
way, the run time), after which action (sense, look, move, pick, place, the
integrity check after one of them), and how much (boxels new, cleared and made
smaller for each caster, with the volume before and after).  Each change is
one line in the run log (logger 'shadows', INFO: the log file and the raw
stream, never the curated console), and the page shows the last ones under its
boxels view (/boxels, shadow_changes).

Nothing here runs in a run without a page: page_boxels.show_on_page makes the
report and hands it to the page.  Nothing here calls PyBullet, and nothing it
reads is written to: the registry's boxels, and run_logger's open step and
observation channel, asked for by name only as gui_page does.  The page tells
it the id of a changed boxel (Page.boxel_changed, boxel_data's watcher) and
lets it look at the whole registry where a render is handed over
(Page.look_at_boxels), so a shadow written in place is seen too.  No method
here raises.

The changes of one step with one cause are one row: the difference between
the shadows before its first change and after its last.  A row is written to
the log once it is over: when the dispatcher ends the row's step (run_logger
tells the report, step_over), so the line's time in the log is the step's;
for a row outside a step, when a change with another step or cause comes,
when the page looks and the step is no longer the row's, or when the page
closes.
"""
import logging
import re
import sys
import time

KEEP = 40                  # the rows kept for the page
_LOG = logging.getLogger('shadows')

# The check after a move, a pick, a place or a stack (test_full_pipeline.py and
# acting/execution.py): a change made while one of these is under way is told
# as the integrity check's.  tests/test_shadow_report.py holds the names
# against the code.
CHECK_FUNCTIONS = ('_integrity_after', 'world_integrity_check')
# Why a shadow changed, where the code says so: a function under way (the
# first that is), else run_logger's observation channel.
WHY_FUNCTIONS = (('register_new_detections', 'a body seen for the first time'),
                 ('retire_lost_objects', 'its caster is gone'))
WHY_CHANNELS = {'lost_caster_render': 'its caster is gone',
                'superseded_unrendered': 'its caster was found again',
                'suspension_over': 'offered again after a wait'}


def _own_label(boxel):
    """The overlay's label of a shadow (visualization._label_for_boxel), for a
    report made without it."""
    by = getattr(boxel, 'created_by_object', None)
    if by and getattr(boxel, 'region_kind', 'lateral') != 'interior':
        return 'shadow_of_%s' % by
    return boxel.id


def _litres(v):
    if v < 0.0005:
        return '0'
    return ('%.2f' if v < 10 else '%.1f') % v


def _volume(entry):
    lo, hi = entry[1], entry[2]
    return max(0, hi[0] - lo[0]) * max(0, hi[1] - lo[1]) * max(0, hi[2] - lo[2]) * 1e-9     # litres


def difference(before, after):
    """What changed between two sets of shadows (id -> (caster's name, low
    corner, high corner), the corners in tenths of a millimetre), for each
    caster in the order of its name: boxels new, cleared, made smaller (the
    new box lies within the old one) and changed otherwise, and the volume of
    all its boxels before and after, in litres.  [] when nothing changed."""
    groups = {}

    def group(name):
        return groups.setdefault(name, {'name': name, 'new': 0, 'cleared': 0, 'smaller': 0,
                                        'changed': 0, 'before': 0.0, 'after': 0.0})

    touched = set()
    for boxel_id, entry in before.items():
        group(entry[0])['before'] += _volume(entry)
        now = after.get(boxel_id)
        if now is None:
            group(entry[0])['cleared'] += 1
            touched.add(entry[0])
    for boxel_id, entry in after.items():
        group(entry[0])['after'] += _volume(entry)
        was = before.get(boxel_id)
        if was is None:
            group(entry[0])['new'] += 1
            touched.add(entry[0])
        elif was != entry:
            within = all(entry[1][k] >= was[1][k] and entry[2][k] <= was[2][k] for k in range(3))
            group(entry[0])['smaller' if within and was[0] == entry[0] else 'changed'] += 1
            touched.add(entry[0])
            touched.add(was[0])
    return [groups[name] for name in sorted(touched)]


def words(groups):
    """The difference as words: 'shadow_of_x: -1 boxel (3.34 -> 0 l); ...'."""
    out = []
    for g in groups:
        bits = []
        if g['new']:
            bits.append('+%d boxel%s' % (g['new'], '' if g['new'] == 1 else 's'))
        if g['cleared']:
            bits.append('-%d boxel%s' % (g['cleared'], '' if g['cleared'] == 1 else 's'))
        if g['smaller']:
            bits.append('%d smaller' % g['smaller'])
        if g['changed']:
            bits.append('%d changed' % g['changed'])
        out.append('%s: %s (%s -> %s l)' % (g['name'], ', '.join(bits), _litres(g['before']),
                                            _litres(g['after'])))
    return '; '.join(out)


class ShadowReport:
    def __init__(self, registry, label=None):
        """`registry`: anything with a dict `boxels`, id -> boxel.
        `label(boxel)`: the name a shadow is shown under (the overlay's own,
        visualization._label_for_boxel); the shadows of one caster share it."""
        self._registry = registry
        self._label = label or _own_label
        self._t0 = time.perf_counter()
        self._now = {}             # shadow id -> (caster's name, low corner, high corner)
        self._open = None          # the row under way: its key, the shadows before it, its words
        self._rows = ()            # the rows for the page, the oldest first; never written into
        self._count = 0
        try:
            first = self._read()
            if first:
                self._change(first, start=True)
                self._close()
        except Exception:
            pass

    # ----- told and asked by the page, on the run's thread ---------------------------------

    def note(self, boxel_id):
        """The boxel of this id may have changed.  True when a shadow did."""
        try:
            boxel = self._registry.boxels.get(boxel_id)
            entry = self._entry(boxel) if boxel is not None else None
            if entry == self._now.get(boxel_id):
                return False
            now = dict(self._now)
            if entry is None:
                del now[boxel_id]
            else:
                now[boxel_id] = entry
            self._change(now)
            return True
        except Exception:
            return False

    def look(self):
        """The whole registry read once more (a shadow written in place, an
        entry taken out of the dict), and a row whose step is over written to
        the log.  True when a shadow changed."""
        try:
            now = self._read()
            if now != self._now:
                self._change(now, late=True)
                return True
            if self._open is not None and self._open['key'] != self._context()['key']:
                self._close()
        except Exception:
            pass
        return False

    def step_over(self):
        """The dispatcher ends a step (run_logger.watch_step_end, the step
        still open): the registry read once more, so that a shadow written in
        place during the step is told under it, and the step's row written to
        the log now, at the step's own time."""
        try:
            now = self._read()
            if now != self._now:
                self._change(now)
            self._close()
        except Exception:
            pass

    def close(self):
        """The row under way, if any, written to the log (the page closes, the
        run ends)."""
        try:
            self._close()
        except Exception:
            pass

    def page_rows(self):
        """The last rows as plain values, the oldest first (asked by the page's
        server thread: the tuple is replaced, never written into)."""
        return list(self._rows[-KEEP:])

    # ----- inside -------------------------------------------------------------------------

    def _entry(self, boxel):
        """A shadow boxel as the report holds it, None for any other boxel:
        its caster's name and its corners in tenths of a millimetre, whole
        numbers (as the page holds them: a move of less is no change)."""
        if getattr(boxel.boxel_type, 'value', None) != 'shadow':
            return None
        name = str(self._label(boxel))
        if not getattr(boxel, 'created_by_object', None):
            name = re.sub(r'_+\d+$', '', name) or name        # unseen_003 is one of 'unseen'
        lo, hi = boxel.min_corner, boxel.max_corner
        return (name,
                (int(round(float(lo[0]) * 1e4)), int(round(float(lo[1]) * 1e4)), int(round(float(lo[2]) * 1e4))),
                (int(round(float(hi[0]) * 1e4)), int(round(float(hi[1]) * 1e4)), int(round(float(hi[2]) * 1e4))))

    def _read(self):
        now = {}
        for boxel_id, boxel in list(self._registry.boxels.items()):
            try:
                entry = self._entry(boxel)
            except Exception:
                entry = self._now.get(boxel_id)       # not readable now: as it was, never "cleared"
            if entry is not None:
                now[boxel_id] = entry
        return now

    def _context(self, start=False):
        """The step under way and the cause, read only: run_logger's open
        dispatch (plan, step, action) and observation channel, the run time,
        and whether the check after an action is under way."""
        plan = step = action = channel = None
        t = time.perf_counter() - self._t0
        rl = sys.modules.get('console.run_logger')
        if rl is not None:
            try:
                d = rl.current_dispatch()
                if d:
                    plan, step, action = d.get('plan'), d.get('step'), d.get('action')
                stack = getattr(rl, '_provenance', None)
                if stack:
                    channel = stack[-1].get('channel')
                t0 = getattr(rl, '_ledger_t0', None)
                if t0 is not None:
                    t = time.perf_counter() - t0
            except Exception:
                pass
        check, why = False, ''
        frame, depth = sys._getframe(1), 0
        while frame is not None and depth < 80:
            name = frame.f_code.co_name
            if name in CHECK_FUNCTIONS:
                check = True
            elif not why:
                for function, text in WHY_FUNCTIONS:
                    if name == function:
                        why = text
            frame, depth = frame.f_back, depth + 1
        why = why or WHY_CHANNELS.get(channel, '')
        action = None if action is None else str(action)
        if start:
            when, after = 'the start', 'the first image'
        elif step is not None:
            when = 'plan %s step %s' % (plan, step)
            after = ('the integrity check after %s' % action) if check else str(action)
        else:
            when, after = 'between steps', ('the integrity check' if check else 'no step')
        return {'key': ('start',) if start else (plan, step, action, check), 'plan': plan, 'step': step,
                'action': action, 'check': check, 'channel': channel, 'why': why, 'when': when,
                'after': after, 't': round(t, 1), 'clock': time.strftime('%H:%M:%S')}

    def _change(self, now, start=False, late=False):
        """The shadows are `now` from here on: the difference goes into the row
        under way when the step and the cause are its own, else into a new row."""
        ctx = self._context(start)
        if self._open is not None and self._open['key'] != ctx['key']:
            self._close()
        if self._open is None:
            self._count += 1
            self._open = {'key': ctx['key'], 'before': self._now, 'ctx': ctx, 'n': self._count,
                          'late': late, 'shown': False}
        self._now = now
        row_open = self._open
        groups = difference(row_open['before'], now)
        rows = self._rows[:-1] if row_open['shown'] else self._rows
        if not groups:                  # the step undid its own change: no row
            self._rows, self._open = rows, None
            self._count -= 1
            return
        c = row_open['ctx']
        why = c['why'] or ('seen at the next image' if row_open['late'] and not start else '')
        what = words(groups)
        text = 'change %d at %s, %.1f s, after %s: %s%s' % (
            row_open['n'], c['when'], c['t'], c['after'], what, ' (%s)' % why if why else '')
        row = {'n': row_open['n'], 'clock': c['clock'], 't': c['t'], 'plan': c['plan'], 'step': c['step'],
               'action': c['action'], 'check': c['check'], 'channel': c['channel'], 'when': c['when'],
               'after': c['after'], 'why': why, 'what': what, 'groups': groups, 'text': text}
        row_open['shown'], row_open['text'] = True, text
        self._rows = (rows + (row,))[-KEEP:]

    def _close(self):
        row_open, self._open = self._open, None
        if row_open is not None and row_open.get('text'):
            _LOG.info(row_open['text'])
