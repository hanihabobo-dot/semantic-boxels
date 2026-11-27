"""2026-11-27: "just report when the shadow changes."  A run with the page
beside our own window tells every change of its registry's shadow boxels
(console/shadow_report.py): when (the plan and the step, the run time), after
which action (the integrity check among them) and how much for each caster.
One line in the run log for each change, the last ones on the page.

Display and logging only: the report reads the registry and run_logger's
open step, writes to neither, and is not even loaded in a run without a page.
No test here opens a window or a browser: the page's server is asked over its
own socket."""
import http.client
import json
import logging
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from console import gui_page
from console import page_boxels
from console import run_logger
from console import shadow_report
from console import visualization
from world import boxel_data
from world.boxel_data import BoxelData, BoxelRegistry, BoxelType

REPO = Path(__file__).resolve().parent.parent


@pytest.fixture
def page():
    assert gui_page.active() is None and boxel_data._watcher is None
    started = gui_page.start(console=None, port=0, token='tok')
    yield started
    gui_page.stop()
    assert boxel_data._watcher is None and run_logger._step_watcher is None
    assert run_logger._run_end_watcher is None
    boxel_data.watch(None)


@pytest.fixture
def lines(caplog):
    """The lines the report writes to the log, as they come."""
    caplog.set_level(logging.INFO, logger='shadows')
    return lambda: [r.getMessage() for r in caplog.records if r.name == 'shadows']


@pytest.fixture
def step():
    """Opens a step as the dispatcher does (no ledger is open: nothing is
    written); every step is closed again at the end."""
    def begin(plan, number, action):
        run_logger.dispatch_begin(plan, number, action, [])
    run_logger.dispatch_end('ok')         # a step another test left open
    yield begin
    run_logger.dispatch_end('ok')


def _served(page):
    conn = http.client.HTTPConnection('127.0.0.1', page.port, timeout=10)
    try:
        conn.request('GET', '/boxels')
        answer = conn.getresponse()
        assert answer.status == 200
        return json.loads(answer.read())
    finally:
        conn.close()


def _box(boxel_id, kind, lo, hi, **more):
    return BoxelData(id=boxel_id, boxel_type=kind, min_corner=np.array(lo, dtype=float),
                     max_corner=np.array(hi, dtype=float), **more)


def _registry():
    """Two occluders, the shadow of the red one in two parts, the green one's in one."""
    reg = BoxelRegistry()
    reg.add_boxel(_box('red_object', BoxelType.OBJECT, [0.10, 0.00, 0.325], [0.16, 0.06, 0.46],
                       object_name='red_object', is_occluder=True))
    reg.add_boxel(_box('green_object', BoxelType.OBJECT, [0.30, -0.20, 0.325], [0.35, -0.15, 0.45],
                       object_name='green_object', is_occluder=True))
    reg.add_boxel(_box('shadow_of_red_object__00', BoxelType.SHADOW, [0.10, 0.06, 0.325], [0.20, 0.26, 0.425],
                       created_by_object='red_object'))                       # 2 l
    reg.add_boxel(_box('shadow_of_red_object__01', BoxelType.SHADOW, [0.10, 0.26, 0.325], [0.30, 0.46, 0.425],
                       created_by_object='red_object'))                       # 4 l
    reg.add_boxel(_box('shadow_of_green_object', BoxelType.SHADOW, [0.30, -0.15, 0.325], [0.40, 0.15, 0.425],
                       created_by_object='green_object'))                     # 3 l
    reg.add_boxel(_box('', BoxelType.FREE_SPACE, [-0.10, -0.40, 0.325], [0.10, 0.00, 0.575]))
    return reg


# ---------------------------------------------------------------------------
# what is told
# ---------------------------------------------------------------------------

def test_the_shadows_at_the_start_are_the_first_row(lines):
    reg = _registry()
    report = shadow_report.ShadowReport(reg, visualization._label_for_boxel)
    rows = report.page_rows()
    assert len(rows) == 1
    row = rows[0]
    assert (row['n'], row['when'], row['after'], row['plan'], row['step']) == (1, 'the start', 'the first image', None, None)
    assert row['what'] == ('shadow_of_green_object: +1 boxel (0 -> 3.00 l); '
                           'shadow_of_red_object: +2 boxels (0 -> 6.00 l)')
    assert re.fullmatch(r'\d\d:\d\d:\d\d', row['clock']) and row['t'] >= 0
    # the line in the log is the row's own, written at once
    assert lines() == [row['text']]
    assert re.fullmatch(r'change 1 at the start, \d+\.\d s, after the first image: ' + re.escape(row['what']),
                        row['text'])
    # a registry without a shadow has no first row
    empty = BoxelRegistry()
    assert shadow_report.ShadowReport(empty).page_rows() == []
    assert lines() == [row['text']]


def test_a_sense_that_clears_one_shadow_and_shrinks_another_is_one_row_and_one_line(page, lines, step):
    """The changes of one step are one row: the named shadow cleared (the
    registry's own method tells it), another made smaller in place (seen when
    the page looks), and the line is written once the step is over."""
    reg = _registry()
    page_boxels.show_on_page(page, reg)
    report = page.shadow_report
    assert isinstance(report, shadow_report.ShadowReport) and len(lines()) == 1
    step(2, 5, 'sense')
    reg.remove_boxel('shadow_of_green_object')
    part = reg.get_boxel('shadow_of_red_object__01')
    part.max_corner = np.array([0.30, 0.36, 0.425])          # half of it was seen
    page.look_at_boxels()
    rows = report.page_rows()
    assert [r['n'] for r in rows] == [1, 2]
    row = rows[1]
    assert (row['plan'], row['step'], row['action'], row['check']) == (2, 5, 'sense', False)
    assert (row['when'], row['after']) == ('plan 2 step 5', 'sense')
    assert row['what'] == ('shadow_of_green_object: -1 boxel (3.00 -> 0 l); '
                           'shadow_of_red_object: 1 smaller (6.00 -> 4.00 l)')
    assert [(g['name'], g['new'], g['cleared'], g['smaller'], g['changed']) for g in row['groups']] == [
        ('shadow_of_green_object', 0, 1, 0, 0), ('shadow_of_red_object', 0, 0, 1, 0)]
    assert len(lines()) == 1                      # the step is still under way: no line yet
    run_logger.dispatch_end('sense_outcome')
    page.look_at_boxels()                         # the render after the step
    assert lines()[1:] == [row['text']]
    assert re.fullmatch(r'change 2 at plan 2 step 5, \d+\.\d s, after sense: ' + re.escape(row['what']), row['text'])
    # looked at again with nothing changed: no row, no line
    page.look_at_boxels()
    page.boxel_changed('shadow_of_red_object__01')
    assert len(report.page_rows()) == 2 and len(lines()) == 2


def test_a_steps_row_goes_to_the_log_when_the_dispatcher_ends_the_step(page, lines, step):
    """The line of a step's row is written when the dispatcher ends the step
    (run_logger tells the report), not when the next image comes, which may be
    a whole planning call later: its time in the log is the step's.  A shadow
    written in place during the step, which no watcher tells, is read at the
    step's end and told under that step."""
    reg = _registry()
    page_boxels.show_on_page(page, reg)
    report = page.shadow_report
    assert run_logger._step_watcher == report.step_over
    assert run_logger._run_end_watcher == report.close
    step(1, 2, 'look')
    reg.remove_boxel('shadow_of_green_object')
    assert len(lines()) == 1                      # the step is under way: no line yet
    run_logger.dispatch_end('look_outcome')
    assert len(lines()) == 2                      # written here, no image handed over since
    assert lines()[1] == report.page_rows()[1]['text']
    assert re.fullmatch(r'change 2 at plan 1 step 2, \d+\.\d s, after look: '
                        r'shadow_of_green_object: -1 boxel \(3\.00 -> 0 l\)', lines()[1])
    # written in place and told by nobody: read at the step's end, told under that step
    step(1, 3, 'sense')
    part = reg.get_boxel('shadow_of_red_object__01')
    part.max_corner = np.array([0.30, 0.36, 0.425])
    assert len(report.page_rows()) == 2
    run_logger.dispatch_end('sense_outcome')
    row = report.page_rows()[2]
    assert (row['plan'], row['step'], row['action'], row['why']) == (1, 3, 'sense', '')
    assert row['what'] == 'shadow_of_red_object: 1 smaller (6.00 -> 4.00 l)'
    assert lines()[2:] == [row['text']]
    # a step that changes no shadow writes nothing
    step(1, 4, 'move')
    run_logger.dispatch_end('ok')
    page.look_at_boxels()
    assert len(lines()) == 3 and len(report.page_rows()) == 3


def test_the_end_of_a_step_is_told_to_nobody_without_a_page_and_never_reaches_the_run(step):
    """run_logger tells one watcher that a step ends, the step still open.
    Without a page there is none (one test of None), and a watcher that fails
    is the watcher's own matter."""
    assert run_logger._step_watcher is None
    told = []

    def failing():
        told.append(run_logger.current_dispatch())
        raise RuntimeError('a report that fails')

    run_logger.watch_step_end(failing)
    try:
        step(3, 1, 'pick')
        run_logger.dispatch_end('ok')
        assert told == [{'plan': 3, 'step': 1, 'action': 'pick'}]
        assert run_logger.current_dispatch() is None
        run_logger.dispatch_end('ok')             # no step open: nobody is told
        assert len(told) == 1
    finally:
        run_logger.watch_step_end(None)
    assert run_logger._step_watcher is None


def test_a_change_in_the_check_after_an_action_is_told_as_the_checks(page, lines, step):
    """A body seen for the first time in the check after a pick casts its
    shadow there, at a step that is no sense: the row says so."""
    reg = _registry()
    page_boxels.show_on_page(page, reg)

    def register_new_detections():
        reg.add_boxel(_box('blue_object', BoxelType.OBJECT, [0.5, 0.0, 0.325], [0.55, 0.05, 0.425],
                           object_name='blue_object', is_occluder=True))
        reg.add_boxel(_box('', BoxelType.SHADOW, [0.5, 0.05, 0.325], [0.6, 0.25, 0.425],
                           created_by_object='blue_object'))

    def _integrity_after():
        register_new_detections()

    step(1, 2, 'pick')
    reg.remove_boxel('shadow_of_red_object__00')      # the pick's own change (none in the pipeline: for the split)
    _integrity_after()
    rows = page.shadow_report.page_rows()
    assert [(r['when'], r['after'], r['check']) for r in rows[1:]] == [
        ('plan 1 step 2', 'pick', False), ('plan 1 step 2', 'the integrity check after pick', True)]
    assert rows[2]['what'] == 'shadow_of_blue_object: +1 boxel (0 -> 2.00 l)'
    assert rows[2]['why'] == 'a body seen for the first time'
    assert rows[2]['text'].endswith('after the integrity check after pick: shadow_of_blue_object: '
                                    '+1 boxel (0 -> 2.00 l) (a body seen for the first time)')
    # the pick's row was written when the check's change came, the check's when the page closes
    assert lines()[1:] == [rows[1]['text']]
    page.shadow_report.close()
    assert lines()[1:] == [rows[1]['text'], rows[2]['text']]
    page.shadow_report.close()
    assert len(lines()) == 3                          # written once


def test_the_names_the_report_looks_for_are_the_codes_own():
    """The check after an action and the two causes are told by the functions
    under way: a function renamed in the pipeline would silently be told as
    its step alone, so the names are held against the code here."""
    code = ''.join((REPO / f).read_text(encoding='utf-8')
                   for f in ('test_full_pipeline.py', 'acting/execution.py', 'sensing/look_action.py'))
    for name in shadow_report.CHECK_FUNCTIONS + tuple(f for f, _ in shadow_report.WHY_FUNCTIONS):
        assert re.search(r'^def %s\(' % re.escape(name), code, flags=re.M), name
    for channel in shadow_report.WHY_CHANNELS:
        assert re.search(r"provenance(_channel)?\('%s'" % re.escape(channel), code), channel


def test_a_change_between_steps_and_one_undone_within_its_step(page, lines, step):
    reg = _registry()
    page_boxels.show_on_page(page, reg)
    report = page.shadow_report
    # no step is open (a plan is being made)
    reg.remove_boxel('shadow_of_red_object__00')
    row = report.page_rows()[-1]
    assert (row['when'], row['after'], row['plan']) == ('between steps', 'no step', None)
    # taken out and put back within one step: nothing changed, no row and no number used up
    step(3, 1, 'look')
    gone = reg.remove_boxel('shadow_of_green_object')
    assert report.page_rows()[-1]['what'] == 'shadow_of_green_object: -1 boxel (3.00 -> 0 l)'
    reg.add_boxel(gone)
    assert [r['n'] for r in report.page_rows()] == [1, 2]
    reg.remove_boxel('shadow_of_red_object__01')
    assert [r['n'] for r in report.page_rows()] == [1, 2, 3]
    assert report.page_rows()[-1]['after'] == 'look'


def test_regions_without_a_caster_share_one_name():
    """The arm camera's first image leaves regions it did not see, unseen_000
    and so on: they are told as one group."""
    reg = BoxelRegistry()
    for i in range(3):
        reg.add_boxel(_box('unseen_%03d' % i, BoxelType.SHADOW, [0.1 * i, 0.0, 0.325], [0.1 * i + 0.1, 0.1, 0.365]))
    reg.add_boxel(_box('interior_of_cup', BoxelType.SHADOW, [0.40, 0.00, 0.325], [0.45, 0.05, 0.40],
                       created_by_object='cup', region_kind='interior'))
    report = shadow_report.ShadowReport(reg, visualization._label_for_boxel)
    assert report.page_rows()[0]['what'] == 'interior_of_cup: +1 boxel (0 -> 0.19 l); unseen: +3 boxels (0 -> 1.20 l)'
    # the report's own names, used when no label is handed over, are the overlay's
    assert shadow_report.ShadowReport(reg).page_rows()[0]['what'] == report.page_rows()[0]['what']
    for bd in _registry().boxels.values():
        if bd.boxel_type == BoxelType.SHADOW:
            assert shadow_report._own_label(bd) == visualization._label_for_boxel(bd)


def test_the_difference_in_numbers():
    a = {'s1': ('shadow_of_a', (0, 0, 0), (1000, 1000, 1000)),          # 1 l
         's2': ('shadow_of_a', (1000, 0, 0), (3000, 1000, 1000)),       # 2 l
         's3': ('shadow_of_b', (0, 2000, 0), (1000, 3000, 1000))}
    assert shadow_report.difference(a, dict(a)) == []
    b = dict(a)
    del b['s1']
    b['s2'] = ('shadow_of_a', (1000, 0, 0), (2000, 1000, 1000))         # within the old box
    b['s3'] = ('shadow_of_b', (0, 2000, 0), (1000, 3500, 1000))         # grown: changed, not smaller
    b['s4'] = ('shadow_of_c', (0, 0, 0), (500, 1000, 1000))
    got = shadow_report.difference(a, b)
    assert [(g['name'], g['new'], g['cleared'], g['smaller'], g['changed']) for g in got] == [
        ('shadow_of_a', 0, 1, 1, 0), ('shadow_of_b', 0, 0, 0, 1), ('shadow_of_c', 1, 0, 0, 0)]
    assert [(round(g['before'], 6), round(g['after'], 6)) for g in got] == [(3.0, 1.0), (1.0, 1.5), (0.0, 0.5)]
    assert shadow_report.words(got) == ('shadow_of_a: -1 boxel, 1 smaller (3.00 -> 1.00 l); '
                                        'shadow_of_b: 1 changed (1.00 -> 1.50 l); '
                                        'shadow_of_c: +1 boxel (0 -> 0.50 l)')


# ---------------------------------------------------------------------------
# on the page
# ---------------------------------------------------------------------------

def test_the_page_is_given_the_rows_with_the_boxels(page, step):
    reg = _registry()
    # before a registry is followed there is no report and no key for it
    assert page.shadow_report is None and 'shadow_changes' not in _served(page)
    page_boxels.show_on_page(page, reg)
    data = _served(page)
    assert [r['n'] for r in data['shadow_changes']] == [1]
    step(1, 3, 'sense')
    reg.remove_boxel('shadow_of_green_object')
    data = _served(page)
    assert [r['n'] for r in data['shadow_changes']] == [1, 2]
    assert data['shadow_changes'] == json.loads(json.dumps(page.shadow_report.page_rows()))
    assert 'shadow_of_green_object' not in {b['id'] for b in data['boxels']}
    row = data['shadow_changes'][1]
    assert set(row) >= {'n', 'clock', 't', 'plan', 'step', 'action', 'check', 'when', 'after', 'why', 'what', 'text'}
    # no more rows than KEEP are handed over, the newest kept
    for i in range(shadow_report.KEEP + 5):
        run_logger.dispatch_begin(2, i + 1, 'sense', [])
        reg.add_boxel(_box('extra_%03d' % i, BoxelType.SHADOW, [0.6, 0.0, 0.325], [0.7, 0.1, 0.425],
                           created_by_object='red_object'))
    rows = _served(page)['shadow_changes']
    assert len(rows) == shadow_report.KEEP and rows[-1]['n'] == shadow_report.KEEP + 7


def test_the_page_shows_the_last_changes_under_its_boxels_view(page):
    conn = http.client.HTTPConnection('127.0.0.1', page.port, timeout=10)
    try:
        conn.request('GET', '/')
        text = conn.getresponse().read().decode('utf-8')
    finally:
        conn.close()
    assert '<div id="shadowlog"' in text and text.index('<div id="boxnews">') < text.index('<div id="shadowlog"')
    assert 'shadowList(d.shadow_changes || []);' in text and 'function shadowList(rows)' in text
    assert "'boxtip', 'shadowlog']) empty(id);" in text          # a new run starts with an empty list
    # still one request for the boxels: the rows come with them
    assert text.count("'/boxels'") == 1


# ---------------------------------------------------------------------------
# display and logging only
# ---------------------------------------------------------------------------

def test_the_report_reads_the_registry_and_writes_nothing_into_it(page, step):
    reg = _registry()
    before = {i: (b.min_corner.copy(), b.max_corner.copy(), b.boxel_type, b.created_by_object,
                  id(b.min_corner), id(b.max_corner)) for i, b in reg.boxels.items()}
    ids = list(reg.boxels)
    page_boxels.show_on_page(page, reg)
    step(1, 1, 'move')
    for boxel_id in ids + ['no_such_boxel']:
        page.shadow_report.note(boxel_id)
    page.shadow_report.look()
    assert list(reg.boxels) == ids
    for i, b in reg.boxels.items():
        lo, hi, kind, by, lo_id, hi_id = before[i]
        assert np.array_equal(b.min_corner, lo) and np.array_equal(b.max_corner, hi)
        assert (b.boxel_type, b.created_by_object, id(b.min_corner), id(b.max_corner)) == (kind, by, lo_id, hi_id)
    assert run_logger.current_dispatch() == {'plan': 1, 'step': 1, 'action': 'move'}
    assert len(page.shadow_report.page_rows()) == 1          # nothing changed: the start only


def test_a_report_that_fails_never_reaches_the_run(page, lines):
    """No method raises, whatever the registry or the label does, and the
    page goes on showing the boxels."""
    def broken(boxel):
        raise ValueError('no name')

    reg = _registry()
    report = shadow_report.ShadowReport(reg, broken)
    assert report.page_rows() == [] and report.note('shadow_of_green_object') is False
    assert report.look() is False and report.close() is None
    nothing = shadow_report.ShadowReport(object())
    assert nothing.note('x') is False and nothing.look() is False and nothing.page_rows() == []
    # on the page: a report that raises inside leaves the page's own copy up to date
    page_boxels.show_on_page(page, reg)
    page.shadow_report._label = broken
    reg.remove_boxel('shadow_of_green_object')
    page.look_at_boxels()
    assert 'shadow_of_green_object' not in {b['id'] for b in _served(page)['boxels']}
    # something that is no page at all, and a registry that is none (as tests/test_page_boxels.py)
    page_boxels.show_on_page(object(), reg)
    page_boxels.show_on_page(page, object())
    assert page.shadow_report.page_rows() == []


def test_the_lines_go_to_the_log_and_never_to_the_curated_console():
    """The curated console takes ERROR and above from the root logger
    (console_ui._ConsoleHandler, run_logger's _LEVEL_MAP): the report's lines
    are INFO, so they reach the log file and the raw stream only, and no
    console line of a run changes."""
    from console import console_ui
    source = (REPO / 'console' / 'shadow_report.py').read_text(encoding='utf-8')
    assert re.findall(r'_LOG\.(\w+)\(', source) == ['info']
    assert 'print(' not in source and 'console_ui' not in source
    assert console_ui._ConsoleHandler(None).level == logging.ERROR > logging.INFO
    assert run_logger._LEVEL_MAP['smart'] == logging.INFO      # into the raw stream, the debug file


def test_a_run_without_a_page_never_loads_the_report(tmp_path):
    """In a process of its own: the pipeline's stage that would hand the
    registry to a page, run without a page.  The report's module is not even
    imported; with a page it is."""
    code = r'''
import sys, types
sys.path.insert(0, sys.argv[1])
import numpy as np
from world import boxel_data, world_setup
from console import gui_page, page_boxels
from world.boxel_data import BoxelData, BoxelRegistry, BoxelType
st = types.SimpleNamespace(setup=types.SimpleNamespace(all_boxels=[
    BoxelData(id='s', boxel_type=BoxelType.SHADOW, created_by_object='a',
              min_corner=np.zeros(3), max_corner=np.ones(3))], target_name='a'),
                           opts=types.SimpleNamespace(run_logger=None, gui=False,
                                                      draw_boxel_overlays=False, show_free=False))
world_setup.record_initial_detections = lambda env, registry: None      # needs a scene
world_setup.build_registry(st, types.SimpleNamespace(), False)          # writes boxel_data.json here
st.setup.registry.remove_boxel('s')
without = 'console.shadow_report' in sys.modules
page = gui_page.start(console=None, port=0)
page_boxels.show_on_page(page, st.setup.registry)
print([without, 'console.shadow_report' in sys.modules, boxel_data._watcher == page.boxel_changed])
gui_page.stop()
'''
    done = subprocess.run([sys.executable, '-c', code, str(REPO)], cwd=str(tmp_path),
                          capture_output=True, text=True, timeout=300)
    assert done.returncode == 0, done.stderr[-2000:]
    assert done.stdout.strip().splitlines()[-1] == '[False, True, True]'


def test_the_first_answer_the_page_can_give_already_has_the_starts_row(page, monkeypatch):
    # A /boxels answer asked the moment the page follows the registry is kept for
    # that version (gui_page.Page.boxels); with the report made after, the run of
    # 27 Nov (seed 0) showed no list for 25 s, until the first change.
    first = []
    follow = page.follow_boxels

    def follow_then_answer(*args, **kwargs):
        follow(*args, **kwargs)
        first.append(json.loads(page.boxels()))

    monkeypatch.setattr(page, 'follow_boxels', follow_then_answer)
    page_boxels.show_on_page(page, _registry())
    assert [r['when'] for r in first[0]['shadow_changes']] == ['the start']
    assert [r['when'] for r in _served(page)['shadow_changes']] == ['the start']


def test_a_row_left_open_by_a_step_that_raised_reaches_the_run_log(tmp_path):
    """The run log closes its handlers before the page lingers at the
    process's end, so the report's open row is written when the log closes:
    RunLogger.close() tells the watcher first, and a line logged there is in
    the log file."""
    import logging
    from console import run_logger
    logger = run_logger.RunLogger(verbosity='quiet', log_dir=str(tmp_path / 'logs'))
    told = []

    def last_row():
        told.append(1)
        logging.getLogger('shadows').info('change 9 at the end: the open row')
    run_logger.watch_run_end(last_row)
    try:
        logger.close()
    finally:
        run_logger.watch_run_end(None)
    assert told == [1] and run_logger._run_end_watcher is None
    assert 'change 9 at the end: the open row' in open(logger.log_path, encoding='utf-8').read()
