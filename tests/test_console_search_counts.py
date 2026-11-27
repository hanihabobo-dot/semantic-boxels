"""2026-11-27: the console's counts with the arm camera and the look.

The first image of the arm camera leaves regions of the table it did not show.
They stand among the hidden regions, so the opening sentence counted them as
"spaces hidden behind" the objects, and a look that saw some of them without
the target left the summary at "0 spaces searched": the look takes a region it
has seen off the list the summary's count is made from.

Now the opening sentence tells the two apart, and the regions looks saw
without the target count as searched, in the summary and in the counts the
page's status line is made from.  A run with the fixed camera and the sense
says what it said before, word for word.

Each test drives the real console in a process of its own (it takes the
process's file descriptors over) with a captured console, and reads the
snapshots it took.  Words only: no pipeline, no window."""
import json
import os
import re
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parent.parent

_FEED = r'''
import json, sys
from console import console_ui

out_path, debug_path, mode = sys.argv[1], sys.argv[2], sys.argv[3]
c = console_ui.install(debug_path)
console_ui.header(scene='random-pairs seed 2', goal='holding orange_object', switches='m8 on')
seen = {}
if mode in ('arm', 'arm_only'):
    c.narration('  [eye] 15 unseen regions: the part of the table the first image does not show')
shadows = {'arm': 17, 'arm_only': 15, 'fixed': 2}[mode]
c.narration('  32 boxels, %d shadows, 2 occluders' % shadows)
seen['scene'] = console_ui.page_snapshot()
if mode == 'arm':
    # one look sees three regions without the target (one of them told twice)
    for region in ('unseen_012', 'unseen_004', 'unseen_009', 'unseen_012'):
        console_ui.on_ledger_event('belief', {'region': region, 'op': 'status',
                                              'status': 'not_here',
                                              'channel': 'planned_look_render'})
# a sense's region, a sweep's region and a found region are no look's
console_ui.on_ledger_event('belief', {'region': 'shadow_of_red_object', 'op': 'status',
                                      'status': 'not_here', 'channel': 'planned_sense_render'})
console_ui.on_ledger_event('belief', {'region': 'shadow_of_green_object', 'op': 'status',
                                      'status': 'not_here', 'channel': 'sweep_render'})
console_ui.on_ledger_event('belief', {'region': 'unseen_001', 'op': 'remove',
                                      'status': None, 'channel': 'planned_look_render'})
seen['looked'] = console_ui.page_snapshot()
searched = {'arm': 0, 'arm_only': 0, 'fixed': 1}[mode]
for line in ('SUCCESS!', '  Target: orange_object', '  Found in: None',
             '  Plans executed: 3', '  Shadows searched: %d' % searched):
    c.narration(line)
console_ui.summary(success=True, plan_count=3, plan_times=[1.0, 1.0, 1.0], total_plan_time=3.0)
seen['all'] = console_ui.page_snapshot()
with open(out_path, 'w', encoding='utf-8') as f:
    json.dump(seen, f)
console_ui.uninstall()
'''


def _fed(tmp_path, mode):
    out, debug = tmp_path / 'seen.json', tmp_path / 'console_debug.log'
    env = dict(os.environ, LANG='C.UTF-8', LC_ALL='C.UTF-8', PYTHONPATH=str(REPO))
    done = subprocess.run([sys.executable, '-c', _FEED, str(out), str(debug), mode], cwd=str(REPO),
                          env=env, capture_output=True, text=True, timeout=120)
    assert done.returncode == 0, done.stderr[-2000:]
    return json.loads(out.read_text(encoding='utf-8'))


def _texts(snapshot):
    return [''.join(text for text, _ in row[1]) for row in snapshot['lines']]


def _line(snapshot, word):
    found = [t for t in _texts(snapshot) if word in t]
    assert len(found) == 1, (word, _texts(snapshot))
    return found[0]


@pytest.mark.skipif(os.name == 'nt', reason='the console takes the file descriptors over: WSL')
def test_the_arm_cameras_opening_sentence_tells_hidden_spaces_from_regions_not_yet_seen(tmp_path):
    seen = _fed(tmp_path, 'arm')
    assert _line(seen['scene'], 'I see').endswith(
        'I see 2 objects on the table, 2 spaces hidden behind them and 15 regions not yet seen.')
    # the line that carries the number of unseen regions is no line of the console
    assert not [t for t in _texts(seen['all']) if 'unseen' in t]


@pytest.mark.skipif(os.name == 'nt', reason='the console takes the file descriptors over: WSL')
def test_with_nothing_hidden_behind_an_object_only_the_regions_are_named(tmp_path):
    seen = _fed(tmp_path, 'arm_only')
    assert _line(seen['scene'], 'I see').endswith(
        'I see 2 objects on the table and 15 regions not yet seen.')


@pytest.mark.skipif(os.name == 'nt', reason='the console takes the file descriptors over: WSL')
def test_regions_a_look_saw_without_the_target_count_as_searched(tmp_path):
    seen = _fed(tmp_path, 'arm')
    # the counts the page's status line is made from: none before a look, three after (each
    # region once; a sense's, a sweep's and a removal row are not counted)
    assert 'searched' not in seen['scene']['counts']
    assert seen['looked']['counts']['searched'] == 3
    summary = _line(seen['all'], 'searched')
    assert re.search(r'(^|\W)3 spaces searched \S+ 3 plans', summary), summary


@pytest.mark.skipif(os.name == 'nt', reason='the console takes the file descriptors over: WSL')
def test_the_fixed_camera_and_the_sense_say_what_they_said(tmp_path):
    seen = _fed(tmp_path, 'fixed')
    assert _line(seen['scene'], 'I see').endswith(
        'I see 2 objects on the table and 2 spaces hidden behind them.')
    assert 'searched' not in seen['looked']['counts'] and 'searched' not in seen['all']['counts']
    assert set(seen['all']['counts']) == {'plans', 'plans_found', 'dispatched', 'completed',
                                          'failed', 'holding', 'unknown'}
    summary = _line(seen['all'], 'searched')
    assert re.search(r'(^|\W)1 space searched \S+ 3 plans', summary), summary


def test_the_page_names_the_searched_spaces_before_the_unchecked_ones():
    """The page's status line: plans, steps, what is held, spaces searched,
    spaces unchecked (the page's own script, read as text)."""
    page = (REPO / 'console' / 'gui_page.py').read_text(encoding='utf-8')
    searched = page.index("if (k.searched) bits.push(plural(k.searched, 'space') + ' searched');")
    assert page.index("if (k.holding)") < searched < page.index("if (k.unknown != null)")
