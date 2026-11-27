"""2026-11-27: a window run of the bridge has the page beside its window when
it is asked for (--gui-page on; bridge_page.py), as a window run of our own
pipeline has.  The rule: the page only when asked, nothing of it otherwise,
and in no record of the episode.

No test here opens a window.  The page's start is stood in for, except in
one test, which starts the real server on a free port of 127.0.0.1 and ends
it; and where the driver's main() cannot run in a unit test (a whole TAMPURA
world) its lines are pinned as written, as in test_gui_panes.py."""
import ast
import json
import os
import subprocess
import sys
import types
import urllib.request

import numpy as np
import pybullet as p
import pybullet_data
from pybullet_utils import bullet_client

from console import console_ui, gui_page, page_boxels
from tampura_bridge import bridge_page
from world import boxel_env

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def _tree(*parts):
    with open(os.path.join(REPO, *parts), encoding='utf-8') as f:
        return ast.parse(f.read())


def _calls_in(node, text):
    return [n for n in ast.walk(node)
            if isinstance(n, ast.Call) and ast.unparse(n.func) == text]


def _main_of_the_driver():
    tree = _tree('tampura_bridge', 'run_bridge_on_finddice.py')
    (main,) = [n for n in tree.body
               if isinstance(n, ast.FunctionDef) and n.name == 'main']
    return tree, main


def _no_start(monkeypatch):
    def start(*args, **kwargs):
        raise AssertionError('the page was started')
    monkeypatch.setattr(gui_page, 'start', start)


# ----- start ---------------------------------------------------------------

def test_a_run_that_does_not_ask_starts_nothing_and_says_nothing(monkeypatch, capsys):
    _no_start(monkeypatch)
    assert bridge_page.start(False, True) is None
    assert bridge_page.start(False, False) is None
    assert capsys.readouterr().out == ''


def test_a_run_that_does_not_ask_loads_nothing_of_the_page():
    """In a process of its own: the module, a start that is not asked for and
    an env without the window leave the page's module and the console's
    unloaded."""
    code = ("import sys\n"
            "from tampura_bridge import bridge_page\n"
            "assert bridge_page.start(False, True) is None\n"
            "assert bridge_page.page_for(False) is None\n"
            "loaded = [m for m in ('console.gui_page', 'console.console_ui', 'pybullet')\n"
            "          if m in sys.modules]\n"
            "assert not loaded, loaded\n")
    done = subprocess.run([sys.executable, '-c', code], cwd=REPO,
                          capture_output=True, text=True)
    assert done.returncode == 0, done.stderr


def test_asked_for_without_the_window_there_is_no_page_and_one_line_says_so(monkeypatch, capsys):
    _no_start(monkeypatch)
    monkeypatch.setattr(console_ui, 'installed', lambda: False)
    assert bridge_page.start(True, False) is None
    assert capsys.readouterr().out.splitlines() == [
        '--gui-page on is ignored without the GUI (--vis 0): no page']


def test_asked_for_with_the_window_the_page_is_started_once_with_the_console(monkeypatch, capsys):
    started = []
    page = types.SimpleNamespace(url='http://localhost:8765/')

    def start(*args, **kwargs):
        started.append((args, kwargs))
        return page
    monkeypatch.setattr(gui_page, 'start', start)
    monkeypatch.setattr(console_ui, 'installed', lambda: False)
    assert bridge_page.start(True, True) is page
    assert started == [((), {'console': console_ui})]
    # the line our own run prints, so that a reader finds the address the same way
    assert capsys.readouterr().out.splitlines() == [
        'the page of this run: http://localhost:8765/']


def test_the_line_goes_to_the_console_when_one_is_installed(monkeypatch, capsys):
    said = []
    monkeypatch.setattr(gui_page, 'start',
                        lambda **kwargs: types.SimpleNamespace(url='http://localhost:8770/'))
    monkeypatch.setattr(console_ui, 'installed', lambda: True)
    monkeypatch.setattr(console_ui, 'startup', said.append)
    bridge_page.start(True, True)
    assert said == ['the page of this run: http://localhost:8770/']
    assert capsys.readouterr().out == ''


def test_no_free_port_gives_no_page_and_the_window_keeps_its_panes(monkeypatch, capsys):
    monkeypatch.setattr(gui_page, 'start', lambda **kwargs: None)
    monkeypatch.setattr(gui_page, 'last_error', OSError(98, 'Address already in use'))
    monkeypatch.setattr(console_ui, 'installed', lambda: False)
    assert bridge_page.start(True, True) is None
    (line,) = capsys.readouterr().out.splitlines()
    assert line.startswith('--gui-page on: no page, no free port for it (')
    assert line.endswith('the window keeps its camera panes')


def test_the_real_page_answers_with_the_launchers_word_and_port(monkeypatch, capsys):
    """The start as the driver makes it, with the real server: the launcher's
    word and port reach the page through gui_page.start itself (port 0: any
    free one), the env's page is that page, and /state gives the word back."""
    monkeypatch.setenv('SB_GUI_PAGE_PORT', '0')
    monkeypatch.setenv('SB_GUI_PAGE_TOKEN', 'the-word-of-this-test')
    monkeypatch.setattr(console_ui, 'installed', lambda: False)
    assert gui_page.active() is None
    page = bridge_page.start(True, True)
    try:
        assert page is not None and gui_page.active() is page
        assert bridge_page.page_for(True) is page and bridge_page.page_for(False) is None
        assert capsys.readouterr().out.splitlines() == [f'the page of this run: {page.url}']
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        with opener.open(f'http://127.0.0.1:{page.port}/state', timeout=5) as reply:
            state = json.load(reply)
        assert state['run']['token'] == 'the-word-of-this-test'
        assert state['run']['pid'] == os.getpid() and state['run']['port'] == page.port
        assert state['camera'] is None and state['boxels'] is None
    finally:
        gui_page.stop()
    assert gui_page.active() is None


# ----- the env's page ----------------------------------------------------------

def test_the_env_gets_the_started_page_only_with_the_window(monkeypatch):
    page = object()
    monkeypatch.setattr(gui_page, '_page', page)
    assert bridge_page.page_for(True) is page
    assert bridge_page.page_for(False) is None
    monkeypatch.setattr(gui_page, '_page', None)
    assert bridge_page.page_for(True) is None


def test_our_env_over_their_world_takes_the_page_after_its_own_set_up():
    """TampuraWorldEnv.__init__ sets _page from bridge_page.page_for(gui),
    after BoxelTestEnv's own __init__ (which leaves an adopted env without a
    page) and in one place."""
    tree = _tree('tampura_bridge', 'env_adapter.py')
    (cls,) = [n for n in tree.body
              if isinstance(n, ast.ClassDef) and n.name == 'TampuraWorldEnv']
    (init,) = [n for n in cls.body
               if isinstance(n, ast.FunctionDef) and n.name == '__init__']
    sets = [n for n in ast.walk(tree) if isinstance(n, ast.Assign)
            and [ast.unparse(t) for t in n.targets] == ['self._page']]
    assert [ast.unparse(n.value) for n in sets] == ['bridge_page.page_for(gui)']
    assert sets[0] in init.body
    (parent,) = [n for n in ast.walk(init) if isinstance(n, ast.Call)
                 and ast.unparse(n.func) == 'super().__init__']
    assert parent.lineno < sets[0].lineno


def test_the_end_of_a_page_run_leaves_their_window_client_connected(monkeypatch):
    """Our env over their world closes the plan twin and nothing else, with
    the page as without it (tests/test_page_close.py has our own window)."""
    from tampura_bridge.env_adapter import TampuraWorldEnv
    for page in (None, object()):
        env = TampuraWorldEnv.__new__(TampuraWorldEnv)
        env.client_id, env.plan_client_id = 7, 8
        env._adopted = True
        env._page = page
        gone = []
        monkeypatch.setattr(boxel_env.p, 'disconnect', lambda cid: gone.append(cid))
        env.close()
        assert gone == [8]


def test_no_file_of_the_bridge_disconnects_a_client_and_the_driver_ends_with_finish():
    """The window's client is left to the process's end: no file of the
    bridge calls a disconnect, and the driver's last statement hands main()'s
    code to console_ui.finish, which ends the process without the
    interpreter's teardown."""
    folder = os.path.join(REPO, 'tampura_bridge')
    for name in sorted(os.listdir(folder)):
        if not name.endswith('.py'):
            continue
        calls = [n for n in ast.walk(_tree('tampura_bridge', name))
                 if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
                 and n.func.attr == 'disconnect']
        assert not calls, name
    tree, _ = _main_of_the_driver()
    last = tree.body[-1]
    assert isinstance(last, ast.If) and ast.unparse(last.test) == "__name__ == '__main__'"
    assert [ast.unparse(s) for s in last.body] == ['console_ui.finish(main())']


def test_the_page_draws_their_robot_where_it_stands():
    """Display only: their robot's base is at the origin, ours at
    _ROBOT_BASE_XY; the page's ground takes the env's own word for it, and
    our own scene's value stays as it is for everything else."""
    from tampura_bridge.env_adapter import TampuraWorldEnv
    assert TampuraWorldEnv.PAGE_ROBOT_BASE_XY == (0.0, 0.0)
    assert TampuraWorldEnv._ROBOT_BASE_XY == boxel_env.BoxelTestEnv._ROBOT_BASE_XY
    assert not hasattr(boxel_env.BoxelTestEnv, 'PAGE_ROBOT_BASE_XY')
    theirs = types.SimpleNamespace(table_x_range=(0.2, 0.8), table_y_range=(-0.4, 0.4),
                                   table_surface_height=0.0, _ROBOT_BASE_XY=(-0.4, 0.0),
                                   PAGE_ROBOT_BASE_XY=(0.0, 0.0))
    assert page_boxels.ground_for_page(theirs)['robot'] == [0.0, 0.0, 0.0]
    ours = types.SimpleNamespace(table_x_range=(0.2, 0.8), table_y_range=(-0.4, 0.4),
                                 table_surface_height=0.3, _ROBOT_BASE_XY=(-0.4, 0.0))
    assert page_boxels.ground_for_page(ours)['robot'] == [-0.4, 0.0, 0.0]


# ----- their window ------------------------------------------------------------

class _Window:
    """In place of their BulletClient: it keeps what is asked of it, and
    anything but a window flag is an error."""

    def __init__(self, fails=False):
        self.asked = []
        self.fails = fails

    def configureDebugVisualizer(self, flag, value):
        self.asked.append((flag, value))
        if self.fails:
            raise RuntimeError('Not connected to physics server.')

    def __getattr__(self, name):
        raise AssertionError(f"window() asked the client for {name}")


def test_with_the_page_their_window_keeps_the_panel_off_and_the_client_is_kept(capsys):
    window = _Window()
    try:
        bridge_page.window(window)
        assert window.asked == [(p.COV_ENABLE_GUI, 0)]
        assert any(kept is window for kept in bridge_page._kept)
        assert capsys.readouterr().out == ''
    finally:
        bridge_page._kept[:] = [k for k in bridge_page._kept if k is not window]


def test_a_window_that_takes_no_flag_is_reported_and_never_breaks_the_run(capsys):
    window = _Window(fails=True)
    try:
        bridge_page.window(window)
        (line,) = capsys.readouterr().out.splitlines()
        assert line.startswith("bridge_page: PyBullet's panels were not put away (RuntimeError")
    finally:
        bridge_page._kept[:] = [k for k in bridge_page._kept if k is not window]


def test_a_real_client_takes_the_call_and_the_world_and_the_image_stay(capsys):
    """Through a real BulletClient, as the driver calls it (a DIRECT client:
    no window here; what a window's client renders with the page on and off
    is the screen check's finding)."""
    bc = bullet_client.BulletClient(connection_mode=p.DIRECT)
    try:
        bc.setAdditionalSearchPath(pybullet_data.getDataPath())
        bc.loadURDF('plane.urdf')
        robot = bc.loadURDF('franka_panda/panda.urdf', [0, 0, 0], useFixedBase=True)
        cube = bc.loadURDF('cube_small.urdf', [0.5, 0.0, 0.05])
        view = p.computeViewMatrix([0.18, 0.05, 0.59], [0.5, 0, 0], [0, 0, 1])
        proj = p.computeProjectionMatrixFOV(49.13, 64 / 48, 0.02, 5.0)

        def world():
            return (bc.getNumBodies(), bc.getBasePositionAndOrientation(cube),
                    [bc.getJointState(robot, j)[:2]
                     for j in range(bc.getNumJoints(robot))],
                    bc.getPhysicsEngineParameters())

        def image():
            out = bc.getCameraImage(64, 48, viewMatrix=view, projectionMatrix=proj,
                                    renderer=p.ER_TINY_RENDERER)
            return [np.asarray(part).tobytes() for part in out[2:5]]

        before, seen = world(), image()
        bridge_page.window(bc)
        assert world() == before
        assert image() == seen
        assert 'bridge_page' not in capsys.readouterr().out
    finally:
        bridge_page._kept[:] = [k for k in bridge_page._kept if k is not bc]
        bc.disconnect()


def test_the_module_calls_nothing_of_the_simulator_but_the_one_window_flag():
    tree = _tree('tampura_bridge', 'bridge_page.py')
    called = {ast.unparse(n.func) for n in ast.walk(tree) if isinstance(n, ast.Call)}
    assert called == {'_say', 'how', 'print', 'type', 'gui_page.start', 'gui_page.active',
                      'console_ui.installed', '_kept.append',
                      'client.configureDebugVisualizer'}
    flags = [ast.unparse(a) for n in _calls_in(tree, 'client.configureDebugVisualizer')
             for a in n.args]
    assert flags == ['p.COV_ENABLE_GUI', '0']


# ----- the driver, as written ----------------------------------------------------

def test_the_drivers_flag_is_off_unless_asked():
    tree, main = _main_of_the_driver()
    (flag,) = [n for n in _calls_in(main, 'ap.add_argument')
               if n.args and ast.unparse(n.args[0]) == "'--gui-page'"]
    given = {k.arg: ast.unparse(k.value) for k in flag.keywords}
    assert given['choices'] == "('off', 'on')" and given['default'] == "'off'"


def test_the_driver_starts_the_page_once_before_the_seeding_and_their_env():
    """One call, a statement of main() itself, from the flag and --vis; ahead
    of random.seed and np.random.seed (G19: nothing draws a random number
    between the seeding and their scene) and ahead of their env."""
    tree, main = _main_of_the_driver()
    (start,) = _calls_in(tree, 'bridge_page.start')
    assert [ast.unparse(a) for a in start.args] == ["a.gui_page == 'on'", 'bool(a.vis)']
    assert not start.keywords
    (holder,) = [n for n in main.body if isinstance(n, ast.Assign) and n.value is start]
    assert [ast.unparse(t) for t in holder.targets] == ['page']
    for later in ('random.seed', 'np.random.seed', 'tconfig.get_env', 'env.initialize',
                  'policy.rollout'):
        (call,) = _calls_in(main, later)
        assert start.lineno < call.lineno, later


def test_the_page_is_in_the_record_and_nowhere_in_the_episode():
    """The page's switch is read in the one start call, the started page in
    the one `if` under --vis and in the record; neither it nor --draw is a
    field of EpisodeConfig or a switch (the switches become the pipeline's
    arguments), and the episode (policy.py) knows neither module.  The
    record, bridge_episode.json, names both always: gui_page "on" only
    when the page ran, draw the kinds drawn in the window."""
    tree, main = _main_of_the_driver()
    reads = [n for n in ast.walk(main) if isinstance(n, ast.Attribute)
             and ast.unparse(n) == 'a.gui_page']
    assert len(reads) == 1
    uses = [n for n in ast.walk(main) if isinstance(n, ast.Name) and n.id == 'page'
            and isinstance(n.ctx, ast.Load)]
    assert len(uses) == 2
    (config,) = _calls_in(main, 'bridge_policy.EpisodeConfig')
    for keyword in config.keywords:
        assert 'page' not in keyword.arg
        assert 'page' not in ast.unparse(keyword.value), keyword.arg
    (dump,) = _calls_in(main, 'json.dump')
    record = dump.args[0]
    named = {k.value: ast.unparse(v) for k, v in zip(record.keys, record.values) if k is not None}
    assert named['gui_page'] == "'on' if page else 'off'"
    assert named['draw'] == "','.join(draw) if a.vis else ''"
    assert 'page' not in named['switches'] and 'draw' not in named['switches']
    assigned = [ast.unparse(n) for n in ast.walk(main)
                if isinstance(n, ast.Assign) and 'cfg.' in ast.unparse(n.targets[0])]
    assert assigned and not [text for text in assigned if 'page' in text]
    policy = _tree('tampura_bridge', 'policy.py')
    fields = [n.target.id for c in policy.body
              if isinstance(c, ast.ClassDef) and c.name == 'EpisodeConfig'
              for n in c.body if isinstance(n, ast.AnnAssign)]
    assert fields and not [f for f in fields if 'page' in f]
    with open(os.path.join(REPO, 'tampura_bridge', 'policy.py'), encoding='utf-8') as f:
        text = f.read()
    assert 'bridge_page' not in text and 'gui_page' not in text
