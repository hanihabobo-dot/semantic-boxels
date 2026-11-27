"""The page beside the simulator's window, in a window run of the bridge
(2026-11-27: `run tampura` starts in the same page as `run boxels`).

A window run of our own pipeline can have a page beside its window
(console/gui_page.py, --gui-page on): the console, the three pictures of the
robot's camera and the world as boxels.  This module gives the bridge's
driver the same page beside TAMPURA's window, under the driver's flag of the
same name.  What the page shows reaches it the same ways as in our own run:

  the console   console_ui, which the driver installs anyway;
  the camera    our env over their world (env_adapter.TampuraWorldEnv) takes
                the started page (page_for), and BoxelTestEnv's own two
                hand-overs then give it copies of renders the run makes
                anyway.  No render is made for the page;
  the boxels    world_setup.build_registry asks for the started page, as in
                every run, and the page follows the registry (with the
                report of the shadows' changes);
  the window    stays without PyBullet's own panels, as their window setup
                leaves it (window): the driver does not switch the camera
                panes on, the page shows the pictures.

Display only.  The page is started by --gui-page on in a run with the window
(--vis 1) and by nothing else; without the flag this module starts nothing
and loads nothing.  It is no switch of the episode: it is not in
EpisodeConfig and not among the switches (as --draw is not); the driver
names both in bridge_episode.json, beside the switches, so the record says
what the window showed.  Nothing here renders, steps, reads the simulator or draws a
random number; window() sets one flag of the window, the one their own setup
sets.

The end of a run.  The window's client is never disconnected: our env leaves
an adopted client alone (BoxelTestEnv.close), the driver disconnects nothing
and ends with console_ui.finish (os._exit), and window() keeps the client
object, so that it is not collected, and its window torn down, before that.
(PyBullet's window teardown segfaulted inside that disconnect at the end of
page runs of our own window, 2026-11-27.)

The size of the window.  Their env opens its window itself, with no size
(panda_env_utils.setup_robot_pybullet: BulletClient(connection_mode=p.GUI)),
and PyBullet cannot resize an open window, so the size the launcher's split
of the screen hands over is not used here: their window opens at PyBullet's
own size and the page stands beside it.  The launcher's word and port for the
page are read by gui_page.start itself.
"""

_kept = []          # their window's client, kept to the process's end (see above)


def _say(console_ui, how, line):
    how(line) if console_ui.installed() else print(line, flush=True)


def start(asked, window):
    """Start the page when the run asks for it (`asked`: --gui-page on) and
    has the window (`window`: --vis 1).  Returns the started page, or None:
    not asked (nothing is loaded), no window (said in one line, as --draw
    without the window is), or no free port (said; the window then keeps its
    camera panes).  Called once by the driver, before it seeds the random
    numbers and builds their env, so that a browser finds the page while the
    run starts up."""
    if not asked:
        return None
    from console import console_ui
    if not window:
        _say(console_ui, console_ui.warn,
             "--gui-page on is ignored without the GUI (--vis 0): no page")
        return None
    from console import gui_page
    page = gui_page.start(console=console_ui)
    if page is None:
        _say(console_ui, console_ui.warn,
             f"--gui-page on: no page, no free port for it ({gui_page.last_error}); "
             f"the window keeps its camera panes")
        return None
    _say(console_ui, console_ui.startup, f"the page of this run: {page.url}")
    return page


def page_for(window):
    """The started page, for our env over their world in a run with the
    window; None when the env has no window or no page was started (then
    nothing differs)."""
    if not window:
        return None
    from console import gui_page
    return gui_page.active()


def window(client):
    """Their window in a run with the page: PyBullet's own panels stay away,
    as their window setup leaves them (the flag is set once more, so that the
    window is clean whatever a later setup of theirs does), and the client is
    kept to the process's end.  A window that does not take the flag (closed
    by hand, say) is reported in one line and is never the run's problem."""
    _kept.append(client)
    try:
        import pybullet as p
        client.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
    except Exception as e:
        print(f"bridge_page: PyBullet's panels were not put away ({type(e).__name__}: {e})")
