"""The end of a window run with the page beside the window (gui_page).

PyBullet's window teardown (btShutDownExampleBrowser) segfaulted inside the
window client's disconnect on Hani's screen at the end of page runs
(2026-11-27; the run was done and recorded, then bash printed "Segmentation
fault").  BoxelTestEnv.close() therefore leaves the window's client connected
when the page is on; the process ends right after (console_ui.finish,
os._exit), which takes the window with it.  Without the page, and for the
plan twin always, close() disconnects as before.
"""
from world import boxel_env


def _env(page, adopted=False):
    env = boxel_env.BoxelTestEnv.__new__(boxel_env.BoxelTestEnv)
    env.client_id, env.plan_client_id = 7, 8
    env._adopted = adopted
    env._page = page
    return env


def _closed(monkeypatch, env):
    gone = []
    monkeypatch.setattr(boxel_env.p, 'disconnect', lambda cid: gone.append(cid))
    env.close()
    return gone


def test_with_the_page_the_window_client_stays_and_the_plan_twin_goes(monkeypatch):
    assert _closed(monkeypatch, _env(page=object())) == [8]


def test_without_the_page_both_clients_go_as_before(monkeypatch):
    assert _closed(monkeypatch, _env(page=None)) == [7, 8]


def test_an_adopted_client_stays_as_before(monkeypatch):
    assert _closed(monkeypatch, _env(page=None, adopted=True)) == [8]


def test_headless_and_no_page_runs_have_no_page_by_default():
    assert boxel_env.BoxelTestEnv._page is None
