"""The window draws no free-space boxel unless --show-free is given.

Hani, 27 Nov 2026, after a window run on his screen: "for now just dont draw
free boxles in sim. draw boxles is just shadow and bb".  The set-up's first
drawing (draw_registry) already skipped them; the redraws during the run
(draw_boxel_data: reboxelization, a look's or a sense's fragments, the checks
after a step) drew them.  Now draw_boxel_data skips them too, and the page is
still told of every change.
"""
import numpy as np
import pybullet as p
import pytest

from console import visualization
from console.visualization import BoxelVisualizer
from world import boxel_data
from world.boxel_data import BoxelData, BoxelType


@pytest.fixture
def client():
    cid = p.connect(p.DIRECT)
    if cid != 0:
        p.disconnect(cid)
        pytest.skip('client 0 is held by another test: the visualizer draws on it')
    yield cid
    p.disconnect(cid)


def _box(bid, kind):
    return BoxelData(id=bid, boxel_type=kind,
                     min_corner=np.array([0.0, 0.0, 0.0]),
                     max_corner=np.array([0.05, 0.05, 0.05]))


def test_a_free_boxel_is_not_drawn_but_the_page_hears_of_it(client, monkeypatch):
    told = []
    monkeypatch.setattr(boxel_data, 'note_change', lambda bid: told.append(bid))
    viz = BoxelVisualizer(phantoms=False)
    viz.draw_boxel_data(_box('free_007', BoxelType.FREE_SPACE))
    viz.draw_boxel_data(_box('shadow_of_cup', BoxelType.SHADOW))
    assert not viz.tracks_boxel('free_007')
    assert viz.tracks_boxel('shadow_of_cup')
    assert told == ['free_007', 'shadow_of_cup']


def test_show_free_draws_it_as_before(client):
    viz = BoxelVisualizer(phantoms=False, show_free=True)
    viz.draw_boxel_data(_box('free_007', BoxelType.FREE_SPACE))
    assert viz.tracks_boxel('free_007')


def test_the_default_draws_no_free_boxel():
    assert BoxelVisualizer()._show_free is False
    assert visualization.BoxelVisualizer(phantoms=False)._show_free is False


def test_a_region_the_first_image_did_not_show_is_not_drawn_either(client):
    # unseen_NNN (sensing/arm_eye.py) is typed SHADOW but lies flat on the table like free space
    viz = BoxelVisualizer(phantoms=False)
    viz.draw_boxel_data(_box('unseen_004', BoxelType.SHADOW))
    assert not viz.tracks_boxel('unseen_004')
    shown = BoxelVisualizer(phantoms=False, show_free=True)
    shown.draw_boxel_data(_box('unseen_004', BoxelType.SHADOW))
    assert shown.tracks_boxel('unseen_004')
