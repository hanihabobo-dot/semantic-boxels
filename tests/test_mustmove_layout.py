"""SB_BLOCK_LAYOUT=mustmove_arm and mustmove_fixed: the challenging family (world/mustmove_scenes.py; the far
occluder thread, 13 Dec 2026, for Hani's "instances that are only solvable in high res").

The table holds the robot camera's set (seeds 9001 to 9060) and the fixed camera's (9101 to 9160).  Every instance
builds a scene by the scene rules (one blue cube, no colour twice, whole-centimetre sides, inside the workspace, no
two bodies overlapping, the cube and the block to move within the arm's reach); random-pairs builds the instance
under the layout and today's draw without it; batch.py takes the two values and refuses them with arm T.  What the
geometry proved for each row (no free 20 cm place in reach, one move enough at 5 cm) is the archive's
(archive/tampura_bridge_plan_2026-12-12_farocc); here only the rows' own rules are checked.  SB_BLOCK_LAYOUT is read
at import, so the layout cases run in a fresh interpreter."""
import itertools
import json
import os
import subprocess
import sys

import pytest

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.insert(0, REPO)
from world import mustmove_scenes as ms                                     # noqa: E402

SEEDS = {'mustmove_arm': list(range(9001, 9061)), 'mustmove_fixed': list(range(9101, 9161))}


def test_the_table_holds_both_sets_with_their_seeds():
    for layout in ms.LAYOUTS:
        assert ms.instance_seeds(layout) == SEEDS[layout]


@pytest.mark.parametrize('layout', ms.LAYOUTS)
def test_every_instance_builds_a_scene_by_the_rules(layout):
    for seed in SEEDS[layout]:
        cfg = ms.mustmove_scene(layout, seed)
        row = ms._table()[layout]['instances'][str(seed)]
        names = [s.name for s in cfg.occluders + cfg.targets]
        assert len(set(names)) == len(names), (seed, names)          # no colour twice
        assert [s.name for s in cfg.targets] == ['blue_object']
        assert cfg.n_hidden_targets == 1 and cfg.seed == seed and not cfg.constrain_to_reach
        bodies = []
        for spec, (x, y) in zip(cfg.occluders + cfg.targets, cfg.occluder_positions + cfg.target_positions):
            ext = [float(e) for e in spec.full_extents]
            assert all(abs(e * 100 - round(e * 100)) < 1e-9 for e in ext), (seed, ext)   # whole centimetres
            assert -0.1 <= x - ext[0] / 2 and x + ext[0] / 2 <= 0.7, (seed, x)
            assert -0.4 <= y - ext[1] / 2 and y + ext[1] / 2 <= 0.4, (seed, y)
            bodies.append((x, y, ext[0] / 2, ext[1] / 2))
        for (x1, y1, a1, b1), (x2, y2, a2, b2) in itertools.combinations(bodies, 2):
            assert abs(x1 - x2) >= a1 + a2 - 1e-9 or abs(y1 - y2) >= b1 + b2 - 1e-9, seed   # no overlap
        cx, cy = cfg.target_positions[0]
        assert ((cx + 0.4) ** 2 + cy ** 2) ** 0.5 <= 0.74 + 1e-9, seed                  # the cube in pick reach
        i = [b[-1] for b in row['blocks']].index(row['move'])
        bx, by = cfg.occluder_positions[i]
        ext = [float(e) for e in cfg.occluders[i].full_extents]
        lim = 0.68 if ext[2] >= 0.15 else (0.69 if ext[2] >= 0.13 else 0.70)
        assert ((bx + 0.4) ** 2 + by ** 2) ** 0.5 <= lim + 1e-9, seed                  # the block to move too
        if layout == 'mustmove_arm':
            # pinched along x first (planning/streams.py sample_grasp: the shorter side of a footprint that is
            # not square within 5 mm), so the fingers stay out of the wall's 5 mm gaps
            assert ext[1] - ext[0] > 0.005, (seed, ext)


def test_a_seed_the_table_lacks_is_refused():
    with pytest.raises(ValueError, match='its seeds are 9001 to 9060'):
        ms.mustmove_scene('mustmove_arm', 7)
    with pytest.raises(ValueError, match='the layouts are'):
        ms.mustmove_scene('damage', 9001)


PROBE = '''
import json
from world import world_placement as wp
from world import world_scenes as ws
cfg = ws.random_pairs_scene(n_occluders=2, extra_distractors=0, seed=SEED)
print(json.dumps({'layout': wp.BLOCK_LAYOUT, 'occ': cfg.occluder_positions, 'tgt': cfg.target_positions,
                  'names': [s.name for s in cfg.occluders + cfg.targets]}))
'''


def _run(code, **env_set):
    pytest.importorskip('pybullet')     # world_placement imports it
    env = dict(os.environ)
    for k in ('SB_BLOCK_LAYOUT', 'SB_EDGE_MARGIN', 'SB_OBJECT_SPACING', 'SB_SCENE_SCALE'):
        env.pop(k, None)
    env.update(env_set)
    return subprocess.run([sys.executable, '-c', code], cwd=REPO, env=env, capture_output=True, text=True)


@pytest.mark.parametrize('layout,seed', [('mustmove_arm', 9001), ('mustmove_arm', 9060),
                                         ('mustmove_fixed', 9101), ('mustmove_fixed', 9160)])
def test_random_pairs_builds_the_instance_under_the_layout(layout, seed):
    p = _run(PROBE.replace('SEED', str(seed)), SB_BLOCK_LAYOUT=layout)
    assert p.returncode == 0, p.stderr
    r = json.loads(p.stdout.strip().splitlines()[-1])
    cfg = ms.mustmove_scene(layout, seed)
    assert r['layout'] == layout
    assert r['occ'] == cfg.occluder_positions and r['tgt'] == cfg.target_positions
    assert r['names'] == [s.name for s in cfg.occluders + cfg.targets]


def test_without_the_layout_random_pairs_draws_as_before():
    p = _run(PROBE.replace('SEED', '9001'))
    assert p.returncode == 0, p.stderr
    r = json.loads(p.stdout.strip().splitlines()[-1])
    assert r['layout'] == 'uniform' and r['occ'] is None and r['tgt'] is None


def test_the_layout_builds_no_distractors():
    p = _run('from world import world_scenes as ws\nws.random_pairs_scene(2, 1, 9001)', SB_BLOCK_LAYOUT='mustmove_arm')
    assert p.returncode != 0 and 'builds no distractors' in p.stderr


def test_batch_refuses_the_layouts_with_tampura(tmp_path):
    pytest.importorskip('fcntl')    # batch.py runs in WSL and on the cluster, not on Windows
    for layout in ms.LAYOUTS:
        p = subprocess.run([sys.executable, os.path.join(REPO, 'tampura_on_sb', 'batch.py'),
                            '--out', str(tmp_path / 'out'), '--glue', '/g', '--arms', 'S,T',
                            '--block-layout', layout], cwd=REPO, capture_output=True, text=True)
        assert p.returncode != 0
        assert "challenging family's instances for our arms only" in p.stderr
