"""The mirror's table slab (tampura_on_sb.sb_env.create_table_slab): find_dice's
floor on our table.  It must keep the collision box TAMPURA reads and carry
the look of our table's top (Hani, 2026-11-12: the table was white).  Needs
TAMPURA's venv; under any other interpreter the module is skipped.
"""
import os

import numpy as np
import pytest

pytest.importorskip('tampura_environments.panda_utils.robot')

import pybullet as p  # noqa: E402
import pybullet_data  # noqa: E402
from pybullet_utils import bullet_client  # noqa: E402

import tampura_environments.panda_utils.pb_utils as pbu  # noqa: E402
from tampura_on_sb import sb_env, sb_scene  # noqa: E402


@pytest.fixture
def client():
    c = bullet_client.BulletClient(connection_mode=p.DIRECT)
    yield c
    c.disconnect()


def test_the_slab_keeps_the_box_s_collision_and_is_static(client):
    slab = sb_env.create_table_slab(client)
    box = pbu.create_box(*sb_scene.TABLE_SIZE, color=pbu.WHITE, client=client)
    assert np.allclose(client.getAABB(slab), client.getAABB(box), atol=1e-9)
    assert client.getDynamicsInfo(slab, -1)[0] == 0.0
    slab_shape = client.getCollisionShapeData(slab, -1)[0]
    box_shape = client.getCollisionShapeData(box, -1)[0]
    assert slab_shape[2] == box_shape[2] == p.GEOM_BOX
    assert np.allclose(slab_shape[3], box_shape[3])


def test_the_slab_carries_the_look_of_table_urdf_s_top(client):
    table = client.loadURDF(os.path.join(pybullet_data.getDataPath(), 'table', 'table.urdf'),
                            useFixedBase=True)
    slab = sb_env.create_table_slab(client)
    top = client.getVisualShapeData(table)[0]      # the urdf's first visual: the top
    look = client.getVisualShapeData(slab)[0]
    assert look[2] == top[2] == p.GEOM_MESH
    assert np.allclose(look[3], top[3])            # the mesh at the slab's size
    assert np.allclose(look[3], sb_scene.TABLE_SIZE)
    assert os.path.basename(look[4].decode()) == os.path.basename(top[4].decode()) == 'table.obj'
    assert np.allclose(look[7], top[7])            # colour


def test_the_slab_is_the_third_body_as_the_white_box_was(client):
    data = pybullet_data.getDataPath()
    client.loadURDF(os.path.join(data, 'plane.urdf'), useFixedBase=True)
    client.loadURDF(os.path.join(data, 'table', 'table.urdf'), useFixedBase=True)
    assert sb_env.create_table_slab(client) == 2
