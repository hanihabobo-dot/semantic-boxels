"""find_dice on our env: TAMPURA's FindDiceEnv with exactly the seam swapped.

FindDiceEnv builds its world in `initialize` (find_dice/env.py:816-876) from a
scene file (`get_scene_data`, :801), `setup_robot` (panda_env_utils.py:322) and
`setup_world` (env.py:683: create_default_env's table, create_ycb's meshes).
SbFindDiceEnv overrides those two methods and nothing else: `initialize` below
is their text with four things swapped, each marked `# SWAP`:

  1. the scene data comes from our own `run boxels` scene (sb_scene),
  2. the robot is their PandaRobot at our base pose with our fixed camera
     (sb_robot; config `sb_camera`: `fixed`; `hand` = their own hand camera for
     every image, deviation D-1; `hand_looks` = their hand camera at every conf
     but home, a variant of it),
  3. the world is our table, our boxes (with a saved-grasp library) and the
     robot, in TAMPURA's frame (setup_sb_world),
  4. what the glue records for the report (scene, target, grid size).

get_problem_spec, every effect and execute function, the belief and the policy
are TAMPURA's, inherited untouched.  The class registers as `find_dice_sb`; the
run's config stays find_dice.yml (the driver passes --task find_dice_sb).
"""
import logging
import os
from typing import Tuple

import numpy as np
import pybullet_data

import tampura_environments.panda_utils.pb_utils as pbu
from tampura.structs import AliasStore, NoOp
from tampura.config.config import register_env
from tampura_environments.find_dice.env import (FindDiceEnv, SceneBelief,
                                                obs_from_camera_image)
from tampura_environments.panda_utils.panda_env_utils import (
    ARM_GROUP, CLIENT_MAP, EXCLUDE_CLASSES, GRIPPER_GROUP, OPEN_GRIPPER_POS,
    SceneState, World)
from tampura_environments.panda_utils.robot import DEFAULT_ARM_POS

from tampura_on_sb import box_models, sb_robot, sb_scene

TASK_NAME = 'find_dice_sb'
DEFAULT_CACHE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '_models')

# boxel_env's main GL view (its _DEFAULT_DEBUG_VIS_*), for the GUI run
GUI_VIEW = dict(cameraDistance=0.8246211251235323, cameraYaw=0.0,
                cameraPitch=-14.04, cameraTargetPosition=list(sb_scene.shifted([0.1, 0.0, 0.5])))


def create_table_slab(client):
    """find_dice's floor on our table: a static box of our table top's size.

    The slab coincides with the top of table.urdf (same size, same centre), so
    it would hide the top's look; a white box made the table white in the GUI
    (Hani, 2026-11-12).  It therefore carries the top's own visual: table.obj at
    the slab's size with the texture its material names, white as the urdf's
    material says.  The collision box, the mass and the order of creation are
    those of pbu.create_box(*TABLE_SIZE), so the AABB, the depth image and the
    segmentation TAMPURA reads do not change; only the colour image does, which
    find_dice never reads."""
    collision_id = pbu.create_collision_shape(
        pbu.get_box_geometry(*sb_scene.TABLE_SIZE), client=client)
    visual_id = client.createVisualShape(
        shapeType=client.GEOM_MESH,
        fileName=os.path.join(pybullet_data.getDataPath(), 'table', 'table.obj'),
        meshScale=list(sb_scene.TABLE_SIZE), rgbaColor=list(pbu.WHITE))
    return pbu.create_body(collision_id, visual_id, client=client)


def setup_sb_world(robot, client, scene: sb_scene.SbScene, cache_dir: str,
                   vis: bool = False) -> World:
    """setup_world (env.py:683-722) for our scene: the same World, the same
    object order, the same home and open-gripper confs, our geometry."""
    if vis:
        client.resetDebugVisualizerCamera(**GUI_VIEW)

    # our ground plane (visual: not an obstacle, as create_default_env's
    # posts and beams are not), our table as boxel_env loads it, and the table
    # top as a box centred like their table body (find_dice's floor): their
    # visibility grid reads its AABB and placement_sample its centre pose.
    data = pybullet_data.getDataPath()
    client.loadURDF(os.path.join(data, 'plane.urdf'),
                    basePosition=sb_scene.shifted([0, 0, 0]), useFixedBase=True)
    client.loadURDF(os.path.join(data, 'table', 'table.urdf'),
                    basePosition=sb_scene.shifted(sb_scene.OUR_TABLE_BASE),
                    baseOrientation=[0, 0, 0, 1], useFixedBase=True)
    floor = create_table_slab(client)
    slab_centre = np.array(sb_scene.OUR_TABLE_BASE) + [0, 0, sb_scene.TABLE_SLAB_CENTRE_ABOVE_BASE]
    pbu.set_pose(floor, (sb_scene.shifted(slab_centre), (0, 0, 0, 1)), client=client)
    obstacles = [floor]

    movable = []
    for obj in scene.objects:
        folder = box_models.write_box_model(cache_dir, obj.extents)
        body = box_models.create_box_body(client, folder, obj.color)
        pbu.set_pose(body, (sb_scene.shifted(obj.position), obj.orientation), client=client)
        movable.append(body)
        logging.debug(f"Created object {obj.name} with body {body}")

    client_id = len(CLIENT_MAP)
    CLIENT_MAP[client_id] = client

    pbu.set_joint_positions(robot, robot.get_group_joints(ARM_GROUP, client=client),
                            DEFAULT_ARM_POS, client=client)
    pbu.set_joint_positions(robot, robot.get_group_joints(GRIPPER_GROUP, client=client),
                            OPEN_GRIPPER_POS, client=client)

    return World(client_id=client_id, robot=robot, environment=obstacles + movable,
                 floor=floor, objects=movable, categories=scene.categories())


class SbFindDiceEnv(FindDiceEnv):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.sb_scene = None
        self.sb_info = {}

    def save_view(self, camera_image, name):
        """A PNG of the executing world through our camera, for the report (a
        failed episode keeps the picture that explains it).  Never breaks a run."""
        try:
            from PIL import Image
            os.makedirs(self.save_dir, exist_ok=True)
            rgb = np.asarray(camera_image.rgbPixels)[:, :, :3].astype(np.uint8)
            Image.fromarray(rgb).save(os.path.join(self.save_dir, name))
        except Exception as e:   # pragma: no cover
            logging.warning("could not save %s: %r", name, e)

    def get_scene_data(self):
        """SWAP 1: the scene of `run boxels -Seed sb_seed -Occluders
        sb_occluders`, in find_dice's {categories, poses} form (TAMPURA's frame)."""
        cfg = self.config
        if self.sb_scene is None:
            self.sb_scene = sb_scene.load_sb_scene(
                seed=int(cfg['sb_seed']), n_occluders=int(cfg.get('sb_occluders', 2)),
                target=cfg.get('sb_target'),
                hide_from=cfg.get('sb_hide_from') or 'fixed')
        sc = self.sb_scene
        return {'categories': sc.categories(),
                'poses': [(sb_scene.shifted(o.position), tuple(o.orientation))
                          for o in sc.objects]}

    def initialize(self) -> Tuple[SceneBelief, AliasStore]:
        store = AliasStore()

        state_vis = self.vis
        belief_vis = False

        # their loop re-draws a scene file until it avoids EXCLUDE_CLASSES; our
        # scene is fixed by the seed, so a hit is an error, not a re-draw
        scene_data = self.get_scene_data()
        if not set(EXCLUDE_CLASSES).isdisjoint(set(scene_data["categories"])):
            raise ValueError(f"scene categories {scene_data['categories']} meet EXCLUDE_CLASSES")
        scene = self.sb_scene
        cam = scene.camera
        camera_matrix = sb_robot.camera_matrix_for(cam['fov'], cam['width'], cam['height'])
        camera_pose = sb_robot.camera_pose_from(sb_scene.shifted(cam['eye']),
                                                sb_scene.shifted(cam['target']))
        base_pose = (sb_scene.shifted(sb_scene.OUR_ROBOT_BASE), (0, 0, 0, 1))
        cache_dir = self.config.get('sb_cache', DEFAULT_CACHE)
        camera_mode = self.config.get('sb_camera', 'fixed')

        # SWAP 2: their robot class at our base pose, imaging through our camera
        # (the world's robot and the belief's sim robot alike)
        world_robot, world_client = sb_robot.setup_sb_robot(
            state_vis, camera_pose, camera_matrix, base_pose, camera_mode=camera_mode)
        sim_world_robot, sim_world_client = sb_robot.setup_sb_robot(
            belief_vis, camera_pose, camera_matrix, base_pose, camera_mode=camera_mode)
        possible_locations = None

        # SWAP 3: our world in place of setup_world
        self.world = setup_sb_world(world_robot, world_client, scene, cache_dir,
                                    vis=state_vis)

        self.state = SceneState(self.world)
        self.sim_world = setup_sb_world(sim_world_robot, sim_world_client, scene,
                                        cache_dir, vis=belief_vis)
        self.sim_world.objects = [
            store.add_typed(o, "physical") for o in self.sim_world.objects
        ]

        camera_image = self.world.robot.get_image(client=self.world.client)
        self.save_view(camera_image, 'first_view.png')
        if camera_mode == 'hand':      # what TAMPURA saw is its hand camera's; ours, for the report
            self.save_view(self.world.robot.fixed_camera.get_image(client=self.world.client),
                           'first_view_fixed.png')

        obs = obs_from_camera_image(
            self.sim_world.objects, self.world, camera_image, DEFAULT_ARM_POS, store
        )

        # Construct an initial belief from the observation
        b = SceneBelief(self.sim_world, vis_grid=True)
        b.update_visibility(
            camera_image,
            store,
            possible_locations=possible_locations,
            include_unseen=True,
        )
        b.visibility_grid.draw_intervals(b.world.client)
        b = b.update(NoOp(), obs, store=store)
        b.set_sim(store)
        self.starting_belief = b

        # Visualize the visibility grid in pybullet
        if self.vis:
            b.visibility_grid.draw_intervals(self.world.client)

        # SWAP 4: what the glue records (nothing of it reaches TAMPURA)
        target_idx = scene.index(scene.target)
        self.target_body = self.world.objects[target_idx]
        self.target_symbol = self.sim_world.objects[target_idx]
        grid = b.visibility_grid
        self.sb_info = {
            'camera': camera_mode,
            'target': scene.target, 'target_source': scene.target_source,
            'target_body': int(self.target_body),
            'hidden_by_oracle': list(scene.hidden),
            'target_in_first_image': self.target_symbol in obs.poses,
            'objects_in_first_image': sorted(
                scene.objects[self.sim_world.objects.index(s)].name for s in obs.poses),
            'grid_cells': len(b.get_all_voxels()),
            'grid_cells_unseen': len(grid.occupied),
            'objects_below_grid_x': [o.name for o in scene.objects
                                     if sb_scene.shifted(o.position)[0] < 0.37],
            'object_positions_tampura_frame': {
                o.name: [round(v, 4) for v in sb_scene.shifted(o.position)]
                for o in scene.objects},
            'notes': list(scene.notes),
        }
        if scene.hide_from != 'fixed':     # the default record keeps its keys
            self.sb_info['hide_from'] = scene.hide_from
            self.sb_info['hidden_by_generator'] = list(scene.hidden_by_generator)
        return b, store


register_env(TASK_NAME, SbFindDiceEnv)
