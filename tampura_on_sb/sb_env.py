"""find_dice on our env: TAMPURA's FindDiceEnv with exactly the seam swapped.

FindDiceEnv builds its world in `initialize` (find_dice/env.py:816-876) from a
scene file (`get_scene_data`, :801), `setup_robot` (panda_env_utils.py:322) and
`setup_world` (env.py:683: create_default_env's table, create_ycb's meshes).
SbFindDiceEnv overrides those two methods; `initialize` below is their text
with four things swapped, each marked `# SWAP`:

  1. the scene data comes from our own `run boxels` scene (sb_scene),
  2. the robot is their PandaRobot at our base pose with our fixed camera
     (sb_robot; config `sb_camera`: `fixed`; `hand` = their own hand camera for
     every image, as find_dice runs it, Hani's pick D2 a; `hand_looks` = their
     hand camera at every conf but home, a variant of it),
  3. the world is our table, our boxes (with a saved-grasp library) and the
     robot, in TAMPURA's frame (setup_sb_world),
  4. what the glue records for the report (scene, target, grid size).

Every effect and execute function, the belief and the policy are TAMPURA's,
inherited untouched.  The class registers as `find_dice_sb`; the run's config
stays find_dice.yml (the driver passes --task find_dice_sb).

Four more switches, each a deviation from find_dice as shipped that Hani
picked for the comparison on our table (C2; tracks/paper_jobs/C2_SETUP.md 4b).
The first value of each is its default (DEFAULTS):

  sb_start   home    their arm starts at their home conf (DEFAULT_ARM_POS).
             ours    their arm starts where our arm starts on our table (the
                     scene's start joints, arm_eye.TABLE_START_JOINTS): the
                     conf of the first image and of the first motion plan.
                     Their home stays their home (the at-home atom, go-home),
                     so their first belief has no at-home atom.  Pick D10 b.
  sb_floor   table   find_dice's floor is our whole table top.
             clip    the floor is the part of our table top that lies inside
                     their own table's outline (x and y), so the belief grid
                     and the placement sampler cover what they cover on their
                     table and never leave ours.  The whole top stays in the
                     world as an obstacle of every motion plan and grasp
                     check; their two samplers that test the floor alone
                     (look_sample_fn, and ik for a placement) see the clipped
                     box.  Pick D7 b.
  sb_goal    shipped their reward: the target held and the arm at home.
             held    the reward is their own `holding_die` expression alone:
                     the target held (get_problem_spec below).  Pick D5 b.
  sb_grasps  top     four saved grasps per box, all from above.
             tilted  28 per box (box_models).  Pick D4 b.

`sb_setup: c2` fixes all six switches (camera, scene family and these four) to
Hani's picks; a flag that contradicts it is refused.
"""
import logging
import os
from typing import Dict, List, Optional, Tuple

import numpy as np
import pybullet_data
from scipy.spatial.transform import Rotation as R

import tampura_environments.panda_utils.pb_utils as pbu
from tampura.structs import AliasStore, NoOp
from tampura.symbolic import And, Atom
from tampura.config.config import register_env
from tampura_environments.find_dice.env import (FindDiceEnv, SceneBelief,
                                                obs_from_camera_image)
from tampura_environments.panda_utils.panda_env_utils import (
    ARM_GROUP, CLIENT_MAP, EXCLUDE_CLASSES, GRIPPER_GROUP, OPEN_GRIPPER_POS,
    TABLE_AABB, TABLE_POSE, SceneState, World)
from tampura_environments.panda_utils.robot import DEFAULT_ARM_POS

from tampura_on_sb import box_models, sb_robot, sb_scene

TASK_NAME = 'find_dice_sb'
DEFAULT_CACHE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '_models')

# the switches: their values, and each one's default
CHOICES = {
    'sb_camera': sb_robot.CAMERA_MODES,
    'sb_hide_from': ('fixed', 'arm'),
    'sb_start': ('home', 'ours'),
    'sb_floor': ('table', 'clip'),
    'sb_goal': ('shipped', 'held'),
    'sb_grasps': box_models.GRASP_LIBRARIES,
}
DEFAULTS = {'sb_camera': 'fixed', 'sb_hide_from': 'fixed', 'sb_start': 'home',
            'sb_floor': 'table', 'sb_goal': 'shipped', 'sb_grasps': 'top'}
# Hani's picks for the comparison on our table (C2_SETUP.md 4b: D2 a, the scene
# family of our own runs, D10 b, D7 b, D5 b, D4 b)
SETUPS = {
    'c2': {'sb_camera': 'hand', 'sb_hide_from': 'arm', 'sb_start': 'ours',
           'sb_floor': 'clip', 'sb_goal': 'held', 'sb_grasps': 'tilted'},
}

# the x where their belief grid's box starts (find_dice/env.py:91); the first
# column of 15 mm cells that holds it starts at 0.360
GRID_X_START = 0.37

# boxel_env's main GL view (its _DEFAULT_DEBUG_VIS_*), for the GUI run
GUI_VIEW = dict(cameraDistance=0.8246211251235323, cameraYaw=0.0,
                cameraPitch=-14.04, cameraTargetPosition=list(sb_scene.shifted([0.1, 0.0, 0.5])))


def resolve_setup(config) -> Dict[str, str]:
    """The six switches of a run, written back into the config: the named
    set-up's values (`sb_setup`), else each switch's own value, else its
    default.  A switch that contradicts the named set-up is refused: a declared
    comparison runs as declared or not at all."""
    name = config.get('sb_setup')
    if name is not None and name not in SETUPS:
        raise ValueError(f"sb_setup {name!r} is not one of {sorted(SETUPS)}")
    fixed = SETUPS.get(name, {})
    resolved = {}
    for key, default in DEFAULTS.items():
        given = config.get(key)
        if key in fixed and given is not None and given != fixed[key]:
            raise ValueError(f"sb_setup {name} fixes {key} to {fixed[key]!r}, "
                             f"the run asks for {given!r}")
        value = fixed.get(key, default if given is None else given)
        if value not in CHOICES[key]:
            raise ValueError(f"{key} {value!r} is not one of {CHOICES[key]}")
        config[key] = resolved[key] = value
    if resolved['sb_start'] == 'ours' and resolved['sb_hide_from'] == 'fixed':
        raise ValueError("sb_start ours needs sb_hide_from arm: only the scene hidden "
                         "from the arm camera has our arm's start joints")
    return resolved


def table_top_bounds() -> Tuple[np.ndarray, np.ndarray]:
    """Our table top's box (lower, upper) in TAMPURA's frame."""
    centre = np.array(sb_scene.shifted(
        np.array(sb_scene.OUR_TABLE_BASE) + [0, 0, sb_scene.TABLE_SLAB_CENTRE_ABOVE_BASE]))
    half = np.array(sb_scene.TABLE_SIZE) / 2.0
    return centre - half, centre + half


def clipped_floor_bounds() -> Tuple[np.ndarray, np.ndarray]:
    """sb_floor clip: the part of our table top inside their own table's
    outline, x and y (their TABLE_AABB at TABLE_POSE, panda_env_utils.py:709-
    713); in z our top's own slab, so the surface stays where it is."""
    ours_lo, ours_hi = table_top_bounds()
    their_centre = np.array(TABLE_POSE[0], dtype=float)
    their_lo = their_centre + np.array(TABLE_AABB.lower, dtype=float)
    their_hi = their_centre + np.array(TABLE_AABB.upper, dtype=float)
    lo = np.array([max(ours_lo[0], their_lo[0]), max(ours_lo[1], their_lo[1]), ours_lo[2]])
    hi = np.array([min(ours_hi[0], their_hi[0]), min(ours_hi[1], their_hi[1]), ours_hi[2]])
    if not np.all(hi[:2] > lo[:2]):
        raise ValueError("our table top and their table's outline do not overlap")
    return lo, hi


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


def create_floor_box(client, lower, upper):
    """sb_floor clip: a static collision box from lower to upper, find_dice's
    floor.  It lies inside the table slab (same top, same thickness), so its
    collision box adds nothing the slab does not already block.  Its visual is
    a 1 mm cube at its centre, buried in the slab: no renderer draws the box,
    so no image (depth, segmentation, colour) and no GUI view differs from the
    world without it."""
    lower, upper = np.asarray(lower, dtype=float), np.asarray(upper, dtype=float)
    collision_id = pbu.create_collision_shape(
        pbu.get_box_geometry(*(upper - lower)), client=client)
    visual_id = client.createVisualShape(
        shapeType=client.GEOM_BOX, halfExtents=[0.0005] * 3, rgbaColor=list(pbu.WHITE))
    body = pbu.create_body(collision_id, visual_id, client=client)
    pbu.set_pose(body, (tuple(float(v) for v in (lower + upper) / 2.0), (0, 0, 0, 1)),
                 client=client)
    return body


def setup_sb_world(robot, client, scene: sb_scene.SbScene, cache_dir: str,
                   vis: bool = False, start_conf: Optional[List[float]] = None,
                   floor_mode: str = 'table', grasps: str = 'top') -> World:
    """setup_world (env.py:683-722) for our scene: the same World, the same
    object order, the same open-gripper conf, our geometry.  The arm stands at
    start_conf (None: their home conf, as setup_world puts it)."""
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
    slab = create_table_slab(client)
    slab_centre = np.array(sb_scene.OUR_TABLE_BASE) + [0, 0, sb_scene.TABLE_SLAB_CENTRE_ABOVE_BASE]
    pbu.set_pose(slab, (sb_scene.shifted(slab_centre), (0, 0, 0, 1)), client=client)
    if floor_mode == 'table':
        floor = slab
        obstacles = [floor]
    else:
        # the floor their grid and their placement sampler read is the clipped
        # box; the whole top stays solid for every motion plan and grasp check
        # (they take `environment`).  look_sample_fn and the placement's ik
        # test `floor` alone, so for those two the top ends where the box ends.
        floor = create_floor_box(client, *clipped_floor_bounds())
        obstacles = [floor, slab]

    movable = []
    for obj in scene.objects:
        folder = box_models.write_box_model(cache_dir, obj.extents, grasps)
        body = box_models.create_box_body(client, folder, obj.color)
        pbu.set_pose(body, (sb_scene.shifted(obj.position), obj.orientation), client=client)
        movable.append(body)
        logging.debug(f"Created object {obj.name} with body {body}")

    client_id = len(CLIENT_MAP)
    CLIENT_MAP[client_id] = client

    pbu.set_joint_positions(robot, robot.get_group_joints(ARM_GROUP, client=client),
                            DEFAULT_ARM_POS if start_conf is None else start_conf,
                            client=client)
    pbu.set_joint_positions(robot, robot.get_group_joints(GRIPPER_GROUP, client=client),
                            OPEN_GRIPPER_POS, client=client)

    return World(client_id=client_id, robot=robot, environment=obstacles + movable,
                 floor=floor, objects=movable, categories=scene.categories())


def _optical(pose) -> Tuple[np.ndarray, np.ndarray]:
    """Position and optical axis (+z of the optical frame) of a pb_utils pose."""
    point, quat = pose
    return np.asarray(point, dtype=float), R.from_quat(quat).as_matrix()[:, 2]


class SbFindDiceEnv(FindDiceEnv):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.sb_setup = resolve_setup(self.config)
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
                seed=int(cfg['sb_seed']), n_occluders=str(cfg.get('sb_occluders', '1-4')),
                target=cfg.get('sb_target'),
                hide_from=self.sb_setup['sb_hide_from'])
        sc = self.sb_scene
        return {'categories': sc.categories(),
                'poses': [(sb_scene.shifted(o.position), tuple(o.orientation))
                          for o in sc.objects]}

    def get_problem_spec(self):
        """TAMPURA's problem, and under sb_goal held its reward without the
        at-home conjunct: their own `holding_die` expression (find_dice/env.py:
        993-1004, `And([holding_die, Atom("at-home")])`), taken from their
        reward, not written again.  A reward of another shape is refused.
        Predicates, streams and actions (go-home among them) are theirs,
        untouched."""
        spec = super().get_problem_spec()
        if self.sb_setup['sb_goal'] == 'held':
            parts = list(spec.reward.components) if isinstance(spec.reward, And) else []
            if len(parts) != 2 or parts[1] != Atom("at-home"):
                raise ValueError("sb_goal held: find_dice's reward is not `<the target held> and "
                                 f"at-home` ({spec.reward})")
            spec.reward = parts[0]
        return spec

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
        setup = self.sb_setup
        camera_mode = setup['sb_camera']
        if setup['sb_start'] == 'ours':
            if scene.start_joints is None:
                raise ValueError("sb_start ours: the scene carries no start joints")
            start_conf = [float(q) for q in scene.start_joints]
        else:
            start_conf = DEFAULT_ARM_POS      # their own list, as their text passes it
        world_args = dict(start_conf=start_conf, floor_mode=setup['sb_floor'],
                          grasps=setup['sb_grasps'])

        # SWAP 2: their robot class at our base pose, imaging through our camera
        # (the world's robot and the belief's sim robot alike)
        world_robot, world_client = sb_robot.setup_sb_robot(
            state_vis, camera_pose, camera_matrix, base_pose, camera_mode=camera_mode)
        sim_world_robot, sim_world_client = sb_robot.setup_sb_robot(
            belief_vis, camera_pose, camera_matrix, base_pose, camera_mode=camera_mode)
        possible_locations = None

        # SWAP 3: our world in place of setup_world
        self.world = setup_sb_world(world_robot, world_client, scene, cache_dir,
                                    vis=state_vis, **world_args)

        self.state = SceneState(self.world)
        self.sim_world = setup_sb_world(sim_world_robot, sim_world_client, scene,
                                        cache_dir, vis=belief_vis, **world_args)
        self.sim_world.objects = [
            store.add_typed(o, "physical") for o in self.sim_world.objects
        ]

        camera_image = self.world.robot.get_image(client=self.world.client)
        self.save_view(camera_image, 'first_view.png')
        if camera_mode == 'hand':      # what TAMPURA saw is its hand camera's; ours, for the report
            self.save_view(self.world.robot.fixed_camera.get_image(client=self.world.client),
                           'first_view_fixed.png')

        obs = obs_from_camera_image(
            self.sim_world.objects, self.world, camera_image, start_conf, store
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
            # the blocks this seed has, and --sb-occluders as asked (a count or a range)
            'n_occluders': int(scene.n_occluders),
            'n_occluders_range': str(self.config.get('sb_occluders', '1-4')),
            'target': scene.target, 'target_source': scene.target_source,
            'target_body': int(self.target_body),
            'hidden_by_oracle': list(scene.hidden),
            'target_in_first_image': self.target_symbol in obs.poses,
            'objects_in_first_image': sorted(
                scene.objects[self.sim_world.objects.index(s)].name for s in obs.poses),
            'grid_cells': len(b.get_all_voxels()),
            'grid_cells_unseen': len(grid.occupied),
            'objects_below_grid_x': [o.name for o in scene.objects
                                     if sb_scene.shifted(o.position)[0] < GRID_X_START],
            'object_positions_tampura_frame': {
                o.name: [round(v, 4) for v in sb_scene.shifted(o.position)]
                for o in scene.objects},
            'notes': list(scene.notes),
        }
        if scene.hide_from != 'fixed':     # the default record keeps its keys
            self.sb_info['hide_from'] = scene.hide_from
            self.sb_info['hidden_by_generator'] = list(scene.hidden_by_generator)
        self.sb_info.update(self.setup_record(scene, camera_image, start_conf, cache_dir, grid))
        return b, store

    def setup_record(self, scene, camera_image, start_conf, cache_dir, grid) -> dict:
        """What the comparison's checks read (C2_DECLARATION.md, step 0 and the
        measures): the switches, the start conf and what it touches, the two
        start views, the floor and the grid, each object's pixels in the first
        image, its footprint against the grid's start, its grasp count."""
        world, client = self.world, self.world.client
        setup = self.sb_setup
        seg = np.asarray(camera_image.segmentationMaskBuffer)[:, :, 0].astype(int)
        pixels = {o.name: int(np.sum(seg == int(body)))
                  for o, body in zip(scene.objects, world.objects)}
        # the box itself (sb_scene.footprint_near_edge_x), the measure of the scene check
        # before the runs; pybullet's AABB of the mesh body, about 2 mm wider, beside it
        near_edge = {o.name: round(sb_scene.footprint_near_edge_x(o), 5) for o in scene.objects}
        body_edge = {o.name: round(float(pbu.get_aabb(body, client=client).lower[0]), 5)
                     for o, body in zip(scene.objects, world.objects)}
        touched = sorted(
            o.name for o, body in zip(scene.objects, world.objects)
            if client.getClosestPoints(bodyA=int(world.robot.body), bodyB=int(body),
                                       distance=0.0))
        floor_aabb = pbu.get_aabb(self.sim_world.floor, client=self.sim_world.client)
        record = {
            'setup': dict(setup, sb_setup=self.config.get('sb_setup')),
            'start_conf': [float(q) for q in start_conf],
            'home_conf': [float(q) for q in DEFAULT_ARM_POS],
            'start_conf_touches': touched,
            'floor_aabb': [[round(float(v), 5) for v in floor_aabb.lower],
                           [round(float(v), 5) for v in floor_aabb.upper]],
            'grid_aabb': [[round(float(v), 5) for v in grid.aabb.lower],
                          [round(float(v), 5) for v in grid.aabb.upper]],
            'pixels_in_first_image': pixels,
            'target_pixels_in_first_image': pixels[scene.target],
            'pixels_in_our_first_image': dict(scene.our_first_pixels),
            'target_pixels_in_our_first_image': scene.our_first_pixels.get(scene.target),
            'target_replica': scene.replica_target,
            'target_matches_replica': scene.target == scene.replica_target,
            'footprint_near_edge_x': near_edge,
            'footprints_below_grid_x': sorted(n for n, x in near_edge.items()
                                              if x < GRID_X_START),
            'body_aabb_near_edge_x': body_edge,
            'grasps_per_object': {
                o.name: len(os.listdir(os.path.join(
                    box_models.write_box_model(cache_dir, o.extents, setup['sb_grasps']),
                    'grasps')))
                for o in scene.objects},
            'scene_redraws': int(scene.redraws),
            # for the comparison with our own run's first eye record (the tables' scene check)
            'frame_shift': [float(v) for v in sb_scene.SHIFT],
            'object_positions_our_frame': {
                o.name: [round(float(v), 5) for v in o.position] for o in scene.objects},
        }
        # the two start views: their hand camera at the start conf, and our arm
        # camera where our driver takes its first image (both in their frame)
        hand_at, hand_axis = _optical(world.robot.hand_camera.get_pose(client=client))
        view = {'hand_camera_position': [round(float(v), 5) for v in hand_at],
                'hand_camera_axis': [round(float(v), 5) for v in hand_axis]}
        if scene.arm_camera_pose is not None:
            ours = np.asarray(scene.arm_camera_pose, dtype=float)
            ours_at = np.asarray(sb_scene.shifted(ours[:3, 3]))
            ours_axis = ours[:3, 2] / np.linalg.norm(ours[:3, 2])
            cos = float(np.clip(np.dot(hand_axis, ours_axis), -1.0, 1.0))
            view.update({
                'our_arm_camera_position': [round(float(v), 5) for v in ours_at],
                'our_arm_camera_axis': [round(float(v), 5) for v in ours_axis],
                'position_gap_mm': round(1000.0 * float(np.linalg.norm(hand_at - ours_at)), 3),
                'axis_gap_deg': round(float(np.degrees(np.arccos(cos))), 4)})
        record['start_view'] = view
        return record


register_env(TASK_NAME, SbFindDiceEnv)
