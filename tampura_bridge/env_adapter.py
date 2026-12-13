"""#P4 B2: our env over TAMPURA's executing world (PAPER_AUDIT.txt P4.4 B2).

A subclass of BoxelTestEnv through B3(b)'s adopt-existing-client path: it
adopts their executing client (client 0, BF#4 (d)), registers the bodies of
their World from its identity map (their world.objects and
world.categories, the map their obs_from_camera_image applies, env.py:70-73)
and builds the plan twin in a fresh DIRECT client with their own
construction functions (the URDF, create_default_env, create_ycb).  It
declares the D4 eye, the window W (free space, placement), the height of
the full grid and voxbox (GRID_TOP_M) and, with --grid-xy tampura, their
x and y region (grid_window) from task_spec, gives the shadow
caster their shortened table (BF#64) and points it at the plan twin
(B3(c)), overrides the oracle to raise and
update_object_positions as a counted no-op (G16), and reset() to raise.
It overrides nothing that touches perception, boxel generation or the
plan-twin sync: those run as BoxelTestEnv's own code.

The object table carries no pose, orientation or AABB of any body (G8(a)):
ObjectInfo.size is the CLASS size from task_spec (D8's auto_cell input),
position and orientation stay None, and reading position raises (G16,
PoselessObjectInfo).
"""
from collections import Counter

import numpy as np
from pybullet_utils import bullet_client

from world import uniform_grid
from world.boxel_env import BoxelTestEnv
from world.boxel_types import ObjectInfo
from tampura_bridge import bridge_page, gate_hooks, task_spec


def _wrap_client(client_id):
    """A BulletClient over an existing connection, without owning it (its
    __del__ disconnects only a client its own process created)."""
    bc = bullet_client.BulletClient.__new__(bullet_client.BulletClient)
    bc._shapes = {}
    bc._pid = None
    bc._client = client_id
    return bc


def shadow_table_ranges():
    """The shadow caster's table as ((x_min, x_max), (y_min, y_max)): their
    shortened table (panda_env_utils.get_shortened_table_dims, the region
    their place sampler draws from and the table D8's window W was cut
    from, BF#11 (e)), read from their module.  BF#64: with W as the
    caster's table, a cup their generator put outside W cast a shadow
    clipped to nothing, and the die under it was never looked for."""
    from tampura_environments.panda_utils.panda_env_utils import (
        get_shortened_table_dims)
    pose, width, length, _ = get_shortened_table_dims()
    cx, cy = pose[0][0], pose[0][1]
    return ((cx - width / 2.0, cx + width / 2.0),
            (cy - length / 2.0, cy + length / 2.0))


def visibility_ranges():
    """TAMPURA's visibility region in x and y as ((x_min, x_max), (y_min,
    y_max)): find_dice/env.py:89-100 (SceneBelief.visibility_aabb) over their
    table, panda_env_utils' TABLE_AABB at TABLE_POSE (the floor their
    setup_world builds), read from their module: x from
    task_spec.VISIBILITY_X_LOW to the table's far edge minus
    task_spec.VISIBILITY_X_FAR_MARGIN, y the table's whole width.  On their
    table x 0.37 to 0.815, y -0.61 to 0.61 (Hani 13 Dec 2026, --grid-xy)."""
    from tampura_environments.panda_utils.panda_env_utils import (
        TABLE_AABB, TABLE_POSE)
    cx, cy = TABLE_POSE[0][0], TABLE_POSE[0][1]
    return ((task_spec.VISIBILITY_X_LOW,
             cx + TABLE_AABB.upper[0] - task_spec.VISIBILITY_X_FAR_MARGIN),
            (cy + TABLE_AABB.lower[1], cy + TABLE_AABB.upper[1]))


class PoselessObjectInfo(ObjectInfo):
    """The bridge's object table entry: no pose (G8(a)).  Reading position
    is the oracle path (G2, G16) and raises; it may only be set to None."""

    @property
    def position(self):
        gate_hooks.oracle_called('ObjectInfo.position')

    @position.setter
    def position(self, value):
        if value is not None:
            gate_hooks.oracle_called('ObjectInfo.position set')


def symbol_names(categories):
    """Object symbols from the scene's category labels: the category
    itself when it occurs once, else category_k in scene order."""
    totals = Counter(categories)
    seen = Counter()
    names = []
    for cat in categories:
        if totals[cat] == 1:
            names.append(cat)
        else:
            names.append(f"{cat}_{seen[cat]}")
            seen[cat] += 1
    return names


class TampuraWorldEnv(BoxelTestEnv):
    """BoxelTestEnv adopting the executing world of their FindDiceEnv."""

    # Display only, for the page's view of the boxels (page_boxels.py): where
    # the robot stands in their world, the origin (task_spec.py, TABLE_TOP_Z's
    # note).  Our own scene's _ROBOT_BASE_XY is not theirs and is left as it is.
    PAGE_ROBOT_BASE_XY = (0.0, 0.0)

    # The plan twins stay upright at identity here (gate G8(c)): the turn of
    # our own table (BoxelTestEnv.PLAN_TWIN_YAW) waits on Hani's written OK
    # for find_dice (rule 12).
    PLAN_TWIN_YAW = False

    # cc_segfix (10 Dec 2026): the own segmentation (world/own_eye.py) is
    # not used on find_dice; a change to the bridge waits on Hani's OK.
    OWN_SEGMENTATION = False

    # The height of the full grid and voxbox on Find Die (Hani 13 Dec 2026):
    # a fixed 8.1 cm on every instance (task_spec.GRID_TOP_M).
    GRID_TOP_M = task_spec.GRID_TOP_M

    def __init__(self, world, gui: bool = False):
        self._world = world
        super().__init__(
            gui=gui,
            camera_position=np.array(task_spec.EYE_POSITION),
            camera_target=np.array(task_spec.EYE_TARGET),
            camera_up=np.array(task_spec.EYE_UP),
            image_width=task_spec.EYE_WIDTH,
            image_height=task_spec.EYE_HEIGHT,
            fov=task_spec.EYE_FOV_DEG,
            near_plane=task_spec.EYE_NEAR,
            far_plane=task_spec.EYE_FAR,
            adopt_client=world.client._client,
        )
        self.shadow_raycast_client = self.plan_client_id
        self.pick_contact_floor = task_spec.PICK_CONTACT_FLOOR
        self.reach_envelope = task_spec.REACH_ENVELOPE
        # The page beside their window (bridge_page.py; display only), when
        # the driver started one and this env has the window: BoxelTestEnv's
        # two hand-overs then give it copies of the renders made anyway.
        # None in every other run, and then nothing differs.
        self._page = bridge_page.page_for(gui)

    def _adopt_scene(self):
        from tampura_environments.panda_utils.panda_env_utils import (
            create_default_env, create_ycb)
        from tampura_environments.panda_utils.robot import PANDA_PATH
        w = self._world
        # D8: the window W bounds free space and placement; their table top
        # is z = 0.  The shadow caster takes their shortened table, as ours
        # takes the logical table while free space keeps the safe ranges
        # (BoxelTestEnv.__init__).  BF#64: their generator puts cups, and
        # the die under one, outside W, and a shadow clipped to W came out
        # empty or reversed, so those hiding places left the model.
        self.table_surface_height = task_spec.TABLE_TOP_Z
        self.table_x_range, self.table_y_range = shadow_table_ranges()
        self._SAFE_TABLE_X_RANGE = tuple(task_spec.WINDOW_X)
        self._SAFE_TABLE_Y_RANGE = tuple(task_spec.WINDOW_Y)
        self._tray_xy = None
        self.categories = {}

        # The plan twin, built in the plan client alone with their own
        # construction code: the table and its frame (static, never
        # synced after this), their Panda from its URDF, one YCB body per
        # task object.
        self._plan_bc = _wrap_client(self.plan_client_id)
        plan_floor, _ = create_default_env(client=self._plan_bc)
        floor = w.floor
        none = np.zeros(3)
        for name in ('plane', 'table'):
            # Their world has no ground plane; main() names both supports,
            # so both names map to their table (one body, one twin).
            self.objects[name] = PoselessObjectInfo(
                object_id=floor, name=name, position=None, orientation=None,
                size=none, is_visible=False, is_occluder=False)
        self._plan_register_twin(floor, plan_floor)
        robot = w.robot.body
        self.objects['robot'] = PoselessObjectInfo(
            object_id=robot, name='robot', position=None, orientation=None,
            size=none, is_visible=False, is_occluder=False)
        self.plan_robot_id = self._plan_load_urdf(robot, PANDA_PATH,
                                                  useFixedBase=True)
        names = symbol_names(list(w.categories))
        for body, cat, name in zip(w.objects, w.categories, names):
            self.objects[name] = PoselessObjectInfo(
                object_id=body, name=name, position=None, orientation=None,
                size=np.array(task_spec.CLASS_EXTENTS[cat]),
                is_visible=False,
                is_occluder=cat != task_spec.TARGET_CATEGORY,
                # BF#65 option 1 (D6, M2): the class's declared cavity
                # (task_spec.HOLLOW_CAVITY, measured from their collision
                # mesh, BF#4 (b)); class knowledge like size, no pose.  Used
                # only with --interior-regions on (interior_regions.py).
                cavity=(np.array(task_spec.HOLLOW_CAVITY[cat])
                        if cat in task_spec.HOLLOW_CAVITY else None))
            self.categories[name] = cat
            self._plan_register_twin(
                body, create_ycb(cat, use_concave=True, client=self._plan_bc))

    def target_symbol(self):
        """The one object symbol whose category is task_spec's target
        category (G10's pin)."""
        found = [n for n, c in self.categories.items()
                 if c == task_spec.TARGET_CATEGORY]
        if len(found) != 1:
            raise RuntimeError(f"expected one {task_spec.TARGET_CATEGORY!r} "
                               f"object, found {found}")
        return found[0]

    def task_body_ids(self):
        return frozenset(self.objects[n].object_id for n in self.categories)

    def grid_window(self):
        """The x and y ranges the full grid and voxbox are cut from on Find
        Die (--grid-xy, Hani 13 Dec 2026): w, the window W (D8); tampura,
        their visibility region (visibility_ranges).  Either is then cut at
        the arm's flat reach (BoxelTestEnv._grid_xy_ranges); a place stays
        inside W (annotate_free_space_surface)."""
        if uniform_grid.GRID_XY != 'tampura':
            return tuple(self._SAFE_TABLE_X_RANGE), tuple(self._SAFE_TABLE_Y_RANGE)
        x_range, y_range = visibility_ranges()
        print(f"  [grid] --grid-xy tampura: their visibility region x {x_range[0]:.3f} "
              f"to {x_range[1]:.3f}, y {y_range[0]:.3f} to {y_range[1]:.3f} m "
              f"(find_dice/env.py 89-100), before the cut at the arm's flat reach")
        return x_range, y_range

    # ----- G16 ------------------------------------------------------------

    def oracle_detect_objects(self, *args, **kwargs):
        gate_hooks.oracle_called('oracle_detect_objects')

    def update_object_positions(self):
        gate_hooks.count_update_object_positions()

    def reset(self, *args, **kwargs):
        raise RuntimeError("the adopted world is TAMPURA's; it is never reset")
