"""The world stages of one episode: the size that sets the partition's cell,
the settled world, the first observation and the boxel registry.

main() of test_full_pipeline.py calls build_world, first_observation and
build_registry in this order, each with the episode state `st`
(episode_state.py) and the environment. test_full_pipeline imports every
name of this file, and callers import them from there.
"""
import sys

import numpy as np

from sensing import arm_eye
from console import gui_page
from world import interior_regions
from world import uniform_grid
from world.boxel_data import BoxelData, BoxelRegistry, BoxelType
from world.cell_merger import merge_free_space_cells
from acting.execution import record_initial_detections
from console.page_boxels import show_on_page
from console.visualization import BoxelVisualizer


def partition_extent(objects, target_extent=None):
    """Audit #66/#67, C-09: the largest object size that sets auto_cell.

    Plane, table, robot, trays and bodies without a size are left out.
    An occluder counts with its own size: the scene puts it in view.  A
    target (any other body) counts with target_extent, its class's
    declared size bound, when the scene declares one, so a hidden
    target's true size never sets the partition.  Without a declared
    bound a target counts with its own size: scenes without occluders
    (every target in view), the bridge's env (its sizes are task_spec's
    class sizes already) and custom SceneConfigs.
    """
    max_extent = 0.0
    for name, info in objects.items():
        if name in ("plane", "table", "robot"):
            continue
        if getattr(info, "is_tray", False):
            continue
        if info.size is None:
            continue
        if target_extent is not None and not info.is_occluder:
            max_extent = max(max_extent, float(target_extent))
            continue
        max_extent = max(max_extent, float(np.max(info.size)))
    return max_extent


def build_world(st, env):
    # audit #10 — uniform-grid baseline.  Toggle BoxelTestEnv's
    # free-space dispatch and (re)build the lattice at the requested
    # cell size before any boxel/registry work in Phase 2.  Default
    # path (baseline='semantic') leaves env.use_uniform_grid=False, so
    # generate_free_space falls through to the octree pipeline as before.
    # Audit #66 (Plan A) — auto-tune cell size to fit the largest
    # object AABB.  Default uniform cell 0.05 m is smaller than default
    # occluders (6-7 cm wide, 12-16 cm tall), so under uniform mode
    # every (boxel_fits ?occluder ?cell) atom is unsatisfiable on all
    # 3 axes (streams.py:369), the place precondition can't ground,
    # and PDDLStream loops searching for a plan that cannot exist
    # (logs/run_2026-05-09_10-48-13/: 2480 cells, 2472 boxel_fits,
    # iter-1 Cost: inf).  Largest AABB axis is the OCCLUDER HEIGHT,
    # so auto_cell ~ 0.17 m for the default scene.  Headroom +0.01 m
    # for PyBullet contact margin.  Acts as a SAFETY GUARD: if the
    # user passes --uniform-cell-size already >= auto_cell, keep it;
    # otherwise bump up.
    #
    # Audit #67 follow-up — also propagate the same value to the
    # semantic octree's min_resolution so both baselines have the
    # SAME smallest possible boxel size.  Without this match, the
    # octree subdivides down to its 0.035 m default while uniform
    # uses 0.06-0.17 m cells — the comparison ends up dominated by
    # grounding cost (number of cells), not the underlying
    # discretization strategy.  We compute effective_cell
    # unconditionally and apply it to whichever baseline is active.
    # C-09: a target counts with the scene's declared size bound when it
    # has one (SceneConfig.target_extent), not with a hidden body's own size.
    max_extent = partition_extent(
        env.objects, getattr(st.opts.scene_config, 'target_extent', None))
    # Hani 11 Dec 2026: the automatic size is a whole number of centimetres:
    # the largest size + 1 cm, rounded UP to the next whole centimetre, on our
    # table and on the bridge alike.  The 1e-6 cm keeps float noise from
    # adding a centimetre: (0.13 + 0.01) * 100 is 14.000000000000002 and stays
    # 14 cm.  The result is the whole centimetre's own double: 9 cm + 1 cm is
    # exactly 0.10 (the plain sum 0.09 + 0.01 is 0.09999999999999999), which
    # meets the octree's 10 cm nodes exactly (world/free_space.py splits a
    # node only while its longest side is above this size).
    auto_cell = float(np.ceil((max_extent + 0.01) * 100.0 - 1e-6)) / 100.0
    # Audit #66/#67: a uniform cell smaller than the largest object makes
    # (boxel_fits ?occluder ?cell) ungroundable, so uniform is always
    # clamped to auto_cell.  Semantic free space MERGES (CellMerger), so
    # open regions stay large-boxel even at a fine leaf floor — the #67
    # clamp on semantic existed only to keep it comparable to uniform at
    # equal resolution.  Audit #77: an EXPLICIT --min-boxel-size opts out
    # of that clamp (raw, may go below auto_cell); unset keeps the #67
    # default so existing #9/#10 comparisons are unchanged.
    if st.opts.baseline == 'uniform' and uniform_grid.CELL_M is not None:
        # Hani 10 Dec: --grid-cell-cm, the cell is the asked size exactly, not
        # bumped up to the biggest object; a block bigger than a cell covers
        # several (world/uniform_grid.py at CELL_M).
        effective_cell = uniform_grid.CELL_M
        print(f"  [grid-cell-cm] the cell is {effective_cell * 100:.1f} cm as asked "
              f"(the automatic size would be {auto_cell * 100:.1f} cm)")
    elif st.opts.baseline == 'uniform':
        effective_cell = max(st.opts.uniform_cell_size, auto_cell)
    elif st.opts.min_boxel_size is None:
        effective_cell = auto_cell
    else:
        effective_cell = st.opts.min_boxel_size
    print(f"  [audit-66/67] Effective minimum boxel size: "
          f"{effective_cell:.3f} m (largest seen or declared object size "
          f"{max_extent:.3f} m + 0.01 m headroom, rounded up to a whole cm).")
    if st.opts.baseline != 'uniform' and st.opts.min_boxel_size is not None:
        rel = "below" if st.opts.min_boxel_size < auto_cell else "at/above"
        print(f"  [audit-77] semantic leaf floor set to explicit "
              f"--min-boxel-size {st.opts.min_boxel_size:.3f} m "
              f"({rel} auto_cell {auto_cell:.3f} m).")

    if st.opts.baseline == 'uniform':
        env.use_uniform_grid = True
        # Rebuilt at every cell size, now that the robot is loaded: the grid's
        # window is cut at the arm's flat reach (boxel_env._grid_xy_ranges,
        # Hani 13 Dec 2026), which the generator made before the robot cannot do.
        env.set_uniform_cell_size(effective_cell)
    else:
        # Semantic octree — clamp the minimum leaf size to
        # effective_cell so leaves can't be smaller than uniform's
        # cells.  Larger leaves are still allowed (CellMerger keeps
        # collapsing same-colour neighbours).
        env.free_space_generator.min_resolution = effective_cell

    # audit #77 — run_config logs the REQUESTED --min-boxel-size (None
    # when unset); also record the resolution ACTUALLY used so
    # timing_summary.json / aggregated.csv carry it.  report_run_outcome
    # serialises this same dict later, so the mutation propagates.
    if st.opts.run_config is not None:
        st.opts.run_config["effective_min_boxel_size"] = round(effective_cell, 4)
        if "hide_from" in st.opts.run_config:   # our own table scene: how often its draw was repeated (world/hide_from.py)
            st.opts.run_config["hide_from_redraws"] = int(getattr(env, 'hide_from_redraws', 0))
            st.opts.run_config["hide_from_seen_refused"] = int(getattr(env, 'hide_from_seen_refused', 0))

    # Path 9, --eye arm: the arm stands at its start configuration before the
    # settle (scene construction; an adopted world is not moved), and after it
    # the overview camera is the arm camera: there for the first image, and
    # where the arm stands for every later image and cast (follow_arm).
    if st.setup.eye == 'arm':
        arm_eye.place_arm(env, st.setup.eye_start)
    if arm_eye.fixed_only():
        # --eye fixed: the arm stands at the planner's home configuration
        # (q_home; modes_from_args: the caller's home joints, else REST_POSES)
        # before the first image, as with the arm camera.  The fixed camera's
        # first look is taken with the arm where the plan says it is.
        arm_eye.place_arm(env, st.setup.home_joints)
    # Let settle: 50 steps at 240 Hz ≈ 0.2 s.  Enough for the loaded
    # Panda + cubes to reach static equilibrium after spawning.
    for _ in range(50):
        env.step_simulation()
    env.update_object_positions()
    if st.setup.eye == 'arm':
        _cam = arm_eye.use_start_view(env)
        st.setup.eye_camera_pose = _cam['camera_pose']
        print(f"  [eye] the overview camera is the arm camera at the start "
              f"configuration: {np.round(_cam['camera_position'], 3).tolist()}")
        arm_eye.follow_arm(env)
        # The hidden regions' rules for the shadows (Hani, 10 Dec 2026): split
        # where the caster hides only part of the box, never into a piece
        # under the minimum boxel size, and merged with no x or y side over
        # the limit (world/shadow_calculator.py).
        env.shadow_calculator.split_min_side = arm_eye.min_boxel_side(env)
        env.shadow_calculator.max_fragment_side = arm_eye.HIDDEN_MAX_SIDE_M
    if arm_eye.fixed_only():
        # --eye fixed (Hani 12 Dec 2026): the fixed camera stays the env's
        # camera as the env made it.  Its pose is kept for the unseen space
        # of the first picture, and the hidden regions follow the same rules
        # as with the arm camera (split and merge limits above).
        st.setup.eye_camera_pose = arm_eye.use_fixed_view(env)
        print(f"  [eye] the only camera is the fixed overview camera at "
              f"{np.round(np.asarray(env.camera_position, dtype=float), 3).tolist()}; "
              f"the hand camera renders nothing")
        env.shadow_calculator.split_min_side = arm_eye.min_boxel_side(env)
        env.shadow_calculator.max_fragment_side = arm_eye.HIDDEN_MAX_SIDE_M

    # Audit #29: single-shot sanity log.  Placement in
    # ``_hidden_xy_positions`` already uses 8-corner raycasts against
    # the spawned occluders, so if the scene loaded at all the hidden
    # targets were raycast-verified occluded at spawn time.  We still
    # run one ``oracle_detect_objects`` pass AFTER physics settle to
    # catch any drift, but we do NOT retry — a mismatch here is either
    # a placement-vs-oracle logic bug worth investigating, or sub-mm
    # settling drift that does not affect downstream behaviour.
    required_hidden = int(getattr(st.opts.scene_config, 'n_hidden_targets', 0) or 0)
    if required_hidden > 0 and st.opts.oracle_phases:
        visible, _ = env.oracle_detect_objects()
        target_names = [
            name for name, info in env.objects.items()
            if not info.is_occluder
            and name not in ("plane", "table", "robot")
        ]
        hidden_now = sum(1 for t in target_names if t not in visible)
        if hidden_now >= required_hidden:
            print(f"  Hidden-target guarantee OK: {hidden_now}/"
                  f"{len(target_names)} hidden "
                  f"(requested >= {required_hidden}, "
                  f"seed={st.opts.scene_config.seed}).")
        else:
            print(f"  [warn] Hidden-target post-spawn check: "
                  f"{hidden_now}/{required_hidden} hidden "
                  f"(placement was raycast-verified; mismatch likely "
                  f"from physics settling drift). Continuing without "
                  f"retry.", file=sys.stderr)

    st.setup.robot_id = env.objects["robot"].object_id
    print(f"Robot ID: {st.setup.robot_id}")

    # #P4 B3(c): the caller's read-only check between the settle and the
    # first render (the bridge's D9 hook; it steps and moves nothing).
    if st.opts.after_settle is not None:
        st.opts.after_settle(env)


def first_observation(st, env):
    # =========================================================
    # PHASE 2: Boxel Calculation (fast, no visualization)
    # =========================================================
    # Perception pipeline:
    #   1. Camera observation → occupied boxels (objects + shadows they cast)
    #   2. Free-space generation → fills unoccupied table surface with boxels
    #   3. Cell merging → collapses adjacent free-space cells into fewer,
    #      larger boxels so the planner's search space stays tractable
    # The combined set gives the planner a complete spatial model of the
    # table surface: where objects are, where shadows are, and where
    # the robot can safely place things.
    print("\n--- Phase 2: Calculating Boxels ---")
    _rule = None
    # Voxel info (Hani 12-13 Dec, --grid-scope cells): the unknown cells come
    # from this first image's rays alone (below); no shadow, no unseen part,
    # no seen rule.
    _voxel = uniform_grid.cells_only(env)
    if st.setup.eye == 'arm' and not _voxel:
        # The seen rule (arm_eye.SEEN_WHEN_NO_ROOM) acts on this first picture
        # only: on its shadows, cast in the scan below, and on its unseen
        # space, in the unseen space's window.  None when it is off or the
        # scene declares no object size.
        _rule = arm_eye.seen_rule(st.setup.eye_camera_pose, st.opts.scene_config,
                                  env.table_surface_height, env._SAFE_TABLE_X_RANGE,
                                  env._SAFE_TABLE_Y_RANGE)
        if _rule is not None:
            env.shadow_calculator.seen_rule = _rule
    try:
        obs = env.get_camera_observation()
    finally:
        if _rule is not None:
            env.shadow_calculator.seen_rule = None
    all_known = obs.boxels
    if st.setup.eye == 'arm' and not _voxel:
        # Path 9, --eye arm (PLAN 11.16): the part of the safe window the
        # first image does not show joins the known boxels as hidden regions,
        # as high as arm_eye.unseen_height says and split no finer than the
        # minimum boxel size, so free space at the table top is made only
        # where the image showed the table.
        _unseen = arm_eye.unseen_boxels(
            st.setup.eye_camera_pose, env._SAFE_TABLE_X_RANGE, env._SAFE_TABLE_Y_RANGE,
            env.table_surface_height, arm_eye.unseen_height(env),
            floor=arm_eye.min_boxel_side(env), known=all_known, rule=_rule)
        all_known = all_known + _unseen
        print(f"  [eye] {len(_unseen)} unseen regions: the part of the table "
              f"the first image does not show")
        if _rule is not None:
            print(f"  [eye] seen rule: "
                  f"{_rule.dropped['unseen']} unseen and {_rule.dropped['shadow']} shadow "
                  f"voxel(s) the first image shows but for a part that cannot hold a whole "
                  f"{_rule.side * 100:.1f} cm cube are taken out whole, from the hidden regions "
                  f"and from the free space")
            for _lo, _hi, _kind in _rule.excluded:
                print(f"  [eye]   taken out ({_kind}): x {_lo[0]:+.3f}..{_hi[0]:+.3f} "
                      f"y {_lo[1]:+.3f}..{_hi[1]:+.3f} z +{(_lo[2] - env.table_surface_height) * 100:.1f}"
                      f"..+{(_hi[2] - env.table_surface_height) * 100:.1f} cm")
        _long = [b.id for b in all_known if b.boxel_type == BoxelType.SHADOW
                 and np.any((np.asarray(b.max_corner) - np.asarray(b.min_corner))[:2]
                            > arm_eye.HIDDEN_MAX_SIDE_M + 1e-9)]
        if _long:
            print(f"  [eye] over the {arm_eye.HIDDEN_MAX_SIDE_M * 100:.0f} cm limit and kept "
                  f"whole (the minimum boxel size, "
                  f"{arm_eye.min_boxel_side(env) * 100:.1f} cm, allows no halving): {_long}")
    if arm_eye.fixed_only() and not _voxel:
        # --eye fixed: the part of the safe window the fixed camera's first
        # image does not show is hidden too, by the arm camera's own rule
        # (arm_eye.unseen_boxels; no seen rule here).
        _unseen = arm_eye.unseen_boxels(
            st.setup.eye_camera_pose, env._SAFE_TABLE_X_RANGE, env._SAFE_TABLE_Y_RANGE,
            env.table_surface_height, arm_eye.unseen_height(env),
            floor=arm_eye.min_boxel_side(env), known=all_known)
        all_known = all_known + _unseen
        print(f"  [eye] {len(_unseen)} unseen regions: the part of the table "
              f"the fixed camera's first image does not show")
    if _voxel:
        # Every cell judged on this first image by the camera's rays: where a
        # ray stops comes from the depth image, which object stopped it from
        # our own segmentation (uniform_grid.ray_unknown_cells).  A block is
        # an occluder when it hides some cell.  Hani 13 Dec 2026: the points inside
        # a seen solid block's known model are not tested (uniform_grid.solid_model).
        # Hani 13 Dec 2026, the height limit (both arms): the grid reaches 1 cm above
        # the tallest seen object and the target's model (BoxelTestEnv.grid_band;
        # the Find Die bridge's own values, --grid-height).
        env.set_grid_band(*env.grid_band(
            [b for b in all_known if b.boxel_type == BoxelType.OBJECT],
            [st.setup.target_name]))
        _view, _proj = env._view_and_projection_matrices()
        _cells = uniform_grid.ray_unknown_cells(
            env, obs.depth_image, obs.seg_mask, _view, _proj,
            objects=[b for b in all_known if b.boxel_type == BoxelType.OBJECT])
        # Hani 13 Dec 2026: "if we know that a cup is holow from its 3d model, then we
        # skip the ray test for that region": every cell that shares volume with a seen
        # hollow body's cavity is unknown, its occluder that body (none on our own table).
        _cells = uniform_grid.with_cavity_cells(
            env, _cells, [b for b in all_known if b.boxel_type == BoxelType.OBJECT])
        _by = {c.created_by_object for c in _cells if c.created_by_object}
        for b in all_known:
            if b.boxel_type == BoxelType.OBJECT:
                b.is_occluder = b.id in _by
                b.shadow_boxel_ids = [c.id for c in _cells if c.created_by_object == b.id]
        all_known = all_known + _cells
        print(f"  [grid {uniform_grid.SCOPE}] {len(_cells)} unknown cells of "
              f"{env.uniform_grid_generator.cell_size:.3f} m by the first image's rays"
              + (", any ray hidden" if uniform_grid.HIDDEN_SHARE is None else
                 f", more than {uniform_grid.HIDDEN_SHARE:.0%} of a slice hidden"))
    elif uniform_grid.whole(env):
        # Hani 8 Dec: --grid-scope all.  Every hidden region (shadows and the
        # part the first image misses) becomes the whole lattice cells it
        # shares volume with; free space below is the cells left over.
        _n_hidden = sum(1 for b in all_known if b.boxel_type == BoxelType.SHADOW)
        all_known = uniform_grid.to_unknown_cells(env, all_known)
        _n_cells = sum(1 for b in all_known if b.boxel_type == BoxelType.SHADOW)
        print(f"  [grid {uniform_grid.SCOPE}] {_n_hidden} hidden regions -> {_n_cells} unknown "
              f"cells of {env.uniform_grid_generator.cell_size:.3f} m"
              + ("" if uniform_grid.HIDDEN_SHARE is None else
                 f", each more than {uniform_grid.HIDDEN_SHARE:.0%} hidden (--grid-hidden-rule 5pct)"))
    # The seen rule (Hani, 11 Dec 2026, "just exclcude the entire bb from
    # shaodw and free before the first reboxelize"): the boxes it dropped are
    # obstacles of this first free space only, never boxels of the planner
    # (not in all_known).
    _excluded = []
    if _rule is not None:
        _excluded = [BoxelData(boxel_type=BoxelType.SHADOW, min_corner=lo, max_corner=hi)
                     for lo, hi, _ in _rule.excluded]
    free_boxels = env.generate_free_space(all_known + _excluded, visualize=False)
    # audit #10 — uniform baseline produces a strict static lattice;
    # CellMerger would collapse adjacent uniform cubes back into
    # variable-sized rectangles, defeating the uniform property.  Skip
    # merging under that mode; semantic mode keeps the merge as before
    # (octree leaves benefit from collapse).
    merged_free = (free_boxels if env.use_uniform_grid
                   else merge_free_space_cells(free_boxels))
    # Free-space geometry is stateless until here; tag table-contact info
    # so the planner can emit (on_surface ?b) for place actions (audit #35).
    env.annotate_free_space_surface(merged_free)
    st.setup.all_boxels = all_known + merged_free
    print(f"  Calculated {len(st.setup.all_boxels)} boxels")


def build_registry(st, env, overlay_bodies):
    # =========================================================
    # PHASE 3: Create Registry
    # =========================================================
    # The registry is the single source of truth for spatial reasoning.
    # It assigns stable IDs, classifies boxels by type, and records
    # parent relationships (which occluder created which shadow).
    # Both the PDDL planner and the execution layer reference the same
    # registry, ensuring symbolic names map to consistent geometry.
    print("\n--- Phase 3: Creating BoxelRegistry ---")
    # Post-#35: producers emit BoxelData with semantic IDs (object name for
    # OBJECT, "shadow_of_<name>" for SHADOW) and parent linkage already set.
    # Free-space cells arrive with empty IDs; add_boxel assigns "free_NNN".
    st.setup.registry = BoxelRegistry()
    for bd in st.setup.all_boxels:
        st.setup.registry.add_boxel(bd)
    # cc_segfix: the own segmentation associates clusters with the belief's
    # object boxels, and knows the held object by the name the plan picked.
    from world import own_eye
    _eye = own_eye.eye_of(env)
    _eye.belief_boxes = lambda: {
        b.id: (np.asarray(b.min_corner, dtype=float), np.asarray(b.max_corner, dtype=float))
        for b in st.setup.registry.get_object_boxels()}
    _eye.held_name = lambda: getattr(getattr(st, 'hand', None), 'held_name', None)
    # M8 A: the initial registrations' pose radius (no-op, no render,
    # while every switch is OFF).
    record_initial_detections(env, st.setup.registry)
    # BF#65 option 1 (D6, M2; no-op with the switch off): every registered
    # object whose class declares a cavity that holds a target class gets
    # its interior region, unknown, before the shadow list below is taken,
    # so it is wired like any fragment (belief, census, facts).  BF#65 (d):
    # a target the first render shows INSIDE a standing cover's box leaves
    # the registry again and is recorded as seen under that cover.
    if interior_regions.ENABLED:
        interior_regions.cast_first_observation(env, st.setup.registry, [st.setup.target_name])
    # Hani 9 Dec: --grid-scope cells (no-op in every other run).  The seen
    # cells with a block in them get their record, and every cell names the
    # blocks that stand in it.
    uniform_grid.label_cells(env, st.setup.registry)
    st.setup.registry.save_to_json("boxel_data.json")
    if st.opts.run_logger:
        st.opts.run_logger.save_artefact("boxel_data.json")

    # Extract the two categories the planner cares about:
    # - shadows: regions that might hide the target (must be sensed)
    # - occluders: objects blocking those shadows (must be relocated first)
    st.setup.shadows = [b.id for b in st.setup.registry.boxels.values() if b.boxel_type == BoxelType.SHADOW]
    st.setup.occluders = [b.id for b in st.setup.registry.boxels.values() if b.boxel_type == BoxelType.OBJECT]
    print(f"  {len(st.setup.registry.boxels)} boxels, {len(st.setup.shadows)} shadows, {len(st.setup.occluders)} occluders")

    st.setup.viz = None
    if st.opts.gui and st.opts.draw_boxel_overlays:
        st.setup.viz = BoxelVisualizer(phantoms=overlay_bodies, show_free=st.opts.show_free)
        st.setup.viz.draw_registry(st.setup.registry, duration=0, label_size=1.0,
                          skip_free=not st.opts.show_free)

    # The page beside our own window (gui_page.py; display only), its view of
    # the world as boxels: this registry as it stands now, and from here on
    # every change of it.  Nothing in a run without a page.
    page = gui_page.active()
    if page is not None:
        show_on_page(page, st.setup.registry, env)
