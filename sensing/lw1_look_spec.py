"""
lw1_look_spec.py: what the Python does for every precondition and effect atom
of the two looks of the arm "Boxels + LW1's planning model" (Plan A, --lw1),
in the manner of look_action.LOOK_SPEC (which stays arm R's, unchanged).
tests/test_lw1_look_spec.py holds each entry against the generated domain of
each form: a PDDL edit with no entry here, or an entry with no PDDL line,
fails.  Keys: pre (predicate, polarity); eff (predicate, polarity,
conditional); eff_cond the names in `when` conditions.

Both looks of both forms run through look_action.handle_look_action (one
render, every named region judged); look_none's decision whether the plan goes
on is acting/lw1_steps.judge (design 7.2).  The lines marked 'model' are
planner-model lines: no belief write, the executor does not check them.
"""
from sensing.look_action import LOOK_SPEC

_R_PRE = {(name, True): entry for name, entry in LOOK_SPEC['pre'].items()}
_MODEL = ('model', "planner-model line (LW1: the assumed outcome is not known "
                   "false); no belief write, not checked by the executor")

_FOUND = LOOK_SPEC['eff'][('obj_at_boxel', True, False)]
_CLEARED = LOOK_SPEC['eff'][('obj_at_boxel_KIF', True, True)]
_POSE = {k: v for k, v in LOOK_SPEC['eff'].items() if k[0] == 'obj_pose_known'}
_NONE_CLEARED = ('write', "a region of the assumed set the render clears of ?o: "
                          "belief.mark_sensed(r, not found) and the fragment leaves the "
                          "registry (the handler's write for every named region); the "
                          "plan goes on only when every region of the set left the "
                          "registry, the target was found nowhere, nothing was "
                          "registered and the set holds the plan's own region ?h; ?h "
                          "outside the set ends the step as a stale precondition, after "
                          "the render (acting/lw1_steps.judge)")
# look_none's own entry for (look_clear ?q ?h); look keeps arm R's entry.
_NONE_LOOK_CLEAR = ('render', "judged by the one render, as for look; for look_none the "
                              "executor also replays the plan's state "
                              "(acting/lw1_steps.assumed_regions) and ends the step as "
                              "stale_precondition, after the render, when its set does "
                              "not hold ?h")

LW1_LOOK_SPECS = {
    'literals': {
        'look': {
            'parameters': list(LOOK_SPEC['parameters']),
            'pre': {**_R_PRE, ('Kn_at', False): _MODEL},
            'eff': {('K_at', True, False): _FOUND, ('Kn_at', True, True): _CLEARED, **_POSE},
            'eff_cond': {'K_at', 'look_clear', 'Obj'},
        },
        'look_none': {
            'parameters': list(LOOK_SPEC['parameters']),
            'pre': {**_R_PRE, ('look_clear', True): _NONE_LOOK_CLEAR,
                    ('K_at', False): _MODEL},
            'eff': {('Kn_at', True, True): _NONE_CLEARED},
            'eff_cond': {'K_at', 'look_clear', 'look_for'},
        },
    },
    'fluents': {
        'look': {
            'parameters': list(LOOK_SPEC['parameters']),
            'pre': {**_R_PRE, ('obj_at_boxel', True): _MODEL,
                    ('obj_at_boxel_KIF', False): _MODEL},
            'eff': dict(LOOK_SPEC['eff']),
            'eff_cond': set(LOOK_SPEC['eff_cond']),
        },
        'look_none': {
            'parameters': list(LOOK_SPEC['parameters']),
            'pre': {**_R_PRE, ('look_clear', True): _NONE_LOOK_CLEAR,
                    ('obj_at_boxel', False): _MODEL},
            'eff': {('obj_at_boxel_KIF', True, True): _NONE_CLEARED},
            'eff_cond': {'look_clear', 'look_for'},
        },
    },
}
