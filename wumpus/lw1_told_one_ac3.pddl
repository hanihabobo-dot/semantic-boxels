; LW1's Wumpus domain d3 (benchmarks/lw1/wumpus/p05-1f/d3.pddl, their file for AC3 inference) with the
; same changes as wumpus/lw1_told_one.pddl (Hani, 2 Dec 2026: the standard Wumpus tells the count):
; the wumpus is one multi-valued variable over the cells (exactly one wumpus); a percept covers
; (near j p), given by the problem, while moves stay on (adj i j).  d3's per-cell var-group lines
; are left out: LW1 makes its own groups (option lw1:inference:ac3:create-ad-hoc-groups), as the
; single-wumpus thread's d3c does.  No pits (as d3c): for a board with none; the pit-at predicate
; stays only for LW1's init line (not (pit-at start)), and the driver sends no breeze.
(define (domain wumpus)
    (:requirements :strips :typing)
    (:types pos)
    (:predicates
        (adj ?p ?q - pos)
        (near ?p ?q - pos)
        (need-start)
        (at ?p - pos)
        (wumpus-at ?p - pos)
        (pit-at ?p - pos)
        (gold-at ?p - pos)
        (got-the-treasure)
        (stench ?p - pos)
        (breeze ?p - pos)
        (glitter ?p - pos)
        (alive)
    )

    (:variable agent-pos (forall (?p - pos) (at ?p)))
    (:variable gold-pos (forall (?p - pos) (gold-at ?p)))                      ; as d3
    (:variable wumpus-pos (forall (?p - pos) (wumpus-at ?p)))                  ; exactly one wumpus
    (:obs-variable (stench-var ?p - pos) (stench ?p))                          ; binary variable
    (:obs-variable (glitter-var ?p - pos) (glitter ?p))                        ; binary variable

    (:action start
        :parameters (?j - pos)
        :precondition (and (need-start) (alive) (at ?j))
        :effect (not (need-start))
        :sensing
            (model-for (stench-var ?j) (stench ?j) (exists (?p - pos) (and (near ?j ?p) (wumpus-at ?p))))
            (model-for (stench-var ?j) (not (stench ?j)) (forall (?p - pos) (or (not (near ?j ?p)) (not (wumpus-at ?p)))))
            (model-for (glitter-var ?j) (glitter ?j) (gold-at ?j))
            (model-for (glitter-var ?j)
                       (not (glitter ?j))
                       (or (exists (?p - pos) (and (not (= ?p ?j)) (gold-at ?p))))
            )
    )

    (:action move
        :parameters (?i ?j - pos)
        :precondition (and (adj ?i ?j) (at ?i) (alive) (not (need-start)) (not (wumpus-at ?j)))
        :effect (and (not (at ?i)) (at ?j))
        :sensing
            (model-for (stench-var ?j) (stench ?j) (exists (?p - pos) (and (near ?j ?p) (wumpus-at ?p))))
            (model-for (stench-var ?j) (not (stench ?j)) (forall (?p - pos) (or (not (near ?j ?p)) (not (wumpus-at ?p)))))
            (model-for (glitter-var ?j) (glitter ?j) (gold-at ?j))
            (model-for (glitter-var ?j)
                       (not (glitter ?j))
                       (or (exists (?p - pos) (and (not (= ?p ?j)) (gold-at ?p))))
            )
    )

    (:action grab
        :parameters (?i - pos)
        :precondition (and (at ?i) (alive) (gold-at ?i) (not (need-start)))
        :effect (got-the-treasure)
    )
)
