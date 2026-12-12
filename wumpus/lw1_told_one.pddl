; LW1's Wumpus domain d2 (benchmarks/lw1/wumpus/p05-1f/d2.pddl), one change (Hani, 2 Dec 2026:
; the standard Wumpus tells the count): the wumpus is one multi-valued variable over the cells,
; so LW1 is told there is exactly one wumpus.  The pits stay binary per cell; a board's pit count
; is told by the problem (a board with no pit lists (not (pit-at c)) for every cell).
; Second change: a percept covers (near j p), given by the problem (the robot's box: the 8 cells
; around), while moves stay on (adj i j).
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
    (:variable wumpus-pos (forall (?p - pos) (wumpus-at ?p)))                  ; exactly one wumpus
    (:variable (pit-at-cell ?p - pos) (pit-at ?p))                             ; binary variable
    (:obs-variable (stench-var ?p - pos) (stench ?p))                          ; binary variable
    (:obs-variable (breeze-var ?p - pos) (breeze ?p))                          ; binary variable
    (:obs-variable (glitter-var ?p - pos) (glitter ?p))                        ; binary variable

    (:action start
        :parameters (?j - pos)
        :precondition (and (need-start) (alive) (at ?j))
        :effect (not (need-start))
        :sensing
            (model-for (stench-var ?j) (stench ?j) (exists (?p - pos) (and (near ?j ?p) (wumpus-at ?p))))
            (model-for (stench-var ?j) (not (stench ?j)) (forall (?p - pos) (or (not (near ?j ?p)) (not (wumpus-at ?p)))))
            (model-for (breeze-var ?j) (breeze ?j) (exists (?p - pos) (and (near ?j ?p) (pit-at ?p))))
            (model-for (breeze-var ?j) (not (breeze ?j)) (forall (?p - pos) (or (not (near ?j ?p)) (not (pit-at ?p)))))
            (model-for (glitter-var ?j) (glitter ?j) (gold-at ?j))
            (model-for (glitter-var ?j) (not (glitter ?j)) (not (gold-at ?j)))
    )

    (:action move
        :parameters (?i ?j - pos)
        :precondition (and (adj ?i ?j) (at ?i) (alive) (not (need-start)) (not (wumpus-at ?j)) (not (pit-at ?j)))
        :effect (and (not (at ?i)) (at ?j))
        :sensing
            (model-for (stench-var ?j) (stench ?j) (exists (?p - pos) (and (near ?j ?p) (wumpus-at ?p))))
            (model-for (stench-var ?j) (not (stench ?j)) (forall (?p - pos) (or (not (near ?j ?p)) (not (wumpus-at ?p)))))
            (model-for (breeze-var ?j) (breeze ?j) (exists (?p - pos) (and (near ?j ?p) (pit-at ?p))))
            (model-for (breeze-var ?j) (not (breeze ?j)) (forall (?p - pos) (or (not (near ?j ?p)) (not (pit-at ?p)))))
            (model-for (glitter-var ?j) (glitter ?j) (gold-at ?j))
            (model-for (glitter-var ?j) (not (glitter ?j)) (not (gold-at ?j)))
    )

    (:action grab
        :parameters (?i - pos)
        :precondition (and (at ?i) (alive) (gold-at ?i) (not (need-start)))
        :effect (and (got-the-treasure) (not (gold-at ?i)))
    )
)
