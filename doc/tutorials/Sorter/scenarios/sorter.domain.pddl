; What the robot can do on its table, and what it means to be sorted. Nothing
; says in which order: the planner finds it.
(define (domain sorter)
  (:requirements :strips :typing :negative-preconditions :derived-predicates
                 :universal-preconditions :conditional-effects)

  (:types thing box - object
          brick fruit - thing)

  (:predicates
    (in ?t - thing ?b - box)       ; the thing is in this box
    (belongs ?t - thing ?b - box)  ; the thing goes in this box
    (sorted ?t - thing)            ; the thing is in the box where it goes
    (red ?t - thing)               ; its color, from the world file
    (holding ?t - thing)           ; the cup holds the thing
    (hand_empty))                  ; the cup holds nothing

  (:derived (sorted ?t - thing)
    (exists (?b - box) (and (in ?t ?b) (belongs ?t ?b))))

  (:action pick
    :parameters (?t - thing)
    :precondition (hand_empty)
    :effect (and (holding ?t) (not (hand_empty))
                 (forall (?b - box) (not (in ?t ?b)))))

  (:action place
    :parameters (?t - thing ?b - box)
    :precondition (holding ?t)
    :effect (and (in ?t ?b) (hand_empty) (not (holding ?t)))))
