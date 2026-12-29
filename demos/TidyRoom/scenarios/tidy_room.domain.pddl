; A robot that puts toys in boxes. To go near an object is part of the skills
; of pick and store (TidyScenario.cpp): the plan of one toy has two steps,
; whatever the number of toys in the room.
(define (domain tidy_room)
  (:requirements :strips :typing :negative-preconditions :derived-predicates
                 :universal-preconditions :conditional-effects)

  (:types toy box - object
          brick animal - toy)

  (:predicates
    (inside ?t - toy ?b - box)     ; the toy is in this box
    (belongs ?t - toy ?b - box)    ; the toy goes in this box
    (tidy ?t - toy)                ; the toy is in the box where it goes
    (holding ?t - toy)
    (hand_empty))

  ; Nobody writes it in C++: the planner and the robot read this rule. A toy
  ; in the wrong box is not tidy.
  (:derived (tidy ?t - toy)
    (exists (?b - box) (and (inside ?t ?b) (belongs ?t ?b))))

  (:action pick
    :parameters (?t - toy)
    :precondition (hand_empty)
    :effect (and (holding ?t) (not (hand_empty))
                 (forall (?b - box) (not (inside ?t ?b)))))

  (:action store
    :parameters (?t - toy ?b - box)
    :precondition (holding ?t)
    :effect (and (inside ?t ?b) (hand_empty) (not (holding ?t)))))
