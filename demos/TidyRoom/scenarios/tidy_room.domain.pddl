; A robot that puts toys in boxes. To go near an object is part of the skills
; of pick and store (TidyLogic.cpp): the plan of one toy has two steps,
; whatever the number of toys in the room.
(define (domain tidy_room)
  (:requirements :strips :typing :negative-preconditions)

  (:types toy box)

  (:predicates
    (tidy ?t - toy)                ; the toy is in a box
    (belongs ?t - toy ?b - box)    ; the toy goes in this box
    (holding ?t - toy)
    (hand_empty))

  (:action pick
    :parameters (?t - toy)
    :precondition (hand_empty)
    :effect (and (holding ?t) (not (hand_empty)) (not (tidy ?t))))

  (:action store
    :parameters (?t - toy ?b - box)
    :precondition (and (holding ?t) (belongs ?t ?b))
    :effect (and (tidy ?t) (hand_empty) (not (holding ?t)))))
