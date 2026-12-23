; cafe.domain.pddl for cups found by the head camera. The robot knows where
; each cup is expected (expected ?c ?p), not where it is: inspect looks at
; the surface, and its effect (on ?c ?p) holds only when the camera sees the
; cup there (verify: observed). A cup that is not there fails the step.
(define (domain cafe_vision)
  (:requirements :strips :typing :negative-preconditions)
  (:types place cup)
  (:predicates
    (ready)
    (at ?p - place)
    (visited ?p - place)
    (surface ?p - place)
    (expected ?c - cup ?p - place)
    (on ?c - cup ?p - place)
    (holding ?c - cup)
    (empty))

  (:action stand
    :parameters ()
    :precondition (not (ready))
    :effect (ready))

  (:action walk
    :parameters (?from ?to - place)
    :precondition (and (ready) (at ?from) (not (at ?to)))
    :effect (and (not (at ?from)) (at ?to) (visited ?to)))

  (:action inspect
    :parameters (?c - cup ?p - place)
    :precondition (and (ready) (at ?p) (surface ?p) (expected ?c ?p))
    :effect (on ?c ?p))

  (:action pickup
    :parameters (?c - cup ?p - place)
    :precondition (and (ready) (at ?p) (surface ?p) (on ?c ?p) (empty))
    :effect (and (holding ?c) (not (on ?c ?p)) (not (empty))))

  (:action place
    :parameters (?c - cup ?p - place)
    :precondition (and (ready) (at ?p) (surface ?p) (holding ?c))
    :effect (and (on ?c ?p) (not (holding ?c)) (empty)))
)
