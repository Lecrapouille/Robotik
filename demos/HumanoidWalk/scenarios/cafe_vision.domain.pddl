; cafe.domain.pddl for cups found by the head camera. The robot knows where
; each cup is expected (expected ?c ?p), not where it is: inspect looks at
; the surface, and its effect (on ?c ?p) holds only when the camera sees the
; cup there (verify: observed). A cup that is not there fails the step, and
; the robot remembers it: (looked ?c ?p) and (doubt ?c). With a doubt, search
; looks on a surface not looked at yet; each failure leads to a new plan,
; until the camera sees the cup or no surface is left. watch looks at a surface
; without a cup in mind, to answer "which cup is on table2?".
(define (domain cafe_vision)
  (:requirements :strips :typing :negative-preconditions)
  (:types place cup)
  (:predicates
    (ready)
    (at ?p - place)
    (visited ?p - place)
    (surface ?p - place)
    (expected ?c - cup ?p - place)  ; the cup should be there: somebody said so
    (looked ?c - cup ?p - place)
    (watched ?p - place)            ; the robot has just looked at what is there
    (doubt ?c - cup)
    (on ?c - cup ?p - place)        ; the cup stands on this table or counter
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
    :precondition (and (ready) (at ?p) (surface ?p) (expected ?c ?p)
                       (not (looked ?c ?p)))
    :effect (on ?c ?p))

  (:action watch
    :parameters (?p - place)
    :precondition (and (ready) (at ?p) (surface ?p))
    :effect (watched ?p))

  (:action search
    :parameters (?c - cup ?p - place)
    :precondition (and (ready) (at ?p) (surface ?p) (doubt ?c)
                       (not (looked ?c ?p)))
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
