; All stops have a clear straight approach. The holder takes one cup.
(define (domain cafe)
  (:requirements :strips :typing :negative-preconditions)
  (:types place cup)
  (:predicates
    (ready)
    (at ?p - place)
    (visited ?p - place)
    (surface ?p - place)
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

  (:action pickup
    :parameters (?c - cup ?p - place)
    :precondition (and (ready) (at ?p) (surface ?p) (on ?c ?p) (empty))
    :effect (and (holding ?c) (not (on ?c ?p)) (not (empty))))

  (:action place
    :parameters (?c - cup ?p - place)
    :precondition (and (ready) (at ?p) (surface ?p) (holding ?c))
    :effect (and (on ?c ?p) (not (holding ?c)) (empty)))
)
