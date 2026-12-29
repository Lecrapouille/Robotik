; SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
(define (domain walk)
  (:requirements :strips :typing :negative-preconditions)
  (:types place)
  (:predicates (at ?p - place))
  (:action go
    :parameters (?from ?to - place)
    :precondition (and (at ?from) (not (at ?to)))
    :effect (and (at ?to) (not (at ?from)))))
