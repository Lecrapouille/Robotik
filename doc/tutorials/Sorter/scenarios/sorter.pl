% A thing goes where the things of its kind go: one example of each kind is
% enough, a fact of the scenario or the answer of a person.
%
% kind(Thing, Kind) is the kind of the entity in the world file.

belongs(Thing, Box) :-
    kind(Thing, Kind),
    kind(Example, Kind),
    belongs(Example, Box).
