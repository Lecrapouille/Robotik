% Where the toys go. Nobody writes the box of each toy: one example of each
% kind is enough, a fact of the scenario or the answer of a person.
%
% kind(Toy, Kind) is the kind of the entity in the world file: brick, animal.

belongs(Toy, Box) :-
    kind(Toy, Kind),
    kind(Example, Kind),
    belongs(Example, Box).
