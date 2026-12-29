// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PrologProgram.hpp
//! The part of the engine written in Prolog: reads the rules, checks them,
//! and computes them with three values.
//!
//! How: every predicate is tabled. A known fact is a clause that succeeds, an
//! unknown one a clause that ends with undefined/0, and @c \\+ becomes
//! not_exists/1. SWI-Prolog then carries "unknown" through the rules by
//! itself, and call_delays/2 says whether an answer depends on it.
// ****************************************************************************

#pragma once

namespace robotik
{

//! Read by @c load_files/2 at the first use.
inline constexpr char const* PROLOG_PROGRAM = R"prolog(
:- module(robotik_rules, [rules_load/4, rules_facts/3, rules_solve/5, rules_drop/1]).

% Each answers ok(Value), or error(Text).
answer(Goal, Value, Answer) :-
    catch(( Goal -> Answer = ok(Value) ; Answer = error('the engine failed') ),
          Error, ( describe(Error, Text), Answer = error(Text) )).

describe(rules(Text), Text) :- !.
describe(error(syntax_error(What), stream(_, Line, Column, _)), Text) :- !,
    format(atom(Text), 'line ~w, column ~w: syntax error: ~w', [Line, Column, What]).
describe(Error, Text) :-
    message_to_codes_(Error, Text).
message_to_codes_(Error, Text) :-
    message_to_lines(Error, Text), !.
message_to_codes_(Error, Text) :- format(atom(Text), '~q', [Error]).
message_to_lines(Error, Text) :-
    phrase(prolog:message(Error), Lines),
    with_output_to(atom(Text), print_message_lines(current_output, '', Lines)).

fail_at(File, Line, Format, Arguments) :-
    format(atom(What), Format, Arguments),
    file_base_name(File, Name),
    format(atom(Text), '~w, line ~w: ~w', [Name, Line, What]),
    throw(rules(Text)).

% --- Loading ----------------------------------------------------------------
% Given: the predicates the robot gives. Defined: those of the files.
rules_load(Module, Files, Given, Answer) :-
    answer(load(Module, Files, Given, Defined), Defined, Answer).

load(Module, Files, Given, Defined) :-
    findall(Clause, ( member(File, Files), clause_of(Module, File, Clause) ), Clauses),
    findall(Name/Arity, ( member(clause(_, _, Head, _), Clauses), functor(Head, Name, Arity) ), Heads),
    sort(Heads, Defined),
    forall(member(clause(File, Line, Head, _), Clauses), check_head(File, Line, Head)),
    append(Defined, Given, All),
    sort(All, Known),
    forall(member(Predicate, Known), declare(Module, Predicate)),
    forall(member(clause(File, Line, Head, Body), Clauses),
           ( rewrite(Body, at(File, Line, Known), Rewritten),
             assertz(Module:(Head :- Rewritten)) )).

clause_of(Module, File, Clause) :-
    setup_call_cleanup(open(File, read, Stream, [encoding(utf8)]),
                       clauses(Stream, Module, File, Clauses),
                       close(Stream)),
    member(Clause, Clauses).

clauses(Stream, Module, File, Clauses) :-
    catch(read_term(Stream, Term, [module(Module), term_position(Position), variable_names(Names), singletons(Single)]),
          error(syntax_error(What), Where),
          ( line_of(Where, At), fail_at(File, At, 'syntax error: ~w', [What]) )),
    ( Term == end_of_file
    -> Clauses = []
    ;  stream_position_data(line_count, Position, Line),
       check_variables(File, Line, Names, Single),
       parts(File, Line, Term, Head, Body),
       Clauses = [clause(File, Line, Head, Body)|Others],
       clauses(Stream, Module, File, Others)
    ).

line_of(stream(_, Line, _, _), Line) :- !.
line_of(file(_, Line, _, _), Line) :- !.
line_of(_, '?').

check_variables(File, Line, _, Single) :-
    member(Name = _, Single), \+ sub_atom(Name, 0, _, _, '_'), !,
    fail_at(File, Line, 'the variable ~w is used once: a typo? (write _~w when it is wanted)', [Name, Name]).
check_variables(_, _, _, _).

parts(File, Line, (:- _), _, _) :- !,
    fail_at(File, Line, 'no directive here (:- ...): rules and facts only', []).
parts(File, Line, (_ --> _), _, _) :- !,
    fail_at(File, Line, 'no grammar rule here (-->)', []).
parts(_, _, (Head :- Body), Head, Body) :- !.
parts(_, _, Head, Head, true).

check_head(File, Line, Head) :-
    ( \+ callable(Head) -> fail_at(File, Line, '~q is not a predicate', [Head]) ; true ),
    functor(Head, Name, Arity),
    ( ( memberchk(Name/Arity, [kind/2, is_a/2]) ; allowed(Head) ; predicate_property(system:Head, built_in) )
    -> fail_at(File, Line, '~w/~w is given: a rule cannot define it', [Name, Arity])
    ;  true ).

declare(Module, Name/Arity) :-
    functor(Head, Name, Arity),
    ( current_table(Module:Head, _) -> true ; table(Module:(Name/Arity)) ),
    assertz(Module:(Head :- robotik_rules:known(Module, Head, Truth),
                            robotik_rules:holds(Truth))).

% --- Bodies -----------------------------------------------------------------
rewrite(Goal, at(File, Line, _), _) :- var(Goal), !,
    fail_at(File, Line, 'a variable is not a condition', []).
rewrite((A, B), At, (C, D)) :- !, rewrite(A, At, C), rewrite(B, At, D).
rewrite((_ -> _), at(File, Line, _), _) :- !,
    fail_at(File, Line, 'no "->": it would decide on what is not known; write two rules, with \\+ in one', []).
rewrite((_ *-> _), At, Goal) :- !, rewrite((a -> b), At, Goal).
rewrite((A ; B), At, (C ; D)) :- !, rewrite(A, At, C), rewrite(B, At, D).
rewrite(\+ A, At, not_exists(B)) :- reads_facts(A), !, rewrite(A, At, B).
rewrite(\+ A, At, \+ B) :- !, rewrite(A, At, B).
rewrite(forall(A, B), At, Goal) :- !, rewrite(\+ (A, \+ B), At, Goal).
rewrite(Goal, _, Goal) :- allowed(Goal), !.
rewrite(Goal, at(_, _, Known), Goal) :-
    callable(Goal), functor(Goal, Name, Arity), memberchk(Name/Arity, Known), !.
rewrite(Goal, at(File, Line, Known), _) :-
    callable(Goal), !,
    functor(Goal, Name, Arity),
    findall(Text, ( member(N/A, Known), format(atom(Text), '~w/~w', [N, A]) ), Texts),
    atomic_list_concat(Texts, ', ', List),
    fail_at(File, Line, 'unknown predicate ~w/~w (known: ~w)', [Name, Arity, List]).
rewrite(Goal, at(File, Line, _), _) :- fail_at(File, Line, '~q is not a condition', [Goal]).

% False for a condition on its variables only: \+ X = Y.
reads_facts(Goal) :- var(Goal), !.
reads_facts((A, B)) :- !, ( reads_facts(A) ; reads_facts(B) ), !.
reads_facts((A ; B)) :- !, ( reads_facts(A) ; reads_facts(B) ), !.
reads_facts(\+ A) :- !, reads_facts(A).
reads_facts(Goal) :- \+ allowed(Goal).

allowed(true).            allowed(fail).           allowed(false).
allowed(_ = _).           allowed(_ \= _).
allowed(_ == _).          allowed(_ \== _).
allowed(_ < _).           allowed(_ > _).
allowed(_ =< _).          allowed(_ >= _).
allowed(_ =:= _).         allowed(_ =\= _).
allowed(_ is _).          allowed(dif(_, _)).
allowed(member(_, _)).    allowed(memberchk(_, _)).
allowed(between(_, _, _)).

% --- Facts and answers ------------------------------------------------------
:- dynamic(known/3).

holds(true).
holds(unknown) :- undefined.

% Facts: a list of fact(Atom, true or unknown).
rules_facts(Module, Facts, Answer) :-
    answer(facts(Module, Facts), [], Answer).

facts(Module, Facts) :-
    abolish_all_tables,
    retractall(known(Module, _, _)),
    forall(member(fact(Atom, Truth), Facts), assertz(known(Module, Atom, Truth))).

rules_solve(Module, Name, Arity, Limit, Answer) :-
    answer(solve(Module, Name, Arity, Limit, Atoms), Atoms, Answer).

solve(Module, Name, Arity, Limit, Atoms) :-
    functor(Goal, Name, Arity),
    call_with_inference_limit(
        findall(answer(Arguments, Truth),
                ( call_delays(Module:Goal, Delays),
                  ( Delays == true -> Truth = true ; Truth = unknown ),
                  Goal =.. [_|Arguments] ),
                Atoms),
        Limit, Result),
    ( Result == inference_limit_exceeded
    -> abolish_all_tables,
       format(atom(Text), '~w/~w takes more than ~w steps', [Name, Arity, Limit]),
       throw(rules(Text))
    ;  true ),
    ( member(answer(Arguments, _), Atoms), \+ ground(Arguments)
    -> format(atom(Text), '~w/~w: a rule leaves an argument without a value', [Name, Arity]),
       throw(rules(Text))
    ;  true ).

rules_drop(Module) :-
    retractall(known(Module, _, _)),
    abolish_all_tables,
    catch('$destroy_module'(Module), _, true).
)prolog";

} // namespace robotik
