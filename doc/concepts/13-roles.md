# 🎩 A role instead of a script

[⏫ Concepts](README.md)

A waiter robot must serve coffees. With a [behavior tree](07-skills-and-behavior-trees.md), somebody writes when the robot listens, when it walks, what it does when the cup is not there, which question it asks, and when it goes back to its place. Each new situation needs a new branch, and the person who writes the tree must think of all of them before the first run.

A **role** says what the robot is for, and nothing about the steps. The mission finds the steps from three things that it has already: the [planning domain](08-pddl-planner.md), the [beliefs](../architecture/10-truth-and-belief.md) and the [dialog](09-talking-to-the-robot.md).

```yaml
# demos/HumanoidWalk/scenarios/cafe.mission.yaml
mission:
  role: >-
    You are the waiter of a small cafe. You are polite and brief. Speak the
    language of the person.
  serve: (on ?cup ?place)     # "an espresso at the first table, please"
  rest: (at station)          # when nobody wants anything
  planning:
    domain: scenarios/cafe_vision.domain.pddl
```

## 🎬 What happens with this role

The scenario `cafe` of the HumanoidWalk demo plays a hard case: somebody took the espresso before the order. No line of the role speaks of it.

| Situation | What the robot does | Where it comes from |
|-----------|---------------------|---------------------|
| "An espresso at the first table" | It takes the goal `(on espresso table1)` | `serve`, and the language model that reads the words |
| The person does not say the table | It asks for the table | an argument of the goal is missing |
| The cup is not on the counter | It searches the tables | the actions of the domain |
| Every surface is searched | It asks where the cup is | no plan is left, a person may tell `expected`, and an answer would give a plan |
| "It is back on the counter" | It trusts this place again, goes there, and serves | the fact is learnt, the goal is planned again |
| A second order comes meanwhile | It does it next | the agenda |
| Nothing left to do | It goes back to its place | `rest` |

The run, with the scripted language model:

```bash
./build/linux-gcc-debug/bin/robotik-sim --headless build/linux-gcc-debug/lib/robotik/plugins/HumanoidWalk/scenarios/cafe.scenario.yaml --trace
```

```text
  story  0.00 s user says 'An espresso at the first table, please.' to humanoid
  story  45.58 s humanoid says 'I cannot find the espresso. Where is it?' to user
  story  45.58 s user says 'Sorry, I had it. It is back on the counter.' to humanoid
  story  68.25 s humanoid says 'It is done.' to user
  1.202 s  WalkTo(counter)  SUCCEEDED  (8.823 s)
  10.026 s  Inspect(espresso, counter)  FAILED (failed: cup_not_seen)  The camera did not see the cup on the surface  (4.001 s)
  14.729 s  WalkTo(table1)  SUCCEEDED  (7.965 s)
  22.695 s  Search(espresso, table1)  FAILED (failed: cup_not_seen)  The camera did not see the cup on the surface  (4 s)
  27.396 s  WalkTo(table2)  SUCCEEDED  (11.174 s)
  38.571 s  Search(espresso, table2)  FAILED (failed: cup_not_seen)  The camera did not see the cup on the surface  (4.001 s)
  45.779 s  WalkTo(counter)  SUCCEEDED  (13.177 s)
  58.957 s  PickUp(espresso, counter)  SUCCEEDED  (0.5 s)
  59.458 s  WalkTo(table1)  SUCCEEDED  (8.294 s)
  67.753 s  Place(espresso, table1)  SUCCEEDED  (0.499 s)
  68.454 s  WalkTo(station)  SUCCEEDED  (16.869 s)
[PASS] (on espresso table1)  ((on espresso table1) = 1)
[PASS] (== mission.questions 1)  (mission.questions = 1)
```

(Some lines are left out.)

## 🧭 How the mission decides

The mission has one loop, written once in C++ for every robot. At each decision, the **agenda** gives the next goal, the planner finds the actions, and the scheduler runs the skills.

```mermaid
flowchart TD
    P["A person asks"] --> A["Agenda: duties, requests, rest"]
    A --> G["Next goal"]
    G --> S["Planner"]
    S -- "a plan" --> E["The skills run"]
    E -- "a step fails" --> S
    E -- "goal reached" --> T["Tell the person"]
    S -- "no plan" --> Q{"Would an answer give a plan?"}
    Q -- "yes, not asked yet" --> K["Ask, then learn the answer"]
    K --> G
    Q -- "no" --> T
    S -- "no time, or an error" --> T
    T --> A
```

The agenda has goals of three origins. The duties (`goals:`) come first, at the start of a run. The requests of the persons come next, in their order. The rest comes last, and a request interrupts it. The robot has one goal at a time.

A goal that waits for an answer is parked, and no other goal starts: the person is in front of the robot. If no answer comes within `patience` (30 s by default), the robot says that it cannot do it and goes on. The same question is asked once per goal.

### ❓ When the robot asks

A question disturbs a person, so the robot first asks itself whether the answer would help. It copies its beliefs, supposes every possible answer in the copy ("the espresso is on the counter, on the first table, or on the second one"), and gives this copy to the planner. If there is still no plan, no answer can help, and the robot does not ask. A robot that does not know where it is does not ask where the cup is.

The robot does this only when the planner searched everything and found nothing. The other failures have other causes, and the person hears which one:

| Cause (`PlanFailure`) | What happened | What the robot says |
|-----------------------|---------------|---------------------|
| `NoPlan` | no plan exists with these beliefs | it asks if an answer helps, or it says that it sees no way |
| `GaveUp` | the search had not enough time or memory | it did not find how in time |
| `Step` | a skill failed, and no new plan is left | something went wrong |
| `Unstable` | the beliefs changed faster than the search | things change too fast around it |
| `BadSetup` | the domain or a binding has a mistake | there is a mistake in its program |

### 👂 What a person says is a belief

An answer goes in the [beliefs](../architecture/10-truth-and-belief.md) of the robot with its author and its time (`Beliefs::getTold`), beside what the sensors give. The planner reads both in the same place. A told fact replaces the older one about the same object, and it replaces the fact that the scenario supposed. The robot does not take from words what it observes itself: if somebody says that the cup is on the table, the robot goes there and looks.

### 🛑 Stop

A keyword ("stop") passes before everything: the sentences that wait, the request in progress, and the language model that thinks. The robot drops every goal and cancels the skills of the plan in the same step.

This stop is a sentence, heard by a microphone and read by a program. It is not a safety function. A real robot needs an emergency stop that cuts the power of the motors without any of this code.

## 🧩 What stays in C++

A role does not give a new capability to the robot. The plugin declares what the robot can do, once, for all the roles. `PlanningDomain` has three verbs for a predicate:

```cpp
// demos/HumanoidWalk/src/Cafe.cpp (shortened)
domain.observe("on", readTheBeliefs);      // the robot sees it
domain.offer("on");                        // a person may ask for it
domain.ask("expected",                     // a person may tell it
           "I cannot find the {0}. Where is it?",
           [](Beliefs& p_beliefs, Args p_args)
           {
               // The robot trusts this place again, even after a search.
               p_beliefs.remember("looked_" + p_args[0] + "_" + p_args[1], 0.0);
           });
```

The last function changes only the beliefs that it receives. The mission also calls it on the copy that it makes to know whether an answer would help.

The last argument of an asked predicate is the unknown one: `(expected ?c - cup ?p - place)` asks for the place of a cup. A person may also say it before the question ("the espresso is on the second table"). A new answer replaces the old one for the same cup.

A role chooses among these capabilities. If `serve` names a goal that the plugin does not offer, the mission does not start, and the message says so. An argument written without `?` is fixed: with `(on ?cup table1)`, the robot never asks for the table. If a person, or a language model that makes a mistake, names another table, the robot refuses and says why. It does not serve the first table without a word.

The sentences are not fixed either. The C++ gives the meaning in plain words. A real language model says it in the role and in the language of the person. The scripted model of the tests keeps the plain words, and so does the robot when the server of the model does not answer.

## ⏳ The robot does not stop to think

A search can last. By default the step of the mission waits for the plan: the simulated time does not move, and nothing changes in the runs that exist. Two keys of `planning` move the search to its own thread:

- `latency: 0.2` gives the plan 0.2 s of the clock of the mission after the request, on every computer. The robot keeps its balance meanwhile. Two runs with the same seed stay the same. Use it in a simulation.
- `background: true` never waits. The robot uses the plan at the first decision after it is found. Two runs can differ. Use it on a real robot.

The beliefs can change during the search. When the plan comes, the mission reads them again and checks that the plan still works from there. A change that does not touch the plan (a door that opens in another room) costs nothing. If the plan no longer works, it is never started: the mission asks for another one, and after three in a row it waits `replan.delay` before it tries again.

The world can also change while the plan runs. Before each step, the robot reads what this step needs. If the cup fell on the way, the robot does not put down an empty hand: it plans again.

## ⚖ When a role is the wrong tool

Four jobs of the demos show the border.

| Job | With a role | Why |
|-----|-------------|-----|
| Serve coffees (HumanoidWalk) | yes: `cafe.mission.yaml` | the job is a state of the world that a person wants |
| Pick a cube and place it (PickAndPlace) | yes for the goal, no for a certified order of steps | a [GRAFCET](../reference/04-scenario-file.md#-grafcet) gives the same order at each cycle, and it can be checked before the run |
| Welcome visitors (Reception) | not yet | to look at a person who comes and to greet them is a reaction, not a state to reach; the [reactive tree](07-skills-and-behavior-trees.md) stays better |
| Tidy a room full of toys | in part | `goals:` with every toy makes one large plan; nothing chooses the next toy yet |

A role is less predictable than a tree. Do not test its sentences or the order of its steps. Test what must be true at the end (`(on espresso table1)`), what must never happen (`phase: always`), and the counters of the agenda (`mission.questions`).

## 🚧 Limits

- One goal at a time, and no priority between requests. A robot with two arms does not serve two persons at once.
- The robot asks only when no plan exists. If the last try failed for another reason, it says which one. Give enough `replan: { max: ... }` to search every place.
- What a person says is believed until somebody says something else or the run ends. It has no confidence and does not grow old.
- The robot supposes all the answers at once, with one search. It may ask a question although only two answers together would give a plan.
- The robot asks about the objects named in the goal. It does not ask for a goal with an open argument ("any cup").
- A behavior tree or a GRAFCET cannot be a step of a role yet. The plan is to declare the goal that a tree reaches, so that the planner uses it as an action.
- The reader of `x.mission.yaml` is in `librobotik-simulation`. A program for a real robot fills `RoleSpec` in C++.
- The sentences `OK.`, `I am busy` and the questions of a dialog tool written in C++ keep their words.

## 📁 Source

| File | Holds |
|------|-------|
| `include/RobotIK/Mission/MissionSpec.hpp` | `RoleSpec`: the role as data |
| `include/RobotIK/Mission/Agenda.hpp` | the goals and their order |
| `include/RobotIK/Autonomy/Planning/PlanningDomain.hpp` | `observe`, `offer`, `ask` |
| `src/RobotIK/Mission/Mission.cpp` | `nextGoal`, `investigate`, `learn` |
| `tests/Mission/TestRole.cpp` | a small shop without a simulator: each situation of this page |

## 🔗 See also

- [The scenario file: Mission](../reference/04-scenario-file.md#-mission): every key.
- [A humanoid serves coffee](../case-studies/humanoid-coffee.md): the same robot with a goal in its scenario.
