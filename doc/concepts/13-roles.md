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

The mission has one loop, written once in C++ for every robot. At each decision, the **agenda** gives the next goal, a recipe or the planner reaches it, and the scheduler runs the skills.

```mermaid
flowchart TD
    P["A person asks"] --> A["Agenda: duties, requests, what is kept, rest"]
    W["Something is no longer as it must be"] --> A
    A --> G["Next goal"]
    G --> R{"A recipe for it?"}
    R -- "yes" --> F["Behavior tree or GRAFCET"]
    F -- "goal seen true" --> T
    F -- "it failed" --> R
    R -- "no, or none left" --> S["Planner"]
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

The agenda has goals of four origins. The duties (`goals:`) come first, at the start of a run. The requests of the persons come next, in their order. Then comes what the robot keeps true (`keep:`, below). The rest comes last, and any other goal interrupts it. The robot has one goal at a time.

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

The robot asks one more question, before any plan: **which one?** When a goal describes its object by what is true now, `(and (now (on ?c table2)) (on ?c table1))`, and two cups are there, no search can tell which one the person means ([Which object](08-pddl-planner.md#-the-cup-that-is-on-table-2-which-object)). It waits for the answer during `patience`, as for the others. The failure of this choice is `NoObject`: the robot says that it does not know which object you mean. When the robot has not seen enough to know, it [looks first](08-pddl-planner.md#-the-cup-that-is-on-table-2-which-object) (`PlanningDomain::look`). A description without an object to choose is a condition to start; its failure is `NotNow`.

### 👂 What a person says is a belief

An answer goes in the [beliefs](../architecture/10-truth-and-belief.md) of the robot with its author and its time (`Beliefs::told`), beside what the sensors give. The planner reads both in the same place. A told fact replaces the older one about the same object, and it replaces the fact that the scenario supposed. The robot does not take from words what it observes itself: if somebody says that the cup is on the table, the robot goes there and looks.

### 🛑 Stop

A keyword ("stop") passes before everything: the sentences that wait, the request in progress, and the language model that thinks. The robot drops every goal and cancels the skills of the plan in the same step.

It works the same way without a role: a behavior tree is left and starts again from its root at the next request; a GRAFCET waits until a program calls `Mission::resume`.

This stop is a sentence, heard by a microphone and read by a program. It is not a safety function. A real robot needs an emergency stop that cuts the power of the motors without any of this code.

### 👥 Two persons at once

While the robot fills the form of one person, the words of another one are not an answer. They wait, and the robot turns to this person after. "Stop" is the exception: anybody may say it. If the first person does not answer for 15 s while somebody else waits, the robot drops the request and listens to the other one. The answer always goes to the person who asked, not to the one in front of the robot. `demos/Reception/scenarios/two_visitors.scenario.yaml` plays it.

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

A program can also give a goal, without words. It uses the same door as the dialog: the agenda does the goal when its turn comes, with the same recipes, plans and questions. A mission needs no role for that, only a domain:

```cpp
robotik::GoalId const goal = mission.submit("(on espresso table1)").take();
mission.goalState(goal); // Waiting, Running, Asking, Reached, Failed or Cancelled
mission.cancel(goal);       // its skills end; the other goals stay
mission.cancel();           // every goal
mission.evaluate("(on espresso table1)"); // what the robot believes now

mission.submit("(on ?cup table1)");       // any cup: the planner chooses it
mission.submit("(and (now (on ?c table2)) (on ?c table1))");  // the cup of table2
robotik::run(mission, "(on tea table2)", 60.0_s);   // a goal, and wait for its end
mission.stop();                           // drop everything, from the next step
```

[A goal that names no object](08-pddl-planner.md#-a-goal-that-names-no-object) says when the cup is chosen, how to ask for a clean one, and how a program writes its goals [with types](08-pddl-planner.md#-goals-that-the-compiler-checks).

The sentences are not fixed either. The C++ gives the meaning in plain words. A real language model says it in the role and in the language of the person. The scripted model of the tests keeps the plain words, and so does the robot when the server of the model does not answer.

## ⏳ The robot does not stop to think

A search can last. By default the step of the mission waits for the plan: the simulated time does not move, and nothing changes in the runs that exist. Two keys of the section `planning:` move the search to its own thread:

- `latency: 0.2` gives the plan 0.2 s of the clock of the mission after the request, on every computer. The robot keeps its balance meanwhile. Two runs with the same seed stay the same. Use it in a simulation.
- `background: true` never waits. The robot uses the plan at the first decision after it is found. Two runs can differ. Use it on a real robot.

The beliefs can change during the search. When the plan comes, the mission reads them again and checks that the plan still works from there. A change that does not touch the plan (a door that opens in another room) costs nothing. If the plan no longer works, it is never started: the mission asks for another one, and after three in a row it waits `replan.delay` before it tries again.

The world can also change while the plan runs. Before each step, the robot reads what this step needs. If the cup fell on the way, the robot does not put down an empty hand: it plans again.

## 🍳 Recipes: when somebody knows the way

A planner finds a way. It does not know that a workshop always takes the red cube with the same checked sequence, or that a tree written by hand is faster. A **recipe** gives this knowledge to the role. It is a behavior tree or a GRAFCET, with the goal that it achieves:

```yaml
# demos/PickAndPlace/scenarios/pick_and_place_role.scenario.yaml
mission:
  serve: (in ?cube ?bin)
  recipes:
    - achieves: (in red_cube box)
      when: (hand_empty)
      grafcet: { file: scenarios/pick_and_place.grafcet.json, success: X11 }
    - achieves: (in ?cube ?bin)
      when: (hand_empty)
      behavior_tree: scenarios/quick_pick.bt.yaml
      timeout: 40
  domain: scenarios/pick_and_place.domain.pddl
```

The tree does not say when it runs, and the goal does not say how. `achieves` is the only link between them. The part of the mission that chooses is the **supervisor**. For each goal, it does this:

1. It takes the first recipe of the list that achieves the goal, and whose `when` is known to be true.
2. It runs the tree. The object of `?cube` is the value of the key `cube`: the tree writes `Detect(${cube})` ([Keys in the names](../reference/05-behavior-tree-file.md#-keys-in-the-names)).
3. When the tree ends, it reads the goal in the beliefs. The success of a method is not the success of the goal: the cube may have fallen.
4. If the goal is not true, it takes the next recipe.
5. When no recipe is left, it gives the goal to the planner. The planner starts from what the robot believes at that moment: a cube already in the gripper stays there.

In the demo, the camera is lost when the tree looks for the green cube:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place_role.scenario.yaml --trace
```

```text
  goal (in red_cube box) at 0.01 s: pick_and_place.grafcet.json reached (8.04 s)
  goal (in green_cube box) at 8.07 s: quick_pick.bt.yaml failed, the sequence failed (0.01 s)
  goal (in green_cube box) at 8.08 s: plan reached (6.31 s)
```

The robot saw the green cube before the camera was lost. The planner knows it and does not look again; the tree always looks. The people who wrote the tree did not have to think of a lost camera.

### 👁 Done, or seen to be done?

The beliefs give three answers about a goal, for a recipe and for a plan:

| The beliefs say | What the robot does | What it says |
|-----------------|---------------------|--------------|
| true | the goal is reached | "It is done." |
| false | the method failed: the next one | nothing yet |
| unknown (the camera is dark, a door hides the table) | it goes on, and counts the goal in `mission.unconfirmed` | "I did it, but I cannot see the result." |

With `verify: observed` in `planning`, unknown is a failure too. A test of a robot that must see its work writes `(== mission.unconfirmed 0)`.

### 🔒 A sequence that must not be improvised

A sequence that somebody checked for safety must not be replaced by a plan that nobody read. With `exclusive: true`, the planner never works on the goals of this recipe. If the recipes fail, the goal fails, and the robot says it.

A GRAFCET is checked for its objects, so a GRAFCET recipe names them: `achieves` has no `?`. It needs a `success` condition, or nothing says when it ends.

### 🧪 What is checked before the run

The mission builds the tree of each recipe with every object that it can take, before the first step. If `quick_pick.bt.yaml` names a skill that the green cube does not have, the scenario does not start. The person does not find it by asking for the green cube.

## 🧸 What must stay true

A request ends. A tidy room does not: a child takes a toy out, and the room is no longer tidy. `keep:` says what must stay true, for every object that fits:

```yaml
# demos/TidyRoom/scenarios/tidy_room.scenario.yaml
mission:
  keep: (tidy ?toy)
  domain: scenarios/tidy_room.domain.pddl
```

When the robot is free, it reads `(tidy ...)` for each toy in its beliefs. It takes one toy among those that are false, plans for this toy only, and looks again. So the next toy is chosen in the room as it is then, not as it was at the start.

- **What is tidy?** A rule of the domain says it: the toy is in the box where it goes ([Rules](08-pddl-planner.md#-rules-what-follows-from-what-the-robot-knows)). A toy in the wrong box is not tidy, and the planner reads the same rule.
- **Which one first?** The least work. The plugin gives the work once, in C++: `domain.estimate("tidy", distanceToTheToy)`. Without it, the order of the world file decides.
- **A toy that it cannot reach** does not stop the others. The robot comes back to it after `retry` (30 s by default).
- **A person who asks** passes before the next toy. The robot finishes the toy in its hand first.
- **A toy that it does not know** ("where does the giraffe go?") gives a question, once in a run.
- **Unknown is not false.** The robot does not look for a toy that nobody saw; `mission.keep.unknown` counts them. This is a limit, not a choice for ever.

One large plan for all the toys is possible too: write them in `goals:`. For this simple domain the planner is fast enough (135 ms for 120 toys, 12 ms for one of the 120, Kairos in debug). The reason to take one toy at a time is the room: it changes while the robot works, and a failure on one toy would drop the plan of all the others.

[A room to keep tidy](../case-studies/tidy-room.md) follows a whole run.

## ⚖ When a role is the wrong tool

Four jobs of the demos show the border.

| Job | With a role | Why |
|-----|-------------|-----|
| Serve coffees (HumanoidWalk) | yes: `cafe.mission.yaml` | the job is a state of the world that a person wants |
| Pick a cube and place it (PickAndPlace) | yes, with a recipe for a certified order of steps | a [GRAFCET](../reference/04-scenario-file.md#-grafcet) gives the same order at each cycle, and `exclusive: true` keeps the planner away from it |
| Welcome visitors (Reception) | not yet | to look at a person who comes and to greet them is a reaction, not a state to reach; the [reactive tree](07-skills-and-behavior-trees.md) stays better |
| Tidy a room full of toys (TidyRoom) | yes: `keep: (tidy ?toy)` | the job is a state to keep, and the next toy depends on what happened before |

A role is less predictable than a tree. Do not test its sentences or the order of its steps. Test what must be true at the end (`(on espresso table1)`), what must never happen (`phase: always`), and the counters of the agenda (`mission.questions`).

## 🚧 Limits

- One goal at a time, and no priority between requests. A robot with two arms does not serve two persons at once.
- The robot asks only when no plan exists. If the last try failed for another reason, it says which one. Give enough `replan: { max: ... }` to search every place.
- What a person says is believed until somebody says something else or the run ends. It has no confidence and does not grow old.
- The robot supposes all the answers at once, with one search. It may ask a question although only two answers together would give a plan.
- The robot asks about the objects named in the goal. It does not ask for a goal with an open argument ("any cup").
- `submit` needs a mission that the planner may drive. When a behavior tree or a GRAFCET is in charge, it refuses the goal and says why.
- The recipes are tried in the order of the file. The supervisor does not compare their time or their chances of success.
- A recipe reaches a goal of one literal. `goals:` with several literals goes to the planner, because a recipe for one of them may undo another.
- A recipe is a whole way to a goal, not a step inside a plan: the planner does not use it as an action.
- `robotik-run --check` reads the GRAFCET of `controller.grafcet` only. Check the GRAFCET of a recipe with a scenario of its own.
- The reader of `x.mission.yaml` is in `librobotik-simulation`. A program for a real robot fills `RoleSpec` in C++.
- The sentences `OK.`, `I am busy` and the questions of a dialog tool written in C++ keep their words.

The next steps are in the [roadmap of the missions](../roadmap-missions.md).

## 📁 Source

| File | Holds |
|------|-------|
| `include/RobotIK/Mission/MissionSpec.hpp` | `RoleSpec` and `Recipe`: the role as data |
| `include/RobotIK/Mission/Agenda.hpp` | the goals and their order; `Attempt`: how each one was tried |
| `include/RobotIK/Autonomy/Planning/PlanningDomain.hpp` | `observe`, `derive`, `offer`, `ask` |
| `include/RobotIK/Autonomy/Planning/Knowledge.hpp` | whether a fact is true for the robot now, rules included |
| `src/autonomy/Mission/Supervisor.cpp` | which goal, by which method, and what follows a failure |
| `src/autonomy/Mission/Inquiry.cpp` | which question is worth asking |
| `src/autonomy/Mission/RoleCheck.cpp` | what is checked before the run |
| `src/autonomy/Mission/MethodRunner.cpp` | runs the method: a tree, a plan or a GRAFCET |
| `tests/Mission/TestRole.cpp` | a small shop without a simulator: each situation of this page |

## 🔗 See also

- [Which piece for which job](14-which-piece-for-which-job.md): when a role is the right piece, and when it is not.
- [How a mission decides](../architecture/16-how-a-mission-decides.md): the classes, from a sentence to a motion.
- [The scenario file: Mission](../reference/04-scenario-file.md#-mission): every key.
- [A humanoid serves coffee](../case-studies/humanoid-coffee.md): the same robot with a goal in its scenario.
