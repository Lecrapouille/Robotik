# 🧠 How a mission decides

[⏫ Architecture](README.md)

A visitor says "The apple, please", and an arm moves. Between the two, a sentence became a goal, the goal became a plan, and the plan became motor commands. Several classes did this, and one of them asked itself whether a question would help.

A good kitchen works in the same way. One person reads the orders, one keeps them in line, one knows the recipes, and the cooks cook. Nobody does two of these jobs, so you can replace a cook without teaching the waiter. This page shows who has which job in the code, in which order they are called, and where to make a change. For the ideas behind it, read [Which piece for which job](../concepts/14-which-piece-for-which-job.md) first.

## 🏗 The parts

```mermaid
classDiagram
    direction TB
    class Mission {
        +start()
        +step(dt)
        +submit(goal) GoalId
        +cancel(id)
        +evaluate(literal) Truth
        +diagnostics()
    }
    class Knowledge {
        +evaluate(literal, context) Truth
        +query(pattern, context)
        +check(literal)
    }
    class Supervisor {
        <<private>>
        +decide() Status
        +learnt(fact)
    }
    class MethodRunner {
        <<private>>
        +runTree()
        +runPlan(goal)
        +runGrafcet()
        +tick() Status
    }
    class PlanExecutor {
        +start(goal, seed)
        +tick(context) Status
        +probe(context)
    }
    class Inquiry {
        <<private>>
        +search(context)
    }
    Mission *-- Beliefs
    Mission *-- SkillScheduler
    Mission *-- PlanningDomain
    Mission *-- "0..1" Knowledge
    Mission *-- MethodRunner
    Mission *-- "0..1" Supervisor
    Mission *-- "0..1" MissionDialog
    Supervisor *-- Agenda
    Supervisor *-- Inquiry
    Supervisor ..> MethodRunner : chooses the method
    MethodRunner *-- "0..1" PlanExecutor
    PlanExecutor --> Knowledge : reads
    PlanExecutor --> SkillScheduler : requests
    Inquiry ..> PlanExecutor : supposes, then probes
    Knowledge --> PlanningDomain : observers, rules in C++
    MissionDialog ..> Mission : submit, learn
```

| Part | Its job | How many | Exists when |
|------|---------|----------|-------------|
| `Beliefs` | what was seen and told, the only memory of the robot | one | always |
| `PlanningDomain` | what the C++ declares: observers, bindings, questions, goals offered | one | always; empty until the logic fills it |
| `Knowledge` | the value of a fact now: true, false or unknown | one per mission | the mission has a PDDL domain |
| `Supervisor` | which goal, by which method, what follows a failure | one | the mission has a domain, and neither a tree nor a GRAFCET in charge |
| `Agenda` | the goals and their order | one, in the supervisor | with the supervisor |
| `MethodRunner` | runs one method at a time, and stops it with its skills | one | always |
| `PlanExecutor` | the plan of one goal after the other | one, in the runner | with the supervisor |
| `Inquiry` | the question worth asking | one, in the supervisor | with the supervisor |
| `MissionDialog` | ear, language model, voice | one | the mission has a dialog |

The private classes are in `src/autonomy/Mission/`. A program sees `Mission`, and reads the rest through `diagnostics()`: the agenda, the tries, the plan, the tree in progress. All of it is read only. So there is one way to give a goal, `submit`, and one way to take it back, `cancel`. The dialog uses the same two.

## 🗣 From a sentence to a motion

The scenario `sort_and_talk` of the [Sorter tutorial](../tutorials/13-a-robot-that-reasons.md) plays this exchange. Nobody wrote where the apple goes.

```mermaid
sequenceDiagram
    participant P as Visitor
    participant D as MissionDialog
    participant L as Language model
    participant M as Mission
    participant S as Supervisor
    participant E as PlanExecutor
    participant K as Knowledge
    participant R as SkillScheduler
    P->>D: "And the apple."
    D->>L: words, forms, facts
    L-->>D: achieve_sorted(thing = apple)
    D->>M: submit((sorted apple))
    S->>S: agenda: next goal, no recipe
    S->>E: start((sorted apple))
    E->>K: which facts are true?
    E-->>S: no plan
    S->>S: Inquiry: (belongs apple ?) may be told
    S->>E: probe, supposing each box
    E-->>S: a plan exists
    S->>D: ask "Where does the apple go?"
    P->>D: "With the fruit."
    D->>M: learn((belongs apple fruit_box))
    M->>S: learnt: start this goal again
    S->>E: start((sorted apple))
    E->>R: Hover(apple), Reach(apple), Grasp(apple)...
    R-->>E: succeeded
    E->>K: are the effects seen?
    S->>D: reached: "It is done."
```

Look at what each arrow carries. The language model gives a form, not a command. The planner gives steps, not motions. The beliefs are the only place where the answer of the visitor is written: at the next search, the planner finds it there, as if a camera had seen it.

For "The pear too.", the exchange is shorter. The rule of `sorter.pl` reads that the apple is a fruit and where it goes, so `Knowledge` answers for the pear. The planner finds a plan at once, and nobody is asked.

## 🔁 One decision

`Mission::update` calls the decision side once per decision period, before the skills move the robots ([One step of a run](03-one-step.md)). With a supervisor, a decision is this, in this order:

1. `keep:` is read for each object. The one that is false and the least work becomes a goal of the agenda.
2. When the agenda has a goal that passes before the current one, this goal starts.
3. The method in progress is ticked: a tree, a GRAFCET or the plan.
4. When it ends, the supervisor reads the goal in `Knowledge`. True: done. Unknown: done, and counted in `mission.unconfirmed`. False: the next recipe, then the planner.
5. When the planner has no plan, `Inquiry` looks for a question, one search at a time.

A tree or a GRAFCET in charge of the mission has no supervisor: the runner ticks it, and that is all.

## 🔭 One answer to "is it true?"

The planner reads preconditions, a recipe reads `when:`, `keep:` reads each object, an assertion reads `(believed ...)`, a receptivity of a GRAFCET reads `holding(red_cube)`, and the language model gets the true facts in words. In an earlier version, several of them computed the value themselves, and two of them could disagree: a GRAFCET waited for ever for a fact that a person had told, because it read the observers only.

`Knowledge` answers all of them. Each predicate has one source, and `start()` checks that it has one:

1. an observer, which reads the beliefs: the robot sees it, so no word can say otherwise;
2. a rule: `:derived` in the domain, `derive` in C++, or a file in Prolog. A rule in Prolog also counts what a person told and the `facts:` as examples;
3. a person who tells it, or the `facts:` of the scenario, for the rest.

It keeps nothing between two decisions. The facts are computed again from the beliefs, so none of them is older than what the robot saw ([Who owns which state](11-who-owns-state.md#-why-the-facts-are-kept-nowhere)).

`Knowledge` does not need a planner. A behavior tree in charge of a reception desk has one when its scenario writes `controller.knowledge`, and `Mission::evaluate` then answers.

## ✋ Four ways to hold a mission

They differ by who asks, and by what is left afterwards. Each one keeps the robots, their sensors and their clock alive.

| Call | Who asks | The method and its skills | The goals | How it goes on |
|------|----------|---------------------------|-----------|----------------|
| `cancel(goal)` | The author of a goal | End, for this goal | The others stay | The next goal, at once |
| `pause()` | A program | End, with the time to stop well | Stay | `resume()`: a tree from its root, a new plan, a GRAFCET from its step |
| `stop()` | A person | End, with the time to stop well | Dropped | A new goal; `resume()` for a tree or a GRAFCET |
| `suspend(true)` | An operator who takes the robot (the teach pendant) | Wait as they are: neither decisions nor skills are called | Stay | `suspend(false)`: they go on from there |

`suspend` goes with the others: a mission that is paused, then suspended, is still paused when the operator gives the robot back. `reset()` ends a pause and a stop, drops the goals and forgets the beliefs, but the operator keeps the robot. A scenario whose verdict is given no longer calls its controller; its robots, its sensors and its logic go on.

## ✅ Everything is checked in `start()`

A mistake found during a run is found too late: the robot already holds something. `Mission::start` builds all the parts and refuses the mission when one of them does not fit the others.

| Checked | By | Example of a message |
|---------|----|----------------------|
| the domain, the facts, the rules, a source for each predicate | `Knowledge` | `predicate 'holding' has no observer (...) and no fact` |
| a skill for each action | `PlanExecutor` | `action 'pour' has no binding (...)` |
| the goals, `serve`, `keep`, `rest`, each recipe with each object | `RoleCheck` | `mission.rest: (at moon): ...` |
| the forms of the dialog and their default values | `MissionDialog` | `dialog: ... has no predicate 'flying'` |

The list is complete: one message gives every problem of a part, not the first one. When `start()` throws, the mission does not run, not even half of it. A second call throws again: correct the description, then make another mission. `submit()` starts a mission that has not started, and gives the same message in its `Result`.

## 🧵 Threads and time

A decision allocates memory and may last. It never runs in the thread of the motors on a real robot ([The real-time core](14-the-real-time-core.md)). Two parts may take long, and each one has its own thread when you ask for it:

- the search of a plan, with `latency` or `background` ([The robot does not stop to think](../concepts/13-roles.md#-the-robot-does-not-stop-to-think));
- the language model over HTTP, always.

The mission reads their answers at a decision. The other parts have no thread and no lock: one thread decides, so a run with the same seed is the same.

## 🛠 Where to make a change

| You want to change… | Look at |
|---------------------|---------|
| the order of the goals, a priority between two persons | `Agenda` (`include/RobotIK/Mission/Agenda.hpp`) |
| what follows a failure, a new kind of method | `Supervisor`, then `MethodRunner` |
| which question is asked, or a question that supposes two answers | `Inquiry` |
| another planner | `PlanningEngine` and one folder beside `Kairos/` |
| another language of rules | `InferenceEngine`, `addInferenceEngine(".xyz", maker)` |
| another provider of language models | `addLanguageModelProvider` ([Hosts and plugins](12-hosts-and-plugins.md)) |
| how a plan becomes a tree, which steps run together | `PlanExecutor`, `TreeText`, `PlanGraph` |
| the tree that grows from the goal | `ReactivePlan.cpp`, `Backchaining` |

None of these changes touches a skill, a scenario or a demo.

## 🚧 Limits

- One goal at a time, for the whole team. Two arms work together inside a plan, not on two goals.
- The supervisor tries the methods in a fixed order: the recipes of the file, then the planner. It does not learn which one works best.
- `diagnostics().planner` holds the searches of the last goal only. The tries of the whole run are in `attempts`.

## 🔗 See also

- [What a skill sees](06-what-a-skill-sees.md): why nothing on this page can read the truth of the simulator.
- [The life of a skill run](09-skill-runs.md): what happens after `request`.
- [A role instead of a script](../concepts/13-roles.md): the same loop, seen by the person who writes the mission.
