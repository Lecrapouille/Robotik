# 🧠 The PDDL planner

[⏫ Concepts](README.md)

This page explains how a scenario can give a **goal** instead of a behavior tree, how the planner finds the steps, how it reacts when reality does not follow the plan, and what a plugin writes to use it. To run one first, follow the tutorial [A planned pick and place](../tutorials/08-a-planned-pick-and-place.md); the keys and the calls are in [the planner reference](../reference/06-pddl-planner.md).

You should know [skills and behavior trees](07-skills-and-behavior-trees.md) and [worlds and scenarios](02-worlds-scenarios-experiments.md) first.

## 🤔 Why a planner

A behavior tree says **how**: "detect, approach, reach, grasp, carry, release". You write every step, in order. That fits when the sequence is almost always the same.

The planner works from **what**: the scenario gives a **goal** instead of a tree: "the cube must be in the box". You still write **skills** (motions, sensors) and a **domain** (symbolic actions and their rules written in PDDL syntax). The solver chooses the order of actions from what is true when it **plans**. You do not hand-write the full sequence.

That matters when the order depends on the situation. If the robot already holds the cube, there is nothing to pick. If the camera already saw the box, there is nothing to detect. If the brush is dirty, it must be rinsed first. A tree needs a branch for each case. A planner skips steps that are already satisfied and **replans** when a step fails or the world changes.

The planner reads the robot's **belief** (what perception says), not the **ground truth** (where things really are in the simulation). Skills work the same way. Assertions at the end still use ground truth to say whether the scenario logic really succeeded. [Truth, description and belief](02-worlds-scenarios-experiments.md#-truth-description-and-belief) defines belief, ground truth and description, and the perception fidelity that may copy the truth into the beliefs.

The planner returns a **plan**: symbolic steps like `(pick red_cube)`, not joint trajectories. **Skills** run on the robot (`Approach`, `Grasp`, …). The plugin connects each PDDL action to skills with a **binding** ([what goes where](#-what-goes-where)). The executor turns the plan into a behavior tree for the run. If a skill fails, the rest of the plan is dropped and Kairos plans again ([how a plan runs](#-how-a-plan-runs)).

The words of this page:

| Word | Meaning |
|------|---------|
| **PDDL** | *Planning Domain Definition Language*: a file syntax for describing domains and problems. You need a planner (solver) to read these files and searches for a plan. |
| **Domain** | The types of objects, the predicates and the actions of a task. Written once per plugin, in a `.pddl` file. |
| **Problem** | The objects, what is true now, and the goal. Also written in a `.pddl` file but RobotIK writes it for you. |
| **Kairos** | The PDDL solver RobotIK uses: it takes a problem and returns a plan. |
| **Predicate** | A symbolic fact (true or false). You declare names in the domain. Their value comes from **observers** (belief), from rules and from `facts` ([what goes where](#-what-goes-where)). Examples: `(holding red_cube)`, `(in red_cube box)`, `hand_empty`. |
| **Action** | A symbolic step in the domain (not a skill): preconditions and effects in PDDL. Example: `pick` means "the robot should end up holding the object", not how to move the arm. |
| **Plan** | The ordered list of actions Kairos returns, e.g. `(detect red_cube) (pick red_cube) (place red_cube box)`. It is a recipe on paper: it does not run the robot. |
| **Skill** | C++ code that moves the robot or reads sensors for one step, through `RobotContext` ([05](07-skills-and-behavior-trees.md)). Examples: `Detect`, `Approach`, `Grasp`. |
| **ScenarioLogic** | The plugin C++ class for a scenario (`PickPlaceScenario`, `PainterScenario`, …): it registers skills, publishes metrics, and ends the run. With a planner, it also registers **observers** and **bindings** on `PlanningDomain` ([04](../tutorials/04-your-first-plugin.md)). |
| **Ground truth** | The real state of the simulated world (poses, contacts, what is inside what): what `SimulatedCell::requirePose` and `SimulatedCell::requireQuery` report. Assertions, metrics, and RL read it; the planner and skills do not. |
| **Belief** | What the robot thinks is true: the `Beliefs`, updated by perception. Observers turn belief into PDDL predicates for the planner. |

## 🗂 What goes where

In RobotIK, planning is split across **four places**: the domain file, the world, the scenario YAML, and the scenario logic (C++). Each row below is one job; keep them separate so PDDL stays symbolic and skills stay in C++.

| Job | Where you write it | Example |
|-----|-------------------|---------|
| Vocabulary: types, predicate names, symbolic actions | `scenarios/<name>.domain.pddl` | `(:predicates (holding ?o - graspable))`, `(:action pick ...)` |
| Problem objects (which things planner can name) | World YAML: `kind` on an entity | `kind: cube` on `red_cube` |
| Facts that never change: true for the whole run | Scenario: `mission.facts` | `(before red black)` for the painter robot. |
| Goal (what must become true) | Scenario: `mission.goals` | `(in red_cube box)` for the pick-and-place robot, `(in ?cube box)` for any cube |
| Current value of each predicate (from belief) | ScenarioLogic: one **observer** per predicate | `holding` reads the vacuum sensor and the label the grasp skill wrote |
| Real execution of each PDDL action | ScenarioLogic: the skill of the same name, a **binding**, or [the whole action in C++](#-an-action-written-in-c-with-its-skills) | `detect` → `Detect`; `pick` → `Approach`, `Reach`, `Grasp`, `Approach` |

RobotIK builds `problem.pddl` from the world, scenario, and observers before each search. Bindings are used only at execution time ([how a plan runs](#-how-a-plan-runs)).

### 📜 The domain

`demos/PickAndPlace/scenarios/pick_and_place.domain.pddl`:

```lisp
(define (domain pick_and_place)
  (:requirements :strips :typing :negative-preconditions)

  (:types
    graspable bin - object             ; things you can pick up, and bins you drop into
    cube - graspable)                  ; a cube in the world counts as something pickable

  (:predicates
    (seen ?o - object)                 ; the robot has already looked at this object
    (holding ?o - graspable)           ; the vacuum is holding this cube
    (hand_empty)                       ; the vacuum holds nothing
    (in ?o - graspable ?b - bin))      ; this cube is inside this bin

  ; The robot has not spotted this object yet. Use the camera until it knows
  ; where the object is. Once that is done, the planner skips detect for it.
  (:action detect
    :parameters (?o - object)
    :precondition (not (seen ?o))
    :effect (seen ?o))

  ; The robot knows where the cube is and its hand is empty. Move in, grasp,
  ; and lift. After that it holds the cube and the hand is no longer empty.
  (:action pick
    :parameters (?o - graspable)
    :precondition (and (seen ?o) (hand_empty))
    :effect (and (holding ?o) (not (hand_empty))))

  ; The robot is holding the cube. Carry it above the bin and release. The bin
  ; stays where the world file put it; you do not need a "go to bin" action.
  (:action place
    :parameters (?o - graspable ?b - bin)
    :precondition (holding ?o)
    :effect (and (in ?o ?b) (hand_empty) (not (holding ?o)))))
```

`?o` is a parameter. `cube - graspable` means "a cube is a kind of graspable". The whole PDDL language is available (`forall`, `imply`, derived predicates…): the Painter domain uses `forall` to paint the layers in order.

### 🧊 The objects: `kind` in the world

```yaml
- id: red_cube
  type: prop
  kind: cube                # type of the PDDL planner (scenarios/*.domain.pddl)
...
- id: box
  type: prop
  kind: bin
```

Only entities with a `kind` are objects of the problem. Their PDDL name is their id in lower case.

### 🎯 The goal: the scenario

`doc/tutorials/Sorter/scenarios/sort.scenario.yaml`:

```yaml
  mission:
    domain: scenarios/sorter.domain.pddl
    facts: [ (belongs red_brick brick_box), (belongs apple fruit_box) ]
    goals: [ (sorted red_brick), (sorted apple) ]
```

A scenario with one goal and nothing else may use the short form `controller.planner`, as `pick_and_place_pddl.scenario.yaml` does: the same planner reads it ([The two forms](../reference/06-pddl-planner.md#-where-to-write-it)). A [mission](13-roles.md) can do more: serve people, keep something true, use a recipe.

### 🔎 A goal that names no object

"Bring me a clean cup": the person does not know which cup, and does not care. A goal may say the same. An argument that starts with `?` is a variable, any object that fits, and the planner chooses it:

```yaml
    goals: (on ?cup table1)                                        # any cup, on this table
    goals: (exists (?c - cup) (and (clean ?c) (on ?c table1)))     # a clean one
```

The first form is enough when the predicate gives the type: `on` takes a cup. The second one is PDDL, and it says the type. Both work in `mission.goals`, in `controller.planner.goal` and in C++ with `Mission::submit`. A variable is the same object in the whole goal: a clean cup in the kitchen and a dirty one on the table do not reach the second goal together.

**When is the object chosen?** When the planner searches, from what the robot believes at this moment, and again at each new plan. If the first cup is not where the robot thought, the step fails, the robot remembers it, and the next plan takes another cup. You write no loop over the cups.

**Unknown is not clean.** The robot takes a cup only when it knows that the cup is clean: seen by an observer, told by a person, or deduced by a rule. If an action of the domain washes a cup, the plan may wash one. The same goal gives another behavior when the domain has one more action.

**No question yet.** When no plan is found, the robot asks a person about the objects of the goal ([When the robot asks](13-roles.md#-when-the-robot-asks)). A variable gives it nobody to ask about: for `(on tea ?place)` it asks where the tea is, and for `(on ?cup table1)` it says that it cannot do it.

A goal is a list of literals, with or without variables. For `forall`, `or` or a goal inside another one, write a `:derived` rule in the domain and name it in the goal: `(all_tidy)`.

### 👆 "The cup that is on table 2": which object

A goal says what is true **at the end**. `(exists (?c - cup) (and (on ?c table2) (on ?c table1)))` does not mean "take the cup of table2 to table1": no cup is on both tables at the end, so no plan exists. The person describes a cup by what is true **now**, and wants something else later. These are two different things, and a goal keeps them apart:

```yaml
    goals: (and (now (on ?c table2)) (on ?c table1))
    goals: (and (now (red ?c) (on ?c table2)) (on ?c table1))     # the red one
```

What is in `(now ...)` is not to reach. The robot reads it once, from its beliefs, when it turns to this goal. The object that fits takes the place of the variable, and it stays the same until the end of the goal: the cup is no longer on table2 when the robot carries it, and a new plan is still about this cup.

| How many objects fit | What the robot does |
|----------------------|---------------------|
| One | It works on this object, without a word |
| Several, and somebody to ask (`dialog:`) | It asks "Which cup: red_cup or blue_cup?", and waits as for any other question. The person may answer "I do not mind": it takes the first one |
| Several, and nobody to ask | The goal fails, and the reason names them: `?c may be red_cup or blue_cup: say which one` |
| None is known to fit, and one may | It looks, then it asks "I cannot tell which cup you mean. Is it red_cup or blue_cup?". Without anybody to ask, the goal fails and names them |
| None | The goal fails: `no object fits` |

Only an object that the end names too is a choice. In `(and (now (near ?c ?b)) (on ?c table1))`, the cup is to choose and `?b` only helps to describe it: a cup near two books is still one cup, and the robot asks about cups, never about books. The names of the variables and their order change nothing.

Without such an object, `now` is a condition to start. `(and (now (on tea kitchen)) (on tea table))` takes the tea to the table if it is in the kitchen when the robot turns to this goal. If the robot believes that it is not there, or does not know, the goal fails at once with the reason `(on tea kitchen): not true now`, and nothing moves.

The robot looks when the scenario logic says how. An observer that answers `Truth::Unknown` says "I have not seen it"; one line gives the goal that makes it visible:

```cpp
domain.look("on", "(at {1})");   // is it on table2? go to table2 and see
```

The planner reaches `(at table2)` as any other goal, then the robot reads the description again. It looks once at each place for one goal, in the order of the objects in the world, and stops as soon as one object fits. When nothing is left to look at, only a person can tell: "I do not know" then ends the goal, since the robot does not take an object that may be wrong. The line is checked when the mission starts. With a real camera, being there is not enough: give a goal that is true once the robot has looked, as `(watched {1})` in [the café](../case-studies/humanoid-coffee.md#which-cup-is-on-this-table).

The reasoning alone is a function, `resolve(goal, knowledge, context)`: it answers `Found`, `Several`, `Unknown` with the facts that are missing, or `None`. It moves nothing, so a program or an interface may call it, and its tests need no robot.

An interface with buttons answers with `Mission::choose("red_cup")`. A program that wants to decide alone asks for the list, `mission.query("(on ?c table2)")`, then gives a goal with the name of the object.

Why not choose the cheapest one? The robot does it for `mission.keep`, where every object must be put right in the end and only the order is free. Here the person has one cup in mind, and the robot cannot know it: a wrong cup costs more than a question.

### 🔤 Goals that the compiler checks

A goal in a string is read when the program gives it: a wrong word is an error of `submit`, not of the compiler. This is the right place for a goal of a scenario or of a language model, which are texts anyway. A C++ program that builds its goals may ask more. It writes once the words that it uses, one line for each type and each predicate:

```cpp
// The words of sorter.domain.pddl that this program uses.
namespace sorting
{
using Thing = robotik::Entity<"thing">;
using Fruit = robotik::Entity<"fruit", Thing>;                  // fruit - thing
using Box = robotik::Entity<"box">;
inline constexpr robotik::Predicate<Thing, Box> in{ "in" };
inline constexpr robotik::Predicate<Thing> sorted{ "sorted" };
} // namespace sorting
```

Then its goals and its questions are expressions:

```cpp
p_mission.planning().expect(in, sorted);                       // in setup

auto const fruit = robotik::any<Fruit>("fruit");
Box const fruit_box{ "fruit_box" };
Box const brick_box{ "brick_box" };

robotik::run(mission, sorted(fruit), 60.0_s);                            // any fruit
robotik::run(mission, now(in(fruit, fruit_box)) && in(fruit, brick_box), 60.0_s);
mission.evaluate(!in(Fruit{ "apple" }, fruit_box));
for (robotik::Match const& match : mission.query(in(fruit, fruit_box)).take())
{
    Fruit const found = match.of(fruit);
}

robotik::run(mission, in(fruit_box, fruit), 60.0_s);                     // does not compile
```

| Mistake | Who finds it | When |
|---------|--------------|------|
| arguments in the wrong order, a box in place of a thing, one argument too few | the compiler | at each build |
| a name or a type that the domain file does not have, or no longer has | `expect` | when the mission starts, with the word to correct |
| `apple` is not in this world | `submit`, `evaluate`, `query` | when the goal is given: the compiler does not know the world |

The domain file stays the source. The rules in Prolog, the scenarios and the language model read the same predicates there, so they need no C++ twin. The two lines of C++ for a predicate and its use cannot drift apart from the file, because `expect` compares them. One set of words serves several domains, as long as the predicates that it names are the same.

**Why not a generator?** A tool could write these lines from the domain file. It is one more step of the build, and two domains that share a plugin (`cafe` and `cafe_vision`) would give two different types for the same cup. With ten lines per domain, copying costs less than the tool.

**Why not the interface of Kairos?** Its public interface takes texts: `parse_domain(text)` and `parse_problem(text)`. The library also installs its syntax tree, without a promise of stability, and an atom there is a name and a list of names, as here: it would not refuse a table on a cup. Reading the text costs nothing that matters: 1.5 ms for 1,000 objects, against 0.3 s for the search.

### 🔭 The scenario logic: observers and bindings

`demos/PickAndPlace/src/PickPlacePlanning.cpp` (shortened):

```cpp
// --- State, from the beliefs only --------------------------------------
p_domain.observe("seen", robotik::observers::isSeen);
p_domain.observe("holding", robotik::observers::isHolding);
p_domain.observe("hand_empty", robotik::observers::isHandEmpty);
p_domain.observe("in", isIn);

// --- Actions, as skills of PickPlaceScenario -----------------------------
// detect needs no line: it runs the skill of the same name.
p_domain.bind("pick", { "Approach({0})", "Reach({0})", "Grasp({0})", "Approach({0})" });
p_domain.bind("place", { "Transit({1})", "Approach({1})", "Release" });

// --- What a person may ask in words ------------------------------------
p_domain.offer("in");
```

The scenario logic calls this in `ScenarioLogic::setup`, on `p_mission.planning()`.

An observer reads the `CellContext`: the beliefs, the time and every robot, read only. It gets the entity ids (`p_args`) and returns `Truth::True`, `Truth::False` or `Truth::Unknown`. It may return a `bool` when it always knows. The core has the usual ones in `robotik::observers` (`RobotIK/Autonomy/Planning/Observers.hpp`): what is held, an empty hand, an object above a place, an object seen. Write your own for the rest:

```cpp
domain.observe("lit", [](CellContext const& p_context, Args p_args)
               { return p_context.beliefs.recall("lamp_" + p_args[0]).value_or(0.0) > 0.0; });
```

A binding lists the behavior tree nodes of the action; `{0}` is its first argument. Without a binding, an action runs the skill of its name when both have the same number of arguments: `pick_up` finds `PickUp`, and `detect` finds `Detect(?object)`.

A skill serves every object. It is registered once, with a variable in its name:

```cpp
skills.add({ .name = "Detect(?object)", .resources = camera },
           [](robotik::Args p_args)
           { return std::make_unique<robotik::DetectSkill>(p_args[0]); });
```

The scheduler makes `Detect(red_cube)` when a plan, a tree or a program asks for it the first time ([One skill for every object](07-skills-and-behavior-trees.md#-one-skill-for-every-object)).

A behavior tree node may read a value on its blackboard instead of its name. The Painter gestures read the color:

```cpp
domain.bind("dip", { "Dip", "Home" }, { { "color", "{0}" } });
```

### ✍ An action written in C++, with its skills

An action is in two places: what it means in the domain file, what it runs in C++. A new parameter changes both. When an action exists only with its skills, write it in one place:

```cpp
domain.action({ .name = "pick",
                .parameters = "?t - thing",
                .precondition = { "(hand_empty)" },
                .effect = { "(holding ?t)", "(not (hand_empty))",
                            "(forall (?b - box) (not (in ?t ?b)))" },
                .run = { "Hover(?t)", "Reach(?t)", "Grasp(?t)", "Hover(?t)" } });
```

RobotIK writes the `(:action ...)` in the text of the domain, before the planner reads it, and makes the binding: `?t` in `run` is the parameter `?t`. The formulas are PDDL, and `(not ...)` removes a fact. Without `run`, the action runs the skill of its name. An action with the same name in the file is an error: neither one wins without a word. The test `ReasoningRobot.AnActionMayBeWrittenWithItsSkills` runs the Sorter this way.

Which place to choose?

| Write the action | When |
|------------------|------|
| in the domain file, with `bind` when one skill is not enough | the usual choice: a person reads and changes the job without a compiler, two plugins share a domain, or you check it with another PDDL tool |
| in C++, with `action` | the action has no meaning without these skills, or the program makes the actions (one per tool of the arm) |

The types, the predicates and the `:derived` rules stay in the file in both cases. They are the words that the scenario, the rules in Prolog and the language model use too. A durative action, or a value for the blackboard of a step, also needs the file and `bind`.

### 🧮 Rules: what follows from what the robot knows

Some predicates are not seen, they follow from others. A toy is tidy when it is in the box where it goes. Nobody should write this in an observer: the planner would not know it, and would need the same sentence again in the effects of each action. A **rule** says it once. Unknown stays unknown: if the robot does not know where a toy is, it does not know whether this toy is tidy.

There are three places for a rule. Take the first one that is enough:

| Place | Example | The planner | Use it for |
|-------|---------|-------------|------------|
| `:derived` in the PDDL domain | `(tidy ?t)`: there is a box with `(inside ?t ?b)` and `(belongs ?t ?b)` | computes it after each action | what an action changes: a goal, a precondition |
| A file `x.pl` in Prolog (`mission.rules`) | `belongs(T, B) :- kind(T, K), kind(O, K), belongs(O, B).` | gets the value of now | knowledge that somebody adds or changes without a compiler, rules that call each other |
| C++ (`PlanningDomain::derive`) | "the box is full": count the toys inside | gets the value of now | a count, a distance, the hour |

"Gets the value of now" is the limit of the two last places: the planner does not know that `store` fills the box. If a rule in C++ or in Prolog computes a predicate of `mission.keep`, a recipe must achieve it, or the scenario is refused.

The rule of `x.pl` above is the one of `demos/TidyRoom/scenarios/sorting.pl`: a toy goes where the toys of its kind go. One example of each kind is enough, from the scenario or from the answer of a person. The keys and the errors are in [the reference](../reference/06-pddl-planner.md#-rules-in-prolog).

The beliefs stay the only memory of the robot. PDDL and Prolog get a copy of the facts at each decision, compute, and keep nothing. Prolog runs at the decisions of the mission, never in the control cycle, and the mission waits for its answer.

**Everything is checked at load time.** A predicate without observer, rule, fact or `:derived` rule, an action without binding, an unknown `kind`, a goal with a wrong predicate, arity or type: the scenario is refused with the full list, one problem per line, such as:

```text
- predicate 'holding' has no observer (PlanningDomain::observe in the scenario logic) and no fact (facts:)
- action 'place' has no binding (PlanningDomain::bind in the scenario logic)
```

### 🗣 What a language model sees

A person does not write PDDL. With a [dialog](09-talking-to-the-robot.md), the person says "put the red cube in the bin", and a language model must turn this sentence into the goal `(in red_cube box)`. The domain already holds what the model needs, so nothing is written twice.

`p_domain.offer("in")` makes the predicate `in` a goal that a person may ask for: the dialog tool `achieve_in`. The arguments of the tool are the parameters of the predicate, named after their types (`graspable`, `bin`). The comment written after the predicate in the domain file is the description that the model reads:

```lisp
(in ?o - graspable ?b - bin))      ; resting inside the bin
```

For each argument, the model gets the list of the entities of the world of this type: a `cube` is also a `graspable`, as the domain says. A value that is not in the list is refused, and the robot asks again. An argument that the person does not give stays open: the goal becomes `(exists (?b - bin) (in red_cube ?b))`, and the planner chooses the bin.

**The model never calls an action nor a binding.** `bind` and `action` say how a step of a plan moves this robot. Only the planner uses them, and only when the preconditions hold. If a person must be able to ask "take the cup", offer the effect of the action, `p_domain.offer("holding")`: the planner then finds the steps before it, such as putting down what the robot holds. Everything the model needs is in three places: the comment of a predicate, the `kind` and the `words` of an object, and `SkillSpec::description` for a skill that a person may start by its name (`Home`). `robotik-run <scenario> --tools` prints the result.

The same comments describe the facts. At each request, the model gets the facts that the observers find true, in words: `(in red_cube box): resting inside the bin`. A predicate that is not offered (`seen`, `hand_empty`) stays a step inside the plan: the model reads it as a fact, but a person cannot ask for it. Write the comment of a predicate for a person, not for a programmer: the model reads it, not your C++.

## 🏃 How a plan runs

![The executor makes a PDDL problem from the beliefs, asks Kairos for a plan, turns it into a tree, ticks it, and plans again after a failure.](images/plan-run.svg)

Before its skills, each subtree asks "Done already?": when every effect of the action already holds in the beliefs (all `True`, none `Unknown`), the step is **skipped**. The beliefs may change between the plan and the step: an object seen on the way does not need a `detect` any more.

The generated tree is the tree of the run: the **Execution graph** panel shows it with **Tree of the plan**, as for a written tree.

**Why a step failed.** The reason comes from the scheduler (a resource `unavailable: wrist_camera`, `preempted`…) or from the skill itself: a skill explains its failure with `fail(code, words)` (`not_seen`, `red_cube not seen by the camera within 2 s`). The Planner panel, the Execution graph and the headless trace show it.

**Unknown is not false.** For the planner, an atom that is not true is false (PDDL works like that). But when the executor checks an effect or the goal, `Unknown` is accepted: "not seen" does not mean "false". In the fault scenario the camera is down at the end, so the robot cannot see that the cube is in the box: `in` says `Unknown`, the plan ends, and the **assertions** (ground truth) say whether it really worked.

### 🧪 A change of starting point

[PlanAndReplan](../../examples/17-PlanAndReplan.cpp) asks the robot to go from `a` to `b`. While the planner searches, the observed position changes to `c`. Both plans end at `b`. The accepted action `(go c b)` shows that the executor used the latest observation.

Try removing `place = "c";` from the example. Rebuild with `make robotik-example-replan` and run it again. The action becomes `(go a b)`. The example reports a failure because it checks the departure too. Restore the assignment after the test.

### 👯 Steps that run together

The planner gives a list of actions. Many of them do not depend on each other: the conveyor can bring the next part while an arm carries the last one. The executor finds these steps alone; the domain says nothing about parallelism.

Each step has two **events**: its **start** (its skills begin; its precondition must hold) and its **end** (its skills are done; its effects hold). Two events of different steps keep the order of the plan when:

- one changes an atom the other reads, or both change it;
- both are plain actions (`:action`) and one changes what the other reads: the first step ends before the second one starts. PDDL gives no duration to a plain action, but a skill has one. A robot leaves the kitchen when it starts to go, so it must not start while it still takes the cup;
- their skills need the same resource and one of them alone (an arm, a cup, the conveyor): the first step ends before the second one starts.

Every other pair may happen in any order. The executor then builds one `Parallel` node with every step; each step waits for the end of the steps it needs (`After 2, 4: 7. (convey p2 feeder zone_right)`), runs once, and the first failure fails the plan (cancel, plan again, as before). A plan where each step waits for the previous one keeps its `Sequence`: the PickAndPlace and Painter plans do not change.

The DualArm conveyor ([Dual arm](../case-studies/dual-arm.md)) plans 12 steps for two arms and one conveyor. The same plan, run both ways:

```text
conveyor (parallel: true)
  0 s  Convey(p4, feeder, zone_right)  SUCCEEDED  (2.56 s)
  2.57 s  right.Hover(p4)  SUCCEEDED  (1.22 s)
  2.57 s  Convey(p3, feeder, zone_left)  SUCCEEDED  (2.91 s)
  ...
  5.49 s  left.Hover(p3)  SUCCEEDED  (1.22 s)
  5.49 s  Convey(p2, feeder, zone_right)  SUCCEEDED  (2.91 s)
  ...
[PASS] default                  seed=42     controller succeeded at 19.82 s (perception truth)  time=19.82
```

With `planner.parallel: false` (one step at a time) the same plan ends at 39.61 s. The test `PluginSession.TwoArmsSortFasterWithAParallelPlan` runs both.

**Durative actions.** In a temporal domain (`:durative-action`), the planner gives a start time and a duration to each action. The start event reads the `at start` and `over all` conditions and changes the `at start` effects; the end event reads the `at end` and `over all` conditions and changes the `at end` effects. This gives **required concurrency**: in the DualArm tray scenario, `drill` needs `(over all (in_motion ?t))`, which `carry` adds at its start and removes at its end. So the drilling starts once the carry has started (`After start of 2: 3. (drill right tray)`), and the carry ends only once the drilling has ended (`Until 3: 2. (carry left tray pad_a pad_b)`, a node before its Check). The carry motion is done at 25.53 s, but the tray stays held until 30.11 s:

```text
  5.54 s  left.Carry(pad_b)  SUCCEEDED  (19.99 s)
  5.54 s  right.Trace(tray)  SUCCEEDED  (24.57 s)
  30.13 s  left.Lower  SUCCEEDED  (1.99 s)
```

The durations of the domain only order the plan: the executor waits for the skills, not for the clock. A skill that ends early does not wait for its planned duration.

**Reproducible.** The planner runs inside a simulation step: simulated time does not move during the search. It uses one thread, a fixed search (`search: lama`) and no "anytime" improvement. The same seed gives the same plans. `timeout` is only a safety net on the wall clock. With `latency` or `background`, the search runs in its own thread and the robot goes on meanwhile ([The robot does not stop to think](13-roles.md#-the-robot-does-not-stop-to-think)).

### 🌱 Without search: a tree grown from the goal (PA-BT)

A planner with a search builds the whole plan before the robot moves. GOAP (*Goal-Oriented Action Planning*, Jeff Orkin, for the game F.E.A.R. in 2005) is the best known example. It starts from the goal and looks for the actions whose effects give it, then for the actions that give their preconditions. These links make a graph of states, and an A* search finds in it the cheapest path from the current state to the goal. The default `method: search` of RobotIK does the same job with a PDDL planner: Kairos goes forward from the current state, guided by an estimate of the distance to the goal. In both cases the result is one complete plan, the best that the search found. The robot runs it, and the executor plans again when a step fails.

PA-BT (*Planning and Acting with Behavior Trees*, Colledanchise, Marzinotto and Ögren, 2018) also starts from the goal and goes backwards, but it does not search. It never builds a graph of states and never compares two plans. It takes one false condition, chooses an action that makes it true, puts this action in the behavior tree, and lets the robot act. The tree grows during the run, only where the world does not match the goal. `method: pabt` does this with the same domain, observers and bindings as the search.

| | Search (`method: search`, and GOAP) | PA-BT (`method: pabt`) |
|---|---|---|
| When it decides | Before the robot moves: a whole plan | During the run: one false condition at a time |
| How it chooses | Compares many plans and keeps the best one | Takes the action with the fewest false preconditions; no cost |
| What runs | A tree made from the plan | The tree itself, which grows |
| A condition reached before becomes false (the cube falls) | The step fails, the executor plans again | The tree reads the condition at the next tick and goes back to the action that makes it true |
| Two arms | Steps that do not depend on each other run together | One goal condition after the other |
| Domain | Full PDDL of Kairos (`forall`, numbers, durative actions) | Plain preconditions only (see the limits below) |

Choose the search for a long job where the order matters, or for several robots. Choose PA-BT for a short job in a world that changes during the run, when going back to an earlier step must not cost a new plan.

```yaml
controller:
  planner:
    domain: scenarios/pick_and_place.domain.pddl
    method: pabt
    goal:
      - (in red_cube box)
```

The tree starts with the conditions of the goal. When it fails on a condition, the executor puts under it the actions of the domain whose effects make it true, each with its preconditions as new conditions, then ticks again. A condition becomes:

```text
ReactiveSelector            condition true?   yes: SUCCESS, nothing to do
  condition?                else: an action that makes it true
  ReactiveSequence
    precondition?           (grown the same way when it fails)
    Sequence: the nodes of the binding, then "Done"
```

The run of `pick_and_place_pabt.scenario.yaml` grows the tree twice, from the goal down to what already holds (`(seen red_cube)` and `hand_empty`):

```text
  plan 0 at 0 s (start): solved
  plan 1 at 0 s ((in red_cube box) is false: put 1 action(s) under it): solved (place red_cube box)
  plan 2 at 0.01 s ((holding red_cube) is false: put 1 action(s) under it): solved (place red_cube box) (pick red_cube)
```

and runs this tree (shortened):

```text
ReactiveSequence "Goal"
  ReactiveSelector "(in red_cube box)"
    (in red_cube box)? #1
    ReactiveSequence "1. (place red_cube box)"
      ReactiveSelector "(holding red_cube)"
        (holding red_cube)? #2
        ReactiveSequence "2. (pick red_cube)"
          (seen red_cube)? #3
          hand_empty? #4
          Sequence "Do 2. (pick red_cube)": Approach, Reach, Grasp, Approach, Done
      Sequence "Do 1. (place red_cube box)": Transit(box), Approach(box), Release, Done
```

What changes from the search:

- **It reacts without planning again.** Each tick reads the conditions on the beliefs again. When a condition reached before becomes false (an object moved), the tree goes back to the actions that make it true, at the end of the running action, with no new plan.
- **An action is atomic, as in PDDL.** Its preconditions are read before it starts; the condition it makes true does not stop it (`holding` is true after `Grasp`, the arm still lifts the cube).
- **Which action first.** A condition gets at most 16 actions, those with the fewest false preconditions first. An action that needs a false static atom (a `fact`, or a predicate no action changes) is left out, and so is one that needs a condition the tree is already making true above it (it would go round in a circle).
- **A failed action** (a skill fails) does not grow the tree: the executor waits `replan.delay` and ticks the same tree again, `replan.max` times.
- **One goal condition after the other.** The goal is a `ReactiveSequence`: `parallel` does not apply, two arms do not work together. On the DualArm conveyor, PA-BT ends at 39.73 s, like the plan run step by step (39.61 s); the parallel plan ends at 19.82 s.
- The **History** has one record per growth of the tree; **Execution graph** lists the actions of the tree, in the order they were added.

On PickAndPlace (`pick_and_place_pddl` and `pick_and_place_pabt`) both ways end at 6.89 s: on one arm with one cube, the search and the tree grown from the goal choose the same actions.

## ⚙ How RobotIK implements the planner

The sections above explain what the planner does for a scenario. This section explains how the code is built, for a reader who debugs a plan or changes the core.

### 🧱 The classes

A mission has one planner for all its goals. The supervisor gives it one goal after the other, and `Mission::update` ticks it before it updates the scheduler ([How a mission decides](../architecture/16-how-a-mission-decides.md)). It lives in `Autonomy/`, so it reads the beliefs and never the truth of the simulator.

| Class | Where | What it does |
|-------|-------|--------------|
| `Knowledge` | `include/RobotIK/Autonomy/Planning/Knowledge.hpp` | whether a fact is true now: it reads the domain file, the facts, the observers and the rules |
| `PlanExecutor` | `include/RobotIK/Autonomy/Planning/PlanExecutor.hpp` | one goal at a time: its state, the plans, the tree of the plan, the history |
| `PlanningDomain` | `include/RobotIK/Autonomy/Planning/PlanningDomain.hpp` | what the scenario logic fills: the observers (a predicate read from the beliefs) and the bindings (a PDDL action → the nodes of its skills) |
| `PlanningEngine` | `src/autonomy/Planning/PlanningEngine.hpp` (private) | the interface of a planner: check a domain, solve a problem in PDDL text |
| `makeKairosPlanner()` | `src/autonomy/Planning/Kairos/` | the only implementation; the only code that includes Kairos |
| `orderSteps` | `src/autonomy/Planning/PlanGraph.hpp` (private) | finds which steps of a plan wait for which others |
| `backchainTree` | `src/autonomy/Planning/Backchaining.hpp` (private) | grows the tree of PA-BT from the goal |

Why is the engine behind an interface? The rest of RobotIK speaks PDDL text and receives a list of actions. Another planner can replace Kairos in one folder, and no Kairos type appears in a public header.

### 🔄 The states of the executor

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Planning: start(goal)
    Planning --> Executing: a plan is found
    Planning --> Succeeded: the goal already holds (empty plan)
    Planning --> Waiting: no plan found (timeout, no solution)
    Planning --> Failed: the problem is invalid
    Executing --> Succeeded: the tree succeeds and the goal holds in the beliefs
    Executing --> Waiting: a step fails, or the goal does not hold
    Waiting --> Planning: replan.delay has passed
    Waiting --> Failed: no replan left (replan.max)
```

At each tick, the executor does the work of its state:

1. In `Planning`, it asks `Knowledge` for the facts that are true, writes a PDDL problem from the true atoms and the goal (`problem`), and asks the engine to solve it. The answer is a list of actions with their start times. The executor then builds a behavior tree from it: one subtree per step, with the "Done already?" check, the "May start?" check, the nodes of the binding and the check of the effects (`verify`).
2. In `Executing`, it ticks this tree. Before a step of a plain action starts, "May start?" reads its preconditions again (with `verify`): the world may have changed since the plan. If one is known to be false, the step does not start, and this is a failure. On a failure it stops the tree, cancels the skills it started, keeps the cause and waits.
3. In `Waiting`, it waits `replan.delay` of the mission clock, so that the beliefs can change before it plans again.

Each plan is kept in `history()` with its time, its cause, the atoms it read, the problem text and the answer. The Planner panel, `--trace` and the run report read this history. You can see why the robot planned again without running the scenario again.

### 👯 How the steps are ordered

`orderSteps` reads, for each step, the atoms that each end of its action reads and changes, and the resources of its skills (its footprint). A step waits for an earlier step when they touch the same atom in a way that changes the answer (one writes what the other reads or writes), or when they need the same exclusive resource. Otherwise the two steps can run together. The domain does not say anything about parallelism: the order comes from the actions themselves.

### ⏱ Real time and the clock

A search runs inside one tick, on the thread of the mission. It can take milliseconds or seconds, and it allocates memory. The planner is therefore not part of the control period of a robot: on hardware, keep it on a computer or a thread that is not the one of the motors ([The real-time core](../architecture/14-the-real-time-core.md)). In a simulation the clock stops during the search, so the result does not change.

How long is a search? It depends first on the number of objects, because the planner prepares every action for every object. A cafe with 20 places, one goal, an optimized build, two cores of a server:

| Cups in the world | Plan for `(on c5 p1)` | Plan for "a clean cup on p1" | Start of the mission |
|-------------------|-----------------------|------------------------------|----------------------|
| 10 | 8 ms | 3 ms | 2 ms |
| 100 | 23 ms | 16 ms | under 1 ms |
| 1,000 | 0.29 s | 0.26 s | under 1 ms |

The other steps of the run do not change: they read the few facts of the plan. The memory of the program grows by about 100 MB at the first search with 1,000 cups, then stays there. So a home with 1,000 objects is possible, with `background: true`: 0.3 s is too long for a step of the robot. The measurement is `tests/Mission/BenchManyObjects.cpp`, run by hand; a debug build is two to ten times slower.

The `timeout` of the search is the only wall-clock time of a run. When a search stops on its timeout, the trace says "the result depends on the machine": a CI must not rely on it.

## 🚧 Limits

- A search blocks the step of the mission while it runs (see above), unless the planner has a `latency` or `background: true`. Then one thread, kept for the whole mission, runs the searches. A search that nobody wants any more is told to stop, and the mission does not wait for its end.
- The preconditions of a durative action are not read again before it starts.
- The order between steps is read from the atoms each end of an action names. A quantified variable (`forall (?y - zone) ...`) matches any object, so a step with a `forall` waits for more steps than needed.
- Two steps that overlap in a temporal plan and need the same exclusive resource are not ordered by the executor: the scheduler makes the second one wait for the resource.
- Two steps running together share the blackboard of the tree: two `parameters` of the same name in parallel bindings would clash.
- PA-BT reads only the plain preconditions (atoms and `not` atoms, `at start` and `over all`). A `forall`, an `or` or a number is not read: an order written with `forall` (as in the Painter domain) is lost, the goal conditions are made true in the order of the list. PA-BT does not move a subtree when an action undoes a condition reached before it (the "conflicts" of the paper): the tree reaches the condition again.
- The PickAndPlace, Painter, DualArm and HumanoidWalk (`serve_coffee`) demos have PDDL scenarios. LineFollower does not.

## 🔗 Next

- [Talking to the robot](09-talking-to-the-robot.md): the layer above the planner, where a person asks for a goal in words.
- [Case studies](../case-studies/README.md): the PDDL scenarios of PickAndPlace, Painter and DualArm.
- [API reference](../reference/api/README.md): the other classes a scenario logic uses.
