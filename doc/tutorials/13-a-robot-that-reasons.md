# 🧠 A robot that reasons

[⏫ Tutorials](README.md)

Two bricks, an apple and a pear lie on a table, between a box of bricks and a box of fruit. You want an arm that sorts them. You do not want to write the order of its moves, nor a line for each object, nor every sentence that a visitor may say.

In this tutorial you run this robot in two steps. In step 1, a planner finds the moves. In step 2, one rule says where things go, a visitor talks to the robot, and the robot asks a question when it needs one. You read all its files: 20 lines of C++, two actions and one rule. Then you change them.

You use the `Sorter` tutorial plugin, in `doc/tutorials/Sorter/`. You need [Your first plugin](04-your-first-plugin.md) before this one. [Which piece for which job](../concepts/14-which-piece-for-which-job.md) gives the reasons behind the choices.

## ▶ 1. Give a goal

Build the plugin, then run its first scenario:

```bash
make robotik_sorter
cd build/linux-gcc-debug/lib/robotik/plugins/Sorter
../../../../bin/robotik-run scenarios/sort.scenario.yaml --trace
```

```text
  0 s  Hover(apple)  SUCCEEDED  (1.22 s)
  1.23 s  Reach(apple)  SUCCEEDED  (0.88 s)
  2.12 s  Grasp(apple)  SUCCEEDED  (0.01 s)
  2.14 s  Hover(apple)  SUCCEEDED  (0.89 s)
  3.04 s  Hover(fruit_box)  SUCCEEDED  (1.42 s)
  4.47 s  Release  SUCCEEDED  (0.01 s)
  4.49 s  Hover(red_brick)  SUCCEEDED  (1.56 s)
  6.06 s  Reach(red_brick)  SUCCEEDED  (0.89 s)
  6.96 s  Grasp(red_brick)  SUCCEEDED  (0.01 s)
  6.98 s  Hover(red_brick)  SUCCEEDED  (0.91 s)
  7.9 s  Hover(brick_box)  SUCCEEDED  (1.3 s)
  9.21 s  Release  SUCCEEDED  (0.01 s)
  goal (sorted red_brick) and (sorted apple) at 0 s: plan reached (9.23 s)
  plan 0 at 0 s (start): solved (pick apple) (place apple fruit_box) (pick red_brick) (place red_brick brick_box)
[PASS] (inside red_brick brick_box)  ((inside red_brick brick_box) = 1)
[PASS] (inside apple fruit_box)  ((inside apple fruit_box) = 1)
[PASS] (< time 60)  (time = 9.24)
[PASS] default                  seed=1      controller succeeded at 9.24 s (perception truth, microphones: perfect transcript)  time=9.24
```

The line `plan 0` has four actions, and nobody wrote them. This is the whole mission, in `scenarios/sort.scenario.yaml`:

```yaml
  mission:
    domain: scenarios/sorter.domain.pddl
    facts: [ (belongs red_brick brick_box), (belongs apple fruit_box) ]
    goals: [ (sorted red_brick), (sorted apple) ]
```

`goals` says what you want. `facts` says what the robot knows and cannot see: no camera tells in which box an apple goes.

## 📜 2. Say what the words mean

`sorted` is a word of this job, not of RobotIK. Open `scenarios/sorter.domain.pddl`, which defines it:

```lisp
  (:derived (sorted ?t - thing)
    (exists (?b - box) (and (in ?t ?b) (belongs ?t ?b))))

  (:action pick
    :parameters (?t - thing)
    :precondition (hand_empty)
    :effect (and (holding ?t) (not (hand_empty))
                 (forall (?b - box) (not (in ?t ?b)))))

  (:action place
    :parameters (?t - thing ?b - box)
    :precondition (holding ?t)
    :effect (and (in ?t ?b) (hand_empty) (not (holding ?t)))))
```

The first rule reads: a thing is sorted when there is a box that it is in, and where it belongs. The two actions say what the arm can change. The planner looks for a chain of actions that makes `sorted` true.

The types come from the world. In `worlds/table.world.yaml`, each object has a `kind`, and this kind is a type of the domain:

```yaml
    - id: apple
      type: prop
      kind: fruit
      words: [apple]
```

## 🔧 3. Connect the words to the robot

A plan is text. The plugin says how the robot sees each fact and does each action. This is all of its C++, in `src/Plugin.cpp`:

```cpp
class SorterLogic final: public robotik::ScenarioLogic
{
public:

    void setup(robotik::Mission& p_mission) override
    {
        // What it can do: Hover(?object), Reach(?object), Grasp(?object) and
        // Release, for every object of the world.
        robotik::addGripperSkills(p_mission.skills(), p_mission.cell().robot());

        // What it sees.
        robotik::PlanningDomain& domain = p_mission.planning();
        domain.observe("holding", robotik::observers::isHolding);
        domain.observe("hand_empty", robotik::observers::isHandEmpty);
        domain.observe("in", robotik::observers::isInside);

        // What a person may tell it, and ask for.
        domain.ask("belongs", "Where does the {0} go?");
        domain.offer("sorted");

        // How an action becomes skills: {0} is its first argument.
        domain.bind("pick",
                    { "Hover({0})", "Reach({0})", "Grasp({0})", "Hover({0})" });
        domain.bind("place", { "Hover({1})", "Release" });
    }
};

using SorterPlugin = robotik::LogicPlugin<SorterLogic, "robotik.sorter">;

ROBOTIK_EXPORT_PLUGIN(SorterPlugin)
```

Read it with the domain beside it. Each predicate has one line that says where its value comes from: three are seen (`observe`), one is told (`ask`), and `sorted` is computed by the domain. Each action has one line that says which skills do it. No object has a line: `Hover(?object)` serves the apple as it serves the box.

If you forget a line, the scenario does not start, and the message names what is missing.

The action is in the domain file and its skills are here. When you prefer to write both in one place, `domain.action` replaces the `(:action ...)` and the `bind` ([An action written in C++](../concepts/08-pddl-planner.md#-an-action-written-in-c-with-its-skills)).

## 💬 4. Let a visitor ask

The second scenario has the same C++. It adds a person, a language model and a rule. It needs SWI-Prolog when RobotIK is built: `apt install swi-prolog-nox`, then `make`.

```bash
../../../../bin/robotik-run scenarios/sort_and_talk.scenario.yaml --trace
```

```text
  story  0.01 s user says 'Put the blue brick away, please.' to robot
  story  0.01 s robot says 'OK.' to user
  story  4.62 s robot says 'It is done.' to user
  story  4.63 s user says 'And the apple.' to robot
  story  4.63 s robot says 'OK.' to user
  story  6.14 s robot says 'Where does the apple go?' to user
  story  6.15 s user says 'With the fruit.' to robot
  story  6.15 s robot says 'OK.' to user
  story  10.52 s robot says 'It is done.' to user
  story  10.53 s user says 'The pear too.' to robot
  story  10.53 s robot says 'OK.' to user
  story  15.54 s robot says 'It is done.' to user
  ...
  goal (sorted blue_brick) at 0.01 s: plan reached (4.6 s)
  goal (sorted apple) at 4.63 s: plan failed, planner: unsolvable (note: the goal needs atoms that no action can reach) (no replan left) (1.5 s)
  goal (sorted apple) at 6.15 s: plan reached (4.36 s)
  goal (sorted pear) at 10.53 s: plan reached (5 s)
[PASS] (inside blue_brick brick_box)  ((inside blue_brick brick_box) = 1)
[PASS] (inside apple fruit_box)  ((inside apple fruit_box) = 1)
[PASS] (inside pear fruit_box)  ((inside pear fruit_box) = 1)
[PASS] (== mission.questions 1)  (mission.questions = 1)
```

(The skills and some lines are left out.)

Three requests, and three different stories:

- **The blue brick.** The scenario gives one fact, about the red brick. The robot knows for the blue one, and does it.
- **The apple.** The robot has no example of a fruit. No plan exists, so it asks.
- **The pear.** The robot does not ask again.

No line of the plugin or of the scenario says when to ask. The next steps show where it comes from.

## 🧮 5. One rule in place of a list

`scenarios/sorter.pl` has one rule:

```prolog
belongs(Thing, Box) :-
    kind(Thing, Kind),
    kind(Example, Kind),
    belongs(Example, Box).
```

It reads: a thing belongs in a box if another thing of the same kind belongs there. One example of each kind is enough. The example may be a fact of the scenario, as for the bricks, or the answer of a visitor, as for the fruit. With forty objects on the table, the rule is the same.

Why Prolog here, and PDDL for `sorted`? The arm can change `in`, so the planner must know what `sorted` means after each action: the rule is in the domain. No action changes where a pear goes, so this rule can be in a file of its own, for a person who does not know the actions ([Rules](../concepts/08-pddl-planner.md#-rules-what-follows-from-what-the-robot-knows)).

## 👂 6. What the language model does

The mission of the second scenario says what a visitor may ask:

```yaml
  mission:
    role: You help a visitor to sort a table. Answer in one short sentence.
    domain: scenarios/sorter.domain.pddl
    rules: scenarios/sorter.pl
    facts: [ (belongs red_brick brick_box) ]
    serve: (sorted ?thing)
```

RobotIK makes two forms from the domain and the C++: `achieve_sorted(thing)`, because the plugin offers this goal, and `tell_belongs(thing, box)`, because a person may tell this fact. See them, with the values that each field accepts:

```bash
../../../../bin/robotik-run scenarios/sort_and_talk.scenario.yaml --tools
```

The language model reads "With the fruit." and fills one field: `box = fruit_box`. That is all it does. It does not know the plan, and it cannot move the arm. In the tests it is a script, `scenarios/sorter.dialog_script.yaml`. With a real one, you may say the same things in other words:

```bash
../../../../bin/robotik-run scenarios/sort_and_talk.scenario.yaml --llm local --trace
```

[A robot that talks](11-a-robot-that-talks.md#-6-talk-to-a-model-on-your-computer) installs the model `local`. A real model is slower, and it may misread a sentence. The robot then asks again, or sorts the wrong object, but it never makes a move that the domain does not have.

## ❓ 7. Why it asked for the apple, and only then

When the planner finds nothing, the robot looks at what a person may tell about the apple: `(belongs apple ?)`. It supposes each answer in a copy of its beliefs, the apple in the box of bricks and the apple in the box of fruit, and plans again. A plan exists, so the answer is worth a question.

Take the opposite case: the arm has lost its vacuum cup. Wherever the apple goes, there is no plan. The robot then says that it cannot do it, and asks nothing. [How a mission decides](../architecture/16-how-a-mission-decides.md) follows this exchange class by class.

## 🧪 8. Try this

Work on the copies in `build/`, in the folder where you are.

**A wrong place.** In the second scenario, replace the fact by `facts: [ (belongs red_brick fruit_box) ]`. Nobody wrote anything about the blue brick, but it now goes with the fruit: the rule follows its only example. The assertions see it.

```text
  goal (sorted blue_brick) at 0.01 s: plan reached (4.86 s)
[FAIL] (inside blue_brick brick_box)  ((inside blue_brick brick_box) = 0)
```

**A new object.** Add an orange to `worlds/table.world.yaml`, `kind: fruit`, at `[0.50, -0.05, 0.02]`, with `words: [orange]`. In the first scenario, add `rules: scenarios/sorter.pl` and the goal `(sorted orange)`. You change no C++:

```text
  goal (sorted red_brick) and (sorted apple) and (sorted orange) at 0 s: plan reached (13.73 s)
  plan 0 at 0 s (start): solved (pick apple) (place apple fruit_box) (pick orange) (place orange fruit_box) (pick red_brick) (place red_brick brick_box)
```

**Any fruit.** In the first scenario, replace the line `goals:` by `goals: (exists (?f - fruit) (sorted ?f))`. You do not say which fruit, and the planner chooses ([A goal that names no object](../concepts/08-pddl-planner.md#-a-goal-that-names-no-object)):

```text
  goal (sorted ?f) at 0 s: plan reached (4.49 s)
  plan 0 at 0 s (start): solved (pick apple) (place apple fruit_box)
[FAIL] (inside red_brick brick_box)  ((inside red_brick brick_box) = 0)
[PASS] (inside apple fruit_box)  ((inside apple fruit_box) = 1)
```

It takes the apple: the fact says where it goes, and nobody said it for the pear. The assertion about the brick fails, because nobody asked for the brick any more.

**The red one.** Play `the_red_one.scenario.yaml`. Its goal names no object, only a color: `(and (now (red ?t)) (in ?t fruit_box))`. The domain declares `(red ?t - thing)`, and the value comes from the `color` of the world file. No line of C++ speaks of colors ([What the world file says](../reference/06-pddl-planner.md#-what-the-world-file-says)):

```text
  goal (in red_brick fruit_box) at 0 s: plan reached (4.68 s)
  plan 0 at 0 s (start): solved (pick red_brick) (place red_brick fruit_box)
```

**Something to keep.** Keep the orange. In the first scenario, replace the line `goals:` by `keep: (sorted ?thing)`, and add `timeout: 40` beside `world:`. The robot now sorts every object, one at a time, and would start again if somebody moved one ([What must stay true](../concepts/13-roles.md#-what-must-stay-true)):

```text
  goal (sorted red_brick) at 0 s: plan reached (4.42 s)
  goal (sorted blue_brick) at 4.43 s: plan reached (4.78 s)
  goal (sorted apple) at 9.22 s: plan reached (4.36 s)
  goal (sorted pear) at 13.59 s: plan reached (5 s)
  goal (sorted orange) at 18.6 s: plan reached (4.5 s)
```

Restore the files with `cp` from `doc/tutorials/Sorter/` when you have finished.

## 📦 The same robot without a plugin

Run [LearnFact](../../examples/18-LearnFact.cpp) from the repository root on Linux. It uses the [Sorter world](Sorter/worlds/table.world.yaml) and [domain](Sorter/scenarios/sorter.domain.pddl).

```bash
make robotik-example-learn
build/linux-gcc-debug/bin/robotik-example-learn
```

The arm sorts the apple. The first attempt to sort the pear should fail. The robot knows where the pear is, but only the apple has a destination. The goal `sorted` requires the object to be inside a box where it belongs.

The program calls `mission().learn(...)` to add `(belongs pear fruit_box)`. It retries the same goal and checks the position of the pear in the simulator.

Try adding `(belongs pear fruit_box)` beside the initial apple fact. Rebuild and run the program again. The first attempt now succeeds, so the example returns `EXIT_FAILURE`. Its test expects a missing fact. Remove the extra fact and rebuild.

A plugin lets the simulator and `robotik-run` find your robot. A C++ program can do without it. It gives the same `setup` as a function, then goals, and waits. From `tests/Examples/TestReasoningRobot.cpp`:

```cpp
robotik::CellDesc cell = robotik::loadWorld("worlds/table.world.yaml", assets).take();

robotik::MissionSpec spec;
spec.knowledge.domain = "scenarios/sorter.domain.pddl";
spec.knowledge.facts = { robotik::parseLiteral("(belongs apple fruit_box)").take() };
spec.perception.fidelity = robotik::PerceptionFidelity::Truth;

auto opened = robotik::require(
    robotik::Simulation::openWorld(std::move(cell), std::move(spec), sorter));
robotik::Mission& mission = opened->mission();

if (auto const done = robotik::run(*opened, "(sorted apple)", 60.0_s); !done)
{
    std::cerr << done.error() << '\n';   // why it is not reached
}
mission.learn({ "belongs", { "pear", "fruit_box" }, "me" });
robotik::run(*opened, "(sorted pear)", 60.0_s);
```

A goal may also be written without a string, `robotik::run(*opened, sorted(any<Fruit>("fruit")), 60.0_s)`: the compiler then refuses a wrong word ([Goals that the compiler checks](../concepts/08-pddl-planner.md#-goals-that-the-compiler-checks)). `run` gives one goal and waits. A program that does something else meanwhile calls `submit`, then `step` at each control period, and reads `goalState`.

`sorter` is the body of `setup` of step 3. On a real robot, a `Mission` borrows the hardware cell, with the same skills, observers, domain and rules ([Run a mission without the simulator](../guides/run-a-mission-without-the-simulator.md)).

## 🔗 Next

- Choose the pieces of your own robot: [Which piece for which job](../concepts/14-which-piece-for-which-job.md).
- A robot on wheels that does this in a room, with a child who undoes its work: [A room to keep tidy](../case-studies/tidy-room.md).
- Every key of a mission: [The scenario file](../reference/04-scenario-file.md#-mission).
