# 🧭 Which piece for which job

[⏫ Concepts](README.md)

You want a robot that sorts a table when somebody asks. RobotIK has skills, behavior trees, GRAFCETs, a planner, rules, beliefs, a dialog, roles and recipes. Each one has its page. This page says which one to take, where to write it, and how to organise the files of a project so that it stays small.

Think of a workshop. The person at the front desk listens to a customer and writes an order. The rulebook on the shelf says which glue goes with which wood. The foreman reads the order and the rulebook, looks at the shop, and decides who does what next. The workers know the gestures. No good workshop asks the front desk to hold the saw, nor the saw to read the rulebook.

## 👥 Who decides what

Words, rules and gestures are three kinds of knowledge, and one tool is good at each. A **language model** reads words well, and invents things. A **logic program** (PDDL, Prolog) never invents anything, and understands no sentence. A **skill** knows how to move, and not why. Putting them together, each one in its place, is what people call neuro-symbolic. In RobotIK it is not a mode to switch on: it is what you get when a mission has a dialog, rules and a planner.

```mermaid
flowchart TD
    P["Person: words"] --> L["Language model:<br/>which form, which values?"]
    L -- "a goal, checked" --> A["Agenda:<br/>which goal now?"]
    L -- "a fact, checked" --> B["Beliefs:<br/>seen, told"]
    S["Sensors"] --> B
    B --> K["Knowledge:<br/>is it true? True, false or unknown"]
    R["Rules: PDDL, Prolog, C++"] --> K
    A --> D["Supervisor:<br/>recipe, plan or question?"]
    K --> D
    D --> E["Skills:<br/>how to move"]
    E --> M["Robot"]
```

| Piece | The question it answers | What it never does |
|-------|-------------------------|--------------------|
| Language model | What does this person want, or tell me? | Choose a step, move the robot, write a belief that the domain does not know |
| Beliefs | What was seen, and what was told, by whom? | Compute, guess |
| Rules | What follows from what I know? | Remember, act |
| Agenda and supervisor | Which goal now, and by which method? | Know how the goal is reached |
| Planner | Which actions lead there, from here? | Run them, decide the goal |
| Skill | How does the robot do this action? | Decide if it is a good idea |
| Scheduler | Which skill may run now, with which arm? | Choose the skill |
| Assertions | Did it work, in truth? (simulation only) | Help the robot |

Two borders matter more than the others.

**Words stop at the form.** The language model fills the arguments of a goal or of a fact, among the objects that exist. The C++ checks each value. A model that makes a mistake gives a wrong request, never a wrong move.

**Unknown is an answer.** Between the sensors and the planner, a fact is true, false or unknown. When a plan is missing because of an unknown fact, the robot asks a person ([When the robot asks](13-roles.md#-when-the-robot-asks)). It does this without a line of code, because the domain says which facts a person may tell.

## 🔎 I want to…

| I want… | Write | Where |
|---------|-------|-------|
| a new gesture of the robot | a skill, `skills.add({ .name = "Pour(?cup)" }, …)` | C++ |
| to take and to release objects with a vacuum cup | nothing: `addGripperSkills(skills, robot)` | C++, one line |
| the robot to know something that it sees | an observer, `domain.observe("full", …)` | C++ |
| to know what is held, or what is in a box | nothing: `robotik::observers::isHolding`, `isInside`, … | C++, one line |
| to say that something follows from other facts | a `:derived` rule | the domain, `x.domain.pddl` |
| the same, for knowledge that grows without a compiler | a rule in Prolog | `x.pl` |
| to give a fact that never changes | `facts:` | the scenario or the mission file |
| a person to be able to tell a fact | `domain.ask("belongs", "Where does the {0} go?")` | C++ |
| a person to be able to ask for a goal | `domain.offer("sorted")`, then `serve:` | C++, then the mission |
| the robot to reach a state once | `goals:` | the mission |
| a state to stay true | `keep:` | the mission |
| the robot to go somewhere when it is free | `rest:` | the mission |
| always the same steps, in the same order | a behavior tree | `x.bt.yaml` |
| a sequence that somebody certified, or an industrial cell | a GRAFCET | `x.grafcet.json` |
| the known way first, and the planner when it fails | a recipe | `recipes:` in the mission |
| the robot to answer or to do something that is not a goal | a dialog tool, `tools.bind(…)` | C++ |
| any object that fits, without its name | a variable, `(on ?cup table1)` | wherever a goal is written |
| the object that is somewhere now, whatever its name | `(and (now (on ?c table2)) (on ?c table1))`: the robot asks when two fit | wherever a goal is written |
| the compiler to check the goals of my program | `Entity<"cup">`, `Predicate<Cup, Place> on{ "on" }`, then `on(cup, table1)` | C++, compared with the domain file by `expect` |
| to write an action and its skills in one place | `domain.action({ .name = "pick", … })` | C++, instead of the domain file |
| my program to give a goal | `mission.submit("(sorted apple)")`, or `robotik::run(mission, "(sorted apple)", 60.0_s)` to wait for it | C++ |
| people around the robot, in the simulator | actors and a story | the world, `x.story.yaml` |
| to know if the run is good | a metric, then an assertion | C++, then the scenario |

One rule explains most of the table: **what touches the robot is C++, what says what you want is a file.** A gesture, an observer, or the list of what a person may ask needs a compiler, because a mistake there moves a machine. The goals, the rules of the shop and the words change every week, so they do not.

## 🔀 Which controller

A mission has one thing in charge of the next skill. Choose it by asking who knows the order of the steps.

```mermaid
flowchart TD
    Q1{"Who knows the order<br/>of the steps?"}
    Q1 -- "I do, always the same" --> Q2{"Must an engineer<br/>read and certify it?"}
    Q2 -- "yes" --> G["GRAFCET"]
    Q2 -- "no" --> T["Behavior tree"]
    Q1 -- "it depends on the situation" --> Q3{"Can you say<br/>what must be true?"}
    Q3 -- "yes" --> M["Mission: goals, serve, keep"]
    Q3 -- "no, the robot reacts<br/>to what happens" --> T
    M -- "I know a good way<br/>for some goals" --> R["Mission with recipes"]
```

A tree and a mission are not enemies. A recipe is a tree that says which goal it reaches, so you can start with a tree, then give it to a mission when the first exception comes.

Knowledge does not need a planner. A robot at a reception desk may be driven by a behavior tree, and still have a domain, facts and rules: `controller.knowledge` gives them to it, a condition of the tree reads them, and the language model gets them in words.

```yaml
controller:
  behavior_tree: scenarios/welcome.bt.yaml
  knowledge:
    domain: scenarios/hall.domain.pddl
    rules: scenarios/hall.pl
```

## 🪜 Start small

You do not need all the pieces to start. Each level adds one kind of file, and what you wrote before stays.

| Level | The robot… | You add | Example |
|-------|------------|---------|---------|
| 1. Move | goes where the program says | a robot model, a few C++ lines | [Four small programs](../tutorials/02-four-small-programs.md), program 1 |
| 2. Act | runs skills in the order that you wrote | skills, a behavior tree | [Skills and a behavior tree](../tutorials/06-skills-and-a-behavior-tree.md) |
| 3. Plan | finds the order itself | a domain, observers, a goal | [A robot that reasons](../tutorials/13-a-robot-that-reasons.md), step 1 |
| 4. Reason and talk | deduces what nobody wrote, understands a sentence, asks for what it misses | a rule, a dialog | the same, step 2 |

The robot of level 4 in this tutorial has 20 lines of C++, a domain of two actions and a rule of three lines.

## 🗂 Organise the files of a project

One plugin is one robot and its job. Its scenarios are the situations in which you try it.

```text
📦 MyRobot/
┣ 📄 plugin.yaml                  ⬅️ the list of the scenarios
┣ 📂 src/
┃ ┣ 📄 MySkills.cpp               ⬅️ how it moves: one class per gesture that the core does not have
┃ ┣ 📄 MyLogic.cpp                ⬅️ what it can do and see: skills, observers, bindings, questions
┃ ┗ 📄 Plugin.cpp                 ⬅️ two lines
┣ 📂 worlds/
┃ ┗ 📄 shop.world.yaml            ⬅️ what exists: robots, objects, people
┗ 📂 scenarios/
  ┣ 📄 shop.domain.pddl           ⬅️ the words of the job: types, facts, actions, what "done" means
  ┣ 📄 shop.pl                    ⬅️ the knowledge of the place
  ┣ 📄 shop.mission.yaml          ⬅️ what the robot is for, shared by the scenarios
  ┗ 📄 two_customers.scenario.yaml ⬅️ one situation, and what must be true at the end
```

Some habits keep it small:

- **One skill for every object.** Write `Pour(?cup)` once, not `Pour(espresso)` and `Pour(tea)` in a loop. A new cup in the world file then needs no C++.
- **Name a skill like its action.** The action `pick_up` runs the skill `PickUp` when both take the same arguments. Write a `bind` only when an action needs several skills, or fewer arguments.
- **One logic for the plugin.** `LogicPlugin<MyLogic, "my_company.my_robot">` gives it to every scenario. The scenarios differ by their files, not by a flag in the constructor.
- **Put the job in the domain.** The name of a scenario, a kind of object or an order of steps in a skill is a sign that a sentence of the domain is missing.
- **Keep the verdict out of the C++.** The logic publishes numbers; the assertions judge ([Your own plugin](../tutorials/07-your-own-plugin.md)).

On a real robot without the simulator, the same skills and observers go in a program that makes a `RoboticCell` and a `Mission` ([Run a mission without the simulator](../guides/run-a-mission-without-the-simulator.md)). The domain and the rules are the same files.

## 🩺 Signs that a piece is in the wrong place

| You see… | Move it to… | Why |
|----------|-------------|-----|
| an observer that combines two other facts | a `:derived` rule | the planner does not know an observer: it cannot reach what it cannot compute |
| the same condition in an observer and in the effects of three actions | a `:derived` rule | one sentence, read by the planner and by the robot |
| steps of the job in the prompt of the language model | the domain, or a tree | a prompt is a wish: nothing checks that the model follows it |
| the order of the actions in a file `x.pl` | the domain | Prolog runs at the decision, and does not know what an action changes |
| a skill that reads the beliefs to choose the next object | `keep:` and `domain.estimate` | the agenda chooses the object, and a person who asks passes first |
| a tree with a branch for each thing that may go wrong | a goal, with the tree as a recipe | the planner starts again from what is true now |
| a goal with twelve literals for independent objects | `keep:` | one failure would drop the plan of all the others |

## 🚧 Limits

- The language model reads words. It does not see the images of the cameras ([Limits of the dialog](09-talking-to-the-robot.md#-limits)).
- Rules in Prolog and in C++ give the value of now. The planner cannot make them true: an action changes only what the domain says.
- One controller per mission. A robot that must follow a certified sequence and serve people has a mission, with the sequence as an `exclusive` recipe.

## 🔗 See also

- [A robot that reasons](../tutorials/13-a-robot-that-reasons.md): the pieces of this page, one after the other.
- [How a mission decides](../architecture/16-how-a-mission-decides.md): the classes behind the first diagram.
- [The PDDL planner](08-pddl-planner.md), [Talking to the robot](09-talking-to-the-robot.md), [A role instead of a script](13-roles.md): one piece per page.
