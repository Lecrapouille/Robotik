# 🗺 Roadmap: missions, from a goal to a robot that lives in a home

[⏫ Documentation](README.md)

This page says what is done, what comes next and in which order, for the part of RobotIK that decides: roles, plans, recipes and dialog. Each work that ends updates it: move what is done, add what was found. The page [A role instead of a script](concepts/13-roles.md) explains the ideas.

Size: S is one session, M is two or three, L is more.

## ✅ One cell API for missions

| Change | Check |
|---|---|
| `Mission::cell()` gives access to the same robots on hardware and in simulation. | [Cell API](reference/api/robotic-cell.md) |
| The examples distinguish a scene, a cell, a mission and a packaged scenario. | [Four small programs](tutorials/02-four-small-programs.md) |
| A generated view and a joint found at startup use the same axis commands. | [Joint commands](reference/api/joints.md) and [C++ examples](../examples/README.md) |
| Read accessors use nouns. | [Migration guide](guides/migrate-cell-api.md) |
| One final `Mission` borrows a cell. `Simulation` owns the world, mission, story, faults and verdict. | [Clock and reset tests](../tests/Runtime/TestStepTime.cpp) |
| The hardware loop can keep its cell across jobs. | [Driver test](../tests/Mission/TestMissionWithoutSimulation.cpp) |

Next, compare the sensor, fault and reset order of a recorded episode in the
headless host and the viewer. Keep the physics specialization in `SimulatedCell`
until both hosts can share a simpler driver interface.

## ✅ Done (pull request 14)

| What | Where |
|------|-------|
| A role in place of a script: `serve`, `rest`, questions, answers learnt | `mission:`, `Agenda` |
| Five causes of failure, a question only when an answer helps | `PlanFailure`, `MissionDialog` |
| Searches in one thread, late plans checked, preconditions read again | `PlanExecutor`, `KairosPlanner` |
| Two plain actions that touch the same fact do not overlap | `PlanGraph` |
| A behavior tree or a GRAFCET declares the goal it achieves | `recipes:`, `Supervisor` |
| The end of a method is not the success of the goal: the beliefs are read, and a robot that cannot see its work says so | `mission.unconfirmed` |
| One tree for every object: `Detect(${object})` | `TreeFile`, `controller.arguments` |
| What must stay true, one object at a time, the least work first | `keep:`, `PlanningDomain::estimate` |
| A room to keep tidy: `tidy` is a rule, a toy in the wrong box is not tidy | `demos/TidyRoom` |
| One place says whether a fact is true, for the planner, the role, the assertions, a GRAFCET and the language model; rules in PDDL, in C++ and in Prolog; unknown is not false | `Knowledge`, `PlanningDomain::derive`, `rules: x.pl`, `extensions/prolog/` |
| A program gives goals, follows them and cancels them | `Mission::submit`, `cancel`, `goalState`, `evaluate` |
| Stop works with a behavior tree and a GRAFCET too; a pause keeps the goal of a role | `Mission::pause`, `MethodRunner` |
| A fact about something else changes neither the plan nor the question; a cancelled goal takes back its question | `Supervisor::learnt`, `MissionDialog` |
| `Mission` split: methods, cameras, queries and basic skills apart | `src/autonomy/Mission/` |
| The CI plays the scenarios of ten plugins | `make check-demos` |
| The tree, the planner or the role decides at its period; the skills move the robot at each step | `controller.decision_period`, `Mission::update` |
| One request is one person: another one waits, and the answer goes to who asked | `Conversation`, `two_visitors` of Reception |
| What is kept, what is not, what is unknown; somebody moves an object | `mission.keep.*`, `move_object` |

## ✅ Done (one way to give a goal, a robot in a few lines)

| What | Where |
|------|-------|
| One way to give a goal, for a person, a scenario and a program; the first one starts the mission, a failed start is a message | `Mission::submit`, `cancel`; `achieve` is removed |
| One `Knowledge` and one planner per mission: the domain is read once, not at each goal | `Mission`, `MethodRunner` |
| A robot with a behavior tree or a GRAFCET has facts and rules too | `controller.knowledge` |
| The domain, the facts and the rules stand beside the goals | `mission.domain`, `facts`, `rules` |
| What an interface shows, in one struct, read only | `Mission::diagnostics` |
| One skill for every object, made when somebody asks | `skills.add({ .name = "Grasp(?object)" }, maker)` |
| An action runs the skill of its name, without a binding | `PlanExecutor` |
| Observers and skills that three demos wrote again | `robotik::observers`, `ObjectSkills.hpp`, `addGripperSkills` |
| A new scenario of a plugin needs no C++ | `LogicPlugin`, a default logic in `ScenarioPlugin` |
| A person may ask for a goal that a rule computes | `offer("sorted")` |
| The search of a question, and the checks of a role, in their own classes | `Inquiry`, `RoleCheck` |
| One function per action of a story, per phase of an assertion, per stage of the physics model, per kind of headless run | `StoryReader.cpp`, `Story.cpp`, `Assertions.cpp`, `MujocoBackend.cpp`, `Headless.cpp` |
| The red button stops every robot (`tidy_room`: the arm and the base together) | `stopSkills`, `ScenePanel.cpp` |
| The timeline of the simulator in small functions, one per band | `Rows`, `TimelinePanel.cpp` |
| Each key of a file is named once, with the variable that gets it | `ConfigNode::read` |
| The checks of a world and of a story, the generated cases, `plugin.yaml`, the straight move and the tick of a plan in small functions; the most complex function of the core has 25 branches, it had 72 | `CellDesc.cpp`, `ValidateScenario.cpp`, `Experiment.cpp`, `PluginCatalog.cpp`, `LinearMove.cpp`, `PlanExecutor.cpp` |
| Facts left in the older place are a load error; the tests read every scenario of the demos | `MissionFile.cpp`, `Demos.EveryScenarioIsReadable` |
| One run per skill in one struct; the views of a story; the rollers of the wheels apart | `SkillScheduler`, `Story::requireEvent`, `MujocoRollers.cpp` |
| Which piece for which job, how a mission decides, a robot that reasons in 20 lines of C++ | [concept 14](concepts/14-which-piece-for-which-job.md), [architecture 16](architecture/16-how-a-mission-decides.md), [tutorial 13](tutorials/13-a-robot-that-reasons.md) |

## ✅ Done (goals without names, actions in one place)

| What | Where |
|------|-------|
| A goal may name no object: `(on ?cup table1)`, a clean one with `(exists ...)`; the planner chooses it, and chooses again when it plans again. One goal type, `goal_pddl` and `Launch::achievePddl` are removed | `Goal`, `parseGoal`, `Knowledge::complete` |
| The end of such a goal is read in the beliefs, as for the others | `Knowledge::evaluate(Goal)` |
| An action and its skills in one declaration, beside the domain file | `PlanningDomain::action` |
| Stop holds from the next step, not from the next decision, and for the skills that a program asked for | `Mission::stop`, `Supervisor::stop` |
| A fact may come before the first goal | `Mission::learn` |
| A program gives a goal and waits for it, with the reason of a failure | `robotik::run(host, goal, limit)` |
| The name of a skill has one spelling, whatever its spaces | `parseSkillCall`, `toString` |
| A recipe is checked for every object with one read of its file, and makes no skill | `checkTreeFile`, `SkillScheduler::canObtain` |
| What 1,000 objects cost is measured: the search, and nothing else | `tests/Mission/BenchManyObjects.cpp`, [concept 08](concepts/08-pddl-planner.md#-real-time-and-the-clock) |

## ✅ Done (which object, and goals that the compiler checks)

| What | Where |
|------|-------|
| A goal says which object it is about by what is true now: `(and (now (on ?c table2)) (on ?c table1))`. The object stays the same until the end | `Goal::now`, `Supervisor::chooseObjects` |
| The names of the variables change nothing; an object that only helps to describe is never asked for; without an object to choose, `now` is a condition to start | `findSubject`, `Knowledge::findDescribed`, `PlanFailure::NotNow` |
| The robot looks before it asks, and asks before it gives up, when it does not know which object fits | `PlanningDomain::look`, `resolve` (Resolution.hpp), `Supervisor::look` |
| A goal names a color or compares two sizes: the world file gives them, unknown when it says nothing | `WorldFacts`, [reference](reference/06-pddl-planner.md#-what-the-world-file-says) |
| `run(goal, limit)` always returns: while an operator holds the robot, and whatever others cancel meanwhile | `SkillScheduler::stopping` |
| Several objects fit: the robot asks a person which one; "I do not mind" takes the first; without anybody the goal fails and names them | `MissionDialog::askWhich`, `Mission::choose`, `PlanFailure::NoObject` |
| The objects that fit a description, for a program | `Mission::query`, `Knowledge::query(Goal)` |
| Goals and questions in C++ without a string: one line per type and per predicate, compared with the domain file when the mission starts | `Words.hpp`, `PlanningDomain::expect` |
| A goal of a role with a variable is confirmed as the others; a skill that must go on survives `Mission::stop`, whoever asked for it; nothing moves when `run(goal, limit)` returns | `checkRole`, `SkillScheduler::stopAll` |

## 🔜 Next, in this order

### 1. Try it with a real model and in the simulator (S)

Nothing of this work was tried with a real language model. The scripted model of the tests always gives the right tool. The simulator was used with a mouse in `tidy_room` only: the emergency button, the timeline.

By voice, the model still gives the name of an object, or `unknown` when several fit the words ("the red one" and three are red): the robot then asks among all the objects of the type, not among the three. Give the goal tools a way to pass what the person said of the object, as `Goal::now` does. First look at what a real model does with three red cups.

The CI does not play the humanoid: `cafe` takes two minutes and a half in a debug build. It was broken on master for a day, and no check saw it. Play the slow demos once a day, in a job of their own (`make check-demos DEMOS="HumanoidWalk MicroDuck Reception"`).

Done when: a daily job plays the slow demos, `cafe`, `tidy_room` and `two_visitors` run with a local model, ten sentences each, and the wrong answers are written in a table. This table is also the test set of step 7.

### 2. Fewer things to describe by hand (M, then L)

A planner reasons well about what somebody described: the types, the facts, the words, the rules. An engineer writes them, one demo after the other. This is the price of symbols, and a home has more objects than a demo. [KnowRob](https://github.com/knowrob/knowrob) works on the same question: a knowledge base for robots, with an ontology (a shared vocabulary of classes, such as "a cup is a container") and rules in Prolog.

Four sources can write the description, from the surest to the least sure:

1. **What the files already say.** The rules get `kind(Thing, Kind)` and `is_a(Kind, Parent)` from the world. The planner also gets the colors, `(red ?c)`, and `(bigger ?a ?b)`, without a line of C++ (done, `WorldFacts`). The mass and what lies on what at the start are in the world too, and nobody can name them in a goal yet.
2. **An ontology, read once.** A tool in `scripts/` takes the classes that a world names from an OWL file, for example [SOMA](https://github.com/ease-crc/soma), the ontology used with KnowRob, and their parents. It writes a `:types` section and a file of facts in Prolog: a cup contains, a knife cuts. The result is text in the repository, which an engineer reads. The robot does not need the ontology when it runs.
3. **A language model, offline.** It proposes the types, the comments, the words of each object in three languages, and the facts of common sense. The load of the scenario already lists every mistake of form, and the planner says whether each goal has a plan. An engineer reads the difference and accepts it. A model that writes a domain alone makes mistakes that look right: it proposes, it does not decide. [Guan and others](https://arxiv.org/abs/2305.14909) work this way: the model writes the PDDL, and corrects it from the messages of a validator and of a person.
4. **The robot itself.** What it sees (`observe`) and what it is told (`ask`). Today the answers are forgotten at each start. Keep them in a file with their speaker and their date, and load them as facts.

Why not KnowRob itself in RobotIK? Its second version is a C++ library, but its build needs MongoDB, Redland, Raptor and Boost with Python beside SWI-Prolog. RobotIK already has its part that serves here: three values (true, false, unknown), rules in Prolog, facts computed from what the robot sees. What it does better and what we should take: a shared vocabulary (source 2), and facts with an interval of time (step 6). An adapter stays possible: `InferenceEngine` is the interface of a rule language, and a program that already has a KnowRob base can answer behind it.

Done when: a new object of a known kind needs three lines in the world file and nothing else, `(red ?c)` works in a goal without C++, and an answer given yesterday is known today.

### 3. Reactions beside the goals: a receptionist with a role (M)

Reception is the last demo of a service robot with a tree written by hand. To look at a person, to greet them and to keep the head on them are not goals to reach: they happen while the robot works.

- `reactions:` in `mission:`: a condition and a skill, played by the scheduler beside the goal in progress when their resources are free: `when: (approaching ?person)`, `do: Greet(${person})`, once per person or each time.
- The visit is a goal: `(registered ?person)`, then `(at ?person ?room)`, with the recipes `CheckIn` and `Guide`.
- One conversation per person. Today a second person waits for the end of the form of the first one.

Done when: a scenario `receptionist` plays the visits of `welcome`, `check_in_llm`, `escort` and `two_visitors` with one role and no tree, and a visitor who interrupts an escort is greeted without stopping it.

### 4. See the agenda and the reasons in the simulator (S)

`--trace` tells which goal was tried, by which method and why it failed. The simulator does not show it, nor why a fact is true.

Done when: a panel lists the goals that wait, the goal in progress and the last tries (`Mission::diagnostics`), and a click on a fact says where it comes from: seen, told by Alice, computed by a rule.

### 5. Look for what the robot does not know (M)

`keep:` restores what the beliefs say is false. It does nothing for what is unknown: a toy that nobody saw stays where it is. In `tidy_room`, the simulator gives the position of every toy.

- A kept goal that is unknown gives a goal to look: which place was not seen for the longest time?
- `tidy_room` runs with `perception: sensed`, a camera on the base and `perception.tracking`.

- A goal without a name gets no question: "a clean cup" fails when the robot knows no clean cup, and it could ask "is the red cup clean?".
- A question has several sources: look, ask a person, read a register. Today only the person is asked (`PlanningDomain::ask`). Each source has a cost, a delay and a confidence; the cheapest one that may change the plan comes first (`Inquiry` already supposes the answers). A vision model that answers "is this cup clean?" is one more source, with a confidence, never a truth.

- Done for an object that `Goal::now` describes: the robot looks (`PlanningDomain::look`), then asks. `clear_table` plays it with the head camera of the humanoid. The places come in the order of the world: the nearest one first would walk less (`PlanningDomain::estimate`).
- A fact of a `:derived` rule or of a file of rules has no goal to look at by itself: write `look` for its predicate, or find the observed facts below it.

Done when: the robot finds a toy behind a box without help from the truth.

### 6. Knowledge that grows old (M)

What a person says is true until somebody says something else. "The keys are on the table" is not true a week later.

- A lifetime per predicate, written in C++ beside `PlanningDomain::ask`.
- A time window and an exception in the rules: "a brick goes in the blue box, but not the red one". Today two values for one toy are both true.
- A confidence: what a sensor sees wins over what was said, what was said wins over the scenario.
- The robot asks again, or goes and looks, when its knowledge is too old for a goal.

Done when: a told fact that is wrong is dropped after the robot looked, without a line in the plugin.

### 7. A classifier beside the language model (M, to prepare now, to write later)

Today a language model reads each sentence and fills a form (`Conversation`). It takes from a tenth of a second to a minute, and it gives no measure of its doubt. Many sentences need less: "is it a request, an answer or small talk?", "which of these six toys?", "yes or no?". These are choices in a closed list.

A new kind of model does only that. [Jev](https://developers.redhat.com/articles/2026/10/20/jev-bounded-semantic-judgments-messy-text) (TypeSafe) takes a state and typed questions (a choice in a list, yes or no, a score) and gives a probability for each option, without writing text.

| | Language model | Classifier |
|---|---|---|
| Good at | a sentence with several requests, an unknown object, the words of the answer | one choice in a known list, fast, with a probability |
| Bad at | speed, doubt | anything outside its list |

How it fits:

1. The classifier reads the sentence first. The list is what the robot offers now: `DialogTools::specs`, then the objects of the type of each argument. The list is closed, so an answer is always a valid tool with valid objects.
2. Sure: the tool is called at once. Between two options: the robot asks which one, with these two only. Not sure at all: the language model takes the sentence, as today.
3. The language model keeps the words: the questions, the answers, the tone of the role.

To prepare without a choice of product:

- An interface `SentenceClassifier` in `Autonomy/Dialog`, beside `LanguageModel`: a text, a closed list of options, a probability per option. The transport stays in the hosts (`extensions/llm-http`), as for the language models.
- A scripted classifier for the tests, and one that asks the present language model, so that nothing changes without a new service.
- The thresholds in `x.llm.yaml`, set from the sentences of step 1.

Before the choice of a model: Jev is a closed service on the network, without weights to download. The words of a family would leave the home, and a robot without network would not understand. A small open model that runs on the robot must be measured on the same sentences. "Stop" never goes through a model, whichever it is.

Done when: on the sentences of step 1, the pair is faster than the language model alone and makes no more mistakes.

### 8. Choose a method by its results (M)

The recipes are tried in the order of the file. The mission already keeps every try with its time and its end (`Attempt`).

- For each method: how often it reached the goal, and how long it took.
- The supervisor takes the best expected time. The order of the file breaks the ties. `exclusive: true` still wins.

Done when: a recipe that fails three times out of four is no longer the first choice, and the trace says why.

### 9. A recipe as a step of a plan (L)

A recipe is a whole way to a goal. The planner cannot use it as one action among others ("make coffee" inside "breakfast"). This is a hierarchical task network (HTN).

- `binds:` a tree to an action of the domain, with its arguments: the keys `${...}` make it possible now.
- A GRAFCET with arguments.
- `robotik-run --check` reads the GRAFCET of the recipes.

Done when: the plan of `cafe` has one step that is a tree, and its failure gives a new plan.

### 10. Priorities and interruptions (M)

The order is fixed: duties, requests, what is kept, rest. A goal in progress is finished first.

- An urgent request ("the baby cries") interrupts a goal that can wait. The robot first puts down what it holds.
- The battery is a kept goal of high priority.

Done when: a request interrupts the tidying in the middle of a trip, and the tidying starts again after it.

### 11. Several robots, one agenda (L)

Two robots with one role share the goals. The nearest free robot takes the next object (`estimate` per robot).

### 12. A role on a real robot (M)

The reader of `x.mission.yaml` is in `librobotik-simulation`. A real robot fills `RoleSpec` in C++.

- The planner becomes optional: a mission made of recipes only needs the names and the types of the predicates, not the actions.
- `submit`, `cancel` and `goalState` in the C interface, so that PyRobotIK follows several goals. Today `rk_simulation_achieve` replaces the goals in progress by one.

Done when: a program linked with `librobotik-autonomy` only reads the same file, and a Python script sends a goal to it.

### 13. A learned policy as a skill (L)

A vision-language-action model (VLA) or a policy learned in simulation is a skill with a name, a goal and a time limit. The supervisor already treats it as any other method: it may fail, and its goal is checked after it.

The place is ready: a slow answer does not block a step and a late one moves nothing (`tests/Runtime/TestSlowModelSkill.cpp`), a failed skill stops the hardware before it gives it back, a cup that took another object says so (`wrong_object`), and a pool keeps the last observation of an episode.

What remains, in this order. None of it needs a given model, such as π₁ or π₀.₅:

- One learned action in PickAndPlace, `pick` or `place`, bound in the domain in place of its skills. The planner, the scheduler and the assertions do not change.
- A recorder of demonstrations: the pictures, the joints and the commands of a run driven by the plan, with one clock. The robot of today becomes the teacher of the policy. The observation `delivered` of the RL scenario reads the truth: keep it out of the recording.
- The same scenario played by the tree, by the plan and by the policy, and compared: goals reached, wrong objects taken, plans made again, delay of the answers.

### 14. Let the language model propose an answer (S)

The robot asks a person when a fact is missing. Many of these answers are common sense: an apple goes with the fruit. The question is already a closed list: the predicate, the known arguments, and the objects of the right type.

- Before the robot asks, the language model gets this list and chooses one value, or "I do not know".
- The planner checks that the value gives a plan, as it does for the answer of a person.
- The fact is written with its source (`speaker: model`). What a person says replaces it.
- The scenario allows it, predicate by predicate. The robot tells what it supposed.

Done when: `tidy_room` ends without a question, and the trace says which facts are supposed.

## 🧪 Demos to write

Each one proves one step above. They reuse the worlds that exist.

| Demo | World | Proves |
|------|-------|--------|
| `receptionist`: greet, register, guide, tell the host | Reception | reactions beside goals (3) |
| `hidden_toy`: a toy behind a box, a camera on the base | TidyRoom | looking for what is unknown (5) |
| `low_battery`: the robot recharges in the middle of its work | TidyRoom | priorities (10) |
| `adaptive_grasp`: two ways to take an object, one of them wrong for it | PickAndPlace | a method chosen by its results (8) |
| `two_customers`: two orders, one of them urgent | HumanoidWalk | priorities (10) |

## 🧹 Known debts

| Debt | Why it matters |
|------|----------------|
| A key given as the parameter of a subtree is copied when the tree is built | a value chosen during the run does not reach the subtree under another name; use the same name |
| Prolog runs in the step of the mission, which waits for it | 2 million steps at most, about 0.2 s: a real robot needs the same thread and late answer as the planner |
| The planner gets the value of now of a rule in C++ or in Prolog | it cannot plan to make it true: write a `:derived` rule or a recipe |
| A recipe reads its tree file again at each goal | about a millisecond per goal; read it once, make a new instance each time |
| `AboveSkill` moves without a look at the obstacles | an arm that comes from the side may push an object: hover first, or plan the path |
| The planner prepares every action for every object: 0.3 s for 1,000 objects | give it only the objects near the goal, and all of them when it finds no plan |
| The language model reads the names of all the objects of a type | too long with 1,000 objects: choose first the ones that the sentence names, or that the robot saw last |
| A recipe with three variables is checked for every triple of objects | 100 objects of each type give a million checks at the load: check the names and the types at the load, and the objects when the recipe is chosen |
| A goal over several variables tries many groups of objects | an object is left at the first false literal, so the order of the literals matters; the rarest predicate should come first by itself |
| An object described by another one (`near ?c ?b`) tries every pair | 1,000 cups and 1,000 books give up to a million reads; start from the facts that the robot believes, not from the names of the world |
| The words of a domain check the goals of a program only | observers, bindings and `offer` still name their predicates by strings; `Predicate` could give an observer its typed arguments, in place of `p_args[0]`, when a second project asks for it |
| `exclusive: true` is the only choice of a recipe | `fallback: planner`, `recipes_only` or `none` would say more |
| `move_cup` of the cafe does the work of `move_object` | the cafe has its own places for the cups (`surface`) |
| The base of `tidy_room` slides around the objects, without a path | a closed corner stops it (`no_way`) |
| The robot supposes all the answers of a question at once | it may ask although two answers together are needed |
