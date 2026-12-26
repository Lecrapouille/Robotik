# 🗺 Roadmap: missions, from a goal to a robot that lives in a home

[⏫ Documentation](README.md)

This page says what is done, what comes next and in which order, for the part of RobotIK that decides: roles, plans, recipes and dialog. Each work that ends updates it: move what is done, add what was found. The page [A role instead of a script](concepts/13-roles.md) explains the ideas.

Size: S is one session, M is two or three, L is more.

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
| A room to keep tidy | `demos/TidyRoom` |

## 🔜 Next, in this order

### 1. Try it with a real model and in the simulator (S)

Nothing of this pull request was tried with a real language model. The simulator was looked at in pictures only (`--screenshot-ui`), not used with the mouse. The scripted model of the tests always gives the right tool.

Done when: `cafe` and `tidy_room` run with a local model, ten sentences each, and the wrong answers are written in a table. This table is also the test set of step 5.

### 2. See the agenda in the simulator (S)

`--trace` tells which goal was tried, by which method and why it failed. The simulator does not show it.

Done when: a panel lists the goals that wait, the goal in progress and the last tries (`Mission::getAttempts`).

### 3. Look for what the robot does not know (M)

`keep:` restores what the beliefs say is false. It does nothing for what is unknown: a toy that nobody saw stays where it is. In `tidy_room`, the simulator gives the position of every toy.

- A kept goal that is unknown gives a goal to look: which place was not seen for the longest time?
- `tidy_room` runs with `perception: sensed`, a camera on the base and `perception.tracking`.

Done when: the robot finds a toy behind a box without help from the truth.

### 4. Knowledge that grows old (M)

What a person says is true until somebody says something else. "The keys are on the table" is not true a week later.

- A lifetime per predicate, written in C++ beside `PlanningDomain::ask`.
- A confidence: what a sensor sees wins over what was said, what was said wins over the scenario.
- The robot asks again, or goes and looks, when its knowledge is too old for a goal.

Done when: a told fact that is wrong is dropped after the robot looked, without a line in the plugin.

### 5. A classifier beside the language model (M, to prepare now, to write later)

Today a language model reads each sentence and fills a form (`Conversation`). It takes from a tenth of a second to a minute, and it gives no measure of its doubt. Many sentences need less: "is it a request, an answer or small talk?", "which of these six toys?", "yes or no?". These are choices in a closed list.

A new kind of model does only that. [Jev](https://developers.redhat.com/articles/2026/10/20/jev-bounded-semantic-judgments-messy-text) (TypeSafe) takes a state and typed questions (a choice in a list, yes or no, a score) and gives a probability for each option, without writing text.

| | Language model | Classifier |
|---|---|---|
| Good at | a sentence with several requests, an unknown object, the words of the answer | one choice in a known list, fast, with a probability |
| Bad at | speed, doubt | anything outside its list |

How it fits:

1. The classifier reads the sentence first. The list is what the robot offers now: `DialogTools::getSpecs`, then the objects of the type of each argument. The list is closed, so an answer is always a valid tool with valid objects.
2. Sure: the tool is called at once. Between two options: the robot asks which one, with these two only. Not sure at all: the language model takes the sentence, as today.
3. The language model keeps the words: the questions, the answers, the tone of the role.

To prepare without a choice of product:

- An interface `SentenceClassifier` in `Autonomy/Dialog`, beside `LanguageModel`: a text, a closed list of options, a probability per option. The transport stays in the hosts (`src/llm`), as for the language models.
- A scripted classifier for the tests, and one that asks the present language model, so that nothing changes without a new service.
- The thresholds in `x.llm.yaml`, set from the sentences of step 1.

Before the choice of a model: Jev is a closed service on the network, without weights to download. The words of a family would leave the home, and a robot without network would not understand. A small open model that runs on the robot must be measured on the same sentences. "Stop" never goes through a model, whichever it is.

Done when: on the sentences of step 1, the pair is faster than the language model alone and makes no more mistakes.

### 6. Choose a method by its results (M)

The recipes are tried in the order of the file. The mission already keeps every try with its time and its end (`Attempt`).

- For each method: how often it reached the goal, and how long it took.
- The supervisor takes the best expected time. The order of the file breaks the ties. `exclusive: true` still wins.

Done when: a recipe that fails three times out of four is no longer the first choice, and the trace says why.

### 7. A recipe as a step of a plan (L)

A recipe is a whole way to a goal. The planner cannot use it as one action among others ("make coffee" inside "breakfast"). This is a hierarchical task network (HTN).

- `binds:` a tree to an action of the domain, with its arguments: the keys `${...}` make it possible now.
- A GRAFCET with arguments.
- `robotik-run --check` reads the GRAFCET of the recipes.

Done when: the plan of `cafe` has one step that is a tree, and its failure gives a new plan.

### 8. Priorities and interruptions (M)

The order is fixed: duties, requests, what is kept, rest. A goal in progress is finished first.

- An urgent request ("the baby cries") interrupts a goal that can wait. The robot first puts down what it holds.
- The battery is a kept goal of high priority.

Done when: a request interrupts the tidying in the middle of a trip, and the tidying starts again after it.

### 9. Several robots, one agenda (L)

Two robots with one role share the goals. The nearest free robot takes the next object (`estimate` per robot).

### 10. A role on a real robot (M)

The reader of `x.mission.yaml` is in `librobotik-simulation`. A real robot fills `RoleSpec` in C++.

Done when: a program linked with `librobotik-core` only reads the same file.

### 11. A learned policy as a skill (L)

A vision-language-action model (VLA) or a policy learned in simulation is a skill with a name, a goal and a time limit. The supervisor already treats it as any other method: it may fail, and its goal is checked after it.

## 🧹 Known debts

| Debt | Why it matters |
|------|----------------|
| A key given as the parameter of a subtree is copied when the tree is built | a value chosen during the run does not reach the subtree under another name; use the same name |
| The base of `tidy_room` slides around the objects, without a path | a closed corner stops it (`no_way`) |
| The robot supposes all the answers of a question at once | it may ask although two answers together are needed |
| Windows and macOS jobs of the CI do not pass | the port is in progress on `master` |
