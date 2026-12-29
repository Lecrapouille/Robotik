# 💬 Talking to the robot

[⏫ Concepts](README.md)

A person says "put a cube in the bin" to a robot arm. The robot must find what to do (a goal for the planner), with which values (which cube, which bin), and ask for what is missing ("which object?"). A large language model (LLM) reads words well, but it cannot be trusted to move an arm: it can invent an object, forget a value, or answer with a sentence when an action was asked. RobotIK lets the model choose and fill a form, and keeps the decisions to the C++ code, the planner and the skills.

The dialog is the top of the [decision layers](README.md#-decide-what-to-do), and it is optional. It needs the [skills](07-skills-and-behavior-trees.md): a request can start a skill. It uses the [planner](08-pddl-planner.md) when there is one: a request can give it a goal. Without a dialog, the same mission runs from its scenario file.

## 🧭 The idea: the model fills a form

The model receives a short list of **dialog tools**. A dialog tool is a form: its arguments are the fields, and what it starts is what the robot does. The model reads the sentence and calls a dialog tool with the values it found. The robot then asks a question for each required value that is still missing, and starts the action when the form is full.

The C++ code decides which dialog tools exist. The scenario file never lists them, so the two cannot drift apart. There are three sources:

```cpp
// 1. A skill with a description: the dialog tool "home", no argument.
//    (The generic skills Home and Stop of the core have one.)
skills.add<HomeSkill>(robotik::SkillSpec{
    .name = "Home", .description = "Go back to the rest pose." });

// 2. A goal of the PDDL domain: the dialog tool "achieve_in", with the
//    arguments and the comment of the predicate (demos/PickAndPlace/src/PickPlacePlanning.cpp).
p_domain.offer("in");   // (in ?o - graspable ?b - bin) ; resting inside the bin

// 3. A function of the job, with its arguments (doc/tutorials/Chatbot/src/Plugin.cpp).
tools.bind(
    "greet",
    "Greet the person by name.",
    [](std::string p_name)
    { return robotik::Launch::say("Nice to meet you, " + p_name + "."); },
    robotik::Param{ .name = "name",
                    .description = "First name of the person",
                    .question = "What is your name?" });
```

A skill without a description, and a predicate that is not offered, stay inside the robot: `Transit(red_cube)` or `(hand_empty)` are steps of a plan, not requests of a person. The consequence: a scenario cannot hide a dialog tool that the C++ offers.

The types of the parameters make the schema that the model receives, and they check the values that it sends back:

| C++ type | The model sees | The robot checks |
|----------|----------------|------------------|
| `std::string`, `int`, `double`, `bool` | a string, an integer, a number, a boolean | the conversion |
| `robotik::Entity<"graspable">` | the list of the ids of the entities of this kind in the world | that the id is one of them; else the robot asks again |
| `robotik::TimeOfDay` | a time `HH:MM` | the format |
| `std::optional<T>` | the same, not required | when the person does not know, the function gets `std::nullopt` |

A `Param` with a `fallback` is never asked. The scenario can give such a value too, with `dialog.defaults`: `{ in: { bin: box } }` makes "the bin" the box for the goal `achieve_in`, unless the person says another one. The compiler refuses a `bind` with one `Param` too many or too few.

## 🔁 One exchange

```mermaid
sequenceDiagram
    participant P as Person
    participant M as Microphone
    participant C as Conversation
    participant L as Language model
    participant R as Mission
    P->>M: "Take a cube and put it in the bin."
    M->>C: words heard
    C->>L: sentence, dialog tools, what the robot believes
    L-->>C: achieve_in(graspable = unknown), bin = box by default
    C->>R: Speaker: "Which cube?" (asks graspable)
    P->>M: "The red one."
    C->>L: the answer
    L-->>C: achieve_in(graspable = red_cube)
    C->>R: achieve (in red_cube box)
    R->>P: "OK." then the planner runs the plan
```

The `Conversation` follows the steps of a form that a person fills:

1. A keyword ("stop", "halt", `SkillSpec::keywords`) calls its dialog tool at once, without the model. A stop never waits for a network.
2. The model reads the sentence and calls a dialog tool with the values it heard. For a value that nobody said, it writes `unknown`; the robot, not the model, asks the question.
3. Each value is converted and checked. A wrong value ("the purple cube") makes the robot ask again.
4. For each required value still missing, the robot asks the question of its `Param`, or the question that the model wrote. The speaker writes the slot in the sentence (`asks: graspable`), so `(asked robot graspable)` is true in the conditions.
5. A second, short call to the model classifies the answer: is it a value, or "I do not know"? After "I do not know", the robot never asks for this value again. An optional value becomes empty; a required one makes the robot say that it cannot do it (`cannot_fill`).
6. When the form is full, the function runs and returns a `Launch`.

When the model answers with words and calls no dialog tool, the robot says these words: the robot is then a chatbot. A question such as "what do you see?" gets an answer from the text of the beliefs (below).

## 🚀 What a dialog tool starts

| `Launch` | The mission does |
|----------|------------------|
| `Launch::skill("Home")` | asks the skill scheduler to run the skill; with a behavior tree, it writes `(memory tool_Home)` and the tree decides |
| `Launch::achieve(on(cup, table1))` | the same, with the [words of the domain](08-pddl-planner.md#-goals-that-the-compiler-checks): an `Entity<"cup">` is at once the argument of the tool and that of the predicate |
| `Launch::achieve(goal)` | gives a goal to the mission, as `Mission::submit`: the planner finds the steps and runs them. A `Literal`, or a `Goal` with several literals or with [variables](08-pddl-planner.md#-a-goal-that-names-no-object) |
| `Launch::say("...")` | says the words; nothing runs |
| `Launch::refuse("...")` | says why the robot does not do it |

An offered goal (`PlanningDomain::offer`) starts like `Launch::achieve`. It may be a predicate that a rule computes: `(sorted ?t)` says what the person wants, and the rule says what it means. An argument that the person does not know stays open: the goal becomes `(exists (?b - bin) (in red_cube ?b))` and the planner chooses.

The robot says `acknowledge` ("OK.") when a skill or a goal starts. With `narrate: true` it says each step of the plan as it starts, and how the goal ends. A request that comes while a goal runs is refused (`on_busy: refuse`), replaces the goal (`on_busy: replace`), or waits for its turn (`on_busy: queue`, the default with a [role](13-roles.md)). In a scenario with a dialog, the end of a goal does not end the run: the robot waits for the next request.

## 🧠 What the model knows: the beliefs, in words

Each request to the model carries a text made from the beliefs, never from the truth. It gives the known objects (their kind and the `words:` that people use for them in the world file), the facts of the PDDL domain that are true, the goal and the steps of the plan, and the time. The same text is in the simulator (Conversation panel, What the robot believes) and in `robotik-run x.scenario.yaml --tools`. The model cannot know more than the robot: when a camera does not see the cube, the model does not know the cube.

## 🎭 First a script, then a real model

A test must give the same verdict at each run, without a network. The default model is a script: `x.dialog_script.yaml` gives, for each sentence heard, the dialog tool and the values to answer, or the words to say. The scenario runs as with a real model, and the conversation and the checks of the values are the same code.

The person of a test is the list `dialog.user`: each sentence waits for the robot, until it asks a question or until it has nothing left to do, and the run ends after the last one. The scenario needs no timing and no `stop_when`: the assertions judge the result. A [story](../reference/07-story-file.md) stays the tool for several people, a body that walks, or a sentence at a precise time ("stop!" during a motion).

A real model is a file `<name>.llm.yaml`: the provider (`openai` for OpenAI, Ollama and llama.cpp, `anthropic` for Claude), the address, the model name. It is not in the package: the model depends on the computer, not on the job. RobotIK gives `local` (Qwen on this computer), `claude`, `openai` and `mistral` in `data/llms/`, and you put your own in `~/.config/robotik/llms/`. The key of the API is never in a file: the file names the environment variable that holds it (`api_key_env: ANTHROPIC_API_KEY`). The scenario does not need to name a model: the person who runs it chooses one for every dialog, with `--llm local` or the Model list of the Conversation panel, as an experiment changes the physics fidelity of a case. With `record:`, each exchange with a real model is written as a script, which the scripted model then plays again in a test.

## ⏱ The time of the model

A model thinks in wall-clock time, from a tenth of a second to a minute for a small local model. On a real robot, the person waits during that time and the world does not stop. The simulation does the same: the time never stops for the model. While the model thinks, the skill `Reply` of the robot runs, as any skill does: it shows on the Timeline and in the Execution graph, and it fails with the code `model_error` when the model does not answer.

A real model thinks in wall time, so the hosts follow the wall clock at speed x1 while it thinks, whatever the chosen speed. A headless run as fast as possible does not skip the delay of the model: 20 seconds of thinking are 20 simulated seconds. The rest of the run keeps its pace. On a robot, the clock is the wall clock already, so the same code needs nothing special.

A local server loads the model at its first request, which takes tens of seconds. A robot does this when it boots, before its job. The run does the same: with `warm_up: true` in the model file, it sends a request of one token first, and the simulated time starts when the model is ready.

The scripted model answers at once: it is a mock of a model without delay, and the tests stay fast and give the same verdict at each run. A scenario that runs with a real model must give the robot enough time: its `timeout:` and its conditions on `time` count the thinking too.

## 🚧 Limits

- The words only: the microphone gives a perfect transcript of the story (`hearing: text`). Speech to text and text to speech (whisper.cpp, Piper) are future work (ROADMAP-HRI.md).
- A real model is not the same at each run. Its scenarios are written so that any reasonable answer lets the story go on, and the tests use the script.
- The HTTP providers (`openai`, `anthropic`) are in the library `robotik-llm-http` (`extensions/llm-http/`). The hosts link it, and a plugin does not choose the model: the `x.llm.yaml` and the host choose it. The core has no network code. The web page has no HTTP model: its Model list shows these models greyed.
- The model does not see the camera images. It knows what the beliefs say.
- The questions of a dialog tool are written in C++ in one language. With a [role](13-roles.md), the language model puts into words what the robot asks or tells by itself.
- A scenario cannot hide a dialog tool that the C++ offers: a visitor can always ask for `stop`. A list of hidden dialog tools is future work.
- With several robots, a skill offered by its short name (`home`) runs on each robot that has it. A choice of the robot (the one that sees the person) is future work.
- The robot says who it answers from the person tracker: a person that the robot does not track is `unknown`.

## 📁 Source

| File | Holds |
|------|-------|
| `include/RobotIK/Autonomy/Dialog/Tools.hpp` | `DialogTools`, `Param`, `Entity<"kind">`, `Launch` |
| `include/RobotIK/Autonomy/Dialog/Conversation.hpp` | the steps of the form: extract, ask, classify |
| `include/RobotIK/Autonomy/Dialog/LanguageModel.hpp` | `LanguageModel`, `ScriptedLanguageModel` |
| `include/RobotIK/Mission/MissionDialog.hpp` | the microphone, the speaker, and what a `Launch` starts |
| `extensions/llm-http/HttpLanguageModels.hpp` | `addHttpLanguageModels`: the OpenAI and Anthropic formats over HTTP (library `robotik-llm-http`) |
| `demos/PickAndPlace/scenarios/pick_and_place_chat.scenario.yaml` | a goal for the planner, asked in French |
| `demos/Reception/scenarios/check_in_llm.scenario.yaml` | a visitor checks in; "I do not know the time" |
| `demos/Reception/scenarios/two_visitors.scenario.yaml` | a second visitor speaks before the first one answered; each one gets their own answer |
| `doc/tutorials/Chatbot/`, `doc/tutorials/Sorter/` | the tutorial plugins |

## 🔗 See also

- [A robot that talks](../tutorials/11-a-robot-that-talks.md): the tutorial.
- [A robot that reasons](../tutorials/13-a-robot-that-reasons.md): words, rules and a planner together.
- [Dialog](../reference/04-scenario-file.md#-dialog): the keys of `dialog:`, of `x.llm.yaml` and of `x.dialog_script.yaml`.
- [Perceiving people](10-perceiving-people.md#-hear-a-perfect-transcript-first): the microphone and the story.
