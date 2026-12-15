# 💬 Talking to the robot

[⏫ Concepts](README.md)

A person says "put a cube in the bin" to a robot arm. The robot must find what to do (a goal for the planner), with which values (which cube, which bin), and ask for what is missing ("which object?"). A large language model (LLM) reads words well, but it cannot be trusted to move an arm: it can invent an object, forget a value, or answer with a sentence when an action was asked. RobotIK lets the model choose and fill a form, and keeps the decisions to the C++ code, the planner and the skills.

## 🧭 The idea: the model fills a form

The scenario logic gives the model a short list of **dialog tools**. A dialog tool is a C++ function: its parameters are the fields of the form, its return value says what the robot does. The model reads the sentence and calls a dialog tool with the values it found. The robot then asks a question for each required value that is still missing, and calls the function when the form is full.

```cpp
// demos/PickAndPlace/src/PickPlaceLogic.cpp
p_tools.bind(
    "put",
    "Put an object into a bin.",
    [](robotik::Entity<"graspable"> p_object, robotik::Entity<"bin"> p_bin)
    {
        return robotik::Launch::achieve({ robotik::Literal{
            robotik::Atom{ "in", { p_object.id, p_bin.id } } } });
    },
    Param{ .name = "object",
           .description = "The object to move",
           .question = "Quel objet ?" },
    Param{ .name = "bin",
           .description = "Where to put it",
           .fallback = "box" });
```

The types of the parameters make the schema that the model receives, and they check the values that it sends back:

| C++ type | The model sees | The robot checks |
|----------|----------------|------------------|
| `std::string`, `int`, `double`, `bool` | a string, an integer, a number, a boolean | the conversion |
| `robotik::Entity<"graspable">` | the list of the ids of the entities of this kind in the world | that the id is one of them; else the robot asks again |
| `robotik::TimeOfDay` | a time `HH:MM` | the format |
| `std::optional<T>` | the same, not required | when the person does not know, the function gets `std::nullopt` |

A `Param` with a `fallback` is never asked: "the bin" is the box unless the person says another one. The compiler refuses a `bind` with one `Param` too many or too few. The model never sees a function it is not offered: the scenario names the dialog tools it offers (`dialog.tools`).

## 🔁 One exchange

```mermaid
sequenceDiagram
    participant P as Person
    participant M as Microphone
    participant C as Conversation
    participant L as Language model
    participant R as Mission
    P->>M: "Prends un cube et mets-le dans le bac."
    M->>C: words heard
    C->>L: sentence, dialog tools, what the robot believes
    L-->>C: put(object = unknown, bin = box)
    C->>R: Speaker: "Quel objet ?" (asks object)
    P->>M: "Le rouge."
    C->>L: the answer
    L-->>C: put(object = red_cube)
    C->>R: put(red_cube, box) = achieve (in red_cube box)
    R->>P: "D'accord." then the planner runs the plan
```

The `Conversation` follows the steps of a form that a person fills:

1. A keyword ("stop", "arrête") calls its dialog tool at once, without the model. A stop never waits for a network.
2. The model reads the sentence and calls a dialog tool with the values it heard. For a value that nobody said, it writes `unknown`; the robot, not the model, asks the question.
3. Each value is converted and checked. A wrong value ("the purple cube") makes the robot ask again.
4. For each required value still missing, the robot asks the question of its `Param`. The speaker writes the slot in the sentence (`asks: object`), so `(asked robot object)` is true in the conditions.
5. A second, short call to the model classifies the answer: is it a value, or "I do not know"? After "I do not know", the robot never asks for this value again. An optional value becomes empty; a required one makes the robot say that it cannot do it (`cannot_fill`).
6. When the form is full, the function runs and returns a `Launch`.

When the model answers with words and calls no dialog tool, the robot says these words: the robot is then a chatbot. A question such as "what do you see?" gets an answer from the text of the beliefs (below).

## 🚀 What a dialog tool starts

| `Launch` | The mission does |
|----------|------------------|
| `Launch::skill("Home")` | asks the skill scheduler to run the skill; with a behavior tree, it writes `(memory tool_Home)` and the tree decides |
| `Launch::achieve({...})` | gives the goal to the planner, which plans and runs the steps |
| `Launch::achievePddl("(exists ...)")` | the same, for a goal that literals cannot write |
| `Launch::say("...")` | says the words; nothing runs |
| `Launch::refuse("...")` | says why the robot does not do it |

The scenario can also offer the predicates of the PDDL domain as goals: `goals: [holding]` makes the dialog tool `achieve_holding`, with the arguments, the types and the comment of the predicate. No C++ is needed for them.

The robot says `acknowledge` ("OK.") when a skill or a goal starts. With `narrate: true` it says each step of the plan as it starts, and how the goal ends. A request that comes while a goal runs is refused (`on_busy: refuse`), or replaces the goal (`on_busy: replace`). In a scenario with a dialog, the end of a goal does not end the run: the robot waits for the next request.

## 🧠 What the model knows: the beliefs, in words

Each request to the model carries a text made from the beliefs, never from the truth. It gives the known objects (their kind and the `words:` that people use for them in the world file), the facts of the PDDL domain that are true, the goal and the steps of the plan, and the time. The same text is in the simulator (Conversation panel, What the robot believes) and in `robotik-run x.scenario.yaml --tools`. The model cannot know more than the robot: when a camera does not see the cube, the model does not know the cube.

## 🎭 First a script, then a real model

A test must give the same verdict at each run, without a network. The default model is a script: `x.dialog_script.yaml` gives, for each sentence heard, the dialog tool and the values to answer, or the words to say. The scenario runs as with a real model, and the conversation and the checks of the values are the same code.

A real model is a file `<name>.llm.yaml`: the provider (`openai` for OpenAI, Ollama and llama.cpp, `anthropic` for Claude), the address, the model name. It is not in the package: the model depends on the computer, not on the job. RobotIK gives `qwen`, `claude` and `openai` in `data/llms/`, and you put your own in `~/.config/robotik/llms/`. The key of the API is never in a file: the file names the environment variable that holds it (`api_key_env: ANTHROPIC_API_KEY`). The scenario does not need to name a model: the person who runs it chooses one for every dialog, with `--llm qwen` or the Model list of the Conversation panel, as an experiment changes the physics fidelity of a case. With `record:`, each exchange with a real model is written as a script, which the scripted model then plays again in a test.

## ⏱ The time of the model

A model thinks in wall-clock time, from a tenth of a second to a minute for a small local model. On a real robot, the person waits during that time and the world does not stop. The simulation does the same: the time never stops for the model. While the model thinks, the skill `Think` of the robot runs, as any skill does: it shows on the Timeline and in the Execution graph, and it fails with the code `model_error` when the model does not answer.

A real model thinks in wall time, so the hosts follow the wall clock at speed x1 while it thinks, whatever the chosen speed. A headless run as fast as possible does not skip the delay of the model: 20 seconds of thinking are 20 simulated seconds. The rest of the run keeps its pace. On a robot, the clock is the wall clock already, so the same code needs nothing special.

A local server loads the model at its first request, which takes tens of seconds. A robot does this when it boots, before its job. The run does the same: with `warm_up: true` in the model file, it sends a request of one token first, and the simulated time starts when the model is ready.

The scripted model answers at once: it is a mock of a model without delay, and the tests stay fast and give the same verdict at each run. A scenario that runs with a real model must give the robot enough time: its `timeout:` and its conditions on `time` count the thinking too.

## 🚧 Limits

- The words only: the microphone gives a perfect transcript of the story (`hearing: text`). Speech to text and text to speech (whisper.cpp, Piper) are future work (ROADMAP-HRI.md).
- A real model is not the same at each run. Its scenarios are written so that any reasonable answer lets the story go on, and the tests use the script.
- The HTTP providers (`openai`, `anthropic`) are in the library `robotik-llm-http` (`src/llm/`). The hosts link it, and a plugin does not choose the model: the `x.llm.yaml` and the host choose it. The core has no network code. The web page has no HTTP model: its Model list shows these models greyed.
- The model does not see the camera images. It knows what the beliefs say.
- The questions are written in C++ in one language. A file of translations is future work.
- The robot says who it answers from the person tracker: a person that the robot does not track is `unknown`.

## 📁 Source

| File | Holds |
|------|-------|
| `include/RobotIK/Autonomy/Dialog/Tools.hpp` | `DialogTools`, `Param`, `Entity<"kind">`, `Launch` |
| `include/RobotIK/Autonomy/Dialog/Conversation.hpp` | the steps of the form: extract, ask, classify |
| `include/RobotIK/Autonomy/Dialog/LanguageModel.hpp` | `LanguageModel`, `ScriptedLanguageModel` |
| `include/RobotIK/Mission/MissionDialog.hpp` | the microphone, the speaker, and what a `Launch` starts |
| `src/llm/HttpLanguageModels.hpp` | `addHttpLanguageModels`: the OpenAI and Anthropic formats over HTTP (library `robotik-llm-http`) |
| `demos/PickAndPlace/scenarios/chat_pick.scenario.yaml` | a goal for the planner, asked in French |
| `demos/Reception/scenarios/check_in_llm.scenario.yaml` | a visitor checks in; "I do not know the time" |
| `doc/tutorials/Chatbot/` | the tutorial plugin |

## 🔗 See also

- [A robot that talks](../tutorials/11-a-robot-that-talks.md): the tutorial.
- [Dialog](../reference/scenario-file.md#-dialog): the keys of `dialog:`, of `x.llm.yaml` and of `x.dialog_script.yaml`.
- [Perceiving people](09-perceiving-people.md#-hear-a-perfect-transcript-first): the microphone and the story.
