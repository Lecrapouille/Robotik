# 💬 A robot that talks

[⏫ Tutorials](README.md)

A visitor says "Hello robot!" to an arm. The arm answers, asks the name of the visitor, says what it can do, and goes back to its rest position when the visitor asks. A language model (LLM) reads the sentences and chooses the answer. The C++ code decides what the robot can do. In this tutorial you run this chatbot with a script, read its four files, then talk to it with a real model.

You use the `Chatbot` tutorial plugin, in `doc/tutorials/Chatbot/`. Read [Talking to the robot](../concepts/09-talking-to-the-robot.md) for the why.

## ▶ 1. Run the chatbot with a script

Build the plugin, then run its scenario:

```bash
make robotik_chatbot
cd build/linux-gcc-debug/lib/robotik/plugins/Chatbot
../../../../bin/robotik-run scenarios/chat.scenario.yaml --trace
```

The lines of the story give the conversation:

```text
  story  0.01 s user says 'Hello robot!' to robot
  story  0.01 s robot says 'What is your name?' to user
  story  0.02 s user says 'My name is Ada.' to robot
  story  0.02 s robot says 'Nice to meet you, Ada.' to user
  story  0.03 s user says 'What can you do?' to robot
  story  0.03 s robot says 'I can greet you and go back to my rest position.' to user
  story  0.04 s user says 'Please go back to your rest position.' to robot
  story  0.04 s robot says 'OK.' to user
  0.04 s  Home  SUCCEEDED  (0 s)
[PASS] (said robot say)  ((said robot say) = 1)
[PASS] (skill_succeeded Home)  ((skill_succeeded Home) = 1)
[PASS] (< time 30)  (time = 0.05)
[PASS] default                  seed=1      dialog done at 0.05 s  time=0.05
```

Here no model runs: a script gives its replies at once. The same run gives the same verdict on every computer, without a network. The person is `user`, the person of the test (step 4): each sentence comes as soon as the robot has answered the one before. The `Home` skill takes 0 s because the arm starts at its rest position. The run ends by itself after the last sentence: `dialog done`.

## 🌍 2. The robot has an ear and a voice

Open `worlds/chat.world.yaml`. The robot has a microphone, which hears the sentences said within 4 m, and a speaker, which says its words. A visitor, an actor, stands in front of it. In this scenario the visitor says nothing: the sentences come from the person of the test (step 4), who has no body and whom the microphone always hears.

```yaml
- id: robot
  type: robot
  model: robotik.robots.generic.arm6.robot_6axis
  home: { joint1: 0.0, joint2: 0.3, joint3: 1.3, joint4: 0.0, joint5: 1.54, joint6: 0.0 }
  sensors:
    ear: { type: microphone, range: 4.0 }
  actuators:
    arm: { type: joint_group }
    voice: { type: speaker }
- id: visitor
  type: actor
  pose: { position: [1.5, 0.0, 0.0], rpy: [0.0, 0.0, 3.14159] }
  actor: { height: 1.75 }
```

A dialog without a microphone or a speaker on its robot is a load error.

## 🛠 3. The dialog tools are C++ functions

Open `src/Plugin.cpp`. In `setup`, the scenario logic gives the model a **dialog tool**:

```cpp
robotik::MissionDialog& dialog = p_mission.dialog();
robotik::DialogTools& tools = dialog.tools();

// A name is needed: the robot asks for it when nobody said it.
tools.bind(
    "greet",
    "Greet the person by name.",
    [](std::string p_name)
    { return robotik::Launch::say("Nice to meet you, " + p_name + "."); },
    robotik::Param{ .name = "name",
                    .description = "First name of the person",
                    .question = "What is your name?" });
```

The model receives the name, the description and the arguments of each dialog tool. The `std::string p_name` parameter makes one required argument, `name`. When the model calls `greet` without a name, the robot asks the `question` of the `Param`, and calls the function only when it has the name. The function returns a `Launch`: words to say (`Launch::say`) or a skill to run (`Launch::skill`). It can also give a goal to the planner (`Launch::achieve`).

The model gets two more dialog tools without a `bind`: `home` and `stop`. They are the generic skills `Home` and `Stop` of the robot, which have a description (`SkillSpec::description`). A skill with a description is offered to the model; a skill without one stays inside the robot. A predicate of the PDDL domain becomes a goal that a person can ask for when the scenario logic offers it (`p_mission.planning().offer("in")`), as in the `pick_and_place_chat` scenario of PickAndPlace. The scenario file does not choose: the C++ code decides what the robot can do.

Print what the model receives:

```bash
../../../../bin/robotik-run scenarios/chat.scenario.yaml --tools
```

```text
greet: Greet the person by name.
  name (text): First name of the person
    asks: What is your name?
home: Go back to the rest pose.
stop: Stop at once.

What the model knows now:
Hour: 00:00 (0.0 s since the start).
```

## 🎬 4. The scenario, the person and the script

Open `scenarios/chat.scenario.yaml`. The `dialog` block gives the first words of the prompt (`system`), what the person says (`user`) and the script. It names no model: without one, the dialog plays the script, and the person who runs the scenario chooses a real model (step 6).

```yaml
dialog:
  system: You are a friendly robot arm in a workshop. Answer in one short sentence.
  user:
    - "Hello robot!"
    - "My name is Ada."
    - "What can you do?"
    - "Please go back to your rest position."
  script: scenarios/chat.dialog_script.yaml

hearing: { fidelity: text }       # the words only: the model finds the meaning
```

Each sentence of `user` waits for the robot: until it asks a question, or until it has nothing left to do. A real model does not always answer the same way, and the sentences still come in the right turns. The run ends after the last sentence, so the scenario has no `timeout` and no `stop_when`: the assertions judge the result. A safety limit of 120 s stops a robot that never finishes. To play several people, or a sentence at a precise time, write a story ([Story file](../reference/07-story-file.md)).

Open `scenarios/chat.dialog_script.yaml`. For each sentence heard, the script gives the reply of the model: a dialog tool to call with its values, or words to say.

```yaml
exchanges:
  - heard: "Hello robot!"
    call: greet                  # no name yet: the robot asks for it
  - heard: "My name is Ada."
    call: greet
    args: { name: Ada }
  - heard: "What can you do?"
    say: "I can greet you and go back to my rest position."
  - heard: "Please go back to your rest position."
    call: home
```

The first line calls `greet` without a name: this is why the robot asked "What is your name?" in step 1.

## 🔍 5. See it in the simulator

```bash
./build/linux-gcc-debug/bin/robotik-sim build/linux-gcc-debug/lib/robotik/plugins/Chatbot/scenarios/chat.scenario.yaml
```

The **Conversation** tab shows each sentence as a bubble. At the bottom, choose `visitor`, type a sentence and click **Say**: the microphone hears it as if the visitor said it. With the script, a sentence that is not in the script gets "not understood". The tab **What the robot believes** shows the text the model reads, and **Tools** the dialog tools. The **Dialog** menu chooses the language model of every dialog: the script, or one of the models of step 6.

## 🤖 6. Talk to a model on your computer

[Ollama](https://ollama.com) runs a language model on your computer, without a key. Install it, then get a small model:

```bash
ollama pull qwen3:4b-instruct
```

RobotIK finds this model by its name, `local`: the file `data/llms/local.llm.yaml` gives the address of Ollama and the name `qwen3:4b-instruct`. Run the scenario with this model:

```bash
../../../../bin/robotik-run scenarios/chat.scenario.yaml --llm local --trace
```

In the simulator, open the **Model** list at the top of the **Conversation** tab and choose `local`: the scenario loads again with this model. The choice stays for the next scenarios.

If your model has another name in Ollama, copy `data/llms/local.llm.yaml` to `~/.config/robotik/llms/local.llm.yaml` and change `model:`. A file of `~/.config/robotik/llms/` wins over the file of the same name in `data/llms/`.

A run on a laptop with Qwen 3 4B gave (the lines of the story, of the skill `Reply` and the verdict):

```text
  story  0.01 s user says 'Hello robot!' to robot
  story  0.49 s robot says 'Hello! How can I assist you today?' to user
  story  0.50 s user says 'My name is Ada.' to robot
  story  1.04 s robot says 'Nice to meet you, Ada.' to user
  story  1.05 s user says 'What can you do?' to robot
  story  2.07 s robot says 'I can greet you, go back to my rest position, or stop. I can also help you with tasks using my tools. What would you like to do?' to user
  story  2.08 s user says 'Please go back to your rest position.' to robot
  story  2.49 s robot says 'OK.' to user
  0.01 s  Reply  SUCCEEDED  (0.48 s)
  0.5 s  Reply  SUCCEEDED  (0.54 s)
  1.05 s  Reply  SUCCEEDED  (1.02 s)
  2.08 s  Reply  SUCCEEDED  (0.41 s)
  2.49 s  Home  SUCCEEDED  (0 s)
[PASS] (said robot say)  ((said robot say) = 1)
[PASS] (skill_succeeded Home)  ((skill_succeeded Home) = 1)
[PASS] (< time 30)  (time = 2.5)
[PASS] default                  seed=1      dialog done at 2.5 s  time=2.5
```

The time does not stop while the model thinks, as on a real robot: the skill `Reply` ran during each reply. Each sentence of the person waited for the answer of the robot, so the conversation kept its order. The model called `greet` with the name it heard, and called `home` at the end. `qwen3:4b-instruct` answers at once, without a thinking step. The model `qwen3:4b` thinks before each answer: it chooses a tool better, but a reply then takes 10 to 40 seconds, and the same run fails the assertion `(< time 30)` ([The time of the model](../concepts/09-talking-to-the-robot.md#-the-time-of-the-model)).

Your run can give other words. To keep a good conversation as a test, copy `local.llm.yaml` to `~/.config/robotik/llms/` and remove the `#` before `record:`: the run writes each exchange as a script that the scripted model plays again.

## ☁ 7. Talk to Claude

The key of the API is never in a file. `data/llms/claude.llm.yaml` gives the name of the environment variable that holds it:

```yaml
llm:
  provider: anthropic
  url: https://api.anthropic.com/v1
  model: claude-opus-5-5
  api_key_env: ANTHROPIC_API_KEY
```

Put your key in this variable, then run:

```bash
export ANTHROPIC_API_KEY=...
../../../../bin/robotik-run scenarios/chat.scenario.yaml --llm claude --trace
```

Start the simulator from the same terminal: the **Model** list greys a model whose key is not in the environment.

The provider `openai` speaks to OpenAI, to Ollama and to llama.cpp, which use the same format ([The model file](../reference/04-scenario-file.md#-the-model-file)).

## 🧪 8. Add a dialog tool

Give the robot a way to say goodbye. In `src/Plugin.cpp`, after `greet`, add:

```cpp
tools.bind("goodbye",
           "Say goodbye when the person leaves.",
           [] { return robotik::Launch::say("Goodbye, see you soon."); });
```

Every dialog tool that the C++ binds is offered to the model: the scenario has nothing to list. Add "Goodbye!" at the end of `user`, and a line to the script that calls `goodbye` for this sentence. Build with `make robotik_chatbot`, then run the scenario with the script and with your model.

## 🚧 Limits

- The robot hears words, not a voice: `user` or the story gives the transcript. Speech to text and text to speech are future work.
- A real model gives other words at each run. Write the stories so that any reasonable answer lets them go on, and test with the script.
- The model reads the beliefs, not the camera images.

## 🔗 Next

The next tutorial, [A real camera](12-a-real-camera.md), gives the robot real eyes. The [Talking to the robot](../concepts/09-talking-to-the-robot.md) concept explains how the robot fills a form from what a person says, and how the planner takes a goal from a sentence. The `pick_and_place_chat` scenario of PickAndPlace asks for a goal in French, and `check_in_llm` of Reception registers a visitor who does not know the time of the meeting.

Every key of `dialog:`, of a model file (`x.llm.yaml`) and of a script (`x.dialog_script.yaml`): [Dialog](../reference/04-scenario-file.md#-dialog).
