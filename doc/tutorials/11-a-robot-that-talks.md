# 💬 A robot that talks

[⏫ Tutorials](README.md)

A visitor says "Hello robot!" to an arm. The arm answers, asks the name of the visitor, says what it can do, and goes back to its rest position when the visitor asks. A language model (LLM) reads the sentences and chooses the answer. The C++ code decides what the robot can do. In this tutorial you run this chatbot with a script, read its four files, then talk to it with a real model.

You use the `Chatbot` tutorial plugin, in `doc/tutorials/Chatbot/`. Read [Talking to the robot](../concepts/11-talking-to-the-robot.md) for the why.

## ▶ 1. Run the chatbot with a script

Build the plugin, then run its scenario:

```bash
make robotik_chatbot
cd build/linux-gcc-debug/lib/robotik/plugins/Chatbot
../../../../bin/robotik-run scenarios/chat.scenario.yaml --trace
```

The lines of the story give the conversation:

```text
  story  0.50 s visitor says 'Hello robot!' to robot
  story  1.51 s robot says 'What is your name?' to unknown
  story  1.52 s visitor says 'My name is Ada.' to robot
  story  3.13 s robot says 'Nice to meet you, Ada.' to unknown
  story  5.11 s visitor says 'What can you do?' to robot
  story  6.71 s robot says 'I can greet you and go back to my rest position.' to unknown
  story  9.71 s visitor says 'Please go back to your rest position.' to robot
  story  12.52 s robot says 'OK.' to unknown
  12.52 s  Home  SUCCEEDED  (0 s)
[PASS] (said robot say)  ((said robot say) = 1)
[PASS] (skill_succeeded Home)  ((skill_succeeded Home) = 1)
[PASS] (< time 30)  (time = 12.53)
[PASS] default                  seed=1      stop condition at 12.53 s  time=12.53
```

Here no model runs: a script gives its replies. The same run gives the same verdict on every computer, without a network. The robot says `to unknown` because it does not track people in this world: it does not know who speaks. The `Home` skill takes 0 s because the arm starts at its rest position.

## 🌍 2. The robot has an ear and a voice

Open `worlds/chat.world.yaml`. The robot has a microphone, which hears the sentences said within 4 m, and a speaker, which says its words. A visitor, an actor of the story, stands in front of it:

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

Open `src/Plugin.cpp`. In `setup`, the scenario logic gives the model two **dialog tools**:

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

// No argument: the generic Home skill moves the arm to its rest pose.
tools.bind("home",
           "Go back to the rest position.",
           [] { return robotik::Launch::skill("Home"); });
```

The model receives the name, the description and the arguments of each dialog tool. The `std::string p_name` parameter makes one required argument, `name`. When the model calls `greet` without a name, the robot asks the `question` of the `Param`, and calls the function only when it has the name. The function returns a `Launch`: words to say (`Launch::say`) or a skill to run (`Launch::skill`). It can also give a goal to the planner (`Launch::achieve`), as in the `chat_pick` scenario of PickAndPlace.

Print what the model receives:

```bash
../../../../bin/robotik-run scenarios/chat.scenario.yaml --tools
```

```text
greet: Greet the person by name.
  name (text): First name of the person
    asks: What is your name?
home: Go back to the rest position.

What the model knows now:
Hour: 00:00 (0.0 s since the start).
```

## 🎬 4. The scenario, the story and the script

Open `scenarios/chat.scenario.yaml`. The `dialog` block names the script and the dialog tools offered to the model. It names no model: without one, the dialog plays the script, and the person who runs the scenario chooses a real model (step 6).

```yaml
dialog:
  script: scenarios/chat.dialog_script.yaml
  tools: [greet, home]
  role: You are a friendly robot arm in a workshop. Answer in one short sentence.

hearing: { fidelity: text }       # the words only: the model finds the meaning
```

The story plays the visitor. Each sentence starts after the answer of the robot, whatever the answer is: `(said robot ask_name)` is true when the robot asked for the name, `(said robot say)` when it answered with words. A real model does not always answer the same way, and the story must still go on.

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
ollama pull qwen3:4b
```

RobotIK finds this model by its name, `qwen`: the file `data/llms/qwen.llm.yaml` gives the address of Ollama and the name `qwen3:4b`. Run the scenario with this model:

```bash
../../../../bin/robotik-run scenarios/chat.scenario.yaml --llm qwen --trace
```

In the simulator, open the **Model** list at the top of the **Conversation** tab and choose `qwen`: the scenario loads again with this model. The choice stays for the next scenarios.

If your model has another name in Ollama, copy `data/llms/qwen.llm.yaml` to `~/.config/robotik/llms/qwen.llm.yaml` and change `model:`. A file of `~/.config/robotik/llms/` wins over the file of the same name in `data/llms/`.

A run on a laptop with Qwen 3 4B gave (the lines of the story and of the skill `Think`):

```text
  story  0.50 s visitor says 'Hello robot!' to robot
  story  43.44 s robot says 'Hello! How can I help you today?' to unknown
  story  43.45 s visitor says 'My name is Ada.' to robot
  story  47.04 s visitor says 'What can you do?' to robot
  story  49.61 s robot says 'Nice to meet you, Ada.' to unknown
  story  51.64 s visitor says 'Please go back to your rest position.' to robot
  1.51 s  Think  SUCCEEDED  (41.93 s)
  45.06 s  Think  SUCCEEDED  (4.55 s)
  49.62 s  Think  RUNNING  (10.38 s)
[FAIL] default                  seed=1      timeout at 60.01 s  time=60.01
         FAIL (skill_succeeded Home)  ((skill_succeeded Home) = 0, expected != 0, at 60.01 s)
         FAIL (< time 30)  (time = 60.01, expected < 30, at 60.01 s)
```

The run took 57 seconds of wall time for 60 simulated seconds: the time does not stop while the model thinks, as on a real robot. The skill `Think` ran during each reply. The first reply took 42 seconds, because Ollama loaded the model into memory first. The model answered "Hello robot!" with words, then called `greet` with the name it heard. The robot did not answer the last request before the `timeout:` of 60 seconds, so the run failed. The verdict is correct: a person does not wait one minute for a robot. Run the scenario again when the model is loaded, or use a faster model ([The time of the model](../concepts/11-talking-to-the-robot.md#-the-time-of-the-model)).

Your run can give other words. To keep a good conversation as a test, copy `qwen.llm.yaml` to `~/.config/robotik/llms/` and remove the `#` before `record:`: the run writes each exchange as a script that the scripted model plays again.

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

The provider `openai` speaks to OpenAI, to Ollama and to llama.cpp, which use the same format ([The model file](../reference/scenario-file.md#-the-model-file)).

## 🧪 8. Add a dialog tool

Give the robot a way to say goodbye. In `src/Plugin.cpp`, after `home`, add:

```cpp
tools.bind("goodbye",
           "Say goodbye when the person leaves.",
           [] { return robotik::Launch::say("Goodbye, see you soon."); });
```

Add `goodbye` to `tools:` in the scenario. A dialog tool that the scenario does not name is not offered to the model. Add an event to the story where the visitor says "Goodbye!", and a line to the script that calls `goodbye` for this sentence. Build with `make robotik_chatbot`, then run the scenario with the script and with your model.

## 🚧 Limits

- The robot hears words, not a voice: the story gives the transcript. Speech to text and text to speech are future work.
- A real model gives other words at each run. Write the stories so that any reasonable answer lets them go on, and test with the script.
- The model reads the beliefs, not the camera images.

## 🔗 Next

The tutorials end here. The [Talking to the robot](../concepts/11-talking-to-the-robot.md) concept explains how the robot fills a form from what a person says, and how the planner takes a goal from a sentence. The `chat_pick` scenario of PickAndPlace asks for a goal in French, and `check_in_llm` of Reception registers a visitor who does not know the time of the meeting.
