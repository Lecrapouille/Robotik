# 🛎 Reception

[⏫ Case studies](README.md)

A humanoid stands behind the desk of a hall. A woman comes in with a child, then a man joins the queue. The robot must turn its head to the person it attends to, greet each one, check the appointment of the woman in its agenda, record her arrival, send her to the right room, and tell the man where the toilets are. Nobody in this hall is a robot program: the people are actors, and a story written in the scenario says where they walk and what they say. This demo asks how to test a robot that works among people, when the people do not do the same thing twice.

## ▶ Watch it

```bash
make robotik_reception
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/Reception/scenarios/welcome.scenario.yaml --trace
```

The trace mixes the story (what the people do) and the skills (what the robot does):

```text
  story  3.51 s robot says 'Hello, welcome!' to woman
  story  4.53 s robot says 'Hello, welcome!' to child
  story  6.18 s robot says 'Hello, welcome!' to man
  story  6.29 s woman says 'Hello, I am Alice Dupont. I have a meeting with Ms Martin at 10:00.' to robot
  story  11.90 s robot says 'Thank you, Alice Dupont. Your arrival for Ms Martin at 10:00 is registered. Please go to meeting room A.' to woman
  story  21.44 s man says 'Where are the toilets, please?' to robot
  story  23.44 s robot says 'The toilets are behind you, on the left.' to man
...
[PASS] the robot greets before she asks  (3/3 reached)
[PASS] (said robot toilets)  ((said robot toilets) = 1)
[PASS] (< reception.gaze_error 0.15)  (reception.gaze_error = 0.0871629)
[PASS] (= reception.registered 1)  (reception.registered = 1)
[PASS] queue order  (3/3 reached)
[PASS] default                  seed=1      vision=truth stop condition at 31.16 s (perception truth, microphones: perfect transcript and meaning)  time=31.16
welcome: 1/1 runs passed
```

In the simulator, the people walk and the head of the robot follows them. The last line gives the two mocks of this run: the robot reads the positions of the actors directly, and the microphones give the meaning of each sentence. To see the boxes around the visitors, [run the camera scenario](../../demos/Reception/README.md#-see-what-the-robot-detects).

## 🔍 How it works

**The robot.** The tree runs two things at once under a `Parallel`: the eyes (the skill `LookAt`) and the voice, a list of reactive behaviors (greet, register, show the way). Each behavior is a branch of a `ReactiveSelector` that starts with a condition on the beliefs, `(approaching ${person})` or `(heard ${person} question)`: the first branch whose condition holds runs, as the schedules of the game Half-Life did ([Reactive behaviors](../concepts/07-skills-and-behavior-trees.md#-reactive-behaviors)). There is no global state such as "greeting" or "walking".

**The eyes.** The camera of the head feeds a chain of three neural networks: YOLOX finds the people, a tracker follows them, YuNet and SFace tell who they are ([How the robot perceives people](../concepts/10-perceiving-people.md)). The metric `reception.gaze_error` is the angle between where the head looks and the person it attends to.

**The people.** The woman, the man and the child are actors of the world, and their story is data in the scenario ([The story of a scenario](../reference/07-story-file.md)). A sentence carries its words and its meaning (`tells:`), so the robot can be tested on the meaning before it understands the words.

**The agenda.** `CheckIn` reads the name, the host and the time from the sentences of the visitor, asks for what is missing, and records an arrival only when the three fields match one appointment of `reception.appointments`.

## 🧪 Try this

The woman comes to see Ms Durand, who is not in the agenda:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/Reception/scenarios/check_in.scenario.yaml --input host=Durand --trace
```

```text
  story  6.29 s woman says 'Hello, I am Alice Dupont. I have a meeting with Ms Durand at 10:00.' to robot
  story  11.90 s robot says 'I cannot find this appointment. Please ask the reception staff.' to woman
[PASS] (said robot no_appointment)  ((said robot no_appointment) = 1)
[PASS] (= reception.registered 0)  (reception.registered = 0)
[N/A] (said robot too_late)  (when (and (input hearing meaning) (input host Martin) (input answers true) (> (input arrival) 900)) is false)
```

The same scenario holds every case: early or late, a known or an unknown host, a visitor who answers or not. Each assertion says when it applies (`when:`), and the report marks the others `N/A`. The experiment `reception` plays the family: 18 runs chosen so that every pair of values meets once, out of 120 combinations, in about 20 s ([Many runs from one scenario](../concepts/02-worlds-scenarios-experiments.md#-many-runs-from-one-scenario)).

## 🚧 Limits

- An actor walks in a straight line through walls and desks, and has no physics.
- The robot gets the meaning of the words from the story (`hearing: meaning`); with `text`, it understands nothing yet, unless a language model does it ([A robot that talks](../tutorials/11-a-robot-that-talks.md)).
- The renderer does not show the expressions of the faces yet.
- The escort scenario moves the robot on a mock of a mobile base, on routes written by hand.

## 📁 Files

`demos/Reception/`: `worlds/hall.world.yaml`, `scenarios/welcome.scenario.yaml`, `check_in.scenario.yaml`, `escort.scenario.yaml`, `reception.bt.yaml`, the stories `hall.story.yaml` and `visitor.story.yaml`, `experiments/reception.experiment.yaml`, `data/` (the people and the networks), `src/` (the skills, the perception, the agenda). [demos/Reception/README.md](../../demos/Reception/README.md) gives every detail, and how the people are made.

## 🔗 See also

- [The story of a scenario](../reference/07-story-file.md): every keyword of the story.
- [How the robot perceives people](../concepts/10-perceiving-people.md): from the image to a person in the beliefs.
- [Talking to the robot](../concepts/09-talking-to-the-robot.md): a language model in the place of the mock of understanding.
