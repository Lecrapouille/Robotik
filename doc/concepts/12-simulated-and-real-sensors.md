# 📷 Simulated and real sensors

[⏫ Concepts](README.md)

A test bench in a car factory can feed a lane-keeping computer in two ways. It can film a road and send the video, or it can send the position of the lane marks directly. The computer under test is the same; what changes is the point where the bench injects its data. RobotIK does the same with the cameras and the microphones of a robot. The scenario says at which point the simulator gives the information, and the rest follows from that choice: whether the GPU draws pictures, which hosts can run the scenario, and what changes on a real robot.

## 🎯 The problem: a window must not change a run

A camera of a simulated world has no picture until something draws it. Only a program with OpenGL can draw: the simulator `robotik-sim` has a window, but `robotik-run` (CI, servers, reinforcement learning) has no OpenGL at all. Before this rule, the window decided: with a window the cameras had pictures and the detectors filled the beliefs, without one the cameras were blind and a fallback level (`perception.blind`) gave the true poses instead. The same scenario and the same seed then gave two different runs, depending on the host. A regression found in the simulator could not be reproduced in CI, and a policy trained headless saw another world than the one shown in the window.

The rule now: **the perception level of the scenario decides, never the host.** A window, a picture taken offscreen or no view at all give the same run.

## 🎚 The levels say where the simulator injects the information

A robot perceives through a chain: a sensor gives raw data (pixels, sound), a detector turns them into facts (the cube is at this position, the person said this sentence), and the facts go into the [beliefs](../reference/glossary.md). The level of the scenario says where the simulator enters this chain.

| Section | Level | The simulator gives | The robot runs |
|---------|-------|---------------------|----------------|
| `perception` | `sensed` (default) | the pictures of the cameras, drawn by the GPU | its detectors on the pictures |
| `perception` | `noisy_truth` | the true poses, with noise, misses and a range | no detector |
| `perception` | `truth` | the true poses | no detector |
| `hearing` | `text` (default) | the words of each sentence (a perfect transcript) | its understanding of the words |
| `hearing` | `meaning` | the words and what they tell and ask | no understanding |

`truth`, `noisy_truth` and `meaning` are mocks: they skip a part of the chain to test the rest. The run report always says which level each object used ([Truth, description and belief](02-worlds-scenarios-experiments.md#-truth-description-and-belief)). The hearing has no `sensed` level yet: the simulator does not make sound, so a microphone starts at the words.

## 📐 The rules

1. The simulator draws the pictures of a camera only when a perception level is `sensed`: the default level, or one entry of `overrides`. A `truth` scenario draws no camera, even in the window of the simulator.
2. A camera that has a source of its own is never drawn, whatever the level. A scenario logic gives this source in its `setup`: a real USB camera, or a picture computed on the CPU (the floor camera of the line follower).
3. A `sensed` scenario whose cameras need pictures does not run without a view that draws them. The scenario opens, but the first step refuses to run, and the error gives the fix. Each later step checks again: a view that goes during the run stops it with the same error. It is never a silent fallback.
4. `perception.blind` is removed. A scenario that still has it gets a load error that says what to write instead.

After the `setup` of the scenario logic, the cell lists the cameras that still have no source in its feed (`SimulatedCell::feedCameras`, called by `SimulatedMission`). This order is what lets rule 2 work: a camera already has its source when the simulator looks at it. A view that attaches to the feed (`RenderedScene::attach`) gives each listed camera its pictures. A host attaches its view after the open and before the first step, then asks `SimulatedMission::checkPictures` whether a camera still has no source. robotik-run attaches no view, so a `sensed` scenario with cameras fails there with the message of rule 3.

```mermaid
flowchart TD
    A[A camera of the world] --> B{Did the scenario logic give it a source?}
    B -- yes --> C[Real or computed camera: the simulator never draws it]
    B -- no --> D{Is one perception level sensed?}
    D -- no --> E[No picture: the beliefs come from the truth]
    D -- yes --> F{Can the host draw?}
    F -- yes --> G[The view attached to the feed draws its pictures]
    F -- no --> H[The first step fails: attach a view, use robotik-sim, or write truth]
```

## 🖥 Which host runs which scenario

| Host | Draws pictures | A `truth` scenario | A `sensed` scenario with simulated cameras |
|------|----------------|--------------------|--------------------------------------------|
| `robotik-run` | no (no OpenGL) | runs | load error |
| `robotik-sim` | yes, in its window | runs, no picture | runs |
| `robotik-sim --headless` | yes, offscreen (EGL) | runs | runs, without a window |
| PyRobotIK, no view | no | runs | load error |
| PyRobotIK, `rkv_maker` or `rkv_eyes` | yes | runs, no picture | runs |

`robotik-sim --headless` opens an OpenGL context without a screen at its first run. On a machine where this context cannot open, it prints why and runs like `robotik-run`. With a view, the runs of an experiment are played one after the other on the thread of the context, whatever `--jobs`.

The message of rule 3, as `robotik-run` prints it for `demos/PickAndPlace/scenarios/pick_and_place_vision.scenario.yaml`:

```text
camera 'robot.wrist_camera' needs rendered pictures (perception: sensed) and this host draws none: run it with robotik-sim (--headless draws offscreen), or write perception.fidelity: truth
```

## 🧪 The cases, in YAML

Test the behavior tree or the plan, not the camera. The run is the same in every host, and CI runs it with `robotik-run`:

```yaml
perception: { fidelity: truth }      # the simulator gives the poses: no camera picture
```

Test the detectors on the pictures of the camera. `sensed` is the default, so the line may be left out. Run it with `robotik-sim` or `robotik-sim --headless`:

```yaml
perception: { fidelity: sensed }
```

Test the camera on one object only. One `sensed` object is enough to draw the cameras:

```yaml
perception:
  fidelity: truth
  overrides: { red_cube: sensed }
```

Test the robustness of a plan against a bad detector, without pictures:

```yaml
perception:
  fidelity: noisy_truth
  noise: { sigma: 0.005, dropout: 0.1, range: 2.0 }
```

Train a policy on the joints, without the GPU (`demos/PickAndPlace/scenarios/pick_and_place.rl.yaml`), or on the pictures of the camera (`pick_and_place_vision.rl.yaml`, whose pool needs a scene for each copy: `rkv_eyes`):

```yaml
perception: { fidelity: truth }      # pick_and_place.rl.yaml
perception: { fidelity: sensed }     # pick_and_place_vision.rl.yaml
```

The PickAndPlace demo has both forms of the same task: `pick_and_place.scenario.yaml` (`truth`, for CI) and `pick_and_place_vision.scenario.yaml` (`sensed`, the camera finds the cube). In Reception, [run the camera scenario](../../demos/Reception/README.md#-see-what-the-robot-detects) to see YOLOX detect visitors. The full visit (`welcome`) uses `truth` by default.

## 🔌 A real camera in a simulated world

The [Webcam tutorial](../tutorials/Webcam/) puts a real USB camera in a simulated world. Its world file describes the camera like any other: position, field of view, resolution. Nothing in the YAML says that it is real. The difference is in C++: in `setup`, the scenario logic creates a `UsbCamera` (OpenCV) and gives it to the camera with `Camera::setSource` (doc/tutorials/Webcam/src/WatchLogic.cpp). By rule 2, the simulator never draws this camera, so its scenarios need no `perception` line and run in `robotik-run` without a GPU. The logic gives the source even when the device does not open: the camera then has no picture, and the simulator still does not draw it in its place.

The scenario `look` is "hardware in the loop": a simulated arm, in a simulated world, turns towards the face that a real camera sees.

## 🤖 On a real robot

On a real robot there is no simulated world, so there is no truth to give and nothing to draw. The perception levels belong to the simulation: only `SimulatedMission` (the Package layer) reads them. A real robot runs a `Mission` on a `RoboticCell` (librobotik-autonomy and librobotik-runtime), and each of its cameras gets its pictures from its driver, a `FrameSource` like the `UsbCamera` of the tutorial.

| | Simulation, `sensed` | Simulation, `truth` | Real robot |
|--|----------------------|---------------------|------------|
| What runs | `SimulatedMission` and `SimulatedCell` | the same | `Mission` on a `RoboticCell` |
| Where the pictures come from | the GPU draws them | nowhere: the beliefs get the true poses | the driver of the camera |
| What decides | the scenario | the scenario | the description of the real robot |
| A camera without a source | drawn | not drawn | an error: nothing can draw it |

The detectors, the skills and the behavior tree are the same in the three columns: they read `Camera::frame()` and do not know where the picture comes from. This is how a mission is written once and run in the simulator and on the robot.

Today a driver is given in C++, as the Webcam tutorial does. A key `driver:` on a sensor of the description of a real robot, read by a hardware host, is future work: with it, the same rule would apply to a real microphone.

## 🚧 Limits

- Only cameras are drawn. The simulator does not make sound: a microphone gets the words of the story (`hearing: text` or `meaning`), never audio for a speech-to-text model.
- The GPU draws a picture after the step that asked for it. In a pool of environments the pictures are drawn after the steps of the workers: the picture then shows the world at the end of the action before, and its time and pose say so (`CameraFrame::stamp`, `CameraFrame::pose`).
- A camera that the logic does not read is still drawn in a `sensed` scenario. Write `truth` when no detector uses the cameras (the FactoryLine and FlyBrain scenarios do).
- The world does not depend on the view, but the robot cameras get their pictures from the view when the simulation opens: a viewer cannot yet be attached to a simulation that already runs ([Show a simulation in a window](../guides/show-a-simulation-in-a-window.md)).

Next: [Truth and belief](../architecture/10-truth-and-belief.md), for how the beliefs are kept apart from the truth inside the core.
