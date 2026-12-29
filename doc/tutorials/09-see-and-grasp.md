# 👁 See and grasp

[⏫ Tutorials](README.md)

A real robot never knows exactly where an object is. Its camera sees the object, a detector finds it in the image, and the robot keeps a belief: the position that it thinks is right. The skills move the arm to this belief. If the belief is wrong by 2 cm, the vacuum cup arrives beside the cube, and the grasp fails. In this tutorial you read the pick and place of the PickAndPlace demo, from the camera to the grasp. Then you add noise to the beliefs, and you see when the grasp fails.

You need tutorials [4 to 6](04-your-first-plugin.md): a scenario logic, skills and a behavior tree.

![The truth of the simulation is seen by the camera; perception turns the image into a belief; the skill reads only the belief.](../concepts/images/truth-to-belief.svg)

## ▶ 1. Run the pick and place

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place.scenario.yaml --trace
```

```text
  0 s  Home  SUCCEEDED  (0 s)
  0.01 s  Detect(red_cube)  SUCCEEDED  (0.01 s)
  0.03 s  Approach(red_cube)  SUCCEEDED  (2.37 s)
  2.41 s  Reach(red_cube)  SUCCEEDED  (0.5 s)
  2.92 s  Grasp(red_cube)  SUCCEEDED  (0.01 s)
  2.94 s  Approach(red_cube)  SUCCEEDED  (0.49 s)
  3.44 s  Transit(box)  SUCCEEDED  (1.02 s)
  4.47 s  Approach(box)  SUCCEEDED  (0.49 s)
  4.97 s  Release  SUCCEEDED  (0.01 s)
  4.99 s  Home  SUCCEEDED  (2.37 s)
[PASS] controller.success  (controller.success = 1)
[PASS] (inside red_cube box)  ((inside red_cube box) = 1)
[PASS] (== (holding gripper) 0)  ((holding gripper) = 0)
[PASS] (== (collision_count robot) 0)  ((collision_count robot) = 0)
[PASS] (< time 30)  (time = 7.38)
[PASS] default                  seed=42     controller succeeded at 7.38 s (perception truth)  time=7.38
pick_and_place: 1/1 runs passed
```

Note `(perception truth)` on the last lines. This scenario tests the behavior tree, not the camera: it asks RobotIK to copy the true positions into the beliefs, and the simulator draws no camera picture. Section 5 explains this choice, and section 6 runs the same tree with the camera (`pick_and_place_vision.scenario.yaml`).

## 📷 2. The camera and the gripper in the world file

`demos/PickAndPlace/worlds/pick_place_cell.world.yaml` gives the robot a camera on its wrist, and mounts a suction gripper (a vacuum cup):

```yaml
    - id: robot
      type: robot
      model: robotik.robots.generic.arm6.robot_6axis
      sensors:
        wrist_camera:
          type: camera            # camera | rgbd
          parent: link6
          # Optical frame (z forward, x right, y down) in the parent link frame.
          position: [0.05, 0.0, 0.0]
          rpy: [0.0, 0.0, 0.0]
          fov: 70                 # vertical, degrees
          resolution: [320, 240]
          frequency: 15           # Hz
          noise: 0.01             # gaussian, fraction of the color range
      actuators:
        arm: { type: joint_group }   # no joints listed: every joint

    - id: vacuum
      type: tool
      model: robotik.tools.vacuum
      attach: { parent: robot.flange, frame: tool_mount }
      actuators:
        gripper: { type: vacuum }
```

The camera is fixed on `link6`, the last link of the arm, so it looks where the tool goes. It takes 15 images per second, with a little noise on the colours. The camera and the gripper are also resources: `wrist_camera` and `gripper`. A skill reserves them, and a fault can disable them.

The cube is a `prop` with a colour (`color: [0.9, 0.1, 0.1]`), and its position moves by up to 2 cm at each run (`randomize`), as in [A cube in a box](03-a-cube-in-a-box.md).

## 🔎 3. The detector fills the beliefs

The scenario logic of the demo (`PickPlaceScenario::setup`) adds one detector to the perception of the mission. It gives the detector the colour of each prop:

```cpp
for (robotik::EntityDesc const* prop : props)
{
    if (m_detector == nullptr)
    {
        m_detector = &p_mission.perception().add<ColorDetector>();
    }
    m_detector->add(prop->id, prop->shape->color);
}
```

`ColorDetector` (`demos/PickAndPlace/src/ColorDetector.hpp`) looks for the largest region of each colour in the image. Its result is a detection: a label (`red_cube`) and a place in the image. At each step, the cell turns the detections into beliefs in the `Beliefs`: a position, a size, the time when the object was seen.

The camera has no depth, so `Beliefs` puts the cube where the ray through the centre of the region meets the plane of its top face. When the gripper comes close, it hides a part of the cube, and the centre of the visible region moves. So a detection whose box is smaller than the top face would look, or whose face would leave the image, does not move the belief: the belief keeps the last position where the cube was seen whole.

![Camera, CameraFrame, PerceptionPipeline with its detectors, Detections, Beliefs.](../concepts/images/perception-pipeline.svg)

The detector is code of the plugin. A learned detector would implement the same interface (`robotik::CameraDetector`), and the skills would not change.

## 🦾 4. The skills use the beliefs

For each prop, the scenario logic registers a family of skills. The tree (`scenarios/pick_and_place.bt.yaml`) calls them in this order. It writes `Detect(${object})`, and the key `object` is `red_cube` ([Keys in the names](../reference/05-behavior-tree-file.md#-keys-in-the-names)):

![The skills of one pick and place, in order.](../case-studies/images/pick-and-place-chain.svg)

| Skill | It reserves | What it does |
|-------|-------------|--------------|
| `Detect(red_cube)` | `wrist_camera` (shared) | waits for a new observation of the cube; fails after 2 s |
| `Approach(red_cube)` | `arm` | moves the gripper 10 cm above the belief of the cube |
| `Reach(red_cube)` | `arm` | moves the gripper down on the cube |
| `Grasp(red_cube)` | `gripper` | starts the vacuum; fails if the gripper holds nothing |
| `Transit(box)`, `Approach(box)` | `arm` | carries the cube above the box |
| `Release` | `gripper` | stops the vacuum |

`Detect` does not move the robot: it makes sure that the belief is fresh (seen after the start of the skill) before the arm moves. `Grasp` has a precondition, "gripper is empty": the scheduler does not start it while the cup holds something.

No skill reads the true position of the cube. When a skill is wrong, the cause is the belief, as on a real robot.

## 🎲 5. Add noise to the beliefs

The key `perception` of the scenario chooses where the beliefs come from:

| Level | The beliefs come from | Use it to |
|-------|-----------------------|-----------|
| `sensed` (default) | the detectors, on the camera images | test the whole chain, perception included |
| `noisy_truth` | the true position, with a gaussian noise (`sigma`, in metres) | test how much error the skills accept, without a detector |
| `truth` | the true position, copied | test the motion only |

The scenario of the demo has `perception: { fidelity: truth }`: the run is the same in `robotik-run` and in the simulator. A `sensed` level needs camera pictures, which only a host with OpenGL draws: `robotik-run` refuses such a scenario with a message that says what to do ([Simulated and real sensors](../concepts/12-simulated-and-real-sensors.md)).

Now find how much error the grasp accepts. In `demos/PickAndPlace/scenarios/pick_and_place.scenario.yaml`, replace the `perception` line, and add an assertion that measures the error of the belief:

```yaml
  perception: { fidelity: noisy_truth, noise: { sigma: 0.005 } }
  ...
  assertions:
    # ... the assertions of the file, then:
    - { condition: (< (belief_error red_cube) 0.01), phase: always, unknown: skip }
```

`(belief_error red_cube)` is the distance between the belief and the true cube. `unknown: skip` ignores the steps where the robot has no belief, for example while the gripper carries the cube. Run `make robotik_pick_and_place`, then the scenario. With `sigma: 0.005` (5 mm):

```text
[PASS] controller.success  (controller.success = 1)
[PASS] (inside red_cube box)  ((inside red_cube box) = 1)
...
[FAIL] (< (belief_error red_cube) 0.01)  ((belief_error red_cube) = 0.0126571)
```

The robot puts the cube in the box: an error of 1.3 cm is still good enough for a cup on a 4 cm cube. But the belief was more than 1 cm wrong at least once, and the assertion sees it. Now try `sigma: 0.02` (2 cm):

```text
  2.88 s  Grasp(red_cube)  FAILED (failed)  (0.49 s)
[FAIL] controller.success  (controller.success = 0)
[FAIL] (inside red_cube box)  ((inside red_cube box) = 0)
...
[FAIL] (< (belief_error red_cube) 0.01)  ((belief_error red_cube) = 0.029083)
```

The belief is 2.9 cm wrong. The gripper comes down beside the cube, the vacuum holds nothing after 0.5 s, and `Grasp` fails. The tree has no recovery for this failure, so the run fails. The simulator shows the reason that the skill gives: "suction holds nothing after 0.500000 s".

You found the limit of the skills without a detector: between 1 and 3 cm of error. A detector for this cell must be better than 1 cm. When you are done, restore the file with `git checkout` and run `make robotik_pick_and_place`.

## 👀 6. See the real camera in the simulator

The scenario `pick_and_place_vision.scenario.yaml` is the same tree with `perception: { fidelity: sensed }`: the GPU draws the pictures of the wrist camera, and the detector fills the beliefs. Start the simulator on it, in the **Autonomy** workspace:

```bash
./build/linux-gcc-debug/bin/robotik-sim build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place_vision.scenario.yaml --workspace autonomy
```

Press **Play**. At 2.5 s:

![The Autonomy workspace: the 3D scene, the image of the wrist camera with the detection of red_cube, the beliefs with the truth, the belief and the error of each object, and the list of detections.](images/simulator-autonomy.png)

- **Cameras** shows the image of `wrist_camera`, with a frame around each detection.
- **World model** puts the truth, the belief and the error of each object side by side. The cube is 3.9 mm wrong: the camera saw it 0.03 s ago. The box is 142.6 mm wrong: the camera saw it only once, at 0.57 s, from far. An old belief can be very wrong.
- **Perception** lists the detections of the last image, with their confidence.

The same run without a window: `robotik-sim --headless` draws the pictures offscreen (an OpenGL context without a screen), so a CI machine with a GPU or a software OpenGL can test the detector too. `robotik-run` has no OpenGL and refuses this scenario.

```bash
./build/linux-gcc-debug/bin/robotik-sim --headless build/linux-gcc-debug/lib/robotik/plugins/PickAndPlace/scenarios/pick_and_place_vision.scenario.yaml
```

```text
[PASS] controller.success  (controller.success = 1)
[PASS] (inside red_cube box)  ((inside red_cube box) = 1)
[PASS] (== (holding gripper) 0)  ((holding gripper) = 0)
[PASS] (== (collision_count robot) 0)  ((collision_count robot) = 0)
[PASS] (< time 30)  (time = 7.85)
[PASS] default                  seed=42     controller succeeded at 7.85 s  time=7.85
pick_and_place_vision: 1/1 runs passed
```

The last line has no `(perception truth)`: the beliefs came from the camera.

## 🔗 Next

[Find the bottleneck of a cell](10-find-the-bottleneck.md): measure how many parts per hour a cell gives, find what limits it, and check that its GRAFCET cannot block.

To go further:

- [Inject a fault and recover from it](../guides/recover-from-a-fault.md): disable the camera during the run.
- [Write a skill that moves to an object](../guides/write-a-skill.md): a skill of your own on the beliefs.
- [Perception and beliefs](../reference/api/perception.md): the classes of the detectors and of the beliefs.
- [Truth, description and belief](../concepts/02-worlds-scenarios-experiments.md#-truth-description-and-belief): the levels of `perception` in detail.
