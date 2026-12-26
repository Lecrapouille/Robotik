# 🚶 HumanoidWalk

A LimX HU_D04_01 humanoid (31 joints) walks in a circle, then serves coffee at home with a PDDL plan. The same walking policy trained by LimX controls all the joints in both scenarios. No training is needed: the policy (`policy.onnx`) comes with [humanoid-rl-deploy-cpp](https://github.com/limxdynamics/humanoid-rl-deploy-cpp), the robot with [humanoid-description](https://github.com/limxdynamics/humanoid-description) (both Apache-2.0).

![The LimX carries an espresso past the kitchen island.](../../doc/case-studies/images/humanoid-coffee.png)

## 🔨 Build

```bash
make robotik_humanoid_walk robotik-run robotik-sim  # fetches the repositories and ONNX Runtime, prepares the data once
bin=build/linux-gcc-debug/bin
scenes=build/linux-gcc-debug/lib/robotik/plugins/HumanoidWalk/scenarios
"$bin/robotik-sim" "$scenes/serve_coffee.scenario.yaml"   # Space: play
"$bin/robotik-run" "$scenes/walk_circle.scenario.yaml" --trace
```

| Scenario | What to look for |
|----------|--------------|
| [walk_circle](scenarios/walk_circle.scenario.yaml) | The robot walks for 25 s. Assertions check the radius and the number of turns. In the simulator, the **Humanoid** panel changes the speed and the turn rate. Case study: [Humanoid walk](../../doc/case-studies/humanoid-walk.md). |
| [serve_coffee](scenarios/serve_coffee.scenario.yaml) | Kairos plans the walks and the transfers. The robot takes one cup to each table and returns to the rug. Case study: [Humanoid serves coffee](../../doc/case-studies/humanoid-coffee.md). |
| [serve_coffee_vision](scenarios/serve_coffee_vision.scenario.yaml) | The same service, but the head camera finds the cups: YOLOX sees a cup, the colour of its glaze names it, the depth places it. Needs pictures: `robotik-sim` (or `--headless`), not `robotik-run`. |
| [find_object](scenarios/find_object.scenario.yaml) | The first step alone: walk to the counter and find the two cups with the camera. |
| [find_moved](scenarios/find_moved.scenario.yaml) | A person moves a cup while the robot walks to it. The robot does not see it where it was told, searches the other tables, finds it and serves it. |
| [find_missing](scenarios/find_missing.scenario.yaml) | A person takes a cup away. The robot looks on every table, then gives up: the run must fail. |

## 📁 Data

The plugin has three asset packs in `data/`:

- `data/limx/` is the pack `robotik.limx`. `prepare_assets.py` writes `hu_d04/` and `pack.yaml` there (gitignored): the serial URDF without its floating joint, the meshes, `walk.onnx` and its contract `walk.yaml` (joint order, PD gains, default posture, scales, armature). The robot file `hu_d04_01.robot.yaml` is kept in git: `hu_d04_01`, and `hu_d04_01_head_camera` with the RealSense of the head (Reception uses it too). `data/yolox/` is the pack `robotik.yolox`: YOLOX-Nano, the eyes of that camera, downloaded and checked by its SHA256. The walking policy, `WalkDrive` and the Stand and Walk skills are in [demos/common/LimxWalk.hpp](../common/LimxWalk.hpp), for any plugin that uses the pack. The policy needs no library: [SmallNetwork.hpp](../common/SmallNetwork.hpp) reads the ONNX file and computes its layers. Only the network of the camera needs ONNX Runtime.
- `data/house/` is the pack `robotik.house`, kept in git: the room of the house and the two mugs. Each one is a URDF file with one glTF mesh (metres, Z up) and no collision. The robot walks through the furniture.

If an older build left `data/pack.yaml` or `data/hu_d04/`, remove them: a folder with a `pack.yaml` is one pack, and its subfolders are not read.

## 🌐 In the web page

The page of RobotIK holds this plugin. The robot walks with the same policy, and MuJoCo runs in the browser. Two things change there:

- ONNX Runtime does not exist in the page, so YOLOX does not either. [IdealEyes](src/IdealEyes.hpp) finds the cups by geometry: the robot sees a cup when it is in the picture of the head camera and tall enough in it (40 px). It must still walk to a table, look, and search elsewhere. These eyes never fail, so the page says nothing about the quality of the network.
- `lighten_meshes.py` makes the meshes of the body lighter (18 MB to 9 MB), because the page downloads all its files first.

To see the same eyes on the desktop, write `ideal_eyes: true` in the `parameters:` of a scenario. macOS and Windows use them too, for now.

## ⚙ How the walk works

- The robot uses the **serial** URDF: the ankles and the waist are plain joints, as in the training. The MuJoCo file of LimX has the real closed linkages and needs their closed-source projection tool.
- `WalkLogic` plugs a floating-base MuJoCo backend **without gravity compensation**, with the rotor armature, and gives each joint the PD gains of the policy with no slew (`JointGains::speed_ratio` = infinity).
- The plugin owns the clock: it steps the simulation every 1 ms. `WalkDrive` runs the policy every 10 steps (100 Hz) on the IMU and the joint encoders only. Ground truth only feeds the metrics.
- All the skills that move the body share one `WalkDrive`: the history of the policy goes on from one skill to the next. Between two planned actions, the policy receives a zero speed and keeps the balance.
- The physics is MuJoCo: masses and inertias of the URDF, torque limits, contacts. The URDF of LimX only collides by the feet; `prepare_assets.py` adds the collision primitives of their MuJoCo file, so a falling robot lands on its body.
- When the IMU is lost (fault) or the robot lies down, the skill fails and leaves the joints in damping mode, as the LimX robot does: the robot falls. The run ends there, but in the simulator the physics goes on, so you see the fall.
- The command of `walk_circle` (`vx`, `vy`, `yaw_rate`) is in the scenario parameters. The circle radius is `vx / yaw_rate`.

## ☕ How the service works

[Cafe.cpp](src/Cafe.cpp) binds the four actions of the [domain](scenarios/cafe.domain.pddl) to skills: `Stand`, `WalkTo(stop)`, `PickUp(cup, stop)` and `Place(cup, stop)`. A stop is an entity of the [world](worlds/house.world.yaml) of `kind: place`, a cup an entity of `kind: cup`. The robot has no hands: a transfer asks the simulation to move the cup onto the tray or the table, then waits until the beliefs show it there. The case study explains the plan, the generated tree, the grasp and the limits.

## ✅ Metrics

All scenarios report `humanoid.height_min`, `humanoid.distance` and `humanoid.turns`. `walk_circle` also reports `humanoid.radius` and `humanoid.commanded_radius`. The camera scenarios also report `vision.cup_sightings` (cups the camera named, one per cup and picture) and, as they track the cups, `track.losses`, `track.reacquisitions` and `track.refused`. `serve_coffee` reports `navigation.visited` (stops served, without the station), `navigation.arrival_error` and `navigation.heading_error` (largest errors at arrival, in metres and radians) and `navigation.fault` (a fall or an invalid IMU reading).
