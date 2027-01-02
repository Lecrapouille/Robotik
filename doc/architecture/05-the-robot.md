# 🤖 The robot

[⏫ Architecture](README.md)

To describe a car, you need three different things: its plan (four wheels, an engine), its state now (speed, fuel) and the way to drive it (a driver, or a remote control). RobotIK keeps the same three things apart for a robot.

| Notion | In everyday words | Where in RobotIK |
|--------|-------------------|------------------|
| **Model** | The plan of the robot: its parts, its joints, how far each joint can turn. It comes from a URDF file. | `Robot::Model`, `Kinematics` |
| **State** | What happens now: the angle, the speed and the force of each joint. | `JointSet` |
| **Backend** | The thing that really moves the joints and reads them: a simulator or the motors. | `RobotBackend` |

The model does not change during a run. The state changes at every step. The backend can change between two runs: the same robot can run in MuJoCo today and on its motors tomorrow.

## 🔁 Simulated or real: the same code

A skill writes:

```cpp
robotik::Axis(p_context.robot.joints(), elbow).moveTo(Radians(0.5));
```

and never:

```cpp
if (simulation) mujoco_command(...); else serial_command(...);
```

The backend does the translation, below the robot:

![A RobotRuntime uses a RobotBackend: MuJoCo now, hardware later.](images/robot-backends.svg)

No physical robot has been controlled with RobotIK yet. The runtime, the team and the mission already run without a simulator, with a test driver (`tests/Mission/TestMissionWithoutSimulation.cpp`); the hardware driver is not written. [Backends](07-backends.md) gives the contract that the first one must keep.

## 🔧 Build a robot in C++

`RobotRuntime` ([RobotRuntime.hpp](../../include/RobotIK/Robot/RobotRuntime.hpp)) joins the three things. It owns the `Robot` that the skills get, and the backend that moves it. It draws nothing and knows no 3D world: on a real robot there is none. In the simulator, a `RobotScene` puts the robot in the 3D world and copies its pose after each step.

```cpp
robotik::AssetResolver const assets = robotik::AssetResolver::standard();
std::filesystem::path const urdf = robotik::require(
    assets.resolveModel("robotik.robots.generic.arm6.robot_6axis"));

robotik::RobotRuntime runtime(urdf);            // joints, limits, kinematics: no world
auto physics = std::make_unique<robotik::MujocoBackend>();
(void)physics->load(urdf);
runtime.connect(std::move(physics));

compages::world::World world;                   // only to draw the robot
robotik::RobotScene scene(world, runtime);

robotik::require(runtime.activate());  // the devices are fixed: the robot starts
scene.step(robotik::Seconds(0.01));   // backend, joint states, kinematics, scene, sensors
```

For a single robot, [`RobotScene::open`](../../src/simulation/Scene/OpenRobotScene.cpp) assembles these parts from a model name, adds the devices of its `Setup`, and starts the robot. Call `arm->step(dt)` on the standalone robot to update the drawing and the measurements together. A direct `runtime.step(dt)` moves the robot but leaves the drawing where it was.

## 🔁 The life of a runtime

A runtime is not ready to run as soon as it is built. It goes through stages, so that everything slow happens before the robot moves ([The real-time core](14-the-real-time-core.md) explains why).

| Stage | How it gets there | What is allowed |
|-------|-------------------|-----------------|
| `CONFIGURED` | the constructor read the URDF; `cleanup()` | add sensors (`addSensor`), actuators (`addActuator`) and the backend (`connect`); anything may allocate or throw |
| `PREPARED` | `prepare()`; `deactivate()` | nothing is added any more: the memory of the cycle is reserved, each sensor found its link |
| `ACTIVE` | `activate()`, unless the driver refuses: the result says why, and the runtime stays `PREPARED` | `step(dt)`, which allocates nothing |

A cell does the same for all its robots. `RoboticCell::activate()` starts every robot and the devices fixed to the cell, or none: when one driver refuses, the robots already started stop again. A `SimulatedCell` builds its physics first, in the same call. `deactivate()` stops them all, and a second `activate()` starts them again. The rule is the same everywhere: a constructor leaves you a robot to configure and to activate, an `open` returns one that runs. No step starts a robot by itself. Adding a robot or a device after this throws `std::logic_error`: it is a mistake in the program, found the first time it runs.

One step has five parts, always in this order: `secure` puts the failed actuators in their safe state, `write` sends the commands, the physics advances (only in a simulation), `read` takes the measures, the health of the driver and the clock, and `sense` samples the sensors. A program cannot call one part alone: it would skip the checks of the others. `step(dt)` runs the five parts for one robot and returns a `StepStatus`:

| `StepStatus` | Meaning | What the program does |
|--------------|---------|-----------------------|
| `OK` | the backend drives the robot | nothing |
| `UNHEALTHY` | the backend lost the robot: the actuators are in their safe state and the skills see a fault | wait for the link, or stop the mission |
| `INVALID_PERIOD` | `dt` is zero, negative or not a number: nothing moved | fix the caller |

Several robots in one world must not each advance the physics. `RoboticCell::step` calls the parts itself: all the `write`, the physics once, all the `read`, all the `sense` ([One step of a run](03-one-step.md#-when-several-robots-share-one-world)).

## 📏 Units are part of the API

| Joint | Position | Speed | Effort |
|-------|----------|-------|--------|
| revolute (turns) | angle (rad) | rad/s | torque (N·m) |
| prismatic (slides) | length (m) | m/s | force (N) |

The typed handles `Revolute` and `Prismatic` carry these units when the code compiles: an angle cannot be given where a length is expected. The conversions to the simulator or to the motors stay in the backends.

## 🔗 Next

[What a skill sees](06-what-a-skill-sees.md): why the `Robot` and the `RobotRuntime` are two classes.
