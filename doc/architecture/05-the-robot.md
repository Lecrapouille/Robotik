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
p_context.robot.getJoints().moveTo(elbow, Radians(0.5));
```

and never:

```cpp
if (simulation) mujoco_command(...); else serial_command(...);
```

The backend does the translation, below the robot:

![A RobotRuntime uses a RobotBackend: MuJoCo now, hardware later.](images/robot-backends.svg)

No physical robot has been controlled with RobotIK yet. The design is ready for it; the hardware backend is not written. [Backends](07-backends.md) gives the contract that the first one must keep.

## 🔧 Build a robot in C++

`RobotRuntime` (`Robot/RobotRuntime.hpp`) joins the three things. It owns the `Robot` and its backend. It draws nothing: in the simulator, a `RobotScene` puts the robot in the 3D world and follows it after each step.

```cpp
robotik::AssetResolver const assets = robotik::AssetResolver::standard();
std::filesystem::path const urdf = assets.resolveModel("robotik.robots.generic.arm6.robot_6axis");

robotik::RobotRuntime runtime(urdf);            // joints, limits, kinematics: no world
auto physics = std::make_unique<robotik::MujocoBackend>();
(void)physics->load(urdf);
runtime.connect(std::move(physics));

compages::world::World world;                   // only to draw the robot
robotik::RobotScene scene(world, runtime);

runtime.step(Seconds(0.01));   // backend, joint states, kinematics, scene, sensors
```

In practice you do not write this: `Simulation` builds it from the world file.

## 📏 Units are part of the API

| Joint | Position | Speed | Effort |
|-------|----------|-------|--------|
| revolute (turns) | angle (rad) | rad/s | torque (N·m) |
| prismatic (slides) | length (m) | m/s | force (N) |

The typed handles `Revolute` and `Prismatic` carry these units when the code compiles: an angle cannot be given where a length is expected. The conversions to the simulator or to the motors stay in the backends.

## 🔗 Next

[What a skill sees](06-what-a-skill-sees.md): why the `Robot` and the `RobotRuntime` are two classes.
