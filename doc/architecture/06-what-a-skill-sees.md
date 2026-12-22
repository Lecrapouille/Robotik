# 🔐 What a skill sees

[⏫ Architecture](README.md)

A pilot in a flight simulator sees the same instruments as in a real plane. If the simulator showed the exact position of the other planes, the pilot would learn habits that fail in the sky. A skill is the same. If it could read the true position of the robot, or write the measure of a joint, it would work in simulation and fail on the hardware.

RobotIK prevents this with the types. A skill gets a `Robot`. The program that runs the robot holds a `RobotRuntime`. What the skill must not touch is not in the `Robot` at all.

## 🧩 Two classes and a model

| Class | What it holds | Who has it |
|-------|---------------|------------|
| `Robot` (`Robot/Robot.hpp`) | the measured joints and their commands, the sensors (read only), the actuators, the kinematics on the measured joints, the estimated base, the resources (read only), the id | a skill, through `RobotContext::robot` |
| `Robot::Model` (`Robot/Robot.hpp`) | what does not change after the load: name, URDF, work frame (`tool`), joint names in the order of their `JointId` | read with `Robot::getModel()` |
| `RobotRuntime` (`Robot/RobotRuntime.hpp`) | the `Robot`, plus the clock, the backend, the `PhysicsWorld`, the true base, the start pose, the health of the backend | `RoboticCell`, `StandaloneRobot`, the backends, the sensors, the grasp models, the tests |
| `RobotScene` (`Simulation/Scene/RobotScene.hpp`) | the 3D world entities of the robot: its root, its links, the sensor readings | `RoboticCell`, `StandaloneRobot`, the simulator |

The runtime owns the `Robot` and lends it with `runtime.robot()`. It does not derive from it:

```cpp
robotik::RobotRuntime runtime(urdf);              // loads the URDF, the joints, their limits
runtime.addActuator<robotik::JointGroup>("arm");  // only the runtime adds a device
runtime.connect(std::move(physics));              // the backend
runtime.activate();                               // devices fixed, memory reserved
runtime.step(0.01_s);                             // time passes
robotik::Robot& robot = runtime.robot();          // what a skill gets
robot.getJoints().moveTo(elbow, 0.5_rad);         // a command
```

An earlier version used inheritance (`RobotSession : public Robot`). The `Robot` then stored the world, the backend and the true base as `protected` members, and the derived class only had the right to reach them. Nothing in the types stopped a cast from `Robot&` to the session. Now the `Robot` does not store these things, so there is nothing to reach.

`Robot::Model` follows the model and state split of Pinocchio. A `TeachPendant` waypoint keeps the joint names of the robot that recorded it: a replay on an arm with six joints of other names is refused, even if the count is the same.

## 👀 What a skill can do

With its `Robot&`, a skill:

- reads the joints and sends them targets (`getJoints()`);
- finds the sensors and reads them, finds the actuators and commands them (`getSensors()`, `getActuators()`);
- computes the kinematics on the measured joints (`requireFramePose`, `inverseKinematics`, `getKinematics()`);
- reads the estimated base (`getBase()`, `getWorldPose`), the resources, the name, the id and the work frame.

The time comes with each step, in `RobotContext::time` and `dt` ([Time](04-time.md)).

`RobotContext::team` gives the other robots of the cell as `Robot const*`. A skill reads what they measure, as a real cell shares it on its network. It cannot command them, so the scheduler sees every command of a skill.

## 🚫 What only the runtime can do

| Role | Methods | Why not in a skill |
|------|---------|--------------------|
| Make time pass | `connect`, `prepare`/`activate`/`deactivate`/`cleanup`, `step`, `secure`/`write`/`read`/`sense`, `reset`, `hold`, `getTime` | only the program decides when the physics moves |
| Write the measures | `measureJoint`, `placeJoint`, `measureHolding`, `measureBase` | a measure comes from a sensor; a skill could fake it |
| Read the truth of the simulator | `getTrueBase`, `getTrueWorldPose` | a real robot knows only its estimate |
| Localization | `estimateBase`, `setLocalization` | a plugin algorithm (or a copy of the truth) writes the estimate |
| Change a sensor | the writable `getSensors()`: image source, noise seed, forget a reading | a skill that changes the noise makes an experiment lie |
| Add a device | `addSensor<T>`, `addActuator<T>` | a real robot does not grow a camera because a program asks |
| The 3D world | not on the runtime: `RobotScene::getWorld`, `getRoot`, `getLink`, `getJointLink`, `getUrdfFrame` | it is the simulator; it does not exist on hardware |
| The backend | `getBackend`, `getPhysics`, `getHealth` | see [Backends](07-backends.md) |
| Change the robot | the writable `getResources()` (faults) and `getKinematics()`, `setId`, `setStartPose` | the setup is done at the start or by the scenario |

A command to a sensor (start a capture, turn a camera) is not a change of the sensor. It is an actuator, so it has a resource and goes through the scheduler.

## 🛡 How it is checked

Three checks, from the strongest:

1. The storage. The `Robot` has no member for the world, the objects, the backend or the true base. `JointSet` knows no object either: in the simulator, the `RobotScene` keeps the object of each joint, and the runtime keeps no object at all.
2. The compiler. `tests/Robot/TestSkillAccess.cpp` asks the compiler whether code that holds a `Robot&` can change a camera, add an actuator, reach the world, or command a robot of the team. The answer must be no, or the tests do not build. The same file checks that `Robot` is not a base of `RobotRuntime`.
3. The layers. `make check-layers` compiles `Autonomy/` (skills, planner) without `Robot/RobotRuntime.hpp`, so a skill cannot even name the runtime ([The layers](02-the-layers.md)).

## 🚧 Limits

- A tool is given when the robot is built. There is no tool change while it runs, so the `Robot::Model` is the same for the whole life of the robot.
- The Pinocchio model is not shared between two robots of the same URDF: each `Robot` owns its own `Kinematics`.

## 🔗 See also

- [API reference: the robot](../reference/api/robot.md), with the three classes side by side.
