# 🧮 Joint commands and measurements

[⏫ API reference](README.md)

Use an [`Axis`](../../../include/RobotIK/Robot/Axis.hpp) to command one joint. Use a posture to give several joints a target. Controllers that process a whole array can work with the [`JointSet`](../../../include/RobotIK/Robot/Joints.hpp) directly.

For a working example, [use the same controller with two different setups](../../guides/command-a-joint.md). A view selects the axis. A command determines what the controller receives. A skill decides when to send commands and when to finish.

## 🦾 Get an axis

Both examples below select the same joint on the six-axis arm. They use `robotik::literals` for the units.

**With a generated view.** The [arm model](../../examples/robots/worlds/arm6.world.yaml) gives `joint2` the alias `shoulder`. The [generator](../../guides/compile-a-robot.md) writes the accessor in `generated/robots/Arm6.hpp`.

```cpp
auto const [scene, arm] =
    robotik::require(robotik::simulate<robots::arm6::View>());
auto const shoulder = arm.shoulder();
shoulder.moveTo(0.3_rad);
```

**With a name from the model.** If the program discovers the model at startup, resolve the name before the first step.

```cpp
auto scene = robotik::require(
    robotik::RobotScene::open("robotik.robots.generic.arm6.robot_6axis"));
auto const shoulder = robotik::require(
    robotik::axis<robotik::Radians>(scene->robot().joints(), "joint2"));
shoulder.moveTo(0.3_rad);
```

`axis<Radians>` accepts a joint that turns. Use `axis<Length>` for one that slides. A missing name or a wrong unit gives a failed [`Result`](result.md). The examples use `require` to report this at startup. A function that returns a `Result` can propagate the error with `ROBOTIK_TRY_LET`.

The scene owns the robot. Keep it alive while using its view or axes. An axis stores a handle to the joint. Reading or commanding it needs no further name lookup.

### 🧭 Where the other interfaces fit

| What you already have | How to use it |
|---|---|
| A [motor](actuators.md) | `motor.axis()` gives the same axis interface. |
| A typed handle and its joint set | Construct `robotik::Axis(joints, handle)`. [Lesson 23](../../examples/23-LearningEnvironment.cpp) keeps the handle across calls to the policy. |
| A joint group | The group identifies the resource a skill reserves. Command the axes belonging to that group. |
| A driver implementing `RobotBackend` | Read commands and report measurements through [RobotIo](../../architecture/07-backends.md#-what-a-backend-sees-robotio). The application uses the axes. |

Binding an axis resolves its identity. It does not reserve the actuator. A write can throw `std::logic_error` if another skill owns the resource. When a [skill](../../concepts/07-skills-and-behavior-trees.md#-resources) controls the arm, let it issue the commands.

## 🎛 Choose a command

| Call on an axis | What the controller receives | When to use it |
|---|---|---|
| `moveTo(position)` | A position target | Move to an angle or distance, at half of the largest speed that the model gives to this joint (`JointGains::speed_ratio`). |
| `moveTo(position, speed)` | A position target and its largest speed | The same, slower. For a duration or a soft start, use a [trajectory](teach-pendant.md#-trajectoryplayer). |
| `follow(position, velocity, acceleration)` | A reference for the end of the next step | Supply a smooth path at each step. Acceleration defaults to zero. |
| `spin(velocity)` | A speed | Drive a wheel or slide at a requested speed. |
| `push(effort)` | A torque or force | Compute the effort in your own controller. |

`hold()` keeps the joint at its measured position. `release()` removes the effort. A loaded arm can fall when released.

Use `moveTo` for a single destination. Repeating it with sampled positions makes the position controller apply its rate limit to each new target. For a trajectory that already respects the limits, `follow` passes the reference through without that rate limit. Supply a fresh reference each period. If updates stop, the controller brakes the reference. See [how the joint follows its plan](../../concepts/06-joint-and-linear-moves.md#-how-a-joint-follows-its-plan).

A command changes a target. The robot moves when the program advances time. [Lesson 02](../../examples/02-MoveJoint.cpp) compares the encoder reading with the target after four simulated seconds. [Lesson 03](../../examples/03-CommandJoints.cpp) also tests speed and effort.

| Measurement | Joint that turns | Joint that slides |
|---|---|---|
| `position()` | Radians | Metres |
| `velocity()` | Radians per second | Metres per second |
| `effort()` | Newton metres | Newtons |

`hasReached(tolerance)` checks the position error and speed. Use `position()` when you need the actual reading. The driver supplies measurements through [`RobotIo`](robot.md#-robotbackend-robotio-and-physicsworld).

## 🧷 `JointPosture`

A generated posture has one field per joint with its unit. To change two targets, start from the measured posture. The other joints receive their measured positions as targets.

```cpp
auto goal = arm.posture();
goal.joint2 = 0.3_rad;
goal.joint3 = 0.5_rad;
arm.moveTo(goal);
```

| Operation | Effect |
|---|---|
| `arm.hold()` | Hold the current positions. |
| `arm.moveTo(arm.home())` | Command a move to the stored home posture. |
| `scene->runtime().hold(goal.named())` | Place the simulated robot immediately and change its home posture. An active physical robot refuses this operation. |

For a partial posture or an unknown model, `JointPosture` stores values by name. The unit selects the `angles` or `lengths` table.

```cpp
robotik::JointPosture home;
home.set("joint2", 0.3_rad);
home.set("finger", 0.02_m);
```

The robot checks each name and unit when it uses the posture. `RobotRuntime::hold`, `Robot::requireFramePose` and `Robot::inverseKinematics` throw on a unit mismatch. `MoveJointsSkill` reports `wrong_unit`.

`goal.named()` converts a generated posture to a `JointPosture`. `postureOf(joints, positions)` converts an array in joint order. Both build tables by name. Keep these conversions outside the control loop.

## 🔢 Indexed access for controllers

`robot.joints()` stores one array per quantity. A `JointId` is an index in this robot. Position values are in radians or metres, according to the joint. An index carries no unit.

| Call on `joints` | Contract |
|---|---|
| `countJoints()` | Valid indices start at zero and end before this count. |
| `positions()`, `velocities()`, `efforts()` | Read the current arrays in joint order. |
| `moveTo(positions)` | Give one value per joint, for example a solution from inverse kinematics. A size mismatch throws. |
| `moveTo(id, value, speed)`, `hasReached(id, tolerance)` | Command a position or check arrival by index. |
| `follow(id, position, velocity, acceleration)`, `spin(id, speed)`, `push(id, effort)` | Supply references or commands in SI units. |
| `hold(id)`, `hold()`, `release(id)` | Hold one joint, hold all joints or release one. |
| `target(id)`, `mode(id)` | Inspect the command. |
| `name(id)`, `type(id)`, `isPrismatic(id)` | Identify the joint and its kind. |
| `find(name)`, `require(name)` | Return an index. A missing name gives `NO_JOINT` or throws, respectively. |

[Lesson 06](../../examples/06-InverseKinematics.cpp) calculates a solution. [Lesson 23](../../examples/23-LearningEnvironment.cpp) shows how a policy supplies commands.

### 🏷 Typed handles

`requireRevolute(name)` and `requirePrismatic(name)` return a typed handle. Both also accept an index. They throw for a missing joint or the wrong kind. To check several names together, use `bindJoints`.

```cpp
robotik::Revolute shoulder;
robotik::Prismatic rail;
auto const bound = robotik::bindJoints(
    joints, { { "shoulder", shoulder }, { "rail", rail } });
```

The set throws `std::logic_error` for an empty handle or a handle from another robot. `handle.id()` returns the raw index without that ownership check.

Use a handle for typed reads through `position`, `velocity`, `effort`, `home` and `limits`. The first four also accept an index. `gains(handle)` gives access to the controller settings. A [motor](actuators.md) exposes its axis through `motor.axis()`. A joint group names the joints that a skill reserves.
