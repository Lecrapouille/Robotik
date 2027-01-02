# 🧮 Joints: `JointSet` and `JointPosture`

[⏫ API reference](README.md)

Header: `RobotIK/Robot/Joints.hpp`. The joints of one robot, one array per quantity, indexed by `JointId`. A skill gets them with `robot.joints()`.

Find the joints once, by their names, before the robot moves. Then use the handles:

```cpp
robotik::Revolute const j = joints.requireRevolute("joint1");  // typed handle, Radians; throws if absent
robotik::Prismatic const k = joints.requirePrismatic("rail");  // typed handle, Length
robotik::JointId const id = joints.find("joint1");             // index, doubles; NO_JOINT if absent
```

A handle belongs to the robot that gave it. Another robot refuses it with `std::logic_error`, because the same index may be another joint there. An empty handle (`robotik::Revolute j;`, never filled) is refused too. A program cannot make a handle from a number: in a loop over the joints, `joints.requireRevolute(id)` checks that the joint turns. `j.id()` gives the index back.

For several joints, `bindJoints` checks all the names and the kinds, then says all that is wrong in one message:

```cpp
robotik::Revolute shoulder;
robotik::Prismatic rail;
robotik::Result<void> const bound =
    robotik::bindJoints(joints, { { "shoulder", shoulder }, { "rail", rail } });
```

`robotik::Axis` keeps a handle with its robot. It is the way to command one joint:

```cpp
robotik::Axis<robotik::Radians> const shoulder =
    robotik::require(robotik::axis<robotik::Radians>(joints, "joint2"));
shoulder.moveTo(0.3_rad);
```

`robotik::axis` checks the name and the unit, and answers a `Result`. For a robot known at the build, `robotik-gen` writes a method that returns the axis of each joint, `arm.shoulder()`, and the structure of the handles ([Compile a robot](../../guides/compile-a-robot.md)).

| Method | Does |
|--------|------|
| `moveTo(j, position)` | **Position command** (a target; the controller moves toward it) |
| `moveTo(positions)` | Position command for every joint at once: one value per joint in `JointId` order, as `Robot::inverseKinematics` returns them; a list of another size throws |
| `hasReached(j, tolerance)` | In position mode and close to the target |
| `spin(id, velocity)` | Velocity command |
| `push(id, effort)` | Effort (torque or force) command |
| `follow(id, position, velocity, acceleration)` | Reference given at each step, for a path that the program computes |
| `hold(id)`, `hold()` | Stay where you are |
| `release(id)` | Stop commanding (no effort) |
| `requireRevolute(name or id)`, `requirePrismatic(name or id)` | Typed handle; throws if absent or of the other kind |
| `find(name)` / `require(name)` | Id, or `NO_JOINT` / throws |
| `position(j)`, `velocity(j)`, `effort(j)` | Measured state |
| `home(j)` | Home position (written by `RobotRuntime::hold`) |
| `limits(handle)` | `lower`, `upper`, `velocity`, `effort`; `isBounded(limits)` |
| `name(j)`, `type(id)`, `isPrismatic(id)` | Name and kind of joint (`JointType`: `Revolute`, `Continuous`, `Prismatic`) |
| `target(id)`, `mode(id)` | Current command |
| `gains(j)` | Tuning of the loop of the joint, writable |
| `countJoints()` | Number of joints; ids are `0 … countJoints()-1` |

A method with `j` takes a typed handle, or an index and plain numbers in the unit of the joint. A method with `id` takes an index only, for a loop over the joints or a controller: to command one joint, use its `Axis`.

A skill writes commands only. The measures are written by the backend or the driver (`RobotIo::measureJoint`). The functions that only the libraries need (add a joint, run the loops, find the resource that guards a joint) are not in this class: they are in the private header `src/runtime/Robot/JointInternals.hpp`.

## 🧷 `JointPosture`

A position of the robot, joint by joint: a home, the targets of a move. The unit of the value says whether the joint turns or slides:

```cpp
robotik::JointPosture home;
home.set("joint2", 0.3_rad);    // a joint that turns
home.set("finger", 0.02_m);     // a joint that slides
```

The values are in two tables, `angles` and `lengths`, for the code that reads them all. That a joint has the right unit is checked when the robot is known: `RobotRuntime::hold`, `Robot::requireFramePose` and `Robot::inverseKinematics` throw, `MoveJointsSkill` fails with `wrong_unit`, and the world file reader classes each number of `home:` by the kind of its joint in the URDF (`readJointTypes(urdf)`, a `Result`). `isEmpty(posture)` tells if it names no joint. `postureOf(joints, positions)` names a list of positions in `JointId` order (an answer of the inverse kinematics, `positions()`): an angle for a joint that turns, a length for a joint that slides.
