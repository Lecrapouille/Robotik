# 🦾 Command a joint with or without robotik-gen

[⏫ Guides](README.md) · [C++ examples](../examples/README.md)

Suppose you want the shoulder of an arm to reach 0.3 rad. You know its name when you build the application. Later you want to reuse the controller in a test bench where the operator chooses a robot at startup. What has to change?

## 🧭 Choose how to open a robot

Start with [00](../examples/00-InspectRobot.cpp). Read the names from the model and compare them with the [aliases](../examples/robots/worlds/arm6.world.yaml). A generated `View` holds references to parts of an existing robot. You can have several views at the same time. A viewer is a separate program or window.

| Situation | What to open | Why |
|---|---|---|
| One known arm in simulation | `simulate<robots::arm6::View>()` in [01](../examples/01-MoveJoint.cpp) | The generated code supplies the model and configuration. Keep the scene alive while using the view. |
| A model chosen by the operator | `RobotScene::open(model)` in [02](../examples/02-CommandJoints.cpp) | The program can bind an axis without compiling a header for that model. |
| A custom simulation setup | `RobotScene::open(model, setup)` and then `view(scene->robot())` | [03](../examples/03-ForwardKinematics.cpp) disables physics on the gantry. [06](../examples/06-ReadSensor.cpp) adds an IMU before activation. |
| A simulation already owns the robot | Bind the view to the existing robot as in [11](../examples/11-RunSkill.cpp) | Opening a new scene would control a different robot. |
| A physical robot | [Create a robot with a driver](compile-a-robot.md) in a `RoboticCell` | [24](../examples/24-CompiledRobot.cpp) uses a software driver on your computer. Replace the driver for hardware and check activation before commanding the robot. |

**Who advances time?** In simulation, `scene->step(0.01_s)` advances a single period. Use it when you need to read a sensor or change a reference between steps. `scene->run(4.0_s)` repeats steps until the duration has elapsed or a step fails. Neither call waits for four seconds of wall time. Lesson 02 wraps the status check in a local function called `advanceScene`.

## 🎯 Write the movement once

Both programs below call this function. It takes an axis by value. The copy still points to the same joint. The scene must outlive the axis.

```cpp
#include "RobotIK/Robot/Axis.hpp"
#include "RobotIK/Simulation/Scene/RobotScene.hpp"
#include <cstdlib>

using namespace robotik::literals;

int raiseShoulder(robotik::RobotScene& scene,
                  robotik::Axis<robotik::Radians> shoulder)
{
    shoulder.moveTo(0.3_rad);
    if (scene.run(4.0_s) != robotik::RobotRuntime::StepStatus::OK)
    {
        return EXIT_FAILURE;
    }
    return robotik::isNear(shoulder.position(), 0.3_rad, 0.02_rad)
               ? EXIT_SUCCESS
               : EXIT_FAILURE;
}
```

The three operations answer different questions. What angle did I ask for? Did the simulation advance normally? What did the encoder measure? A successful step alone says nothing about the remaining position error.

## 🏷 Choose how to get the axis

Append **one** of the following entry points to the function above. Both use the [example runner](../examples/Lesson.hpp) to report setup errors.

### 🔨 The application ships with one arm

```cpp
#include "generated/Arm6.hpp"
#include "Lesson.hpp"

int main()
{
    return lesson::run([] {
        auto const [scene, arm] =
            robotik::require(robotik::simulate<robots::arm6::View>());
        return raiseShoulder(*scene, arm.shoulder());
    });
}
```

The [world file](../examples/robots/worlds/arm6.world.yaml) maps `shoulder` to `joint2`. After building [lesson 01](../examples/01-MoveJoint.cpp), open `build/linux-gcc-debug/gen/generated/Arm6.hpp` and look for `shoulder()`. It uses the handle stored when the view was bound. A misspelled accessor fails to compile. Opening the scene or binding a view can still fail at startup.

Already have a simulation? [Lesson 11](../examples/11-RunSkill.cpp) binds a view to its existing robot. For two arms, [lesson 13](../examples/13-TwoRobots.cpp) selects `arms.left.shoulder()` and `arms.right.shoulder()` from one [generated cell](compile-a-robot.md#-4-several-robots-in-one-header).

### 🔍 The operator chooses a model and a name

```cpp
#include "Lesson.hpp"

int main()
{
    return lesson::run([] {
        auto scene = robotik::require(robotik::RobotScene::open(
            "robotik.robots.generic.arm6.robot_6axis"));
        auto shoulder = robotik::require(
            robotik::axis<robotik::Radians>(scene->robot().joints(), "joint2"));
        return raiseShoulder(*scene, shoulder);
    });
}
```

Replace the two strings with the model and joint names from your configuration. Use the model name `joint2` here. The alias `shoulder` belongs to the generated view. [Lesson 02](../examples/02-CommandJoints.cpp) uses this approach on the base, `joint1`.

Try changing `Radians` to `Length` in the lookup alone. The call to `raiseShoulder` now fails to compile. Keep `Radians` and change the name to a missing joint instead. The program builds, then reports the error before the first step. For a real slide, use `Axis<Length>` and a target in metres, as in the [Cartesian model](../examples/robots/worlds/gantry.world.yaml).

Both setups resolve names once. Keep the axis for later steps. In a program that needs to recover from a configuration error, inspect the [Result](../reference/api/result.md) returned by `axis` before using its value. The examples use `require` because a setup error ends the lesson.

## ⏱ Decide who supplies the next target

Start with `moveTo` for a destination. In lesson 02, [joint1 in the URDF](../../data/packs/robotik.robots.generic.arm6/robot_6axis.urdf) allows 2 rad/s. The default `JointGains::speed_ratio` of 0.5 limits the position reference to 1 rad/s. It takes at least 0.3 s to advance that reference from zero to 0.3 rad. The measured position can lag behind it.

For a requested duration, use a timed target such as `{ "raise", at(0.3_rad), 2.0_s }` for a [waypoint](../examples/05-FollowTrajectory.cpp). The player plans the move before the loop. The duration of `scene->run` only controls how long you observe the robot.

Compare these experiments to choose the next command.

| What changes in the task? | What to use | What to observe |
|---|---|---|
| You compute the next position and speed every period. | `follow` in [02](../examples/02-CommandJoints.cpp) | The loop supplies 100 references in one second. It ends with a fixed target. Your code must supply a smooth path. |
| You know the endpoints and want RobotIK to compute the references. | A planned trajectory in [05](../examples/05-FollowTrajectory.cpp) | Compare the two [acceleration curves](measure-arm-moves.md#-compare-two-moves). |
| The tool must trace a straight line. | A [linear move](../concepts/06-joint-and-linear-moves.md) in [07](../examples/07-MoveStraight.cpp) | Compare the largest distance from the line. Checking the endpoint alone misses the difference. |
| A mission must reserve the arm and react to failure. | A skill in [11](../examples/11-RunSkill.cpp) and [14](../examples/14-RecoverFromFault.cpp) | The scheduler runs the skill. Check its result before requesting the next action. |

For a wheel speed use `spin`. For a controller that calculates torque or force use `push`. In [02](../examples/02-CommandJoints.cpp), compare requested and measured speed, then watch the position change under torque. See the [command and measurement units](../reference/api/joints.md#-choose-a-command).

## 🧩 Decide which joints to change

Suppose the elbow is already moving and you want to raise the shoulder. Calling `arm.shoulder().moveTo(0.3_rad)` leaves the elbow target alone. Taking `arm.posture()`, editing `joint2` and sending the whole posture gives the elbow its **measured position** as a new target. That can interrupt its move.

- To change a few independent axes, command just those axes. For a complete pose, use a [generated posture](../reference/api/joints.md#-jointposture). A named `JointPosture` is useful for partial goals in configuration or a skill.
- If an IK solver already returns one value per joint, keep the array in the same robot's joint order. [Lesson 04](../examples/04-InverseKinematics.cpp) checks the solution without moving. To command it, use [indexed access](../reference/api/joints.md#-indexed-access-for-controllers). Check size, order and SI units first. Two robots can have the same number of joints in different orders.
- For two arms with different gears, [lesson 22](../examples/22-Teleoperate.cpp) copies joint angles. Each driver handles its own transmission. [Lesson 26](../examples/26-RecoverHardware.cpp) shows why the follower needs a new starting point after a lost connection.
