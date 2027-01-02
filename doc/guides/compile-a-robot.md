# 🏭 Compile a robot into its program

[⏫ Guides](README.md)

In a simulation, you change the world file and you run again: the YAML is read at each start. A robot in service is different. Its wheels, its motors and its joints are those of one machine. A reader of files on that robot is code to maintain, and a file on its disk is a thing that somebody may change or lose.

This guide keeps the YAML on your computer. The command `robotik-gen` reads the world file **during the build** and writes a C++ header. The program of the robot includes this header and links `librobotik-runtime` alone: no YAML, no simulator, no file to read. The simulation continues to read the same file, so the robot is described once.

You need a built RobotIK ([Getting started](../tutorials/01-getting-started.md)) and a world file with your robot ([The world file](../reference/02-world-file.md)). The example is the Mecanum base of the LineFollower plugin.

## 🔨 1. Generate the header

```bash
./build/linux-gcc-debug/bin/robotik-gen demos/LineFollower/worlds/grid_mecanum.world.yaml \
    --robot base --output MecanumBase.hpp
```

`--robot` is not needed when the world has one robot. If your robot uses an asset pack of a plugin, add its folder with `--assets`. The world file must be in a package, a folder with a `plugin.yaml`, as for a simulation.

The header holds the model of the robot, `robots::base::URDF`, the function `robots::base::configure`, and the names of its parts (`View`, [see below](#-use-the-names-of-the-robot)). The model is the URDF without its visual and collision shapes: the program computes where the links are, it draws nothing. The function describes the robot as data, then gives it to `robotik::configure`, the function that the simulator calls with what it read in the YAML:

```cpp
    robotik::RobotSetup setup;
    {
        robotik::WheelLayout::Wheel const wheels[] = {
            // four wheels, one line of numbers each
        };
        ROBOTIK_TRY_LET(layout, robotik::WheelLayout::create(wheels));
        setup.actuators.push_back(
            { "drive", robotik::ActuatorDesc::MobileBase{
              layout,
              { "front_left_joint", "front_right_joint", "rear_left_joint", "rear_right_joint" },
              // then its highest speeds
```

`robotik::configure` checks the whole description before it changes the robot. A joint that the model does not have, or a robot that is already active, gives a message, and the robot stays as it was.

You can also write this description by hand, without a world file: see [RobotSetup.hpp](../../include/RobotIK/Robot/RobotSetup.hpp).

## 🧱 2. Call it in the program of the robot

`doc/examples/24-CompiledRobot.cpp` is a complete program. This is its main part:

```cpp
    robotik::RoboticCell cell;
    robotik::Result<robots::base::View> const made =
        robots::base::create(cell, std::make_unique<NoMotor>());
    if (!made)
    {
        std::fprintf(stderr, "%s\n", made.error().c_str());
        return EXIT_FAILURE;
    }
    robots::base::View const& base = made.value();
    robotik::require(cell.activate());
```

`create` adds the robot to the cell with its model, its posture, its actuators and your driver. It gives no power: `activate` does. For two robots of one kind, give their names: `create(cell, driver, "left")`. To add a sensor or a calibration, take the robot of the cell before `activate`: `cell.requireRuntime("base").setCalibration(...)`.

### 🔎 Use the names of the robot

`create` answers a `View`. It has one method for each joint, each actuator, each sensor and each link:

```cpp
    (void)base.drive().drive({ 0.3_mps, 0.1_mps, 0.0_rad_per_s });
    robotik::AngularVelocity const speed = base.front_left_joint().velocity();
```

Each named joint returns an [`Axis`](../reference/api/joints.md). The compiler checks the spelling and the unit. The view finds the parts once at startup.

### 🧪 Try the generated arm in simulation

Run `make robotik-example-inspect` and open `build/linux-gcc-debug/gen/generated/Arm6.hpp` for a GCC debug build. MyMakefile puts generated headers under `$(GEN_DIR)`, which defaults to `$(BUILD)/gen` and is on the compiler include path. The examples use the subdirectory `generated/` so that `#include "generated/Arm6.hpp"` identifies generated code. The generator writes a header and a dependency file here. There is no separate C++ source to compile.

[Inspect the robot](../examples/00-InspectRobot.cpp) to compare the names reported at runtime with the methods on `View`. A view borrows the robot. It neither owns a simulation nor opens a window.

[Lesson 01](../examples/01-MoveJoint.cpp) uses the [arm6 description](../examples/robots/worlds/arm6.world.yaml). The build generates `generated/Arm6.hpp`. Include that header and `RobotIK/Simulation/Scene/RobotScene.hpp` in the program.

```cpp
using namespace robotik::literals;
auto const [scene, arm] =
    robotik::require(robotik::simulate<robots::arm6::View>());
arm.shoulder().moveTo(0.3_rad);
if (scene->run(4.0_s) != robotik::RobotRuntime::StepStatus::OK)
{
    return EXIT_FAILURE;
}
return robotik::isNear(arm.shoulder().position(), 0.3_rad, 0.02_rad)
           ? EXIT_SUCCESS
           : EXIT_FAILURE;
```

`scene` owns the robot. Keep it alive while using `arm`. This form opens one robot whose model is in an asset pack. If the tool is a separate entity, open the world with `Simulation::openWorld`. For several robots, [generate a cell](#-4-several-robots-in-one-header). If the model is only known at startup, use [lesson 02](../examples/02-CommandJoints.cpp).

If a simulation already owns the robot, bind the view once with `robots::arm6::view(simulation->cell().robot())`. [Lesson 11](../examples/11-RunSkill.cpp) passes the resulting axis to a skill. A missing joint or actuator gives a failed `Result`.

### 🔎 Read the generated names

The methods depend on the parts in the world file.

| Part | What the method returns | Example |
|---|---|---|
| Joint | [`Axis`](../../include/RobotIK/Robot/Axis.hpp) | `arm.shoulder().moveTo(0.3_rad)` |
| Actuator | The actuator | `base.drive().drive({ ... })` |
| Sensor | The sensor, read only | `rover.lidar().reading()` |
| Link | [`Frame`](../../include/RobotIK/Robot/Frame.hpp) | `arm.link6().pose()` |
| The link that works | `Frame` | `arm.tool().pose()` |
| The whole robot | `Posture`, one field per joint | `arm.moveTo(arm.home())`, `arm.hold()`, `arm.release()` |

A `Posture` knows the unit of each joint:

```cpp
    robots::arm6::Posture goal = arm.posture(); // where it is now
    goal.joint2 = 0.5_rad;
    robotik::Pose const there = arm.poseAt(arm.tool(), goal); // nothing moves
    arm.moveTo(goal);
```

`poseAt` predicts the place of a link and allocates nothing: a program can check a posture at each step.

A joint and its link often have one name. The joint keeps it, and the link gets a `_` at its end: `gripper()` and `gripper_()`.

### 🏷 Choose better names

The maker of a model often calls its joints `joint1` to `joint6`. In the world file, `aliases` gives them the names of your application:

```yaml
      aliases: { waist: joint1, shoulder: joint2, elbow: joint3 }
```

The view then has `arm.shoulder()` beside `arm.joint2()`. The [first lesson](../examples/01-MoveJoint.cpp) does this. An alias that C++ refuses, or that a joint or an actuator has already, stops the build. Only the generated C++ uses these names: the world files, the trees and the skills keep the names of the model.

### 🔩 The functions below

`create` and `view` call functions that you can call alone:

| Function or type | Does |
|---|---|
| `URDF`, `ID`, `MODEL` | The model as a text, the id of the robot, the name of its model |
| `configure(runtime)` | Gives the posture, the devices and the hardware profile to a robot that you made |
| `hardware()` | The motors of the robot, for your driver ([below](#-describe-the-motors)) |
| `Joints`, `bind(joints)` | One typed handle for each joint (`Revolute` or `Prismatic`), for a program that works with the handles ([Joints](../reference/api/joints.md)) |

A name that C++ does not accept changes: `left-wheel` becomes `left_wheel`, and a word of C++ gets a `_` at its end. An actuator that has the name of a joint gets a `_` too.

### 📡 Give the sensors their source

The header describes the sensors: their link, their place, their rate. On a real robot, a program says what reads them. Do it after `create` and before `activate`:

```cpp
    robotik::RobotRuntime& robot = cell.requireRuntime("arm");
    robot.sensors().find<robotik::Imu>("imu")->setSource(&bus_imu); // it must live longer
```

Without a source, the sensor has no valid reading. The noise of the world file is for the simulation: a source gives its values as they are ([Backends](../architecture/07-backends.md)).

### ⚙ Describe the motors

A joint is not a motor: there is a gearbox between them, and a motor may turn the other way. Write this in the world file or in the robot file, not in the driver:

```yaml
      hardware:
        revision: B
        require: [serial, calibration, motors]
        motors:
          shoulder: { id: 1, ratio: 345.0 }
          elbow: { id: 2, ratio: 191.0, reversed: true }
```

Your driver receives `robots::arm::hardware().motors`. `robotik::toMotor(motor, angle)` gives the angle of the shaft, and `toJoint` the reverse ([Hardware.hpp](../../include/RobotIK/Robot/Hardware.hpp)).

`require` and `revision` are for the start. `activate` refuses a real machine that does not give its serial number, a program without [calibration](calibrate-a-robot.md), or a machine with another revision. With `serial` and `calibration` together, the calibration must have the serial number of this machine. With `motors`, the driver must say which motors answer: it asks each one on the bus, and puts the numbers in `Identity::motors`, with the ratio of the gearbox if the motor knows it. A motor that does not answer, or that has another ratio, stops the start. The motors have no power yet. Without `hardware`, nothing of this is asked: an example stays short. A simulation does not use this section.

### ▶ Run it

Replace `NoMotor` by your driver ([Run a mission without the simulator](run-a-mission-without-the-simulator.md)). The program asks for 0.3 m/s forward and 0.1 m/s to the left, and prints the speed of each wheel:

```bash
./build/linux-gcc-debug/bin/robotik-example-compiled-robot
```

```text
2.00 rad/s
4.00 rad/s
4.00 rad/s
2.00 rad/s
```

## ⚙ 3. Let make do it

Two lines in the `.mk` file of your program generate the header before the compiler needs it. They generate it again when one of the files that this robot comes from changes: the world file, its robot files wherever they are, its URDF, their `pack.yaml`. `robotik-gen` writes this list beside the header (`generated/Base.d`), as a compiler does for a source:

```makefile
app.GENERATED_HEADERS := generated/Base.hpp
$(eval $(call ROBOTIK_GENERATE,generated/Base.hpp,worlds/base.world.yaml,base))
```

A mistake in the YAML now stops the build. Here `max_speed` has a wrong spelling:

```text
robotik-gen: world 'generated', entity 'cart-2', actuator 'drive': unknown key 'max_sped' (did you mean 'max_speed'?)
```

The fourth argument of `ROBOTIK_GENERATE` gives other options:

| Option | Why |
|--------|-----|
| `--strict` | Stops the build when something of the robot is not in the header. Without it, `robotik-gen` names it on the console |
| `--namespace left_arm` | The functions are in `robots::left_arm`, not in the namespace of the id. You need it when the id is a word of C++ (`class`), when two ids give one name (`cart-2` and `cart_2`), or when a program includes two robots with one id. The first two cases stop the build with a message |

## 🏢 4. Several robots in one header

With `--cell`, `robotik-gen` writes all the robots of a world. In a `.mk` file:

```makefile
app.GENERATED_HEADERS := generated/TwoArms.hpp
$(eval $(call ROBOTIK_GENERATE_CELL,generated/TwoArms.hpp,worlds/two_arms.world.yaml,--strict))
```

The namespace is `cells::<id of the world>`. `View` has one field per robot, and each field is the view of its robot. In the simulator, one call opens the world ([lesson 13](../examples/13-TwoRobots.cpp)):

```cpp
    auto const [simulation, arms] =
        robotik::require(robotik::simulate<cells::two_arms::View>());
    arms.left.shoulder().moveTo(0.3_rad);
```

The program reads the world file again at its start, for the objects and the physics. Run it from the folder where `robotik-gen` ran, or give an absolute path to `robotik-gen`. The ids of the objects are in `cells::two_arms::objects`.

On real robots, `create` makes the cell, with one driver per robot:

```cpp
    cells::two_arms::Drivers drivers;
    drivers.left = std::make_unique<MyDriver>("/dev/ttyUSB0");
    drivers.right = std::make_unique<MyDriver>("/dev/ttyUSB1");
    robotik::RoboticCell cell;
    auto const arms = robotik::require(
        cells::two_arms::create(cell, std::move(drivers)));
    robotik::require(cell.activate());
```

`create` also puts each robot at its `pose`, fixes a robot on a robot (`attach`), and adds the devices of the `cell:` section. It does not write the `groups` of the cell: `robotik-gen` says it. If `create` fails, the cell may have some of the robots: do not use this cell.

## 📋 What is in the header

| In the world file | In the header |
|-------------------|---------------|
| `home`, `joints` (acceleration, jerk) | Yes. A real robot does not go to `home` at its start: it holds the position that it measures |
| `actuators`: `joint_group`, `motor`, `vacuum`, `speaker`, `mobile_base` | Yes. A mobile base gives one line of numbers per wheel, `reversed` already applied |
| `groups` | Yes, but not a group that names a device of the tool |
| The joints of the model, `aliases` | Yes: a method of `View` each, and a typed handle in `Joints` |
| `sensors` | Yes. A real robot also needs their source |
| A mounted tool (`attach`) | Yes: its links and joints are in the model, with its devices. Not a tool held by another link than its first one, or that has a name of the robot: `robotik-gen` says it |
| `hardware` | Yes: `hardware()` |
| `pose`, a robot on a robot, `cell:` | With `--cell` only |
| `casters`, `physics`, other entities | No: only a simulation uses them |
| The URDF of the robot | Yes, as a text without its shapes. The program reads this text at the start, with the same code as a file |

The numbers are the same as those of the simulation to the last bit. `tests/Cell/TestRobotSource.cpp` sets up three robots twice, from the YAML and from the generated C++, and compares the joints, the poses of the links, the devices and the wheel speeds.

## 🚧 Limits

- The header says what the robot was when you compiled the program. It does not know that somebody changed a wheel. Keep out of it what you measure on each machine, for example the offset of an encoder ([Calibrate a robot](calibrate-a-robot.md)).
- `robotik-gen` runs on the computer that builds. To build for another processor, build it for your computer first, then give it to the second build: `make ROBOTIK_GEN=/path/to/robotik-gen`. Nobody tried this with a real cross compiler yet.
- Behavior trees, GRAFCET files, PDDL domains and missions are still files, read at the start by `librobotik-autonomy` or by the simulation.

## 🔗 See also

- [The libraries and their layers](../architecture/README.md): what `librobotik-runtime` holds.
- [The real-time core](../architecture/14-the-real-time-core.md): what a control period may do. `configure` runs before it, and allocates.
