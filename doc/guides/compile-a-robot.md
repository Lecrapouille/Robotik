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

```text
grid_mecanum.world.yaml: sensor floor_camera is not generated, add it in the program
```

`--robot` is not needed when the world has one robot. If your robot uses an asset pack of a plugin, add its folder with `--assets`. The world file must be in a package, a folder with a `plugin.yaml`, as for a simulation.

The header holds the model of the robot, `robots::base::URDF`, the function `robots::base::configure`, and the handles of the joints (`Joints` and `bind`, [see below](#-find-the-joints)). The model is the URDF without its visual and collision shapes: the program computes where the links are, it draws nothing. The function describes the robot as data, then gives it to `robotik::configure`, the function that the simulator calls with what it read in the YAML:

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

`examples/24-CompiledRobot.cpp` is a complete program. This is its main part:

```cpp
    robotik::RoboticCell team;
    robotik::RobotRuntime& robot = team.addRobot(
        robots::base::ID, robotik::Urdf{ robots::base::URDF });
    if (robotik::Result<void> const done = robots::base::configure(robot); !done)
    {
        std::fprintf(stderr, "%s\n", done.error().c_str());
        return EXIT_FAILURE;
    }
    robot.connect(std::make_unique<NoMotor>());
    robotik::require(team.activate());
```

### 🔎 Find the joints

The header also holds one typed handle for each joint of the model:

```cpp
struct Joints
{
    robotik::Revolute front_left_joint;
    robotik::Revolute front_right_joint;
    robotik::Revolute rear_left_joint;
    robotik::Revolute rear_right_joint;
};
```

A joint that turns gives a `Revolute`, a joint that slides a `Prismatic`. `bind` fills the structure. Call it once, before the robot moves:

```cpp
    robotik::Result<robots::base::Joints> const bound =
        robots::base::bind(robot.robot().joints());
    if (!bound)
    {
        std::fprintf(stderr, "%s\n", bound.error().c_str());
        return EXIT_FAILURE;
    }
    robots::base::Joints const& wheels = bound.value();
```

The loop then uses `wheels.front_left_joint`. It contains no name and makes no search. A spelling mistake or a wrong unit does not compile, and your editor proposes the names. If the robot does not have these joints, `bind` names all those that are missing or of the other kind.

`bind` takes the joints of any robot, so the same code works on the simulated robot: `robots::base::bind(simulation->cell().robot().joints())`.

A name that C++ does not accept changes: `left-wheel` becomes `left_wheel`, and a word of C++ gets a `_` at its end.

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

Two lines in the `.mk` file of your program generate the header before the compiler needs it. They generate it again when one of the files that this robot comes from changes: the world file, its robot files wherever they are, its URDF, their `pack.yaml`. `robotik-gen` writes this list beside the header (`robots/Base.d`), as a compiler does for a source:

```makefile
app.GENERATED_HEADERS := robots/Base.hpp
$(eval $(call ROBOTIK_GENERATE,robots/Base.hpp,worlds/base.world.yaml,base))
```

A mistake in the YAML now stops the build. Here `max_speed` has a wrong spelling:

```text
robotik-gen: world 'generated', entity 'cart-2', actuator 'drive': unknown key 'max_sped' (did you mean 'max_speed'?)
```

The fourth argument of `ROBOTIK_GENERATE` gives other options:

| Option | Why |
|--------|-----|
| `--strict` | A robot with a sensor or a tool stops the build, since the header does not have them. Without it, `robotik-gen` names them on the console |
| `--namespace left_arm` | The functions are in `robots::left_arm`, not in the namespace of the id. You need it when the id is a word of C++ (`class`), when two ids give one name (`cart-2` and `cart_2`), or when a program includes two robots with one id. The first two cases stop the build with a message |

## 📋 What is in the header

| In the world file | In the header |
|-------------------|---------------|
| `home`, `joints` (acceleration, jerk) | Yes. A real robot does not go to `home` at its start: it holds the position that it measures |
| `actuators`: `joint_group`, `motor`, `vacuum`, `speaker`, `mobile_base` | Yes. A mobile base gives one line of numbers per wheel, `reversed` already applied |
| `groups` | Yes, but not a group that names a device of the tool |
| The joints of the model | Yes: `Joints`, one typed handle each, and `bind` |
| `sensors`, a mounted tool | No: `robotik-gen` names them on the console and at the top of the header. A real camera has a driver, not a field of view |
| `pose`, `casters`, `physics`, other entities | No: only a simulation uses them |
| The URDF of the robot | Yes, as a text without its shapes. The program reads this text at the start, with the same code as a file |

The numbers are the same as those of the simulation to the last bit. `tests/Cell/TestRobotSource.cpp` sets up three robots twice, from the YAML and from the generated C++, and compares the joints, the poses of the links, the devices and the wheel speeds.

## 🚧 Limits

- The header says what the robot was when you compiled the program. It does not know that somebody changed a wheel. Keep out of it what you measure on each machine, for example the offset of an encoder ([Calibrate a robot](calibrate-a-robot.md)).
- `robotik-gen` runs on the computer that builds. To build for another processor, build it for your computer first, then give it to the second build: `make ROBOTIK_GEN=/path/to/robotik-gen`. Nobody tried this with a real cross compiler yet.
- Behavior trees, GRAFCET files, PDDL domains and missions are still files, read at the start by `librobotik-autonomy` or by the simulation.

## 🔗 See also

- [The libraries and their layers](../architecture/README.md): what `librobotik-runtime` holds.
- [The real-time core](../architecture/14-the-real-time-core.md): what a control period may do. `configure` runs before it, and allocates.
