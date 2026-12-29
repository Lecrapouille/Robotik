# 🦾 runtime

[⏫ The four libraries](../README.md)

A robot in service runs one program for months. It must not carry a physics engine, a 3D world or a YAML reader that it never uses. `librobotik-runtime` holds only what drives the robot: its joints, its sensors, its actuators and its moves.

![UML package diagram of src/runtime: Robot uses Mobility, Motion and Sensors; Kinematics.cpp alone includes Pinocchio, RobotModelFile.cpp alone pugixml, RuckigLaw.cpp alone Ruckig.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../doc/README.md#-read-the-diagrams).

## 📄 Folders

| Folder | Public headers | What the code here adds |
|--------|----------------|-------------------------|
| `Common/` | [Common](../../include/RobotIK/Common/README.md) | the reader of conditions, the text of the messages (`Text.hpp`), the differences between systems (`Os.cpp`) |
| `Robot/` | [Robot](../../include/RobotIK/Robot/README.md) | the control cycle, the kinematics with Pinocchio, the URDF reader |
| `Robot/Motion/` | [Motion](../../include/RobotIK/Robot/Motion/README.md) | the planned moves; the two time laws (`TimeLaw.hpp`): Ruckig, and a quintic curve without a library |
| `Robot/Mobility/` | [MobileBase.hpp](../../include/RobotIK/Robot/Mobility/MobileBase.hpp) | the wheels of a mobile base, its odometry, the arm that moves with it |
| `Robot/Sensors/` | [Sensors](../../include/RobotIK/Robot/Sensors/README.md) | when each sensor samples, and with which noise |

[Hal](../../include/RobotIK/Hal/README.md) has no source file: its headers are interfaces, and a backend implements them.

## 🧭 Rules

- No `throw`, no `try` and no call to `raise` in a `.cpp` file of this folder: `make check-no-exceptions` compiles them without exceptions.
- No memory allocation in the control cycle, after `activate`: `make rt-witness` counts them.
- One file includes each third-party library. To replace Ruckig, change `RuckigLaw.cpp`.

## 🔗 See also

- [The real-time core](../../doc/architecture/14-the-real-time-core.md)
- [The robot](../../doc/architecture/05-the-robot.md)
- [Compile a robot into its program](../../doc/guides/compile-a-robot.md)
