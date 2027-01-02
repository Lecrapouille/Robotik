# 📁 Robot/Motion

[⏫ Robot](../README.md)

A control loop runs at 1 kHz and must not search, solve or allocate. Computing a smooth move does all three. So a move is planned once, before the robot moves, into a table of positions, speeds and accelerations at a fixed time step. At each control period, a player only reads that table. A planning failure therefore arrives before the robot moves, never in the middle.

The time law (the speed along the path) starts slowly, speeds up and stops without a jolt, under the largest speed, acceleration and jerk of each joint. Only the private code in `src/runtime/Robot/Motion/Ruckig/` includes the Ruckig library.

![UML class diagram of Robot/Motion: planJointMove and planLinearMove read MotionLimits and fill a Motion; sample gives a MotionState; MotionPlayer owns a Motion and writes the targets of a JointSet; MotionMonitor reads the JointSet.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [MotionPlanning.hpp](MotionPlanning.hpp) | `planJointMove`, `planLinearMove`: plan a move and return a `Result<Motion>` |
| [MotionLimits.hpp](MotionLimits.hpp) | the largest speed, acceleration and jerk of each joint, and a speed scale from 0 to 1 |
| [Motion.hpp](Motion.hpp) | the table of a planned move, and `sample(motion, t)` that reads one `MotionState` |
| [MotionPlayer.hpp](MotionPlayer.hpp) | plays a `Motion` on the joints, one control step at a time |
| [JointMover.hpp](JointMover.hpp) | joint moves of the same joints, again and again, without a table nor a new allocation: the skills use it |
| [LinePlanner.hpp](LinePlanner.hpp) | calculates a straight line in another thread while the robot runs, for a goal that is known only then |
| [Servo.hpp](Servo.hpp) | `servoTool`: the tool to a target that the skill computes at each step; `minimumJerk`: a smooth progress |
| [MotionMonitor.hpp](MotionMonitor.hpp) | measures acceleration, jerk and the error to the reference, with their largest values |

## ⏱ When each part runs

| Part | When | Allocates |
|------|------|-----------|
| `planJointMove`, `planLinearMove` | before the move, outside the cycle | yes |
| `MotionPlayer::update` | at each control period | no |
| `LinePlanner::ask`, `poll`, `takeLine` | in the cycle, on a real robot | no; its thread does |
| `JointMover::prepare` | once, before the first move | yes |
| `JointMover::start`, `update`, `stop` | in the cycle | no, except the text of a refusal |
| `MotionMonitor::update` | at each control period | no, after `reserve` |

The mission publishes the values of the meter as metrics (`motion.<robot>.max_acceleration`...), so a scenario can test how smooth a move was.

## 🔗 See also

- [Joint and linear moves](../../../../doc/concepts/06-joint-and-linear-moves.md)
- [The real-time core](../../../../doc/architecture/14-the-real-time-core.md)
- [Size the motors of an arm](../../../../doc/guides/size-arm-motors.md)
