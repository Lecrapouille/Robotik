# ⏲ The real-time core

[⏫ Architecture](README.md)

A train timetable is useful only if the trains are on time every day. A train that is fast on average but sometimes one hour late is worse than a slower train that is never late. A robot control loop is the same. It must finish its work before the next control period starts, at every period, even on a bad day. This page explains what this asks of the code, what RobotIK does for it today, and what is still missing.

## ⏱ What "real time" means here

A **real-time** program is not a fast program. It is a program whose worst case is known and short enough. A joint loop at 1 kHz has 1 ms per period. If one period takes 3 ms, the motors keep the old command for 2 ms: the arm shakes, or a walking robot falls.

The average time hides the problem. What matters is the slowest period in hours of running. Three things in ordinary C++ make the slowest period long and hard to predict:

| Cause | Why it is slow sometimes | Example in C++ |
|-------|--------------------------|----------------|
| Memory allocation | the allocator may search a free block, take a lock shared with other threads, or ask the system for new pages | `new`, `std::vector::push_back` past its capacity, `std::string` built from text, `std::function` that stores a large lambda |
| Search by name | the time grows with the number of names and the length of the text | `robot.requireLink("tool0")` at every step |
| Exception thrown | building the exception allocates, and unwinding the stack takes a time nobody can bound | `throw std::invalid_argument("...")` in the loop |

A real robot adds other causes: a page of memory that is not yet loaded, a thread of lower priority that holds a lock, a busy bus. These belong to the operating system and to the driver ([Limits](#-limits)).

RobotIK does not try to make every part real time. A PDDL planner or a language model can take a second to answer, and that is fine: they decide what to do, not how to drive a motor at this instant. Only the part that runs at every control period must be real time.

| Part | Usual rate | Must be real time? |
|------|------------|--------------------|
| joint loops, commands to the motors, measures | 100 to 2000 Hz | yes |
| sensors, planned moves, inverse kinematics in a skill | 10 to 1000 Hz | yes, when they run in the step |
| behavior tree, skills, beliefs | 10 to 100 Hz | not yet: they run in the same step today |
| planner, dialog, language model | on demand | no |

## 🔁 The life of a robot: allocate first, then run

The main idea is to do every slow thing **before** the robot runs. `RobotRuntime` (one robot) and `RoboticCell` (several robots) have stages:

```mermaid
stateDiagram-v2
    [*] --> CONFIGURED: constructor reads the URDF
    CONFIGURED --> PREPARED: prepare()
    PREPARED --> ACTIVE: activate()
    ACTIVE --> PREPARED: deactivate()
    PREPARED --> CONFIGURED: cleanup()
    ACTIVE --> ACTIVE: step(dt)
```

In `CONFIGURED`, the program adds the sensors, the actuators and the backend. Everything may allocate, and a mistake throws: this is the time to fail. `prepare()` reserves the memory of the cycle: the list of actuators that a lost link fails, the buffers of the motion meter, the delay line of each sensor. Each sensor also finds its link once and keeps a handle. After `prepare()`, adding a device throws `std::logic_error`, because a new device would need new memory. `activate()` allows the steps. `deactivate()` puts every actuator in its safe state and keeps the memory. `cleanup()` gives the memory back.

The promise is written in the contract of [RobotRuntime.hpp](../../include/RobotIK/Robot/RobotRuntime.hpp): after `activate()`, a step allocates nothing, even when the backend loses the link and gets it back. A `step` never activates the runtime: before `activate()`, or after `deactivate()`, it moves nothing and returns `StepStatus::NOT_ACTIVE`. A stop asked by the program is not undone by the next step of the loop. `RobotScene::step`, which is for simulations, activates its runtime at the first step.

## 🧰 The rules that make a step predictable

Each rule below answers one cause of the table above. The same rules apply to new code: [AGENTS.md](../../AGENTS.md) repeats them for the contributors.

Find by name once, then use a handle. A name is for people and files. Code that runs at every step keeps a handle found during the configuration: `JointId`, `Revolute`, `LinkRef`, `ResourceId`, a frame index for the kinematics. A handle is an integer: the lookup costs nothing ([Fast data](13-fast-data.md)).

The caller gives the memory of the result. A function in the cycle does not return a new container. `Kinematics::solveIK(frame, target, seed, solution, goal)` writes the joint values in a `std::span<double>` that the caller reserved, and returns `bool`. Its working memory (the data of Pinocchio, the Jacobian, the matrices) is reserved when the model is built. The version that takes a frame name and returns `std::optional<std::vector<double>>` still exists for tools and tests, outside the cycle.

Fixed memory for streams of data. A sensor with a latency keeps its readings in a ring of fixed size (`LatencyBuffer`), sized by `prepare()` from the latency and the rate. When it is full, it drops the oldest reading and counts it (`countDropped`) instead of growing. A new reading is written into the slot of an old one: the array of a range scan is never copied.

Report, do not throw. `RobotRuntime::step` and `RoboticCell::step` return a `StepStatus` (`OK`, `UNHEALTHY`, `INVALID_PERIOD`). A lost link is reported by the driver in `health()`, never by an exception in `write` or `read`. The runtime then fails the actuator resources, so the actuators go to their safe state and the skills see a fault ([Backends](07-backends.md#-the-contract-of-a-backend)). The reason of the driver is a `char const*` that the driver owns: the runtime copies the health at every step, and a copy of a pointer never allocates, also during a long failure.

The functions of the cycle are `noexcept`: the `write`, `read`, `time` and `health` of a backend, the `advance` of a physics, the `sample` of a sensor, the `disable` of an actuator, the `now` of a clock. A plugin that overrides one of them writes `noexcept` too, or the compiler refuses it. An exception there stops the program at once (`std::terminate`), which is the right end for a bug in a motor loop.

## 🥁 The motors in their own thread

A cook reads the recipe, thinks, answers a question. Meanwhile, somebody stirs the sauce and does not stop when the cook thinks. In a robot, the mission is the cook and the motors are the sauce: a decision may take 200 ms, a motor needs a command each millisecond.

In a simulation, nothing changes: the mission, the physics and the motors stay in one thread and on one clock, so a run is the same each time. On a real robot, `ThreadedBackend` puts the driver in a thread of its own:

```cpp
arm.connect(std::make_unique<robotik::ThreadedBackend>(
    arm->robot().joints(),
    std::make_unique<MyDriver>("can0"),
    robotik::ThreadedBackend::Settings{ .period = 0.001_s,
                                    .patience = 0.1_s,
                                    .on_start = [] { useRealTimePriority(); } }));
```

The mission does not change: `ThreadedBackend` is a backend around the driver. At each step, the mission leaves its last commands and takes the last measures. The motor thread does the same on its side. There is no lock between them: each side has its own copy of the values, and a third copy is on the table (`LatestValue`). So the motor thread never waits for the mission.

```mermaid
sequenceDiagram
    participant M as mission (10 ms, may be late)
    participant T as motor thread (1 ms)
    participant D as driver
    M->>T: last commands
    loop each period
        T->>T: move the references, run the joint loops
        T->>D: write
        D->>T: read
    end
    T->>M: last measures
```

When the mission is late, the motors still get a command at each period. A planned move goes a little further, then brakes under the limits of the joint. A joint in position mode holds its target. After `patience`, a wheel stops and a push ends: nobody decides any more. This is no emergency stop: the drives and the safety controller of the robot keep that job.

### 🧵 One thread per rhythm

The motors are not the only fast part of a robot. An IMU gives 400 readings per second, and a balance filter wants each of them. The mechanics of the thread are the same: start, wait for the next instant, count what is late, stop. They are in `PeriodicThread`, which knows neither the joints nor the driver. `ThreadedBackend` uses it, and the driver of an IMU can too:

```cpp
robotik::PeriodicThread thread;
thread.start({ .period = 0.0025_s },
             [&](robotik::Seconds p_elapsed) noexcept
             {
                 imu.read();
                 filter.predict(imu, p_elapsed);
             });
```

Make one thread per rhythm, not one per device. Two parts that share a bus, or that must keep an order, go in the same work, one line after the other. `countLate()` and `worstDelay()` say how regular the thread is. The priority and the processor come from the operating system: set them in `on_start`.

RobotIK has no class that owns all the threads of a robot. No robot of the repository needs one yet, and a program with two or three threads starts them itself.

## 🚫 Errors without exceptions

A hard real-time program is often compiled without exceptions (`-fno-exceptions`). The simulator and the tests keep them: a test checks that a mistake throws, and the plugin border turns an exception into an error code. The robot library must work in both programs, so its source files never throw. Each error has one of three forms:

| Error | Example | Form |
|-------|---------|------|
| A problem of the robot | the link to the motors is lost | a status (`StepStatus`, `health`) |
| A device that does not fit the robot | a sensor names a link the robot does not have | a `Result` (`Actuator::bind`, `Sensor::prepare`), raised by `prepare()` |
| A mistake in the calling code | a joint name written wrong in C++, a device added after `activate()` | `robotik::raise`, from an `inline` function of a header |

The third form is the subtle one. [Raise.hpp](../../include/RobotIK/Common/Raise.hpp) throws when the code that calls it has exceptions, and writes the message and stops the program when it has none. A check that calls `raise` is an `inline` function of a header (`JointSet::requireRevolute`, `RobotRuntime::connect`, `RoboticCell::addRobot`), so it is compiled in the code of the caller, and the caller decides. The source files of rt look up with `find*` and return a status.

`make check-no-exceptions` ([check_no_exceptions.py](../../tests/scripts/check_no_exceptions.py)) compiles every source file of rt, and every public header of rt alone, with `-fno-exceptions`, and refuses a source file that calls `raise`. Three files are still excluded: `Kinematics.cpp` (Pinocchio throws in its headers), `RuckigLaw.cpp` (Ruckig too), and `RobotModelFile.cpp` (an URDF that cannot be read throws).

Call back without hidden memory. The joint loops are called through a function pointer and a `void*` (`RobotIo::Control`), not a `std::function`. `Signal` and `std::function` are for events outside the cycle (a skill ends, a plugin is loaded).

Reading and writing are two moments. A step is `secure`, `write`, the physics (if any), `read`, `sense`. On hardware, `write` and `read` are two exchanges on the bus; in simulation, the physics advances between them. The same order works for both, and `ThreadedBackend` keeps it in its own thread.

## 🧪 How it is checked

`make rt-witness` ([check_rt_witness.py](../../tests/scripts/check_rt_witness.py)) builds a small program, the **witness**, that is what a motor program needs and nothing more: a team of one arm, an IMU with 20 ms of latency, a range scanner of 8 beams, a fake driver that loses the link for 10 steps in each 100, with a reason longer than the small buffer of a `std::string`, a planned move and an inverse kinematics search at each of 1000 steps. A second arm replays three waypoints in a loop with a `TrajectoryPlayer` for 5000 steps. The script compiles it with the include folders of rt only, links it with `librobotik-runtime` alone, then runs it. The witness replaces `malloc` and counts the calls made after `activate()`:

```text
== Link with librobotik-runtime alone: ok
== Run: exit 0
   allocations in 1000 steps: 0 without sensors (a move played, 1000 inverse kinematics solved), 0 with an IMU and a range scanner; 0 in 5000 steps replaying a trajectory in a loop (9 moves switched)
== Mission linked with librobotik-autonomy and librobotik-runtime alone: ok
   mission on a robot without physics: Raise succeeded at 1.37 s
```

The second program links a `Mission` with `librobotik-autonomy` and `librobotik-runtime`, and runs the skill `Raise` on a robot without physics. It proves that a mission does not need the simulation. A third program counts the allocations of a learning environment driven by an agent (`SimulationEnvironment`, `Agent`): an agent writes its command into the memory of the caller, and the 3D world of Compages keeps the memory of its updates, so a step allocates nothing. [Documentation tools](../tools/README.md#-check-the-build) explains each step of the script.

## 🚧 Limits

- The witness measures allocations, not time. No test measures the duration of a step or the missed deadlines on a real computer.
- `make rt-witness` prints a report, and fails when a check fails; the CI runs it on Linux. Its counter is in the witness program, not yet in a GoogleTest guard.
- The moves `Home`, `MoveJoint`, `MoveJoints` and `MoveTCP` allocate nothing from their first tick: the scheduler prepares them when they are added (`Skill::prepare`), and `JointMover` uses the same memory for each move. `MoveLinear` starts where the robot is, and its line takes much longer to calculate than a period. On a real robot, no step does it: the mission makes one `LinePlanner` per robot, and gives it to the skills (`RobotContext::planner`). Its thread has its own copy of the model, and the two sides exchange with `LatestValue`, so the control loop never waits nor allocates. A program that knows where the line starts can call `MoveLinearSkill::plan(robot, start)` before the movement; the run fails with `not_at_start` if the arm is elsewhere. In a simulation there is no planner, and the first tick calculates the line: a second thread would give a run that changes each time. `make rt-witness` prints the longest tick of each move.
- The scheduler keeps a trace of all the runs, for the report of a simulation. This trace grows. On a robot in service, call `mission.skills().limitTrace(1000)` after the last `add`: the scheduler keeps the last phases (a new one takes the place of the oldest one that has ended, so the work is the same at each start), and a run then allocates nothing when it starts, ends, is cancelled, is stopped by another one or loses its motor. A skill that fails with a message still allocates this message.
- The behavior tree, the skills and the planner run in the same thread and the same step as the motors. A slow plan delays the step, unless `planner.background` moves the search to its own thread. `controller.decision_period` already gives the two sides their own rates: the skills and the robots move at each step, the decisions tick at their period (`MissionSpec::controller.decision_period`), on one thread and one clock, so a simulation stays the same from one run to the next. On a real robot, `ThreadedBackend` keeps the motors at their own rate; the decisions and the skills stay together in the thread of the mission. The detectors of the cameras already run outside the step of the robots: a camera callback only notes the picture, and `Mission::update` gives it to the perception after the move.
- No test asks for a maximum delay of `PeriodicThread`: a shared computer is late whenever it wants. Measure it on the computer of the robot.
- `ThreadedBackend` drives the joints only. The IMU, the range scanners and the force sensors are still read in the thread of the mission, at each step.
- `LatestValue` keeps the last value and drops the others. That is right for a command or a joint position. It is wrong for readings that a filter must all add up: they need a queue, which does not exist yet.
- A planned move reaches the motors one step of the mission later: the motor thread goes from one reference to the next one.
- A camera allocates its image at the first capture and when the size changes. A camera is not a sensor of the fast loop.
- A simulated range scanner calls a `std::function` (`setObstacleQuery`) to see the objects of the 3D scene. It does not allocate, but it is a hook of the simulation inside a sensor of rt.
- librobotik-runtime is not compiled with `-fno-exceptions` yet: three files wait (see above). A write refused by the resource manager, inside the cycle, calls `raise`: without exceptions, it stops the program instead of returning a status.
- Linux settings for real time (`PREEMPT_RT`, `SCHED_FIFO`, `mlockall`) are not part of RobotIK yet.

## 🔗 Next

[Source layout](15-source-layout.md): in which folder is each class.
