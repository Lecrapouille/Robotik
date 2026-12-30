# ⏰ Time

[⏫ Architecture](README.md)

A clock seems a simple thing. But a simulation and a real robot do not get their time from the same place, and a robot program must work with both.

## 🎬 In a simulation, RobotIK commands the time

In a simulation, RobotIK asks the world for a step of `dt` (for example 10 ms), and the world waits for the next request. Nothing moves between two steps. This is why a run can be played again exactly: the same seed gives the same run, on your computer, in CI and in reinforcement learning (RL).

## 🤖 On a robot, the world commands the time

On hardware, RobotIK cannot ask a motor to wait. The time moves alone. A program that only adds the asked `dt` to its clock goes wrong: a loop at 100 Hz that is late still counts 10 ms per step, and its clock moves away from the real time.

## 📍 One place to read the time

A robot reads its time in one place in both cases: `RobotBackend::time()`, after each step.

- MuJoCo gives its simulated time: the sum of its physics steps.
- A hardware backend gives the time of its last reading. When the robot gives no time in its API (MicroDuck, for example), the backend marks each reading with the clock of the computer (`std::chrono::steady_clock`) when the reading arrives.
- A backend without a clock (Pinocchio alone, the tests) gives nothing. The robot then adds the asked `dt`.

## 🕰 One clock per team

A team shares one clock across all its robots and decisions ([Clock.hpp](../../include/RobotIK/Hal/Clock.hpp)). By default, a `SimulatedClock` follows the time reported by the team after each step. A program can supply a `SteadyClock` through `RoboticCell::useClock` to measure elapsed time on the computer.

The clock is different from the pace. The host only chooses how fast the steps follow each other (`Hal/Pacer.hpp`): as fast as possible in CI, real time in the simulator window, the rhythm of the bus on hardware. A faster pace does not change what happens in the run.

## ⏩ What the decisions receive

`Mission::update` gives the decision side (tree, plan, scheduler, skills) the time measured since its last turn, in `RobotContext::dt`. In a simulation it is the asked `dt`. On hardware, a late step shows as a longer `dt`. When the clock did not move, the decision side does not run, and `diagnostics().stalled_steps` counts it.

The trees read the same clock: `Timeout`, `Delay`, `Wait` and `Cooldown` use the clock that `Mission` gives them. A `PlanExecutor` without a clock reads the time of the last context it received, never the wall clock.

## 📸 A measure keeps the time it was taken

A camera image can arrive late. A measure keeps the time of its capture, not the time of the step that reads it. `Measurement::stamp` is this capture time. A `LatencyBuffer` delivers a reading later with the same stamp, and a detection gives its stamp to the belief it updates. So `perception.max_age` measures the true age of a belief.

## 🚧 Limits

The search of the planner is the only use of the wall clock left in a run. Its timeout is a safety net: a plan found before it does not depend on it. A search that the timeout stops ends `TimedOut`, and the failure says that the result depends on the speed of the machine, so a CI does not trust it.
