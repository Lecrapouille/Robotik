# 🕹 `TeachPendant` and `TrajectoryPlayer`

[⏫ API reference](README.md)

Headers: `RobotIK/Robot/TeachPendant.hpp`, `RobotIK/Robot/TrajectoryPlayer.hpp` and `RobotIK/Robot/Trajectory.hpp`. The teach pendant moves the robot by small steps (jog) and saves positions (waypoints) in a `JointTrajectory`. The trajectory player replays any `Trajectory`: a taught one, or one read from a file. The words are explained in [The teach pendant](../../concepts/04-teach-pendant.md) and [Waypoints and trajectories](../../concepts/05-waypoints-and-trajectories.md). Both classes write joint targets only; the arm moves when the runtime steps.

```cpp
robotik::TeachPendant pendant;
pendant.jogTool(robot, { 0.0_m, 0.0_m, 0.01_m }, robotik::Vector3rad::ZERO);
pendant.record(robot, "above", 2.0_s);
robotik::TrajectoryPlayer player;
robotik::require(player.play(robot, pendant.trajectory(), true));
while (player.isPlaying())
{
    player.update(robot, dt);   // next targets of the move
    runtime.step(dt);           // the physics moves the arm
}
```

```mermaid
classDiagram
    direction LR
    class TeachPendant {
        +jogJoint(robot, joint, delta)
        +jogTool(robot, translation, rotation)
        +record(robot, label, duration)
        +trajectory() JointTrajectory
    }
    class TrajectoryPlayer {
        +play(robot, trajectory, loop)
        +goTo(robot, trajectory, index)
        +update(robot, dt)
        +stop(robot)
    }
    class JointTrajectory {
        +waypoints JointWaypoint[]
    }
    class CartesianTrajectory {
        +frame
        +tool_frame
        +path Joint or Linear
        +waypoints CartesianWaypoint[]
    }
    TeachPendant *-- JointTrajectory : records
    TrajectoryPlayer ..> JointTrajectory : replays
    TrajectoryPlayer ..> CartesianTrajectory : replays
    JointTrajectory ..> CartesianTrajectory : toCartesian
    CartesianTrajectory ..> JointTrajectory : toJoint
```

## 🕹 `TeachPendant`

| Method | Does |
|--------|------|
| `jogJoint(robot, Revolute, Radians)`, `jogJoint(robot, Prismatic, Length)` | One joint by a small step, inside its limits |
| `jogTool(robot, translation, rotation)` | The chosen link by a small step along the axes of the base (inverse kinematics) |
| `record(robot, label, duration)` | Saves the measured value of every joint as a `JointWaypoint`; no duration: computed at the replay. Returns the index |
| `erase(index)`, `clear()` | Removes waypoints |
| `setFrame(name)`, `frame(robot)` | The link that `jogTool` moves; empty is the tool |
| `jogAxes(robot)`, `jogGoal(robot, rotation)` | Which of the six directions can move now; what the IK must keep |
| `trajectory()` | The saved positions, a `JointTrajectory` |
| `error()` | Why the last command failed |

## ▶ `TrajectoryPlayer`

| Method | Does |
|--------|------|
| `play(robot, trajectory, loop)` | Plans the moves through all the waypoints, in order, and starts the first; `loop` is false by default. A failed `Result` says why not |
| `goTo(robot, trajectory, index)` | The same for one waypoint |
| `update(robot, dt)` | Gives the motors the targets of this step; call it at each step while `isPlaying()` |
| `stop(robot)` | Stops a replay where the arm is |
| `isPlaying()`, `targetIndex()` | State of the replay |
| `MIN_DURATION`, `DEFAULT_DURATION` | 0.05 s, the shortest move; 2 s, a move without duration when no joint has a speed limit |

`play` and `goTo` find the joints and the link once and refuse a trajectory that does not fit the robot: a joint it does not have, or poses that are not in its base frame. A linear move that the IK cannot follow is refused before the robot moves.

## 🔁 Free functions (`Trajectory.hpp`, Package for the files)

| Function | Does |
|----------|------|
| `toCartesian(robot, joints, link)` | The pose of the link at each joint waypoint; the postures become the seeds |
| `toJoint(robot, poses)` | The joint values at each pose (IK from the seeds); `Result` |
| `toPoses(cartesian)`, `countWaypoints(trajectory)`, `measurePosture(robot)` | The list of poses; the number of waypoints; the measured value of every joint |
| `loadTrajectory(file, world)`, `saveTrajectory(file, trajectory)` | Read and write a `x.trajectory.yaml` file (`RobotIK/Simulation/Scenario/Trajectory.hpp`) |

Pause the mission of the scenario before you jog: it writes its own targets at each step. Stop a replay before a jog, or the player writes other targets at the next step.
