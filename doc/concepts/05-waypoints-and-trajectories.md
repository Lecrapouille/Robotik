# 📍 Waypoints and trajectories

[⏫ Concepts](README.md)

An operator teaches an arm three positions: above a box, inside the box, then above it again. Each saved target is a waypoint. The ordered list is a trajectory. The trajectory player computes the joint commands between these targets over time.

The [teach pendant](04-teach-pendant.md) and trajectory files use the same data types. A recorded motion can therefore become an input to a scenario without a second description of its targets.

## 📖 A target, a list and a player

| Concept | Describes | In RobotIK |
|---------|-----------|------------|
| Waypoint | One target, with an optional label and duration | `JointWaypoint` or `CartesianWaypoint` |
| Trajectory | An ordered list of targets of one kind | `JointTrajectory` or `CartesianTrajectory` |
| Player | How to produce joint commands over time from that list | `TrajectoryPlayer` |

A trajectory contains data. Creating, loading or converting it does not move the robot. `TeachPendant::record` adds a waypoint to a `JointTrajectory`. `TrajectoryPlayer::play` starts a replay; `update` writes its next joint targets. The runtime must then step to move the simulated or physical robot.

```mermaid
flowchart LR
    Pendant[TeachPendant: record] --> Joint[JointTrajectory]
    Joint --> Data[Trajectory: joint or cartesian]
    Cartesian[CartesianTrajectory] --> Data
    File[x.trajectory.yaml] <-->|load / save| Data
    Data --> Player[TrajectoryPlayer]
    Player -->|joint targets| Robot[Robot]
    Runtime[RobotRuntime: step] -->|runs the robot| Robot
```

The types live in `RobotIK/Robot/Trajectory.hpp`; file loading and saving belong to the Package layer. `Trajectory` is a `std::variant<JointTrajectory, CartesianTrajectory>`: it contains one complete trajectory of either kind. There is no separate `TeachPendant::Waypoint` and no conversion specific to the pendant.

## 🎯 Two ways to specify a target

The choice depends on what the motion must preserve: the robot's posture or the place of its tool.

| | Joint waypoint | Cartesian waypoint |
|--|----------------|--------------------|
| Target | Named joint values in a `JointPosture` | A position and orientation in a `Pose` |
| Example | Turn the wrist to a saved angle | Put the tool above the box |
| Preserves | The specified joint values, which determine the robot's posture | The requested pose of the moved link |
| Requires | Joint names and their values | A reference frame, a moved link and inverse kinematics |

A joint that turns uses an angle in radians; a joint that slides uses a length in metres. A joint waypoint can name only some joints. During replay, an unnamed joint keeps its command from the start of that move. For the first move, this is the current command; for later moves, it is the previous target.

The pendant records the measured values of all joints, rather than their commanded targets. Wait until the robot has reached the desired position before recording it. An arm can place its tool at the same pose with its elbow up or down. The recorded joint values preserve which posture the operator chose.

A cartesian target specifies where a link must be and how it must be oriented. Inverse kinematics (IK) finds joint values that reach that pose; see the [glossary](../reference/glossary.md). A stroke described on a canvas can keep its poses when another robot performs it. That robot must still be able to reach them, with the intended tool frame.

### 🌱 The IK seed

A cartesian waypoint can contain a `seed`: joint values from which the IK solver starts its search. This is a starting posture, unrelated to the random seed of an episode. It helps the solver find a solution near a chosen posture, such as an elbow-up position. It does not guarantee that the solver will converge or preserve that posture.

Without a seed, `toJoint` starts from the previous solution, or the measured joints for the first waypoint. The player starts from the current joint commands and uses the waypoint's seed when supplied.

## 🗺 Where the pose is, and which link moves

A cartesian trajectory needs two frame names with different roles:

| Field | Question it answers | Example |
|-------|---------------------|---------|
| `frame` | Relative to what are the target poses expressed? | `easel.canvas_mount` |
| `tool_frame` | Which link of the robot must reach those poses? | The tool's work frame |

`frame` can name a world entity, an `entity.link`, or a robot id for its base frame. An empty `frame` means the world frame. An empty `tool_frame` selects `Robot::getTool()`, the robot's work frame. See [Tools and frames](03-tools-and-frames.md) for the tool centre point (TCP).

The player and `toJoint` accept cartesian poses in the selected robot's base frame. Their input must have `frame == robot.getId()`. `Mission::requireTrajectory(name, robot_id)` returns a copy with its poses transformed into that base frame. Without `robot_id`, it selects the robot of a cell that has one; with several robots, name it. A joint trajectory needs no frame transformation.

For this transformation, the mission uses the reference entity's described pose and the robot's estimated base pose. It does not read the reference entity's current ground truth. If an easel moves after the world was described, this call does not detect its movement. See [Truth, description and belief](02-worlds-scenarios-experiments.md#-truth-description-and-belief).

## 🛤 The target does not determine the path

Reaching two poses does not say how to move between them. A tool can reach both ends of a painted stroke while following a curve between them. The kind of waypoint and the interpolation rule answer different questions.

| Targets | Interpolation | What happens between targets |
|---------|---------------|------------------------------|
| Joint values | Joint interpolation | All joints move together towards their target values |
| Cartesian poses, `path: joint` (default) | IK at each target, then joint interpolation | The tool can follow a curve |
| Cartesian poses, `path: linear` | A straight position segment and interpolated orientation; IK at each update | The moved link follows the segment if IK continues to converge |

Industrial robots name the two moves **MoveJ** (joint move: the second and third rows) and **MoveL** (linear move: the last row). A usual program uses MoveJ to go from one place to another, and MoveL for the last centimetres near an object. See [Joint and linear moves](06-joint-and-linear-moves.md).

A cartesian trajectory with `path: joint` still has cartesian targets. The `path` setting changes the movement between targets, rather than their representation.

For joint interpolation, the player uses a degree-five polynomial (a quintic). The commanded speed and acceleration are zero at both ends of each move. All joints finish together, and the commanded motion stops at every waypoint. This is not continuous motion through the whole list: there is no [blending](../reference/glossary.md#-robot) around corners.

For linear interpolation, the position follows the segment with the same smooth time law. The orientation interpolates between the endpoint rotations along the shorter turn. Reachable endpoints do not guarantee a reachable segment. The player plans the whole line before the move starts: the IK at each millimetre, each answer starting from the one before. If a point is out of reach, too close to a singular posture, or makes the arm jump to another posture, the replay stops before the arm moves and reports why. Where a joint would go too fast, the whole line is slowed down.

Neither mode checks collisions. A valid joint movement or IK solution can still make the robot hit an object.

## ⏱ A duration belongs to the target being approached

A waypoint's `duration` is the time allowed for the move to that waypoint. It is neither a pause at the target nor a timestamp from the start of the trajectory.

For example, the three targets can specify:

| Target | Duration | Move described |
|--------|----------|----------------|
| Above the box | 2 s | Current commands → above the box |
| Inside the box | 1 s | Above the box → inside the box |
| Above the box again | 1 s | Inside the box → above the box |

The player generates four seconds of motion, then ends the replay. It does not wait for measured tracking error to fall below a tolerance. A robot that follows its targets slowly can still be moving when the replay ends.

If a duration is supplied, the player uses it, with a minimum of 0.05 s. It does not lengthen that requested duration to enforce the joint speed limits.

Without a duration, it estimates the time from the joint displacement and the URDF speed limits. A quintic has a peak speed of 1.875 times its mean speed; the estimate includes this factor. The minimum remains 0.05 s. If no joint has a usable speed limit, the default is 2 s. For a linear cartesian move, this endpoint estimate does not bound joint speeds at every intermediate pose.

Timing belongs to the player rather than the stored targets. The same trajectory without durations can therefore receive different timings on robots with different joint speed limits.

## 🔁 Converting the targets

The conversions compute new data without changing the robot's joint commands or measurements. Both return a `Result`; invalid joint names, joint kinds or links produce an error.

| Function | Result | Preserves |
|----------|--------|-----------|
| `toCartesian(robot, joints, link)` | The pose of a selected link at each joint waypoint, using forward kinematics | Labels, durations and the completed joint posture as each pose's seed |
| `toJoint(robot, poses)` | Joint values found by IK for each pose in the robot base frame | Labels and durations |

For `toCartesian`, a partial joint posture inherits omitted values from the previous point. The first point inherits them from the measured joints. The returned poses have `frame` set to the robot id.

The stored seeds help `toJoint` recover a taught posture after conversion to cartesian targets. The test `Trajectory.CartesianAndBackKeepsTheTaughtShape` checks this behaviour on the test arm. IK can still fail; an error identifies the first waypoint that it cannot solve.

Conversions preserve targets, not the movement between them. Converting a linear cartesian trajectory to joint targets removes its straight-line interpolation rule. Replaying the result can reach the same endpoint poses along a different path.

## 🔄 One description from recording to a scenario

```mermaid
sequenceDiagram
    participant Op as Operator
    participant TP as TeachPendant
    participant Host as Simulator / application
    participant File as x.trajectory.yaml
    participant M as Mission
    participant P as TrajectoryPlayer
    participant R as RobotRuntime
    Op->>TP: record(robot, "above")
    Note over TP: save measured joints in a JointWaypoint
    Host->>File: saveTrajectory(file, pendant.getTrajectory())
    Note over File: scenario names the file under trajectories
    File->>M: scenario loader supplies the trajectory
    Host->>M: requireTrajectory("taught")
    M-->>Host: Trajectory
    Host->>P: play(robot, trajectory, false)
    loop each step while playing
        Host->>P: update(robot, dt)
        Note over P: write the next joint targets
        Host->>R: step(dt)
    end
```

The simulator's Teach Pendant panel saves the recorded trajectory with `saveTrajectory`. A relative save path starts from the simulator's current working directory. The scenario refers to a file inside its plugin package; saving elsewhere does not add it to that package. File keys and package paths are defined in [Trajectories](../reference/04-scenario-file.md#-trajectories).

Loading a trajectory makes it available by name. It does not select a robot or schedule its execution. A mission needs code that consumes it and commands the robot through the skill system.

## 🚧 Execution limits

`TrajectoryPlayer` writes joint targets directly and does not reserve scheduler resources. During manual replay, suspend the mission so that its controller does not write competing targets. There is no built-in skill that plays every form of `Trajectory` yet.

`play` and `goTo` return `false` if they cannot start. An error during replay also clears `isPlaying()`. Read `getError()` to distinguish a failed replay from normal completion.

The simulator can save taught trajectories, but cannot yet load a trajectory file into the pendant. The C++ loader and player can use saved files independently of that panel.
