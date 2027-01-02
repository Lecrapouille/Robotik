# 🦾 Joint and linear moves

[⏫ Concepts](README.md)

An arm must go from above a box to a cube on the table. Two questions have separate answers. Where does the tool pass on its way? That is the **path**. When is the tool at each point of the path? That is the **time law** (French: *loi horaire*). This page explains the two kinds of path that industrial robots use, and how RobotIK computes the time law. It also tells why RobotIK computes the whole move before the arm moves.

It uses the words of [Waypoints and trajectories](05-waypoints-and-trajectories.md).

## 🛤 Two kinds of path: MoveJ and MoveL

A **joint move** (MoveJ) moves every joint from its start value to its goal value, and all the joints arrive at the same time. The joints follow straight lines in the space of the joint values, so the tool follows a curve that nobody chose. A joint move is fast, and it cannot fail on the way: if the goal is reachable, every point between is reachable. Use it to go from one place to another, far from objects.

A **linear move** (MoveL) moves the tool along a straight line, and turns it the shorter way. The joint values along the line come from the inverse kinematics (IK) at each millimetre. Use it for the last centimetres near an object: a descent onto a cube, a lift, an insertion, a brush stroke. A curve there could hit the object.

A straight line can fail where a joint move cannot:

- a point of the line can be out of reach (`no_ik_solution`);
- the line can pass near a [singular posture](../reference/glossary.md#-robot), where the tool loses a direction: a small move of the tool then needs a very fast joint (`singular`);
- the arm can jump from one posture to another between two points, for example the elbow from up to down (`configuration_change`);
- a joint can leave its position limits (`joint_limit`).

| | MoveJ | MoveL |
|---|---|---|
| Path of the tool | a curve | a straight line |
| Can fail on the way | no | yes, four reasons above |
| Use it | far from objects | near objects |
| In RobotIK | `MoveJointsSkill`, `MoveTCPSkill`, `HomeSkill`, `path: joint` | `MoveLinearSkill`, `path: linear` |

## ⏱ The time law: speed, acceleration and jerk

A motor has a largest speed and a largest acceleration. It also has a largest **jerk**: how fast the acceleration changes. A jump of the acceleration shakes the arm, wears its gears, and makes a held part swing. So a good time law starts slowly, speeds up, keeps its speed, and stops without a jolt, under the three limits of each joint.

Before the switch to Ruckig, RobotIK used one smooth curve for every move: a polynomial of degree 5 (a [quintic](../reference/glossary.md#-robot)). Its duration came from the speed limit only, and its acceleration was not checked. Now the time law comes from the Ruckig library: a profile in double S, which reaches the largest speed and holds it. It respects the speed, acceleration and jerk of each joint. All the joints of a move finish at the same instant. Ruckig stays hidden behind the API of RobotIK: the public headers name `Motion`, `MotionLimits` and `planJointMove`, never Ruckig.

![Position, speed, acceleration and jerk of a move of 1.5 rad of joint2: the jerk is a series of steps, the acceleration a series of ramps, the speed an S that reaches 1.8 rad/s](images/double-s-profile.svg)

The figure shows a move of 1.5 rad of joint2 of the arm6 robot, with its estimated limits (1.8 rad/s, 4.5 rad/s², 11.25 rad/s³). The jerk is never infinite, so the acceleration has no jump. When the speed and the acceleration reach their limits, a move of a distance $D$ lasts about $D/v + v/a + a/j$, with the speed $v$, the acceleration $a$ and the jerk $j$: here 0.83 + 0.4 + 0.4 = 1.63 s.

A robot model file (URDF) gives the speed of a joint, but not its acceleration nor its jerk. When they are missing, `limitsOf` derives cautious values from the speed. The acceleration is the speed divided by 0.4 s (`DEFAULT_RISE_TIME`), and the jerk is the acceleration divided by 0.4 s. With the jerk, the joint needs 0.8 s to reach its largest speed. The `joints:` section of the [world file](../reference/02-world-file.md#-entities) gives the real values. These values make the moves safe, not fast.

For a straight line, the time law moves a single number `s` from 0 (the start of the line) to 1 (its end). It respects the speed and the acceleration of the tool (`MotionLimits::tool_speed`). Then the planner checks the speed and the acceleration of each joint along the line. The acceleration of a joint has two parts: the time law speeds up the tool, and the joint path bends even at a constant tool speed. Near a singular posture a joint can be too fast: the planner then slows the whole line down, and keeps its shape. The posture is refused (`singular`) under `MotionLimits::min_manipulability`; its unit depends on the robot, so tune it for each robot.

## 📋 Plan the whole move before the arm moves

The old player computed the IK of a straight line at each control step. The computing time changed from step to step, and a failure arrived in the middle of the line, with the arm moving.

Now `planJointMove` and `planLinearMove` compute the whole move first. They give a `Motion`: a table of joint positions, speeds and accelerations, one row every 4 ms. A failure arrives with the arm at rest, with its reason. The control loop only reads the table (`sample`): no IK, no search, no allocation, a constant time.

The joints then follow the table in **track mode** (`JointSet::follow`), explained in the next section.

```cpp
// A straight line 8 cm down, planned at the first tick, then played.
robotik::Pose goal = robot.requireFramePose(robot.tool());
goal.position.z -= 0.08;
robotik::MoveLinearSkill skill("", goal);
while (skill.tick(context, 0.01_s) == robotik::Status::RUNNING)
{
    arm.step(0.01_s); // the physics moves the arm
}
```

This code comes from `tests/Robot/Motion/TestLinearMove.cpp`.

The calculation of the whole line takes much longer than a control period. If you know the posture where the line starts, do it before the movement with `skill.plan(robot, start)`. Each run then plays the line that is ready. If the arm is not at the start, the run fails with the code `not_at_start` and the arm does not move. After `skill.setGoal(...)`, call `plan` again: the run fails with the code `not_planned` until then.

Often the goal comes from a camera, and nobody knows the line before the run. On a real robot, the mission then gives the calculation to another thread, a `LinePlanner`, without a line of code from you. The skill first lets the arm come to rest, asks for the line, and waits. The control loop continues during this time. The cost is a short stop before the line: a real arm does not turn from a joint move into such a line without a stop. In a simulation, the first step of the line does the calculation, so that a run stays the same from one time to the next.

## 🎯 How a joint follows its plan

A motor does not receive a position. It receives an effort: a torque for a joint that turns, a force for a joint that slides. A small program, the **joint loop**, turns the plan into an effort at each step of the physics (1 ms in MuJoCo). `JointSet::control` holds the joint loops of a robot.

### 🔧 The PD loop

The usual joint loop is a **PD controller** (proportional and derivative). It pushes the joint toward its reference, like a spring, and brakes it, like a damper:

```math
\tau = k_p \, (q_{ref} - q) - k_d \, v
```

$\tau$ is the effort, $q$ the measured position, $v$ the measured speed, $q_{ref}$ the reference, and $k_p$, $k_d$ the gains of the joint (`JointGains::kp`, `JointGains::kd`). This is the **position mode** (`JointSet::moveTo`). It also moves the reference toward the target at a limited speed (`JointGains::speed_ratio`), so that a far target does not give a torque step.

The position mode is good to hold a joint, and bad to follow a plan. The spring pulls only when the joint is already late, and the damper brakes the joint even when the plan asks for speed. So the error grows with the speed of the move. The limiter also makes the reference late on a profile that already respects the limits.

### 🚂 The track mode

The **track mode** (`JointSet::follow`) receives at each step the planned position, speed and acceleration of the joint. There is no limiter: the plan already respects the limits. The damper acts on the speed error, not on the speed:

```math
\tau = k_p \, (q_{ref} - q) + k_d \, (v_{ref} - v)
```

When the joint moves at the planned speed, the damper does not brake it. This loop still waits for an error before it pushes. To start a joint, accelerate it or hold it against gravity, some error must be there first. On pick_and_place, joint1 was 0.042 rad (2.4°) late at 1.1 rad/s.

### ⏩ Feedforward: give the effort before the error

The physics of the arm says which effort each planned acceleration needs. The **mass matrix** $M(q)$ gives it: the effort on each joint for a unit acceleration of each joint, at this posture. Gravity, Coriolis and centrifugal effects add an effort $b(q, v)$ that does not depend on the acceleration. The loop adds both before any error appears (**feedforward**):

```math
\tau = M(q) \, a_{ref} + b(q, v) + k_p \, (q_{ref} - q) + k_d \, (v_{ref} - v)
```

![The track mode: the planned move gives the reference position, speed and acceleration; the PD terms, the feedforward M(q) times a_ref and the gravity effort b are added, clamped to the effort limit and sent to the motor; the backend measures q, v, M and b](images/joint-loop-track.svg)

The PD part then corrects only what this model misses: friction, a contact, a held part that the model does not know. The matrix couples the joints: a shoulder that accelerates pushes on the elbow, and the elbow receives that effort in advance. On pick_and_place, the largest error went from 0.042 rad to 0.011 rad, and the run from 8.9 s to 8.03 s.

The backend gives $M$ and $b$ at each step (`RobotIo::measureMass`, `RobotIo::measureBias`). MuJoCo reads them from its own model: $M$ is its mass matrix, rotors included, and $b$ is `qfrc_bias`. A backend that does not know them leaves zero, and the loop is a plain PD. The total effort stays inside the effort limit of the joint, as in a real drive.

### 🌍 Gravity compensation

The term $b$ holds the arm against gravity in every mode, not only in track mode. A released joint (`JointSet::release`) is the exception: it is free, and gets no effort at all. Without it, an arm at rest sags until the spring of the PD balances its weight. An industrial drive does the same compensation.

Before this change, MuJoCo added `qfrc_bias` itself to the actuated joints, outside the joint loop. Now it only measures `b`, and the joint loop adds it. All the control law is in one place, and the effort limit applies to the total. A joint driven by an actuator of the MuJoCo model is the exception: the actuator gets the effort of the loop alone, divided by its gear, and $b$ stays a joint torque outside the control range of the actuator. `MujocoOptions::gravity_compensation = false` sets $b$ to zero. A walking robot driven by a learned policy uses it: the policy was trained without compensation.

The MicroDuck and HumanoidWalk demos turn the compensation off, and they do not use the track mode. Their policies give a new target at each step to the position mode, with the gains of the training. The MicroDuck walks slower than asked for another reason. Its motors are modelled by this PD, but the policy was trained with a model of the real servo (BAM). Feedforward does not change that; a model of the servo would ([MicroDuck](../../demos/MicroDuck/README.md#-pd-actuators)).

## 🔀 Blending: do not stop at every waypoint

An industrial robot does not stop at a waypoint when its program gives the waypoint a **zone**. It starts toward the next waypoint before it arrives, and cuts the corner. On a pick and place this saves time at each corner.

In RobotIK, `MoveTCPSkill::setZone` and `MoveLinearSkill::setZone` give a move a zone, as a length. The skill succeeds when the tool is that close to its goal, with the joints still moving. The joints keep their reference position, speed and acceleration (`commandedState`). The next joint move starts from them: the time law turns the arm toward the next goal without a stop. A zone of zero, the default, stops exactly at the goal. When no move comes next on time (the tree ends, a planner step waits for the beliefs), the joints do not keep a speed that nobody gives: once their reference is older than one step, they brake it to zero speed under their acceleration limit.

Two straight lines can be blended too. The second line does not start at rest: it starts where the first one ends its zone, at the speed of the tool. The planner draws an arc of a circle tangent to the motion of the tool, then the straight line to the goal. The radius of the arc is the tightest turn at this speed: the speed squared divided by the acceleration of the tool. On a corner of 10 cm by 10 cm with a zone of 3 cm, the two lines take 1.64 s instead of 2.18 s, and the tool stays within 7.6 mm of the two lines.

![Two straight lines blended: the first line enters the zone of the corner, an arc tangent to it turns the tool, then a straight line goes to the goal](images/line-blend-arc.svg)

The planner refuses a blend before it moves, with the code `moving_start`, in four cases. The tool goes faster than a line allows (`MotionLimits::tool_speed`): this can happen after a joint move with a zone, so check it before a line follows one. The goal is behind the tool. The goal is too close for the arc at this speed. The joints cannot follow the arc at this speed: a blend cannot start slower than it moves. In the PickAndPlace demo, only the lift after the grasp has a zone: the descents stop on the object.

## 📏 Measure the moves

The plan respects its limits on paper; the arm can still shake (a contact, a gain too high, a blend). After each step, the runtime measures the acceleration, the jerk and the error to the reference of each joint (`MotionMonitor`). The mission publishes their largest values as metrics: `motion.<robot>.max_acceleration`, `motion.<robot>.max_jerk` and `motion.<robot>.max_tracking_error`. [Measure and check the moves of an arm](../guides/measure-arm-moves.md) tells how to read them and where to put the assertions. It also tells how to find the cause of a peak.

[Compare two moves](../guides/measure-arm-moves.md#-compare-two-moves) to see how acceleration and jerk change the recorded motion in lesson 07.

## 🚧 Limits

- Without a `joints:` section in the world file, the acceleration and the jerk of the joints are estimates from their speed ([world file](../reference/02-world-file.md#-entities)).
- The jerk of the joints is not checked along a straight line, only their speed and acceleration.
- The arc of a blend starts where the tool enters the zone, and it does not know the line before: it is not tangent to the second line, it joins the goal by a straight line.
- When a skill is cancelled, the arm stops at once (`hold`), not with a smooth braking.
- No move avoids obstacles. A straight line near an object reduces the risk; it does not remove it.

## 🔗 See also

- [Waypoints and trajectories](05-waypoints-and-trajectories.md): the targets that these moves reach.
- [Skills, the scheduler and behavior trees](07-skills-and-behavior-trees.md): who starts a move.
- [Pick and place](../case-studies/pick-and-place.md): which move each step of the demo uses.
