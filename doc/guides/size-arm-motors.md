# 🔩 Size the motors of an arm

[⏫ Guides](README.md)

Before you buy the motors of an arm, you must know which torque, which speed and which acceleration each joint needs. A motor too small overheats, or cannot follow the plan. A motor too large is heavy, and the joints below it must carry it. This guide gives the steps and the formulas for one joint, with joint2 (the shoulder) of the arm6 robot as the example. Then it shows how to give the result to RobotIK and check it in a scenario.

The section [Notions to know first](#-notions-to-know-first) explains torque, inertia and the two torque limits of a motor; the [glossary](../reference/glossary.md#-motors-and-sizing) defines each word. The words of the moves come from [Joint and linear moves](../concepts/06-joint-and-linear-moves.md): time law, jerk, mass matrix, feedforward. The method is the usual one of servo motor catalogues. It does not replace the tools of a motor supplier.

## 📋 What you need

- The mass and the centre of mass of each link, and of the tool. The URDF file has them (`<inertial>`).
- The payload: the heaviest part the tool carries, and where it is held.
- The moves of one cycle: which joints move, how far, and in which time.
- The data sheets of the candidate motors and gearboxes.

## 📘 Notions to know first

A torque turns a joint, as a force pushes a body. It is a force times a lever arm, in N·m: 10 N at 1 m, or 100 N at 0.1 m, give 10 N·m.

The inertia of a body about an axis says how hard it is to make it turn faster, in kg·m². It grows with the mass, and with the square of its distance to the axis: a mass far from the joint counts much more than a mass near it.

A joint needs torque for three reasons. It holds the arm against gravity, it changes the speed of the arm (inertia times acceleration), and it overcomes the friction. The steps below compute each part, then add them.

A motor has two torque limits. Its continuous torque is what it gives all the time without overheating. Its peak torque is larger, for a short time only. The peak of a cycle must stay below the peak torque, and the mean effect of the cycle (the RMS of step 5) below the continuous torque.

![The torque and speed zones of motor B: a continuous zone below 1.27 N·m, a peak zone up to 3.82 N·m for a short time; the RMS and the peak of the example cycle are in the continuous zone](images/motor-torque-speed.svg)

A motor turns fast with a small torque, and a joint must turn slowly with a large torque. A gearbox between them divides the speed and multiplies the torque (step 6).

![A motor drives the joint through a gearbox of ratio N and efficiency η: the motor turns N times faster, gives the torque divided by N and η, and its rotor seen from the joint is N squared times heavier](images/motor-gearbox-joint.svg)

## 🏋 Step 1: the torque against gravity

A joint holds everything after it in the chain. Gravity pulls on each of these bodies. In general, the torque on the joint is the moment of each weight about the axis of the joint:

```math
\tau_g = \sum_i \left( (c_i - p) \times m_i \, \vec{g} \right) \cdot \vec{u}
```

$m_i$ is the mass of a body after the joint (the payload included), and $c_i$ its centre of mass. $p$ is a point of the axis, and $\vec{u}$ the unit vector of the axis. $\vec{g}$ is the gravity, 9.81 m/s² downward.

When the axis is horizontal and the arm moves in a vertical plane (a shoulder or an elbow), the formula becomes simpler. Each weight acts at the horizontal distance $d_i$ from the axis to the centre of mass:

![An arm stretched horizontally from the axis of joint2: the weights of the upper arm, the forearm and the payload act at the horizontal distances d1, d2 and L from the axis](images/arm-gravity-torque.svg)

```math
\tau_g = g \sum_i m_i \, d_i + g \, m_p \, L
```

$m_p$ is the payload, taken as a point at the horizontal distance $L$. Do not use this form for an axis that is not horizontal, or for bodies outside the plane of the arm.

The worst posture is the arm stretched horizontally: all the distances are at their largest. For the shoulder of arm6, the masses of the URDF give 30.2 N·m with the elbow straight and the arm horizontal. The tool frame is 0.854 m from the axis of joint2. A payload of 1 kg there adds 9.81 × 1 × 0.854 = 8.4 N·m. So the shoulder must hold 38.6 N·m with no move at all.

Do not read these values from the simulator without care. The MuJoCo backend gives 1 kg to each link that has no `<inertial>` in the URDF (on arm6: `flange` and `tool0`). It also adds a rotor inertia (armature) of 0.1 kg·m² to each joint. `JointSet::getBias` then gives 46.9 N·m at the horizontal, and `JointSet::getInertia` 3.44 kg·m². These additions keep the simulation stable; they are not the arm. Compute from the URDF, or give each frame without mass an `<inertial>` with a small mass.

## 🌀 Step 2: the inertia that the joint moves

To accelerate, the joint must turn every body after it. For each body, the joint sees its own inertia plus its mass times the square of its distance to the axis (the parallel axis theorem):

```math
J = \sum_i \left( J_i + m_i \, r_i^2 \right) + m_p \, L^2
```

$J_i$ is the inertia of body $i$ about an axis through its centre of mass, parallel to the axis of the joint. $r_i$ is the perpendicular distance from the centre of mass to the line of the axis. The term $m_p L^2$ takes the payload as a point; a large part adds its own $J_i$.

![A body at the perpendicular distance r from the axis of the joint: the joint sees J_i, the inertia of the body about a parallel axis through its centre of mass, plus m_i times r squared](images/parallel-axis-inertia.svg)

$J$ is the diagonal term of the mass matrix $M(q)$ for this joint. For the shoulder of arm6, arm straight, the URDF gives 1.86 kg·m². The payload adds 1 × 0.854² = 0.73 kg·m², so $J$ = 2.59 kg·m². `JointSet::getInertia` gives more (see the warning of step 1), and it includes the simulated armature: do not add the rotor of the motor to it a second time.

$J$ changes with the posture, like $\tau_g$. Take its largest value over the moves of the cycle.

## ⏱ Step 3: the speed, the acceleration and the jerk

A move of a distance $D$ that starts and ends at rest, under the limits $v$ (speed), $a$ (acceleration) and $j$ (jerk), lasts:

```math
T = \frac{D}{v} + \frac{v}{a} + \frac{a}{j}
```

This formula holds only when the move reaches both $a$ and $v$. Two conditions say it:

```math
v \ge \frac{a^2}{j} \qquad D \ge v \left( \frac{v}{a} + \frac{a}{j} \right)
```

If a condition fails, the move is shorter than its limits allow, and $T$ comes from the other cases of the time law. [The double S figure](../concepts/06-joint-and-linear-moves.md#-the-time-law-speed-acceleration-and-jerk) shows a move that reaches $v$. Start from the cycle time that the task needs, and choose the three limits so that each move fits in its time.

The example keeps the estimates that RobotIK uses when the world file gives nothing. The URDF gives $v$ = 1.8 rad/s. Then $a$ = $v$ / 0.4 s = 4.5 rad/s², and $j$ = $a$ / 0.4 s = 11.25 rad/s³. With the jerk, the joint needs $v/a + a/j$ = 0.8 s to reach $v$. The conditions hold: $a^2/j$ = 1.8 ≤ 1.8, and 1.5 rad ≥ 1.8 × 0.8 = 1.44 rad. A move of 1.5 rad lasts 0.83 + 0.4 + 0.4 = 1.63 s.

![The speed and the acceleration of the example move of 1.5 rad: the acceleration rises to 4.5 rad/s² and falls back in 0.8 s, the speed reaches 1.8 rad/s at 0.8 s, and the move ends at 1.63 s](images/joint-move-profile.svg)

The jerk sets how gently the acceleration starts. An arm is not rigid: it has a lowest natural frequency $f$ (it swings at this frequency after a shock). A common rule is to keep the time $a/j$ longer than one period $1/f$, so that the change of acceleration does not excite the swing. A larger $j$ makes the moves shorter, and the arm vibrates more.

## 💪 Step 4: the peak torque

The torque of a joint depends on the accelerations of all the joints, through the mass matrix $M(q)$ (Lynch and Park, *Modern Robotics*, chapter 8):

```math
\tau_i = \sum_k M_{ik}(q) \, \ddot{q}_k + c_i(q, \dot{q}) + g_i(q) + \tau_{f,i}
```

$c_i$ is the Coriolis and centrifugal torque, $g_i$ the gravity torque of step 1, and $\tau_{f,i}$ the friction. When one joint moves alone, at a low speed, the formula becomes the one of a single joint:

```math
\tau_{peak} = \tau_g + J \, a + \tau_f
```

When several joints accelerate together, the terms $M_{ik}$ with $k \ne i$ add or remove torque. Then compute $\tau_i$ on the real moves (step 5).

The friction $\tau_f$ of a gearbox is a constant part plus a part that grows with the speed. Take it from the data sheet of the gearbox; the example leaves it out. The worst case is the arm horizontal, accelerating upward:

```math
\tau_{peak} = 38.56 + 2.592 \times 4.5 = 38.56 + 11.66 = 50.2 \ \mathrm{N \cdot m}
```

When the joint brakes in the same posture, the acceleration helps gravity: 38.56 − 11.66 = 26.9 N·m.

![The torque of joint2, arm horizontal: 38.6 N·m of gravity to hold, plus 11.7 N·m of inertia times acceleration to accelerate upward (50.2 N·m), minus 11.7 N·m to brake (26.9 N·m)](images/joint-torque-parts.svg)

## 🌡 Step 5: the RMS torque of a cycle

A motor can give its peak torque for a short time only: the current heats the windings. What heats the motor over a cycle is the root mean square (RMS) of the torque:

```math
\tau_{rms} = \sqrt{\frac{1}{T_{cycle}} \int_0^{T_{cycle}} \tau(t)^2 \, dt}
```

Compute it on the torque of the real cycle. A scenario gives it: save the CSV of the Joint plots panel, and take the column `<joint>.effort` (step 7). The figure shows the torque of the move of step 3 followed by a hold: it changes all the time, and the integral takes each instant into account.

![The torque of joint2 over a cycle of 4 s: above gravity while the joint accelerates, below while it brakes, then constant while it holds; the RMS line is at 38.8 N·m](images/joint-torque-rms.svg)

Before a simulation exists, cut the cycle into phases of constant torque $\tau_k$ and duration $t_k$:

```math
\tau_{rms} \approx \sqrt{\frac{\sum_k \tau_k^2 \, t_k}{T_{cycle}}}
```

The figure is an illustration of this sum, not a real move: the arm stays horizontal, and the torque jumps from one phase to the next. It takes a cycle of 4 s: accelerate 0.4 s, move 0.6 s, brake 0.4 s, hold 2.6 s.

![Illustration of the torque of joint2 over a cycle of 4 s: 50.2 N·m during 0.4 s, 38.6 during 0.6 s, 26.9 during 0.4 s, 38.6 during 2.6 s; the RMS line is at 38.9 N·m](images/joint-torque-cycle.svg)

```math
\tau_{rms} = \sqrt{\frac{50.2^2 \times 0.4 + 38.6^2 \times 0.6 + 26.9^2 \times 0.4 + 38.6^2 \times 2.6}{4}} = 38.9 \ \mathrm{N \cdot m}
```

The RMS is close to the holding torque: on a shoulder, gravity heats the motor more than the moves. A spring or a counterweight that carries the weight of the arm makes the motor much smaller. A brake that holds the arm at rest helps too.

## 🔁 Step 6: the gearbox ratio

A gearbox of ratio $N$ and efficiency $\eta$ changes the speed and the torque of the motor ([figure](#-notions-to-know-first)):

```math
\omega_{motor} = N \, \omega_{joint} \qquad J_{rotor \to joint} = N^2 \, J_{rotor}
```

The motor must also accelerate its own rotor, $N$ times faster than the joint. Its torque is:

```math
\tau_{motor} = \frac{\tau_{joint}}{N \, \eta} + J_{rotor} \, N \, \ddot{q}
```

Choose $N$ with three checks:

1. The speed: $N \, v$ must stay below the rated speed of the motor.
2. The torque: $\tau_{motor}$ at the peak below the peak torque of the motor, and its RMS below the continuous torque.
3. The inertia: the ratio $J / (N^2 J_{rotor})$ below about 10 keeps the loop simple to tune.

The ratio $N = \sqrt{J / J_{rotor}}$ gives the largest acceleration for a given motor. It supposes a perfect gearbox and no load torque: on a shoulder, gravity is the largest load, so use it as a first guess only (Kollmorgen, motor sizing notes).

The example takes a gearbox with $N$ = 100 and $\eta$ = 0.7. It compares two motors with the typical values of a catalogue (not real products):

| Value | Motor A (200 W) | Motor B (400 W) |
|-------|-----------------|-----------------|
| rated speed | 314 rad/s (3.14 rad/s at the joint) | 314 rad/s (3.14 rad/s at the joint) |
| continuous torque | 0.64 N·m | 1.27 N·m |
| peak torque | 1.91 N·m | 3.82 N·m |
| rotor inertia | 0.17 × 10⁻⁴ kg·m² | 0.34 × 10⁻⁴ kg·m² |
| rotor term $J_{rotor} N a$ | 0.008 N·m | 0.015 N·m |
| peak at the motor | 50.2 / 70 + 0.008 = 0.73 N·m | 50.2 / 70 + 0.015 = 0.73 N·m |
| RMS at the motor | 0.56 N·m | 0.56 N·m |
| continuous margin | 0.64 / 0.56 = 1.15 | 1.27 / 0.56 = 2.3 |
| inertia ratio | 2.59 / 0.17 = 15 | 2.59 / 0.34 = 7.6 |

![Motor A and motor B against the two rules: continuous margin 1.15 and 2.3 for a rule of at least 1.5, inertia ratio 15 and 7.6 for a rule of at most 10; motor A fails both, motor B passes both](images/motor-choice.svg)

Keep a margin of 1.5 to 2 on the RMS torque: the friction, the cables and a heavier tool come later. Motor A fails this rule, and its inertia ratio is above 10. Motor B passes, with a peak margin of 3.82 / 0.73 = 5.2. Also check the gearbox. Its peak torque at the output must be at least 50.2 N·m, with a margin. It must also hold the torque of a full stop of the arm.

## 🤖 Step 7: give the result to RobotIK

Each value goes in one place:

| Value | Where |
|-------|-------|
| largest speed and largest torque of the joint | URDF: `<limit velocity="1.8" effort="120.0"/>` |
| largest acceleration and jerk | world file: `joints: { joint2: { acceleration: 4.5, jerk: 11.25 } }` ([world file](../reference/02-world-file.md#-entities)) |
| rotor inertia at the joint, $N^2 J_{rotor}$ | `MujocoOptions::armature["joint2"]`, in `ScenarioLogic::setup` through `cell().physicsOptions()` |
| payload | an entity with its `mass` in the world file |

![Four values go in four places: speed and effort in the URDF, acceleration and jerk in the world file, the rotor inertia in MujocoOptions, the payload mass in the world file; after the run, read the tracking error metric, the Joint plots panel and the CSV](images/sizing-to-robotik.svg)

Then run the scenario and read the result:

1. Read `motion.<robot>.max_tracking_error`: a lag that grows means the motor does not give the torque ([Measure and check the moves of an arm](measure-arm-moves.md)).
2. Open the Joint plots panel, choose Effort and one joint: the red lines are the effort limit of the URDF. The effort must stay inside, with a margin.
3. Save the CSV, and compute the RMS of the column `<joint>.effort` over one cycle.

## 🚧 Limits

- RobotIK takes the links and the gearbox as rigid. A real arm bends, and its first natural frequency comes from a test or a finite element model.
- MuJoCo has no model of the motor: no heat, no torque that falls at high speed, no current limit. The effort limit of the URDF is the only limit.
- The example leaves out the friction and the cables. Add them from the data sheets before you choose.
- The MuJoCo backend adds 1 kg to the links without mass and an armature of 0.1 kg·m² to each joint (step 1). The efforts of a run include them.
- The worst posture is not always the horizontal arm: check the postures of your cycle.

## 🔗 See also

- [Joint and linear moves](../concepts/06-joint-and-linear-moves.md): the time law, the mass matrix and the gravity compensation.
- [Measure and check the moves of an arm](measure-arm-moves.md): the metrics and the Joint plots panel.
- [World file](../reference/02-world-file.md#-entities): the `joints:` section.
- K. M. Lynch and F. C. Park, *Modern Robotics*, chapter 8: the dynamics of a chain of joints.
- Kollmorgen, notes on motor sizing: the inertia ratio and the gearbox ratio.
