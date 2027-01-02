# 🔌 Backends

[⏫ Architecture](README.md)

A lamp works with any wall socket, because the plug has a standard shape. RobotIK does the same for robots. The plug is called the **hardware abstraction layer** (HAL). It has a fixed shape. A robot exchanges three kinds of data with the world: it sends commands to its motors, it reads its sensors (the encoders of the joints, an IMU, a lidar, a camera), and it talks to other programs over a network. The plug covers the first two today; the third is planned. A simulator or a hardware driver that fits the plug is called a **backend**. The robot program does not know what is behind the plug, so the same skills run in MuJoCo today and on real hardware tomorrow.

This page explains the shape of the plug, why it has this shape, how each backend fits it, how the sensors and a network fit it, and the contract that the first hardware driver must keep.

## 🧩 The plug: two interfaces

The folder `Hal/` holds only the shape of the plug, never a backend. It has two parts, because a simulator can do more than a real robot.

`RobotBackend` ([RobotBackend.hpp](../../include/RobotIK/Hal/RobotBackend.hpp)) is what is the same in simulation and on hardware, for the joints. It sends the commands to the motors and reads the measures of the joints back (positions and speeds from the encoders, and the base of a robot that walks or rolls). The other sensors have their own plug ([Sensors and communication](#-sensors-and-communication)).

| Method | When the runtime calls it | What a backend does there |
|--------|---------------------------|---------------------------|
| `attach(io)` | once, in `RobotRuntime::connect`, while the runtime is configured | find the joints by name, keep their handles, open the bus, reserve the buffers |
| `reset(io)` | at the start of each run, and when the program places the robot (`hold`) | put the motors at rest on the current positions |
| `identity()` | in `RobotRuntime::activate`, before `activate(io)`; not in the cycle | say the model and the serial number of the machine; the runtime refuses another one ([Calibrate a robot](../guides/calibrate-a-robot.md)). Default: not known |
| `activate(io)` | in `RobotRuntime::activate`, before the first step; not in the cycle | power the drives, release the brakes; hold the position that the drives have; return `false` when the robot cannot start (the runtime stays not active, `RobotRuntime::activate` returns the words of `health()`). Default: nothing |
| `write(io, dt)` | at every control period, first | send the targets or the efforts of the period |
| `read(io)` | at every control period, after the time passed | write the measured positions, speeds and base, and the motors in fault (`measureFault`) |
| `time()` | after `read` | the time of the measure, or nothing when the backend has no clock |
| `health()` | after `read` | `ok`, or why not ("EtherCAT link lost") |
| `deactivate(io)` | in `RobotRuntime::deactivate`, after the actuators wrote their safe state | send that safe state, then stop the drives (brakes, disable). Default: nothing |

`PhysicsWorld` ([PhysicsWorld.hpp](../../include/RobotIK/Hal/PhysicsWorld.hpp)) is what only a simulator can do: advance its world by one period (`advance(dt)`), cast a ray, read a contact, give the pose of a free body, give the force on a link, weld or place a body. The simulated sensors, the truth of the cell and the grasp models read it with `runtime.physics()`. On hardware it is null, and the code that reads it does nothing. A class can be both: `MujocoBackend` is a `RobotBackend` and a `PhysicsWorld`. The runtime finds the second side with a `dynamic_cast`, once, in `connect`.

Why two calls, `write` and `read`, and not one `step`? On hardware, a write and a read are two exchanges on the bus, and the time passes between them by itself. In a simulator, the physics must advance between them, once for all the robots of a world. With one `step` per robot, the first robot would move the world for everybody, and the others would read a world that already moved. With two calls, `RoboticCell` writes the order once: all the `write`, the physics once, all the `read` ([One step of a run](03-one-step.md#-when-several-robots-share-one-world)).

```mermaid
sequenceDiagram
    participant Team as RoboticCell
    participant Left as left: RobotBackend
    participant Right as right: RobotBackend
    participant World as PhysicsWorld (MuJoCo)
    Team->>Left: write(io, dt)
    Team->>Right: write(io, dt)
    Team->>World: advance(dt): 10 substeps of 1 ms, joint loops in each
    Team->>Left: read(io)
    Team->>Right: read(io)
    Note over Team: health and clock of each robot, then the sensors
```

## 📨 What a backend sees: `RobotIo`

A backend does not see the robot class. It gets a `RobotIo` ([RobotIo.hpp](../../include/RobotIK/Hal/RobotIo.hpp)): a view of the joint arrays that the robot already has. The view holds `std::span`s (a pointer and a size, no copy) on the names, the types, the modes, the targets and the efforts of the joints, and on the places where the measures go.

| A backend reads | A backend writes |
|-----------------|------------------|
| `countJoints()`, `jointName(id)`, `isPrismatic(id)` | `measureJoint(joint, position, speed)`: a typed handle and its units, or an index and two numbers in a loop |
| `mode(id)`: `Disabled`, `Position`, `Track`, `Velocity`, `Effort` | `measureBase(base)`, for a robot that walks or rolls |
| `target(id)`, `effort(id)` | `measureMass`, `measureBias`: the dynamics, when the engine computes them |
| `control(dt)`: runs the joint loops of the robot | — |

This design has three reasons. A backend cannot reach the skills, the beliefs or the truth, because it sees only arrays. A physics engine that reads every joint at every substep reads an array element: no virtual call, no search. And the joint loops (`control(dt)`) are a function pointer with a `void*`, not a `std::function`: calling them costs one indirect call and never allocates.

The runtime takes the measured base after each `read` and stays the only writer of what the skills read ([Who owns which state](11-who-owns-state.md)).

## 🎛 Where the joint loops run

A joint is driven by a small loop (a PD loop: it pushes toward the target, harder when it is far, and brakes when it moves fast). Where this loop runs depends on the backend.

| Backend | Where `control(dt)` runs | Why |
|---------|--------------------------|-----|
| MuJoCo | in each physics substep of `advance` (1 ms by default) | a PD loop at the rate of the control period (10 ms) would shake in a stiff simulation |
| a driver that sends efforts (torques) | once per period, in `write` | the driver computes the efforts on the computer |
| a driver that sends positions | nowhere | the motor controller runs its own loop, faster than the computer |
| a kinematic model (tests, FlyBrain, LineFollower) | nowhere | the joints jump to their targets in `write` or `read` |

## 🔋 The backends today

The simulation backends live in `Simulation/Backends/`. The `Robot` and `Backends` layers both depend on `Hal`. Neither includes the other.

| | MuJoCo (`Simulation/Backends/Mujoco/MujocoBackend`) | Another simulator (`Simulation/Backends/External/ExternalWorld`) | A hardware driver (not written) |
|---|---|---|---|
| Who moves the bodies and owns the time | MuJoCo, inside RobotIK | the other simulator ([Another simulator](../reference/10-external-simulator.md)) | the real world |
| `RobotBackend` of a robot | `MujocoBackend` itself (one robot), or `MujocoBackend::member(physics, prefix)` | `ExternalWorld::member(world, robot)` only | the driver |
| `PhysicsWorld` | `MujocoBackend` | `ExternalWorld`: the poses and values received; no ray, no contact, no weld | none |
| Joint commands | applied by MuJoCo | not sent: the other simulator moves the joints | sent to the motors |
| Who writes the data | the physics step | a transport: the JSON-RPC socket of the hosts, or a plugin (MicroDuck to Pollen) | the driver |

With several robots in one world, each robot gets its own `RobotBackend` from a static `member(world, robot)`, and all of them share one `PhysicsWorld`. MuJoCo loads each robot as a chain with a name prefix (`left_`, `right_`), so two copies of the same arm do not clash. `ExternalWorld` derives only from `PhysicsWorld`: a world alone is not a robot, so its `RobotBackend` side is the class that `member` returns. The cell builds all this once, in a private factory (`connectPhysics`, `src/simulation/Cell/CellPhysics.hpp`).

A third backend moves a [mobile base](../reference/02-world-file.md#-sensors-and-actuators) without physics: `KinematicBase` (`Simulation/Backends/Kinematic/KinematicBase`). It is a `RobotBackend` only. Each wheel follows its speed command with a first-order delay, and the base moves by the velocity that agrees best with the wheels (the least squares solve of `WheelLayout`), along an exact arc, without slip. A wheel whose actuator is disabled turns freely: it follows the base and does not brake it. The cell plugs it itself, when it builds a robot with a mobile base actuator, at the level that the scenario declares ([Locomotion](../reference/04-scenario-file.md#-locomotion): `ideal` without delay, `kinematic` with 50 ms). The base then moves outside the physics engine, so RobotIK does not mix it with MuJoCo: a world with such a base and a physical body is a load error, and another robot of that world needs a backend from its scenario logic. Without this rule, the physics would advance with the first robot only, or a body would let the base pass through it in silence. A robot carried by such a base ([A robot on a robot](../reference/02-world-file.md#-a-robot-on-a-robot)) gets the fourth backend, `KinematicJoints`: each joint is at its command at the end of the step (a jump in position mode, the target speed in velocity mode), without mass. A scenario logic can still plug its own backend on any other robot.

The base of a carried robot is not the business of its backend: `RoboticCell::mount` puts it on the link of its carrier after the measures of each step, in `RoboticCell::read`, then in `reset`. The true base follows the true link, the estimated base the estimated link, and the speed is the one of that point of the carrier. It lives in the Robot layer, so a real arm on a real base gets the same rule. At `dynamic`, `connectPhysics` also hangs the chain of the carried robot from the link of its carrier in one MuJoCo model (`MujocoBackend::attach` with an offset, as a tool on a flange). `bind` then gives that robot no root to move at a reset and no free joint: its base comes from the mount.

At the `dynamic` level the cell plugs no `KinematicBase`: `MujocoBackend` moves the base, and the rule above does not apply. The cell gives the chain of the base a free joint, the world a floor, and the wheels to `ChainOptions::rollers`. When MuJoCo compiles the world, it first compiles it without rollers to read the frames of the base and of each hub. It then hangs free rollers on each hub and compiles again. The axis of a roller mixes the rim direction and the hub axis in the shares of the wheel table: 45 degrees for Mecanum, along the rim for omni. A normal wheel gets one tyre. The rollers touch the floor and the world, never each other nor the chassis. Their joints have the names of MuJoCo only, so Pinocchio and `JointSet` never see them. The same step checks the URDF against the robot file: a wheel joint more than 1 cm from its place in the table, not horizontal, or turning the other way stops the start with its name.

The motors of the wheels keep the rotor inertia of the other joints (0.1 kg.m²), but their viscous friction is 0.01 N.m.s/rad and not 0.5. A wheel drive holds its speed with an integral term; the velocity loop of `RobotIo` is proportional only, and 0.5 would cost 9 % of the speed. The rollers get almost nothing: they turn freely. Eight rollers per wheel at the step of 1 ms keep the height of the base within 1 mm and cost about 0.02 s of computer time per simulated second for a base alone.

## 📡 Sensors and communication

A robot reads more than its joints, and on a real robot the data often comes over a network. RobotIK keeps the same rule for each kind of data: the code that reads the data does not know where it comes from, and the part that runs in the control cycle only copies.

| Data | Plug | In simulation | On hardware |
|------|------|---------------|-------------|
| Joint commands and joint measures | `RobotBackend` + `RobotIo` (`Hal/`) | MuJoCo, or another simulator | a driver on a bus (serial, CAN, EtherCAT): not written yet |
| IMU, range scanner, force sensor | `SensorSource<Reading>` ([TypedSensor.hpp](../../include/RobotIK/Robot/Sensors/TypedSensor.hpp)) | the sensor computes its reading from the physics, then adds noise and delay | the source copies the last values that its driver received; the sensor adds no noise |
| Camera images | `FrameSource` ([Camera.hpp](../../include/RobotIK/Robot/Sensors/Camera.hpp)) | the renderer of the 3D view | a real camera: the `UsbCamera` of [A real camera](../tutorials/12-a-real-camera.md) |
| Messages with other programs (DDS, gRPC, ROS 2) | none yet | — | planned, see below |

A sensor source is called in the cycle: `capture` must not wait, allocate nor throw. When the driver has nothing new, `capture` returns false, and the sensor keeps its last reading, which gets older (`isFresh`). So the driver itself (the thread that reads the bus or the USB port) lives outside the cycle, and the source is the small bridge that copies its last values. The sensor plugs are in `Robot/Sensors/`, not in `Hal/`: a sensor class owns its model, its rate and its delay, and only its source changes.

A network protocol such as DDS (the transport of ROS 2) or gRPC does what the control cycle must never do: it allocates its messages, it waits on sockets, it takes locks, and it can throw. So a transport will be cut in two parts, joined by queues:

```mermaid
flowchart LR
    net["Network<br/>DDS, gRPC, ROS 2"] <--> nrt["Non-real-time thread<br/>sockets, decoding, allocations"]
    nrt -->|"SPSC queue<br/>(commands, goals)"| rt["Real-time cycle<br/>sensor source, backend, mission"]
    rt -->|"SPSC queue<br/>(measures, states)"| nrt
```

The non-real-time part runs in its own thread: it talks to the network, decodes the messages and allocates. The real-time part runs in the cycle: it only takes what is ready and puts what it produced. Between them, each direction is a single-producer single-consumer queue (SPSC): a ring of slots reserved before the robot starts, where one thread writes and one thread reads, without a lock and without allocation. A full queue drops or replaces a message; it never blocks the cycle. A source that reads from such a queue is the same `SensorSource` as above.

This is planned, not written: the split in threads waits for the first real robot (the local real-time roadmap, decision 5). The two transports of today are not in the cycle: the JSON-RPC socket of [another simulator](../reference/10-external-simulator.md) runs in the thread of the host and never blocks, and the language models over HTTP answer in their own thread ([Talking to the robot](../concepts/09-talking-to-the-robot.md)).

## 📜 The contract of a backend

This contract is written for the first hardware driver. The header of `RobotBackend` says the same in its `@par Contract`.

- **Time.** At each period the runtime calls `write(dt)`, which sends the commands, then `read`, which writes the measures. In simulation, the physics advances by `dt` between the two. On hardware, time moves alone: `write` and `read` are two exchanges on the bus, and `time()` gives the time of the reading. A late step sends the last commands once; it does not run twice to catch up ([Time](04-time.md)).
- **Real time.** `write`, `read`, `time` and `health` run at every period. They must not allocate memory, search a joint by its name, wait on a lock or throw. Do these things in `attach` ([The real-time core](14-the-real-time-core.md)).
- **Start.** A person can move an arm while it is off. So the first target of a real robot is the position measured, never the home position. `RobotRuntime::activate` works in this order: `identity()`, then `read(io)` while the drives have no power, then `activate(io)`, then `read(io)` again because an arm moves a little when its brakes open. Each joint holds the position that was read. The first `write` comes after. So the driver opens its bus in `attach`, and its first `read` gives the real position of every joint. The robot does not start when the link is lost, when a joint was not measured, when a position is not a number, or when a joint is outside its limits by more than 0.05 rad or 5 mm. The health is read after each of these reads, before the position: a drive that is cut may still give its last position. The same rules apply when the robot starts again and when a person agrees after a lost link: an old target is forgotten. Home is a place to go: the program asks for it (the skill `Home`). A joint holds its position only if the program gave the robot a posture before (`hold`, or `configure` with a home); without it, the joint starts released. With `ThreadedBackend`, the thread of the motors holds the joints as soon as the link is back, and refuses the commands that the mission decided before.
- **A real robot does not jump.** `reset`, `hold(posture)` and `placeJoint` put a robot in a posture at once. Only a simulation can do it: on a real robot that is active they, and `setStartPose`, throw `std::logic_error`. A backend is real by default. A simulator is a `PhysicsWorld`; a model without physics (`KinematicBase`) overrides `isSimulated()`.
- **Errors.** A lost link or an emergency stop is reported by `health()`, never thrown inside `write` or `read`. While the backend is not healthy, the runtime marks every actuator resource failed: the actuators go to their safe state, and the skills and the tree see a fault (`resource lost`). While the link is lost, the joints hold their last position, and no command of the program goes out. When the backend is healthy again, a real robot still does not move: somebody may have a hand in it. A person looks at the robot, then the program calls `RoboticCell::acknowledge()` (behind a button, never in a loop). `acknowledge` makes the checks of the start again: the machine, a valid position, the limits. So another machine plugged during the loss is refused, even without a calibration. The joints hold the position measured at this instant, and the runtime ends the faults of the link only (`FaultCause::LINK`). To call `deactivate` then `activate` does the same. A simulator does not need this agreement. A fault of the scenario on the same actuator stays, whether it came before or during the loss.
- **One motor in fault.** In `read`, the driver writes `io.measureFault(joint, "too hot")`. Only the actuator of this joint fails (`FaultCause::MOTOR`): a broken wrist stops the skills that need the wrist, and the wheels still work. When several actuators move the joint, the one with the fewest joints fails; the larger ones that contain it cannot be reserved. The fault ends when the driver writes an empty text. Many drives keep a fault until a person acknowledges it: the driver repeats what the drive says, and the robot does not move again by surprise. `RoboticCell::describeFaults()` gives the sentences for the operator (`arm: joint5: too hot`), and the simulator writes the joint in red.
- **Safety.** The emergency stop and the hardware limits are in the driver and in the robot controller, never in the skills. A skill can ask for a stop, but it must never be the thing that protects people.

A minimal driver for tests is in [Run a mission without the simulator](../guides/run-a-mission-without-the-simulator.md#-1-write-a-driver).

The state of the link of a real robot:

```mermaid
stateDiagram-v2
    UP --> LOST : health() says no
    LOST --> BLIND : back, no valid position
    LOST --> WAITING : back, position measured
    BLIND --> WAITING : position measured
    BLIND --> LOST : health() says no
    WAITING --> LOST : health() says no
    WAITING --> UP : acknowledge(), checks passed
    WAITING --> REFUSED : acknowledge(), another machine
    REFUSED --> UP : acknowledge(), checks passed
    REFUSED --> LOST : health() says no
```

A position is held only if it was measured, is a number and is inside the limits. Until then the state is `BLIND`. `JointSet::holdMeasured` makes this check, for the runtime and for the thread of the motors: there is no other way for a measure to become a target. `acknowledge` reads the robot again, because the measure of the last step may be old.

When `acknowledge` refuses, no target goes out before an `acknowledge` that succeeds, even if the link is lost and comes back in between. With `ThreadedBackend`, the thread of the motors stops its targets by itself as soon as `acknowledge` asks which machine answers: the program does not have to make another step. It sends targets again with the first command that follows the agreement.

In `BLIND` and `REFUSED`, the runtime does not call `write`: the only target it knows is the one of before the loss, or the one of another machine. It calls `standBy(io, dt)` instead. By default this method does nothing, and the drive reacts as when nobody talks to it. So give the drive a watchdog, or override `standBy`, and choose the reaction (brake, hold, slow stop) for the mechanics of the robot.

## 🛑 What a joint does in each fault

| Mode of the joint | Its actuator fails (`JointGroup`) | The link is lost | The mission is stuck (`ThreadedBackend`, after `patience`) |
|---|---|---|---|
| `Position` | holds where it is, forgets its goal | holds where it was | holds where it is |
| `Track` (planned move) | brakes along its path | holds where it was | brakes along its path |
| `Velocity` | holds where it is | speed zero | speed zero |
| `Effort` | holds where it is | holds where it was | effort zero |
| `Disabled` (free) | stays free | stays free | stays free |

A `Motor` and a `MobileBase` that fail release their wheels. A joint that holds a load with its motor needs this motor: choose a brake for it. The mission renews its goal by its steps: a program that gives a position and then stops its steps does not reach this position with `ThreadedBackend`.

When a `RobotRuntime` of a real robot is destroyed while it is active, it stops its drives (`deactivate`). Call `deactivate` yourself on the normal path: you then choose the moment.

## 🧪 Compare the software drivers

Follow the same quantity, the joint angle, through these examples.

- **Where does the measurement come from?** In [01](../../examples/01-MoveJoint.cpp) the physics advances the motor over time. In [21](../../examples/21-CustomBackend.cpp) an ideal servo copies the target into the measurement in one cycle. This lets you test the wiring of the program. A physical driver must read its encoder.
- **Who knows the gear ratio?** In [22](../../examples/22-Teleoperate.cpp) the same hand torque moves the two wrists by different amounts. The application still copies joint angles. Each driver converts between motor and joint coordinates. The example uses illustrative gear and motor data.
- **Who starts the next move?** In [23](../../examples/23-SameMission.cpp) the same mission runs in simulation and with a virtual drive. Disconnecting the drive fails the skill. Reconnecting restores feedback. Acknowledgement permits a new request. The failed skill does not resume automatically.

In [26](../../examples/26-RecoverHardware.cpp), the follower moves by hand while disconnected. Replaying the leader's angle on the first cycle would request a jump of 1.2 rad. The example checks the machine identity again, rejects a replacement and waits for acknowledgement on the original machine. It then changes the follower target by at most 0.003 rad per 10 ms step until the arms agree. This ramp belongs to the example's application. The runtime cannot decide how two arms should meet.

## 🚧 Limits

- RobotIK does not acknowledge the faults inside the drives: the driver, or the tool of the maker of the drives, does it.
- The runtime checks that a position is a number. With a [calibration](../guides/calibrate-a-robot.md), it also checks the number of the machine. Without a number given by `identity()`, a machine replaced during a loss is not seen. It cannot see a small error of an encoder, nor a gearbox with another ratio.
- The agreement of a person is asked for a lost link and an emergency stop, not for one motor in fault: the actuator works again when the driver says so.
- When the cable comes back between two periods, the runtime asks `health()` before it sends a target: if the answer is good, it calls `standBy` until a `read` has given the position. A driver whose `health()` changes only in `read` still says that the link is lost, and the runtime calls `write` with the position held before the loss. Such a driver must not send this target.
- The runtime knows that a joint was measured at the start, not that a later measure is fresh. A driver that gets nothing new for too long must say it in `health()`.
- No hardware driver is written yet: neither for the motors nor for the sensors.
- No network transport runs next to the cycle yet: the real-time and non-real-time threads, and their SPSC queues, are planned.
- With another simulator, the commands that the skills compute do not go out: the other simulator moves the robot.

## 🔗 Next

[Resources](08-resources.md): how two skills never drive the same arm at once.
