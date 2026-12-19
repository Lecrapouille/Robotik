# 🔌 Backends

[⏫ Architecture](README.md)

A lamp works with any wall socket, because the plug has a standard shape. RobotIK does the same for robots. The plug is called the **hardware abstraction layer** (HAL). It has a fixed shape. A simulator or a motor driver that fits it is called a **backend**. The robot program does not know which backend is behind the plug, so the same skills run in MuJoCo today and on motors tomorrow.

This page explains the shape of the plug, why it has this shape, how each backend fits it, and the contract that the first hardware driver must keep.

## 🧩 The plug: two interfaces

The folder `Hal/` holds only the shape of the plug, never a backend. It has two parts, because a simulator can do more than a real robot.

`RobotBackend` ([RobotBackend.hpp](../../include/RobotIK/Hal/RobotBackend.hpp)) is what is the same in simulation and on hardware. It sends the commands to the motors and reads the joints back.

| Method | When the runtime calls it | What a backend does there |
|--------|---------------------------|---------------------------|
| `attach(io)` | once, in `RobotRuntime::connect`, while the runtime is configured | find the joints by name, keep their handles, open the bus, reserve the buffers |
| `reset(io)` | at the start of each run, and when the program places the robot (`hold`) | put the motors at rest on the current positions |
| `write(io, dt)` | at every control period, first | send the targets or the efforts of the period |
| `read(io)` | at every control period, after the time passed | write the measured positions, speeds and base |
| `time()` | after `read` | the time of the measure, or nothing when the backend has no clock |
| `getHealth()` | after `read` | `ok`, or why not ("EtherCAT link lost") |

`PhysicsWorld` ([PhysicsWorld.hpp](../../include/RobotIK/Hal/PhysicsWorld.hpp)) is what only a simulator can do: advance its world by one period (`advance(dt)`), cast a ray, read a contact, give the pose of a free body, give the force on a link, weld or place a body. The simulated sensors, the truth of the cell and the grasp models read it with `runtime.getPhysics()`. On hardware it is null, and the code that reads it does nothing. A class can be both: `MujocoBackend` is a `RobotBackend` and a `PhysicsWorld`. The runtime finds the second side with a `dynamic_cast`, once, in `connect`.

Why two calls, `write` and `read`, and not one `step`? On hardware, a write and a read are two exchanges on the bus, and the time passes between them by itself. In a simulator, the physics must advance between them, once for all the robots of a world. With one `step` per robot, the first robot would move the world for everybody, and the others would read a world that already moved. With two calls, `RobotTeam` writes the order once: all the `write`, the physics once, all the `read` ([One step of a run](03-one-step.md#-when-several-robots-share-one-world)).

```mermaid
sequenceDiagram
    participant Team as RobotTeam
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
| `countJoints()`, `getJointName(id)`, `isPrismatic(id)` | `measureJoint(joint, position, speed)` |
| `getMode(id)`: `Disabled`, `Position`, `Track`, `Velocity`, `Effort` | `measureBase(base)`, for a robot that walks or rolls |
| `getTarget(id)`, `getEffort(id)` | `measureMass`, `measureBias`: the dynamics, when the engine computes them |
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
| Who moves the bodies and owns the time | MuJoCo, inside RobotIK | the other simulator ([Another simulator](../reference/external-simulator.md)) | the real world |
| `RobotBackend` of a robot | `MujocoBackend` itself (one robot), or `MujocoBackend::member(physics, prefix)` | `ExternalWorld::member(world, robot)` only | the driver |
| `PhysicsWorld` | `MujocoBackend` | `ExternalWorld`: the poses and values received; no ray, no contact, no weld | none |
| Joint commands | applied by MuJoCo | not sent: the other simulator moves the joints | sent to the motors |
| Who writes the data | the physics step | a transport: the JSON-RPC socket of the hosts, or a plugin (MicroDuck to Pollen) | the driver |

With several robots in one world, each robot gets its own `RobotBackend` from a static `member(world, robot)`, and all of them share one `PhysicsWorld`. MuJoCo loads each robot as a chain with a name prefix (`left_`, `right_`), so two copies of the same arm do not clash. `ExternalWorld` derives only from `PhysicsWorld`: a world alone is not a robot, so its `RobotBackend` side is the class that `member` returns. The cell builds all this once, in a private factory (`connectPhysics`, `src/RobotIK/Simulation/Cell/CellPhysics.hpp`).

## 📜 The contract of a backend

This contract is written for the first hardware driver. The header of `RobotBackend` says the same in its `@par Contract`.

- **Time.** At each period the runtime calls `write(dt)`, which sends the commands, then `read`, which writes the measures. In simulation, the physics advances by `dt` between the two. On hardware, time moves alone: `write` and `read` are two exchanges on the bus, and `time()` gives the time of the reading. A late step sends the last commands once; it does not run twice to catch up ([Time](04-time.md)).
- **Real time.** `write`, `read`, `time` and `getHealth` run at every period. They must not allocate memory, search a joint by its name, wait on a lock or throw. Do these things in `attach` ([The real-time core](14-the-real-time-core.md)).
- **Errors.** A lost link, a drive fault or an emergency stop is reported by `getHealth()`, never thrown inside `write` or `read`. While the backend is not healthy, the runtime marks every actuator resource failed: the actuators go to their safe state, and the skills and the tree see a fault (`resource lost`). When the backend is healthy again, the runtime restores only what it failed. A fault of the scenario on the same actuator stays.
- **Safety.** The emergency stop and the hardware limits are in the driver and in the robot controller, never in the skills. A skill can ask for a stop, but it must never be the thing that protects people.

A minimal driver for tests is in [Run a mission without the simulator](../guides/run-a-mission-without-the-simulator.md#-1-write-a-driver).

## 🚧 Limits

- No hardware driver is written yet.
- A backend has no start nor stop of its own: `RobotRuntime::deactivate` puts the actuators in their safe state, but the backend is not told ([ROADMAP-TEMPS-REEL.md](../../ROADMAP-TEMPS-REEL.md), P8).
- With another simulator, the commands that the skills compute do not go out: the other simulator moves the robot.

## 🔗 Next

[Resources](08-resources.md): how two skills never drive the same arm at once.
