# 🔌 Backends

[⏫ Architecture](README.md)

A lamp works with any wall socket, because the plug has a standard shape. RobotIK does the same for robots. The plug is called the hardware abstraction layer (HAL). It has a fixed shape. A simulator or a motor driver that fits it is called a backend. The robot program does not know which backend is behind the plug.

## 🧩 The plug: two interfaces

The folder `Hal/` holds only the shape of the plug, never a backend. It has two parts, because a simulator can do more than a real robot.

`RobotBackend` (`Hal/RobotBackend.hpp`) is what is the same in simulation and on hardware. It sends the commands to the motors and reads the joints back. Its methods are `attach`, `reset`, `write`, `read`, `time()` and `getHealth()`. A hardware driver implements this and nothing else.

`PhysicsWorld` (`Hal/PhysicsWorld.hpp`) is what only a simulator can do: advance its world by one period (`advance(dt)`), cast a ray, read a contact, give the pose of a free body, give the force on a link, hold or move a body. The simulated sensors, the truth of the cell and the grasp models read it with `runtime.getPhysics()`. On hardware it is null, and the code that reads it does nothing.

A backend does not see the robot class. It gets a `RobotIo` (`Hal/RobotIo.hpp`): the joint names, their commands, `control(dt)` to run the joint loops, and the places to write the measured joints and base. This view points at the arrays that the robot already has, so a physics engine that reads every joint at every small step calls no virtual method. The runtime takes the measured base after each call, and stays the only writer of what the skills read.

## 🔋 The backends today

The code that fits the plug is in `Simulation/Backends/`, below the `Robot` layer. A driver can therefore be written and tested without a robot.

| | MuJoCo (`Simulation/Backends/Mujoco/MujocoBackend`) | Another simulator (`Simulation/Backends/External/ExternalWorld`) | A hardware driver (not written) |
|---|---|---|---|
| Who moves the bodies and owns the time | MuJoCo, inside RobotIK | the other simulator ([Another simulator](../reference/external-simulator.md)) | the real world |
| `RobotBackend` of a robot | `MujocoBackend` itself (one robot), or `MujocoBackend::member(physics, prefix)` | `ExternalWorld::member(world, robot)` only | the driver |
| `PhysicsWorld` | `MujocoBackend` | `ExternalWorld`: the poses and values received; no ray, no contact, no weld | none |
| Joint commands | applied by MuJoCo | not sent: the other simulator moves the joints | sent to the motors |
| Who writes the data | the physics step | a transport: the JSON-RPC socket of the hosts, or a plugin (MicroDuck to Pollen) | the driver |

With several robots in one world, each robot gets its own `RobotBackend` from a static `member(world, robot)`, and all of them share one `PhysicsWorld`. This is why `ExternalWorld` derives only from `PhysicsWorld`: a world alone is not a robot, so its `RobotBackend` side is the class that `member` returns.

## 📜 The contract of a backend

This contract is written for the first hardware driver.

- **Time.** At each period the runtime calls `write(dt)`, which sends the commands, then `read`, which writes the measures. In simulation, the physics advances by `dt` between the two: the cell calls `PhysicsWorld::advance(dt)` once for all the robots of the world, and a robot alone does it in its own `step`. On hardware, time moves alone: `write` and `read` are two exchanges on the bus, and `time()` gives the time of the reading. A late step sends the last commands once; it does not run twice to catch up ([Time](04-time.md)).
- **Joint loops.** The joint controllers run in `RobotIo::control(dt)`. MuJoCo calls it in each of its small physics steps. A driver that sends efforts calls it in `write`, once per period; a driver that sends positions does not call it.
- **Errors.** A lost link, a drive fault or an emergency stop is reported by `getHealth()`, never thrown inside `write` or `read`. While the backend is not healthy, the runtime marks every actuator resource failed: the actuators go to their safe state, and the skills and the tree see a fault (`resource lost`). When the backend is healthy again, the runtime restores only what it failed. A fault of the scenario on the same actuator stays.
- **Safety.** The emergency stop and the hardware limits are in the driver and in the robot controller, never in the skills. A skill can ask for a stop, but it must never be the thing that protects people.

## 🚧 Limits

- No hardware driver is written yet.
- With another simulator, the commands that the skills compute do not go out: the other simulator moves the robot.
