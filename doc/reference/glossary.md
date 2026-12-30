# 📖 Glossary

[⏫ Reference](README.md)

The words of RobotIK, in simple English. The comments of the headers use them; each one is defined here once. Words are in alphabetical order inside each group.

## 🧅 The layers

| Layer | In one sentence | Folder |
|-------|-----------------|--------|
| **Package** | The simulation of a job (simulated mission, story, faults), the files that describe it (YAML, plugins) and the verdict of a run. | `include/RobotIK/Simulation/Package/` |
| **Mission** | A job for a team of robots, real or simulated: a controller, the skills, the beliefs, the dialog. No truth. | `include/RobotIK/Mission/` |
| **Cell** | Robots and objects in one physics, and the true state of this world. | `include/RobotIK/Simulation/Cell/` |
| **Autonomy** | What decides: skills, scheduler, beliefs, perception, planner. It never sees the truth. | `include/RobotIK/Autonomy/` |
| **Sim** | Scenes, robot models and YAML data for the simulator. | `include/RobotIK/Simulation/Scene/`, `Assets/` and `Config/` |
| **Robot** | One robot: its joints, sensors, actuators and kinematics. | `include/RobotIK/Robot/` |
| **Backends** | The engines that simulate the joints and the world (MuJoCo, another simulator). | `include/RobotIK/Simulation/Backends/` |
| **Hal** | What a backend implements and sees: the hardware abstraction layer. | `include/RobotIK/Hal/` |
| **Common** | Small tools every layer uses: units, errors, signals, random, conditions, the equations of wheels and of filters (Kalman). | `include/RobotIK/Common/` |

A layer only uses the layers under it; `make check-layers` checks it. Cell and Autonomy are side by side: they do not see each other, so a skill cannot read the truth. The layers are built into three shared libraries: Common, Hal and Robot form `librobotik-runtime`; Autonomy and Mission form `librobotik-autonomy`; Backends, Sim, Cell and Package form `librobotik-simulation`. Viewer, above them, forms `librobotik-viewer`: the 3D view ([The layers](../architecture/02-the-layers.md)).

## 🤖 Robot

- **Actuator**: a device that acts: a motor, a group of joints, a suction gripper. Each one is also a *resource* of the same name.
- **Backend**: what really moves the joints. In simulation it is MuJoCo; on a real robot it would be a driver. The code above does not change. A backend sees the robot only through a `RobotIo`.
- **Capture stamp**: the time a sensor measured, kept by its reading even when the reading arrives later (latency). A belief takes the stamp of the reading it comes from.
- **Blending**: the robot does not stop at a waypoint: the end of one move and the start of the next are joined by a curve. In RobotIK, a move given a *zone* (`MoveTCPSkill::setZone`) ends when the tool is that close to its goal, still moving; the next move starts from that speed: a joint move cuts the corner, a straight line turns into its goal by an arc.
- **Clock**: the one time of a mission (`Hal/Clock.hpp`). In a simulation it is the time of the physics (`SimulatedClock`), so a run does not depend on the speed of the computer; on a real robot it is the wall time (`SteadyClock`). It also gives the hour of the day (`time_of_day`): the hour of the scenario (`clock:`) in a simulation, the hour of the computer on a robot.
- **Configuration**: the values of all the joints of a robot together: it says the shape of the robot. A *waypoint* saves one.
- **Device**: a sensor or an actuator.
- **Flange**: the plate at the end of an arm, where a tool is screwed.
- **Frame**: a point and three axes, to say where something is and how it is turned. RobotIK uses Z up, metres and radians.
- **HAL (hardware abstraction layer)**: the interfaces between the robot code and the hardware or the simulator. For the joints, `RobotBackend` and `RobotIo` (`Hal/`): commands out, measures in; for the other sensors, `SensorSource` and `FrameSource`; for a simulator only, `PhysicsWorld`; and the `Clock`. A driver implements them; the skills do not change ([Backends](../architecture/07-backends.md)).
- **Holonomic base**: a mobile base that can move in any direction on the floor without a turn first. Its wheels have small free rollers: Mecanum wheels (four wheels, rollers at 45°) or omni wheels (often three wheels at 120°, the *Kiwi* layout). See [Holonomic grid](../case-studies/holonomic-grid.md).
- **Roller**: a small free wheel on the rim of a Mecanum or omni wheel. It turns on its own axle, so the wheel pushes in one direction and slides freely across it. With `physics.locomotion: dynamic`, MuJoCo builds the rollers from the wheel table ([Locomotion](04-scenario-file.md#-locomotion)).
- **Caster**: a ball or a free wheel under a mobile base. It holds the base up and slides or turns in any direction; it does not drive. A `mobile_base` lists it in `casters` ([World file](02-world-file.md#-sensors-and-actuators)).
- **Whole-body control**: one controller moves a mobile base and the arm that it carries together, so that the tool reaches a target that the arm alone cannot reach. The base is two or three more joints of the arm (forward, sideways, turn). See `MobileManipulator` and [Reach beyond the arm](../case-studies/holonomic-grid.md#-reach-beyond-the-arm).
- **Carried robot**: a robot that stands on a link of another robot, its carrier: an arm on a mobile base. Its base follows that link at each step (`attach:` of a robot, `RoboticCell::mount`). See [A robot on a robot](02-world-file.md#-a-robot-on-a-robot).
- **IK (inverse kinematics)**: finding the joint angles that put the tool at a given pose.
- **Jog**: move the robot by one small step each time a button is pushed: one joint (joint jog) or the tool along a line or about an axis (tool jog, which needs IK). See [The teach pendant](../concepts/04-teach-pendant.md).
- **Joint**: an axis between two links. *Revolute* turns (radians); *prismatic* slides (metres).
- **Jerk**: how fast the acceleration changes. A large jerk shakes the robot and wears its gears.
- **Kalman filter**: a filter that smooths noisy measures and estimates what is not measured (a speed from positions). It keeps an estimate and its doubt (a covariance); between two measures it moves the estimate and grows the doubt, and a measure moves the estimate towards it by the ratio of the two doubts. The score of a detector is not a doubt on the position: do not use one for the other. `Common/Estimation/ConstantVelocity.hpp` gives one axis with a constant speed; the people tracker uses two.
- **Kinematics**: the geometry of the robot: where each link is for given joint angles. RobotIK uses Pinocchio for it.
- **Latency**: the delay between the moment a sensor measures and the moment the reading is available.
- **Lease**: the right to use a set of resources, given all at once or not at all. It gives them back when it is released. See [Resources and arbitration](../architecture/08-resources.md).
- **Link**: a rigid part of the robot (an arm segment, the wrist).
- **Feedforward (anticipation)**: an effort computed from what the motion needs, added before any error appears. The track mode adds mass matrix × planned accelerations to its PD loop, and every joint loop adds the gravity effort, so the joint does not lag its plan. See [Joint and linear moves](../concepts/06-joint-and-linear-moves.md#-plan-the-whole-move-before-the-arm-moves).
- **Manipulability**: a number that tells how far the joints are from a singular posture (`Kinematics::requireManipulability`): the product of the singular values of the Jacobian. Near zero, the tool has lost a direction. A straight line refuses a posture under `MotionLimits::min_manipulability` (default `LINE_MANIPULABILITY`, to tune for each robot).
- **MoveJ (joint move)**: the name, on industrial robots, of a move where the joints go together from their start values to their end values. The tool follows a curve. It is fast and cannot fail on the way: use it to go from one place to another. In RobotIK: a joint trajectory, a cartesian trajectory with `path: joint`, `MoveJointsSkill`, `MoveTCPSkill`, `HomeSkill`. See [Joint and linear moves](../concepts/06-joint-and-linear-moves.md).
- **MoveL (linear move)**: the name, on industrial robots, of a move where the tool follows a straight line. The IK runs at each millimetre of the line, before the move: a line that cannot be done is refused before the arm moves. Use it near an object: approach, grasp, stroke. In RobotIK: `MoveLinearSkill`, a cartesian trajectory with `path: linear`. See [Joint and linear moves](../concepts/06-joint-and-linear-moves.md).
- **MuJoCo**: the physics engine: gravity, contacts, motor forces.
- **Noise model**: how a sensor spoils the true value: bias, random noise, rounding, limits.
- **Locomotion**: how the simulation moves a mobile base, chosen by the scenario (`physics.locomotion`): `ideal` (the wheels turn at their command at once), `kinematic` (with a delay of 50 ms), `dynamic` (MuJoCo rolls the wheels on free rollers). See [Locomotion](04-scenario-file.md#-locomotion).
- **Odometry**: the pose of a mobile base computed from the turns of its wheels (`robotik::WheelOdometry`). Its error grows with the distance, so a robot corrects it with landmarks.
- **Pace** (`Pacer`): how fast a host runs a mission: as fast as the computer can (tests, RL), in real time (the simulator), or at the rhythm of the hardware.
- **Pinocchio**: the library that computes kinematics.
- **Pose**: a position plus a rotation.
- **Quintic**: a curve given by a polynomial of degree 5. RobotIK used it as its time law before Ruckig; it stays as a fallback: see *Smooth move*. For a move of length Δ in a time T, the peaks are a speed of 1.875·Δ/T, an acceleration of about 5.77·Δ/T² and a jerk of 60·Δ/T³. A longer move time makes the peaks smaller.
- **Overlap**: two resources that share a joint, such as the group `head` and the group `body`. Two skills cannot hold them together. See [A part and its whole](../architecture/08-resources.md#-a-part-and-its-whole).
- **Resource**: something a skill reserves to run (the arm, the gripper, the camera). Two skills cannot hold the same resource. A failure makes a resource unavailable. A device is the resource `<robot>.<device>`: `left.arm` is the arm of the robot `left`.
- **Robot clock**: the time of a robot, given by its backend after each step: the simulated time, or the stamp of the last reading on hardware. In a cell, the decisions read one *clock* for all the robots (see **Clock**).
- **RobotIo**: what a backend reads and writes of one robot: the joint names, their commands, the measured positions and the base. A view on the arrays of the robot, without the robot class.
- **Sensor**: a device that measures: camera, IMU (motion), lidar (distance), force-torque.
- **SPSC queue (single producer, single consumer)**: a ring of slots reserved in advance, where one thread writes and another one reads, without a lock and without allocation. Planned between the real-time cycle and a network transport (DDS, gRPC) ([Sensors and communication](../architecture/07-backends.md#-sensors-and-communication)).
- **Sensor source**: the driver that gives the values of an IMU, a range scanner or a force-torque sensor on a real robot (`SensorSource`, TypedSensor.hpp). Without one, the sensor computes its values in the simulator. The code that reads the sensor does not know which one.
- **Frame source**: what gives the images of a camera: the renderer of the simulator, a real webcam, a test that makes pixels (`FrameSource`, Camera.hpp). The code that reads the images does not know which one.
- **SI units**: metres, seconds, radians, newtons. The types carry them (`Seconds`, `Radians`...), so a length cannot be given for an angle.
- **Singular posture**: a posture where the tool cannot move in some direction (for example two axes of the wrist in line). Near it, a small move of the tool needs a very fast joint. A straight line (MoveL) that passes near one is refused.
- **Smooth move (quintic, rest-to-rest)**: a move of a joint that starts and ends at zero speed, with no jerk; its curve is a polynomial of degree 5. The trajectory player moves the joints this way between two waypoints.
- **TCP (tool centre point)**: the working point of the tool (the tip of the brush, the centre of the suction cup).
- **Teach pendant**: the hand-held box an operator uses to jog a robot, save waypoints and replay them. RobotIK has one in the simulator and in C++ (`TeachPendant`). See [The teach pendant](../concepts/04-teach-pendant.md).
- **Time law** (French: *loi horaire*): how far along its path a move is at each time, from 0 at the start to 1 at the end. The path says where the tool goes; the time law says when it is at each point. RobotIK computes it with the Ruckig library, under the speed, acceleration and jerk of each joint (a double S profile): see [Joint and linear moves](../concepts/06-joint-and-linear-moves.md#-the-time-law-speed-acceleration-and-jerk).
- **Trajectory**: an ordered list of waypoints of one kind (`JointTrajectory` or `CartesianTrajectory`). A `TrajectoryPlayer` replays it; a `x.trajectory.yaml` file keeps it. See [Waypoints and trajectories](../concepts/05-waypoints-and-trajectories.md).
- **URDF**: an XML file that describes a robot: its links, joints and shapes.
- **Waypoint**: one target to reach, with a name and, if you want, the time to reach it: the value of joints (a joint waypoint) or the pose of a link (a cartesian waypoint). See [Waypoints and trajectories](../concepts/05-waypoints-and-trajectories.md).

## ⏲ Real time and the libraries

- **Allocation (heap allocation)**: asking the system for memory while the program runs (`new`, `malloc`, a `std::vector` that grows). Its duration is not bounded, so the control loop of a robot must not allocate. RobotIK reserves the memory before the robot runs. See [The real-time core](../architecture/14-the-real-time-core.md).
- **Control period** (`dt`): the time between two steps, often 10 ms in the simulator and 1 to 10 ms on a robot.
- **Driver**: the code that talks to real hardware over a bus (serial, CAN, EtherCAT, USB): a backend that sends the commands to the motors and reads the joints, or the source of a sensor. Only the USB camera of the Webcam tutorial is written.
- **Handle**: a small number that stands for a joint, a link or a resource, found once by its name (`JointId`, `Revolute`, `LinkRef`, `ResourceId`). Code that runs at every step uses the handle, because a search by name is slow and its time grows with the number of names.
- **Real time**: a program is real time when its slowest step still finishes before the next control period. It is about the worst case, not the average speed. See [The real-time core](../architecture/14-the-real-time-core.md).
- **Shared library**: a file of compiled code (`.so` on Linux) that several programs load at run time. RobotIK builds three for its layers: `librobotik-runtime`, `librobotik-autonomy` and `librobotik-simulation`; `librobotik-viewer` draws a simulation in 3D, `librobotik-c` gives them a C interface for other languages, and `librobotik-viewer-c` gives the view to that interface.
- **Stage (of a runtime)**: where a `RobotRuntime` is in its life. `CONFIGURED`: devices and backend may be added. `PREPARED`: the memory of the loop is reserved, nothing may be added. `ACTIVE`: the robot runs, and a step allocates nothing. See [The robot](../architecture/05-the-robot.md#-the-life-of-a-runtime).
- **Step**: one turn of the control loop: decide, send the commands, let the time pass, read the measures, sample the sensors. See [One step of a run](../architecture/03-one-step.md).
- **Step status** (`StepStatus`): what one step of a robot answers instead of throwing: `OK`, `UNHEALTHY` (the backend lost the robot) or `INVALID_PERIOD` (a step of zero or negative time).
- **Structure of arrays (SoA)**: storing one array per field (all the positions, then all the speeds) instead of one object per joint. The loop over the joints reads contiguous memory, which is fast. `JointSet` stores the joints this way.
- **Witness program**: the small motor program that `make rt-witness` builds with `librobotik-runtime` alone and runs, to prove that the robot code needs no simulator and that its loop does not allocate. See [Documentation tools](../tools/README.md#-check-the-build).

## 🔩 Motors and sizing

Words of [Size the motors of an arm](../guides/size-arm-motors.md).

- **Armature**: in MuJoCo, an inertia added on a joint axis to stand for the rotor. The MuJoCo backend of RobotIK adds 0.1 kg·m² to each joint, unless `MujocoOptions::exact_inertia` is set.
- **Continuous torque**: the torque a motor gives all the time without overheating. The RMS torque of a cycle must stay below it, with a margin.
- **Gearbox** (reducer): the gears between a motor and a joint. Its ratio $N$ divides the speed and multiplies the torque; its efficiency $\eta$ (below 1) is the part of the power it passes.
- **Gravity torque**: the torque a joint must give to hold the bodies after it against their weight, with no move. It is largest when the arm is stretched horizontally.
- **Inertia ratio**: the inertia of the load seen from the joint divided by the rotor inertia seen from the joint. Below about 10, the joint loop is simple to tune.
- **Inertia** (moment of inertia): how hard it is to change the turning speed of a body about an axis, in kg·m². It grows with the mass and with the square of the distance to the axis.
- **Mass matrix** ($M(q)$): the inertia of the whole arm, one row and one column per joint. Its diagonal term is the inertia that one joint moves; the other terms say how the acceleration of one joint loads the others. It changes with the posture.
- **Natural frequency**: the frequency at which an arm that is not rigid swings after a shock. The jerk limit keeps the moves from exciting it.
- **Parallel axis theorem**: the inertia of a body about an axis is its inertia about a parallel axis through its centre of mass, plus its mass times the square of the distance between the two axes.
- **Peak torque**: the largest torque a motor gives, for a short time only. The peak of a cycle must stay below it.
- **RMS torque** (root mean square): the square root of the mean of the squared torque over a cycle. It says how much the cycle heats the motor.
- **Rotor inertia**: the inertia of the turning part of a motor. Seen from the joint, through a gearbox of ratio $N$, it is $N^2$ times larger.
- **Torque**: what makes a joint turn, as a force makes a body move: a force times its lever arm, in N·m. 10 N at 1 m gives 10 N·m.

## 📦 Assets and packages

- **Asset**: a file a robot project reuses: a robot model, a tool, an object.
- **Asset pack**: a folder of assets with a `pack.yaml` file that lists them, with a version and a license. A model is named `pack_id.key`, for example `robotik.tools.vacuum` ([Asset packs and robot files](03-asset-packs.md)).
- **Mesh**: a file of triangles that gives the shape of a link or of an object: STL, OBJ, COLLADA or glTF in RobotIK. A URDF file names it in `<mesh filename="..."/>` ([The URDF file of a model](03-asset-packs.md#-the-urdf-file-of-a-model)).
- **Scheme**: the start of a file name that says where to look: `asset://` (a pack), `package://` (a ROS package), `plugin://` (the plugin), `user://` (the folder of the user). The resolver turns it into a path when the world loads ([The names of the files](03-asset-packs.md#-the-names-of-the-files-in-a-robot-file)).
- **Robot file**: a file `x.robot.yaml` that gives one or more robots: a model with its home position, its sensors and its actuators. A world entity names it with `use:` and changes some of its fields ([The robot file](03-asset-packs.md#-the-robot-file)).
- **Manifest**: a small file that describes a folder: what it contains, its version, what it needs. `pack.yaml` is the manifest of an asset pack, `plugin.yaml` the manifest of a plugin package.
- **Package (plugin package)**: a folder with a `plugin.yaml`, a shared library, and its `worlds/`, `scenarios/`, `experiments/`, `data/`. Paths in its files start at this folder.
- **Plugin**: a shared library (`.so`) that adds a demo to RobotIK: its skills, its scenario logic, its panels. It talks to the host through a C border (ABI) only.
- **ABI**: the C functions and structures between a plugin and its host. No C++ type crosses it, so a plugin built apart still works.
- **Host**: the program that loads plugins: `robotik-sim` (window) or `robotik-run` (command line, no window).
- **Headless**: without a window or a GPU, as in continuous integration.
- **View** (3D view): the picture of a simulation, drawn by `librobotik-viewer` (`RenderedScene`). It attaches to the feed of a simulation (`SceneFeed`) before the first step or during the run, and detaches at any time; without one, the run is headless. A grid of views (`Mosaic`) shows the copies of a learning pool side by side ([Show a simulation in a window](../guides/show-a-simulation-in-a-window.md)).

## 🎯 Mission

- **Agent**: something that maps an observation to an action: a learned policy, a fly brain, a scripted player.
- **Behavior tree**: a tree of small actions and conditions, ticked again and again, that decides what the robot does next. RobotIK uses BlackThorn; the file: [The behavior tree file](05-behavior-tree-file.md).
- **Approach speed**: the speed of a person toward the robot: positive when the person comes nearer, negative when it goes away. See [Perceiving people](../concepts/10-perceiving-people.md#-who-comes-the-speed-toward-the-robot).
- **Belief**: what the robot thinks is true about an object (its pose, if it is held) or a person (its position, its speed). Beliefs live in the `Beliefs`. They can be wrong or old.
- **Embedding**: a list of numbers a network gives for a face; two faces of the same person give near lists. See [Perceiving people](../concepts/10-perceiving-people.md#-who-it-is-the-face).
- **Existence confidence**: how sure the robot is that an object it tracks is there, from 0 to 1. Each picture gives an evidence: 1 for a detection, 0 when the object should show and does not, none when it cannot show (out of view, hidden by another detection, too far). The confidence moves slowly towards the evidence, so one bad picture does not change it much (0.9 becomes 0.74); a long time without evidence does not make the next one weigh more. A hysteresis then says if the object is confirmed: it enters at 0.75 after three detections and leaves at 0.35. It is not the score of the detector, and not the doubt on the position. `Common/Estimation/Existence.hpp`; the beliefs use it with `perception.tracking: true`, a condition reads it with `(confirmed o)`.
- **Hysteresis**: a margin that stops a decision from changing back and forth near a threshold (the robot looks at another person only when that person is clearly more important).
- **Belief error**: the gap between a belief and the truth, measured by the conditions `believed`, `belief_error` and `base_error`. See [Check what the robot believes](04-scenario-file.md#-check-what-the-robot-believes).
- **Controller**: what decides in a mission: a behavior tree, a PDDL planner, a GRAFCET, or the scenario logic.
- **Role**: what a robot is for (what it serves, where it rests), without the steps. See [A role instead of a script](../concepts/13-roles.md).
- **Agenda**: the goals of a mission, in order: its duties, the requests of persons, what it keeps true, then its rest.
- **Kept goal**: what must stay true (`keep: (tidy ?toy)`). The robot restores it each time it becomes false. See [What must stay true](../concepts/13-roles.md#-what-must-stay-true).
- **Recipe**: a behavior tree or a GRAFCET, with the goal it achieves. A robot with a role runs it when somebody wants this goal, and plans when it fails. See [Recipes](../concepts/13-roles.md#-recipes-when-somebody-knows-the-way).
- **Knowledge** (`Knowledge`): what the robot believes, as facts of its PDDL domain: true, false or unknown. It keeps nothing: it reads the beliefs, the facts of the scenario and the rules each time somebody asks. See [How a mission decides](../architecture/16-how-a-mission-decides.md#-one-answer-to-is-it-true).
- **Neuro-symbolic**: a program that joins a learned model, which reads words or images, and logic, which plans and deduces. In RobotIK the language model fills forms, and PDDL and Prolog do the rest. See [Which piece for which job](../concepts/14-which-piece-for-which-job.md#-who-decides-what).
- **Observer**: a small C++ function that says whether a predicate is true, from the beliefs and from what the robots measure. The usual ones are in `robotik::observers`.
- **Rule**: a predicate computed from other predicates: a `:derived` rule of the PDDL domain, a file in Prolog, or C++. See [Rules](../concepts/08-pddl-planner.md#-rules-what-follows-from-what-the-robot-knows).
- **Supervisor**: the part of a mission that chooses the next goal of the agenda and the method to reach it: a recipe, a plan, or a question to a person.
- **GRAFCET** (IEC 60848): the chart of automation engineers. Steps do actions; a transition between steps fires when its condition, the *receptivity*, is true. A **GEMMA** is a GRAFCET of several graphs (safety, control, production) for the start and stop modes of a machine. See [GRAFCET](04-scenario-file.md#-grafcet).
- **Liveness** (vivacité): a cell is live when it can never block. `robotik-run --check` looks for a blocking of the GRAFCET. See [Check that the GRAFCET cannot block](04-scenario-file.md#-check-that-the-grafcet-cannot-block).
- **Cycle time, critical circuit**: the cycle time is the time between two parts once the cell runs steadily. The critical circuit is the loop of operations that sets it; only a faster operation on it shortens the cycle. `robotik-run --flowshop` measures both. See [Cycle time](04-scenario-file.md#-cycle-time).
- **Description (`Desc`) and specification (`Spec`)**: two kinds of plain data. A *description* says what exists and is built once (`EntityDesc`, `CellDesc`). A *specification* says what is asked: a goal, a behaviour, a level of simulation (`MissionSpec`, `PlannerSpec`, `SkillSpec`).
- **Detector**: an algorithm that finds objects in an image (color blobs, AprilTags, a neural network).
- **ECS (entity, component, system)**: a way to store data. An *entity* is an id, a *component* is plain data put on it, a *system* is a loop over the entities that have some components. Fast, because data of one kind sits side by side. Compages stores the world this way.
- **Fault**: a failure, scripted or random, of a resource (a camera that stops, a gripper that drops).
- **Fidelity**: how real a part of the simulation is, on three axes (`Robot/Fidelity.hpp`). *Physics* (`PhysicsFidelity`): `abstract` (an object follows the tool), `rigid`, `contact`. *Perception* (`PerceptionFidelity`): `truth`, `noisy_truth`, `sensed` (see *perception fidelity*). *Localization* (`LocalizationFidelity`): `truth`, `plugin`.
- **Grasp model**: how the simulation makes a gripper hold an object, for a given physics fidelity.
- **Ground truth**: the real state of the simulated world. Metrics, assertions and RL rewards may read it. Skills, observers and scenario logics read beliefs instead, unless the scenario asks for a truth fidelity.
- **Localization**: where the base pose a skill reads comes from. `truth`: the true base, copied (a mock). `plugin`: an algorithm of the plugin estimates it. Sensors and truth queries always use the true base. See [Localization](04-scenario-file.md#-localization).
- **Memory (of the robot)**: the facts the robot wrote about what it did (`greeted_person_2 = 1`), read by the condition `(memory k)`. They are beliefs, not truth.
- **Mobile base**: the part of a robot that rolls on the floor. Its wheels are one actuator, `mobile_base` (`robotik::MobileBase`): a skill gives the velocity of the base (forward, sideways, turn) and the actuator finds the speed of each wheel with the table of the wheels (`robotik::WheelLayout`). See [Sensors and actuators](02-world-file.md#-sensors-and-actuators).
- **Mission**: a job for a team of robots: a controller, the scheduler of the skills, the beliefs, the dialog. The `Mission` class runs it on a `RoboticCell`, on real robots or in the simulator; it reads no truth.
- **Simulated mission** (`SimulatedMission`): a mission that owns its cell, in the simulator. It adds what only a simulation has: the physics and the truth, the story of the people, the faults it injects, the beliefs it may copy from the truth, and the scenario logic.
- **Perception fidelity**: where beliefs come from. `truth`: the simulator writes the true pose (a mock, as when a car simulator gives the lane marks instead of an image). `noisy_truth`: the true pose with noise, delay and misses. `sensed`: real detectors on the images. The run report says which one was used.
- **Preemption**: a request of higher priority takes the resources of a running skill. The scheduler preempts all the holders of a request or none. A preempted skill that may wait starts again later.
- **Robotic cell (cell)**: the place where robots work, as in a factory: robots, objects, one physics, and the true state of this world. The `SimulatedCell` class holds it; it decides nothing. Its part that also exists on real robots is the **robot team**.
- **Robot team**: the robots of a cell that move together, with their shared resources, the devices of the cell and one clock. At each step, every robot sends its commands, the shared physics moves once, then every robot reads its measures. The `RoboticCell` class holds it, without physics engine nor 3D world; `SimulatedCell` derives from it.
- **Cell context** (`CellContext`): what decides for the whole cell reads: the beliefs, the time, the robots (read only) and the devices of the cell, with no robot chosen. The planner, its observers, the conditions of a tree and the skills of the cell read it. See [Cells and factories](../concepts/11-cells-and-factories.md).
- **Cell skill** (`CellSkill`): a skill that drives no robot, but devices of the cell or of a plugin (a belt). It gets the cell context.
- **Devices of the cell**: the sensors and actuators fixed to the cell, not to a robot (a camera above the table): world file `cell:`, resources `cell.<device>` ([world file](02-world-file.md#-devices-of-the-cell)).
- **Run (of a skill)**: one execution of a skill, from its request to its end. Its ticket is a `RunId`.
- **RunId (ticket)**: what `request` returns: the skill and the number of the request. A caller reads and cancels its own run with it.
- **Scenario logic** (`ScenarioLogic`): the C++ part of a scenario: its skills, its metrics, what it does at each step.
- **Scheduler**: decides which requested skills can run now (resources, priorities) and runs them.
- **Skill**: one behaviour of the robot (move to a pose, grasp, dip a brush). A skill reads only its `RobotContext`: the cell context plus the robot it drives. A skill with `?` in its name, `Grasp(?object)`, serves every object ([One skill for every object](../concepts/07-skills-and-behavior-trees.md#-one-skill-for-every-object)).
- **Stopping**: the state of a cancelled or preempted run that keeps its resources until the skill says the robot is safe.
- **Track**: one person followed from image to image by the tracker, with a position, a speed and an id; its belief is `person_<id>`. See [Perceiving people](../concepts/10-perceiving-people.md#-the-same-person-from-image-to-image-the-tracker).
- **Writer**: who sends the commands now: the skill that the scheduler ticks, or a command outside the skills. An actuator refuses a command from a writer that does not hold its resource.

## 💬 Dialog

- **Dialog**: people talk to a robot and a language model chooses what the robot does, in the `dialog:` block of a scenario. See [Talking to the robot](../concepts/09-talking-to-the-robot.md).
- **Dialog tool**: a C++ function that the language model may call (`DialogTools::bind`). Its parameters are the values the robot asks for; it returns a `Launch`. Not the tool of an arm (end effector).
- **Language model (LLM)**: a program that reads and writes text and calls functions. RobotIK speaks to Claude, OpenAI, Mistral and local models (Qwen through Ollama). Its settings are in `x.llm.yaml`, in `data/llms/` or `~/.config/robotik/llms/`.
- **Launch**: what a dialog tool asks the mission to do: run a skill, give a goal to the planner, say words, or refuse.
- **Prompt**: the text sent to the language model: the role of the robot, the rules, the beliefs in words, the conversation.
- **Scripted model**: a language model that plays the replies of a file (`x.dialog_script.yaml`): the same at each run, without network. The tests use it.
- **Reply**: the skill of a robot that runs while its language model prepares its answer. The time goes on meanwhile; the skill fails with `model_error` when the model does not answer.
- **Token**: the unit of text of a language model, about three quarters of a word. `max_tokens` limits a reply.

## 🧠 Planning

- **Action (PDDL)**: a step the planner may choose, with its parameters, preconditions and effects.
- **Atom / literal**: a fact such as `(holding gripper red_cube)`; a literal is an atom or its negation.
- **Binding**: links a PDDL action to the skills that do it.
- **Domain**: the PDDL file that lists types, predicates and actions.
- **Effect**: what an action makes true or false. RobotIK checks it on the beliefs after the step; with `verify: observed`, only a belief seen again after the start of the step counts.
- **GOAP** (Goal-Oriented Action Planning): a planner of video games. From the goal it builds a graph of states linked by actions, and an A* search finds the cheapest plan. RobotIK has no GOAP; `planner.method: search` does the same job with Kairos ([Without search: a tree grown from the goal (PA-BT)](../concepts/08-pddl-planner.md#-without-search-a-tree-grown-from-the-goal-pa-bt)).
- **Kairos**: the PDDL planner RobotIK uses.
- **Observer**: a function that tells whether a predicate holds, from the beliefs, never from the ground truth.
- **PA-BT** (Planning and Acting with Behavior Trees): `planner.method: pabt`. No search, unlike GOAP: a reactive behavior tree grows backwards from the goal during the run, each false condition getting the actions that make it true ([Without search: a tree grown from the goal (PA-BT)](../concepts/08-pddl-planner.md#-without-search-a-tree-grown-from-the-goal-pa-bt)).
- **PDDL**: a language to describe a planning problem: what can be done and what is wanted.
- **Plan**: the list of actions the planner found. Steps that do not depend on each other run together.
- **Predicate**: the name of a kind of fact (`holding`, `in`).
- **Replan**: plan again when a step fails or an effect is not seen.

## 🎬 Scenarios and runs

- **Actor**: an entity of the world that moves by itself, a person or a vehicle. The story moves it; no skill commands it and no physics acts on it ([actors](02-world-file.md#-actors)).
- **Assertion**: a condition checked during or at the end of a run (`(inside red_cube box)`), with a verdict: passed, failed, pending, or not applicable (its `when:` was false).
- **Case**: one variant of an experiment (a scenario plus overrides).
- **Condition**: a question about the run, in the notation of PDDL: `(< time 30)`, `(inside red_cube box)`, `(and ... )`. The operator comes first, inside parentheses. RobotIK reads it once when the scenario loads and refuses an unknown name ([conditions](04-scenario-file.md#-conditions)).
- **Event (of a story)**: a list of actions that one actor plays when a condition becomes true ([events](07-story-file.md#-events)). Not a host event of a plugin.
- **Experiment**: several cases, each run with several seeds, compared.
- **Buffer**: what holds the parts between two cells of a factory (a belt, a shelf), with a capacity and a transit time ([factory file](09-factory-file.md)).
- **Cycle time**: the time between two parts at the end of a line that runs at full speed. Its slowest machine, its bottleneck, sets it. See [Cells and factories](../concepts/11-cells-and-factories.md#-the-cycle-time-a-flowshop-in-max-plus-algebra).
- **Factory**: several cells, each a scenario with its own physics, joined by buffers and run on one clock (`x.factory.yaml`, run by `robotik-run`).
- **Flowshop**: a factory where every part visits the same machines in the same order. Its cycle time comes from max-plus algebra; TimedPetriNetEditor opens its table (`.flowshop`).
- **Input**: what changes from one run of a scenario to the next (`arrival`, `host_here`), declared with its limits in `inputs:`. The run chooses its value; the files read it as `${input.x}`, the conditions as `(input x)` ([Inputs](04-scenario-file.md#-inputs)).
- **Metric**: a named number a run publishes (`time`, `laps`).
- **Outcome**: why a run ended: success, failure, timeout, stop condition.
- **Pairwise** means that every valid pair of values from two different inputs appears in at least one [selected case](../concepts/02-worlds-scenarios-experiments.md#-how-greedy-pairwise-selection-works).
- **Place**: a named point of the floor in a story (`counter: [1.6, 0.0]`), a target of the moves.
- **Run report**: what a run leaves: outcome, verdicts, metrics, seed, and how real it was (physics and perception fidelity).
- **Scenario**: a world plus what happens in it (controller, faults) and how it is judged (timeout, assertions).
- **Seed**: the number that fixes all random draws. Same seed, same run.
- **Slot**: one piece of the meaning of a sentence, named by the scenario (`name`, `host`, `time`). A sentence tells a value for a slot or asks for it: `(told woman name)`, `(asked robot time)` ([what a sentence means](07-story-file.md#-what-a-sentence-means)).
- **Story**: what the actors of the world do during a scenario: places, variables and events, in the `story:` section of the scenario file ([the story](07-story-file.md)).
- **Utterance**: a sentence an actor or a robot said, with its id, its text, whom it was said to, when, and the slots it tells and asks: `(said woman hello)`.
- **World**: the file that lists what exists at the start: robots, tools, objects and their poses.

## 🎲 Learning

- **Environment**: a world an agent learns in: reset, step, reward.
- **Episode**: one try, from a reset to the end.
- **Observation / action**: the numbers an agent receives / sends.
- **Policy**: a learned agent, often a neural network (ONNX file).
- **VLA** (vision-language-action model): a large network that reads camera images and a sentence and gives the next joint commands (π0, GR00T). In RobotIK it takes the place of a skill.
- **World model**: a network that predicts the next images or states of the world from the present ones and an action. In RobotIK it can be used inside a skill.
- **Privileged observation**: a value taken from the ground truth; a real robot could not measure it.
- **Reward**: the score of a step.
