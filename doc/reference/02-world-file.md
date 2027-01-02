# 🌍 The world file

[⏫ Reference](README.md)

![The files of a plugin: the world file is framed; a scenario names it, and it takes its robots from an asset pack.](images/files-world.svg)

A world file (`x.world.yaml`) says what exists before a run starts: the robots, the tools, the objects, the people, the devices of the cell. It says nothing of what happens: that is the [scenario](04-scenario-file.md), which names its world. Several scenarios can share one world. The robots and the 3D models come from [asset packs](03-asset-packs.md), named by an id. Why a world, a scenario and an experiment are three files: [Worlds, scenarios and experiments](../concepts/02-worlds-scenarios-experiments.md).

## 🧊 Entities

The world is a list of **entities**. Each has an `id`, a `type`, a 3D model or a primitive shape, and a pose.

```yaml
world:
  id: painting_lab
  floor: { friction: 0.8 }             # a physical floor for free bodies

  entities:
    - id: robot
      type: robot
      model: robotik.robots.generic.arm6.robot_6axis
      home: { joint1: 0.0, joint2: 0.3, joint3: 1.3, joint4: 0.0, joint5: 1.54, joint6: 0.0 }
      actuators:
        arm: { type: joint_group }

    - id: brush
      type: tool
      model: robotik.tools.default
      attach: { parent: robot.flange, frame: tool_mount }

    - id: easel
      type: body
      model: robotik.painter.easel
      physics: free
      friction: 0.6
      pose: { position: [0.65, 0.0, 0.0], rpy: [0.0, 0.0, 3.141592653589793] }

    - id: canvas
      type: body
      shape: { type: box, size: [0.02, 0.40, 0.50] }
      mass: 0.5
      physics: free
      attach:
        parent: easel.canvas_mount
        transform: { position: [0.011, 0.0, 0.251] }
```

| Type | What it is | Physics |
|------|------------|---------|
| `robot` | A robot you control (one or more, see [Several robots](#-several-robots)). Keys: `home`, `joints`, `sensors`, `actuators`, `groups`, `aliases`, `hardware` | Its chain, fixed at its `pose` |
| `tool` | A tool. It keeps its identity once mounted and brings its own actuators and sensors | Hangs on the flange |
| `body` | A simulated rigid body: a URDF model (`physics: free` or `fixed`) or a box (`free`, with `mass`) | Yes: gravity, contacts, friction |
| `prop` | A kinematic object: it does not move, unless the robot grasps it. Shape `box` or `container` (open box) | No |
| `actor` | A person or a vehicle that the [story](07-story-file.md) of the scenario moves. A glTF `model` with clips, a `box`, both or neither ([Actors](#-actors)) | No |

`home` gives the position held at each reset, joint by joint, in SI units: radians for a joint that turns, metres for a joint that slides. The reader takes the kind of each joint from the URDF of the `model`; a joint that the model does not have is a load error.

`aliases` gives other names to the joints, for the C++ that `robotik-gen` writes: `aliases: { shoulder: joint2 }` ([Compile a robot](../guides/compile-a-robot.md#-choose-better-names)). The simulation, the skills and the trees do not use them. A joint that the model does not have is a load error.

`hardware` describes the motors of the real robot and what its machine must have at the start. The simulation does not use it ([Compile a robot](../guides/compile-a-robot.md#-describe-the-motors)):

| Key | Value |
|---|---|
| `motors` | For each joint: `id` (its number on the bus, required), `ratio` (turns of the motor for one turn of the joint, 1 by default), `reversed` |
| `revision` | Revision of the mechanics that the machine must give |
| `require` | A list: `serial`, `calibration`, `motors` (the driver says which motors answer) |

`joints` gives the largest acceleration and jerk of some joints, for the planner of the moves ([Joint and linear moves](../concepts/06-joint-and-linear-moves.md#-the-time-law-speed-acceleration-and-jerk)). A URDF file gives the speed of a joint, but not these two values. Take them from the data sheet of the motor, or compute them ([Size the motors of an arm](../guides/size-arm-motors.md)). The unit is the unit of the joint: rad/s² and rad/s³ for a joint that turns, m/s² and m/s³ for a joint that slides.

```yaml
- id: robot
  use: robotik.robots.generic.arm6.arm_6axis
  joints:
    joint1: { acceleration: 5.0, jerk: 50.0 }
    joint2: { acceleration: 4.0 }            # jerk derived: 4.0 / 0.4 = 10 rad/s³
```

A joint not named, or a value not given, keeps a cautious estimate: the acceleration is the speed divided by 0.4 s, and the jerk is the acceleration divided by 0.4 s. The run report lists these joints (`estimated_limits` in `--report`, and a line `estimated acceleration and jerk:` in the console). A value that is not positive, a key other than `acceleration` and `jerk`, or a joint that the model does not have is a load error.

Use a `prop` when you want a simple, exact scene. Use a `body` when physics matters: "does the easel slide when the brush pushes it?".

Any entity may also have a `kind`: its type for the PDDL planner (`kind: cube`). Only entities with a `kind` are objects of the planning problem ([The PDDL planner](../concepts/08-pddl-planner.md#-what-goes-where)). Its `color: [0.9, 0.1, 0.1]` (red, green, blue in [0, 1]) is what a view draws, and also what the planner knows: a goal may name `(red ?x)` ([What the world file says](06-pddl-planner.md#-what-the-world-file-says)).

## 🏷 Models are asset ids

`model: robotik.robots.generic.arm6.robot_6axis` is not a path. It is `<pack>.<model>`: the file is found in an **asset pack** (`data/packs/robotik.robots.generic.arm6/pack.yaml`). An entity can also take a ready robot with `use:` (`use: robotik.robots.generic.arm6.arm_6axis_camera`) and change its `home`, its sensors or its actuators. The keys of a pack, the robot file and the rules of `use:` are in [Asset packs and robot files](03-asset-packs.md).

A world may place the same robot twice: each device belongs to its robot, so both arms of `demos/DualArm` have a `wrist_camera` and an `arm`. A scenario names them with the robot id first, `left.wrist_camera` ([Several robots](#-several-robots)).

## 📎 Attach an entity to another

`attach.parent` names an entity, or one of its links: `easel.canvas_mount` is the link `canvas_mount` of the easel URDF. `transform` places the entity in that frame. For a free body, this is only the start pose: physics decides after that.

The URDF describes a *model*. The world describes an *instance*: where it is, and on what it depends.

## 🔧 Tools

A tool is mounted by one of its links on a link of the robot, as `attach:` says: `{ parent: robot.flange, frame: tool_mount }`. These two names are the defaults; a tool with other links names them (`{ parent: arm.link6, frame: drill_mount }`). A link that the URDF does not have is a load error. Only one tool is mounted on a robot at a time. Tools declared without `attach` are **in storage**: not built, but the simulator **Teach Pendant** panel can mount one instead. Details in [Tools and frames](../concepts/03-tools-and-frames.md).

```yaml
    - id: vacuum
      type: tool
      model: robotik.tools.vacuum
      attach: { parent: robot.flange, frame: tool_mount }
      actuators:
        gripper: { type: vacuum }
    - { id: drill, type: tool, model: robotik.tools.drill }    # in storage
```

A tool that works **by contact** (a drill on its workpiece, a probe) lists what it may touch. Its contacts with these entities are its work, not collisions (`collision_count` does not count them); any other contact still counts. From the DualArm tray cell:

```yaml
    - id: right_drill
      type: tool
      model: robotik.tools.drill
      attach: { parent: right.flange, frame: tool_mount }
      # The drill works on the tray: touching it is not a collision.
      touches: [tray]
```

Only a tool has `touches`, and each name must be another entity of the world; otherwise the world is refused.

## 🦾 A robot on a robot

A robot may stand on a link of another robot, as an arm on the deck of a mobile base (a mobile manipulator). Give it `attach:` in place of a pose: `parent` names the carrier and its link, `transform` places the base of the carried robot in that link. From the LineFollower grid:

```yaml
    - id: base
      use: robotik.robots.generic.holonomic.mecanum_base
      pose: { position: [0, 0, 0.1] }
    - id: arm
      use: robotik.robots.generic.arm6.arm_6axis
      attach: { parent: base.base_link, transform: { position: [0, 0, 0.12] } }
```

After each step, the base of the arm follows the link of the base: the true base from the true link, the estimated base from the estimated one. So the skills, the sensors and the view of the arm see it where the base carries it. Each robot keeps its own joints, its own devices and its own resources (`arm.arm`, `base.drive`). How the arm moves depends on the [locomotion](04-scenario-file.md#-locomotion) of the scenario:

| Level | The joints of the arm | The arm and the base |
|-------|-----------------------|----------------------|
| `ideal`, `kinematic` | reach their commands at once (`KinematicJoints`), without mass | the arm rides the base; no force between them |
| `dynamic` | move by their motors in MuJoCo | one MuJoCo model: the arm hangs from the deck, its mass weighs on the base |

The carrier must be a robot declared before the carried robot, and it may not be carried itself: robots nest one level. A carried robot has no `frame` and no `pose`. A link that the carrier does not have stops the start with its name. In C++ the same mount is `RoboticCell::mount(arm, base, "base_link", offset)`: it works for real robots too.

## 🚶 Actors

An actor is a person, an animal or a vehicle that moves by itself in the world: a visitor in a hall, a forklift in a warehouse. No skill commands it and no physics moves it. The [story](07-story-file.md) of the scenario says where it goes and what it says. From the Reception demo (`demos/Reception/worlds/hall.world.yaml`):

```yaml
    - id: woman
      type: actor
      model: robotik.reception.woman
      pose: { position: [8.0, 0.4, 0.0], rpy: [0.0, 0.0, 3.14159] }
      actor:
        height: 1.6
        walk_speed: 1.2
        model_yaw: 3.14159          # the model faces -z of its file
        clips: { idle: Idle, walk: Walk, run: Run, talk: Idle }
```

An actor faces +X of its frame and turns about Z, like a mobile robot. Its `pose` is where it stands, its feet on the floor. `randomize` shifts it per seed, as for a prop.

The `model` is a glTF or GLB file with skinned clips (Idle, Walk...), as an asset id or a path of the package. A glTF file is Y up and faces +Z; the simulator turns it to Z up and +X, then by `model_yaw`. Without a view (headless), the model is not loaded. The people of the Reception demo are made with MakeHuman ([demos/Reception/README.md](../../demos/Reception/README.md)). A `shape: { type: box, size: [...] }` draws a box instead of a model. With neither, the actor is a point that only the story knows.

| Key of `actor:` | Value | Default |
|-----------------|-------|---------|
| `height` | Height of the body (m). It places the `head` frame | `1.75` |
| `radius` | Radius of the body seen from above (m) | `0.25` |
| `walk_speed` | Speed of `walk` (m/s) | `1.3` |
| `run_speed` | Speed of `run` (m/s) | `3.0` |
| `turn_rate` | Fastest turn (rad/s) | `3.0` |
| `turn_radius` | Smallest circle it walks on (m) | `0.4` |
| `model_yaw` | Turn of the model about Z so that it faces +X (rad) | `0` |
| `model_scale` | Scale of the model | `1` |
| `fade` | Time a clip takes to fade into the next one (s) | `0.3` |
| `clips` | Clip of the file for each role: `idle`, `walk`, `run`, `talk`, and the roles of `play` | none: the role is the clip name |
| `frames` | Named points of the body, in its frame: `{ head: [0, 0, 1.65], hand: [0.3, -0.2, 1.0] }` | `head` at 93 % of `height` |

A frame of an actor is a target and a reference of the conditions: `(distance robot.tool0 woman.head)`. The simulator plays each walk or run clip at the speed of the body, measured on the clip, so that the feet do not slide.

An actor has no physics: a robot passes through it, and a lidar does not see it yet ([limits of the story](07-story-file.md#-limits)).

## 👥 Several robots

A world may have several entities of type `robot`: two arms of a cell, an arm and a mobile base. They share **one** physics (MuJoCo), **one** resource manager, **one** skill scheduler and **the beliefs**. From the DualArm tray cell (`demos/DualArm/worlds/tray_cell.world.yaml`):

```yaml
    - id: left
      use: worlds/arm.robot.yaml          # devices: wrist_camera, arm
      kind: arm
      home: { joint1: 0.0, joint2: 0.686, joint3: 0.979, joint4: 0.0, joint5: -1.665, joint6: 0.0 }
    - id: left_cup
      type: tool
      model: robotik.tools.vacuum
      attach: { parent: left.flange, frame: tool_mount }
      actuators:
        gripper: { type: vacuum }

    - id: right
      use: worlds/arm.robot.yaml          # the same names, on another robot
      kind: arm
      pose: { position: [1.02, 0.0, 0.55], rpy: [0.0, 0.0, 3.141592653589793] }
      ...
```

Rules:

- Each robot has its own tool: `attach: { parent: <robot>.flange, frame: tool_mount }`.
- A sensor or an actuator belongs to its robot: its resource is `<robot>.<device>` (`left.arm`, `right.arm`). The devices of a mounted tool belong to the robot that carries it (`left.gripper`). On one robot, a name is used once, the devices of its tool included.
- A scenario names a device by its full name (`left.gripper` in `physics.overrides`, `resource: left.wrist_camera` in a fault, `(holding left.gripper)`). The short name (`gripper`) is accepted when one robot only has this device.
- Each robot keeps the names of its own URDF: both arms have a `joint1`. In the same way, two `body` entities may use the same model (the two stands of the tray cell).
- A `joint_group` without `joints` takes every joint of the robot, the joints of its tool too (the spindle of a drill). List the arm joints when the tool has joints of its own.
- No robot is implicit. `SimulatedCell::requireRobot("right")` gives a robot, `findRobot` the same to read, or null, for an id read in a file, and `SimulatedCell::robots()` all of them in file order. What runs each one (true base, backend) is `SimulatedCell::requireRuntime("right")`. `SimulatedCell::robot()` and `runtime()` without id are for a cell with one robot: with several, they throw.
- The skills of the core are named after the robot: `left.Home`, `right.Stop`. With one robot they stay `Home` and `Stop`.
- The queries take the robot id: `pose(right.tcp)`, `(collision_count left)`, `(joint_limits_respected right)`. A contact with the other robot is a collision.
- The shared beliefs are in the **world frame** (with one robot, they stay in its base frame: see [Truth, description and belief](../concepts/02-worlds-scenarios-experiments.md#-truth-description-and-belief)).

How a skill drives one robot of the cell: [Several robots](../concepts/07-skills-and-behavior-trees.md#-several-robots).

## 📷 Devices of the cell

A camera fixed above the table belongs to the cell, not to a robot. List it under `cell:`, next to `entities:`. From `demos/DualArm/worlds/tray_cell.world.yaml`:

```yaml
world:
  id: tray_cell
  cell:
    sensors:
      top_camera:
        type: camera
        position: [0.6, 0.0, 1.8]
        rpy: [3.141592653589793, 0.0, 0.0]   # the camera looks along its z axis: down
        fov: 70
        frequency: 10
  entities:
    ...
```

Rules:

- The resource of a device of the cell is `cell.<device>`: `cell.top_camera`, next to `left.wrist_camera`. A fault, a skill and a condition name it this way.
- Nothing of the cell moves: its sensors are `camera`, `range` and `microphone`, its actuators `speaker`. They have no `parent`: their pose (`position`, `rpy`) is in the world frame.
- `groups` names several devices of the world together, with their full names: `groups: { both_arms: [left.arm, right.arm] }` gives the group `cell.both_arms`.
- `cell` is reserved: no entity takes this id.
- In C++, the devices of the cell are a robot without joints (`SimulatedCell::devices()`), outside `robots()`. A skill reads them through `CellContext::devices`: `p_context.devices->requireSensor<robotik::Camera>("top_camera")`.

Why the cell has devices: [Cells and factories](../concepts/11-cells-and-factories.md#-devices-of-the-cell).

### A cell without robot

A world may have no robot when its `cell:` has at least one device: a camera that checks parts, a test bench for a detector. `entities:` may then be left out. From `doc/tutorials/Webcam/worlds/watch.world.yaml`:

```yaml
world:
  id: watch
  cell:
    sensors:
      webcam: { type: camera, position: [0.0, 0.0, 0.5], rpy: [-1.5708, 0.0, -1.5708], fov: 45 }
```

- The devices of the cell keep the clock and the physics. The beliefs are in the world frame.
- The scenario logic acts once a step: `act` and `status` get the devices of the cell as the robot of their context (id `cell`, no joints). The robot list (`CellContext::robots`) is empty, and no skill drives a robot.
- `SimulatedCell::robot()` throws: there is no robot. A world with neither a robot nor a device of the cell is a load error.

## 📡 Sensors and actuators

Each sensor and each actuator is also a **resource** with the same name: skills reserve it, faults make it unavailable.

```yaml
      sensors:
        wrist_camera: { type: camera, parent: link6, position: [0.05, 0.0, 0.0],
                        fov: 70, resolution: [320, 240], frequency: 15, noise: 0.01 }
        imu:
          type: imu
          parent: base_link
          frequency: 200
          latency: 0.002
          accelerometer: { sigma: 0.02, bias: 0.05, saturation: [-160, 160] }
          gyroscope: 0.001
        lidar: { type: range, parent: base_link, beams: 180, fov: 360, max_range: 10,
                 noise: { sigma: 0.01, resolution: 0.001 } }
        wrist_ft: { type: force_torque, link: link6, force: 0.5, torque: 0.02 }
      actuators:
        arm: { type: joint_group }                        # no joints listed: all of them
        left_wheel: { type: motor, joint: left_wheel_joint }
        gripper: { type: vacuum }
```

| Sensor | Measures | Frame of the data |
|--------|----------|-------------------|
| `camera`, `rgbd` | an image (and depth) | optical: z forward, x right, y down |
| `imu` | specific force (+9.81 up at rest), angular velocity, attitude | the sensor |
| `range` | one distance per beam; `max_range` when nothing is hit | XY plane of the sensor |
| `force_torque` | force and torque received by the link from its parent | the measured link |
| `microphone` | the sentences said within `range` (default 5 m), as text: a perfect transcript of the story ([Perceiving people](../concepts/10-perceiving-people.md#-hear-a-perfect-transcript-first)) | none |

| Actuator | Commands |
|----------|----------|
| `joint_group` | a set of joints (all of them by default) |
| `motor` | one joint |
| `vacuum` | a vacuum gripper: grasps what touches it |
| `speaker` | says a sentence; in a simulation it goes into the story, so that `(said robot id)` can start an event |
| `mobile_base` | all the wheels of a mobile base, from one velocity: forward, sideways, turn (keys below) |

A `mobile_base` owns its wheel joints: no other actuator may name one of them (load error). The wheels follow the table of `kinematics`; the joints are listed in the order of that table. In C++ the actuator is a `robotik::MobileBase`: `drive(velocity)`, `stop()`, `velocity()` (what the wheels measure) ([Holonomic grid](../case-studies/holonomic-grid.md)).

| Key | Value |
|-----|-------|
| `kinematics` | `differential` (2 wheels: left, right), `mecanum` (4 wheels in the X layout: front left, front right, rear left, rear right), `kiwi` (3 omni wheels at 0°, 120°, 240°: front, rear left, rear right) |
| `joints` | one revolute joint per wheel, in the order above |
| `radius` | rolling radius of the wheels, m (required) |
| `track`, `axle` | `differential`: distance between the wheels (required) and position of the axle along X of the base (default 0) |
| `half_length`, `half_track` | `mecanum`: distance from the centre to the front axle and to the left wheels (required) |
| `distance` | `kiwi`: distance from the centre to each wheel (required) |
| `reversed` | joints whose axis points the other way: a positive speed rolls that wheel backwards |
| `casters` | links that slide on the floor, such as a ball under the front; with `physics.locomotion: dynamic` their collision shapes get a friction of 0.01 ([Locomotion](04-scenario-file.md#-locomotion)) |
| `max_speed`, `max_turn`, `max_wheel_speed` | highest speed of the base (m/s, any direction), turn rate (rad/s) and wheel speed (rad/s); 0 or missing: no limit. The wheels are slowed together, so the base keeps its direction |

```yaml
drive:
  type: mobile_base
  kinematics: mecanum
  radius: 0.1
  half_length: 0.22
  half_track: 0.25
  joints: [front_left_joint, front_right_joint, rear_left_joint, rear_right_joint]
```

**Noise.** A noise channel is a standard deviation (`noise: 0.01`) or a full model `{ sigma, bias, resolution, saturation: [min, max] }`, applied in this order. `latency` delays the delivery of a measure; the measure keeps its capture time. Every reading has a common header: time stamp, frame, sequence number, validity (false while the resource is in fault).

### Groups

A robot may give one name to several of its actuators, those of its mounted tool too:

```yaml
      groups: { arm_and_gripper: [arm, gripper] }
```

A member is an actuator or a group written before. A name that a device has, or a member that the robot does not have, is a load error. A skill asks for a group with `requireAll`, and `faults:` may name it: every member fails. See [A name for several resources](../concepts/07-skills-and-behavior-trees.md#-a-name-for-several-resources).

## 🔗 See also

- [A cube in a box](../tutorials/03-a-cube-in-a-box.md): add objects to a world, YAML only.
- [Your own plugin](../tutorials/07-your-own-plugin.md): change the robot of a world.
- [Mount a tool on a robot](../guides/mount-a-tool.md) and [Tools and frames](../concepts/03-tools-and-frames.md): the `tool` entities.
- [Asset packs and robot files](03-asset-packs.md): where the models and the ready robots come from.
