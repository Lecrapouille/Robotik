# 📦 Asset packs and robot files

[⏫ Reference](README.md)

![The files of a plugin: the asset pack and the robot file are framed, under the world that names them.](images/files-asset-packs.svg)

A world never gives the path of a 3D model. It names the model by an id, `robotik.robots.generic.arm6.robot_6axis`, and the asset resolver (`AssetResolver`) finds the file in an asset pack: a folder with a `pack.yaml` file that gives the id of the pack, its version, its license and its models. A pack can also give ready robots in a robot file (`x.robot.yaml`): a model with its home position, its sensors and its actuators, that a world takes with `use:`. This page lists the keys of the two files and the packs that RobotIK and its demos have. To make a pack step by step, follow [Share 3D models in an asset pack](../guides/share-3d-models.md).

## 📄 pack.yaml

```yaml
# data/packs/robotik.robots.generic.arm6/pack.yaml
id: robotik.robots.generic.arm6
version: 1.0.0
license: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
source: https://github.com/Lecrapouille/RobotIK
description: Generic six-axis arm, bare or with a vacuum cup.
models:
  robot_6axis: robot_6axis.urdf
  robot_6axis_vacuum: robot_6axis_vacuum.urdf
robots:
  - arm_6axis.robot.yaml        # arm_6axis, arm_6axis_camera
```

| Key | Meaning |
|-----|---------|
| `id` | The name of the pack, and the first part of the id of each model: `<pack id>.<model key>` |
| `version` | `MAJOR.MINOR.PATCH`. A plugin that asks for `"1.0"` accepts 1.0.0 and every later 1.x |
| `license` | An SPDX expression: who may copy the files. `NOASSERTION` when nobody checked it yet (the ABB meshes) |
| `source` | Where the files come from, for the credits |
| `description` | One line, shown in the **Assets** panel of the simulator |
| `models` | A map: model key → file, relative to the folder of the pack. A URDF for a robot, a tool or a fixed body; also a mesh (`.glb`, the people of Reception) or a neural network (`.onnx`, the detectors of Reception and Webcam) |
| `robots` | Optional: a list of robot files of the pack ([The robot file](#-the-robot-file)) |
| `ros_package` | Optional: the name of the ROS package that the files of the pack come from. A robot file that writes `package://<name>/...` then finds its files in this pack ([The names of the files](#-the-names-of-the-files-in-a-robot-file)) |

An unknown key is a load error that names the closest key (`unknown key 'licence' (did you mean 'license'?)`). A pack with an error is not loaded, and a world that needs one of its models gives both errors ([Read the errors](../guides/share-3d-models.md#-6-read-the-errors)).

A plugin says which packs it needs in its [plugin.yaml](01-plugin.md#-pluginyaml-reference): `resources.packs` lists the shared packs with a version, and `resources.directory` gives the folder of its own pack (usually `data`). If that folder has no `pack.yaml`, each of its subfolders with a `pack.yaml` is one pack: MicroDuck and HumanoidWalk have two packs each. The subfolders of a folder that has a `pack.yaml` are not read.

## 🦾 The URDF file of a model

A URDF file describes the links and the joints of a robot. Each link can have a visual shape (what the view draws) and a collision shape (what the physics touches). A shape is a box, a cylinder, a sphere or a mesh: a file of triangles (`<mesh filename="..."/>`). The physics (MuJoCo), the kinematics (Pinocchio) and the view (Compages) read the same file, so it must satisfy all three.

| Rule | Why |
|------|-----|
| Name each mesh with a path or a scheme ([The names of the files](#-the-names-of-the-files-in-a-robot-file)) | RobotIK finds the files once, when the world loads, and gives the physics, the kinematics and the view a copy of the URDF file with absolute paths |
| Use STL, OBJ, COLLADA (`.dae`) or glTF (`.glb`, `.gltf`) for a visual mesh | The view reads these four formats. It keeps the shape only: the colour comes from the `<material>` of the link. The physics does not read the visual meshes |
| Use STL or OBJ, or a box, a cylinder or a sphere, for a collision shape | The physics cannot read a COLLADA collision mesh: the load stops and names the link. Convert the file to STL (with Blender or MeshLab) |
| Give each `<limit>` of a moving joint its four values: `lower`, `upper`, `velocity` and `effort` | The URDF reader refuses a `<limit>` without `velocity` or `effort`. The load stops and names the joint |
| Give each moving link an `<inertial>` (mass and inertia) | The physics needs a mass to move a link. Without one, RobotIK gives the link 1 kg in the physics only, and the motion is not the motion of your robot |

The names of the joints and of the links are the names that the world file, the skills and the assertions use (`joint2`, `tool0`). A joint without acceleration and jerk limits in the world file gets a cautious estimate ([world file](02-world-file.md#-entities)).

## 🔗 The names of the files in a robot file

A URDF file names its meshes and its textures with `filename`. The name is a path or a scheme. When the world loads, the resolver (`AssetResolver::prepareModel`) finds each file. Then it writes a copy of the URDF file where every name is an absolute path, in `robotik-models` of the temporary folder. The physics, the kinematics and the view read this copy, and none of them knows a scheme. A file that is not found stops the load, with the link and the places tried.

| Name | The file is | Use it for |
|------|-------------|------------|
| `meshes/arm.stl` | relative to the folder of the URDF file (an absolute path stays as it is) | the files of the same pack: the usual case |
| `file://meshes/arm.stl` | the same, without the prefix | a URDF file that another tool wrote with `file://` |
| `asset://<pack id>/<path>` | `<path>` in the folder of the asset pack `<pack id>` | a mesh of another pack: `asset://robotik.tools/meshes/gripper.stl` |
| `package://<name>/<path>` | first in the pack whose `ros_package` (or id) is `<name>`; else `<name>/<path>` next to the URDF file and one folder up, then `<path>` next to the URDF file and one folder up | a URDF file of a ROS package, without a change. The last place is the usual layout of a ROS package: `<name>/urdf/robot.urdf` names `<name>/meshes/part.stl` |
| `plugin://<path>` | `<path>` from the root of the plugin (the folder of `plugin.yaml`) | a file of the plugin outside its pack |
| `user://<path>` | `<path>` in the folder of the user: `$XDG_DATA_HOME/robotik`, else `~/.local/share/robotik` | a file of one person on one machine |

`asset://` names a pack, not a version: give the pack in `resources.packs` of `plugin.yaml` to check its version. `user://` is a place to write (taught points, reports): a scenario that needs it to run runs on one machine only, and not in the continuous integration. Another scheme (`http://`) is a load error.

A ROS package often keeps its meshes in another package than its URDF file. Copy the meshes in a pack, and give the pack the name of that ROS package:

```yaml
# data/abb_meshes/pack.yaml
id: my.abb.meshes
version: 1.0.0
license: NOASSERTION
ros_package: abb_irb2400_support
models: {}
```

Then `package://abb_irb2400_support/meshes/irb2400/visual/link_1.stl` is the file `data/abb_meshes/meshes/irb2400/visual/link_1.stl`.

## 🔎 Where the resolver looks

The resolver looks for packs in this order:

1. the folder in `$ROBOTIK_DATA`;
2. `data/packs` next to the folder of the executable;
3. `share/robotik/packs` of the install prefix;
4. the pack of each plugin (`resources.directory`).

The first pack with an id wins. If another folder has a pack with the same id and another version, the resolver reports a conflict. When two pack ids fit a model id, the longest one wins: `robotik.robots.generic.arm6.robot_6axis` is in the pack `robotik.robots.generic.arm6`, not in a pack `robotik.robots.generic`.

## 🤖 The robot file

Several worlds often place the same robot with the same `home`, sensors and actuators. Write them once in a robot file (`x.robot.yaml`), then name the robot with `use:` in the entity of the world. The entity adds its `id` and its `pose`, and changes what it needs.

A robot file holds one or more robots under `robots:`. A robot gives a `model`, or takes another robot with `use:` and changes it:

```yaml
# data/packs/robotik.robots.generic.arm6/arm_6axis.robot.yaml
robots:
  arm_6axis:
    model: robotik.robots.generic.arm6.robot_6axis
    home: { joint1: 0.0, joint2: 0.3, joint3: 1.3, joint4: 0.0, joint5: 1.54, joint6: 0.0 }
    actuators:
      arm: { type: joint_group }
  arm_6axis_camera:
    use: arm_6axis                     # all of arm_6axis, plus a camera
    sensors:
      wrist_camera: { type: camera, parent: link6, position: [0.05, 0.0, 0.0], fov: 70 }
```

```yaml
# a world
    - id: robot
      use: robotik.robots.generic.arm6.arm_6axis_camera
      pose: { position: [0.0, -0.35, 0.0] }
      home: { joint2: 0.5 }                  # the other joints keep the robot file
      sensors:
        wrist_camera: { noise: 0.0 }         # the other camera keys keep the robot file
```

A robot of a robot file has the keys `model` or `use`, then `home`, `joints`, `sensors` and `actuators`, with the meaning they have in the [world file](02-world-file.md#-entities). The `type` of the entity is `robot`; you can omit it. The entity cannot give a `model`: it comes from the robot.

A robot is written over the robot it uses, and the entity over the result, with these rules:

| In the entity (or the robot that uses) | Result |
|---------------|--------|
| A map (`home`, `joints`, `sensors`, one sensor) | Merged key by key with the map below |
| A value or a list | Replaces the value below |
| `~` (null) | Removes the key: `sensors: { wrist_camera: ~ }` removes the camera |
| A key that the robot below does not have | Added, for example a second sensor |

`use:` names a robot in one of these ways:

| `use:` | Where the robot is | Use it for |
|--------|--------------------|------------|
| A robot id: `robotik.robots.generic.arm6.arm_6axis` | A robot file listed in `robots:` of a `pack.yaml`. Its `model` must be a model id, not a file name | A robot that several plugins share |
| A path in the package: `worlds/arm.robot.yaml` (DualArm), in a world only | A file with one robot. Put it in `worlds/`, so that `make` copies it with the worlds | A robot of one plugin |
| A name without a dot: `arm_6axis`, in a robot file only | A robot of the same file | A variant of a robot |

A `use:` that comes back to a robot already read is a load error. An experiment changes the fields of an entity before the merge (`world.entities.robot.home.joint2`), so its value wins over the robot file.

## 📚 The shared packs of RobotIK

These packs are in `data/packs/`. The `robotik.robots.generic.*` robots are made up for RobotIK and copy no real product; a real, commercial robot has the name of its maker.

| Pack | Models | Robots | License |
|------|--------|--------|---------|
| `robotik.robots.generic.arm6` | `robot_6axis`, `robot_6axis_vacuum` | `arm_6axis`, `arm_6axis_camera` | GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial |
| `robotik.robots.generic.cartesian` | `cartesian_robot` (a gantry) | — | same |
| `robotik.robots.generic.scara` | `scara_robot` | — | same |
| `robotik.robots.generic.diffdrive` | `diff_drive_robot` (a mobile base with two driven wheels) | `diff_drive_base` (the wheels as one mobile base actuator) | same |
| `robotik.robots.generic.holonomic` | `mecanum` (four Mecanum wheels), `kiwi` (three omni wheels): [holonomic bases](../case-studies/holonomic-grid.md), shapes only (no inertia, no collision) | `mecanum_base`, `kiwi_base` | same |
| `robotik.tools` | `default`, `vacuum`, `gripper`, `drill`, `welding` ([The tools](#-the-tools)) | — | same |
| `robotik.robots.abb` | `irb1600id`, `irb2400` | — | NOASSERTION (see `Credits.txt`) |
| `robotik.robots.t12` | `t12` (a hexapod) | — | Apache-2.0 |

The joints and the links of the Cartesian robot (left), of its gantry version (middle) and of the SCARA arm (right):

![The Cartesian robot: three prismatic joints d1, d2, d3, each with its frame.](../images/packs/cartesian_robot.jpg) ![The gantry version of the Cartesian robot: three prismatic joints in a row.](../images/packs/cartesian_robot_gantry.jpg) ![The SCARA arm: two revolute joints in the horizontal plane, then a vertical prismatic joint.](../images/packs/scara_robot.jpg)

### 🔧 The tools

Each tool of `robotik.tools` has the links `tool_mount` (the face that goes on the flange of the robot) and `tcp` (its working point). The length is the distance from `tool0` to `tcp`, measured with the assertion `(distance robot.tool0 robot.tcp)`. What these frames are: [Tools and frames](../concepts/03-tools-and-frames.md); how to mount a tool: [Mount a tool on a robot](../guides/mount-a-tool.md).

| Model | Tool | Length | Actuator to declare |
|-------|------|--------|---------------------|
| `robotik.tools.default` | a flat plate, without function | 0.016 m | none |
| `robotik.tools.vacuum` | a vacuum cup | 0.016 m | `{ type: vacuum }`: suction on and off, `isHolding()` |
| `robotik.tools.gripper` | a gripper with two fingers | 0.088 m | none: its two fingers are joints of the robot |
| `robotik.tools.drill` | a drill | 0.168 m | none; it works by contact (`touches:`, [Tools](02-world-file.md#-tools)) |
| `robotik.tools.welding` | a welding torch | 0.228 m | none |

## 🔌 The packs of the plugins

A model that only one plugin uses stays in the `data/` folder of the plugin.

| Plugin | Pack | Models |
|--------|------|--------|
| DualArm | `robotik.dual_arm` | `conveyor`, `stand`, `pedestal` (fixed furniture) |
| FlyBrain | `robotik.fly` | `drosophila`, `drosophila_x100` |
| HumanoidWalk | `robotik.limx` | `hu_d04_01` (made by the plugin Makefile), its robot file with `hu_d04_01` and `hu_d04_01_head_camera` (the RealSense of the head); Reception uses it too |
| HumanoidWalk | `robotik.yolox` | `nano` (YOLOX-Nano, `.onnx`): the cups for HumanoidWalk, the people for Reception |
| HumanoidWalk | `robotik.house` | `house` (a room drawn only), `coffee`, `espresso` (mugs): URDF files with one glTF mesh |
| Painter | `robotik.painter` | `easel` (a free body) |
| Reception | `robotik.reception` | four people (`.glb` meshes), a face detector and a face embedder (`.onnx`) |
| Webcam | `robotik.webcam` | `face_detector` (`.onnx`) |

## 💬 The other folder of data: language models

`data/llms/` holds the files of the language models (`x.llm.yaml`: provider, address, model, the variable of its key), chosen by name. Their keys are in [The model file](04-scenario-file.md#-the-model-file).

## 🔗 See also

- [Share 3D models in an asset pack](../guides/share-3d-models.md): make a pack for your plugin, step by step.
- [Your own plugin](../tutorials/07-your-own-plugin.md): a plugin that changes its robot.
- [The world file](02-world-file.md): where a model and a robot are placed.
