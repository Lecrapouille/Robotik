# 🧩 Your own plugin

[⏫ Tutorials](README.md)

In tutorials 4 to 6 you read the HelloWorld plugin. Now you write the five files of your own plugin, `MyRobot`. Its arm nods three times (`joint2` goes down, then up), and the scenario checks it. At the end, you replace the arm with your own robot.

```text
📦 demos/MyRobot/
┣ 📄 plugin.yaml           ⬅️ the manifest: id, library, scenarios
┣ 📄 MyRobot.mk            ⬅️ how make builds the library
┣ 📂 worlds/
┃ ┗ 📄 arm.world.yaml      ⬅️ what exists: one arm
┣ 📂 scenarios/
┃ ┗ 📄 nod.scenario.yaml   ⬅️ what happens and what must be true
┗ 📂 src/
  ┗ 📄 Plugin.cpp          ⬅️ the scenario logic and the plugin class
```

## 📄 1. Write the manifest

Create `demos/MyRobot/plugin.yaml`:

```yaml
plugin:
  id: robotik.my_robot
  name: My robot
  version: 0.1.0
  api_version: 1
  category: Tutorial
  description: An arm nods three times.

library:
  entrypoint: librobotik_my_robot.so

resources:
  packs:
    - { id: robotik.robots.generic.arm6, version: "1.0" }

scenarios:
  directory: scenarios
  entries:
    - { id: nod, name: Nod, file: nod.scenario.yaml }
```

The host reads this file before it loads any code. The `id` identifies the plugin. The `entrypoint` is the name of the library that `make` builds. The `packs` are the folders of 3D models that the plugin uses: the arm comes from the pack `robotik.robots.generic.arm6` (in `data/packs/`). Each entry of `scenarios` is a scenario that the simulator shows in its menu. A scenario file that is not in this list is refused.

## 🔨 2. Write the build recipe

Create `demos/MyRobot/MyRobot.mk`:

```make
# The plugin MyRobot. Paths are relative to this directory.
TARGETS += robotik_my_robot
robotik_my_robot.DESCRIPTION := An arm nods three times
robotik_my_robot.SOURCES := src/*.cpp
$(eval $(call ROBOTIK_PLUGIN,robotik_my_robot,MyRobot))
```

The target `robotik_my_robot` builds `librobotik_my_robot.so`: `lib`, the name of the target, then `.so`. `ROBOTIK_PLUGIN` adds what all plugins share (see `demos/plugin.mk`): the target is a MyMakefile `module`. It also copies `plugin.yaml`, the folders `worlds/`, `scenarios/`, `experiments/`, `data/` and the library to `build/.../lib/robotik/plugins/MyRobot/`, where the hosts read them. If your plugin cannot run in the web page (a library missing there), write `EXCLUDE_OS := Emscripten` at the top of the file.

## 🌍 3. Write the world and the scenario

Create `demos/MyRobot/worlds/arm.world.yaml`, with one arm:

```yaml
world:
  id: arm
  entities:
    - id: robot
      type: robot
      model: robotik.robots.generic.arm6.robot_6axis
      actuators:
        arm: { type: joint_group }
```

The `model` is not a file path: it is `<pack>.<model>`. The actuator `arm` commands all the joints of the robot. It is also a resource that a skill can reserve ([tutorial 6](06-skills-and-a-behavior-tree.md)).

Create `demos/MyRobot/scenarios/nod.scenario.yaml`:

```yaml
scenario:
  id: nod
  description: The arm nods three times.
  world: worlds/arm.world.yaml
  seed: 1
  timeout: 20
  assertions:
    - controller.success
    - (>= nod.count 3)
    - { condition: (joint_limits_respected robot), phase: always }
```

The metric `nod.count` does not exist yet: the scenario logic of the next step publishes it.

## 🧠 4. Write the C++ code

Create `demos/MyRobot/src/Plugin.cpp`. The first class is the scenario logic. It uses the methods of [tutorial 4](04-your-first-plugin.md) and the joint handle of [tutorial 5](05-move-the-arm.md):

```cpp
#include "RobotIK/Simulation/Package/Plugin/PluginAPI.hpp"
#include "RobotIK/Robot/Joints.hpp"
#include "RobotIK/Autonomy/Context.hpp"
#include "RobotIK/Simulation/Package/SimulatedMission.hpp"
#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"

//! The arm nods: joint2 goes down and up, three times.
class NodLogic final: public robotik::ScenarioLogic
{
public:

    void reset(robotik::SimulatedMission& p_mission, robotik::Seed /*p_seed*/) override
    {
        m_joint = p_mission.cell().robot().getJoints().requireRevolute("joint2");
        m_count = 0;
        m_down = true;
    }

    void act(robotik::RobotContext& p_context, robotik::Seconds /*p_dt*/) override
    {
        robotik::JointSet& joints = p_context.robot.getJoints();
        robotik::Radians const target(m_down ? 0.8 : 0.2);
        joints.moveTo(m_joint, target);
        if (joints.hasReached(m_joint, robotik::Radians(0.02)))
        {
            m_count += m_down ? 0 : 1;   // one nod = down, then up
            m_down = !m_down;
        }
    }

    void measure(robotik::SimulatedMission const& /*p_mission*/,
                 robotik::Metrics& p_metrics) const override
    {
        p_metrics.set("nod.count", m_count);
    }

    [[nodiscard]] robotik::Status
    status(robotik::RobotContext const& /*p_context*/) const override
    {
        return m_count >= 3 ? robotik::Status::SUCCESS : robotik::Status::RUNNING;
    }

private:

    robotik::Revolute m_joint;
    double m_count = 0.0;
    bool m_down = true;
};
```

The second class is the plugin class. It connects the scenario `nod` to `NodLogic`:

```cpp
//! The plugin: the scenario "nod" of plugin.yaml runs a NodLogic.
class MyRobotPlugin final: public robotik::ScenarioPlugin
{
public:

    static robotik::PluginInfo describe()
    {
        return { .id = "robotik.my_robot" };
    }

    MyRobotPlugin()
        : ScenarioPlugin({ { "nod", robotik::logic<NodLogic>() } })
    {
    }
};

ROBOTIK_EXPORT_PLUGIN(MyRobotPlugin)
```

## 🔗 5. Check that the names match

The host finds each part of the plugin by its name. The names in the different files must be the same, or the host refuses the plugin:

![The names that must match between MyRobot.mk, plugin.yaml, nod.scenario.yaml and Plugin.cpp.](images/plugin-names.svg)

## ▶ 6. Build and run

The root `Makefile` builds only the plugins of its `PLUGINS` list. Add `MyRobot` to this list, then build your plugin and run the scenario:

```bash
make robotik_my_robot
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/MyRobot/scenarios/nod.scenario.yaml
```

```text
[PASS] controller.success  (controller.success = 1)
[PASS] (>= nod.count 3)  (nod.count = 3)
[PASS] (joint_limits_respected robot)  ((joint_limits_respected robot) = 1)
[PASS] default                  seed=1      controller succeeded at 11.54 s  time=11.54
         estimated acceleration and jerk: robot: joint1, joint2, joint3, joint4, joint5, joint6
nod: 1/1 runs passed
```

The line `estimated acceleration and jerk` is a warning, not a failure. The world file gives no acceleration nor jerk limit for these joints, so RobotIK uses a cautious estimate: the acceleration is the maximum speed divided by 0.4 s, and the jerk is the acceleration divided by 0.4 s. The moves are slow but safe. Give the real limits of your motors in the world file to make them faster (the key `joints` of an entity, [world file](../reference/02-world-file.md#-entities)).

To keep the plugin in each build, add `MyRobot` to the `PLUGINS` list of the root `Makefile`. Then `make` builds it with the other plugins. In the simulator, the plugin is in **Demos → My robot → Nod**.

## 🤖 7. Use another robot

The data packs have other robots. Their `pack.yaml` files list them:

```bash
cat data/packs/*/pack.yaml
```

Try the SCARA arm of the pack `robotik.robots.generic.scara`. Its joints have other names, but it also has a `joint2`. Add the pack to `plugin.yaml`:

```yaml
resources:
  packs:
    - { id: robotik.robots.generic.arm6, version: "1.0" }
    - { id: robotik.robots.generic.scara, version: "1.0" }
```

Then change the `model` in the world file, and build and run again:

```yaml
      model: robotik.robots.generic.scara.scara_robot
```

```text
[PASS] controller.success  (controller.success = 1)
[PASS] (>= nod.count 3)  (nod.count = 3)
[FAIL] (joint_limits_respected robot)  ((joint_limits_respected robot) = 0)
[FAIL] default                  seed=1      controller succeeded at 8.98 s  time=8.98
         estimated acceleration and jerk: robot: joint1, joint2, end_effector
         FAIL (joint_limits_respected robot)  ((joint_limits_respected robot) = 0, expected != 0, at 0.01 s)
nod: 0/1 runs passed
```

The arm nods, but the run fails at 0.01 s, before any motion. The SCARA has a third joint, `end_effector`, which slides between 0.038 m and 0.16 m. All the joints start at 0, so `end_effector` starts outside its limits. Give it a home position inside its limits in the world file:

```yaml
      model: robotik.robots.generic.scara.scara_robot
      home: { end_effector: 0.05 }
```

Now the run passes. The assertion found a mistake in the world file that the C++ code could not see.

## 🦾 8. Use your own robot

Your robot is not in the packs of RobotIK. You have its URDF file and the meshes of its parts (STL files), made by your CAD tool or by its maker. In this step you put them in an asset pack of your plugin. The robot of this step is a small arm with a base, an arm and a forearm. Its two joints are named `joint1` and `joint2`, so `NodLogic` drives it with no change.

Put the files in the `data/` folder of the plugin:

```text
📦 demos/MyRobot/
┗ 📂 data/
  ┣ 📄 pack.yaml            ⬅️ the pack: its id and its models
  ┗ 📂 my_arm/
    ┣ 📄 my_arm.urdf        ⬅️ the links and the joints
    ┗ 📂 meshes/
      ┣ 📄 base.stl
      ┣ 📄 arm.stl
      ┗ 📄 forearm.stl
```

In the URDF file, write the path of each mesh from the folder of the URDF file. Here is the forearm and the joint that moves it:

```xml
  <link name="link2">
    <visual><geometry><mesh filename="meshes/forearm.stl"/></geometry></visual>
    <collision><geometry><mesh filename="meshes/forearm.stl"/></geometry></collision>
    <inertial><mass value="0.5"/><inertia ixx="0.004" ixy="0" ixz="0" iyy="0.004" iyz="0" izz="0.0005"/></inertial>
  </link>
  <joint name="joint2" type="revolute">
    <parent link="link1"/><child link="link2"/>
    <origin xyz="0 0 0.4"/><axis xyz="0 1 0"/>
    <limit lower="-1.5" upper="1.5" velocity="1.5" effort="30"/>
  </joint>
```

A URDF file from a ROS package often writes `package://my_arm/meshes/forearm.stl`: RobotIK finds this form too, and `asset://` names a mesh of another pack ([The names of the files](../reference/03-asset-packs.md#-the-names-of-the-files-in-a-robot-file)). The meshes can also be OBJ or COLLADA (`.dae`) files, but a collision mesh must be STL or OBJ. Each `<limit>` needs its four values, and each moving link needs an `<inertial>`. The reasons are in [The URDF file of a model](../reference/03-asset-packs.md#-the-urdf-file-of-a-model).

Create `demos/MyRobot/data/pack.yaml`. It gives the pack the id `my.robots` and names the URDF file `arm`:

```yaml
id: my.robots
version: 1.0.0
license: GPL-3.0-or-later
source: https://example.org/my-robots
description: The arm of my plugin.
models:
  arm: my_arm/my_arm.urdf
```

The `license` says who may copy your files. If you do not know the license of the meshes, write `NOASSERTION`. Then tell the plugin where its pack is, with `resources.directory` in `plugin.yaml`:

```yaml
resources:
  directory: data
  packs:
    - { id: robotik.robots.generic.arm6, version: "1.0" }
```

Name the model by its id in the world file, `<pack id>.<model key>`:

```yaml
      model: my.robots.arm
```

Build and run again. `make` copies `data/` with the other folders of the plugin:

```bash
make robotik_my_robot
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/MyRobot/scenarios/nod.scenario.yaml
```

```text
[PASS] controller.success  (controller.success = 1)
[PASS] (>= nod.count 3)  (nod.count = 3)
[PASS] (joint_limits_respected robot)  ((joint_limits_respected robot) = 1)
[PASS] default                  seed=1      controller succeeded at 6.69 s  time=6.69
         estimated acceleration and jerk: robot: joint1, joint2
nod: 1/1 runs passed
```

Open the scenario in the simulator to look at the meshes. If a part is not where you expect, check the `<origin>` of its joint and of its visual. To give the same robot to other plugins, or to write its `home` and its actuators once in a robot file, read [Share 3D models in an asset pack](../guides/share-3d-models.md).

## 🐞 Common errors

| Message | Cause |
|---------|-------|
| `scenario is not in a plugin package` | The scenario file is not in the `entries` of `plugin.yaml`, or you ran a file that is not in a plugin folder |
| `unknown scenario 'X' (this plugin runs: ...)` | `Plugin.cpp` has no scenario logic for the scenario `X` |
| `plugin id does not match plugin.yaml` | `describe().id` is not the same as `plugin.id` |
| `plugin library not found: ...` | `library.entrypoint` is not the name of the library that the target builds, or the plugin was not built |
| `plugin built with another RobotIK build: ...` | The library was built by another version or compiler of RobotIK: build it again |
| `built for plugin API 99 ...` | `api_version` in `plugin.yaml` is not the version of the host (`1`) |
| A pack `robotik.xxx` is in the message | A pack of `resources.packs` is not found, or its version is not compatible |
| `Pack 'my.robots' has no model 'X'` | The model key in the world file is not in `models` of `pack.yaml` |
| `Error opening file '.../meshes/arm.stl'` | The mesh is not at this path: check the `filename` and the folders of `data/` |
| `joint 'joint2': <limit> needs the attributes velocity and effort` | Give the speed and the force or torque of the motor in the `<limit>` of the joint |
| `the physics cannot read the COLLADA collision mesh` | Give an STL or OBJ file in the `<collision>` of the link named in the message |
| `does not contain a valid URDF model` | Another error of the URDF file: the lines above this message, written by the URDF reader, say which |
| `Unknown Pinocchio frame: tcp` | An assertion uses `robot.tcp`, but no tool is mounted: use `robot.tool0` |
| A `body` falls forever | The world has no `floor:` |

## 🔗 Next

Your scenario logic gives all the commands itself. In the next tutorial, you give a goal, and a planner finds the skills to run.

Every key of the files of your plugin: [Plugins](../reference/01-plugin.md), [The world file](../reference/02-world-file.md), [Asset packs and robot files](../reference/03-asset-packs.md) (to give your robot to other plugins), [The scenario file](../reference/04-scenario-file.md).

Next: [A planned pick and place](08-a-planned-pick-and-place.md).
