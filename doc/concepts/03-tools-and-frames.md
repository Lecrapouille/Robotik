# 📐 Tools and frames

[⏫ Concepts](README.md)

An arm alone does no work: the work is done by the tool at its end, a vacuum cup, a gripper, a drill or a brush. The same arm takes different tools for different jobs, and a tool can go on different arms. So RobotIK must know where the arm ends, where the tool starts, and which point of the tool does the work. This page explains why the robot and the tool stay two files, the names of the frames between them, and how a tool changes. Read [The tool and the TCP](01-robotics-in-ten-minutes.md#-the-tool-and-the-tcp) first if *flange* and *TCP* are new words. To mount a tool step by step, follow [Mount a tool on a robot](../guides/mount-a-tool.md).

## 📄 Two files, never merged

A robot URDF and a tool URDF stay **separate files**. Nothing is concatenated into a third URDF. Each file is one kinematic chain:

- `MujocoBackend::load` reads a chain;
- `attach(robot, link, tool, "tool_mount")` hangs the tool on the robot `flange` link;
- `detach` puts the tool back in the world as its own chain.

A `ToolMount` (`urdf`, `flange`, `mount`) names the two links. `flange` and `tool_mount` are its defaults, and the `attach:` block of the world file can give others. The kinematics, the drawn world and MuJoCo (`MujocoBackend::loadRobot`) all read the same `ToolMount`, so they cannot disagree.

A link name or a joint name both work: a joint names the link it moves.

## 🧭 Frames

![The robot file ends with the flange, also called tool0. The tool file starts with tool_mount, placed on the flange, and has the working point tcp. The distance from tool0 to tcp is the length of the tool.](../guides/images/tool-mount.svg)

| Name | What it is | Where it lives |
|------|------------|----------------|
| `flange` | Mounting face of the robot, fixed by the manufacturer. ISO 9787: origin at the centre of the face, z pointing outwards. | Robot file |
| `tool0` | ROS-Industrial name of the flange frame. It coincides with `flange`, which means no tool is mounted. | Robot file |
| `tool_mount` | Root link of the tool. Its frame is placed on `flange` when the tool is attached. | Tool file |
| `tcp` | Tool Center Point: drill tip, midpoint of the gripper fingers, centre of the suction face. | Tool file |
| End effector, tool | Roles, not frames. The tool is the set of links. The end effector is the TCP. | Nowhere as a frame name |

`robot_6axis.urdf` publishes `flange` and `tool0`. Inverse kinematics uses `tcp` when a tool is mounted, and `tool0` otherwise. The TCP is the working point of the tool. It is not the mount: the mount is `flange` against `tool_mount`.

## 🧰 The tools of RobotIK

RobotIK gives five tools in the asset pack `robotik.tools`: a flat plate, a vacuum cup, a gripper with two fingers, a drill and a welding torch. Each one has the links `tool_mount` and `tcp`, so any of them goes on any arm that has a `flange`. Their lengths and the actuator that each one needs are in [The tools](../reference/03-asset-packs.md#-the-tools). A plugin that uses them declares the pack in its `plugin.yaml` (`- { id: robotik.tools, version: "1.0" }`). To make your own tool, see the limits at the end of this page.

## 🔁 Change the tool

Because the robot and the tool stay two files, a tool changes in one place, and the robot file never changes. The world file says which tool is mounted, and C++ can choose another one before the run starts.

### 📄 In the world file

A tool is an entity of type `tool`. The tool with an `attach:` block is mounted; the tools without one are **in storage**: declared, not built. To change the tool, move the `attach:` block to another tool. Only one tool is mounted on a robot at a time.

```yaml
    - id: vacuum
      type: tool
      model: robotik.tools.vacuum
      attach: { parent: robot.flange, frame: tool_mount }   # mounted
      actuators:
        gripper: { type: vacuum }                            # comes and goes with the tool
    - { id: fingers, type: tool, model: robotik.tools.gripper }   # in storage
```

The actuators of a tool belong to it: when the vacuum cup goes to storage, the actuator `gripper` goes too, and an assertion that reads it no longer compiles. The keys are in [Tools](../reference/02-world-file.md#-tools), and the steps, with an assertion that checks the length of the tool, in [Mount a tool on a robot](../guides/mount-a-tool.md#-2-add-the-tool-to-the-world). In the simulator, the **Teach Pendant** panel lists the tools of the world: choose one, and the simulator loads the scenario again with this tool mounted.

### 💻 In C++

A program that opens one robot without a world file gives the tool in the setup of `StandaloneRobot::open`. The `ToolMount` names the URDF of the tool; `flange` and `tool_mount` are its defaults. From `tests/Robot/TestStandaloneRobot.cpp`:

```cpp
auto arm = robotik::StandaloneRobot::open(
    "robotik.robots.generic.arm6.robot_6axis",
    { .tool = { .urdf = "data/packs/robotik.tools/tool_gripper.urdf" } });
// The two fingers are now joints of the robot, and the kinematics work at the tcp.
```

A program that reads a world file changes the tool in the description, before it builds the simulation. `mountTool` mounts a tool of the world and puts the old one in storage, as the Teach Pendant panel does. From `tests/Runtime/TestSimulation.cpp`:

```cpp
robotik::Scenario scenario = robotik::loadScenario(path, assets).take();
robotik::require(robotik::mountTool(scenario.cell, "fingers"));   // vacuum → storage
robotik::Simulation simulation(world, std::move(scenario), nullptr, &logic);
```

An unknown tool or robot is a failed `Result`, not a crash. With several robots, the third argument names the robot (`mountTool(cell, "drill", "right")`).

### 🚧 Limits

- The tool is chosen before the run. A tool change during a run (a robot that puts down its gripper and takes a drill) is not supported yet: the joints and the actuators of a robot are fixed when its runtime is activated, and the joints of a gripper are joints of the robot.
- Your own tool needs the links `tool_mount` and `tcp`, and a prefix on its other links and joints, so that two tools never use the same name ([Share 3D models in an asset pack](../guides/share-3d-models.md)).

## 🔗 See also

- [Mount a tool on a robot](../guides/mount-a-tool.md): the steps, and the assertions that check the tool.
- [The tools](../reference/03-asset-packs.md#-the-tools): the tools of RobotIK, their lengths and their actuators.
- [Move the arm](../tutorials/05-move-the-arm.md): inverse kinematics puts the `tcp` on a target.
- [Joint and linear moves](06-joint-and-linear-moves.md): how the `tcp` goes from one pose to the next.
