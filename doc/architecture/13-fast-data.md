# ⚡ Fast data

[⏫ Architecture](README.md)

A run can have thousands of steps, and reinforcement learning plays thousands of runs. A step that is a little slow costs hours at the end. On a real robot, a slow step is worse: the motors wait ([The real-time core](14-the-real-time-core.md)). This page explains how RobotIK stores the data that is read at every step, why it is stored this way, and why RobotIK measures before it changes a storage.

## 🧠 Why the storage matters

A processor does not read the memory one number at a time. It reads a small block (a cache line, 64 bytes on most computers) and keeps it in a fast memory next to it, the cache. When the next number that the program needs is in the same block, it is almost free. When it is somewhere else, the processor waits, often longer than the computation itself.

So a loop is fast when the data it reads sits side by side, in the order of the loop. A loop that jumps from object to object, or that searches a name in a tree, spends its time waiting for the memory. The four rules below follow from this.

## 📐 Four rules

### 🔢 1. Find by name once, then use a handle

A name is for people and for YAML files. A search by name walks a tree or a table and compares text, and its time grows with the number of names. Code that runs at every step keeps a **handle** found once: a small number that leads to the data directly.

| Handle | Stands for | Found with | Read with |
|--------|-----------|------------|-----------|
| `JointId`, `Revolute`, `Prismatic` | a joint (an index in the joint arrays; the typed handles also carry the unit) | `joints.requireRevolute("joint2")` | `joints.getPosition(elbow)` |
| `LinkRef` | a link of one robot (a frame index and the robot that owns it) | `robot.requireLink("link6")` | `robot.getWorldPose(wrist)` |
| `ResourceId` | a resource of the scheduler | `resources.find("robot.arm")` (check `NO_RESOURCE`) | `resources.isAvailable(id)` |
| a device pointer | a sensor or an actuator | `robot.requireSensor<Imu>("imu")` | `imu.getReading()` |

A `LinkRef` is opaque: the caller cannot read its contents, and it holds no 3D world object. It stays valid across resets, because the model of the robot is built once. Used on another robot, it throws `std::logic_error` after one integer comparison, instead of returning the pose of a wrong link.

### 📊 2. Many small values of one kind: arrays

`JointSet` keeps one array per field: all the positions, then all the speeds, then all the efforts, then all the targets. It does not keep one object per joint. This is called a **structure of arrays** (SoA). The other way, an array of objects, is called an **array of structures** (AoS).

| Array of structures (not used) | Structure of arrays (`JointSet`) |
|--------------------------------|----------------------------------|
| joint 0: position, speed, effort, target, name, limits… | positions: q0 q1 q2 q3 q4 q5 |
| joint 1: position, speed, effort, target, name, limits… | speeds: v0 v1 v2 v3 v4 v5 |
| … | targets: t0 t1 t2 t3 t4 t5 |

A loop that reads all the positions (the kinematics, a backend) reads one contiguous array. The arrays are sized once, when the robot is built, and never grow during a run. They are also what a backend sees: `RobotIo` is a set of views (`std::span`) on these arrays ([Backends](07-backends.md#-what-a-backend-sees-robotio)), so a physics engine reads a joint with one index and no copy.

### 🧩 3. Results of the step for the viewer: components

The 3D world of the simulator is stored as an **ECS** (entity, component, system), a storage used by many video games. An entity is only a number. A component is plain data put on an entity: a pose, a reading. A system is a loop over all the entities that have some components. The data of one kind sits side by side, so the loop is fast. Compages stores the world this way.

The robot code (`librobotik-runtime`) does not use the ECS: a robot on hardware has no 3D world. In a simulation, `RobotScene::publishReadings` copies each new reading to the entity of the sensor link (`ImuReading`, `RangeScanReading`…), only when its sequence number changed. The 3D view and the inspectors read the components; they do not ask the sensor.

### 🎭 4. Rare events and choices of the user: classes

`ScenarioLogic`, `Plugin`, `PlanningEngine`, `Skill` and `RobotBackend` keep virtual methods. They run a few times per step at most, and a plugin must be able to add its own kind. A virtual call costs a few nanoseconds; it matters only in a loop over thousands of items.

## 📊 Measure before you change the storage

A change of storage changes an API, and every plugin pays for it. So RobotIK measures first, and changes only what the measure shows.

The sensors show why. With 64 IMUs and 8 lidars on one arm (`tests/Sensors/BenchSensors.cpp`, physics off, debug build), a step took 130 µs. The profiler gave 66 % of the time to find the link of each sensor by its name at each sample, 8 % to find its kinematic frame by its name, and almost nothing to the virtual `Sensor::sample` calls.

After rule 1 (`LinkRef`), a step took 27 µs: 4.7 times faster, with the same readings, the same seeds and the same reports. A storage in one block per type of sensor would remove the virtual calls. But they cost less than 1 % of the step, so the change of API is not worth it.

The benchmark is a disabled test, so that `make check` stays short. Run it alone, in a release build for numbers you compare:

```bash
./build/linux-gcc-debug/bin/RobotIK-tests --gtest_also_run_disabled_tests --gtest_filter='SensorBench.*'
```

To find where the time goes, run the same command under a profiler (`perf record`, then `perf report`).

## 🎯 What the profile measured

This profile predates the separation of the scene from the runtime. It measured `compages::world::World::update` (31 %, the scene graph of Compages, outside the sensors), the IMU computation (16 %), and the copy of each reading into its component (15 %). Today `RoboticCell` copies the robots into the shared world at each step but leaves the transforms to their readers: a view, a camera picture, a tool path or a range scanner calls `World::update` before it reads, so a run without them never computes the transforms. A direct `RobotRuntime::step` no longer updates any scene. Measure the path your program uses before comparing timings.

## 🚧 Limits

- No benchmark runs in CI: a slower step is not detected automatically.
- The benchmark measures the average time of a step, not the slowest one. For a real robot the slowest step matters ([The real-time core](14-the-real-time-core.md)).

## 🔗 Next

[The real-time core](14-the-real-time-core.md): why the step of a robot must not allocate, and how RobotIK checks it.
