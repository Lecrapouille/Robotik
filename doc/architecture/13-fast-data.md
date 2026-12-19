# ⚡ Fast data

[⏫ Architecture](README.md)

A run can have thousands of steps, and reinforcement learning plays thousands of runs. A step that is a little slow costs hours at the end. This page explains how RobotIK stores the data that is read at every step, and why it measures before it changes anything.

## 🗃 What ECS means

ECS (entity, component, system) is a way to store data, used by many video games. An entity is only a number. A component is plain data put on an entity: a pose, a reading. A system is a loop over all the entities that have some components. The data of one kind sits side by side in memory, so the loop is fast. Compages stores the world this way, and RobotIK uses it for what runs at every step.

## 📐 Four rules

1. **Find by name once, then use a handle.** A name is for people and for YAML files. A search by name walks a tree and compares text. Code that runs at every step keeps a handle found once: `JointId` for a joint, `LinkRef` (`Robot::requireLink`) for a link, `ResourceId` for a resource. A handle found during an episode is dropped at the reset and found again. A `LinkRef` is opaque (a frame index and its robot, no ECS entity) and stays good across resets. Used on another robot, it throws `std::logic_error`.
2. **Many small values of one kind: arrays.** `JointSet` keeps one array per field (positions, speeds, efforts, targets), not one object per joint. This is called a structure of arrays. It keeps the memory compact and the loops fast.
3. **Results of the step: components.** In simulation, `RobotScene::publishReadings` copies each new reading to the entity of the sensor link (`ImuReading`, `RangeScanReading`...). The 3D view and the inspectors read the components; they do not ask the sensor.
4. **Rare events and choices of the user: classes.** `ScenarioLogic`, `Plugin`, `PlanningEngine`, `Skill`, `SceneView` and `RobotBackend` keep virtual methods. They run a few times per step at most, and a plugin must be able to add its own kind.

## 📊 Measure before you change the storage

The sensors show why. With 64 IMUs and 8 lidars on one arm (`tests/Sensors/BenchSensors.cpp`, physics off, debug build), a step took 130 µs. The profiler gave 66 % of the time to find the link of each sensor by its name at each sample, 8 % to find its kinematic frame by its name, and almost nothing to the virtual `Sensor::sample` calls.

After rule 1 (`LinkRef`), a step took 27 µs: 4.7 times faster, with the same readings, the same seeds and the same reports. A storage in one block per type of sensor would remove the virtual calls. But they cost less than 1 % of the step, so the change of API is not worth it today.

## 🎯 What the profile measured

This profile predates the separation of the scene from the runtime. It measured `compages::world::World::update` (31 %, the scene graph of Compages, outside the sensors), the IMU computation (16 %), and the copy of each reading into its component (15 %). Today `RoboticCell` updates the shared world once before the sensors sample. A direct `RobotRuntime::step` no longer updates the scene. Measure the path your program uses before comparing timings.

## 🔗 Next

[The real-time core](14-the-real-time-core.md): why the step of a robot must not allocate, and how RobotIK checks it.
