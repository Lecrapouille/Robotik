# 🎯 `ScenarioLogic`

[⏫ API reference](README.md)

Header: `RobotIK/Mission/ScenarioLogic.hpp`. What your plugin adds to a generic simulation. All methods are optional.

| Method | Called | Typical use |
|--------|--------|-------------|
| `setup(Mission&, SceneView* view)` | Once, after the world is built and before its physics, before the first reset. `view` is null in headless | Add skills, detectors, decorations, story keywords (`addStoryAction`, [story file](../story-file.md#-actions-of-a-plugin)); tune `cell().physicsOptions()`; maybe your own backend |
| `reset(Mission&, Seed)` | Each episode start, after the robot and objects are reset | Clear state; derive random streams from the seed |
| `act(RobotContext&, Seconds dt)` | After each robot step | Command the robot from what it measures and believes; no ground truth |
| `simulate(RoboticCell&, Seconds dt)` | After `act`, in simulation only | What the world does by itself: a conveyor, ink on a canvas; it gets the cell only, no skill nor belief |
| `observe(Mission const&, Seconds dt)` | After `simulate` | Read the truth on `cell()` and count for the metrics; a const mission commands nothing |
| `measure(Mission const&, Metrics&) const` | When assertions or reports need values | `metrics.set("name", value)` |
| `Status status(RobotContext const&) const` | After each step, **only without behavior tree** | `SUCCESS` / `FAILURE` end the run; `RUNNING` / `IDLE` continue |
