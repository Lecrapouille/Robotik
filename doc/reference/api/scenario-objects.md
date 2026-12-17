# 🎬 Scenario objects

[⏫ API reference](README.md)

Headers in `RobotIK/Simulation/Scenario/`. Usually built by the host; useful in tests.

| Class | Role |
|-------|------|
| `loadScenario(path, assets)` | Parse a scenario and its world; returns a `Result<Scenario>` |
| `ScenarioSource`, `ConfigNode` | The YAML as an editable tree: `loadScenarioSource`, `overrideValue(source, "world.entities.x.y", ...)`, then `readScenario` |
| `Experiment` | Cases, seeds, evaluation: `loadExperiment`, `scenarioOf(experiment, case, assets)` |
| `CellDesc`, `EntityDesc` | The parsed world (Cell layer data: `findEntity`, `onlyRobot`, `robotsOf`) |
| `Trajectory` | A joint or cartesian list of waypoints: `loadTrajectory(file, world)`, `saveTrajectory(file, trajectory)` ([Waypoints and trajectories](../../concepts/07-waypoints-and-trajectories.md)) |
| `AssertionEngine`, `Check` | Verdicts: `verdict`, `text`, `detail`, and `ok(check)` |
