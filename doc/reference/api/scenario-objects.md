# 🎬 Scenario objects

[⏫ API reference](README.md)

Headers in `RobotIK/Simulation/Scenario/`. Usually built by the host; useful in tests.

| Class | Role |
|-------|------|
| `loadScenario(path, assets)` | Parse a scenario and its world; returns a `Result<Scenario>` |
| `ScenarioSource`, `ConfigNode` | The YAML as an editable tree: `loadScenarioSource`, `overrideValue(source, "world.entities.x.y", ...)`, then `readScenario` |
| `Experiment` | Cases, seeds, evaluation: `loadExperiment`, `scenarioOf(experiment, case, assets)` |
| `CellDesc`, `EntityDesc` | The parsed world (Cell layer data: `findEntity`, `onlyRobot`, `robotsOf`) |
| `Trajectory` | A joint or cartesian list of waypoints: `loadTrajectory(file, world)`, `saveTrajectory(file, trajectory)` ([Waypoints and trajectories](../../concepts/05-waypoints-and-trajectories.md)) |
| `AssertionEngine`, `Check` | Verdicts: `verdict`, `text`, `detail`, and `ok(check)` |

## ▶ Play a run to its end

Header `RobotIK/Simulation/Package/Play.hpp`: the loops of robotik-run, for another program. A run steps by 10 ms until its scenario ends, its timeout, or 600 s of host time, then evaluates its final assertions.

| Function | Role |
|----------|------|
| `openScenario(file, { .inputs, .llm, .plugins, .view })` | Open a scenario of a plugin package with the inputs and the language model of the user; returns a `Result<StandaloneSimulation>` |
| `openCase(experiment, case, llm)` | Open one case of an experiment |
| `playRun(opened, { .case_id, .seed, .metrics, .pace, .log, .stepped })` | Play it to its end; returns its `RunRecord`. The simulation stays open, to read its trace |
| `playExperiment(experiment, { .runs, .llm, .pace, .finished, .recorded })` | Play the runs of `planRuns` or `readFailedRuns`; returns the `RunReport` |
| `playFactory(factory, pace)` | Play a factory to its end |
| `writeTrace(simulation, out)` | Write the story, each skill run and each plan, as robotik-run prints them |

```cpp
robotik::Result<robotik::StandaloneSimulation> opened = robotik::openScenario(
    "lib/robotik/plugins/HelloWorld/scenarios/reach.scenario.yaml");
robotik::RunRecord const record = robotik::playRun(opened.value(), { .seed = 7U });
```

The test `tests/Plugin/TestPlay.cpp` runs these calls. From C, `rk_run` ([robotik_c.h](../../../bindings/c/robotik_c.h)) plays a scenario the same way and returns the report as JSON.

