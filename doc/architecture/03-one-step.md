# 🛤 One step of a run

[⏫ Architecture](README.md)

A robot works in a loop, many times per second: it decides, it moves, it looks, and it decides again with what it saw. RobotIK calls one turn of this loop a step. This page follows one decision from its start to the next one.

## 🔄 The loop

```mermaid
flowchart TD
    scenario["Scenario (YAML file)"] --> tree["Behavior tree<br/>what to do next"]
    tree --> scheduler["SkillScheduler<br/>may it run now? arm free, no fault"]
    scheduler --> skill["Skill<br/>how to do it"]
    skill --> robot["Robot and its actuators<br/>joint targets, gripper on or off"]
    robot --> backend["Backend<br/>MuJoCo, another simulator, later hardware"]
    backend --> sensors["Sensors<br/>camera, IMU, lidar, force"]
    sensors --> perception["Perception<br/>detectors"]
    perception --> beliefs["Beliefs<br/>what the robot thinks is true"]
    beliefs -- "read at the next step" --> tree
    backend -. "truth, for the judge only" .-> assertions["Assertions<br/>did the job succeed?"]
```

Read it as a sentence: the decisions give commands, the robot moves, the sensors look, the perception updates the beliefs, and the next decision reads them. On the side, the assertions judge the run on the truth of the simulator, which the decisions never see.

Each box has its own page: the scheduler in [Resources](08-resources.md), the robot in [The robot](05-the-robot.md), the backend in [Backends](07-backends.md), the beliefs in [Truth and belief](10-truth-and-belief.md).

## ⏱ The order inside one step

`Simulation::step(dt)` (`src/RobotIK/Simulation/Package/Simulation.cpp`) runs one step. It calls `Mission::step` (`src/RobotIK/Mission/Mission.cpp`), which calls `RoboticCell::step` (`src/RobotIK/Simulation/Cell/RoboticCell.cpp`). Then the simulation judges the assertions. In this order:

![The order of one simulation step.](images/simulation-step.svg)

The plugin is called after the step, with `Plugin::update(dt)`, by the host.

The calls to the scenario logic (`setup`, `reset`, `act`, `simulate`, `observe`, `status`, `measure`) are drawn in [ScenarioLogic](../reference/api/scenario-logic.md#-the-loop-of-one-run).

## 🔗 Next

[Time](04-time.md): what `dt` means, and where the clock comes from.
