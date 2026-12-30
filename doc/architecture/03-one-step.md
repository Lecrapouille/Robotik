# 🛤 One step of a run

[⏫ Architecture](README.md)

When you reach for a cup, you move your hand a little, look, and correct the move. A robot works in the same loop, many times per second: it decides, it moves, it measures, and it decides again with what it measured. RobotIK calls one turn of this loop a **step**, and the time between two steps the **control period** (`dt`, often 10 ms). This page follows one step from the decision to the next one, first in words, then in the order of the calls.

## 🔄 The loop in words

```mermaid
flowchart TD
    scenario["Scenario (YAML file)"] --> tree["Behavior tree<br/>what to do next"]
    tree --> scheduler["SkillScheduler<br/>may it run now? arm free, no fault"]
    scheduler --> skill["Skill<br/>how to do it"]
    skill --> robot["Robot and its actuators<br/>joint targets, gripper on or off"]
    robot --> backend["Backend<br/>MuJoCo, another simulator, later a driver"]
    backend --> sensors["Sensors<br/>camera, IMU, range scanner, force"]
    sensors --> perception["Perception<br/>detectors"]
    perception --> beliefs["Beliefs<br/>what the robot thinks is true"]
    beliefs -- "read at the next step" --> tree
    backend -. "truth, for the judge only" .-> assertions["Assertions<br/>did the job succeed?"]
```

Read it as a sentence: the decisions give commands, the robot moves, the sensors measure, the perception updates the beliefs, and the next decision reads them. On the side, the assertions judge the run on the truth of the simulator, which the decisions never see. On a real robot the dashed arrow disappears: there is no judge inside the program.

Each box has its own page: the scheduler in [Resources](08-resources.md), the robot in [The robot](05-the-robot.md), the backend in [Backends](07-backends.md), the beliefs in [Truth and belief](10-truth-and-belief.md).

## 🧩 Who calls whom

Three classes share the work of a step. Each one adds a ring around the one below it.

| Class | Layer | Its part of the step |
|-------|-------|----------------------|
| `RoboticCell::step` | Robot | moves every robot one period: commands out, physics (if any), measures in, sensors |
| `Mission::update` | Mission | runs the controller and scheduler before the cell moves |
| `Simulation::step` | Package | add the faults, the perception mocks, the story and the scenario logic around the mission, then judge the assertions |

On hardware, call `mission.update(dt)`, `cell.step(dt)`, then `mission.afterStep()` after successful I/O. In a simulated world only call `simulation.step(dt)`. The simulation inserts truth updates and the story between pictures and speech.

## ⏱ The order inside one step

![A simulation applies faults before decisions, moves the robots, updates perception and dialog, and calls the scenario logic. It checks assertions before deciding whether to finish.](images/simulation-step.svg)

The order is not a detail: it decides what each part can see. In the [camera example](01-the-big-picture.md#-an-example-one-job-two-camera-failures):

- A fault takes effect **before** the decision. A skill requested in this step already sees the camera as unavailable.
- The decision happens **before** the robots move. A command given now is sent in this step.
- The sensors sample **after** the robots move. The next decision can use the new measurement. A sensor with a latency delivers it later ([Time](04-time.md)).
- The assertions are judged **after** everything moved. They see the world as the robot left it.

The [detection skill](../../src/autonomy/Skills/ObjectSkills.cpp) also counts the observations it already has and waits for a new one. Without this, a reading from an earlier attempt could make the current attempt succeed.

The calls to the scenario logic of a plugin (`setup`, `reset`, `act`, `simulate`, `observe`, `status`, `measure`) are drawn in [ScenarioLogic](../reference/api/scenario-logic.md#-the-loop-of-one-run).

## 🦾 When several robots share one world

If one arm holds a tray while another arm drills it, both must see the same instant of the world. `RoboticCell::step` ([RoboticCell.cpp](../../src/runtime/Robot/RoboticCell.cpp)) writes this order once, for any number of robots:

1. Every robot puts its failed actuators in their safe state and sends its commands (`secure`, `write`).
2. The shared physics advances once (`PhysicsWorld::advance`), if there is one.
3. Every robot reads its measures, its health and the clock (`read`).
4. Every robot samples its sensors (`sense`).

`SimulatedCell::step` keeps this order and adds the simulated world between steps 3 and 4: it copies the bodies of the physics into the 3D world, copies the robot poses into their scenes, updates the world once, and only then lets the sensors sample it. After the sensors, each scene shows the new readings, and the cell updates the grasps and counts the contacts.

A program with one robot and a 3D scene calls `RobotScene::step`, which does the same for one robot. A direct call to `RobotRuntime::step` moves the robot but does not refresh the drawing: the runtime does not know that a scene exists.

## ✅ When a run ends

After the mission step, [`Simulation::settle`](../../src/simulation/Package/Simulation.cpp) judges the assertions of the current step. It then checks the result of the controller, a stop asked by the scenario logic, the end of a dialog and the timeout. When the run ends, `finish` judges the final assertions.

A controller can succeed while a final assertion fails: the arm may release the cube outside the box. The [scenario file](../reference/04-scenario-file.md#-assertions) says which results count as a pass.

## 🔗 Next

[Time](04-time.md): what `dt` means, where the clock comes from, and what a late reading is.
