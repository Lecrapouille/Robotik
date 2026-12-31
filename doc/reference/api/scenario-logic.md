# 🎯 `ScenarioLogic`

[⏫ API reference](README.md)

Include `RobotIK/Simulation/Package/ScenarioLogic.hpp` and derive from
`robotik::ScenarioLogic`. All callbacks are optional.

## 🧩 Two sides, two classes

What commands the robots and what plays the world are two different jobs. A real robot has only the first one.

| Class | Its methods | Where it runs |
|-------|-------------|---------------|
| `MissionLogic` (`RobotIK/Mission/MissionLogic.hpp`) | `setup(Mission&)`, `reset(Seed)`, `act`, `status` | real robots and simulation |
| `ScenarioLogic`, which derives from it | the same, and `setup(Simulation&)`, `reset(Simulation&, Seed)`, `simulate`, `observe`, `measure` | simulation only |

Write a `MissionLogic` when your code only reads and commands the robots, and give it to a mission with `mission.useLogic(logic)`. The `Mission` calls `act` and `status` in both cases, so the code runs in the same order on the robot and in the simulator.

## 📋 The methods

[Reception](../../../demos/Reception/src/Plugin.cpp) binds the drive once
in `setup`. The [escort skill](../../../demos/Reception/src/Escort.cpp)
follows estimates. Only the [kinematic backend](../../../demos/Reception/src/PlanarBase.cpp)
integrates the simulated motion. The configured segments must be clear.
This example tests waiting for a visitor, losing the track and returning to
the desk. It cannot test collision avoidance, route planning or wheel slip.

The order is in `Mission::update` (`src/autonomy/Mission/Mission.cpp`) and `Simulation::step` (`src/simulation/Package/Simulation.cpp`). [The order inside one step](../../architecture/03-one-step.md#-the-order-inside-one-step) shows the rest of the step.

For portable setup override `setup(Mission&)`. For world configuration
override `setup(Simulation&)`. A logic may have both: the `Mission` calls the
first one, here as on real robots, then the `Simulation` calls the second one.
`reset` works the same way. In episode callbacks use `simulation.mission()` for
skills and beliefs and `simulation.cell()` for the shared physical world.

| Method | Called | Typical use |
|--------|--------|-------------|
| `setup(Simulation&)` | Once, after the world is built and before its physics, before the first reset. The same with and without a view | Add skills, detectors, decorations, story keywords (`addStoryAction`, [story file](../07-story-file.md#-actions-of-a-plugin)); tune `cell().physicsOptions()`; put the look in the world (`cell().paintGround`, `cell().openCanvas`); maybe your own backend |
| `reset(Seed)` | Each episode start, before the objects are placed | Clear what the logic remembers; derive random streams from the seed |
| `reset(Simulation&, Seed)` | Just after, once the robot and the objects are at their start | The same, when it needs the world |
| `act(RobotContext&, Seconds dt)` | After each robot step | Command the robot from what it measures and believes; no ground truth |
| `simulate(SimulatedCell&, Seconds dt)` | After `act`, in simulation only | What the world does by itself: a conveyor, ink on a canvas; it gets the cell only, no skill nor belief |
| `observe(Simulation const&, Seconds dt)` | After `simulate` | Read the truth on `cell()` and count for the metrics; a const mission commands nothing |
| `measure(Simulation const&, Metrics&) const` | When assertions or reports need values | `metrics.set("name", value)` |
| `Status status(RobotContext const&) const` | After each step, **only without behavior tree** | `SUCCESS` / `FAILURE` end the run; `RUNNING` / `IDLE` continue |

## 🔁 The loop of one run

The mission calls `setup` once, then `reset` at each episode, then the step methods until the run ends:

```mermaid
flowchart TD
    setup["setup(Simulation&) before the cell is activated"] --> reset["reset(Simulation&, seed)<br/>each episode"]
    reset --> physics["Mission::update: controller tick,<br/>SimulatedCell::step (physics), story, dialog"]
    physics --> act["act(RobotContext&, dt)<br/>once per robot"]
    act --> simulate["simulate(SimulatedCell&, dt)"]
    simulate --> observe["observe(Simulation const&, dt)"]
    observe --> status{"status(RobotContext const&)<br/>only without tree, planner,<br/>GRAFCET nor dialog"}
    status --> measure["measure(Simulation const&, Metrics&)<br/>assertions read the metrics"]
    measure --> ended{"run ended?"}
    ended -- no --> physics
    ended -- "yes, next episode" --> reset
```

## 📞 Who calls it

The host (`robotik-run`, `robotik-sim`) steps the `Simulation`. The `Simulation` steps its `Mission`, and the `Mission` calls the scenario logic:

```mermaid
sequenceDiagram
    participant Host as Host (robotik-run / robotik-sim)
    participant Sim as Simulation
    participant Mission
    participant Cell as SimulatedCell
    participant Logic as ScenarioLogic

    Note over Sim,Logic: Simulation constructor
    Sim->>Logic: setup(simulation)
    Host->>Sim: reset(seed)
    Sim->>Mission: reset(seed)
    Sim->>Logic: reset(simulation, seed)
    loop each step, until the run ends
        Host->>Sim: step(dt)
        Sim->>Mission: step(dt)
        Mission->>Cell: step(dt)
        loop each robot
            Mission->>Logic: act(context, dt)
        end
        Mission->>Logic: simulate(cell, dt)
        Mission->>Logic: observe(mission, dt)
        opt no tree, planner, GRAFCET nor dialog
            loop each robot
                Mission->>Logic: status(context)
            end
        end
        Sim->>Mission: metrics()
        Mission->>Logic: measure(mission, metrics)
        Sim->>Sim: assertions, outcome
    end
```

### 🎯 Example

A logic that counts the steps and publishes the count:

```cpp
class CountSteps final: public robotik::ScenarioLogic
{
public:

    void reset(robotik::Simulation&, robotik::Seed) override
    {
        m_steps = 0;
    }

    void observe(robotik::Simulation const&, robotik::Seconds) override
    {
        ++m_steps;
    }

    void measure(robotik::Simulation const&,
                 robotik::Metrics& p_metrics) const override
    {
        p_metrics.set("steps", double(m_steps));
    }

private:

    int m_steps = 0;
};
```

The plugin gives it to a scenario in its table (`{ "count", robotik::logic<CountSteps>() }`), and an assertion of the scenario reads the metric: `(> steps 100)`.
