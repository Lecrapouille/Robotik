# 🏭 Cells and factories

[⏫ Concepts](README.md)

A factory is not one robot. It is a line of cells: one cell loads the part, the next one welds it, the last one packs it. Inside a cell, several robots share a table, a camera above it and a conveyor. Between two cells, a belt or a shelf holds a few parts. This page explains how RobotIK splits this into three levels, and why the levels do not see each other more than a real factory allows.

## 🤖 Three levels: robot, cell, factory

| Level | What it holds | Who decides | Context of the decisions |
|-------|---------------|-------------|--------------------------|
| Robot | joints, sensors, actuators of one robot | its skills | `RobotContext` |
| Cell | the robots, the devices fixed to the cell, one physics, the shared beliefs | a behavior tree or the PDDL planner, the skills of the cell | `CellContext` |
| Factory | several cells, the buffers between them, one clock | the factory: it moves the parts between the cells | the beliefs of each cell |

A cell is a [scenario](02-worlds-scenarios-experiments.md): a world file, a controller and a verdict. A factory is a file that names several scenarios and the buffers between them ([the factory file](../reference/09-factory-file.md)).

## 🧭 The cell has a context of its own

Before, the planner of a cell of two arms read the context of the first robot of the world file. A plan then depended on the order of the robots in the file. A belt that belongs to neither arm got the context of an arm too.

Now the cell has its own context, `CellContext`: the beliefs, the time, the robots (read only) and the devices of the cell. It names no robot. The planner, its observers, the conditions of a behavior tree and the skills of the cell read it (`Mission::getCellContext()`). A skill of one robot gets a `RobotContext`, which is the context of the cell plus the robot it drives.

```cpp
// An observer of the planner names the robot that the plan names.
domain.observe("holding",
               [](robotik::CellContext const& p_context, robotik::Args p_args)
               {
                   robotik::Robot const* arm =
                       robotik::findTeammate(p_context, p_args[0]);
                   return arm == nullptr ? robotik::Truth::Unknown
                                         : robotik::truth(heldObject(*arm) == p_args[1]);
               });
```

A cell with one robot may ask for it with `onlyRobot(context)`. With several robots this call throws. In the same way, a skill that names no robot (`SkillSpec::robot` empty) runs on the only robot, and the scheduler throws when the cell has several. No robot is implicit.

A skill that drives no robot derives from `CellSkill`: the belt of `demos/DualArm` is one. It reserves its devices like any skill, by its resources. It takes no precondition, since a precondition reads a robot.

## 📷 Devices of the cell

A camera fixed above the table belongs to the cell, not to an arm. The world file lists it under `cell:` ([world file](../reference/02-world-file.md#-devices-of-the-cell)). Its resource is `cell.top_camera`, next to `left.wrist_camera` and `right.wrist_camera`: a learned policy of two arms (a VLA) reads the three images.

Inside, the devices of the cell are a robot without joints and without a backend, with the id `cell` (`RoboticCell::getDevices()`). The sensors, the faults, the resources and the noise of a robot then work for the cell with no new code. This robot is not in `RoboticCell::robots()` nor in `CellContext::team`, so no skill drives it as an arm. `CellContext::devices` gives it to the skills. Nothing of the cell moves, so a device of the cell is a camera, a range scanner, a microphone or a speaker, with its pose in the world frame.

## 🏭 A factory is cells joined by buffers

Each cell keeps its own physics. A part does not fall from one cell into the next one: it leaves a cell into a buffer, waits for the transit time, and the next cell takes it. Two cells that touch each other, such as two arms that pass a tray from hand to hand, are one cell: one world file.

The factory moves the parts the way a line controller does on its network. It does not read the truth of the cells:

- before each step, it writes two facts in the beliefs of each cell: `(memory parts_waiting)`, the parts the cell may take now, and `(memory output_room)`, the room in the buffer after it;
- the scenario logic of the cell publishes two counters: `factory.parts_in` (parts taken) and `factory.parts_out` (parts put out);
- after the step, the factory moves the parts by the change of these counters.

A cell that takes a part that nobody gave, or puts one out where there is no room, adds one to `factory.errors`: its logic did not read its beliefs. Every cell moves by the same time at each step, so the factory has one clock.

`demos/FactoryLine` runs a loading cell (2 s a part) and a welding cell (3 s a part), joined by a belt of two places and 1.5 s:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/FactoryLine/factories/line.factory.yaml
```

```text
[PASS] (== factory.produced 5)  (factory.produced = 5)
[PASS] (== factory.errors 0)  (factory.errors = 0)
[PASS] (<= belt.level 2)  (belt.level = 0)
[PASS] (< time 22)  (time = 18.67)
factory line: job done at 18.67 s
  ...
  factory.cycle = 3
[PASS] line
```

## ⏱ The cycle time: a flowshop in max-plus algebra

A line where every part visits the same machines in the same order is a **flowshop**. Each cell and each buffer is a machine; the pallets carry the parts. Its timed event graph (a Petri net where each place has one input and one output) has three kinds of circuits:

- each cell alone: one part at a time, its `cycle`;
- each buffer alone: `transit` divided by its `capacity`, since its places work in parallel;
- the tour of a pallet: the sum of every time, divided by the number of pallets.

In max-plus algebra, the cycle time of the line is the largest mean of these circuits: the bottleneck. For `demos/FactoryLine` it is the welding cell, 3 s. The factory publishes it as `factory.cycle` (`cycleTime()` in `FactoryFile.hpp`). The run measures what it gave: 5 parts in 18.67 s. That is the first part after 3.5 s (2 s of loading, 1.5 s on the belt), then about one part every 3 s.

The tutorial [Find the bottleneck of a cell](../tutorials/10-find-the-bottleneck.md) makes the belt of `FactoryLine` slow, then gives it one more place: a place of a belt costs much less than a machine.

`writeFlowshop()` writes the same line as a table (`.flowshop`) that [TimedPetriNetEditor](https://github.com/Lecrapouille/TimedPetriNetEditor) opens. TimedPetriNetEditor then draws the Gantt chart and finds the critical circuit:

```text
machine\pallet,parts*4
load,2
belt*2,1.5
weld,3
```

Inside one cell, nobody writes the cycle of each machine: the cell repeats skills, and the chronometer measures them. `robotik-run x.scenario.yaml --flowshop graph.json` builds the event graph of the run (one operation per skill, one circuit per resource, in the order the run used it) and gives its cycle time and critical circuit ([Cycle time](../reference/04-scenario-file.md#-cycle-time)). The Flowshop panel of the simulator shows the same measure. `robotik-run --check` looks for a blocking of the GRAFCET of a cell before any run.

## 🚧 Limits

- The factory runs in `robotik-run` only. The simulator opens one cell, a scenario of the factory, which works alone without end when no factory writes its facts.
- One line only for the cycle time and the table: one source, one sink, each cell with one input and one output buffer at most. A factory with branches runs, but it has no `factory.cycle`.
- All the parts are of one kind. The pallets of several products (columns of a flowshop) are not modelled.
- A cell takes its parts by counters, not by objects: the part that leaves a cell is not an entity of the next one. A scenario that needs the part as an object places it itself when it takes it.
- The coordination is the rule of the buffers, written in C++. A Petri net written by hand to coordinate the cells (the runtime of TimedPetriNetEditor) is future work (ROADMAP.md).

Next: [The factory file](../reference/09-factory-file.md).
