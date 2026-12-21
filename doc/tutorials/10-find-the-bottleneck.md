# 🏭 Find the bottleneck of a cell

[⏫ Tutorials](README.md)

A cell makes parts. Your manager asks two questions: how many parts per hour, and which machine to buy to make more? A guess is often wrong. The slowest machine is not always the one that limits the cell, and a faster machine in the wrong place gives nothing. In this tutorial, RobotIK measures the cell and tells you what limits it.

You use the `MachineTending` demo. One arm serves two machines: it takes a part from the stock, loads machine M1 (machining, 10 s), moves the part to machine M2 (control, 6 s), then puts it on the output. A [GRAFCET](../reference/glossary.md#-mission) gives the order of the work of the arm.

![The MachineTending cell seen from behind the arm: the stock tray with red parts on the left, M1 (orange) and M2 (blue) in front, each with an open chamber and a body behind it, and the output belt on the right. The arm loads a part in M1 while the door of M2 is closed.](images/machine-tending.png)

The arm carries the parts with a suction cup. Each machine has an open chamber where the arm puts the part. While the machine works, a grey door comes out of its body and closes the chamber. The arm puts each finished part on the green place at the start of the belt. The belt carries it away, and at its end an operator puts it back in the stock, so that the cell never runs out of parts. The durations come from the course "Graphes d'événements et algèbre (max,+)":

| Skill | What the arm or the machine does | Duration |
|-------|----------------------------------|----------|
| `Goto(stock)`, `Goto(m1)`, `Goto(m2)` | the arm moves without a part | 1 s |
| `Load` | the arm takes a part from the stock and loads M1 | 2 s |
| `Machine(m1)` | M1 machines the part | 10 s |
| `Transfer` | the arm moves the part from M1 to M2 | 2 s |
| `Machine(m2)` | M2 controls the part | 6 s |
| `Unload` | the arm puts the part from M2 on the output | 2 s |

Two words come back in every step. The **cycle time** is the time between two parts once the cell runs steadily. The **critical circuit** is the loop of operations that sets the cycle time. Only a faster operation on the critical circuit makes the cell faster.

## ▶ 1. Measure one part at a time

In the scenario `one_part`, the arm takes a part, follows it to the output, then takes the next one. Run it with `--flowshop`. This option measures the run (the chronometer) and writes its event graph to a file:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/MachineTending/scenarios/one_part.scenario.yaml --flowshop one_part.json
```

After the list of the skills, the chronometer prints:

```text
flowshop: 6 operations, 10 places, from 52 runs
  Goto(stock)  1.00 s (+/- 0.00 s, 9 runs)
  Load  2.00 s (+/- 0.00 s, 9 runs)
  Machine(m1)  10.00 s (+/- 0.00 s, 9 runs)
  Machine(m2)  6.00 s (+/- 0.00 s, 8 runs)
  Transfer  2.00 s (+/- 0.00 s, 9 runs)
  Unload  2.00 s (+/- 0.00 s, 8 runs)
  cycle 23.00 s (157 parts per hour)
  critical circuit: Goto(stock) -[arm.arm]-> Load -[m1]-> Machine(m1) -[m1]-> Transfer -[m2]-> Machine(m2) -[m2]-> Unload -[arm.arm]-> Goto(stock)
  resources on it: m1 m2 arm.arm
  bottleneck: no resource alone: the order of the work
```

Each operation is a skill that succeeded, with the mean of its durations. The cell gives one part every 23 s. The critical circuit goes through every operation: 1 + 2 + 10 + 2 + 6 + 2 = 23 s. Only one part is in the cell at a time, so the machines wait for the arm and the arm waits for the machines. No machine alone is the limit: the order of the work is.

The chronometer finds this circuit without the GRAFCET. It reads which skills used which resource, and in which order. A skill that loads or unloads a machine reserves the resource of the machine (`m1`, `m2`): this is how the chronometer sees the part go from the arm to the machine and back.

## ▶ 2. Change the order, not the machines

In the scenario `two_parts`, the arm loads a new part in M1 as soon as M1 is empty. While M1 machines, the arm takes the previous part out of M2. Two parts are in the cell. Run it:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/MachineTending/scenarios/two_parts.scenario.yaml --flowshop two_parts.json
```

```text
  cycle 15.00 s (240 parts per hour)
  critical circuit: Goto(stock) -[arm.arm]-> Load -[m1]-> Machine(m1) -[m1]-> Transfer -[arm.arm]-> Goto(stock)
  resources on it: m1 arm.arm
  bottleneck: no resource alone: the order of the work
```

The same cell gives 240 parts per hour instead of 157: 53 % more, with the same machines. The critical circuit is now 1 + 2 + 10 + 2 = 15 s: the arm goes to the stock, loads M1, M1 machines, the arm takes the part out. M2 is not on it any more: M2 has time to wait.

## 🧪 3. Which machine to buy?

The experiment `what_if` runs `two_parts` four times. Each case changes the duration of one machine:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/MachineTending/experiments/what_if.experiment.yaml
```

```text
[PASS] now                      seed=0      timeout at 200 s (perception truth)  tending.period=15  tending.parts=12
[PASS] faster_m2                seed=0      timeout at 200 s (perception truth)  tending.period=15  tending.parts=12
[PASS] faster_m1                seed=0      timeout at 200 s (perception truth)  tending.period=12  tending.parts=15
[PASS] m1_even_faster           seed=0      timeout at 200 s (perception truth)  tending.period=11  tending.parts=17
what_if: 4/4 runs passed
```

`tending.period` is the time between the two last parts. A faster M2 (4 s instead of 6 s) changes nothing: M2 is not on the critical circuit, so the money is lost. A faster M1 (7 s) gives 12 s. With M1 at 5 s, the cycle is 11 s and the critical circuit moves. To see where, edit `u1: 10.0` to `u1: 5.0` in the copy of the scenario in `build/linux-gcc-debug/lib/robotik/plugins/MachineTending/scenarios/two_parts.scenario.yaml`, then run it again with `--flowshop`:

```text
  cycle 11.00 s (327 parts per hour)
  critical circuit: Goto(m1) -[arm.arm]-> Transfer -[m2]-> Machine(m2) -[m2]-> Unload -[arm.arm]-> Goto(m1)
  resources on it: m2 arm.arm
```

Now M2 is on the critical circuit: 1 + 2 + 6 + 2 = 11 s. An M1 faster than 5 s gives nothing more.

Sometimes a change that costs less than a machine is enough. The empty move of the arm to the stock (1 s) is on the critical circuit of `two_parts`. Put `u1` back to `10.0`, and set `move: 0.5` (a stock nearer to M1). The cycle becomes 14.50 s (248 parts per hour), without a new machine. Copy the original file back over your changes:

```bash
cp demos/MachineTending/scenarios/two_parts.scenario.yaml build/linux-gcc-debug/lib/robotik/plugins/MachineTending/scenarios/
```

## 🔍 4. See it in the simulator

Open the scenario in the simulator: **Demos → Machine tending → GRAFCET → Reload M1 first (S2)**, then press **Play**. The **Flowshop** tab, next to the Timeline, measures the run each simulated second:

![The Flowshop panel of the simulator on the scenario two_parts: cycle 15 s, 240 parts per hour; the event graph with the critical circuit Goto(stock), Load, Machine(m1), Transfer in red; a red box around the arm in the 3D view.](images/simulator-flowshop.png)

The picture comes from this command:

```bash
./build/linux-gcc-debug/bin/robotik-sim build/linux-gcc-debug/lib/robotik/plugins/MachineTending/scenarios/two_parts.scenario.yaml --workspace mission --maximize flowshop --at 120 --screenshot-ui flowshop.png
```

- **Event graph** draws one box per skill and one arrow per resource between two skills. The critical circuit is red.
- **Gantt** shows the work of each resource during three cycles. The operations of the critical circuit are red.
- **Matrix** gives a row per resource and a column per operation, with the mean time of the operation where it holds the resource. The total of a row is the work of the resource in one cycle: M1 14 s, M2 10 s, the arm 9 s. The cycle cannot be shorter than the largest total.
- **Circuits** gives the time per part of each resource. M1 needs 14 s per part, the arm 9 s, M2 10 s. None reaches 15 s alone: the cycle crosses M1 and the arm.
- **Estimate the cycle** runs a copy of the scenario as fast as possible, then measures it. The run shown does not change.

The 3D view puts a red box around the robots and machines of the critical circuit.

## 🚚 5. A conveyor costs less than a machine

A conveyor (a belt) or a buffer between two machines holds parts. In the event graph, each place of the belt is a token: the belt can carry that number of parts at the same time. The circuit of a belt takes its transit time divided by its number of places. A longer belt, or a larger buffer, adds places. It costs much less than a second machine.

So the rule is: the expensive machine must set the cycle time, never the belt. Give the belts and the buffers enough places so that their circuits stay shorter than the one of the expensive machine. Put a buffer before the expensive machine, so that it never waits for a part. After that, more places do not make the line faster: they only add parts that wait (work in progress), which take room and money.

The `FactoryLine` demo shows it. A loading cell (2 s a part) feeds a welding cell (3 s a part) through a belt of 2 places and 1.5 s. Its [factory file](../concepts/11-cells-and-factories.md) gives the cycle time of the line as `factory.cycle`. In the simulator, open the FactoryLine demo, click `factories/line.factory.yaml` in the Plugin panel, then **Display**: Package details shows the line as a flowshop table, one row per cell and per conveyor. Edit the copy in `build/linux-gcc-debug/lib/robotik/plugins/FactoryLine/factories/line.factory.yaml`: set `parts: 20` and `timeout: 200`, so that the line runs steadily. Then run it:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/FactoryLine/factories/line.factory.yaml
```

The assertions of the file are written for 5 parts, so the verdict is a failure. Read the numbers:

```text
factory line: job done at 64.08 s
  ...
  factory.produced = 20
  ...
  factory.cycle = 3
```

The welding cell sets the cycle: 3 s. Now make the belt slow: set `transit: 8`. Its circuit takes 8 / 2 = 4 s, more than the welding:

```text
factory line: job done at 88.31 s
  ...
  factory.produced = 20
  ...
  factory.cycle = 4
```

The belt is the bottleneck: the expensive welding cell waits for parts, and the 20 parts take 24 s more. Keep `transit: 8` and give the belt one more place, `capacity: 3`. Its circuit takes 8 / 3 = 2.67 s:

```text
factory line: job done at 70.57 s
  ...
  factory.produced = 20
  ...
  factory.cycle = 3
```

The welding cell sets the cycle again. The 6.5 s left, compared with the first run, is the longer trip of the first part on the belt (8 s instead of 1.5 s). Copy the original file back:

```bash
cp demos/FactoryLine/factories/line.factory.yaml build/linux-gcc-debug/lib/robotik/plugins/FactoryLine/factories/
```

## 🔢 6. The order of the parts

When several kinds of parts go through the same machines in the same order (a flowshop), the order of the parts changes the total time (the makespan). The scenario `johnson` sends three parts through M1, then M2:

| Part | M1 | M2 |
|------|----|----|
| J1 | 3 s | 6 s |
| J2 | 5 s | 2 s |
| J3 | 1 s | 2 s |

Johnson's rule gives the best order for two machines. First, the parts that are shorter on M1 than on M2, by increasing M1 time: J3, then J1. Then the other parts, by decreasing M2 time: J2. The experiment `johnson` compares the order J1 J2 J3 with this order:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/MachineTending/experiments/johnson.experiment.yaml
```

```text
[PASS] given                    seed=0      controller succeeded at 13.01 s  tending.makespan=13
[PASS] johnson                  seed=0      controller succeeded at 12.01 s  tending.makespan=12
johnson: 2/2 runs passed
```

With J3 first, M2 starts after 1 s instead of 3 s, and it waits less between the parts.

## 🔒 7. A GRAFCET that blocks

A faster cell is useless if it stops. A cell blocks when parts occupy the machines in an order that nobody can leave. In the scenario `wrong_order`, the arm loads M1, then waits until M2 has finished a part. But M2 gets its part only from the transfer that comes after. Check it without a run:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/MachineTending/scenarios/wrong_order.scenario.yaml --check
```

```text
check: 7 situations
  BLOCKED after:
    start
    Goto(stock) starts
    Goto(stock) succeeds, Robot T0 (done(Goto(stock)))
    Load starts
    Load succeeds, Robot T1 (done(Load)), M1 T0 (done(Load))
    Machine(m1) starts
    Machine(m1) succeeds, M1 T1 (done(Machine(m1)))
  Robot waits in X2 (Wait M2) for M2:X2
  M1 waits in X2 (Finished) for done(Transfer)
  M2 waits in X0 (Empty) for done(Transfer)
  ...
check: the GRAFCET can block
```

The check explores every situation that the GRAFCET can reach. It gives the shortest way to the blocking and what each graph waits for. The exit code is 2, so a test pipeline (CI) stops before a run. Run the same command on `two_parts`: `check: no blocking`. In the simulator, the button **Check liveness** of the Flowshop panel does the same. [Check that the GRAFCET cannot block](../reference/04-scenario-file.md#-check-that-the-grafcet-cannot-block) gives what the check assumes.

## 🚧 Limits

- The chronometer needs a cell that repeats the same pattern. A run that does each thing once (`johnson`) has no cycle time: read its makespan.
- A skill that loads or unloads a machine must reserve the resource of the machine. If it does not, the chronometer does not see the part go from one to the other.
- `--flowshop` reads one cell. A factory gives `factory.cycle` from its file, not from a measure.
- The check assumes that every skill succeeds. A blocking after a failed skill is not found.

## 🔗 Next

The last tutorial, [A robot that talks](11-a-robot-that-talks.md), lets a person give orders to a robot with words. After the tutorials, you can:

- write a world, a scenario and its assertions ([world file](../reference/02-world-file.md), [scenario file](../reference/04-scenario-file.md));
- write a plugin with a scenario logic, skills and a behavior tree, or a GRAFCET;
- give a goal to the planner;
- test how much perception error the skills accept;
- measure the cycle time of a cell, find its bottleneck, and check that it cannot block.

The [guides](../guides/README.md) give the steps of other tasks. The [cells and factories](../concepts/11-cells-and-factories.md) concept explains how cells are joined by buffers and how the cycle time of a line is computed.
