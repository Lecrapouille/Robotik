# 🏭 The factory file

[⏫ Reference](README.md)

![The files of a plugin: the factory is framed, at the top; it names the scenarios of its cells.](images/files-factory.svg)

A factory file (`x.factory.yaml`) runs several cells, each a scenario of its own, joined by buffers. Why and how: [Cells and factories](../concepts/11-cells-and-factories.md). FactoryLine ships `factories/line.factory.yaml`:

```yaml
factory:
  id: line
  description: Loading and welding cells joined by a belt.
  parts: 5
  timeout: 40
  cells:
    - { id: load, scenario: scenarios/load.scenario.yaml, cycle: 2 }
    - { id: weld, scenario: scenarios/weld.scenario.yaml, cycle: 3 }
  buffers:
    - { id: belt, from: load, to: weld, capacity: 2, transit: 1.5 }
  assertions:
    - (== factory.produced 5)
    - (== factory.errors 0)
    - { condition: (<= belt.level 2), phase: always }
    - (< time 22)
```

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/FactoryLine/factories/line.factory.yaml
```

The exit code is the one of a scenario: 0 when every assertion passed, 2 when one failed, 1 when a file, a plugin or a cell could not be loaded. A factory takes neither `--seed` nor `--report`: each cell runs with the seed of its scenario. The simulator does not open a factory; it opens one of its scenarios.

## 🔑 Keys

| Key | Meaning |
|-----|---------|
| `id` | Factory id (required) |
| `description` | Free text |
| `parts` | The job: how many parts the source cells may start. The run ends when the sinks put out as many. `0` (default): no limit |
| `pallets` | Parts in the line at once, for the cycle time. Default: one per cell plus the capacity of every buffer |
| `timeout` | Simulated seconds after which the run ends. `0` (default): `robotik-run` stops after 600 s |
| `cells` | The cells, in any order (required, one or more) |
| `buffers` | The buffers between the cells |
| `assertions` | Assertions on the metrics of the factory, written as in a [scenario](04-scenario-file.md#-assertions) |

A cell:

| Key | Meaning |
|-----|---------|
| `id` | Cell id, unique among the cells and the buffers, without `.`: the prefix of its metrics |
| `scenario` | A scenario of a plugin package, from the root of the package of the factory file |
| `cycle` | Nominal seconds on one part. Only the cycle time and the flowshop table read it |

A buffer:

| Key | Meaning |
|-----|---------|
| `id` | Buffer id, unique, without `.` |
| `from`, `to` | The cell that puts the parts in, the cell that takes them out |
| `capacity` | Parts it holds at most, moving or waiting (default 1) |
| `transit` | Seconds from one end to the other (default 0: a shelf) |

A cell has one input buffer and one output buffer at most. A cell without an input buffer is a **source**: it takes the parts of the job. A cell without an output buffer is a **sink**: what it puts out leaves the factory. The parts cannot come back to a cell they left: a loop is a load error.

## 🤝 What a cell does

The scenario logic of a cell reads two facts of its beliefs and publishes two counters:

| Name | Kind | Meaning |
|------|------|---------|
| `parts_waiting` | fact, `(memory parts_waiting)` | Parts at the end of its input buffer now; for a source, the parts left in the job |
| `output_room` | fact, `(memory output_room)` | Free places in its output buffer now |
| `factory.parts_in` | metric | Parts the cell took since the reset |
| `factory.parts_out` | metric | Parts the cell put out since the reset. A cell that does not publish the two metrics is refused when the factory opens |

A side without a buffer reads `1e6` (`Factory::UNLIMITED`). The names are constants of `Factory.hpp` (`Factory::WAITING`, `ROOM`, `PARTS_IN`, `PARTS_OUT`). In a standalone station the facts can be absent. `Factory::hasPart` and
`Factory::hasRoom` treat a missing fact as unlimited and an explicit zero as
a reason to wait. See the [station walkthrough](../../demos/FactoryLine/README.md)
and [its implementation](../../demos/FactoryLine/src/StationScenario.cpp).

```cpp
if (robotik::Factory::hasPart(beliefs))
{
    m_phase = Phase::Working;
    m_since = p_context.time;
    m_parts_in += 1.0;
}
```

## 📏 Metrics of the factory

| Metric | Meaning |
|--------|---------|
| `time` | Simulated seconds since the start, the same in every cell |
| `factory.started`, `factory.produced` | Parts the sources took, the sinks put out |
| `factory.wip` | Parts between the sources and the sinks |
| `factory.throughput` | Parts put out per second since the start |
| `factory.cycle` | Nominal cycle time of the line ([Cells and factories](../concepts/11-cells-and-factories.md#-the-cycle-time-a-flowshop-in-max-plus-algebra)); missing when the factory is not one line or a cell has no `cycle` |
| `factory.errors` | Parts taken when none waited, or put out with no room |
| `<cell>.parts_in`, `<cell>.parts_out` | The counters of a cell |
| `<buffer>.level`, `<buffer>.ready` | Parts in a buffer, the parts at its end |

## 🔧 From C++

`Factory::open(file)` opens the cells with their plugins, as `robotik-run` does. A test builds the cells itself and gives them with their description (`tests/Scenario/TestFactory.cpp`):

```cpp
robotik::Factory factory =
    robotik::require(robotik::Factory::open(std::move(desc), std::move(cells)));
while (!factory.isFinished())
{
    factory.step(0.01_s);
}
EXPECT_TRUE(factory.isPassed());
```

`cycleTime(desc)` gives the cycle time and `writeFlowshop(desc, stream)` the table that TimedPetriNetEditor opens (`FactoryFile.hpp`).

## 🔗 See also

- [Cells and factories](../concepts/11-cells-and-factories.md): why a factory, and how its cells wait for each other.
- [Find the bottleneck of a cell](../tutorials/10-find-the-bottleneck.md): the cycle time of one cell.
