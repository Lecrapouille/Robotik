# 🏭 Follow one part through a factory

[⏫ Demos](../README.md)

Can the loading arm start on another part while it still holds the previous
one? Follow a single part from a YAML parameter to a joint command and then
to a counter. The part is represented by a count. The arm moves, but the
demo does not simulate a grasp or a weld.

## ▶ Run the same station twice

From the repository root after the [Linux debug build](../../doc/tutorials/01-getting-started.md),
run the loader by itself, then connect it to the welder.

```bash
build=build/linux-gcc-debug
demo="$build/lib/robotik/plugins/FactoryLine"
"$build/bin/robotik-run" "$demo/scenarios/load.scenario.yaml"
"$build/bin/robotik-run" "$demo/factories/line.factory.yaml"
```

The [loader](scenarios/load.scenario.yaml) must release at least four parts
in 12 seconds without an arm collision. The [line](factories/line.factory.yaml)
must deliver five parts in under 22 seconds with no transfer errors.
The belt can hold two parts. Each takes 1.5 seconds to cross it.

## 🔎 Read the station in three passes

[Plugin.cpp](src/Plugin.cpp) registers one class for both stations.
Open [StationScenario.cpp](src/StationScenario.cpp) beside the
[loader](scenarios/load.scenario.yaml) and the [welder](scenarios/weld.scenario.yaml).

| Method | Question | Example |
|---|---|---|
| `reset` | Which device and settings will this run use? | Resolve `joint1` once. Read `work` in seconds and `swing` in radians. |
| `act` | What may the arm do on this tick? | Read the station's beliefs. Take one part, move it, or wait for room. |
| `measure` | What changed for the rest of the line? | Publish the total numbers taken and released since reset. |

The loader takes two seconds per part. Halfway through the move, the
joint target is home. At the end, the target is 0.8 radians below home.
The welder runs the same code with three seconds and 0.6 radians.

## 🔄 Trace a full belt

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Working: Part available / count one input
    Working --> Blocked: Move complete
    Blocked --> Idle: Room available / count one output
```

Suppose the arm takes its first part when the output belt is full.
Read each row as a separate call to `act`.

| Event | Phase after the call | Parts in | Parts out |
|---|---|---:|---:|
| A part is waiting | Working | 1 | 0 |
| The move reaches its end | Blocked | 1 | 0 |
| The belt still has no room | Blocked | 1 | 0 |
| One space becomes free | Idle | 1 | 1 |

The arm cannot take the next part until the next call in `Idle`.
Even with an empty belt, the release check runs on the tick after the move
finishes. [Factory::step](../../src/simulation/Package/Factory.cpp) publishes
availability before stepping the cells, then reads the increments of their
counters. This is why a station reports totals instead of resetting them
after each tick.

When run alone, neither availability fact exists. `Factory::hasPart` and
`Factory::hasRoom` allow the station to run. A recorded zero means wait.
[The factory tests](../../tests/Scenario/TestFactory.cpp) cover this difference.

## 🧪 Make an assertion fail

In [load.scenario.yaml](scenarios/load.scenario.yaml), temporarily change
`work: 2.0` to `work: 4.0`. Run `make robotik_factory_line` to update the
built package and repeat the **first** command that runs a scenario.

Four transfers now need at least 16 seconds. The 12-second run must fail
the assertion on `factory.parts_out`. Changing `swing` alone cannot fix it.
Restore `work: 2.0`, rebuild the plugin and repeat the run.

The factory file's `cycle` describes nominal throughput. The station reads
`work` to time the actual movement. See [the factory file](../../doc/reference/09-factory-file.md)
for the difference.
