# 📁 Simulation/Config

[⏫ Simulation](../README.md)

Worlds, scenarios, experiments, asset packs, stories: every YAML file of RobotIK is read with the same class. `ConfigNode` is an editable copy of a file, so an experiment can change a value before the file is read.

![UML class diagram of Simulation/Config: ConfigNode reads world, scenario and pack YAML files and returns a Result.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [ConfigNode.hpp](ConfigNode.hpp) | `ConfigNode`: a YAML tree that a program edits, then reads with typed checks |

## 🧭 Rules

A reader names each key once, with the variable that gets it: `ConfigNode::read(where, { { "duration", spec.duration }, { "seed", spec.seed } })`. A key that is not in the file leaves the variable as it is, so the default values are those of the struct. An unknown key is refused, with the closest known one ("did you mean"), so a typo in a file is a load error with its file and key. Reads return a `Result`.

## 🔗 See also

- [Experiment file: overrides](../../../../doc/reference/08-experiment-file.md)
- [Compile a robot into its program](../../../../doc/guides/compile-a-robot.md): a robot in service reads no YAML
