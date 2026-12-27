# 📁 Simulation/Assets

[⏫ Simulation](../README.md)

A world names a robot as `robotik.robots.generic.arm6`, not as a path on a disk. An asset pack is a folder of robot models, tools and objects, with a `pack.yaml` that gives their names, version and license. The `AssetResolver` finds the packs under its search roots and gives the file of a name, whatever the current folder. `ConfigNode` is an editable copy of a YAML file, so an experiment can change a value before the file is read.

![UML class diagram of Simulation/Assets: AssetResolver owns AssetPack descriptions read from pack.yaml files; ConfigNode reads world and scenario YAML files.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [AssetPack.hpp](AssetPack.hpp) | one pack: id, version, license, models, robot files; `loadAssetPack` |
| [AssetResolver.hpp](AssetResolver.hpp) | search roots (`ROBOTIK_DATA`, build, install) and resolution of model names |
| [Config.hpp](Config.hpp) | `ConfigNode`: a YAML tree that a program edits, then reads with typed checks |

## 🧭 Rules

A reader names each key once, with the variable that gets it: `ConfigNode::read(where, { { "duration", spec.duration }, { "seed", spec.seed } })`. A key that is not in the file leaves the variable as it is, so the default values are those of the struct. An unknown key is refused, with the closest known one ("did you mean"), so a typo in a file is a load error with its file and key. Reads return a `Result`.

## 🔗 See also

- [Asset packs](../../../../doc/reference/03-asset-packs.md)
- [Experiment file: overrides](../../../../doc/reference/08-experiment-file.md)
