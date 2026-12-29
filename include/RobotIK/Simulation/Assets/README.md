# 📁 Simulation/Assets

[⏫ Simulation](../README.md)

A world names a robot as `robotik.robots.generic.arm6`, not as a path on a disk. An asset pack is a folder of robot models, tools and objects, with a `pack.yaml` that gives their names, version and license. The `AssetResolver` finds the packs under its search roots and gives the file of a name, whatever the current folder.

![UML class diagram of Simulation/Assets: AssetResolver owns AssetPack descriptions read from pack.yaml files.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [AssetPack.hpp](AssetPack.hpp) | one pack: id, version, license, models, robot files; `loadAssetPack` |
| [AssetResolver.hpp](AssetResolver.hpp) | search roots (`ROBOTIK_DATA`, build, install) and resolution of model names |

## 🔗 See also

- [Asset packs](../../../../doc/reference/03-asset-packs.md)
- [Simulation/Config](../Config/README.md): the YAML reader of `pack.yaml`
