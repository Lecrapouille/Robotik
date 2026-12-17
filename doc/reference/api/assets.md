# 📦 Assets

[⏫ API reference](README.md)

Header: `RobotIK/Simulation/Assets/AssetResolver.hpp`.

```cpp
robotik::AssetResolver const assets = robotik::AssetResolver::standard();
std::filesystem::path const urdf = robotik::require(assets.resolveModel("robotik.robots.generic.arm6.robot_6axis"));
```

| Method | Does |
|--------|------|
| `standard()` | Resolver with the standard search roots (`$ROBOTIK_DATA`, `data/packs`, install prefix) |
| `resolveModel(id)` | `Result` with the path of a model; an error when no pack provides it |
| `resolve(reference, folder)` | A path or a model id written in a world file |
| `find(pack id)`, `findCompatible(pack id, version, why)` | A pack |
| `addRoot(path)` | More places to search |
| `getPacks()`, `getErrors()` | What was found, and problems (conflicts) |
