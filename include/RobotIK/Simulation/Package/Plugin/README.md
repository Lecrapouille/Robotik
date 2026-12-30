# 📁 Simulation/Package/Plugin

[⏫ Simulation/Package](../README.md)

A plugin is a shared library with its scenarios, built apart from RobotIK. Nothing C++ crosses the border except through `PluginAPI.hpp`: the table of `PluginABI.h` holds C functions, and the simulation and the scenario logic pass as `void*`. Both sides read those objects as C++ classes, so a plugin loads only in the RobotIK build that made it; the build id checks it. The catalog reads `plugin.yaml` without loading code; the session loads the library when a scenario is chosen.

![UML class diagram of Simulation/Package/Plugin: PluginCatalog owns PluginPackage items read from plugin.yaml; PluginSession uses a package, owns a PluginHost and loads the C table of PluginABI.h, which uses PluginBuildId; ScenarioPlugin derives from Plugin and implements the C table; your plugin derives from ScenarioPlugin.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [PluginABI.h](PluginABI.h) | the C table between a plugin and its host; no exception crosses it |
| [PluginAPI.hpp](PluginAPI.hpp) | `Plugin`, `ScenarioPlugin`, `Host`: what the author of a plugin writes and calls. It gives the two files below |
| [PluginCanvas.hpp](PluginCanvas.hpp) | `Canvas`: what a plugin draws in its panel |
| [PluginExport.hpp](PluginExport.hpp) | `ROBOTIK_EXPORT_PLUGIN`: C calls to virtual calls, exceptions to errors |
| [PluginBuildId.hpp](PluginBuildId.hpp) | the id of the RobotIK build, compiler and standard library |
| [PluginCatalog.hpp](PluginCatalog.hpp) | finds plugin folders and reads their `plugin.yaml` |
| [PluginSession.hpp](PluginSession.hpp) | loads a plugin, prepares its scenario, unloads in the safe order |
| [PluginHost.hpp](PluginHost.hpp) | what a plugin may use: messages, menus, panels, its scenario |
| [BuiltinPlugins.hpp](BuiltinPlugins.hpp) | plugins linked into the web page, where `dlopen` does not exist |

## 🧭 Rules

Names must match: the target `robotik_x` gives `librobotik_x.so`, which is `library.entrypoint`; `plugin.id` is `describe().id`; a scenario id of `plugin.yaml` is the string tested in `setup`. A scenario not listed in `plugin.yaml` is refused.

## 🔗 See also

- [Plugin file](../../../../../doc/reference/01-plugin.md)
- [Hosts and plugins](../../../../../doc/architecture/12-hosts-and-plugins.md)
- [Your first plugin](../../../../../doc/tutorials/04-your-first-plugin.md)
