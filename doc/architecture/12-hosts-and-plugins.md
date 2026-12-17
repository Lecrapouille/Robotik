# 🖥 Hosts and plugins

[⏫ Architecture](README.md)

A games console runs many games, and a game does not know the television it is shown on. RobotIK works in the same way. A host is the program you start: the simulator window `robotik-sim` or the command line `robotik-run`. A plugin is the robot project: its worlds, scenarios and C++ code. The same plugin runs in both hosts.

## 🖼 The window is a client

RobotIK does not draw anything itself. Compages draws the 3D world, through a `SceneView`:

![RobotIK draws through a SceneView, implemented by Compages.](images/rendering.svg)

The core runs without a window. This is required for CI, the tests, reinforcement learning, benchmarks, servers and thousands of episodes. The simulator window is a client of RobotIK, not its centre. So every piece of code must work when the `SceneView` is null and no camera has an image.

## 🔌 How a host loads a plugin

![The two hosts load a plugin through a PluginSession; the plugin binds its scenario logic to the Simulation.](images/hosts-and-plugins.svg)

The host reads the manifest `plugin.yaml` without loading the library of the plugin. It loads the library only for the chosen scenario.

The border between the host and the plugin is a C interface (a C ABI, in `include/RobotIK/Simulation/Package/Plugin/PluginABI.h`). No C++ class, container or exception crosses it. `PluginAPI.hpp` wraps it in C++ for the authors of plugins. Because the table of the border carries the `Simulation` as an opaque pointer, a plugin loads only in the RobotIK build that made it: the build id is checked. Details in [Your first plugin](../tutorials/04-your-first-plugin.md).

## 💬 Language models: an option of the program

A dialog talks to a language model. The core knows only the interface (`LanguageModel`) and the scripted model. The program says which providers it offers with `addLanguageModelProvider`. The two hosts link the library `robotik-llm-http` (`src/llm/`) and call `addHttpLanguageModels()` in their `main`: the providers `openai` and `anthropic`. cpp-httplib, OpenSSL and the threads stay in this library. A plugin does not choose the transport. The same plugin thus runs with the script, with Ollama or with Claude, as the `x.llm.yaml` and the host choose. A plugin must not add a provider: when the host unloads the library of the plugin, the provider would point into freed code.

## 🌐 A third way in: another simulator

The hosts can also let another simulator play a scenario, through a TCP socket (`--external`). The code is shared by the two hosts in `src/host/`. See [Another simulator](../reference/external-simulator.md) and [Backends](07-backends.md).
