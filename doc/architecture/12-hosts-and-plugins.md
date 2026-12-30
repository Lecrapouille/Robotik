# 🖥 Hosts and plugins

[⏫ Architecture](README.md)

A games console runs many games, and a game does not know the television it is shown on. RobotIK works in the same way. A **host** is the program you start: the simulator window `robotik-sim` or the command line `robotik-run`. A **plugin** is the robot project: its worlds, scenarios and C++ code, in one folder. The same plugin runs in both hosts, and the hosts know nothing about cubes, brushes or ducks.

This page explains why RobotIK is split this way, how a host finds and loads a plugin, what crosses the border between them, and where the optional parts (the window, the language models, another simulator) fit.

## 🧭 Why hosts and plugins

Without this split, each demo would be its own program with its own window code, and a fix in the window would have to be copied into every demo. With it, the window and the command line are written once, and a robot project is only what is specific to it. It also keeps the core honest: the [rule that the core knows no demo](../../AGENTS.md) can be checked, because the demos are in separate libraries.

| Program | What it does | Source |
|---------|--------------|--------|
| `robotik-sim` | the window: 3D scene, panels, run bar; `--headless` runs as `robotik-run` | `apps/sim/` |
| `robotik-run` | the command line: a run, an experiment or a factory; prints the verdicts; exit code 0, 1 or 2 | `apps/run/` (one line) and `apps/host/` |
| `robotik-host` (library) | what both hosts share: the command line of the headless run and what it prints, the socket for another simulator | `apps/host/` |
| `robotik-llm-http` (library) | the language models over HTTP | `extensions/llm-http/` |
| `robotik-prolog` (library) | the rules in Prolog (`rules: x.pl`); only when SWI-Prolog is installed | `extensions/prolog/` |

The loops of a run are not in a host. `playRun`, `playExperiment` and `playFactory` ([Play.hpp](../../include/RobotIK/Simulation/Package/Play.hpp)) are in `librobotik-simulation`: the step, the timeout, the safety net of 600 s and the wait for a language model. robotik-run calls them, and so does `rk_run` of the C interface, which PyRobotIK calls for `rk.run()`. A run gives the same record in the three programs.

## 🖼 The window is a client

RobotIK does not draw anything itself. The simulation publishes a feed (`SceneFeed`), and a view of `librobotik-viewer` that Compages draws can attach to it:

![The simulation publishes a SceneFeed; a RenderedScene drawn by Compages attaches to it.](images/rendering.svg)

The core runs without a window. This is required for CI, the tests, reinforcement learning, benchmarks, servers and thousands of episodes. The simulator window is a client of RobotIK, not its centre. So the simulation never knows if a view watches it. It puts each object in the world with what it looks like as data: the visuals of the links, the shape of a box, the model and the clip of a person, the picture of the ground, the ink of a sheet. The feed gives a view the world, the time of each step and the robot cameras that wait for pictures. A view attaches to the feed before the first step or while the simulation runs, and detaches at any time. The view never changes a run: the perception level of the scenario decides whether the cameras are drawn, and a scenario that needs pictures does not start without a view that draws them ([Simulated and real sensors](../concepts/12-simulated-and-real-sensors.md)).

## 🔌 How a host loads a plugin

![The two hosts load a plugin through a PluginSession; the plugin binds its scenario logic to the Simulation.](images/hosts-and-plugins.svg)

A plugin is loaded in four steps. Each step can fail with a clear message, and nothing of the plugin runs before step 3.

1. Find: `PluginCatalog` looks for folders that contain a `plugin.yaml`: first in the folders of the variable `ROBOTIK_PLUGINS` (separated by `:`), then next to the program (`plugins/`, `../lib/robotik/plugins/`). It reads only the manifest: the id, the name, the version, the library and the list of scenarios.
2. Choose: the user picks a scenario (a menu of the window, a file on the command line). A scenario file that is not listed in a `plugin.yaml` is refused: "scenario is not in a plugin package".
3. Load: `PluginManager` opens the library of this plugin (`dlopen`). It checks two numbers before it calls anything else: the version of the C border (`robotik_plugin_abi_version`) and the build id (`robotik_plugin_build_id`). A plugin built by another RobotIK build is refused: "build it again".
4. Run: `PluginSession` creates the plugin, calls its `setup` with the id of the scenario, and keeps the plugin and its `ScenarioLogic` alive while the `Simulation` runs. `Simulation::plug` then runs it: the simulation calls `start`, one `update(dt)` per step, sends the events of the run (assertions, skills) after each step, and calls `stop` at the end. No host writes this loop. An error of the plugin comes back as a `Result`; a plugin that fails in `update` ends the run (`Outcome::PluginFailed`), and the report keeps its words.

The order of the end matters, because the simulation still uses the scenario logic: destroy the `Simulation` (it stops the plugin first), release the session (which deletes the scenario logic), then close the library. `PluginSession.hpp` writes this order in its contract.

## 🚪 The border: a C interface

The border between the host and the plugin is a C interface (a C ABI, in [PluginABI.h](../../include/RobotIK/Simulation/Package/Plugin/PluginABI.h)). A plugin library exports five C functions: `robotik_plugin_abi_version`, `robotik_plugin_build_id`, `robotik_plugin_query` (its description), `robotik_plugin_create` and `robotik_plugin_destroy`. The plugin gives a table of function pointers (`setup`, `start`, `update`, `on_event`, `pause`, `stop`); the host gives a table of services (messages, menus, panels, a canvas to draw a panel).

Why C? C++ classes, containers and exceptions do not have a stable binary shape between two compilers, or two versions of the standard library. C structures and function pointers do. Each structure starts with its `size`, so a newer host can add fields at the end and still read an older plugin. No C++ container or exception crosses the border, and no C++ object is copied across it. [PluginAPI.hpp](../../include/RobotIK/Simulation/Package/Plugin/PluginAPI.hpp) wraps the C table in C++ for the authors of plugins (`ROBOTIK_EXPORT_PLUGIN`), so a plugin author writes ordinary C++.

The cost: the table carries the `Simulation` and the `ScenarioLogic` as opaque pointers (`void*`), and a plugin uses them as C++ objects. This is safe only when the plugin and the host were built by the same RobotIK build. The build id checks exactly this. Details for authors are in [Your first plugin](../tutorials/04-your-first-plugin.md).

## 🌐 The web page: no library to load

A web browser cannot open a library at run time. For the [web version](../tutorials/01-getting-started.md#-the-browser-version), each plugin is compiled into the page. `ROBOTIK_EXPORT_PLUGIN` then registers the five functions in a table of built-in plugins at start-up (`BuiltinPlugins.hpp`), under the name of its library. `PluginManager` looks in this table before it tries `dlopen`, so the rest of the loading is the same. The page has no threads; a plugin that needs them, or a library that the browser cannot run, writes `EXCLUDE_OS := Emscripten` in its `.mk` file.

## 💬 Language models: an option of the program

A dialog talks to a language model. The core knows only the interface (`LanguageModel`) and the scripted model. The program says which providers it has with `addLanguageModelProvider`. The two hosts link the library `robotik-llm-http` (`extensions/llm-http/`) and call `addHttpLanguageModels()` in their `main`: the providers `openai` and `anthropic`. cpp-httplib, OpenSSL and the threads stay in this library.

A plugin does not choose the transport. The same plugin thus runs with the script, with Ollama or with Claude, as the `x.llm.yaml` and the host choose. A plugin must not add a provider: when the host unloads the library of the plugin, the provider would point into freed code.

## 🌐 A third way in: another simulator

The hosts can also let another simulator play a scenario, through a TCP socket (`--external`). The other simulator sends what it measures; RobotIK answers what the actors do and how the assertions stand (`ExternalSession`, `ExternalRuns`). The code is shared by the two hosts in `apps/host/`. See [Another simulator](../reference/10-external-simulator.md) and [Backends](07-backends.md).

## 🚧 Limits

- A factory file (several cells) runs only in `robotik-run`, not in the window.
- A plugin loads only in the RobotIK build that made it; there is no binary plugin to download.
- A real robot program does not use the hosts: it links `librobotik-autonomy` and builds its mission itself ([Run a mission without the simulator](../guides/run-a-mission-without-the-simulator.md)).

## 🔗 Next

[Fast data](13-fast-data.md): how the data read at every step is stored.
