# 📘 Reference

[⏫ Documentation](../README.md)

A reference page is a list of facts: keys, values, classes. Open it when you need one fact; it does not explain the ideas (see the [concepts](../concepts/README.md)) and it does not teach the steps (see the [tutorials](../tutorials/README.md) and the [guides](../guides/README.md)). Each page ends with the tutorials and guides that use its keys.

## 📄 The files of a plugin

A plugin is a folder of files that name each other. `plugin.yaml` names the scenarios; an experiment and a factory run scenarios; a scenario names its world and its optional files; a world takes its robots and models from asset packs. The pages follow this diagram, from the top to the bottom, and each page shows it again with its own files framed.

![plugin.yaml, an experiment and a factory name scenarios. A scenario names its world and optional files: behavior tree, PDDL domain, story, dialog script, trajectories, GRAFCET. A world takes its robots from an asset pack: a robot file and a URDF.](../images/plugin-files.svg)

| Page | File | What you find there |
|------|------|---------------------|
| [1. Plugins](01-plugin.md) | `plugin.yaml`, `src/Plugin.cpp` | The plugin class, its lifecycle, every key of `plugin.yaml`, where the hosts look for plugins |
| [2. The world file](02-world-file.md) | `x.world.yaml` | Entities, models, tools, actors, several robots, the devices of the cell, sensors and actuators |
| [3. Asset packs and robot files](03-asset-packs.md) | `pack.yaml`, `x.robot.yaml` | The keys of a pack, where the resolver looks, ready robots and `use:`, the packs and tools of RobotIK |
| [4. The scenario file](04-scenario-file.md) | `x.scenario.yaml`, `x.grafcet.json`, `x.llm.yaml`, `x.dialog_script.yaml`, `x.trajectory.yaml` | Controller, perception, physics, inputs, dialog, the end of a run, assertions and conditions, trajectories, the same from C++ |
| [5. The behavior tree file](05-behavior-tree-file.md) | `x.bt.yaml` | The sections, the nodes, an `Action` as a skill, conditions on the beliefs |
| [6. The PDDL planner](06-pddl-planner.md) | `controller.planner`, `x.domain.pddl` | The keys of the planner, its metrics, the C++ calls, debugging |
| [7. The story of a scenario](07-story-file.md) | `story:`, `x.story.yaml` | What the actors (people, vehicles) do: events, actions, behaviors written once, the queries of the story |
| [8. The experiment file](08-experiment-file.md) | `x.experiment.yaml`, `x.regressions.yaml` | Cases, overrides, generated cases, seeds, the failures played again |
| [9. The factory file](09-factory-file.md) | `x.factory.yaml` | Cells joined by buffers, what a cell reads and publishes, the metrics of a factory |
| [10. Another simulator](10-external-simulator.md) | `physics.backend: external` | A scenario played by another simulator that owns the physics and the time, and its JSON messages |

The names of the files, their double extension (`.world.yaml`, `.bt.yaml`) and the id that comes from the name: [File names](../concepts/02-worlds-scenarios-experiments.md#-file-names-the-double-extension). How to put the keys of a scenario together to answer a question: [Design a scenario](../guides/design-a-scenario.md).

## 💻 Code and words

- [API reference](api/README.md): the classes a plugin uses, one page per group (robot, runtime, standalone robot, joints, teach pendant, cell, skills…), and what each library shows in its public headers.
- [Glossary](glossary.md): the words of RobotIK, each one defined once.
