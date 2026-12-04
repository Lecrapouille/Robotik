# 📘 Reference

[⏫ Documentation](../README.md)

A reference page is a list of facts: keys, values, classes. Open it when you need one fact; it does not explain the ideas (see the [concepts](../concepts/README.md)).

Files:

- [The world file](world-file.md): entities, models, tools, several robots, the devices of the cell, sensors and actuators.
- [The scenario file](scenario-file.md): controller, perception, physics, the end of a run, assertions and conditions, trajectories, the same from C++.
- [The experiment file](experiment-file.md): cases, overrides, seeds.
- [The factory file](factory-file.md): cells joined by buffers, what a cell reads and publishes, the metrics of a factory.
- [The story of a scenario](story-file.md): what the actors (people, vehicles) do: events, actions, the queries of the story.
- [The story player](story-player.md): `robotik-story`, which plays a story for another simulator, and its JSON messages.
- [Another simulator](external-simulator.md): a scenario played with another simulator that owns the physics and the time, and its JSON messages.
- [Plugins](plugin.md): the plugin class, its lifecycle, `plugin.yaml`, where the hosts look for plugins, the rules of a good plugin.
- [The PDDL planner: reference](pddl-planner.md): the `controller.planner` keys, the planner metrics, the C++ calls, debugging.

Code and words:

- [API reference](api/README.md): the classes a plugin uses, one page per group (robot, runtime, standalone robot, joints, teach pendant, cell, skills…).
- [Glossary](glossary.md): the words of RobotIK, each one defined once.
