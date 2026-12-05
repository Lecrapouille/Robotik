# 🏗 Architecture

[⏫ Documentation](../README.md)

These pages explain how RobotIK is built inside, and why. You do not need them to write a plugin or a scenario: the [tutorials](../tutorials/README.md) and the [concepts](../concepts/README.md) are enough for that. Read them when you want to change RobotIK itself, or when you want to know what happens behind a call.

The pages go from the general to the specific. The first ones need no knowledge of C++ or of robotics. The last ones name classes and files. Each page answers one question and stays short.

## 📚 Reading order

| Page | Question |
|------|----------|
| [1. The big picture](01-the-big-picture.md) | What does RobotIK do, and what does it leave to other libraries? |
| [2. The layers](02-the-layers.md) | How is the code cut in parts, and why can a part not see the parts above it? |
| [3. One step of a run](03-one-step.md) | What happens between a decision and the next one? |
| [4. Time](04-time.md) | Where does the clock come from, in a simulation and on a real robot? |
| [5. The robot](05-the-robot.md) | How is a robot stored: its shape, its state, the thing that moves it? |
| [6. What a skill sees](06-what-a-skill-sees.md) | Why can a skill not read the truth of the simulator? |
| [7. Backends](07-backends.md) | How does the same robot run in MuJoCo, in another simulator or on hardware? |
| [8. Resources](08-resources.md) | How do two skills never drive the same arm at once? |
| [9. The life of a skill run](09-skill-runs.md) | What happens to a request: queue, preemption, stop, fault? |
| [10. Truth and belief](10-truth-and-belief.md) | What does the robot know, and how is it different from what is true? |
| [11. Who owns which state](11-who-owns-state.md) | Which part of the code writes each piece of data? |
| [12. Hosts and plugins](12-hosts-and-plugins.md) | Where are the window, the command line and the plugins? |
| [13. Fast data](13-fast-data.md) | How is the data stored so that a step stays fast? |
| [14. Source layout](14-source-layout.md) | In which folder is each class? |

## 🔗 See also

- [Glossary](../reference/glossary.md), for every word you do not know.
- [API reference](../reference/api/README.md), for the methods.
- [AGENTS.md](../../AGENTS.md), for the rules of the code.
