# 🏗 Architecture

[⏫ Documentation](../README.md)

These pages explain how RobotIK is built inside, and why it is built this way. You do not need them to write a plugin or a scenario: the [tutorials](../tutorials/README.md) and the [concepts](../concepts/README.md) are enough for that. Read them when you want to change RobotIK itself, to run it on a real robot, or to know what happens behind a call.

The pages go from the general to the specific. The first three need no knowledge of C++ or of robotics, and follow one example: an arm whose camera fails twice. The last pages name classes and files. Each page answers one question. To choose the pieces of your own project, read [Which piece for which job](../concepts/14-which-piece-for-which-job.md) instead.

## 🗺 The layers at a glance

RobotIK is cut in layers, and each layer uses only the layers below it. Read the first diagram downwards: a line from an upper box to a lower box means that the upper layer may use the lower one. Green layers run on the robot; blue layers exist only in a simulation. Cell and Autonomy are on the same floor and do not see each other, so a skill cannot read the truth of the simulation ([The layers](02-the-layers.md)).

![The layers from the top: Viewer on Package. Package combines Cell and Mission. Cell uses Sim, Sim uses Backends and Robot. Mission uses Autonomy, Autonomy uses Robot. Backends and Robot use Hal, and Hal uses Common.](images/layers.svg)

The layers are built into three shared libraries, and a fourth one on top, `librobotik-viewer`, draws the 3D view. A program links one of them, and the libraries on its left come with it. The second diagram shows, for each library, what a program includes (the public headers of `include/RobotIK/`) and what stays inside (`src/`, one folder per library: the private headers, the code and most third-party libraries). A third party that stays inside can change without a change in your code: Kairos, MuJoCo or Pinocchio are never named in a public header. Four of them are visible: Compages Core (units and poses), BlackThorn in one header (`SkillNodes.hpp`, to write your own tree nodes), the Compages World and the Compages renderer.

![Four libraries, from the robot to the 3D view: librobotik-runtime (Common, Hal, Robot), librobotik-autonomy (Autonomy, Mission), librobotik-simulation (Sim, Cell, Package, Backends) and librobotik-viewer. For each one: its public headers, the third parties seen in them, and the third parties hidden in src: Pinocchio and Ruckig in runtime, Kairos in autonomy, MuJoCo and rapidyaml in simulation, OpenGL, EGL and GLFW in the viewer.](images/public-and-private.svg)

The build checks both diagrams: `make check-layers` refuses an include upwards, the libraries are linked with `--no-undefined`, and `make rt-witness` refuses OpenGL below the viewer ([The build checks the floors](02-the-layers.md#-the-build-checks-the-floors)). The folders of each layer: [Source layout](15-source-layout.md).

## 📚 Reading order

| Page | Question |
|------|----------|
| [1. The big picture](01-the-big-picture.md) | What is RobotIK made of, which libraries does it use, and why is it cut in three libraries? |
| [2. The layers](02-the-layers.md) | Which part of the code may use which other part, and how does the build check it? |
| [3. One step of a run](03-one-step.md) | What happens, in which order, between one decision and the next? |
| [4. Time](04-time.md) | Where does the clock come from, in a simulation and on a real robot? |
| [5. The robot](05-the-robot.md) | How do the model, joint measurements and motor commands fit together? |
| [6. What a skill sees](06-what-a-skill-sees.md) | Why can a skill not read the truth of the simulator? |
| [7. Backends](07-backends.md) | How does the same robot run in MuJoCo, in another simulator or on hardware? |
| [8. Resources](08-resources.md) | How do two skills never drive the same arm at once? |
| [9. The life of a skill run](09-skill-runs.md) | What happens to a request: queue, preemption, stop, fault? |
| [10. Truth and belief](10-truth-and-belief.md) | What does the robot know, and how is it different from what is true? |
| [11. Who owns which state](11-who-owns-state.md) | Which part of the code writes each piece of data? |
| [12. Hosts and plugins](12-hosts-and-plugins.md) | How do the simulator and command line load plugins and language models? |
| [13. Fast data](13-fast-data.md) | How is the data stored so that a step stays fast? |
| [14. The real-time core](14-the-real-time-core.md) | What must the code do to drive motors on time, and what is checked today? |
| [15. Source layout](15-source-layout.md) | In which folder is each class? |
| [16. How a mission decides](16-how-a-mission-decides.md) | Which class turns a sentence into a goal, a goal into a plan, and a plan into motions? |

## 🔗 See also

- [Glossary](../reference/glossary.md), for every word you do not know.
- [API reference](../reference/api/README.md), for the methods.
- [AGENTS.md](../../AGENTS.md), for the rules of the code.
