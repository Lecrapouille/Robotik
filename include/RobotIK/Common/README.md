# 📁 Common

[⏫ RobotIK public headers](../README.md)

Every layer needs a few small types: a duration that cannot be added to a length, a value that may be an error, a notice sent when something happens. Common holds them. It depends on nothing else of RobotIK, and it is part of librobotik-runtime, so these types also run on the robot.

Most of these types are plain data or templates. They allocate nothing in the control cycle, except `Signal::connect` and the compilation of a condition, which happen at load time.

![UML class diagram of Common: Result, Signal with ScopedConnection, Condition compiled with a ConditionVocabulary and evaluated on Metrics, Random with Seed, and the stand-alone types Status, Version and Math.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [Math.hpp](Math.hpp) | unit types (`Seconds`, `Length`, `Radians`, `Vector3m`), `Pose`, `Quaternion` and the literals `0.01_m` |
| [Result.hpp](Result.hpp) | a value or an error message for the user; `ROBOTIK_TRY`, `robotik::require` |
| [Raise.hpp](Raise.hpp) | reports a mistake in the code: an exception, or a message and a stop without exceptions |
| [Signal.hpp](Signal.hpp) | events: a `Signal` calls the connected functions; `ScopedConnection` disconnects at its end |
| [Condition.hpp](Condition.hpp) | conditions in PDDL notation, such as `(< time 30)`, compiled at load and evaluated at each step |
| [Metrics.hpp](Metrics.hpp) | the named numbers that a run publishes and that conditions read |
| [Random.hpp](Random.hpp) | one repeatable stream of random numbers per part of a run, derived from one `Seed` |
| [Status.hpp](Status.hpp) | `IDLE`, `RUNNING`, `SUCCESS`, `FAILURE`: the answer of a skill, a tree, a GRAFCET or a plan |
| [TreeTypes.hpp](TreeTypes.hpp) | declares the behavior tree types without including BlackThorn |
| [Version.hpp](Version.hpp) | the version of a package and the test `satisfies(version, need)` |

## 🧭 Rules

An error that comes from a file or from the user is a `Result`, never an exception. A mistake in the code, such as a joint name written wrong in C++, throws through `robotik::raise`; in a build without exceptions, it prints and stops. A public API never takes a bare `double` for a physical quantity: it takes a type of `Math.hpp`.

A condition is text only at load time. `compileCondition` checks every name against the vocabulary (the metrics and the queries), so a typo is a load error and not a failed run.

## 🔗 See also

- [Time](../../../doc/architecture/04-time.md)
- [Fast data](../../../doc/architecture/13-fast-data.md)
- [Scenario file: assertions](../../../doc/reference/04-scenario-file.md)
