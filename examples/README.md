# 🧪 RobotIK in small C++ programs

[⏫ RobotIK](../README.md)

Start with [MoveJoint.cpp](MoveJoint.cpp). Each file has its own `main`.
You can change a target, run one program and inspect its output without
opening a window or writing a plugin.

## ▶ Run the five lessons

From the repository root, after the [Linux build setup](../doc/tutorials/01-getting-started.md),
run the following command. Include HelloWorld if you set `PLUGINS` yourself.

```bash
make check-examples
```

This builds the five programs and the HelloWorld package. Make stops at
the first nonzero exit code. For a Linux GCC debug build you can also run
each program separately.

```bash
build=build/linux-gcc-debug
bin="$build/bin"
hello="$build/lib/robotik/plugins/HelloWorld/scenarios/hello.scenario.yaml"

"$bin/robotik-example-joint"
"$bin/robotik-example-cell"
"$bin/robotik-example-skill"
"$bin/robotik-example-scenario" "$hello"
"$bin/robotik-example-learn"
```

The first three programs use the six-axis arm in the standard asset packs.
The fourth opens a built plugin. The fifth reads the Sorter tutorial files
relative to the repository root. All times below are simulated.

## 🔎 Who controls the next step?

| Program | Your code supplies | What to check |
|---|---|---|
| 1. [MoveJoint](MoveJoint.cpp) | A target and 400 steps of 10 ms | The measured angle is within 0.02 rad of 0.3 rad. |
| 2. [DropCube](DropCube.cpp) | A free cube, a floor and one clock for both bodies | After 3 s the cube centre is below 0.1 m and the arm has moved. |
| 3. [RunSkill](RunSkill.cpp) | A named skill and a 10 s deadline | The skill succeeds and the joint reaches 0.5 rad. |
| 4. [RunScenario](RunScenario.cpp) | A path to a packaged scenario | HelloWorld prints `PASS` after about 2 s. The example stops any run at 60 s. |
| 5. [LearnFact](LearnFact.cpp) | A goal, a missing fact and the same goal again | The first attempt on the pear fails. After the retry the pear is inside the fruit box. |

Compare the first and third programs. In the first, your loop chooses how
long to drive the joint. In the third, `mission.run` steps the skill and
returns when it ends or the deadline expires. Both programs read the
measured angle separately.

## 🧠 Why does the first pear attempt fail?

The [world](../doc/tutorials/Sorter/worlds/table.world.yaml) gives the
positions of the fruit and boxes. The [domain](../doc/tutorials/Sorter/scenarios/sorter.domain.pddl)
defines `sorted` with two conditions. The object must be inside a box and
it must belong in that box. Seeing the pear only supplies its location.

1. The initial facts tell the arm where the apple belongs. It sorts the apple.
2. The planner lacks a destination for the pear. The program prints the error.
3. `mission.learn` adds the destination supplied by the operator. The arm
   retries the same goal. The program checks the simulated position independently.

Try adding `(belongs pear fruit_box)` to the initial facts alongside the
apple fact. Rebuild with `make robotik-example-learn`. The first attempt
should now succeed. The program returns 2 because that success contradicts
the experiment. Remove the extra fact and rebuild to restore the lesson.

This example supplies the fact in C++. [A robot that reasons](../doc/tutorials/13-a-robot-that-reasons.md)
extends the task with rules and dialogue.

## 🔧 Two other entry points

- [CompiledRobot.cpp](CompiledRobot.cpp) uses a generated robot description
  and a driver with no motors. Run `make robotik-example-compiled-robot`
  then `"$bin/robotik-example-compiled-robot"` to print four wheel speeds.
- [ViewScenario.cpp](ViewScenario.cpp) attaches a viewer to the same package
  used in lesson 4. Run `make robotik-example-view` then
  `"$bin/robotik-example-view" "$hello"` with a display.

See [Four small programs](../doc/tutorials/02-four-small-programs.md) for
the layer boundaries and [Your first plugin](../doc/tutorials/04-your-first-plugin.md)
to turn a program into a reusable scenario.
