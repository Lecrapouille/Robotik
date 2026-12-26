# 🛠 Documentation tools and check scripts

[⏫ Documentation](../README.md)

RobotIK keeps some of its rules in small Python programs. A rule that only lives in a page is soon broken: a contributor does not read every page before a change. A script that fails the build is read every time. This page explains each script: which problem it solves, how it works, how to run it and what its errors mean. All of them need Python 3 and its standard library only, unless a section says otherwise. Run them from the repository root.

| Script | Make target | It answers |
|--------|-------------|------------|
| [doc/tools/diagrams.py](diagrams.py) | none | draws the SVG diagrams of the documentation, in one style |
| [tests/scripts/check_layers.py](../../tests/scripts/check_layers.py) | `make check-layers` | does a file include a layer that it must not see? |
| [tests/scripts/check_no_exceptions.py](../../tests/scripts/check_no_exceptions.py) | `make check-no-exceptions` | does the robot library compile without exceptions? |
| [tests/scripts/check_rt_witness.py](../../tests/scripts/check_rt_witness.py) | `make rt-witness` | does a motor program build, link and run with `librobotik-rt` alone, without allocating in its loop? |
| [tests/scripts/check_links.py](../../tests/scripts/check_links.py) | `make check-links` | does every relative link of the Markdown files lead to a file and a heading that exist? |
| [tests/scripts/check_demos.py](../../tests/scripts/check_demos.py) | `make check-demos` | does every scenario of the built plugins still end as its file says? |
| [tests/scripts/check_web_page.py](../../tests/scripts/check_web_page.py) | CI, job `build-web` | does the web page start, and play scenarios to their end? |
| [tests/scripts/check_external.py](../../tests/scripts/check_external.py) | `make check-external` | does the protocol for another simulator still work, request by request? |
| [tests/scripts/check_pollen.py](../../tests/scripts/check_pollen.py) | none | does the MicroDuck plugin handle the failures of the Pollen services? |
| [scripts/add_cpp_separators.py](../../scripts/add_cpp_separators.py) | none | does every function of a `.cpp` file have its separator line? |
| [tests/scripts/robot_kinematics.py](../../tests/scripts/robot_kinematics.py) | none | which pose and Jacobian does Pinocchio give for a URDF, to compare with RobotIK? |

## 🎨 Draw a diagram

The diagrams of the documentation are SVG files, next to the pages that show them (`doc/<folder>/images/`). An SVG file is text: it can be reviewed in a diff and drawn sharp at any size. Most of them are written by [diagrams.py](diagrams.py), so that all diagrams share the same fonts, colours and arrows. Changing a colour once changes it everywhere.

[svgkit.py](svgkit.py) is a small drawing library. Its class `Svg` holds a canvas of a given width and height, a title and a description (read by screen readers). Its methods add the parts of a drawing:

| Method | Draws |
|--------|-------|
| `box(x, y, w, h, title, lines, kind)` | a rounded box with a bold title and lines of text; `kind` chooses the colour (table below) |
| `text(x, y, s, cls, anchor)` | a text; `cls` is a style of the sheet (`heading`, `small`, `note`) |
| `arrow(points)`, `path(d)` | an arrow through a list of points, or any SVG path |
| `circle(x, y, r)` | a circle (states, events) |
| `legend(kinds)` | the legend of the colours used |
| `save(path)` | writes the file |

The same colour has the same meaning in every diagram:

| Colour (`kind`) | Meaning |
|-----------------|---------|
| orange (`yours`) | the code that you write (plugin, skill, scenario logic) |
| violet (`file`) | the files that you write (YAML, PDDL) |
| blue (`box`) | RobotIK |
| grey (`lib`) | a third-party library |
| dashed (`future`) | planned, not done yet |

The overview diagrams of the README and of the first architecture pages use the class `Overview` (in `diagrams.py`). It has its own sheet with a white background, so that it reads the same on a light or a dark GitHub page. Its method `panel(x, y, w, h, kind, title, *lines)` draws a box with a centred title. Its colours follow the libraries: blue (`sim`) for `librobotik-simulation`, green (`core`, `rt`) for `librobotik-core` and `librobotik-rt`, and a dashed border (`planned`) for the hardware that is not supported yet. Orange (`yours`) and violet (`file`) keep their meaning, and white (`panel`, `item`) is outside RobotIK. Green is kept for the code that runs on the robot: the files are violet so that the two never look alike. The legend for the readers is in one place, [Read the diagrams](../README.md#-read-the-diagrams): keep it in step with these tables. The small colour squares of that table (`doc/images/colours/*.svg`) are written by the same script (`SWATCHES`): change a colour there and in the sheet together. Every diagram ends with a line that points to it (`FOOTER` in `svgkit.py`, added by `render`); a drawing written by hand copies the same `<text>` line at its bottom.

`diagrams.py` is one long script, cut in groups. Each diagram is a block of about twenty lines that ends with `s.save(...)`. To change a diagram:

1. Find its file name in `diagrams.py` (search for `layers.svg`, for example).
2. Change the block: move a box, change a text, add an arrow.
3. Run the script. It writes every diagram again, in a few seconds.
4. Look at the result as an image, then compare with `git diff`. Only the diagram that you changed must differ.

```bash
python3 doc/tools/diagrams.py
magick doc/architecture/images/layers.svg /tmp/layers.png   # look at the result
git diff --stat doc/*/images/
```

To add a diagram, copy a block of the same kind, change its size, title, description and file name, and show it in a page with `![what the diagram shows](images/x.svg)`. The text between the brackets is read when the image cannot be seen: it says what the diagram shows, not "diagram".

One diagram has variants: `plugin_files(path, here, page)` draws how the files of a plugin name each other (`doc/images/plugin-files.svg`), and draws it again for each file page of the reference (`doc/reference/images/files-<name>.svg`) with the files of `here` framed by a thick border. To add a file page, add a line to the loop under the function.

Each folder of the public headers (`include/RobotIK/**/`) has a `README.md` that shows a UML figure of the folder, `architecture.svg`. [header_diagrams.py](header_diagrams.py) draws all of them with the same `svgkit.py` sheet: a folder of folders gets a package diagram (which folder uses which), a folder of headers gets a class diagram (what derives from what, what owns what). Its class `Uml` places the boxes in rows (`row(...)`), computes their sizes from their texts, and draws the UML arrows (`link(a, b, kind, label)`, with `kind` one of `inherit`, `realize`, `compose`, `aggregate`, `assoc`, `use`) around the boxes. Each figure lists at its bottom the arrows it uses. When a header changes, change its block and run `python3 doc/tools/header_diagrams.py`; then look at the PNG of the figure, as for the other diagrams.

In the Simulation diagrams, the green box shows where to start. Call `d.entry("Play", "openScenario(file)", "Play.hpp")` after the rows to mark a box. Give the header path relative to the folder of the diagram. The generator checks that the box and the header exist.

A few drawings are written by hand (the docstring of `diagrams.py` lists them): edit those SVG files directly, in the same style. A class diagram, a sequence of calls or a decision flow is a Mermaid block in the page instead of an SVG: GitHub draws it, and it changes with the text. Never draw a diagram with characters (ASCII art) in a page.

## ✅ Check the build

### 🏢 check_layers.py: the layers

The problem: RobotIK is cut in layers ([The layers](../architecture/02-the-layers.md)). A skill must not see the simulated world, and the robot code must not see the physics engine. A wrong `#include` breaks this promise silently: the program still builds, because all the headers are on the same disk.

How it works: the script reads the compiler options of the build from `make -n` (a dry run). For each file of `include/RobotIK` and `src/RobotIK`, it makes a temporary folder that contains only the layers that the file may use, as links to the real folders. It then compiles the file alone with `-fsyntax-only` (check the code, write nothing) and this folder as the only path to the RobotIK headers. An include of a forbidden layer is then "file not found", however the line is written. The table `LAYERS` at the top of the script lists the layers each layer may see; the table `HIDDEN` hides single files (`Autonomy` does not see `Robot/RobotRuntime.hpp`); the table `SIMULATION` gives the folders of the layers inside `Simulation/`. The same compile also finds a header that forgets one of its own includes.

```bash
make check-layers
```

An error names the file and the include that failed. Do not add the layer to the table to make it pass: move the code to the right layer, or give the lower layer an interface that the upper layer implements.

### 🚫 check_no_exceptions.py: the robot library without exceptions

The problem: a hard real-time program is often compiled with `-fno-exceptions`, and then a `throw` or a `try` does not compile. The robot library (librobotik-rt) must stay usable there, while the simulator and the tests keep their exceptions ([Errors without exceptions](../architecture/14-the-real-time-core.md#-errors-without-exceptions)). One `throw` added in a source file of rt would break this silently, because the normal build has exceptions.

How it works: the script reads the compiler options of each source file of `src/RobotIK/Common`, `Hal` and `Robot` in `compile_commands.json`. It compiles each of these files, and each public header of `include/RobotIK/Common`, `Hal` and `Robot` alone, with `-fsyntax-only -fno-exceptions`. It also refuses a source file of rt that calls `robotik::raise`: that check must be an `inline` function of a header, so that the code of the caller decides between an exception and a stop. The table `WAIT` at the top of the script lists the files that still throw, each with its reason and its line in ROADMAP-TEMPS-REEL.md.

```bash
make check-no-exceptions
```

```text
waits: src/RobotIK/Robot/Kinematics.cpp (Pinocchio throws in its headers)
waits: src/RobotIK/Robot/Motion/Ruckig/RuckigLaw.cpp (Ruckig throws in its headers)
waits: src/RobotIK/Robot/RobotModelFile.cpp (an URDF that cannot be read throws)
70 files compiled without exceptions, 0 broken
```

An error names the file and the first compiler errors. Do not add the file to `WAIT` to make it pass: return a status or a `Result` from the source file, and move the check that may throw into a header.

### ⏲ check_rt_witness.py: the real-time library

The problem: a program that drives motors must link `librobotik-rt` alone, and its control loop must not allocate memory ([The real-time core](../architecture/14-the-real-time-core.md)). Neither can be seen by reading the code: an allocation can hide in a library, and a missing symbol appears only at the link.

How it works: the script writes a small C++ program, the **witness**, into the build folder. The witness builds a team of one arm with an IMU, a range scanner and a fake driver that loses the link for 10 steps in each 100, plays a planned move and solves an inverse kinematics at each of 1000 steps. The script then:

1. compiles the witness with the include folders of `robotik-rt` only (no MuJoCo, no 3D world, no BlackThorn);
2. links it with `librobotik-rt` alone;
3. lists the libraries that `librobotik-rt` needs (with `readelf`) and refuses one that is not in `ALLOWED_NEEDED`;
4. lists the includes of forbidden libraries in `Common/`, `Hal/` and `Robot/` (`FORBIDDEN_INCLUDES`), then refuses an OpenGL library (in the `readelf` list) or a symbol of the Compages GPU and renderer layers (with `nm`) in `librobotik-rt`, `librobotik-core`, `librobotik-simulation` and `librobotik-c`: only `librobotik-viewer` may draw;
5. runs the witness. The witness replaces `malloc` with a version that counts its calls, and starts counting after `RobotTeam::activate()`. It also drives a Mecanum base with its odometry and an arm on its deck (`RobotTeam::mount`), both commanded at each period by one whole-body command (`MobileManipulator::track`). It exits with code 3 if a step allocates, and with code 5 if the arm leaves the deck or the whole-body command takes the tool away from its target;
6. compiles a second program with the options of `robotik-core`, links it with `librobotik-core` and `librobotik-rt`, and runs a mission on a robot without physics.
7. compiles a third program with the options of `robotik-simulation`, links it with the three libraries, and counts the allocations of 200 steps of a learning environment (`SimulationEnvironment`, one arm in MuJoCo) driven by an `Agent`. It exits with code 3 if a step allocates.

```bash
make rt-witness
```

```text
== Link with librobotik-rt alone: ok
== Forbidden includes in Common/Hal/Robot: 1
-- pugixml / tinyxml2
   src/RobotIK/Robot/RobotModelFile.cpp:32  #include <pugixml.hpp>
== No OpenGL in rt, core, simulation and the C interface: ok
== Run: exit 0
   allocations in 1000 steps: 0 without sensors (a move played, 1000 inverse kinematics solved), 0 with an IMU and a range scanner
== Mission linked with librobotik-core and librobotik-rt alone: ok
== Learning environment (SimulationEnvironment and Agent): ok
   run: exit 0
   allocations in 200 steps of a SimulationEnvironment driven by an Agent: 0 (0 in the first step); joint 0 at 0.300 rad
```

To see where an allocation comes from, run the witness under gdb with a breakpoint on `rt_witness_allocated`, as the comment of the generated program says. This found the last one: the 3D world of Compages made a new stack each time it computed the positions of the entities.

The pugixml line is known: the runtime reads the URDF with a private copy of pugixml, at construction, never in the loop. Read the report, not only the exit code: without `--strict` (`python3 tests/scripts/check_rt_witness.py . --strict`), the script exits 0 even when a check fails. The counter sees only the steps that the witness runs: code that the witness does not call is not measured.

### 🔗 check_links.py: the links of the pages

The problem: a page moves, a heading is renamed, and the links to it break. GitHub shows no error; the reader gets a page not found.

How it works: the script reads every Markdown file of the repository, except `external/`, `build/` and the code blocks. For each relative link `[text](path#anchor)`, it checks that the file exists. If the link has an anchor to a Markdown heading, it computes the anchor as GitHub does (lower case, spaces become `-`, punctuation and emoji removed) and checks that the heading exists. Links to the web are not checked.

```bash
make check-links
```

Each error gives the file, the line and the link (`no file ...` or `no anchor ...`). The working folder may contain caches and personal notes with broken links: they are counted too. Fix the links of the pages you changed.

### 🎬 check_demos.py: the scenarios of the demos

The unit tests load four plugins. A change of the core may break the other demos, and nobody sees it before a person opens them. This script plays each scenario and each factory of the plugins that are built, without a window, as fast as possible. It fails when one exits with another code than 0, and prints the end of its text.

```bash
make check-demos                          # every plugin built
make check-demos DEMOS="TidyRoom DualArm" # only these plugins
```

The two scenarios of Webcam are skipped: they need a USB camera. The walks of HumanoidWalk take minutes in a debug build, so the CI does not play them.

### 🕸 check_web_page.py: the page in a browser

The page may compile and still not start: a file is missing from it, a stack is too small. This script serves the folder of the page, opens it in Chrome without a window, plays each scenario given, and waits for the verdict that the simulator prints.

```bash
pip install playwright
python3 tests/scripts/check_web_page.py build/wasm-emscripten-release/bin pick_and_place find_object
```

### 🌐 check_external.py: the protocol for another simulator

The problem: another simulator (Gazebo, the Pollen MicroDuck simulator) talks to RobotIK over a TCP port with JSON-RPC requests ([Another simulator](../reference/10-external-simulator.md)). A change in RobotIK can break this protocol without breaking a C++ test.

How it works: the script plays the other simulator. It starts `robotik-run --external 0`, reads the port that RobotIK prints, connects, and sends the requests of a short story: the robot says hello at 0.5 s, its `CheckIn` skill succeeds at 2 s, the visitor walks to the desk. It checks each answer and the exit code. With an experiment, it lists the runs, plays them one after the other on the same connection, then plays the first one again.

```bash
make check-external
```

### 🦆 check_pollen.py: the MicroDuck transport

The problem: the MicroDuck plugin talks to the Pollen services over sockets. The real services need a separate installation ([Install the Pollen MicroDuck simulator](../guides/install-microduck-simulator.md)), so their failures are hard to test.

How it works: the script starts small fake services on local ports. Each fake can answer normally, cut its answer in the middle, close the connection or announce a wrong protocol version. For each fake, the script runs the built MicroDuck plugin and checks four things: the exit code and the message that it expects, that the adapter only reads the body and never writes to it, and that the last command sent to the duck is a stop (all speeds at zero). A last run without any service checks that the run fails with `duck.connected = 0`.

```bash
python3 tests/scripts/check_pollen.py build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/MicroDuck
```

## ✍ Other scripts

### 📏 add_cpp_separators.py

The `.cpp` files of RobotIK put a line of 77 dashes before each function, so that the eye finds the functions fast. The script adds the missing lines. It uses Universal Ctags (`universal-ctags` on Debian) to find the functions without compiling, and leaves lambdas and declarations alone. It can run again without adding duplicates.

```bash
python3 scripts/add_cpp_separators.py src/RobotIK/Robot/RobotTeam.cpp
python3 scripts/add_cpp_separators.py --check src demos tests doc/tutorials   # exit 1 if a line is missing
```

### 📐 robot_kinematics.py

A helper for a developer who doubts a result of the kinematics. It loads a URDF with the Python version of Pinocchio and prints the pose of a frame and its Jacobian for given joint values. Compare them with what RobotIK gives. It needs packages that the other scripts do not need, so it has its own environment ([tests/scripts/README.md](../../tests/scripts/README.md)):

```bash
cd tests/scripts && python3 -m venv venv && . venv/bin/activate && pip install -r requirements.txt
python3 robot_kinematics.py ../../data/scara_robot.urdf end_effector --joint-positions 0.1 0.2 0.3
```

## 🚧 Limits

- No continuous integration job runs these scripts yet; the CI publishes the web page only. Run them before a commit.
- `check_pollen.py` and `robot_kinematics.py` have no make target.
- `diagrams.py` does not check that a text fits in its box: look at the image.
