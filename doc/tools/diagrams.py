# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
"""Draws the diagrams of the documentation, in one style.

Run it from anywhere; it writes the SVG files next to the pages:

    python3 doc/tools/diagrams.py

Change a diagram here, run the script, then look at the result (for
example with `magick file.svg file.png`). The drawings of
doc/tutorials/images/{plugin-load,scenario-logic-step,tree-scheduler-skill,
planner-loop,robot-joint-loop,task-skill-run,package-scenario-verdict}.svg,
doc/guides/images/tool-mount.svg and the three first drawings of
doc/concepts/images are written by hand: edit those files directly.
"""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from svgkit import Svg  # noqa: E402

R = str(pathlib.Path(__file__).resolve().parents[2])
G = f"{R}/doc/guides/images"
C = f"{R}/doc/concepts/images"
A = f"{R}/doc/architecture/images"
F = f"{R}/doc/reference/images"
T = f"{R}/doc/tutorials/images"
K = f"{R}/doc/case-studies/images"

# ---- group 1 ----

# The overview diagrams use the same colours on light and dark pages.
class Overview(Svg):
    background = "#ffffff"
    style = """<style>
text { font-family: 'DejaVu Sans', sans-serif; font-size: 19px; fill: #18334d; }
.heading { font-size: 25px; font-weight: bold; }
.label { font-size: 21px; font-weight: bold; }
.blue { fill: #125da6; }
.green { fill: #096644; }
.detail { fill: #38536c; font-size: 17px; }
rect { stroke-width: 1.8; }
.panel, .item { fill: #fff; stroke: #6684a3; }
.sim { fill: #eff7ff; stroke: #237bca; }
.core { fill: #f0fbf5; stroke: #159164; }
.rt { fill: #e4f8ed; stroke: #168659; }
.file { fill: #f4f0fb; stroke: #7d5bb5; }
.yours { fill: #fff6e6; stroke: #cb811a; }
.planned { fill: #fff; stroke: #6684a3; stroke-dasharray: 7 6; }
.rtplanned { fill: #e4f8ed; stroke: #168659; stroke-dasharray: 7 6; }
.line, .arrow { fill: none; stroke: #52657a; stroke-width: 2; }
.arrow { marker-end: url(#arrow); }
.fault { fill: #fff0ef; stroke: #c55748; }
.guide { stroke: #7993ad; stroke-width: 1.5; stroke-dasharray: 4 4; }
</style>"""

    def __init__(self, height, title, description):
        super().__init__(900, height, title, description)

    def center(self, x, y, text, style=None):
        self.text(x, y, text, style, "middle")

    def panel(self, x, y, w, h, kind, title, *lines):
        self.box(x, y, w, h, kind=kind)
        colour = {"sim": " blue", "core": " green", "rt": " green", "rtplanned": " green"}.get(kind, "")
        baseline = y + h / 2 + 7 - len(lines) * 14
        self.center(x + w / 2, baseline, title, "label" + colour)
        for i, line in enumerate(lines, 1):
            self.center(x + w / 2, baseline + i * 28, line, "detail")


# README and chapter 2: applications share decisions and control.
s = Overview(580, "What the simulator and robot programs share",
             "The 3D simulator draws the simulated world with librobotik-viewer. Automated tests run the same world without a window. Python programs reach it through the C API robotik-c. A standalone program can run with a test driver. All of them use the same decisions and robot control. Drivers for physical motors and sensors are planned.")
for x, name in [(24, "3D simulator"), (242, "Automated tests"), (460, "Python, RL"), (676, "Robot program")]:
    s.box(x, 20, 200, 52, name, kind="item", center=True)
s.path("M124 72V100M124 180V208M342 72V208M560 72V100M560 180V208M776 72V208"
       "M342 308V336M776 308V336M342 432V460M660 508H676", "line")
s.panel(24, 100, 200, 80, "sim", "3D view", "librobotik-viewer")
s.panel(460, 100, 200, 80, "sim", "C API", "robotik-c")
s.panel(24, 208, 636, 100, "sim", "Simulated world",
        "Move objects, introduce faults and check results", "librobotik-simulation")
s.panel(676, 208, 200, 100, "panel", "Test driver",
        "Try commands", "without a 3D world")
s.panel(24, 336, 852, 96, "core", "Decisions",
        "Choose the next action from the goal and the latest observations", "librobotik-autonomy")
s.panel(24, 460, 636, 96, "rt", "Robot control",
        "Send commands and read the sensors", "librobotik-runtime")
s.panel(676, 460, 200, 96, "rtplanned", "Physical robot", "Drivers planned")
s.save(f"{A}/robotik-backends.svg")

# Chapter 1: the trace of pick_and_place_faults, seed 7, without a window.
s = Overview(338, "Two failures of the wrist camera",
             "The camera is available only from 1 to 3 seconds. Detection starts at 1.01 seconds. By the second failure the arm is reaching for the cube. It releases the cube at 7.17 seconds and finishes at 9.05 seconds.")
s.center(450, 41, s.title, "heading")


def trace_x(seconds):
    return round(54 + 792 * seconds / 9.05, 2)


def interval(y, start, end, kind, label):
    x, stop = trace_x(start), trace_x(end)
    s.parts.append(f'<rect x="{x}" y="{y}" width="{round(stop - x, 2)}" height="46" rx="5" class="{kind}"/>')
    s.center((x + stop) / 2, y + 29, label, "detail")


s.text(54, 91, "Camera", "label")
s.text(54, 210, "Robot", "label")
for t in (0, 1, 3, 7.17, 9.05):
    x = trace_x(t)
    s.path(f"M{x} 150V219" if t in (1, 3) else f"M{x} 268V275", "guide")
    s.center(x, 295, f"{t} s", "detail")
interval(104, 0, 1, "fault", "Off")
interval(104, 1, 3, "core", "Available")
interval(104, 3, 9.05, "fault", "Off")
interval(222, 0, 1.01, "yours", "Retry")
interval(222, 1.01, 7.17, "sim", "Find the cube, grasp it and carry it to the box")
interval(222, 7.17, 9.05, "sim", "Release, return")
s.text(trace_x(3) + 15, 188, "The arm is already reaching for the cube.", "detail")
s.center(450, 325, "Simulated time", "detail")
s.save(f"{A}/camera-faults.svg")


# README: show what the reader writes and what they can do with it.
s = Overview(404, "Write the mission once, run it four ways",
             "Describe a world and a scenario in YAML and write skills in C++. Run the mission in 3D, as an automated test or in a learning environment. Hardware support is planned.")
s.center(450, 43, s.title, "heading")
s.panel(24, 72, 268, 82, "file", "World file", "Robot, cubes and box")
s.panel(316, 72, 268, 82, "file", "Scenario file", "Goal, events and checks")
s.panel(608, 72, 268, 82, "yours", "Skills in C++", "Find, grasp and release")
s.path("M158 154V176H742V154M450 154V176", "line")
s.arrow([(450, 176), (450, 196)])
s.panel(316, 198, 268, 60, "core", "RobotIK")
s.path("M450 258V278M126 278H774", "line")
for x, title, note in [(24, "3D simulator", "Watch the robot"),
                       (240, "Automated test", "Check each change"),
                       (456, "Robot training", "Repeat the task"),
                       (672, "Real robot", "Planned")]:
    s.arrow([(x + 102, 278), (x + 102, 298)])
    s.panel(x, 300, 204, 80, "planned" if x == 672 else "sim", title, note)
s.save(f"{R}/doc/images/mission-four-ways.svg")

# README and concept 04: follow the same example down to the gripper.
s = Overview(524, "From a request to the motors",
             "A language model can help interpret a request. A scenario can also give the goal directly. The planner chooses actions. A behavior tree handles failures. Skills command the robot through its control software.")
s.center(450, 43, s.title, "heading")
rows = [
    ("Request", "“Put the red cube in the box.”", "Optional dialog with an LLM", "panel"),
    ("Goal", "The red cube must be inside the box.", "You can also start here with a scenario file.", "file"),
    ("Planner", "Find the cube, grasp it, carry it and let go.", "Which actions will reach the goal?", "core"),
    ("Behavior tree", "If the camera is off, retry detection.", "When should the robot retry or stop?", "core"),
    ("Skills", "Move the arm and turn on suction.", "How does this robot perform each action?", "yours"),
    ("Motor control", "Send joint commands and read the sensors.", "Is the suction cup holding anything?", "rt"),
]
for i, (title, example, question, kind) in enumerate(rows):
    y = 68 + 74 * i
    s.box(24, y, 242, 56, title, kind=kind, center=True)
    s.text(298, y + 22, example)
    s.text(298, y + 48, question, "detail")
    if i + 1 < len(rows):
        s.arrow([(145, y + 56), (145, y + 72)])
s.save(f"{R}/doc/images/decision-layers.svg")


# README and each reference page: which file of a plugin names which other file.
# A reference page draws the same diagram with its own files framed.
def plugin_files(path, here=(), page=None):
    desc = ("plugin.yaml lists the scenarios. An experiment runs scenarios with changes and seeds, a factory joins scenarios of several cells. A scenario names its world, and optional files: behavior tree, PDDL domain, story, dialog script, trajectories, GRAFCET. A world takes its robots from an asset pack: a robot file and a URDF.")
    if page:
        desc += f" The thick border marks the files of this page: {page}."
    s = Overview(700, "How the files of a plugin fit together", desc)
    if here:
        s.style = s.style.replace("</style>", ".here { fill: #e9dff8; stroke: #4b2d86; stroke-width: 4.5; }\n</style>")

    def kind(key, default):
        return "here" if key in here else default

    s.center(450, 43, s.title, "heading")
    for x, key, title, line in [(24, "experiment", "Experiment", "x.experiment.yaml"),
                                (316, "plugin", "Plugin manifest", "plugin.yaml"),
                                (608, "factory", "Factory", "x.factory.yaml")]:
        s.panel(x, 70, 268, 82, kind(key, "file"), title, line)
    s.path("M158 152V176H742V152M450 152V176", "line")
    s.arrow([(450, 176), (450, 198)])
    s.text(462, 192, "name scenarios", "detail")
    s.panel(250, 200, 400, 96, kind("scenario", "file"), "Scenario", "x.scenario.yaml", "seed, faults, assertions")
    s.path("M450 296V310H158", "line")
    s.arrow([(158, 310), (158, 334)])
    s.arrow([(596, 310), (596, 334)])
    s.path("M450 310H596", "line")
    s.panel(24, 336, 268, 82, kind("world", "file"), "World", "x.world.yaml")
    s.arrow([(158, 418), (158, 462)])
    s.text(170, 446, "use: an asset id", "detail")
    s.panel(24, 464, 268, 82, kind("pack", "panel"), "Asset pack", "data/packs/<id>/pack.yaml")
    s.arrow([(158, 546), (158, 590)])
    s.panel(24, 592, 268, 82, kind("robot", "panel"), "Robot", "x.robot.yaml + URDF")
    s.box(316, 336, 560, 338, kind="planned")
    s.center(596, 366, "Optional files that the scenario names", "detail")
    for i, (key, title, line) in enumerate([("bt", "Behavior tree", "x.bt.yaml"), ("pddl", "PDDL domain", "x.domain.pddl"),
                                            ("story", "Story", "x.story.yaml"), ("dialog", "Dialog script", "x.dialog_script.yaml"),
                                            ("trajectory", "Trajectory", "x.trajectory.yaml"), ("grafcet", "GRAFCET", "x.grafcet.json")]):
        s.panel(332 + 272 * (i % 2), 384 + 96 * (i // 2), 256, 80, kind(key, "file"), title, line)
    s.save(path)


plugin_files(f"{R}/doc/images/plugin-files.svg")
for name, here, page in [
        ("plugin", ["plugin"], "plugin.yaml"),
        ("world", ["world"], "the world file"),
        ("asset-packs", ["pack", "robot"], "the asset pack and the robot file"),
        ("scenario", ["scenario", "dialog", "trajectory", "grafcet"], "the scenario, the dialog script, the trajectories and the GRAFCET"),
        ("behavior-tree", ["bt"], "the behavior tree"),
        ("pddl", ["pddl"], "the PDDL domain"),
        ("story", ["story"], "the story"),
        ("experiment", ["experiment"], "the experiment"),
        ("factory", ["factory"], "the factory"),
        ("external", ["scenario", "world"], "the scenario and the world played by another simulator")]:
    plugin_files(f"{F}/files-{name}.svg", here, page)


# README and architecture 01: the layers of RobotIK and the class to open at each one.
s = Overview(842, "The layers of RobotIK",
             "Read from the bottom. The hardware abstraction (HAL) hides MuJoCo or the drivers of the motors and sensors. The real-time robot layer moves the joints; open it with RobotTeam. Autonomy decides with skills, behavior trees and the PDDL planner; open it with Mission. The optional dialog turns the words of a person into a goal or a skill. The scenario layer adds the simulated world, faults and assertions; open it with StandaloneRobot, StandaloneCell, StandaloneMission or Simulation. The 3D simulator, the tests and Python use the scenario layer; a robot program uses Mission and RobotTeam directly.")
s.center(450, 43, s.title, "heading")
for x, name in [(24, "3D simulator"), (242, "Automated tests"), (460, "Python, RL"), (676, "Robot program")]:
    s.box(x, 66, 200, 52, name, kind="item", center=True)
s.path("M124 118V146M342 118V146M560 118V146M776 118V274", "line")
s.panel(24, 146, 636, 100, "sim", "Scenarios (simulation only)",
        "World, physics, faults, assertions, experiments",
        "Simulation · StandaloneMission · StandaloneCell · StandaloneRobot")
s.path("M342 246V274", "line")
s.path("M450 350V378M450 478V506M450 606V634", "line")
s.panel(24, 274, 852, 76, "core", "Dialog (optional)", "A language model turns words into a goal or a skill")
s.panel(24, 378, 852, 100, "core", "Autonomy",
        "Skills, behavior trees, PDDL planner, beliefs", "Mission")
s.panel(24, 506, 852, 100, "rt", "Real-time robot",
        "Joints, sensors, kinematics, planned moves", "RobotTeam · Robot")
s.panel(24, 634, 852, 76, "rt", "Hardware abstraction (HAL)", "RobotBackend: joints · SensorSource, FrameSource: sensors")
s.path("M231 710V738M669 710V738", "line")
s.panel(24, 738, 414, 76, "sim", "MuJoCo", "physics of the simulation")
s.panel(462, 738, 414, 76, "rtplanned", "Hardware drivers", "motors, sensors: planned")
s.save(f"{A}/stack.svg")

# Concepts README: the decision layers are optional and sit on each other.
s = Overview(520, "The decision layers",
             "Each layer is optional and uses the one below it. A language model turns the words of a person into a goal or a skill. The PDDL planner turns a goal into a plan and runs it as a behavior tree. A behavior tree orders the skills and handles failures. The skills command the robot.")
s.center(450, 43, s.title, "heading")
for i, (kind, title, line, page, need) in enumerate([
        ("panel", "Language model", "words of a person → a goal or a skill", "concept 09", "optional"),
        ("core", "PDDL planner", "a goal → a plan, run as a behavior tree", "concept 08", "optional"),
        ("core", "Behavior tree", "the order of the skills, retry, fall back", "concept 07", "optional"),
        ("yours", "Skills", "one action of the robot, in C++", "concept 07", "always"),
        ("rt", "Robot", "joints, sensors, moves", "concepts 04-06", "always")]):
    y = 72 + 88 * i
    s.panel(170, y, 540, 68, kind, title, line)
    s.text(154, y + 41, need, "detail", "end")
    s.text(726, y + 41, page, "detail")
    if i < 4:
        s.arrow([(450, y + 68), (450, y + 86)])
s.save(f"{C}/decision-stack.svg")


# Concept 01: sense, think, act
s = Svg(900, 300, "Sensors, program, actuators",
        "Sensors measure the world, the program decides, the actuators act. The program uses a model of the body of the robot.",
        "A robot, for a program")
s.box(32, 90, 200, 80, "Sensors", ["it sees, it measures"], "box")
s.box(330, 90, 240, 80, "The program", ["the brain: it decides"], "yours")
s.box(668, 90, 200, 80, "Actuators", ["it acts: motors"], "box")
s.arrow([(232, 130), (325, 130)])
s.arrow([(570, 130), (663, 130)])
s.box(330, 210, 240, 64, "A model", ['"what is my body?"'], "file")
s.arrow([(450, 210), (450, 175)])
s.save(f"{R}/doc/concepts/images/sense-think-act.svg")

# Concept 01: example behavior tree
s = Svg(900, 400, "A small behavior tree",
        "A Sequence runs Home, then a Selector, then Grasp. The Selector tries Detect(red_cube); if it fails, it tries Home.",
        "A behavior tree: Sequence and Selector")
s.box(370, 64, 160, 56, "Sequence", [], "file", center=True)
s.text(545, 98, "do the children one after the other", "note")
s.path("M450 120V150M150 150H750M150 150V170M450 150V170M750 150V170", "line")
s.box(70, 175, 160, 56, "Home", [], "yours", center=True)
s.text(70, 252, "a skill", "note")
s.box(370, 175, 160, 56, "Selector", [], "file", center=True)
s.box(670, 175, 160, 56, "Grasp(red_cube)", [], "yours", center=True)
s.path("M450 231V260M330 260H570M330 260V280M570 260V280", "line")
s.box(240, 285, 180, 56, "Detect(red_cube)", [], "yours", center=True)
s.box(480, 285, 180, 56, "Home", [], "yours", center=True)
s.text(32, 375, "Selector (a fallback): try the first child; if it fails, try the next one.", "note")
s.legend(["file", "yours"])
s.save(f"{R}/doc/concepts/images/behavior-tree-example.svg")

# Concept 01: RobotIK connects libraries
s = Svg(900, 360, "RobotIK connects existing libraries",
        "Your program, a plugin, uses RobotIK: scenarios, skills, planner, behavior trees, perception and tests. RobotIK uses MuJoCo for physics, Pinocchio for kinematics, Kairos and BlackThorn for planning and behavior trees, and Compages for the 3D world and the display.",
        "RobotIK connects good libraries")
s.box(300, 64, 300, 56, "Your program (a plugin)", [], "yours", center=True)
s.arrow([(450, 120), (450, 145)])
s.box(32, 150, 836, 70, "RobotIK", ["scenarios · skills · planner · behavior trees · perception · tests"], "box", center=True)
libs = [("MuJoCo", "physics"), ("Pinocchio", "kinematics"), ("Kairos · BlackThorn", "planner · behavior trees"), ("Compages", "3D world, display")]
x = 32
for t, l in libs:
    s.box(x, 260, 194, 70, t, [l], "lib", center=True)
    s.arrow([(x + 97, 220), (x + 97, 255)])
    x += 214
s.legend(["yours", "lib"])
s.save(f"{R}/doc/concepts/images/robotik-connects.svg")

# Concept 02: experiment uses scenario uses world
s = Svg(900, 200, "Experiment, scenario, world",
        "An experiment uses scenarios with variants. A scenario uses a world, and adds the task and the checks. A world lists the things.",
        "Three files, each one uses the next")
s.box(32, 80, 240, 80, "experiment", ["variants, seeds"], "file")
s.box(330, 80, 240, 80, "scenario", ["task + assertions"], "file")
s.box(628, 80, 240, 80, "world", ["the things"], "file")
s.arrow([(272, 120), (325, 120)]); s.text(282, 112, "uses", "small")
s.arrow([(570, 120), (623, 120)]); s.text(580, 112, "uses", "small")
s.save(f"{R}/doc/concepts/images/experiment-scenario-world.svg")
# Concept 01: the control loop
s = Svg(900, 330, "The control loop",
        "The program reads the sensors, decides, sends commands to the actuators, waits a little, and starts again, many times per second.",
        "The loop of a robot program, many times per second")
pts = [(60, 90, "Read the sensors"), (500, 90, "Decide"), (500, 220, "Send commands"), (60, 220, "Wait a little")]
for x, y, t in pts:
    s.box(x, y, 340, 64, t, [], "box", center=True)
s.arrow([(400, 122), (495, 122)])
s.arrow([(670, 154), (670, 215)])
s.arrow([(500, 252), (405, 252)])
s.arrow([(230, 220), (230, 159)])
s.text(240, 195, "again", "note")
s.save(f"{R}/doc/concepts/images/control-loop.svg")


# ---- group 2 ----

# Concept 04: tree -> scheduler -> skill -> robot API
s = Svg(900, 470, "Who decides, who allows, who does",
        "The behavior tree requests Grasp(red_cube). The skill scheduler checks that the gripper and the arm are free and that the preconditions hold, then starts the skill or makes it wait. At each step it ticks the skill, which moves the arm a little toward the cube through the robot API.",
        "Who decides, who allows, who does")
rows = [("Behavior tree", '"I want Grasp(red_cube) now."', "file", "request"),
        ("SkillScheduler", '"The gripper and the arm are free, the preconditions hold: start." (or: wait, or: failed)', "box", "tick"),
        ("Skill", '"I move the arm a little toward the cube."', "yours", "commands"),
        ("Robot API", "joints, actuators, sensors", "box", None)]
y = 64
for t, l, k, a in rows:
    s.box(32, y, 836, 70, None, [], k)
    s.text(52, y + 30, t)
    s.text(52, y + 54, l, "small")
    if a:
        s.arrow([(200, y + 70), (200, y + 98)])
        s.text(212, y + 90, a, "small")
    y += 100
s.legend(["file", "yours"])
s.save(f"{C}/tree-scheduler-skill-robot.svg")

# Concept 04: resources of two skills
s = Svg(900, 300, "Resources of two skills",
        "Grasp needs the arm and the gripper, exclusive, and the camera, shared. LookAround needs the head camera, shared. Two skills can run together when their exclusive resources differ.",
        "What each skill reserves")
s.box(32, 70, 400, 200, "Grasp", [], "yours")
for i, (r, a) in enumerate([("arm", "exclusive"), ("gripper", "exclusive"), ("camera", "shared")]):
    s.box(60, 120 + i * 48, 340, 40, None, [], "box" if a == "exclusive" else "ok")
    s.text(76, 146 + i * 48, r); s.text(260, 146 + i * 48, a, "small")
s.box(468, 70, 400, 120, "LookAround", [], "yours")
s.box(496, 120, 340, 40, None, [], "ok"); s.text(512, 146, "head_camera"); s.text(696, 146, "shared", "small")
s.text(468, 230, "exclusive: one skill at a time", "note")
s.text(468, 252, "shared: several skills together", "note")
s.save(f"{C}/skill-resources.svg")

# Concept 04: states of a requested skill
s = Svg(900, 560, "The states of a skill",
        "request() gives a ticket and makes the run Waiting; a second request of the same skill waits in a queue. The run stays Waiting while a resource is busy or a precondition is false. When the resources are free and the preconditions true, it is Running and ticked at each step. SUCCESS gives Succeeded, FAILURE gives Failed. A cancel or a preemption makes it Stopping: it keeps its resources until the skill is safe, then it is Cancelled, or Waiting again when it was preempted and may wait. A lost resource ends it Failed at once.",
        "The states of a requested skill")
s.box(370, 64, 160, 50, "request()", [], "file", center=True)
s.text(545, 86, "gives a ticket (RunId); a second request", "note")
s.text(545, 106, "of the same skill waits in a queue", "note")
s.arrow([(450, 114), (450, 140)])
s.box(370, 145, 160, 56, "Waiting", [], "box", center=True)
s.text(355, 170, "a resource is busy, or a precondition", "note", anchor="end")
s.text(355, 190, "is false (wait = true)", "note", anchor="end")
s.arrow([(450, 201), (450, 240)])
s.text(462, 226, "resources free and preconditions true", "small")
s.box(370, 245, 160, 56, "Running", [], "box", center=True)
s.text(545, 278, "tick() at each step", "note")
s.path("M450 301V325M170 325H730M170 325V355M450 325V355M730 325V355", "line")
s.text(180, 372, "SUCCESS", "small")
s.text(460, 372, "FAILURE", "small")
s.text(450, 452, "or a lost resource", "note", anchor="middle")
s.text(720, 372, "cancel or preempted", "small", anchor="end")
s.arrow([(170, 355), (170, 380)]); s.arrow([(450, 355), (450, 380)]); s.arrow([(730, 355), (730, 380)])
s.box(85, 385, 170, 50, "Succeeded", [], "ok", center=True)
s.box(365, 385, 170, 50, "Failed", [], "fail", center=True)
s.box(645, 385, 170, 50, "Stopping", [], "box", center=True)
s.text(730, 452, "resources kept until stopping() is safe", "note", anchor="middle")
s.arrow([(730, 460), (730, 485)])
s.box(645, 490, 170, 50, "Cancelled", [], "fail", center=True)
s.path("M815 410H860V173H535", "line")
s.arrow([(540, 173), (532, 173)])
s.text(852, 300, "preempted,", "note", anchor="end")
s.text(852, 318, "wait = true", "note", anchor="end")
s.save(f"{C}/skill-states.svg")

# The compiler checks each logical layer, including those under Simulation/.
s = Overview(760, "Which layers can use each other?",
             "Read downwards. Viewer, the only layer that draws with OpenGL, sits on Package. Package combines Cell and Mission. Sim uses both Backends and Robot. Autonomy sees Robot but cannot see the simulation. Backends and Robot share Hal and Common.")
s.panel(24, 22, 852, 76, "sim", "Viewer", "RenderedScene · Viewer · OffscreenGpu · Mosaic (OpenGL)")
s.path("M450 98V122", "line")
s.panel(24, 122, 852, 76, "sim", "Package", "SimulatedMission · Scenarios · Assertions · Plugins")
s.path("M231 198V554M669 198V554M368 414V430H535V446M450 630V662", "line")
for y, left, right in [
    (230, ("Cell", "RoboticCell · Objects · Ground truth"),
          ("Mission", "Mission · MissionDialog · Controllers")),
    (338, ("Sim", "RobotScene · Assets · YAML files"),
          ("Autonomy", "Beliefs · Skills · Planning · Dialog tools")),
    (446, ("Backends", "MuJoCo · External simulator"),
          ("Robot", "RobotTeam · RobotRuntime · Sensors")),
]:
    s.panel(24, y, 414, 76, "sim", *left)
    s.panel(462, y, 414, 76, "rt" if y == 446 else "core", *right)
s.panel(24, 554, 852, 76, "rt", "Hal", "RobotBackend · RobotIo · PhysicsWorld · Measurements · Clock")
s.panel(24, 662, 852, 76, "rt", "Common", "Units · Poses · Result · Signal · Metrics")
s.save(f"{A}/layers.svg")

# Architecture README and API README: what each library shows in its public
# headers, and what it hides in src/ (private headers and third parties).
s = Overview(702, "What a program sees, what stays inside",
             "Four libraries, from the robot to the 3D view: librobotik-runtime (Common, Hal, Robot), librobotik-autonomy (Autonomy, Mission), librobotik-simulation (Backends, Sim, Cell, Package) and librobotik-viewer. Each library links the libraries on its left. A program includes the public headers of include/RobotIK. Four third parties are seen in these headers: Compages Core in runtime, BlackThorn in one header of autonomy, the Compages World in simulation and the Compages renderer in the viewer. The other third parties stay inside src: Pinocchio and Ruckig in runtime, Kairos in autonomy, MuJoCo and the YAML reader in simulation, OpenGL, EGL and GLFW in the viewer.")
s.w = 1184
s.style = s.style.replace("</style>", ".lib { fill: #f1f3f5; stroke: #7d8a96; }\n</style>")
s.center(592, 43, s.title, "heading")
cols = [(24, "rt", "Robot program", "librobotik-runtime", "Common · Hal · Robot",
         ["Pose, Seconds, Result", "RobotBackend, Clock", "Robot, RobotTeam"],
         ["Compages Core", "units and poses"],
         ["Pinocchio: kinematics", "Ruckig: planned moves"]),
        (312, "core", "Mission on robots", "librobotik-autonomy", "Autonomy · Mission",
         ["Skill, Beliefs", "PlanExecutor", "Mission"],
         ["BlackThorn", "SkillNodes.hpp only"],
         ["Kairos: the planner", "PlanningEngine"]),
        (600, "sim", "robotik-run, plugins", "librobotik-simulation", "Sim · Cell · Package · Backends",
         ["RoboticCell", "ScenarioLogic", "PluginAPI.hpp"],
         ["Compages World", "entities of the scene"],
         ["MuJoCo: physics", "rapidyaml: YAML files"]),
        (888, "sim", "robotik-sim", "librobotik-viewer", "Viewer",
         ["RenderedScene", "Viewer, Mosaic", "OffscreenGpu"],
         ["Compages renderer", "meshes, light, camera"],
         ["OpenGL, EGL, GLFW", ""])]
for x, kind, user, lib, layers, public, seen, inside in cols:
    s.box(x, 66, 272, 52, user, kind="item", center=True)
    s.path(f"M{x + 136} 118V142", "line")
    s.panel(x, 142, 272, 80, kind, lib, layers)
    s.panel(x, 268, 272, 124, kind, "Public headers", *public)
    s.panel(x, 430, 272, 84, "lib", *seen)
    s.panel(x, 582, 272, 96, "panel", "Hidden inside", *[l for l in inside if l])
s.text(592, 254, "include/RobotIK/: what a program includes", "detail", "middle")
s.text(592, 418, "Third parties that the public headers show", "detail", "middle")
s.path("M24 538H1160", "guide")
s.text(592, 564, "src/: private headers, code and the third parties it hides", "detail", "middle")
s.save(f"{A}/public-and-private.svg")

# Concept 06: backends of a session
s = Svg(900, 340, "The backend of a robot session",
        "A RobotRuntime uses a RobotBackend. The MuJoCo backend reads and writes the joint positions and velocities of the simulation. A hardware backend, planned, will talk to the servos on their bus.",
        "Simulated or real: the same session")
s.box(330, 64, 240, 50, "RobotRuntime", [], "box", center=True)
s.arrow([(450, 114), (450, 140)])
s.box(330, 145, 240, 50, "RobotBackend", [], "box", center=True)
s.arrow([(450, 195), (450, 215), (230, 215), (230, 235)])
s.arrow([(450, 215), (670, 215), (670, 235)])
s.box(110, 240, 240, 70, "MujocoBackend", ["qpos / qvel"], "box", center=True)
s.box(550, 240, 240, 70, "HardwareBackend", ["servo / bus · planned"], "future", center=True)
s.save(f"{A}/robot-backends.svg")

# Concept 06: perception pipeline
s = Svg(900, 330, "The perception pipeline",
        "The camera gives a CameraFrame. The PerceptionPipeline runs its detectors (color, AprilTag, depth) and gives detections. The detections update the Beliefs: the beliefs.",
        "From an image to a belief")
s.box(32, 70, 140, 60, "Camera", [], "box", center=True)
s.box(206, 70, 160, 60, "CameraFrame", [], "box", center=True)
s.box(400, 70, 200, 60, "PerceptionPipeline", [], "box", center=True)
s.box(634, 70, 120, 60, "Detections", [], "box", center=True)
s.box(728, 160, 140, 60, "Beliefs", [], "box", center=True)
s.arrow([(172, 100), (201, 100)]); s.arrow([(366, 100), (395, 100)]); s.arrow([(600, 100), (629, 100)])
s.arrow([(754, 100), (798, 100), (798, 155)])
for i, (d, k) in enumerate([("ColorDetector (plugin)", "yours"), ("AprilTagDetector (plugin)", "yours"), ("DepthEstimator", "box")]):
    s.box(420, 165 + i * 50, 260, 40, d, [], k, center=True)
s.path("M410 130V275M410 185H420M410 235H420M410 275H420", "line")
s.text(728, 245, "the beliefs", "note")
s.legend(["yours", "box"])
s.save(f"{C}/perception-pipeline.svg")

# Concept 06: truth to belief to skill
s = Svg(900, 210, "From the truth to a skill",
        "The truth of the simulation is seen by the camera; perception turns the image into a belief; the skill reads only the belief.",
        "A skill never reads the truth")
chain = [("truth", "ok"), ("simulation", "box"), ("camera", "box"), ("perception", "box"), ("belief", "box"), ("skill", "yours")]
x = 32
for i, (t, k) in enumerate(chain):
    s.box(x, 90, 120, 56, t, [], k, center=True)
    if i < len(chain) - 1:
        s.arrow([(x + 120, 118), (x + 143, 118)])
    x += 143
s.text(32, 180, "Assertions, metrics and RL rewards read the truth. Skills and observers read the beliefs.", "note")
s.save(f"{C}/truth-to-belief.svg")

# Concept 06: rendering
s = Svg(900, 190, "Rendering is separate",
        "The simulation publishes a SceneFeed: the world, the steps, the cameras that wait for pictures. A RenderedScene drawn by Compages attaches to it, before the first step or later. Without a view, nothing is drawn.",
        "The simulation publishes a feed; a view attaches to it")
s.box(32, 80, 220, 60, "Simulation", ["librobotik-simulation"], "box", center=True)
s.box(340, 80, 220, 60, "SceneFeed", ["world, steps, cameras"], "box", center=True)
s.box(648, 80, 220, 60, "RenderedScene", ["librobotik-viewer, Compages"], "lib", center=True)
s.arrow([(252, 110), (335, 110)]); s.arrow([(643, 110), (565, 110)])
s.text(578, 100, "attach", "small")
s.save(f"{A}/rendering.svg")

# Concept 06: hosts and plugins
s = Svg(900, 355, "Hosts and plugins",
        "robotik-sim and robotik-run are the two hosts. A PluginSession reads the catalog and the packs, loads the plugin library with dlopen, and runs its lifecycle. The plugin binds its scenario logic to the Simulation of librobotik-simulation.",
        "Two hosts, one plugin border")
s.box(150, 64, 260, 56, "robotik-sim", [], "box", center=True)
s.box(490, 64, 260, 56, "robotik-run", [], "box", center=True)
s.text(770, 96, "the two hosts", "note")
s.arrow([(280, 120), (280, 140), (450, 140), (450, 170)])
s.arrow([(620, 120), (620, 140), (450, 140)], "line")
s.text(465, 160, "PluginSession: catalog, packs, dlopen, lifecycle", "small")
s.box(300, 175, 300, 56, "librobotik_<name>.so", [], "yours", center=True)
s.text(620, 208, "a plugin (C ABI border)", "note")
s.arrow([(450, 231), (450, 270)])
s.text(465, 256, "bindLogic", "small")
s.box(270, 275, 360, 56, "Simulation + ScenarioLogic", [], "box", center=True)
s.text(650, 308, "librobotik-simulation", "note")
s.legend(["yours"])
s.save(f"{A}/hosts-and-plugins.svg")


# ---- group 3 ----


def chain(path, title, desc, heading, items, w=900):
    n = len(items)
    gap = 26
    bw = (w - 64 - gap * (n - 1)) / n
    s = Svg(w, 170, title, desc, heading)
    x = 32
    for i, (t, k) in enumerate(items):
        lines = t.split("\n")
        s.box(round(x), 80, round(bw), 64, lines[0], lines[1:], k, center=True)
        if i < n - 1:
            s.arrow([(round(x + bw), 112), (round(x + bw + gap - 4), 112)])
        x += bw + gap
    s.save(path)


# RL: the loop
s = Svg(900, 260, "The reinforcement learning loop",
        "The policy receives an observation and chooses an action. The simulation applies the action and gives a reward and the next observation.",
        "Learning by trial: observation, action, reward")
s.box(60, 100, 200, 64, "Policy", ["your agent"], "yours", center=True)
s.box(350, 100, 200, 64, "Action", ["numbers"], "box", center=True)
s.box(640, 100, 200, 64, "Simulation", ["RobotIK"], "box", center=True)
s.arrow([(260, 132), (345, 132)]); s.arrow([(550, 132), (635, 132)])
s.arrow([(740, 164), (740, 215), (160, 215), (160, 169)])
s.text(330, 207, "observation + reward", "small")
s.legend(["yours"])
s.save(f"{G}/rl-loop.svg")

# RL: inside the environment
s = Svg(900, 440, "Inside a RobotIK environment",
        "The action vector goes through the ActionAdapter, which turns it into commands for the Mission. The mission runs for one control period. The ObservationBuilder turns sensors and beliefs into the observation vector. The RewardEvaluator gives the reward and Success or Failure.",
        "Inside a RobotIK environment")
s.box(60, 70, 260, 50, "action (vector)", [], "box", center=True)
s.box(580, 70, 260, 50, "observation (vector)", [], "box", center=True)
s.box(60, 160, 260, 70, "ActionAdapter", ["vector → commands"], "yours", center=True)
s.box(580, 160, 260, 70, "ObservationBuilder", ["sensors, beliefs → vector"], "yours", center=True)
s.box(320, 280, 260, 64, "Mission", ["held for control_period"], "box", center=True)
s.box(320, 370, 260, 56, "RewardEvaluator", ["reward, Success / Failure"], "yours", center=True)
s.arrow([(190, 120), (190, 155)])
s.arrow([(190, 230), (190, 312), (315, 312)])
s.arrow([(580, 312), (710, 312), (710, 235)])
s.arrow([(710, 160), (710, 125)])
s.arrow([(450, 344), (450, 365)])
s.legend(["yours"])
s.save(f"{G}/rl-environment.svg")

# Chapter 3: normal, active path through Mission::step and Simulation::settle.
s = Overview(652, "One simulation step",
             "Apply faults and update decisions. Move all robots, refresh the scene, sample sensors and update perception. Run the story, dialog and scenario logic. Check assertions before choosing whether to finish.")
s.center(450, 40, "One simulation step", "heading")
groups = [
    ("Decide", "core", [
        ("Faults", "Change which devices are available"),
        ("Controller", "Run the tree, plan or GRAFCET"),
        ("Scheduler", "Check resources and run the skills")]),
    ("Move and sense", "sim", [
        ("Robots", "Send commands, advance physics, read joints"),
        ("Scene", "Update the poses of robots and objects"),
        ("Sensors", "Read sensors, update grasps and contacts"),
        ("Perception", "Apply simulated observations if configured")]),
    ("Interact", "panel", [
        ("Story and dialog", "Move actors, deliver speech, handle requests"),
        ("Scenario logic", "Act, simulate and observe")]),
    ("Check the run", "sim", [
        ("Assertions", "Evaluate the current measurements"),
        ("End conditions", "If the run ends, evaluate the final assertions")]),
]
y = 68
for i, (title, kind, rows) in enumerate(groups):
    h = len(rows) * 40 + 10
    s.box(24, y, 852, h, kind=kind)
    s.center(134, y + h / 2 + 7, title, "label")
    for j, (name, action) in enumerate(rows):
        s.text(244, y + 31 + 40 * j, name)
        s.text(422, y + 31 + 40 * j, action, "detail")
    y += h
    if i + 1 < len(groups):
        s.arrow([(134, y), (134, y + 24)])
        y += 26
s.save(f"{A}/simulation-step.svg")


# Reference: one seed, many streams
s = Svg(900, 300, "One seed feeds every random draw",
        "The seed of the scenario gives one random stream to the world layout, one to the faults, one to each sensor by its name, and one to the scenario logic.",
        "One seed, one stream per user")
s.box(370, 64, 160, 50, "seed 42", [], "file", center=True)
s.path("M450 114V140M125 140H775M125 140V160M341 140V160M558 140V160M775 140V160", "line")
for x, t, l in [(32, "world", "layout of the props"), (248, "faults", "random faults"), (465, "<sensor>", "one per sensor name"), (682, "scenario logic", "an RL policy…")]:
    s.box(x, 165, 186, 70, t, [l], "box", center=True)
s.text(32, 270, "Same seed, same run.", "note")
s.save(f"{F}/seed-streams.svg")

# Reference: plugin lifecycle
s = Svg(900, 760, "The life of a plugin",
        "The host reads plugin.yaml and checks api_version, packs and dependencies. It loads the library only when a scenario of this plugin is chosen, checks the build id, calls setup with the scenario id, builds the Simulation, starts it, steps it, stops it, and shuts it down.",
        "The life of a plugin, from the host")
st = [
    ("plugin.yaml read", "the host checks api_version, packs, dependencies"),
    ("dlopen(.so)", "only when a scenario of this plugin is chosen"),
    ("build id", "robotik_plugin_build_id must be the text of the host"),
    ("setup(scenario id)", "create the ScenarioLogic (ScenarioPlugin), menus, panels"),
    ("Simulation built", "world + scenario; ScenarioLogic::setup, then reset"),
    ("start", ""),
    ("loop", "Mission::step → act, simulate, observe → Plugin::update(dt)"),
    ("stop", "the simulation still exists"),
    ("shutdown", "the simulation is destroyed: free the scenario logic; the .so can stay loaded"),
]
y = 64
for i, (a, b) in enumerate(st):
    k = "yours" if a.startswith("setup") or a == "loop" else "box"
    s.box(32, y, 836, 56, None, [], k)
    s.text(52, y + 34, a); s.text(250, y + 34, b, "small")
    if i < len(st) - 1:
        s.arrow([(140, y + 56), (140, y + 76)])
    y += 76
s.legend(["yours"])
s.save(f"{F}/plugin-lifecycle.svg")

# Tutorial 07: the names that must match
s = Svg(900, 430, "The names that must match",
        "The target robotik_my_robot of MyRobot.mk builds librobotik_my_robot.so, which is the library.entrypoint of plugin.yaml. The plugin.id of plugin.yaml is the text given to LogicPlugin in Plugin.cpp. The scenario id nod is the same in plugin.yaml and in nod.scenario.yaml.",
        "The same name in two files")
groups = [
    ("librobotik_my_robot.so", [("MyRobot.mk", "TARGETS += robotik_my_robot"), ("plugin.yaml", "library.entrypoint: librobotik_my_robot.so")]),
    ("robotik.my_robot", [("plugin.yaml", "plugin.id: robotik.my_robot"), ("Plugin.cpp", 'LogicPlugin<NodLogic, "robotik.my_robot">')]),
    ("nod", [("plugin.yaml", "scenarios.entries: { id: nod, … }"), ("nod.scenario.yaml", "id: nod")]),
]
y = 64
for name, rows in groups:
    h = 34 * len(rows) + 16
    s.box(32, y, 200, h, None, [], "ok")
    s.text(132, y + h / 2 + 6, name, "small", anchor="middle")
    for j, (f, l) in enumerate(rows):
        ry = y + 8 + j * 34
        k = "yours" if f.endswith(".cpp") else "file"
        s.box(270, ry, 598, 28, None, [], k)
        s.text(282, ry + 20, f, "small"); s.text(440, ry + 20, l, "small")
        s.path(f"M232 {y + h / 2}L265 {ry + 14}", "line")
    y += h + 24
s.legend(["file", "yours"])
s.save(f"{T}/plugin-names.svg")

# Concept 05: how a plan runs
s = Svg(900, 580, "How a plan runs",
        "At the first step, or after a problem, the observers, the facts, the objects and the goal make a PDDL problem; Kairos finds a plan; the plan becomes a behavior tree with one subtree per action. The tree is ticked. A failed skill, an effect seen false, or a goal still false at the end makes the executor wait replan.delay and plan again. The run succeeds when the goal is not false; it fails when replan.max is reached or the problem is not valid.",
        "How a plan runs")
s.box(32, 64, 836, 50, None, [], "box"); s.text(52, 95, "observers (beliefs) + facts + objects + goal  →  problem.pddl")
s.box(32, 130, 836, 50, None, [], "lib"); s.text(52, 161, "Kairos  →  plan")
s.box(32, 196, 836, 70, None, [], "box"); s.text(52, 225, "plan  →  behavior tree, one subtree per action:"); s.text(52, 251, 'the nodes of its binding, then "Check <n>. <action>"', "small")
s.box(32, 282, 836, 50, None, [], "box"); s.text(52, 313, "tick the tree")
for a, b in [(114, 125), (180, 191), (266, 277)]:
    s.arrow([(450, a), (450, b)])
outs = [("a skill fails", "cancel, wait replan.delay, plan again", "fail"),
        ("Check: an effect is false", "cancel, wait replan.delay, plan again", "fail"),
        ("tree done, goal false", "wait replan.delay, plan again", "fail"),
        ("tree done, goal not false", "success", "ok"),
        ("replan.max reached, or no valid problem", "failure", "fail")]
y = 352
for a, b, k in outs:
    s.box(110, y, 758, 30, None, [], k)
    s.text(126, y + 21, a, "small"); s.text(490, y + 21, b, "small")
    y += 38
s.path("M56 332V543", "line")
for i in range(5):
    s.arrow([(56, 367 + i * 38), (106, 367 + i * 38)])
s.path("M868 367H884V20H450V60", "darrow")
s.text(700, 16, "", "small")
s.text(868, 562, "dashed: plan again from the first box", "note", anchor="end")
s.save(f"{C}/plan-run.svg")

# Case studies: chains
chain(f"{K}/fly-brain-chain.svg", "FlyBrain: from the senses to the body",
      "Sensors give an observation; the brain model chooses an action; a controller turns it into commands of the body.",
      "FlyBrain: the brain is the policy",
      [("sensors", "box"), ("observation", "box"), ("brain", "yours"), ("action", "box"), ("controller", "box"), ("body", "box")])
chain(f"{K}/line-follower-chain.svg", "LineFollower: from the camera to the wheels",
      "The camera image goes to perception (AprilTag and line detectors), then to localisation, then to the controller, which drives the differential robot.",
      "LineFollower: from the camera to the wheels",
      [("camera", "box"), ("perception\nAprilTag, line", "yours"), ("localisation", "yours"), ("controller", "yours"), ("differential\nrobot", "box")])
s = Svg(900, 250, "PickAndPlace: the skills in order",
        "Home, Detect, Approach, Reach, Grasp, Approach, Transit to the box, Approach the box, Release, Home.",
        "PickAndPlace: the skills of one pick and place")
names = ["Home", "Detect", "Approach", "Reach", "Grasp", "Approach", "Transit(box)", "Approach(box)", "Release", "Home"]
w = 146
for i, n in enumerate(names):
    # top row left to right, bottom row right to left: the path turns once
    col, y = (i, 80) if i < 5 else (9 - i, 170)
    x = 32 + col * 172
    s.box(x, y, w, 50, n, [], "yours", center=True)
    if i < 4:
        s.arrow([(x + w, y + 25), (x + w + 22, y + 25)])
    elif 4 < i < 9:
        s.arrow([(x, y + 25), (x - 22, y + 25)])
gx = 32 + 4 * 172 + 73
s.arrow([(gx, 130), (gx, 166)])
s.save(f"{K}/pick-and-place-chain.svg")


# ---- group 4 ----

s = Svg(900, 430, "The scene of the tutorial, from above and from the side",
        "Seen from above: the robot base is at the origin, x points forward and y to the left. The red cube is at x = 0.40, y = 0.20 and the box at x = 0.40, y = -0.20, 40 cm apart. Seen from the side: the centre of the cube on the floor is at z = 0.02; in the box, on its 5 mm floor, it is at z = 0.025; the centre of the box is at z = 0.04.",
        "Where the cube and the box are")
# top view: 1 m = 500 px; origin at (110, 230); x to the right, y up
ox, oy, k = 110, 245, 500
s.text(32, 76, "From above", "note")
s.path(f"M{ox} {oy}H{ox + 300}", "arrow"); s.text(ox + 305, oy + 5, "x", "small")
s.path(f"M{ox} {oy}V{oy - 140}", "arrow"); s.text(ox + 10, oy - 132, "y", "small")
s.circle(ox, oy, 16, "#397baf", "#20334b"); s.text(ox - 40, oy + 40, "robot base (0, 0)", "small")
cx, cy = ox + 0.40 * k, oy - 0.20 * k
s.parts.append(f'<rect x="{cx - 10}" y="{cy - 10}" width="20" height="20" fill="#d9363e" stroke="#20334b"/>')
s.text(cx + 18, cy + 5, "red_cube (0.40, 0.20)", "small")
bx, by = ox + 0.40 * k, oy + 0.20 * k
s.parts.append(f'<rect x="{bx - 40}" y="{by - 40}" width="80" height="80" fill="none" stroke="#397baf" stroke-width="3"/>')
s.text(bx + 48, by + 5, "box (0.40, -0.20)", "small")
s.path(f"M{cx} {cy + 14}V{by - 44}", "dashed"); s.text(cx + 10, oy - 8, "0.40 m apart", "note")

# side view: z, 1 m = 1500 px; floor at y=380
fx, fy, kz = 470, 360, 1000
s.text(470, 76, "From the side (z up)", "note")
s.path(f"M{fx} {fy}H{fx + 300}", "line")
s.text(fx, fy + 22, "floor", "note")
# cube on floor
s.parts.append(f'<rect x="{fx + 20}" y="{fy - 0.04 * kz}" width="{0.04 * kz}" height="{0.04 * kz}" fill="#d9363e" stroke="#20334b"/>')
s.circle(fx + 20 + 0.02 * kz, fy - 0.02 * kz, 4, "#fff", "#20334b")
s.text(fx + 10, fy - 0.04 * kz - 12, "z = 0.02", "small")
# box: 0.16 wide, 0.08 high, walls; floor 5 mm
bx0, bw, bh = fx + 110, 0.16 * kz, 0.08 * kz
s.parts.append(f'<path d="M{bx0} {fy - bh}V{fy}H{bx0 + bw}V{fy - bh}" fill="none" stroke="#397baf" stroke-width="4"/>')
s.parts.append(f'<rect x="{bx0}" y="{fy - 0.005 * kz}" width="{bw}" height="{0.005 * kz}" fill="#397baf"/>')
cube_y = fy - 0.005 * kz - 0.04 * kz
s.parts.append(f'<rect x="{bx0 + bw / 2 - 0.02 * kz}" y="{cube_y}" width="{0.04 * kz}" height="{0.04 * kz}" fill="#d9363e" stroke="#20334b"/>')
s.circle(bx0 + bw / 2, fy - 0.025 * kz, 4, "#fff", "#20334b")
s.text(bx0 + bw + 10, fy - 0.025 * kz + 12, "z = 0.025 (cube)", "small")
s.text(bx0 + bw + 10, fy - 0.04 * kz + 1, "z = 0.04 (box)", "small")
s.path(f"M{bx0 + bw + 6} {fy - 0.04 * kz - 4}H{bx0 + bw / 2 + 24}", "dashed")
s.text(bx0 - 10, fy + 22, "5 mm floor", "note")
s.text(32, 410, "A position is the centre of the object. All distances are in metres.", "note")
s.save(f"{R}/doc/tutorials/images/cube-box-scene.svg")


# ---- group 5: joint and linear moves, motor sizing ----

# Concept 08: the joint loop of the track mode
s = Svg(900, 470, "The joint loop of the track mode",
        "The table of the planned move gives the reference position, speed and acceleration of the joint. The proportional and derivative terms push on the errors. The mass matrix times the planned accelerations and the gravity and Coriolis effort are added before any error. The sum is clamped to the effort limit and sent to the motor. The backend measures the position and the speed, the mass matrix and the gravity effort.",
        "One joint in track mode, at each physics step")
s.box(32, 70, 230, 76, "planned move", ["q_ref, v_ref, a_ref"], "box", center=True)
s.box(330, 62, 250, 44, None, [], "box"); s.text(345, 90, "kp × (q_ref − q)")
s.box(330, 116, 250, 44, None, [], "box"); s.text(345, 144, "kd × (v_ref − v)")
s.box(330, 170, 250, 44, None, [], "box"); s.text(345, 198, "M(q) × a_ref")
s.box(330, 224, 250, 44, None, [], "box"); s.text(345, 252, "b(q, v)")
s.text(652, 198, "feedforward", "note"); s.text(652, 252, "gravity, Coriolis", "note")
s.arrow([(262, 92), (325, 84)]); s.arrow([(262, 108), (325, 138)]); s.arrow([(262, 124), (325, 192)])
s.circle(640, 300, 18); s.text(631, 306, "+")
for y in (84, 138, 192, 246):
    s.path(f"M580 {y}H640", "line")
s.arrow([(640, 84), (640, 277)])
s.box(700, 274, 168, 52, "clamp", ["effort limit"], "box", center=True)
s.arrow([(658, 300), (695, 300)])
s.box(700, 370, 168, 64, "motor", ["MuJoCo or a drive"], "lib", center=True)
s.arrow([(784, 326), (784, 365)])
s.box(330, 370, 250, 64, "backend measures", ["q, v, M(q), b(q, v)"], "box", center=True)
s.arrow([(700, 402), (585, 402)])
s.arrow([(330, 402), (300, 402), (300, 140), (325, 140)], "darrow")
s.text(40, 300, "The PD part corrects", "note"); s.text(40, 322, "what the model misses.", "note")
s.text(40, 370, "MujocoOptions::", "note"); s.text(40, 392, "gravity_compensation", "note"); s.text(40, 414, "= false sets b to zero.", "note")
s.save(f"{C}/joint-loop-track.svg")


def double_s(distance, v, a, j, dt=0.001):
    """Samples a rest-to-rest double S profile that reaches v and a."""
    tj = a / j
    ta = v / a + tj
    tv = distance / v - ta
    phases = [(tj, j), (ta - 2 * tj, 0.0), (tj, -j), (tv, 0.0), (tj, -j), (ta - 2 * tj, 0.0), (tj, j)]
    t = p = vel = acc = 0.0
    out = [(0.0, 0.0, 0.0, 0.0, phases[0][1])]
    for length, jerk in phases:
        steps = int(round(length / dt))
        for _ in range(steps):
            acc += jerk * dt; vel += acc * dt; p += vel * dt; t += dt
            out.append((t, p, vel, acc, jerk))
    return out


# Concept 08: a double S profile (joint2 of arm6, estimated limits)
samples = double_s(1.5, 1.8, 4.5, 11.25)
s = Svg(900, 620, "A double S time law",
        "A move of 1.5 rad of joint2 of the arm6 robot, with a speed limit of 1.8 rad/s, an acceleration limit of 4.5 rad/s² and a jerk limit of 11.25 rad/s³. The jerk is a series of steps. The acceleration is a series of ramps: the move is too short for a flat part. The speed is an S that reaches its limit and holds it for a short time. The position goes from 0 to 1.5 rad in 1.63 s.",
        "Position, speed, acceleration and jerk of one move")
total = samples[-1][0]
x0, x1 = 170, 860
rows = [("position", "rad", 1, 1.5, 0.0), ("speed", "rad/s", 2, 1.8, 0.0),
        ("acceleration", "rad/s²", 3, 4.5, -4.5), ("jerk", "rad/s³", 4, 11.25, -11.25)]
for i, (name, unit, col, top, bottom) in enumerate(rows):
    y0, h = 70 + i * 135, 105
    s.text(32, y0 + 48, name); s.text(32, y0 + 70, unit, "small")
    zero = y0 + h * top / (top - bottom)
    s.path(f"M{x0} {zero:.1f}H{x1}", "dashed")
    s.path(f"M{x0} {y0}V{y0 + h}", "line")
    s.text(x0 - 8, y0 + 12, f"{top:g}", "small", "end")
    if bottom < 0:
        s.text(x0 - 8, y0 + h, f"{bottom:g}", "small", "end")
    pts = []
    for k in range(0, len(samples), 8):
        t, *values = samples[k]
        value = values[col - 1]
        pts.append(f"{x0 + (x1 - x0) * t / total:.1f} {y0 + h * (top - value) / (top - bottom):.1f}")
    s.path("M" + " L".join(pts), "line")
s.text(x0, 610, "0 s", "small"); s.text(x1, 610, f"{total:.2f} s", "small", "end")
s.text(400, 610, "speed limit reached, then held", "note")
s.save(f"{C}/double-s-profile.svg")

# Guide: torque of joint2 over one cycle, against the motor ratings
phases = [("accelerate", 0.4, 50.2), ("cruise", 0.6, 38.6), ("brake", 0.4, 26.9), ("hold", 2.6, 38.6)]
s = Svg(900, 430, "The torque of a joint over one cycle",
        "An illustration, not a real move: joint2 of the arm6 robot, arm kept horizontal, with a payload of 1 kg. The torque is 50.2 N·m while it accelerates for 0.4 s, 38.6 N·m while it cruises for 0.6 s, 26.9 N·m while it brakes for 0.4 s and 38.6 N·m while it holds for 2.6 s. The root mean square over the cycle is 38.9 N·m. The motor must give the peak torque for a short time and the root mean square torque all the time.",
        "Peak torque and RMS torque of a cycle")
x0, y0, h, kx, top = 110, 80, 280, 750 / 4.0, 60.0
s.path(f"M{x0} {y0}V{y0 + h}H{x0 + 760}", "line")
for value in (0, 15, 30, 45, 60):
    y = y0 + h * (1 - value / top)
    s.text(x0 - 10, y + 5, str(value), "small", "end")
s.text(32, 60, "N·m at the joint", "note")
t = 0.0
for name, length, torque in phases:
    y = y0 + h * (1 - torque / top)
    s.parts.append(f'<rect x="{x0 + kx * t:.1f}" y="{y:.1f}" width="{kx * length:.1f}" height="{y0 + h - y:.1f}" class="box"/>')
    s.text(x0 + kx * (t + length / 2), y - 8, f"{torque:g}", "small", "middle")
    s.text(x0 + kx * (t + length / 2), y0 + h + 22, name, "small", "middle")
    t += length
rms = y0 + h * (1 - 38.9 / top)
s.path(f"M{x0} {rms:.1f}H{x0 + 760}", "dashed")
s.text(x0 + 560, rms - 8, "RMS = 38.9 N·m", "small")
s.text(x0, y0 + h + 50, "0 s", "small"); s.text(x0 + 750, y0 + h + 50, "4 s", "small", "end")
s.save(f"{G}/joint-torque-cycle.svg")

# Concept 08: two straight lines blended by an arc (same geometry as
# planLinearMove: an arc tangent to the motion, then a line to the goal)
import math  # noqa: E402

s = Svg(900, 560, "Two straight lines blended by an arc",
        "The tool goes along the first line toward the corner A. It enters the zone of A, a circle of 30 mm, at the point P, still moving. The second line starts there: an arc of a circle tangent to the motion of the tool turns it, then a straight line goes to the goal B. The tool does not stop and does not pass through A.",
        "Line, arc, line: the tool does not stop at the corner")
k, ox, oy = 3.0, 70, 440          # px per mm, origin of the drawing
def px(x, y):
    return ox + k * x, oy - k * y
start, corner, goal, zone = (0.0, 0.0), (100.0, 0.0), (100.0, 100.0), 30.0
p0, radius = (corner[0] - zone, 0.0), 20.0
cx, cy = p0[0], p0[1] + radius                     # centre: to the left of +x
g1, g2 = -(goal[1] - cy), goal[0] - cx            # goal in (e1 = -n, e2 = d)
far, phi = math.hypot(g1, g2), math.atan2(g2, g1)
angle = min(a % (2 * math.pi) for a in (phi - math.acos(radius / far), phi + math.acos(radius / far))
            if (g1 - radius * math.cos(a)) * -math.sin(a) + (g2 - radius * math.sin(a)) * math.cos(a) > 0)
arc = [(cx + radius * math.sin(t), cy - radius * math.cos(t)) for t in [angle * i / 40 for i in range(41)]]
end = arc[-1]
x, y = px(*corner)
s.parts.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{k * zone:.1f}" class="future"/>')
s.path("M{:.1f} {:.1f}L{:.1f} {:.1f}".format(*px(*start), *px(*corner)), "dashed")
s.path("M{:.1f} {:.1f}L{:.1f} {:.1f}".format(*px(*corner), *px(*goal)), "dashed")
s.path("M{:.1f} {:.1f}L{:.1f} {:.1f}".format(*px(*start), *px(*p0)), "line")
s.path("M" + " L".join("{:.1f} {:.1f}".format(*px(*q)) for q in arc), "line")
s.arrow([px(*end), px(*goal)])
for name, q, dx, dy in (("A (corner)", corner, 12, 22), ("B (goal)", goal, 12, 0), ("P", p0, -8, 26), ("start", start, -10, 26)):
    x, y = px(*q)
    s.circle(x, y, 5)
    s.text(x + dx, y + dy, name, "small")
s.text(px(*corner)[0] + 70, px(*corner)[1] + 80, "zone of A (30 mm)", "note")
s.text(px(*end)[0] - 130, px(*end)[1] - 4, "end of the arc", "note")
s.text(ox, 80, "first line, then the arc tangent to it, then a line to B", "note")
s.text(ox, 104, "dashed: the two lines with an exact stop at A", "note")
s.save(f"{C}/line-blend-arc.svg")

# Guide: gravity torque of a horizontal arm
s = Svg(900, 400, "The torque of gravity on a joint",
        "An arm stretched horizontally from the axis of joint2. Each body has its weight at its centre of mass: the upper arm at the distance d1, the forearm at d2, the payload at L. The torque on the joint is the sum of each weight times its horizontal distance to the axis.",
        "Gravity torque: weight times horizontal distance")
ax, ay = 120, 170
s.path(f"M{ax} {ay}H{ax + 640}", "line")
s.parts.append(f'<rect x="{ax}" y="{ay - 14}" width="330" height="28" class="lib"/>')
s.parts.append(f'<rect x="{ax + 330}" y="{ay - 11}" width="300" height="22" class="lib"/>')
s.circle(ax, ay, 18)
s.text(ax, ay - 30, "joint2 axis", "small", "middle")
for x, name in ((ax + 160, "m1 g"), (ax + 480, "m2 g"), (ax + 650, "mp g")):
    s.circle(x, ay, 6, fill="#20334b")
    s.arrow([(x, ay + 10), (x, ay + 80)])
    s.text(x + 8, ay + 70, name, "small")
s.parts.append(f'<rect x="{ax + 630}" y="{ay - 25}" width="40" height="50" class="yours"/>')
s.text(ax + 650, ay - 35, "payload", "small", "middle")
for x, y, name in ((ax + 160, 290, "d1"), (ax + 480, 320, "d2"), (ax + 650, 350, "L")):
    s.path(f"M{ax} {y}H{x}", "dashed")
    s.path(f"M{x} {y - 8}V{y + 8}", "line")
    s.text(ax + (x - ax) / 2, y - 6, name, "small", "middle")
s.path(f"M{ax} 255V360", "line")
s.save(f"{G}/arm-gravity-torque.svg")

# Guide: motor, gearbox, joint
s = Svg(900, 290, "A motor drives a joint through a gearbox",
        "The motor turns N times faster than the joint. The joint receives the motor torque times N and the efficiency. Seen from the joint, the rotor of the motor is N squared times heavier.",
        "What a gearbox of ratio N changes")
s.box(40, 90, 220, 100, "motor", ["speed N·ω", "torque τ / (N·η)", "rotor J_rotor"], "box")
s.box(340, 90, 220, 100, "gearbox", ["ratio N", "efficiency η"], "lib", center=True)
s.box(640, 90, 220, 100, "joint and arm", ["speed ω", "torque τ", "inertia J"], "yours")
s.arrow([(260, 140), (340, 140)])
s.arrow([(560, 140), (640, 140)])
s.text(450, 235, "rotor seen from the joint: N² · J_rotor", "note", "middle")
s.save(f"{G}/motor-gearbox-joint.svg")

# Guide: torque-speed zones of a motor
s = Svg(900, 450, "The torque and speed zones of a servo motor",
        "Motor B of the example. Below its continuous torque of 1.27 N·m, the motor can work all the time. Up to its peak torque of 3.82 N·m, it can work for a short time only. The RMS torque of the cycle, 0.56 N·m, sits in the continuous zone; the peak of the cycle, 0.73 N·m at 180 rad/s, too.",
        "Continuous zone and peak zone of motor B")
x0, y0, h, w, tmax, vmax = 110, 95, 280, 700, 4.0, 350.0
X = lambda v: x0 + w * v / vmax
Y = lambda t: y0 + h * (1 - t / tmax)
s.parts.append(f'<rect x="{x0}" y="{Y(3.82):.1f}" width="{X(314) - x0:.1f}" height="{Y(1.27) - Y(3.82):.1f}" class="future"/>')
s.parts.append(f'<rect x="{x0}" y="{Y(1.27):.1f}" width="{X(314) - x0:.1f}" height="{y0 + h - Y(1.27):.1f}" class="ok"/>')
s.path(f"M{x0} {y0}V{y0 + h}H{x0 + w}", "line")
for t in (0, 1, 2, 3, 4):
    s.text(x0 - 10, Y(t) + 5, str(t), "small", "end")
for v in (0, 100, 200, 314):
    s.text(X(v), y0 + h + 22, str(v), "small", "middle")
s.text(32, 75, "torque of the motor, N·m", "note")
s.text(x0 + w, y0 + h + 50, "speed of the motor, rad/s", "note", "end")
s.text(X(157), Y(2.6), "peak zone: a short time only", "small", "middle")
s.text(X(260), Y(0.2), "continuous zone", "small", "middle")
s.circle(X(180), Y(0.73), 6, fill="#b5345a")
s.text(X(180) + 12, Y(0.73) - 6, "peak of the cycle 0.73", "small")
s.path(f"M{x0} {Y(0.56):.1f}H{X(314):.1f}", "dashed")
s.text(X(20), Y(0.56) - 6, "RMS 0.56", "small")
s.save(f"{G}/motor-torque-speed.svg")

# Guide step 2: parallel axis theorem
s = Svg(900, 250, "The inertia a joint sees",
        "A body at the perpendicular distance r from the axis of the joint. The joint sees the inertia of the body about a parallel axis through its centre of mass, J_i, plus its mass times r squared.",
        None)
ax, ay, bx = 180, 130, 600
s.circle(ax, ay, 18)
s.text(ax, ay - 36, "axis of the joint", "small", "middle")
s.parts.append(f'<ellipse cx="{bx}" cy="{ay}" rx="110" ry="60" class="lib"/>')
s.circle(bx, ay, 6, fill="#20334b")
s.text(bx, ay - 74, "body i, mass m_i", "small", "middle")
s.path(f"M{bx} {ay - 40}V{ay + 40}", "dashed")
s.text(bx, ay + 82, "J_i: about the parallel axis through the centre of mass", "small", "middle")
s.path(f"M{ax + 18} {ay}H{bx - 6}", "dashed")
s.text((ax + bx) / 2, ay - 8, "r (perpendicular distance)", "small", "middle")
s.save(f"{G}/parallel-axis-inertia.svg")

# Guide step 3: speed and acceleration of the example move
v, a, j, D = 1.8, 4.5, 11.25, 1.5
tr = a / j; tv = v / a + a / j; tc = D / v - tv; Tm = 2 * tv + tc
def acc(t):
    if t < tr: return j * t
    if t < tv: return a - j * (t - tr)
    if t < tv + tc: return 0.0
    return -acc(t - tv - tc)
ts = [i * Tm / 400 for i in range(401)]
sp, vel = [], 0.0
for k, t in enumerate(ts):
    if k: vel += acc(t) * (Tm / 400)
    sp.append(vel)
s = Svg(900, 470, "Speed and acceleration of the move of joint2",
        "A move of 1.5 rad under the limits 1.8 rad/s, 4.5 rad/s² and 11.25 rad/s³. The acceleration rises to 4.5 in 0.4 s then falls to zero in 0.4 s: the joint reaches 1.8 rad/s at 0.8 s. It cruises for 0.03 s, then brakes the same way. The move lasts 1.63 s.",
        "The example move: 0.8 s to reach the speed, 1.63 s in all")
x0, w = 110, 720
X = lambda t: x0 + w * t / 1.7
def curve(vals, y0, h, top, cls, zero):
    s.path("M" + " L".join(f"{X(t):.1f} {zero - h * v_ / top:.1f}" for t, v_ in zip(ts, vals)), cls)
for y0, h, top, label, vals, zero in ((70, 160, 2.0, "speed, rad/s", sp, 230), (270, 160, 10.0, "acceleration, rad/s²", [acc(t) for t in ts], 350)):
    s.path(f"M{x0} {y0}V{y0 + h}M{x0} {zero}H{x0 + w}", "line")
    s.text(x0 + 8, y0 + 4, label, "note")
    curve(vals, y0, h, top, "line", zero)
s.path(f"M{X(tv):.1f} 70V430", "dashed")
s.text(X(tv) + 6, 200, "1.8 rad/s at 0.8 s", "small")
s.path(f"M{X(Tm):.1f} 70V430", "dashed")
s.text(X(Tm) - 6, 200, "end 1.63 s", "small", "end")
s.text(X(0.4), 300, "4.5", "small", "middle")
s.save(f"{G}/joint-move-profile.svg")

# Guide step 4: parts of the peak torque
s = Svg(900, 400, "The parts of the torque of joint2",
        "Arm horizontal with a payload of 1 kg. Gravity needs 38.6 N·m. When the joint accelerates upward, inertia times acceleration adds 11.7 N·m: 50.2 N·m. When it brakes, the same 11.7 N·m is removed: 26.9 N·m.",
        "Gravity plus or minus inertia times acceleration")
y0, h, top = 100, 250, 60.0
Y = lambda t: y0 + h * (1 - t / top)
s.path(f"M110 {y0}V{y0 + h}H800", "line")
for t in (0, 20, 40, 60):
    s.text(100, Y(t) + 5, str(t), "small", "end")
s.text(32, 75, "N·m at the joint", "note")
def bar(x, lo, hi, cls, label):
    s.parts.append(f'<rect x="{x}" y="{Y(hi):.1f}" width="140" height="{Y(lo) - Y(hi):.1f}" class="{cls}"/>')
    s.text(x + 70, (Y(lo) + Y(hi)) / 2 + 5, label, "small", "middle")
for x, name, total in ((170, "hold", 38.56), (400, "accelerate up", 50.22), (630, "brake", 26.89)):
    bar(x, 0, min(total, 38.56), "box", "gravity 38.6" if total >= 38.56 else "")
    s.text(x + 70, y0 + h + 24, name, "small", "middle")
    s.text(x + 70, Y(total) - 8, f"{total:.1f}", "small", "middle")
bar(400, 38.56, 50.22, "yours", "J·a 11.7")
s.parts.append(f'<rect x="630" y="{Y(38.56):.1f}" width="140" height="{Y(26.89) - Y(38.56):.1f}" class="future"/>')
s.text(700, (Y(26.89) + Y(38.56)) / 2 + 5, "− J·a", "small", "middle")
s.text(700, Y(13), "gravity", "small", "middle")
s.save(f"{G}/joint-torque-parts.svg")

# Guide step 6: motor A and motor B against the rules
s = Svg(900, 380, "Motor A and motor B against the sizing rules",
        "Continuous margin: motor A 1.15, motor B 2.3; the rule asks 1.5 to 2. Inertia ratio: motor A 15, motor B 7.6; the rule asks below about 10. Motor A fails both rules, motor B passes both.",
        "Which motor passes the two rules")
def panel(x0, title, vals, limit, top, ok_below, rule):
    y0, h = 90, 210
    Y = lambda t: y0 + h * (1 - t / top)
    s.text(x0 + 160, 70, title, "small", "middle")
    s.path(f"M{x0} {y0}V{y0 + h}H{x0 + 320}", "line")
    for i, (name, v_) in enumerate(vals):
        good = (v_ < limit) if ok_below else (v_ >= limit)
        x = x0 + 40 + i * 150
        s.parts.append(f'<rect x="{x}" y="{Y(v_):.1f}" width="100" height="{Y(0) - Y(v_):.1f}" class="{"ok" if good else "fail"}"/>')
        s.text(x + 50, Y(v_) - 8, f"{v_:g}", "small", "middle")
        s.text(x + 50, y0 + h + 24, name, "small", "middle")
    s.path(f"M{x0} {Y(limit):.1f}H{x0 + 320}", "dashed")
    s.text(x0 + 320, Y(limit) - 6, rule, "small", "end")
panel(80, "continuous margin", (("motor A", 1.15), ("motor B", 2.3)), 1.5, 3.0, False, "≥ 1.5")
panel(500, "inertia ratio", (("motor A", 15), ("motor B", 7.6)), 10, 20.0, True, "≤ 10")
s.save(f"{G}/motor-choice.svg")

# Guide step 5: RMS of a torque that changes all the time
J2, tg = 2.592, 38.56
ts5 = [i * 4.0 / 800 for i in range(801)]
tau = [tg + J2 * (acc(t) if t <= Tm else 0.0) for t in ts5]
rms5 = (sum(x * x for x in tau) / len(tau)) ** 0.5
s = Svg(900, 440, "The RMS of a torque that changes all the time",
        f"The torque of joint2 over a cycle of 4 s: the move of step 3 from 0 to 1.63 s, then a hold. The torque rises above gravity while the joint accelerates and falls below it while the joint brakes. The RMS is the square root of the mean of the squared torque: {rms5:.1f} N·m.",
        "RMS of the torque over one cycle")
x0, y0, h, w, top = 110, 100, 260, 750, 60.0
X = lambda t: x0 + w * t / 4.0
Y = lambda v_: y0 + h * (1 - v_ / top)
s.path(f"M{x0} {y0}V{y0 + h}H{x0 + w + 10}", "line")
for v_ in (0, 20, 40, 60):
    s.text(x0 - 10, Y(v_) + 5, str(v_), "small", "end")
s.text(32, 80, "N·m at the joint", "note")
s.path("M" + " L".join(f"{X(t):.1f} {Y(v_):.1f}" for t, v_ in zip(ts5, tau)), "line")
s.path(f"M{x0} {Y(rms5):.1f}H{x0 + w}", "dashed")
s.text(X(3.2), Y(rms5) - 10, f"RMS = {rms5:.1f} N·m", "small", "middle")
s.text(X(0.4), Y(50.5) - 10, "accelerate", "small", "middle")
s.text(X(1.45), Y(26.5) + 22, "brake", "small", "middle")
s.text(X(2.8), Y(tg) + 22, "hold", "small", "middle")
for t in (0, 1, 2, 3, 4):
    s.text(X(t), y0 + h + 22, f"{t} s", "small", "middle")
s.save(f"{G}/joint-torque-rms.svg")

# Guide step 7: where each value goes, then what to read
s = Svg(900, 470, "Give the sizing to RobotIK and check it",
        "Four values go in four places: the speed and effort limits in the URDF, the acceleration and jerk in the world file, the rotor inertia in MujocoOptions armature, the payload as an entity with a mass in the world file. The scenario runs. Then read three results: the tracking error metric, the Joint plots panel with the effort, and the CSV for the RMS torque.",
        "From the sizing to a checked run")
s.box(30, 70, 195, 90, "URDF", ["velocity, effort"], "file")
s.box(245, 70, 195, 90, "world file", ["acceleration, jerk"], "file")
s.box(460, 70, 195, 90, "MujocoOptions", ["armature N²·J_rotor"], "yours")
s.box(675, 70, 195, 90, "world file", ["payload mass"], "file")
for x in (127, 342, 557, 772):
    s.arrow([(x, 160), (x, 205), (450, 205), (450, 232)])
s.box(330, 235, 240, 70, "run the scenario", [], "box", center=True)
s.box(30, 360, 260, 80, "metric", ["max_tracking_error"], "ok")
s.box(320, 360, 260, 80, "Joint plots panel", ["effort inside the limits"], "ok")
s.box(610, 360, 260, 80, "CSV", ["RMS of <joint>.effort"], "ok")
for x in (160, 450, 740):
    s.arrow([(450, 305), (450, 330), (x, 330), (x, 358)])
s.save(f"{G}/sizing-to-robotik.svg")

# ---- group 6: perceiving people (concept 10) ----

# Concept 10: the distance from the height of the box (pinhole camera)
s = Svg(900, 360, "How far is a person",
        "A side view of a camera. The person of height H, at distance d, is seen h pixels tall on the image, at the focal length f. The distance is f times H divided by h. Near the robot, the depth image gives the distance; beyond 5 m its error grows and the height of the box is used too.",
        "How far: the depth, then the height of the box")
cx, cy, fx, px_, top, feet = 120, 200, 270, 720, 112, 288
s.box(70, 178, 50, 44, kind="box")
s.circle(cx, cy, 5, fill="#20334b")
s.text(95, 250, "camera", "small", "middle")
s.path(f"M{fx} 130V270", "line")
s.text(fx, 122, "image", "small", "middle")
s.path(f"M{cx} {cy}L{px_} {top}M{cx} {cy}L{px_} {feet}", "dashed")
y_head = cy + (top - cy) * (fx - cx) / (px_ - cx)
y_feet = cy + (feet - cy) * (fx - cx) / (px_ - cx)
s.parts.append(f'<path d="M{fx} {y_head:.1f}V{y_feet:.1f}" fill="none" stroke="#c98a1b" stroke-width="5"/>')
s.text(fx + 12, cy + 6, "h pixels", "small")
s.circle(px_, top + 14, 13, fill="#fff7e6", stroke="#c98a1b")
s.path(f"M{px_} {top + 27}V{feet - 70}M{px_ - 30} {top + 60}H{px_ + 30}M{px_} {feet - 70}L{px_ - 22} {feet}M{px_} {feet - 70}L{px_ + 22} {feet}", "line")
s.path(f"M{px_ + 60} {top}V{feet}", "line")
s.text(px_ + 70, cy + 6, "H = 1.7 m", "small")
s.arrow([(cx, 318), (px_ - 4, 318)])
s.text((cx + px_) / 2, 310, "d = f · H / h", anchor="middle")
s.path(f"M{cx} 262H{fx}", "line")
s.text((cx + fx) / 2, 282, "f (pixels)", "small", "middle")
s.text(330, 80, "Under 5 m: the depth image. Beyond: the height of the box too.", "note")
s.save(f"{C}/person-distance.svg")

# Concept 10: the life of a track
s = Svg(900, 330, "The life of a track",
        "A sure box that matches no track starts a new track, without an id. After three matches, the track is confirmed and gets its id, person_7. Each image, a sure or an unsure box within 1 m keeps it alive. A track without a match for one second is dropped, and its id is never used again. An unsure box never starts a track.",
        "The tracker: from a box to a person")
s.box(24, 110, 180, 76, "Sure box", ["matches no track"], "box", center=True)
s.box(250, 110, 180, 76, "New track", ["no id yet"], "box", center=True)
s.box(476, 110, 180, 76, "Confirmed", ["person_7"], "ok", center=True)
s.box(702, 110, 174, 76, "Dropped", ["id never used again"], "fail", center=True)
s.arrow([(204, 148), (246, 148)])
s.arrow([(430, 148), (472, 148)])
s.text(451, 100, "3 matches", "small", "middle")
s.arrow([(656, 148), (698, 148)])
s.text(679, 84, "no match", "small", "middle")
s.text(679, 100, "for 1 s", "small", "middle")
s.path("M530 186V226H602V190", "arrow")
s.text(566, 250, "a sure or an unsure box within 1 m: still alive", "small", "middle")
s.text(32, 300, "An unsure box (score 0.1 to 0.5) keeps a confirmed track alive. It never starts a track.", "note")
s.save(f"{C}/person-track.svg")

# Concept 10: who it is, from the face
s = Svg(900, 360, "Who it is: the face",
        "The box of a track gives the upper part of the body. YuNet finds the face and five points. The face is turned and scaled into a square of 112 pixels. SFace turns the square into 128 numbers, the embedding. The cosine with the embedding of each known person decides: above 0.363 it is the same person and the old id comes back; else a new identity starts.",
        "Who it is: from a face to an identity")
steps = [("Box of a track", ["upper half"]), ("YuNet", ["face, 5 points"]),
         ("Aligned face", ["square of 112 px"]), ("SFace", ["128 numbers"])]
for i, (title, lines) in enumerate(steps):
    x = 24 + 222 * i
    s.box(x, 80, 186, 76, title, lines, "yours" if title in ("YuNet", "SFace") else "box", center=True)
    if i < 3:
        s.arrow([(x + 186, 118), (x + 218, 118)])
s.arrow([(783, 156), (783, 180), (450, 180), (450, 196)])
s.box(300, 198, 300, 60, "Cosine with each known face", [], "box", center=True)
s.arrow([(380, 258), (380, 278), (200, 278), (200, 290)])
s.arrow([(520, 258), (520, 278), (700, 278), (700, 290)])
s.box(60, 292, 280, 52, "above 0.363: the old id", [], "ok", center=True)
s.box(560, 292, 280, 52, "else: a new identity", [], "box", center=True)
s.legend(["yours", "box"])
s.save(f"{C}/person-face.svg")

# Concept 10: the approach speed
s = Svg(900, 320, "The approach speed",
        "A top view. The tracker gives the speed v of the person. The part of v on the line from the person to the robot is the approach speed: positive when the person comes nearer, negative when it goes away, zero when it passes by.",
        "Who comes: the speed toward the robot")
s.box(60, 150, 120, 56, "robot", [], "box", center=True)
s.circle(640, 178, 14, fill="#fff7e6", stroke="#c98a1b")
s.text(664, 184, "person", "small")
s.path("M180 178H624", "dashed")
s.parts.append('<path d="M626 168L496 88" fill="none" stroke="#20334b" stroke-width="3" marker-end="url(#arrow)"/>')
s.text(560, 96, "v", anchor="end")
s.parts.append('<path d="M624 178H500" fill="none" stroke="#c98a1b" stroke-width="5" marker-end="url(#arrow)"/>')
s.path("M496 88V172", "dashed")
s.text(562, 214, "approach speed", "small", "middle")
s.text(32, 270, "(approaching p): the approach speed is 0.25 m/s or more, and the person is nearer than 5 m.", "note")
s.save(f"{C}/approach-speed.svg")


# doc/README.md, "Read the diagrams": one small swatch per colour of the
# legend, with the fill and the border that the diagrams use.
SWATCHES = {
    "orange": ("#fff6e6", "#cb811a", ""),
    "violet": ("#f4f0fb", "#7d5bb5", ""),
    "green": ("#e4f8ed", "#168659", ""),
    "blue": ("#eff7ff", "#237bca", ""),
    "grey": ("#f1f3f5", "#7d8a96", ""),
    "white": ("#ffffff", "#6684a3", ""),
    "dashed": ("#ffffff", "#6684a3", ' stroke-dasharray="5 4"'),
    "red": ("#fff0ef", "#c55748", ""),
    "light-green": ("#e9f5ec", "#3d8b57", ""),
}
for name, (fill, stroke, dash) in SWATCHES.items():
    with open(f"{R}/doc/images/colours/{name}.svg", "w") as f:
        f.write('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 40 20" width="40" height="20" role="img">\n'
                '<!-- SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial -->\n'
                f'<title>{name}</title>\n'
                f'<rect x="1.5" y="1.5" width="37" height="17" rx="4" fill="{fill}" stroke="{stroke}" stroke-width="2.5"{dash}/>\n'
                '</svg>\n')

# Shared demo code. Keep the 640 x 480 example to scale.
def demo_inputs():
    s = Svg(900, 372, "What reaches each ONNX model",
            "A camera frame occupies the top 312 rows of the input. "
            "Walking observations enter a history in reverse time order.")
    s.text(26, 36, "Vision  /  one camera frame", "heading")
    s.text(468, 36, "Walking  /  one policy update", "heading")
    s.path("M 443 22 V 350", "line")
    s.box(27, 71, 208, 208, kind="lib")
    s.box(27, 71, 208, 156, kind="box")
    s.text(131, 115, "416 × 312", anchor="middle")
    s.box(88, 130, 53, 65, kind="yours")
    s.text(114, 168, "cup", "small", "middle")
    s.path("M 142 163 H 251", "line")
    s.text(264, 158, "Box coordinates", "small")
    s.text(264, 180, "divide by 0.65", "small")
    s.text(131, 259, "104 rows of padding", "small", "middle")
    s.text(27, 322, "640 × 480 scaled by 0.65")
    s.text(27, 347, "No offset at the top or left.", "small")
    s.text(468, 78, "History for three samples", "small")
    for i, t in enumerate(("now", "one ago", "two ago")):
        s.box(468 + i * 139, 94, 125, 62, t, ["102 values"],
              "ok" if not i else "box", True)
    s.path("M 669 157 V 196")
    s.box(555, 198, 228, 62, "Walking policy", ["31 joint actions"], "file", True)
    s.path("M 669 262 V 299")
    s.text(669, 322, "Scale and add rest angles", anchor="middle")
    s.text(669, 347, "Send one target per joint.", "small", "middle")
    s.save(f"{R}/demos/common/inputs.svg")


demo_inputs()
