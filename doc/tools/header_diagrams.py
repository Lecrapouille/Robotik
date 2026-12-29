# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
"""Draw the UML figures of the README.md files of include/RobotIK/, and of the
folders of the code: src/, apps/, extensions/, bindings/c/.

Each folder of the public headers has a README.md that shows one figure,
include/RobotIK/<folder>/architecture.svg. A folder of folders shows a UML
package diagram (the folders and which one uses which); a folder of headers
shows a UML class diagram (the main classes, what owns what, what derives
from what). The figures use the style of diagrams.py (svgkit.py).

    python3 doc/tools/header_diagrams.py
"""
import pathlib
from svgkit import Svg, KIND_LEGEND

PROJECT = pathlib.Path(__file__).resolve().parents[2]
ROOT = PROJECT / "include" / "RobotIK"

UML_DEFS = """<marker id="tri" viewBox="0 0 14 14" refX="13" refY="7" markerWidth="14" markerHeight="14" markerUnits="userSpaceOnUse" orient="auto"><path d="M1 1 13 7 1 13Z" fill="#fff" stroke="#52657a" stroke-width="1.6"/></marker>
<marker id="open" viewBox="0 0 14 14" refX="13" refY="7" markerWidth="13" markerHeight="13" markerUnits="userSpaceOnUse" orient="auto"><path d="M1 1 13 7 1 13" fill="none" stroke="#52657a" stroke-width="1.8"/></marker>
<marker id="diam" viewBox="0 0 18 12" refX="1" refY="6" markerWidth="18" markerHeight="12" markerUnits="userSpaceOnUse" orient="auto"><path d="M1 6 9 1 17 6 9 11Z" fill="#52657a" stroke="#52657a" stroke-width="1.4"/></marker>
<marker id="odiam" viewBox="0 0 18 12" refX="1" refY="6" markerWidth="18" markerHeight="12" markerUnits="userSpaceOnUse" orient="auto"><path d="M1 6 9 1 17 6 9 11Z" fill="#fff" stroke="#52657a" stroke-width="1.4"/></marker>
"""

UML_STYLE = """.uml {fill: none; stroke: #52657a; stroke-width: 1.8;}
.umld {fill: none; stroke: #52657a; stroke-width: 1.8; stroke-dasharray: 7 5;}
.sep {stroke-width: 1.4;}
.name {font-weight: bold;}
.abstract {font-weight: bold; font-style: italic;}
.member {font-family: 'DejaVu Sans Mono', monospace; font-size: 14px;}
.lbl {font-size: 14px; fill: #52657a; paint-order: stroke; stroke: #f5f8fc; stroke-width: 5px; stroke-linejoin: round;}
"""

# Edge kinds of UML: line style, marker at the start, marker at the end, legend.
EDGES = {
    "inherit": ("uml", None, "tri", "derives from (generalization)"),
    "realize": ("umld", None, "tri", "implements (realization)"),
    "compose": ("uml", "diam", None, "owns, same lifetime (composition)"),
    "aggregate": ("uml", "odiam", None, "holds, shared (aggregation)"),
    "assoc": ("uml", None, "open", "knows, calls (association)"),
    "use": ("umld", None, "open", "uses (dependency)"),
}

TITLE_PX, SMALL_PX, MONO_PX = 10.4, 8.0, 8.6


class C:
    """A UML class (or struct, interface, free functions, file, library)."""

    def __init__(self, name, members=(), kind="box", stereo=None, abstract=False, id=None, minw=0):
        self.name, self.members, self.kind = name, list(members), kind
        self.stereo, self.abstract, self.id = stereo, abstract, id or name
        self.package = False
        self.w = max(minw, len(name) * TITLE_PX + 36,
                     (len(stereo) + 2) * SMALL_PX + 36 if stereo else 0,
                     max((len(m) * MONO_PX + 28 for m in self.members), default=0))
        self.top = 52 if stereo else 36
        self.h = self.top + (12 + 20 * len(self.members) if self.members else 0)


class P(C):
    """A UML package: a folder of headers, with the names it holds."""

    def __init__(self, name, lines=(), kind="box", id=None, minw=0):
        super().__init__(name, (), kind, None, False, id, minw)
        self.package, self.lines = True, list(lines)
        self.tab = len(name) * TITLE_PX + 28
        self.w = max(minw, self.tab + 40, max((len(l) * SMALL_PX + 32 for l in self.lines), default=0))
        self.h = 26 + 18 + 20 * max(1, len(self.lines))


class Uml(Svg):
    root = ROOT  # The folder that the names of the figures start from.

    def __init__(self, folder, heading, desc):
        super().__init__(900, 400, heading, desc, heading)
        self.folder, self.rows, self.edges, self.nodes = folder, [], [], {}
        self.entries = {}

    def entry(self, node, symbol, header):
        """Mark where to start and name the public header relative to this folder."""
        if node not in self.nodes or not (self.root / self.folder / header).is_file():
            raise ValueError(f"{self.folder}: unknown entry {node} or header {header}")
        self.entries[node] = (symbol, header)
        self.desc += f" Entry point: {symbol} in {header}."

    def draw_entries(self):
        for i, (symbol, header) in enumerate(self.entries.values()):
            y = 60 + 40 * i
            self.parts.append(f'<rect x="32" y="{y}" width="{self.w - 64}" height="36" '
                              'rx="5" fill="#e0f2ef"/>')
            self.text(46, y + 23, "Entry point", "entry-title")
            self.text(166, y + 23, symbol, "member")
            self.text(self.w - 46, y + 23, header, "small", "end")

    def row(self, *nodes, gap=56):
        self.rows.append((list(nodes), gap))
        for n in nodes:
            self.nodes[n.id] = n

    def link(self, a, b, kind, label=None):
        self.edges.append((a, b, kind, label))

    # ---- layout and drawing ----
    def layout(self):
        # A labelled edge between two neighbours of a row widens their gap.
        need = {}
        for ea, eb, _, label in self.edges:
            if label:
                need[frozenset((ea, eb))] = len(label) * 7.6 + 34
        gaps = []
        for ns, g in self.rows:
            gaps.append([max(g, need.get(frozenset((l.id, r.id)), 0)) for l, r in zip(ns, ns[1:])])
        widths = [sum(n.w for n in ns) + sum(gs) for (ns, _), gs in zip(self.rows, gaps)]
        kinds = {n.kind for n in self.nodes.values()}
        legend = sum(36 + 8.2 * len(KIND_LEGEND[k]) for k in kinds)
        self.w = int(max(900, max(widths) + 64, len(self.heading) * 13.8 + legend + 80))
        y = 78 + 40 * len(self.entries)
        self.row_bottom, self.gaps, self.labels = [], {}, []
        for (ns, _), gs, wd in zip(self.rows, gaps, widths):
            x = (self.w - wd) / 2
            for n, g in zip(ns, gs + [0]):
                n.x, n.y, n.row = x, y, len(self.row_bottom)
                x += n.w + g
            self.row_bottom.append(y + max(n.h for n in ns))
            y += max(n.h for n in ns) + 84
        self.body_bottom = y - 84

    def draw_node(self, n):
        x, y, w, h = n.x, n.y, n.w, n.h
        if n.package:
            self.parts.append(f'<path d="M{x} {y + 26}V{y + 4}Q{x} {y} {x + 4} {y}H{x + n.tab - 4}Q{x + n.tab} {y} {x + n.tab} {y + 4}V{y + 26}" class="{n.kind}"/>')
            self.parts.append(f'<rect x="{x}" y="{y + 26}" width="{w}" height="{h - 26}" rx="4" class="{n.kind}"/>')
            self.text(x + 14, y + 19, n.name, "name")
            for i, l in enumerate(n.lines):
                self.text(x + 16, y + 52 + 20 * i, l, "small")
            return
        self.parts.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="4" class="{n.kind}"/>')
        cx = x + w / 2
        if n.stereo:
            self.text(cx, y + 20, f"«{n.stereo}»", "small", "middle")
        self.text(cx, y + n.top - 12, n.name, "abstract" if n.abstract else "name", "middle")
        if n.members:
            self.parts.append(f'<path d="M{x} {y + n.top}H{x + w}" class="{n.kind} sep"/>')
            for i, m in enumerate(n.members):
                self.text(x + 14, y + n.top + 26 + 20 * i, m, "member")

    @staticmethod
    def clip(n, tx, ty):
        cx, cy = n.x + n.w / 2, n.y + n.h / 2
        dx, dy = tx - cx, ty - cy
        if dx == 0 and dy == 0:
            return cx, cy
        s = min(n.w / 2 / abs(dx) if dx else 1e9, n.h / 2 / abs(dy) if dy else 1e9)
        return cx + dx * s, cy + dy * s

    def draw_edge(self, a, b, kind, label):
        na, nb = self.nodes[a], self.nodes[b]
        ca, cb = na.x + na.w / 2, nb.x + nb.w / 2
        lo, hi = max(na.x, nb.x), min(na.x + na.w, nb.x + nb.w)
        lab = None
        if na.row == nb.row:
            left, right = (na, nb) if na.x < nb.x else (nb, na)
            between = [n for n in self.rows[na.row][0] if left.x < n.x < right.x]
            if not between:
                y = max(na.y, nb.y) + 18
                pa = na.x + na.w if na is left else na.x
                pb = nb.x if nb is right else nb.x + nb.w
                pts = [(pa, y), (pb, y)]
                lab = (min(pa, pb) + 10, y - 7)
            else:
                k = self.gap_use(na.row)
                y = self.row_bottom[na.row] + 22 + 13 * k
                sx = ca + min(max((cb - ca) * 0.3, -na.w / 2 + 16), na.w / 2 - 16)
                ex = cb + min(max((ca - cb) * 0.3, -nb.w / 2 + 16), nb.w / 2 - 16)
                pts = [(sx, na.y + na.h), (sx, y), (ex, y), (ex, nb.y + nb.h)]
                lab = (sx + 8, y - 5)
        elif hi - lo > 40:
            mx = (lo + hi) / 2
            down = nb.y > na.y
            pts = [(mx, na.y + na.h if down else na.y), (mx, nb.y if down else nb.y + nb.h)]
            lab = (mx + 8, (pts[0][1] + pts[1][1]) / 2)
        else:
            down = nb.y > na.y
            upper = na if down else nb
            k = self.gap_use(upper.row)
            y = self.row_bottom[upper.row] + 26 + 13 * k
            sx = ca + min(max((cb - ca) * 0.3, -na.w / 2 + 16), na.w / 2 - 16)
            ex = cb + min(max((ca - cb) * 0.3, -nb.w / 2 + 16), nb.w / 2 - 16)
            sy = na.y + na.h if down else na.y
            ey = nb.y if down else nb.y + nb.h
            if down:
                pts = [(sx, sy), (sx, y), (ex, y), (ex, ey)]
            else:
                y = self.row_bottom[nb.row] + 26 + 13 * k
                pts = [(sx, sy), (sx, y), (ex, y), (ex, ey)]
            lab = (ex + 7, (y + ey) / 2 + 5)
        cls, start, end, _ = EDGES[kind]
        ms = f' marker-start="url(#{start})"' if start else ""
        me = f' marker-end="url(#{end})"' if end else ""
        dpath = "M" + "L".join(f"{x:.1f} {y:.1f}" for x, y in pts)
        self.parts.append(f'<path d="{dpath}" class="{cls}"{ms}{me}/>')
        if label:
            self.labels.append((lab, label))

    def gap_use(self, row):
        k = self.gaps.get(row, 0)
        self.gaps[row] = k + 1
        return k % 4

    def edge_legend(self, y):
        kinds = []
        for _, _, k, _ in self.edges:
            if k not in kinds:
                kinds.append(k)
        x = 32
        for k in kinds:
            cls, start, end, text = EDGES[k]
            ms = f' marker-start="url(#{start})"' if start else ""
            me = f' marker-end="url(#{end})"' if end else ""
            self.parts.append(f'<path d="M{x} {y}H{x + 44}" class="{cls}"{ms}{me}/>')
            self.text(x + 54, y + 5, text, "small")
            x += 54 + len(text) * SMALL_PX + 34
            if x > self.w - 260 and k != kinds[-1]:
                x, y = 32, y + 28
        return y

    def save(self):
        self.layout()
        kinds = []
        for n in self.nodes.values():
            if n.kind not in kinds:
                kinds.append(n.kind)
        if self.entries:
            self.style = self.style.replace("</style>", """
.entry-title {font-size: 15px; font-weight: bold; fill: #11665e;}
.entry .box {stroke: #15776e; fill: #eefaf7;}
.entry .name {fill: #11665e;}
</style>""")
            self.draw_entries()
        for n in self.nodes.values():
            if n.id in self.entries:
                self.parts.append('<g class="entry">')
            self.draw_node(n)
            if n.id in self.entries:
                self.parts.append('</g>')
        for e in self.edges:
            self.draw_edge(*e)
        for item in self.labels:
            if len(item) == 2:
                (x, y), t = item
                self.text(f"{x:.1f}", f"{y:.1f}", t, "lbl")
            elif item[2]:
                self.text(f"{item[0]:.1f}", f"{item[1]:.1f}", item[2], "lbl", item[3])
        y = self.body_bottom + 44
        if self.edges:
            y = self.edge_legend(y) + 20
        self.h = int(y)
        self.legend([k for k in ("yours", "file", "box", "lib", "future") if k in kinds])
        out = self.render()
        out = out.replace("</defs>", UML_DEFS + "</defs>", 1).replace("</style>", UML_STYLE + "</style>", 1)
        path = self.root / self.folder / "architecture.svg"
        path.write_text(out)


class Packages(Uml):
    """Connect neighbouring folders at their bodies or their tabs."""

    def layout(self):
        super().layout()
        for node in self.nodes.values():
            if node.package:
                node.tab = min(node.w - 12, len(node.name) * 12 + 32)

    def draw_edge(self, a, b, kind, label):
        src, dst = self.nodes[a], self.nodes[b]
        left, right = sorted((src, dst), key=lambda node: node.x)
        if src.row == dst.row:
            # At the height of the tab, the right side of a folder is empty.
            y = src.y + (45 if src.package else 28)
            x1, x2 = left.x + left.w, right.x
            if src is right:
                x1, x2 = x2, x1
            path = f"M{x1} {y}H{x2}"
            self.labels.append(((x1 + x2) / 2, y - 9, label, "middle"))
        else:
            lo, hi = right.x, min(src.x + src.w, dst.x + dst.w)
            bottom = src.y + src.h
            if hi - lo > 40:
                x = (lo + hi) / 2
                path = f"M{x} {bottom}"
                # A branch to the right needs room below the source.
                branch = any(u == a and self.nodes[v].x > src.x + src.w
                             and self.nodes[v].row > src.row for u, v, *_ in self.edges)
                if branch:
                    self.labels.append((x - 8, bottom + 48, label, "end"))
                else:
                    self.labels.append((x + 8, bottom + 24, label, None))
            else:
                # Spread converging arrows across the destination. Keep the
                # labels on the outside of the bends, clear of the middle lane.
                direction = 1 if dst is right else -1
                # Give each outgoing branch its own starting point, in
                # destination order. A long jump starts near the outer edge.
                distance = abs(dst.x + dst.w / 2 - (src.x + src.w / 2))
                offset = min(distance / 3, src.w / 2 - 20)
                start = src.x + src.w / 2 + direction * offset
                x = dst.x + dst.w / 2 - direction * min(dst.w / 3, (dst.w - 88) / 2)
                bend = self.row_bottom[src.row] + 26 + 12 * self.gap_use(src.row)
                path = f"M{start} {bottom}V{bend}H{x}"
                self.labels.append((x - direction * 8, dst.y - 20, label,
                                    "end" if direction > 0 else "start"))
            top = dst.y
            if dst.package and x > dst.x + dst.tab:
                top += 26
            path += f"V{top}"
        cls, _, marker, _ = EDGES[kind]
        self.parts.append(f'<path d="{path}" class="{cls}" marker-end="url(#{marker})"/>')


# ************************************************************************
# Root: the layers
# ************************************************************************
class Layers(Uml):
    """Two columns with an outside lane on each side for Simulation."""

    def layout(self):
        self.labels = []
        y = 76
        for nodes, gap in self.rows:
            width = (self.w - 2 * 80 - gap * (len(nodes) - 1)) / len(nodes)
            for i, node in enumerate(nodes):
                node.x, node.y = 80 + i * (width + gap), y
                node.w, node.tab = width, 148
            self.body_bottom = y + nodes[0].h
            y = self.body_bottom + 64

    def draw_node(self, node):
        super().draw_node(node)
        self.text(node.x + node.w - 12, node.y + 19, node.library, "note", "end")

    def draw_edge(self, a, b, kind, label):
        src, dst = self.nodes[a], self.nodes[b]
        # The body begins below the folder tab. Route through the white
        # space between rows or along the two outside margins.
        bottom, top = src.y + src.h, dst.y + 26
        if src.y == dst.y:
            y = src.y + 45
            path = f"M{src.x + src.w} {y}H{dst.x}"
            self.labels.append(((src.x + src.w + dst.x) / 2, y - 8, label, "middle"))
        elif a == "Simulation" and b in ("Robot", "Hal"):
            side = src.x if b == "Robot" else src.x + src.w
            lane = side + (-44 if b == "Robot" else 44)
            path = f"M{side} {src.y + 45}H{lane}V{dst.y + 45}H{side}"
            mid = (src.y + dst.y) / 2 + 45
            dx = -8 if b == "Robot" else 18
            self.parts.append(f'<text x="{lane + dx}" y="{mid}" class="lbl" text-anchor="middle" transform="rotate(-90 {lane + dx} {mid})">{label}</text>')
        elif a == "Autonomy":
            y = bottom + 25
            path = f"M{src.x + 48} {bottom}V{y}H{dst.x + dst.w - 128}V{top}"
            self.labels.append((src.x + 56, y - 6, label, None))
        else:
            x = max(src.x, dst.x) + min(src.w, dst.w) / 2
            path = f"M{x} {bottom}V{top}"
            self.labels.append((x + 8, (bottom + top) / 2 + 5, label, None))
        self.parts.append(f'<path d="{path}" class="umld" marker-end="url(#open)"/>')


def layer(name, contents, library):
    node = P(name, [contents])
    node.library = "robotik-" + library
    return node


d = Layers("", "RobotIK public headers",
           "Each folder is a layer. Dashed arrows show which layers use others. "
           "Each arrow says why: Viewer draws the world of Simulation; Simulation derives Mission, adds skills, builds the robots and reads their truth, and implements RobotBackend with MuJoCo; Mission runs skills and steps a RobotTeam; Autonomy has a restricted view of the robot, without truth. Every layer uses Common.")
d.row(layer("Viewer", "RenderedScene, Viewer, Mosaic, OffscreenGpu", "viewer (OpenGL)"))
d.row(layer("Simulation", "Backends, Scene, Assets, Config, Cell, Story, Faults, Learning, Scenario, Package", "simulation"))
d.row(layer("Mission", "Mission, MissionSpec", "autonomy"),
      layer("Autonomy", "Skills, Beliefs, Planning", "autonomy"), gap=120)
d.row(layer("Robot", "RobotTeam, RobotRuntime, Robot", "runtime"),
      layer("Hal", "RobotBackend, RobotIo, Clock", "runtime"), gap=120)
d.row(layer("Common", "Math, Result, Signal, Condition", "runtime"))
d.link("Viewer", "Simulation", "use", "draws its world (SceneFeed)")
d.link("Simulation", "Mission", "use", "SimulatedMission derives Mission")
d.link("Simulation", "Autonomy", "use", "scenario logic adds skills")
d.link("Simulation", "Robot", "use", "builds robots, reads the truth")
d.link("Simulation", "Hal", "use", "MuJoCo implements RobotBackend")
d.link("Mission", "Autonomy", "use", "runs skills")
d.link("Mission", "Robot", "use", "steps a RobotTeam")
d.link("Autonomy", "Robot", "use", "restricted view: Robot, no truth")
d.link("Robot", "Hal", "use", "RobotBackend")
d.link("Robot", "Common", "use", "units, Result, Signal")
d.link("Hal", "Common", "use", "units")
d.save()

# ************************************************************************
# Common
# ************************************************************************
d = Uml("Common", "Common: small types every layer shares",
        "UML class diagram. Result holds a value or an error message. Signal keeps a list of slots; a ScopedConnection disconnects one slot when it is destroyed. compileCondition reads a Condition with a ConditionVocabulary of metrics and queries, and evaluate reads the Metrics. Random draws numbers from a Seed. Status, Version and the unit types of Math stand alone.")
d.row(C("Result<T>", ["+ value()", "+ error()", "ROBOTIK_TRY(...)"], stereo="template"),
      C("Signal<Args...>", ["+ connect(slot): Id", "+ disconnect(id)", "+ emit(args...)"], stereo="template"),
      C("ScopedConnection", ["~ disconnects"]))
d.row(C("Condition", ["text", "nodes"], stereo="struct"),
      C("ConditionVocabulary", ["metrics", "queries"], stereo="struct"),
      C("Metrics", ["+ set(name, value)", "+ get(name)"]))
d.row(C("Random", ["+ uniform()", "+ normal()", "+ chance(p)"]),
      C("Seed", ["+ derive(name)"], stereo="struct"),
      C("Status", ["IDLE, RUNNING,", "SUCCESS, FAILURE"], stereo="enumeration"),
      C("Version", ["major, minor"], stereo="struct"),
      C("Math", ["Seconds, Length, Radians", "Vector3m, Pose"], stereo="types"))
d.link("ScopedConnection", "Signal<Args...>", "assoc")
d.link("Condition", "ConditionVocabulary", "use", "compiled with")
d.link("Condition", "Metrics", "use", "evaluated on")
d.link("Random", "Seed", "use")
d.save()

# ************************************************************************
# Hal
# ************************************************************************
d = Uml("Hal", "Hal: what a simulator or a motor driver implements",
        "UML class diagram. RobotBackend is the interface of one robot: attach, reset, write, read, time, getHealth. It sees a RobotIo, a view on the joint commands and measures. PhysicsWorld is the interface of what only a simulator does: advance, raycast, contacts, bodyPose, weld. Clock is an interface with SimulatedClock and SteadyClock. Pacer says when the host does the next step. Measurement is the header of every reading.")
d.row(C("RobotBackend", ["+ attach(io)", "+ reset()", "+ write(io)", "+ read(io)", "+ time()", "+ getHealth(): Health"], stereo="interface", abstract=True),
      C("PhysicsWorld", ["+ advance(dt)", "+ raycast(...)", "+ contacts()", "+ bodyPose(name)", "+ weld(a, b)"], stereo="interface", abstract=True),
      C("Clock", ["+ now(): Seconds"], stereo="interface", abstract=True))
d.row(C("RobotIo", ["+ getTarget(j)", "+ getMode(j)", "+ measureJoint(j, ...)", "+ measureBase(base)", "+ control(dt)"]),
      C("Contact", ["first, second, position"], stereo="struct"),
      C("SimulatedClock", ["+ advance(dt)"]),
      C("SteadyClock"))
d.row(C("JointTypes", ["JointId, JointType, JointMode", "Revolute, Prismatic"], stereo="types"),
      C("Measurement", ["stamp, frame", "sequence, valid"], stereo="struct"),
      C("ImuReading", ["and other readings"], stereo="struct", id="Readings"),
      C("Pacer", ["mode"], stereo="struct"),
      C("ToolMount", ["parent, frame"], stereo="struct"))
d.link("RobotBackend", "RobotIo", "use", "reads, writes")
d.link("PhysicsWorld", "Contact", "use")
d.link("SimulatedClock", "Clock", "inherit")
d.link("SteadyClock", "Clock", "inherit")
d.link("RobotIo", "JointTypes", "use")
d.link("Readings", "Measurement", "inherit")
d.save()

# ************************************************************************
# Robot
# ************************************************************************
d = Uml("Robot", "Robot: the robots, on hardware or in a simulator",
        "UML class diagram. RobotTeam owns its RobotRuntime objects, a ResourceManager and a Clock. A RobotRuntime owns the Robot that skills see, the RobotBackend and a MotionMeter, and knows the PhysicsWorld. A Robot owns a JointSet, a Kinematics, a SensorSet and an ActuatorSet, and shares the ResourceManager. TeachPendant, TrajectoryPlayer and MotionPlayer write joint targets to a Robot.")
d.row(C("RobotTeam", ["+ step(dt)", "+ requireRobot(id)", "+ requireRuntime(id)", "+ getDevices()", "+ now()"]),
      C("ResourceManager", ["+ acquire(...)", "+ isAvailable(id)", "+ fail(id)"]),
      C("Clock", [], kind="box", stereo="interface", abstract=True, id="Clock"))
d.row(C("RobotRuntime", ["+ activate()", "+ addSensor<T>(...)", "+ addActuator<T>(...)", "+ measureJoint(...)", "+ getTrueBase()"]),
      C("RobotBackend", [], stereo="interface", abstract=True),
      C("PhysicsWorld", [], stereo="interface", abstract=True))
d.row(C("TeachPendant", ["+ jogJoint(...)", "+ record(name)"]),
      C("Robot", ["+ getJoints()", "+ getBase()", "+ requireSensor<T>(name)", "+ requireActuator<T>(name)", "+ requireFramePose(frame)"]),
      C("TrajectoryPlayer", ["+ play(trajectory)", "+ update()"]))
d.row(C("JointSet", ["+ getPosition(j)", "+ getTarget(j)"]),
      C("Kinematics", ["+ getFramePose(...)", "+ solveIK(...)"]),
      C("SensorSet", ["Sensors/"], stereo="DeviceSet"),
      C("ActuatorSet", ["Actuators.hpp"], stereo="DeviceSet"),
      C("Pinocchio", [], kind="lib", stereo="library"))
d.link("RobotTeam", "RobotRuntime", "compose", "1..*")
d.link("RobotTeam", "ResourceManager", "aggregate")
d.link("RobotTeam", "Clock", "assoc")
d.link("RobotRuntime", "Robot", "compose", "1")
d.link("RobotRuntime", "RobotBackend", "compose")
d.link("RobotRuntime", "PhysicsWorld", "assoc", "0..1")
d.link("Robot", "JointSet", "compose")
d.link("Robot", "Kinematics", "compose")
d.link("Robot", "SensorSet", "compose")
d.link("Robot", "ActuatorSet", "compose")
d.link("Kinematics", "Pinocchio", "use")
d.link("TeachPendant", "Robot", "use")
d.link("TrajectoryPlayer", "Robot", "use")
d.save()

# Robot/Motion
d = Uml("Robot/Motion", "Robot/Motion: plan a move once, play it at each step",
        "UML class diagram. planJointMove and planLinearMove read the MotionLimits and fill a Motion, a table of MotionState samples, before the robot moves. A MotionPlayer holds a Motion and gives the joint targets at each step. A MotionMeter measures the acceleration, the jerk and the error to the reference. Only the private Ruckig code includes the Ruckig library.")
d.row(C("MotionPlanning", ["+ planJointMove(...): Result<Motion>", "+ planLinearMove(...): Result<Motion>"], stereo="free functions"),
      C("MotionLimits", ["velocity, acceleration, jerk", "speed_scale"], stereo="struct"),
      C("Ruckig", [], kind="lib", stereo="library"))
d.row(C("Motion", ["step, duration", "positions, velocities", "accelerations"], stereo="struct"),
      C("MotionState", ["position, velocity", "acceleration"], stereo="struct"))
d.row(C("MotionPlayer", ["+ start(motion)", "+ update(dt)", "+ stop()", "+ isPlaying()"]),
      C("MotionMeter", ["+ update(joints, dt)", "+ getMaxJerk()", "+ getMaxTrackingError()"]),
      C("JointSet", ["Robot/Joints.hpp"]))
d.link("MotionPlanning", "MotionLimits", "use", "reads")
d.link("MotionPlanning", "Motion", "use", "fills")
d.link("MotionPlanning", "Ruckig", "use", "src/ only")
d.link("Motion", "MotionState", "use", "sample(motion, t)")
d.link("MotionPlayer", "Motion", "compose")
d.link("MotionPlayer", "JointSet", "use", "writes targets")
d.link("MotionMeter", "JointSet", "use", "reads")
d.save()

# Robot/Sensors
d = Uml("Robot/Sensors", "Robot/Sensors: what the robot measures",
        "UML class diagram. Sensor is the base class: a name, a frequency and a count of samples. TypedSensor of a reading adds the latency and a SensorSource, the plug of a real driver. Imu, RangeScanner and ForceTorqueSensor derive from TypedSensor. Camera and Microphone derive from Sensor; a Camera gets its pictures from a FrameSource and gives a CameraFrame that holds an Image. NoiseModel and LatencyBuffer spoil and delay the values.")
d.row(C("Sensor", ["+ sample(time)", "+ deliver(time)", "+ getFrequency()", "+ countSamples()"], stereo="abstract", abstract=True))
d.row(C("TypedSensor<Reading>", ["+ getReading()", "+ setSource(source)", "+ setLatency(n)"], stereo="template"),
      C("Camera", ["+ getFrame()", "+ setSource(source)", "+ project(point)"]),
      C("Microphone", ["+ getHeard()", "+ hear(...)"]))
d.row(C("SensorSource", ["+ acquire(reading)"], stereo="interface", abstract=True),
      C("Imu"), C("RangeScanner"), C("ForceTorqueSensor"),
      C("FrameSource", ["+ capture(frame)"], stereo="interface", abstract=True),
      C("CameraFrame", ["rgb, depth", "intrinsics, pose"], stereo="struct"))
d.row(C("LatencyBuffer<T>", ["+ push(value)", "+ getCurrent()"], stereo="template"),
      C("NoiseModel", ["bias, sigma, resolution"], stereo="struct"),
      C("Image", ["+ getWidth()", "+ getData()"]))
d.link("TypedSensor<Reading>", "Sensor", "inherit")
d.link("Camera", "Sensor", "inherit")
d.link("Microphone", "Sensor", "inherit")
d.link("Imu", "TypedSensor<Reading>", "inherit")
d.link("RangeScanner", "TypedSensor<Reading>", "inherit")
d.link("ForceTorqueSensor", "TypedSensor<Reading>", "inherit")
d.link("TypedSensor<Reading>", "SensorSource", "aggregate", "0..1")
d.link("Camera", "FrameSource", "aggregate", "0..1")
d.link("Camera", "CameraFrame", "compose")
d.link("CameraFrame", "Image", "compose")
d.link("TypedSensor<Reading>", "LatencyBuffer<T>", "compose")
d.link("Imu", "NoiseModel", "use")
d.save()

# ************************************************************************
# Autonomy
# ************************************************************************
d = Packages("Autonomy", "Autonomy: what decides, without the truth",
        "UML package diagram. Skills, Planning, Grafcet, Perception, Dialog and Agents are the sub-packages of Autonomy. Context.hpp and Beliefs.hpp sit at the top of the folder. Planning, Grafcet and Dialog use Skills. Skills, Perception and Planning use the Context and the Beliefs. Everything uses the Robot layer, never the Simulation layer.")
d.row(P("Dialog", ["Conversation, DialogTools", "LanguageModel"]),
      P("Planning", ["Knowledge, PlanExecutor", "PlanningDomain, Observers"]),
      P("Grafcet", ["GrafcetController", "GrafcetSpec"]))
d.row(P("Perception", ["CameraDetector, PersonTracker", "Detection, Localization"]),
      P("Skills", ["Skill, CellSkill, SkillScheduler", "MotionSkills, ObjectSkills"]),
      P("Agents", ["Agent", "AgentObservation"]))
d.row(C("Beliefs.hpp", ["Beliefs, WorldObject, WorldPerson"], stereo="header", id="Beliefs"),
      C("Context.hpp", ["CellContext, RobotContext"], stereo="header", id="Context"))
d.row(P("Robot", ["Robot, JointSet, Sensors"], minw=420))
d.link("Dialog", "Skills", "use", "a tool starts a skill")
d.link("Dialog", "Planning", "use", "a goal")
d.link("Planning", "Skills", "use", "a step requests a skill")
d.link("Grafcet", "Skills", "use", "steps request skills")
d.link("Skills", "Context", "use", "a skill reads its context")
d.link("Perception", "Beliefs", "use", "detections update beliefs")
d.link("Context", "Beliefs", "use", "holds")
d.link("Context", "Robot", "use", "restricted view: Robot const")
d.save()

d = Uml("Autonomy/Skills", "Autonomy/Skills: who does, and who allows",
        "UML class diagram. A Skill is an abstract class with tick, cancel, stopping and reset, described by a SkillSpec that lists its resources, priority and preconditions. CellSkill derives from Skill for a device of the cell. MotionSkills such as HomeSkill and ObjectSkills such as GraspSkill derive from Skill. The SkillScheduler owns the skills, keeps one SkillRun per request, checks the ResourceManager and ticks each running skill with a RobotContext. SkillNodes makes behavior tree nodes that request skills.")
d.row(C("SkillNodes", ["+ registerSkills(factory, scheduler)", "+ registerConditions(...)"], stereo="free functions"),
      C("BlackThorn", [], kind="lib", stereo="library"))
d.row(C("SkillScheduler", ["+ add(skill)", "+ add(Grasp(?object), maker)", "+ request(...): RunId", "+ cancel(run)", "+ update(cell, contexts)", "changed: Signal"]),
      C("ResourceManager", ["Robot/Resources.hpp"]))
d.row(C("SkillRun", ["skill, state", "reason, blocker"], stereo="struct"),
      C("Skill", ["+ tick(context): Status", "+ cancel()", "+ stopping(): Status", "+ reset()"], stereo="abstract", abstract=True),
      C("SkillSpec", ["name, robot", "resources, priority", "preconditions"], stereo="struct"))
d.row(C("CellSkill", ["+ tick(CellContext&)"], stereo="abstract", abstract=True),
      C("MoveJointsSkill", ["HomeSkill, GraspSkill...", "MotionSkills, ObjectSkills"], id="Motion"),
      C("YourSkill", ["+ tick(context)"], kind="yours"),
      C("RobotContext", ["Autonomy/Context.hpp"]))
d.link("SkillNodes", "SkillScheduler", "use", "request")
d.link("SkillNodes", "BlackThorn", "use")
d.link("SkillScheduler", "Skill", "compose", "*")
d.link("SkillScheduler", "SkillRun", "compose", "*")
d.link("SkillScheduler", "ResourceManager", "assoc")
d.link("Skill", "SkillSpec", "compose")
d.link("CellSkill", "Skill", "inherit")
d.link("Motion", "Skill", "inherit")
d.link("YourSkill", "Skill", "inherit")
d.link("YourSkill", "RobotContext", "use")
d.save()

d = Uml("Autonomy/Planning", "Autonomy/Planning: from a PDDL goal to skills",
        "UML class diagram. Knowledge says whether a fact is true now: it reads a KnowledgeSpec (the domain file, the facts, the rules), the observers and rules of a PlanningDomain, and an optional InferenceEngine for Prolog. A PlanExecutor takes a Goal, asks Knowledge for the true facts and the private planning engine, built on Kairos, for a plan of GroundAction steps, turns each step into a behavior tree subtree that requests a skill of the SkillScheduler, and fills PlanTypes. The PlanningDomain binds the predicates to observers that read the Beliefs and the actions to skills; Observers has the usual ones.")
d.row(C("KnowledgeSpec", ["domain, facts, rules"], stereo="struct"),
      C("Knowledge", ["+ evaluate(literal): Truth", "+ query(pattern)", "+ check(literal)"]),
      C("PlanningDomain", ["+ observe, derive", "+ bind(action, skills)", "+ ask, offer, estimate"]),
      C("Observers", ["isHolding, isInside..."], stereo="free functions"))
d.row(C("PlannerSpec", ["method, replan, latency"], stereo="struct"),
      C("PlanExecutor", ["+ start(goal, seed)", "+ tick(context): Status", "+ stop()"]),
      C("InferenceEngine", ["Prolog: extensions/prolog/"], stereo="interface", abstract=True),
      C("Beliefs", ["Autonomy/Beliefs.hpp"]))
d.row(C("Goal", ["literals, or PDDL"], stereo="struct"),
      C("PlanningEngine", ["src/ (private)"], stereo="private"),
      C("PlanTypes", ["GroundAction, StepOrder", "PlanningResult"], stereo="struct"),
      C("SkillScheduler", ["Skills/"]))
d.row(C("Pddl", ["+ parseDomain(text)", "+ parseLiteral(text)"], stereo="free functions"),
      C("Kairos", [], kind="lib", stereo="library"))
d.link("Knowledge", "KnowledgeSpec", "use", "reads")
d.link("Knowledge", "PlanningDomain", "assoc")
d.link("Knowledge", "InferenceEngine", "compose", "0..1")
d.link("PlanningDomain", "Beliefs", "use", "observers read")
d.link("Observers", "PlanningDomain", "use", "given to")
d.link("PlanExecutor", "Knowledge", "assoc", "true facts")
d.link("PlanExecutor", "PlannerSpec", "compose")
d.link("PlanExecutor", "Goal", "use")
d.link("PlanExecutor", "PlanningEngine", "compose")
d.link("PlanExecutor", "PlanTypes", "use", "fills")
d.link("PlanExecutor", "SkillScheduler", "assoc", "requests")
d.link("PlanningEngine", "Kairos", "use")
d.link("Pddl", "Goal", "use")
d.save()

d = Uml("Autonomy/Grafcet", "Autonomy/Grafcet: a chart of steps drives the skills",
        "UML class diagram. A GrafcetSpec names the x.grafcet.json file, the end of the run and the operator buttons. The GrafcetController loads it, owns the engine of TimedPetriNetEditor, fires the transitions whose conditions are true at each tick and requests the skills of the active steps from the SkillScheduler.")
d.row(C("GrafcetSpec", ["file", "success, failure", "inputs, events"], stereo="struct"),
      C("GrafcetController", ["+ load(spec)", "+ tick(context): Status", "+ setInput(name, value)", "+ getActiveSteps()", "+ countFirings()"]),
      C("x.grafcet.json", [], kind="file", stereo="file"))
d.row(C("TimedPetriNetEditor", [], kind="lib", stereo="library"),
      C("SkillScheduler", ["Skills/"]),
      C("CellContext", ["Autonomy/Context.hpp"]))
d.link("GrafcetController", "GrafcetSpec", "use", "reads")
d.link("GrafcetSpec", "x.grafcet.json", "use")
d.link("GrafcetController", "TimedPetriNetEditor", "use", "engine")
d.link("GrafcetController", "SkillScheduler", "assoc", "requests")
d.link("GrafcetController", "CellContext", "use", "conditions")
d.save()

d = Uml("Autonomy/Perception", "Autonomy/Perception: from pictures to beliefs",
        "UML class diagram. A PerceptionPipeline owns CameraDetector stages and runs them in order on the same Detections. DepthEstimator and PersonTracker are CameraDetector stages; your detector (YOLO, AprilTag) is one too. Detections hold Detection items and the camera pose. localize reads detections of known Landmarks and gives a Localization. The mission writes the detections into the Beliefs.")
d.row(C("PerceptionPipeline", ["+ add(detector)", "+ process(frame): Detections"]),
      C("CameraDetector", ["+ detect(frame, detections)"], stereo="interface", abstract=True),
      C("Detections", ["items, camera", "intrinsics, stamp"], stereo="struct"),
      C("Beliefs", ["Autonomy/Beliefs.hpp"]))
d.row(C("DepthEstimator"), C("PersonTracker", ["+ getTracks()"]),
      C("YourDetector", [], kind="yours"),
      C("Detection", ["label, box, id", "pose (camera frame)"], stereo="struct"))
d.row(C("Localization", ["+ localize(detections, landmarks)"], stereo="free functions", id="Loc"),
      C("Landmark", ["id, pose in map"], stereo="struct"))
d.link("PerceptionPipeline", "CameraDetector", "compose", "*")
d.link("CameraDetector", "Detections", "use", "fills")
d.link("Detections", "Detection", "compose", "*")
d.link("DepthEstimator", "CameraDetector", "inherit")
d.link("PersonTracker", "CameraDetector", "inherit")
d.link("YourDetector", "CameraDetector", "inherit")
d.link("Loc", "Landmark", "use")
d.link("Beliefs", "Detections", "use", "observe")
d.save()

d = Uml("Autonomy/Dialog", "Autonomy/Dialog: a person asks, a model fills a form",
        "UML class diagram. A Conversation talks with one person: it hears sentences, asks a LanguageModel to choose a tool of the DialogTools and fill its arguments, and gives one step at a time: ask, say, call or give up. A LanguageModel is an interface; ScriptedLanguageModel replays answers for tests, and the HTTP models live in robotik-llm-http. DialogTools holds ToolSpec descriptions bound to C++ functions. bindGoals makes tools from the offered PDDL predicates. describe writes in words what the robot knows.")
d.row(C("Conversation", ["+ hear(sentence)", "+ update(): Step", "+ isThinking()", "+ reset()"]),
      C("LanguageModel", ["+ submit(request)", "+ poll(): Reply", "+ cancel()"], stereo="interface", abstract=True),
      C("LlmSpec", ["provider, url, model"], stereo="struct"))
d.row(C("Ask | Say | Call | GiveUp", ["one step of the dialog"], stereo="variant", id="Step"),
      C("DialogTools", ["+ bind(name, function, params)", "+ getSpecs()", "+ call(launch)"]),
      C("ScriptedLanguageModel"),
      C("robotik-llm-http", ["openai, anthropic..."], stereo="library", id="http"))
d.row(C("ToolSpec", ["name, description", "params: ParamSpec*"], stereo="struct"),
      C("DomainTools", ["+ bindGoals(tools, domain)"], stereo="free functions"),
      C("Describe", ["+ describe(input): text"], stereo="free functions"))
d.link("Conversation", "LanguageModel", "assoc")
d.link("Conversation", "DialogTools", "assoc")
d.link("Conversation", "Step", "use", "gives")
d.link("LanguageModel", "LlmSpec", "use")
d.link("ScriptedLanguageModel", "LanguageModel", "inherit")
d.link("http", "LanguageModel", "realize")
d.link("DialogTools", "ToolSpec", "compose", "*")
d.link("DomainTools", "DialogTools", "use", "adds")
d.save()

d = Uml("Autonomy/Agents", "Autonomy/Agents: a policy reads numbers, gives numbers",
        "UML class diagram. An Agent is an interface with one method, update, that reads an AgentObservation and writes an action into the memory of the caller. Both are flat lists of numbers in the order of the spaces of the environment. A learned policy, a fly brain or a scripted player implements Agent.")
d.row(C("AgentObservation", ["values: float*", "time"], stereo="struct"),
      C("Agent", ["+ update(observation, action)"], stereo="interface", abstract=True))
d.row(C("Environment", ["Simulation/Learning/"], kind="box"),
      C("YourPolicy", ["ONNX network, brain..."], kind="yours"))
d.link("Agent", "AgentObservation", "use", "reads")
d.link("YourPolicy", "Agent", "realize")
d.link("Environment", "AgentObservation", "use", "fills")
d.save()

# ************************************************************************
# Mission
# ************************************************************************
d = Uml("Mission", "Mission: the job of a team of robots",
        "UML class diagram. A Mission works on a RobotTeam, holds a copy of its MissionSpec, and owns the Beliefs, the SkillScheduler, one Knowledge when it has a PDDL domain, a MethodRunner, a Supervisor when it has goals to reach, and an optional MissionDialog. The Supervisor reads the Agenda, chooses the method and the MethodRunner runs it: one of a behavior tree, a PlanExecutor and a GrafcetController. The MissionDialog owns a Conversation. SimulatedMission, in the Simulation layer, derives from Mission.")
d.row(C("MissionSpec", ["knowledge, role, planner", "controller, perception", "dialog"], stereo="struct"),
      C("Mission", ["+ start()", "+ step(dt)", "+ submit(goal), cancel(id)", "+ evaluate(literal)", "+ getDiagnostics()", "# beforeDecide(), afterStep()"]),
      C("SimulatedMission", ["Simulation/Package/"]))
d.row(C("RobotTeam"), C("Beliefs"), C("SkillScheduler"), C("Knowledge"),
      C("MethodRunner", ["+ runTree, runPlan, runGrafcet", "+ tick(), pause(), drop()"], stereo="private"),
      C("Supervisor", ["+ decide()"], stereo="private"),
      C("MissionDialog", ["+ step(...)", "+ say(text)"]))
d.row(C("bt::Tree", [], kind="lib", stereo="BlackThorn"),
      C("PlanExecutor"), C("GrafcetController"), C("Agenda"),
      C("Conversation", ["Autonomy/Dialog/"]))
d.link("Mission", "MissionSpec", "compose")
d.link("Mission", "RobotTeam", "assoc", "works on")
d.link("Mission", "Beliefs", "compose")
d.link("Mission", "SkillScheduler", "compose")
d.link("Mission", "MethodRunner", "compose")
d.link("Mission", "Knowledge", "compose", "0..1")
d.link("Mission", "Supervisor", "compose", "0..1")
d.link("Supervisor", "Agenda", "compose")
d.link("Mission", "MissionDialog", "compose", "0..1")
d.link("Supervisor", "MethodRunner", "use", "chooses")
d.link("MethodRunner", "bt::Tree", "compose", "0..1")
d.link("MethodRunner", "PlanExecutor", "compose", "0..1")
d.link("MethodRunner", "GrafcetController", "compose", "0..1")
d.link("MissionDialog", "Conversation", "compose")
d.link("SimulatedMission", "Mission", "inherit")
d.save()

# ************************************************************************
# Simulation
# ************************************************************************
d = Packages("Simulation", "Simulation: the folders of librobotik-simulation",
        "UML package diagram. Package uses Cell, Scenario, Story, Faults and Learning uses Package. Cell uses Scene, Backends and Assets. Scenario uses Cell, Assets and Config. Assets uses Config. Backends implement the interfaces of Hal. Every folder uses Robot; Package also uses Mission.")
d.row(P("Learning", ["Environment, EnvironmentPool"]))
d.row(P("Mission", ["librobotik-autonomy"]),
      P("Package", ["SimulatedMission, Simulation", "ScenarioLogic, Play, Plugin/"]),
      P("Scenario", ["World, Scenario, Experiment", "Assertions, FactoryFile"]))
d.row(P("Story", ["Story, StorySpec"]), P("Faults", ["FaultInjector"]),
      P("Cell", ["RoboticCell, CellDesc", "StandaloneCell, Grasp/"]))
d.row(P("Scene", ["RobotScene, SceneFeed", "StandaloneRobot, Components/"]),
      P("Backends", ["MujocoBackend", "ExternalWorld"]),
      P("Assets", ["AssetPack, AssetResolver"]))
d.row(P("Robot", ["librobotik-runtime"]), P("Hal", ["librobotik-runtime"]),
      P("Config", ["ConfigNode"]), gap=130)
d.entry("Package", "openScenario(file)", "Package/Play.hpp")
d.link("Learning", "Package", "use", "an episode is a Simulation")
d.link("Package", "Scenario", "use", "reads the files")
d.link("Package", "Story", "use", "plays the people")
d.link("Package", "Faults", "use", "injects faults")
d.link("Package", "Cell", "use", "owns the RoboticCell")
d.link("Scenario", "Cell", "use", "fills a CellDesc")
d.link("Cell", "Scene", "use", "one RobotScene per robot")
d.link("Cell", "Backends", "use", "shared physics")
d.link("Cell", "Assets", "use", "model names")
d.link("Assets", "Config", "use", "reads pack.yaml")
d.link("Package", "Mission", "use", "derives Mission")
d.link("Scene", "Robot", "use", "reads RobotRuntime")
d.link("Backends", "Hal", "realize", "RobotBackend, PhysicsWorld")
d.save()

d = Uml("Simulation/Backends", "Simulation/Backends: the physics engines",
        "UML class diagram. MujocoBackend implements both RobotBackend and PhysicsWorld: one MuJoCo world shared by every robot and object. ExternalWorld implements PhysicsWorld only: another simulator owns the physics and the time, and a host writes what it sends.")
d.row(C("RobotBackend", ["Hal/RobotBackend.hpp"], stereo="interface", abstract=True),
      C("PhysicsWorld", ["Hal/PhysicsWorld.hpp"], stereo="interface", abstract=True))
d.row(C("MujocoBackend", ["+ loadRobot(...)", "+ addBox(...)", "+ advance(dt)", "+ raycast(...)"]),
      C("ExternalWorld", ["+ setTime(t)", "+ setJoint(...)", "+ setPose(...)"]))
d.row(C("MuJoCo", [], kind="lib", stereo="library"),
      C("Gazebo, game engine", [], kind="lib", stereo="other simulator", id="ext"))
d.entry("MujocoBackend", "MujocoBackend", "Mujoco/MujocoBackend.hpp")
d.entry("ExternalWorld", "ExternalWorld", "External/ExternalWorld.hpp")
d.link("MujocoBackend", "RobotBackend", "realize")
d.link("MujocoBackend", "PhysicsWorld", "realize")
d.link("ExternalWorld", "PhysicsWorld", "realize")
d.link("MujocoBackend", "MuJoCo", "use")
d.link("ext", "ExternalWorld", "use", "socket (apps/host)")
d.save()

d = Uml("Simulation/Backends/Mujoco", "Simulation/Backends/Mujoco: one MuJoCo world for all",
        "UML class diagram. MujocoBackend implements RobotBackend and PhysicsWorld. It reads MujocoOptions and ChainOptions, adds FreeBox objects, and calls the MuJoCo library. Each robot attaches its RobotIo to it.")
d.row(C("RobotBackend", [], stereo="interface", abstract=True),
      C("PhysicsWorld", [], stereo="interface", abstract=True))
d.row(C("MujocoOptions", ["timestep, floor", "friction, damping"], stereo="struct"),
      C("MujocoBackend", ["+ loadRobot(model, options)", "+ addBox(box)", "+ attach(io) / write / read", "+ advance(dt)", "+ raycast, contacts, weld"]),
      C("FreeBox", ["name, size, mass, pose"], stereo="struct"))
d.row(C("ChainOptions", [], stereo="struct"),
      C("MuJoCo", [], kind="lib", stereo="library"),
      C("RobotIo", ["Hal/RobotIo.hpp"]))
d.entry("MujocoBackend", "MujocoBackend::loadRobot(urdf, tool)", "MujocoBackend.hpp")
d.link("MujocoBackend", "RobotBackend", "realize")
d.link("MujocoBackend", "PhysicsWorld", "realize")
d.link("MujocoBackend", "MujocoOptions", "use")
d.link("MujocoBackend", "FreeBox", "use")
d.link("MujocoBackend", "ChainOptions", "use")
d.link("MujocoBackend", "MuJoCo", "use")
d.link("MujocoBackend", "RobotIo", "use")
d.save()

d = Uml("Simulation/Backends/External", "Simulation/Backends/External: another simulator owns the physics",
        "UML class diagram. ExternalWorld implements PhysicsWorld. A host writes into it what the other simulator sends: time, bases and joints of each robot, poses and values. Each robot reads it through a member backend. Nothing is simulated: no ray and no contact.")
d.row(C("PhysicsWorld", ["Hal/PhysicsWorld.hpp"], stereo="interface", abstract=True),
      C("RobotBackend", ["Hal/RobotBackend.hpp"], stereo="interface", abstract=True))
d.row(C("ExternalWorld", ["+ setTime(t)", "+ setBase(robot, base)", "+ setJoint(robot, joint, q)", "+ setPose(name, pose)", "+ member(robot): backend"]))
d.row(C("ExternalSession", ["Simulation/Package/"]), C("Gazebo, game engine", [], kind="lib", stereo="other simulator", id="ext"))
d.entry("ExternalWorld", "ExternalWorld::member(world, robot)", "ExternalWorld.hpp")
d.link("ExternalWorld", "PhysicsWorld", "realize")
d.link("ExternalWorld", "RobotBackend", "use", "member")
d.link("ExternalSession", "ExternalWorld", "use", "writes")
d.link("ext", "ExternalSession", "assoc", "JSON-RPC")
d.save()

d = Uml("Simulation/Scene", "Simulation/Scene: the robot in the 3D world, and what a view follows",
        "UML class diagram. A RobotScene reads a RobotRuntime after each step and moves the entities of its links in the Compages world. A SceneFeed holds the world, the framing, the time, the signals stepped, rendering and closing, and the cameras that wait for pictures; a RenderedScene of the Viewer layer attaches to it. StandaloneRobot opens one robot with its runtime, its scene and its feed.")
d.row(C("StandaloneRobot", ["+ open(name): Result", "+ step(dt)", "+ robot()", "+ getFeed()"]))
d.row(C("RobotRuntime", ["Robot/RobotRuntime.hpp"]),
      C("RobotScene", ["+ step()", "+ getLink(link)", "+ publishReadings()"]),
      C("SceneFeed", ["+ getWorld()", "+ getCameras()", "stepped, rendering, closing: Signal"]))
d.row(C("Compages World", ["ECS entities, Components/"], kind="lib", stereo="library", id="World"),
      C("RenderedScene", ["Viewer/"], kind="box"))
d.entry("StandaloneRobot", "StandaloneRobot::open(model)", "StandaloneRobot.hpp")
d.link("StandaloneRobot", "RobotRuntime", "compose")
d.link("StandaloneRobot", "RobotScene", "compose")
d.link("StandaloneRobot", "SceneFeed", "compose")
d.link("RobotScene", "RobotRuntime", "use", "reads")
d.link("RobotScene", "World", "use", "writes")
d.link("SceneFeed", "World", "assoc")
d.link("RenderedScene", "SceneFeed", "assoc", "attach")
d.save()

d = Uml("Simulation/Scene/Components", "Simulation/Scene/Components: the look and the truth as data",
        "UML class diagram. Components are plain structs attached to the entities of the Compages world. Robots.hpp gives labels: RobotTag, RobotIdentity, TeachMarker. Objects.hpp gives the truth and the look: Shape, PhysicsBody, Decoration, ActorLook, ActorState, Speech, GroundPicture and Canvas. The cell writes them; a view and the metrics read them; a skill never does.")
d.row(C("Entity", ["an id in the Compages world"], kind="lib", stereo="library"))
d.row(P("Robots.hpp", ["RobotTag { alive }", "RobotIdentity { name, model_path }", "TeachMarker { index }"]),
      P("Objects.hpp", ["Shape { name, type, size, color }", "PhysicsBody { body }, Decoration",
                        "ActorLook { model, yaw, scale }", "ActorState { clip, shown... }",
                        "Speech { text, height }", "GroundPicture { image, width, height }",
                        "Canvas { width, height, dots }"]), gap=120)
d.row(C("RoboticCell, RobotScene", ["write"], id="writers"),
      C("RenderedScene, metrics", ["read"], id="readers"), gap=120)
d.entry("Robots.hpp", "ecs::RobotTag", "Robots.hpp")
d.entry("Objects.hpp", "ecs::Shape", "Objects.hpp")
d.link("Entity", "Robots.hpp", "aggregate", "0..* components")
d.link("Entity", "Objects.hpp", "aggregate", "0..* components")
d.link("writers", "Robots.hpp", "use")
d.link("writers", "Objects.hpp", "use")
d.link("readers", "Objects.hpp", "use")
d.save()

d = Uml("Simulation/Assets", "Simulation/Assets: find the models",
        "UML class diagram. An AssetResolver holds the search roots and the AssetPack of each pack.yaml it finds, and resolves a model name such as robotik.robots.generic.arm6 to a file.")
d.row(C("AssetResolver", ["+ standard()", "+ addRoot(path)", "+ resolveModel(name): Result", "+ resolveRobot(name): Result", "+ getPacks()"]),
      C("AssetPack", ["id, version, license", "models, robots"], stereo="struct"),
      C("pack.yaml", [], kind="file", stereo="file"))
d.entry("AssetResolver", "AssetResolver::standard()", "AssetResolver.hpp")
d.link("AssetResolver", "AssetPack", "compose", "*")
d.link("AssetPack", "pack.yaml", "use", "loadAssetPack")
d.save()

d = Uml("Simulation/Config", "Simulation/Config: read the YAML files",
        "UML class diagram. A ConfigNode is an editable tree of a YAML file: an experiment changes a value before the world or the scenario is read. Each typed read gives a Result.")
d.row(C("ConfigNode", ["+ load(path): Result", "+ at(key)", "+ read(where, keys): Result", "+ set(path, value): Result"]),
      C("x.world.yaml, x.scenario.yaml, pack.yaml", [], kind="file", stereo="file", id="yaml"))
d.entry("ConfigNode", "ConfigNode::load(path)", "ConfigNode.hpp")
d.link("ConfigNode", "yaml", "use", "reads")
d.save()

d = Uml("Simulation/Cell", "Simulation/Cell: the robots, the objects and the truth of one work area",
        "UML class diagram. RoboticCell derives from RobotTeam. It is built from a CellDesc, lives in a Compages world, owns one RobotScene per robot and a SceneFeed, and uses a PhysicsWorld such as MujocoBackend or ExternalWorld. It answers truth queries such as requirePose. StandaloneCell owns a world and a RoboticCell for a program without a mission. Grasp computes the inside of a box.")
d.row(C("StandaloneCell", ["+ open(desc): Result", "+ step(dt)", "+ cell()"]),
      C("CellDesc", ["entities, sensors", "actuators, physics"], stereo="struct"))
d.row(C("RobotTeam", ["Robot/RobotTeam.hpp"]),
      C("RoboticCell", ["+ connect()", "+ step(dt)", "+ requirePose(name)", "+ requireQuery(name, args)", "+ addQuery(...)", "+ getFeed()"]),
      C("ContainerBounds", ["Grasp/"], stereo="free functions"))
d.row(C("RobotScene", ["Scene/"]), C("SceneFeed", ["Scene/"]),
      C("PhysicsWorld", ["Hal/"], stereo="interface", abstract=True),
      C("Compages World", [], kind="lib", stereo="library", id="World"))
d.entry("StandaloneCell", "StandaloneCell::open(desc)", "StandaloneCell.hpp")
d.link("StandaloneCell", "RoboticCell", "compose")
d.link("RoboticCell", "CellDesc", "compose")
d.link("RoboticCell", "RobotTeam", "inherit")
d.link("RoboticCell", "RobotScene", "compose", "1..*")
d.link("RoboticCell", "SceneFeed", "compose")
d.link("RoboticCell", "PhysicsWorld", "assoc")
d.link("RoboticCell", "World", "assoc")
d.link("RoboticCell", "ContainerBounds", "use")
d.save()

d = Uml("Simulation/Cell/Grasp", "Simulation/Cell/Grasp: the free space inside an open box",
        "UML class diagram. ContainerInner is the inside of an open box whose sides follow the world axes. Free functions compute it from the box, then test a part: fitsInside, restsInside, penetratesContainer, dropInto. The RoboticCell uses them for the query inside and for held objects.")
d.row(C("ContainerBounds", ["+ innerBounds(box, center)", "+ fitsInside(part, inner)", "+ restsInside(part, inner)", "+ penetratesContainer(...)", "+ dropInto(...)"], stereo="free functions"),
      C("ContainerInner", ["half_x, half_y", "floor_z, rim_z"], stereo="struct"))
d.row(C("RoboticCell", ["query (inside a b)"]))
d.entry("ContainerBounds", "scene::innerBounds(box, center)", "ContainerBounds.hpp")
d.link("ContainerBounds", "ContainerInner", "use", "gives")
d.link("RoboticCell", "ContainerBounds", "use")
d.save()

d = Uml("Simulation/Faults", "Simulation/Faults: devices that fail on purpose",
        "UML class diagram. A FaultInjector holds scheduled Fault items and RandomFault items. At each update it marks resources as failed or restored in the ResourceManager. Skills see only that a resource is not available.")
d.row(C("Fault", ["at, resource, disable"], stereo="struct"),
      C("FaultInjector", ["+ reset(seed)", "+ update(resources, now, dt)"]),
      C("RandomFault", ["resource, rate"], stereo="struct"))
d.row(C("ResourceManager", ["Robot/Resources.hpp", "+ fail(id)", "+ restore(id)"]),
      C("SkillScheduler", ["Autonomy/Skills/"]))
d.entry("FaultInjector", "FaultInjector(scheduled, random)", "Faults.hpp")
d.link("FaultInjector", "Fault", "compose", "*")
d.link("FaultInjector", "RandomFault", "compose", "*")
d.link("FaultInjector", "ResourceManager", "use", "fail, restore")
d.link("SkillScheduler", "ResourceManager", "use", "reads")
d.save()

d = Uml("Simulation/Learning", "Simulation/Learning: environments for reinforcement learning",
        "UML class diagram. Environment is the interface of one learning world: reset and step write observations, rewards and flags into the memory of the caller. SimulationEnvironment implements it with three parts: ObservationBuilder, ActionAdapter and RewardEvaluator. ScenarioEnvironment implements it from a scenario file and conditions. An EnvironmentPool owns several environments and steps them together. Space describes each number. EpisodeLog saves the episodes.")
d.row(C("EnvironmentPool", ["+ reset()", "+ step(actions)", "+ observations()", "+ rewards(), dones()"]),
      C("Space", ["+ add(name, low, high, unit)", "+ size()"], stereo="struct"),
      C("EpisodeLog", ["scenario, policy", "master_seed, spaces"], stereo="struct"))
d.row(C("Environment", ["+ reset(...)", "+ step(...): StepResult", "+ observationSpace()", "+ actionSpace()"], stereo="interface", abstract=True))
d.row(C("SimulationEnvironment", ["+ setup(parts)"]),
      C("ScenarioEnvironment", ["+ open(simulation, spec): Result"]))
d.row(C("ObservationBuilder", [], stereo="interface", abstract=True),
      C("ActionAdapter", [], stereo="interface", abstract=True),
      C("RewardEvaluator", [], stereo="interface", abstract=True),
      C("Simulation", ["Package/"]))
d.entry("ScenarioEnvironment", "ScenarioEnvironment::open(simulation, spec)", "ScenarioEnvironment.hpp")
d.link("EnvironmentPool", "Environment", "compose", "*")
d.link("Environment", "Space", "use")
d.link("SimulationEnvironment", "Environment", "realize")
d.link("ScenarioEnvironment", "Environment", "realize")
d.link("SimulationEnvironment", "ObservationBuilder", "compose")
d.link("SimulationEnvironment", "ActionAdapter", "compose")
d.link("SimulationEnvironment", "RewardEvaluator", "compose")
d.link("ScenarioEnvironment", "Simulation", "compose")
d.save()

d = Uml("Simulation/Package", "Simulation/Package: a scenario played from start to verdict",
        "UML class diagram. A Simulation owns a Scenario, a SimulatedMission and an AssertionEngine; it steps the mission and judges the conditions. SimulatedMission derives from Mission and owns a RoboticCell, a FaultInjector and an optional Story, and calls the ScenarioLogic of the plugin through setup, act, simulate and observe. StandaloneSimulation opens a Simulation with its world and its PluginSession. Play gives the loops of robotik-run, which fill a RunReport. Factory runs several Simulations on one clock.")
d.row(C("Play", ["+ openScenario(file)", "+ playRun(...)", "+ playExperiment(...)", "+ playFactory(...)"], stereo="free functions"),
      C("StandaloneSimulation", ["+ open(path): Result", "+ step()", "+ simulation()"]),
      C("Factory", ["+ open(desc): Result", "+ step()"]),
      C("RunReport", ["experiment, runs", "writeJson(...)"], stereo="struct"))
d.row(C("PluginSession", ["Plugin/"]),
      C("Simulation", ["+ step()", "+ finished()", "+ passed()", "ended: Signal"]),
      C("AssertionEngine", ["Scenario/"]), C("Scenario", ["Scenario/"]))
d.row(C("ScenarioLogic", ["+ setup(mission)", "+ act(RobotContext&)", "+ simulate(RoboticCell&)", "+ observe(mission) const", "+ measure(metrics)"], stereo="abstract", abstract=True),
      C("SimulatedMission", ["+ cell(): RoboticCell", "+ getParameters()", "+ checkPictures()"]),
      C("Mission", ["Mission/"]))
d.row(C("YourLogic", [], kind="yours"),
      C("RoboticCell", ["Cell/"]), C("FaultInjector", ["Faults/"]), C("Story", ["Story/"]),
      C("SimulatedMissionSpec", ["faults, story, parameters"], stereo="struct"))
d.entry("Play", "openScenario(file)", "Play.hpp")
d.link("Play", "StandaloneSimulation", "use")
d.link("Play", "RunReport", "use", "fills")
d.link("StandaloneSimulation", "Simulation", "compose")
d.link("StandaloneSimulation", "PluginSession", "compose", "0..1")
d.link("Factory", "Simulation", "compose", "*")
d.link("Simulation", "SimulatedMission", "compose")
d.link("Simulation", "AssertionEngine", "compose")
d.link("Simulation", "Scenario", "compose")
d.link("SimulatedMission", "Mission", "inherit")
d.link("SimulatedMission", "ScenarioLogic", "assoc")
d.link("SimulatedMission", "RoboticCell", "compose")
d.link("SimulatedMission", "FaultInjector", "compose")
d.link("SimulatedMission", "Story", "compose", "0..1")
d.link("SimulatedMission", "SimulatedMissionSpec", "compose")
d.link("YourLogic", "ScenarioLogic", "inherit")
d.save()

d = Uml("Simulation/Package/Plugin", "Simulation/Package/Plugin: load a plugin across a C border",
        "UML class diagram. The PluginCatalog reads the plugin.yaml of each folder into a PluginPackage, without loading code. A PluginSession loads the library of a package, checks its PluginBuildId, gets the C table of PluginABI.h and asks it for the ScenarioLogic of a scenario. On the plugin side, ScenarioPlugin derives from Plugin and ROBOTIK_EXPORT_PLUGIN turns its methods into the C functions. PluginHost gives the plugin menus, panels and messages. BuiltinPlugins replaces dlopen in the web page.")
d.row(C("PluginCatalog", ["+ scan(roots)", "+ findScenario(path)"]),
      C("PluginPackage", ["id, version, plugins", "system, thirdparties"], stereo="struct"),
      C("plugin.yaml", [], kind="file", stereo="file"))
d.row(C("PluginSession", ["+ scan()", "+ prepare(scenario): PluginPrepare", "+ start(), stop()", "+ release(), unload()"]),
      C("PluginHost", ["+ menus(), panels()", "+ logic()"]),
      C("BuiltinPlugins", ["+ registerBuiltinPlugin(...)"], stereo="free functions"))
d.row(C("PluginABI.h", ["create, setup, bind_logic...", "build id"], stereo="C interface", id="ABI"),
      C("PluginBuildId", ["ROBOTIK_BUILD_ID_*"], stereo="macros"))
d.row(C("ScenarioPlugin", ["+ describe(): PluginInfo", "+ setup(host, scenario)"], stereo="PluginAPI.hpp"),
      C("Plugin", [], stereo="abstract", abstract=True),
      C("YourPlugin", ["ROBOTIK_EXPORT_PLUGIN(...)"], kind="yours"))
d.entry("PluginSession", "PluginSession::scan()", "PluginSession.hpp")
d.link("PluginCatalog", "PluginPackage", "compose", "*")
d.link("PluginPackage", "plugin.yaml", "use")
d.link("PluginSession", "PluginPackage", "use")
d.link("PluginSession", "PluginHost", "compose")
d.link("PluginSession", "ABI", "use", "dlopen")
d.link("ABI", "PluginBuildId", "use")
d.link("ScenarioPlugin", "Plugin", "inherit")
d.link("YourPlugin", "ScenarioPlugin", "inherit")
d.link("ScenarioPlugin", "ABI", "realize")
d.save()

d = Uml("Simulation/Scenario", "Simulation/Scenario: the files of a run",
        "UML class diagram. loadWorld reads an x.world.yaml into a CellDesc. loadScenario reads an x.scenario.yaml into a Scenario, which names its world, its mission, its faults and its AssertionSpec items; the AssertionEngine judges them at each step. loadExperiment reads an x.experiment.yaml into an Experiment of cases and seeds. loadFactory reads an x.factory.yaml into a FactoryDesc. PackagePath keeps every path inside the package; FileRole finds the role of a file from its name.")
d.row(C("x.world.yaml", [], kind="file", stereo="file", id="fw"),
      C("x.scenario.yaml", [], kind="file", stereo="file", id="fs"),
      C("x.experiment.yaml", [], kind="file", stereo="file", id="fe"),
      C("x.factory.yaml", [], kind="file", stereo="file", id="ff"))
d.row(C("World", ["+ loadWorld(path): Result"], stereo="free functions"),
      C("Scenario", ["cell, mission", "timeout, stop_when", "assertions"], stereo="struct"),
      C("Experiment", ["world, cases, seeds", "planRuns(...)"], stereo="struct"),
      C("FactoryDesc", ["cells, buffers"], stereo="struct"))
d.row(C("CellDesc", ["Cell/"], stereo="struct"),
      C("AssertionEngine", ["+ update(metrics)", "+ conclude()", "+ passed()"]),
      C("AssertionSpec", ["condition, phase"], stereo="struct"))
d.row(C("PackagePath", ["+ packageFile(root, name): Result"], stereo="free functions"),
      C("FileRole", ["+ fileRole(path)"], stereo="free functions"),
      C("Trajectory, DialogFile", ["load, save"], stereo="free functions", id="other"))
d.entry("Scenario", "loadScenario(path, assets)", "Scenario.hpp")
d.link("World", "fw", "use", "reads")
d.link("Scenario", "fs", "use", "loadScenario")
d.link("Experiment", "fe", "use", "loadExperiment")
d.link("FactoryDesc", "ff", "use", "loadFactory")
d.link("World", "CellDesc", "use", "fills")
d.link("Scenario", "AssertionSpec", "compose", "*")
d.link("AssertionEngine", "AssertionSpec", "use", "judges")
d.link("Experiment", "Scenario", "use", "overrides")
d.save()

d = Uml("Simulation/Story", "Simulation/Story: people played by a script",
        "UML class diagram. A StorySpec holds StoryEvent items, each with a condition and a list of StoryAction items, and StoryPlace items. A Story plays a StorySpec in simulation time on a StoryWorld, an interface for which the SimulatedMission gives its own world, or a bridge to another simulator. storyQueries gives the conditions such as said, at and story_var.")
d.row(C("StorySpec", ["events, places", "variables"], stereo="struct"),
      C("Story", ["+ reset(world, seed)", "+ step(world, dt)"]),
      C("StoryWorld", ["+ getTime()", "+ placeActor(...)", "+ animateActor(...)", "+ showSpeech(...)"], stereo="interface", abstract=True))
d.row(C("StoryEvent", ["actor, start", "stop_when, actions"], stereo="struct"),
      C("StoryQueries", ["+ storyQueries(story)"], stereo="free functions"),
      C("SimulatedMission", ["Package/"]),
      C("x.story.yaml", [], kind="file", stereo="file"))
d.row(C("StoryAction", ["type: walk_to, say, wait,", "play, show, choose..."], stereo="struct"))
d.entry("Story", "Story(spec, desc, compile, custom)", "Story.hpp")
d.link("Story", "StorySpec", "compose")
d.link("Story", "StoryWorld", "assoc", "plays on")
d.link("StorySpec", "StoryEvent", "compose", "*")
d.link("StoryEvent", "StoryAction", "compose", "*")
d.link("StoryQueries", "Story", "use")
d.link("SimulatedMission", "StoryWorld", "use", "gives its world")
d.link("StorySpec", "x.story.yaml", "use")
d.save()

# ************************************************************************
# Viewer
# ************************************************************************
d = Uml("Viewer", "Viewer: draw a simulation with OpenGL",
        "UML class diagram. A RenderedScene owns a Compages renderer scene and one RenderedCamera per robot camera that has no source; it attaches to a SceneFeed and follows its signals. RenderedCamera implements FrameSource. A Mosaic owns one RenderedScene per tile. A Viewer is a GLFW window that shows a Mosaic. OffscreenGpu gives an OpenGL context without a window.")
d.row(C("Viewer", ["+ open(options): Result", "+ watch(feed)", "+ draw()", "+ isOpen()"]),
      C("OffscreenGpu", ["+ open(): Result"]))
d.row(C("Mosaic", ["+ attach(...)", "+ render()", "+ takePicture()"]))
d.row(C("RenderedScene", ["+ attach(feed)", "+ detach()", "+ update()", "+ render()", "+ takePicture()"]),
      C("SceneFeed", ["Simulation/Scene/"]))
d.row(C("RenderedCamera", ["+ capture(frame)", "+ render()"]),
      C("FrameSource", ["Robot/Sensors/Camera.hpp"], stereo="interface", abstract=True),
      C("Compages renderer", ["OpenGL"], kind="lib", stereo="library", id="Compages"))
d.link("Viewer", "Mosaic", "compose")
d.link("Mosaic", "RenderedScene", "compose", "1..*")
d.link("RenderedScene", "SceneFeed", "assoc", "attach")
d.link("RenderedScene", "RenderedCamera", "compose", "*")
d.link("RenderedCamera", "FrameSource", "realize")
d.link("RenderedScene", "Compages", "use")
d.save()


# ************************************************************************
# The folders of the code: what a public figure does not show, the private
# parts and the third party libraries they hide.
# ************************************************************************
Uml.root = PROJECT


def lib(name, *lines, id=None):
    """A third party library."""
    return P(name, lines, kind="lib", id=id)


d = Packages("src", "src: the four libraries",
             "UML package diagram. viewer uses simulation, simulation uses autonomy and runtime, autonomy uses runtime. Beside each library, the third party libraries that only its code includes: OpenGL through Compages for the viewer, MuJoCo and the YAML reader for the simulation, Kairos and BlackThorn for the autonomy, Pinocchio and Ruckig for the runtime.")
d.row(P("viewer", ["the 3D view", "robotik-viewer"], minw=250), lib("OpenGL", "Compages renderer, GLFW, EGL"), gap=140)
d.row(P("simulation", ["engines, cells, scenario files", "robotik-simulation"], minw=250), lib("MuJoCo", "and a YAML reader"), gap=140)
d.row(P("autonomy", ["skills, beliefs, plans, missions", "robotik-autonomy"], minw=250), lib("Kairos", "and BlackThorn"), gap=140)
d.row(P("runtime", ["joints, sensors, moves", "robotik-runtime"], minw=250), lib("Pinocchio", "and Ruckig"), gap=140)
d.link("viewer", "simulation", "use", "draws its world")
d.link("simulation", "autonomy", "use", "plays a mission")
d.link("autonomy", "runtime", "use", "commands a robot")
d.link("viewer", "OpenGL", "use")
d.link("simulation", "MuJoCo", "use")
d.link("autonomy", "Kairos", "use")
d.link("runtime", "Pinocchio", "use")
d.save()

d = Packages("src/runtime", "src/runtime: what runs on the robot",
             "UML package diagram. Robot uses Motion, Sensors and Mobility, and Common. Kinematics.cpp alone includes Pinocchio, RobotModelFile.cpp alone includes pugixml, Motion/Ruckig alone includes Ruckig. Hal has no source: its headers are interfaces.")
d.row(lib("Pinocchio", "Kinematics.cpp only"), P("Robot", ["RobotRuntime, RobotTeam", "Joints, Kinematics"]), lib("pugixml", "RobotModelFile.cpp only"), gap=70)
d.row(P("Robot/Mobility", ["MobileBase", "WheelOdometry"]), P("Robot/Motion", ["JointMove, LinearMove", "TimeLaw.hpp (private)"]), P("Robot/Sensors", ["Camera, Imu", "RangeScanner"]), gap=70)
d.row(P("Common", ["Condition, Text.hpp (private)", "Mobility/, Estimation/, Os.cpp"]), P("Robot/Motion/Ruckig", ["RuckigLaw.cpp"]), lib("Ruckig", "RuckigLaw.cpp only"), gap=70)
d.link("Robot", "Pinocchio", "use")
d.link("Robot", "pugixml", "use")
d.link("Robot", "Robot/Mobility", "use", "a base as a device")
d.link("Robot", "Robot/Motion", "use", "limits, meter")
d.link("Robot", "Robot/Sensors", "use", "owns them")
d.link("Robot/Mobility", "Common", "use", "WheelLayout")
d.link("Robot/Motion", "Robot/Motion/Ruckig", "use", "TimeLaw")
d.link("Robot/Motion/Ruckig", "Ruckig", "use")
d.save()

d = Packages("src/autonomy", "src/autonomy: what decides",
             "UML package diagram. Mission uses Dialog, Planning, Grafcet and Skills. Planning uses Skills and is the interface of Kairos, which Planning/Kairos alone includes. SkillNodes.cpp, TreeFile.cpp and TreeText.hpp include BlackThorn. Grafcet includes TimedPetriNet.")
d.row(P("Mission", ["Mission, Supervisor (private)", "MethodRunner, Inquiry (private)"]))
d.row(P("Dialog", ["Conversation, Tools"]), P("Planning", ["Knowledge, PlanExecutor", "PlanningEngine.hpp (private)"]), P("Grafcet", ["GrafcetController"]), gap=100)
d.row(P("Beliefs", ["Beliefs.cpp, Context.cpp", "BeliefQueries.hpp (private)"]), P("Skills", ["SkillScheduler", "ObjectSkills, SkillNodes"]), P("Planning/Kairos", ["KairosPlanner.cpp"]), gap=80)
d.row(P("Perception", ["CameraDetector", "PersonTracker"]), lib("BlackThorn", "behavior trees"), lib("Kairos", "KairosPlanner.cpp only"), gap=90)
d.link("Mission", "Planning", "use", "plans")
d.link("Mission", "Dialog", "use", "listens, answers")
d.link("Mission", "Grafcet", "use", "or runs a GRAFCET")
d.link("Dialog", "Planning", "use", "gives goals")
d.link("Planning", "Skills", "use", "runs them")
d.link("Planning", "Planning/Kairos", "use", "PlanningEngine")
d.link("Planning/Kairos", "Kairos", "use")
d.link("Beliefs", "Perception", "use", "take a Detection")
d.link("Skills", "BlackThorn", "use", "nodes of a tree")
d.save()

d = Packages("src/simulation", "src/simulation: the folders and what they hide",
             "UML package diagram. Learning uses Package. Package uses Scenario, Story, Faults and Cell. Cell uses Scene and Backends. Scenario uses Config. Backends/Mujoco alone includes MuJoCo, Config alone includes the YAML reader. Package/Plugin loads the libraries of the plugins.")
d.row(P("Learning", ["EnvironmentPool"]), P("Package/Plugin", ["PluginManager.hpp (private)", "loads their libraries"]), gap=150)
d.row(P("Story", ["Story", "StoryQueries"]), P("Package", ["Simulation, SimulatedMission", "Play, RunReport"]), P("Scenario", ["World, Scenario", "MissionFile.hpp (private)"]), gap=110)
d.row(P("Faults", ["Faults"]), P("Cell", ["RoboticCell, CellPhysics.hpp", "Grasp/GraspModel.hpp (private)"]), P("Config", ["ConfigNode"]), gap=110)
d.row(P("Scene", ["RobotScene, SceneFeed", "ModelFile.hpp (private)"]), P("Backends", ["Mujoco/, Kinematic/", "External/"]), lib("YAML", "ConfigNode.cpp only"), gap=90)
d.row(P("Assets", ["AssetPack", "AssetResolver"]), lib("MuJoCo", "Backends/Mujoco/ only"), gap=140)
d.link("Learning", "Package", "use", "an episode")
d.link("Package/Plugin", "Package", "use", "a scenario logic")
d.link("Package", "Story", "use", "people")
d.link("Package", "Scenario", "use", "reads files")
d.link("Package", "Faults", "use")
d.link("Package", "Cell", "use", "owns the cell")
d.link("Scenario", "Config", "use", "reads keys")
d.link("Config", "YAML", "use")
d.link("Cell", "Scene", "use")
d.link("Cell", "Backends", "use", "physics")
d.link("Backends", "MuJoCo", "use")
d.link("Scene", "Assets", "use", "finds a model")
d.save()

d = Uml("src/viewer", "src/viewer: the 3D view",
        "UML class diagram. Mosaic holds one RenderedScene per tile. Viewer owns a window and a Mosaic. OffscreenGpu gives an OpenGL context without a window. RenderedScene attaches to a SceneFeed, draws with the Compages renderer, and gives a RenderedCamera its pictures. Pictures.hpp, private, turns pixels into an image.")
d.row(C("Viewer", ["GLFW window"], minw=170), C("OffscreenGpu", ["EGL, Linux only"], minw=170), C("RenderedCamera", ["a robot camera"], minw=170))
d.row(C("Mosaic", ["one scene per tile"], minw=170), C("RenderedScene", ["+ attach(feed)", "+ render()", "+ takePicture()"], minw=200), C("SceneFeed", ["simulation/Scene"]), gap=110)
d.row(C("Pictures.hpp", ["pixels to an Image"], stereo="private"), C("Compages renderer", [], kind="lib", stereo="library"), gap=150)
d.link("Viewer", "Mosaic", "use", "draws")
d.link("Mosaic", "RenderedScene", "compose", "1..*")
d.link("RenderedScene", "SceneFeed", "use", "reads")
d.link("RenderedCamera", "RenderedScene", "use", "asks a picture")
d.link("RenderedScene", "Compages renderer", "use")
d.link("Mosaic", "Pictures.hpp", "use")
d.save()

d = Packages("apps", "apps: the programs",
             "UML package diagram. sim and run use host, the headless run they share. sim uses robotik-viewer, host and gen use robotik-simulation. sim and run link the extensions.")
d.row(P("sim", ["robotik-sim: the window"], minw=230), P("run", ["robotik-run: the command line"]), P("extensions", ["llm-http, prolog"]), gap=70)
d.row(P("robotik-viewer", ["the 3D view"], id="viewer"), P("host", ["robotik-host: the headless run", "ExternalServer: the TCP socket"]), P("gen", ["robotik-gen: a robot as C++"]), gap=70)
d.row(P("robotik-simulation", ["missions, scenario files, plugins"], id="simulation", minw=620))
d.link("sim", "viewer", "use", "draws")
d.link("run", "host", "use", "runHeadless")
d.link("sim", "host", "use", "--headless")
d.link("run", "extensions", "use", "registers")
d.link("viewer", "simulation", "use", "SceneFeed")
d.link("gen", "simulation", "use", "loadWorld")
d.link("host", "simulation", "use", "playRun")
d.save()

d = Packages("apps/sim", "apps/sim: the simulator",
             "UML package diagram. main opens the window and calls MainLoop. MainLoop steps App and draws the Workspace. Workspace places the Panels. Panels show the Views. Panels and Views use the widgets of UI, and read App. App holds the run and the state of the panels.")
d.row(P("main, MainLoop", ["one turn: events, step, draw"], id="loop", minw=250), P("Display", ["Window, SimFrame", "CameraPictures, UiScreenshot"]), gap=110)
d.row(P("App", ["the run, UiState"], minw=200), P("Workspace", ["menus, run bar, layouts"], minw=230), gap=150)
d.row(P("Panels", ["Scene, Robot, Planner", "Timeline, Inspector..."], minw=230), P("Views", ["GraphView, GrafcetView", "FlowshopView, SkillView"], minw=230), gap=130)
d.row(P("UI", ["Ui.hpp: every panel by name", "Widgets, Colors, Syntax"], minw=230), lib("Dear ImGui", "and ImPlot"), gap=130)
d.link("loop", "Display", "use", "one image")
d.link("loop", "App", "use", "steps")
d.link("loop", "Workspace", "use", "draws")
d.link("Workspace", "Panels", "use", "places")
d.link("Panels", "Views", "use", "show")
d.link("Panels", "UI", "use")
d.link("Views", "UI", "use")
d.link("UI", "Dear ImGui", "use")
d.save()

d = Packages("extensions", "extensions: what a program may add",
             "UML package diagram. llm-http implements the LanguageModel of Autonomy/Dialog with cpp-httplib. prolog implements the InferenceEngine of Autonomy/Planning with SWI-Prolog. A program registers each one at its start.")
d.row(P("your program", ["main()"], kind="yours", id="app", minw=220))
d.row(P("llm-http", ["addHttpLanguageModels()"]), P("prolog", ["addPrologRules()"], minw=230), gap=200)
d.row(P("Autonomy/Dialog", ["LanguageModel"]), lib("cpp-httplib", "OpenSSL, JSON"), P("Autonomy/Planning", ["InferenceEngine"]), lib("SWI-Prolog", "optional"), gap=60)
d.link("app", "llm-http", "use", "registers")
d.link("app", "prolog", "use", "registers")
d.link("llm-http", "Autonomy/Dialog", "realize")
d.link("llm-http", "cpp-httplib", "use")
d.link("prolog", "Autonomy/Planning", "realize")
d.link("prolog", "SWI-Prolog", "use")
d.save()

d = Uml("bindings/c", "bindings/c: RobotIK from another language",
        "UML class diagram. PyRobotIK calls robotik_c.h and robotik_viewer_c.h. robotik_c.h gives handles on a StandaloneRobot, a StandaloneSimulation and an EnvironmentPool. robotik_viewer_c.h makes the views that these objects open.")
d.row(C("PyRobotIK", ["ctypes"], kind="yours", minw=200), C("Rust, Julia, C#", ["any language that calls C"], kind="future"), gap=150)
d.row(C("robotik_c.h", ["rk_robot_*", "rk_simulation_*, rk_run", "rk_pool_*"], stereo="C interface", minw=300), C("robotik_viewer_c.h", ["rkv_window_open", "rkv_offscreen_open", "rkv_maker"], stereo="C interface", minw=220), gap=110)
d.row(C("StandaloneRobot", []), C("StandaloneSimulation", []), C("EnvironmentPool", []), C("Viewer", [], minw=130), gap=40)
d.link("PyRobotIK", "robotik_c.h", "use")
d.link("PyRobotIK", "robotik_viewer_c.h", "use")
d.link("robotik_c.h", "StandaloneRobot", "use")
d.link("robotik_c.h", "StandaloneSimulation", "use")
d.link("robotik_c.h", "EnvironmentPool", "use")
d.link("robotik_viewer_c.h", "Viewer", "use")
d.save()
