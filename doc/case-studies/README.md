# 🎬 Case studies: the demos

[⏫ Documentation](../README.md)

Each demo is a plugin in `demos/` (the tutorial plugin HelloWorld is in `doc/tutorials/HelloWorld/`). Each one asks **one question** about a robot (does the cube still reach the box when the camera fails? did the painter knock its easel over?) and answers it with the assertions of its scenarios, so each demo is also a test. Each page starts with the situation, shows a real run, explains how it works, and ends with something to try: a value to change, a fault to add, and the output it gives.

| Plugin | Idea | Scenarios | Experiment | Extra program |
|--------|------|-----------|------------|---------------|
| [HelloWorld](hello-world.md) | Learn the API, one lesson per scenario | hello, wave, reach, skills | `hello_experiment` | — |
| [PickAndPlace](pick-and-place.md) | Perception + skills + behavior tree or PDDL planner + faults | nominal, faults, pddl, pddl_faults, pabt | `pick_and_place_experiment` | — |
| [Painter](painter.md) | Free bodies, trajectories in files, "nothing moved", planned layers | painter, painter_pddl | `painter_experiment` | — |
| [LineFollower](line-follower.md) | Mobile robot, localisation, control loop | line_follower | — | `robotik-demo-line-follower` |
| [Holonomic grid](holonomic-grid.md) | Mecanum and Kiwi wheels from one table, goal chosen with a click, an arm on the base | grid_mecanum, grid_kiwi, grid_mecanum_arm | — | — |
| [PickAndPlace RL](pick-and-place-rl.md) | RL environment, parallel pool | pick_and_place_rl | — | `robotik-demo-pick-and-place-rl` |
| [FlyBrain](fly-brain.md) | A biological brain as an agent | fly_obstacle_avoidance | — | `robotik-demo-fly` |
| [HumanoidWalk](humanoid-walk.md) | A walking policy learned elsewhere (ONNX), on a floating base | walk_circle | — | — |
| [HumanoidWalk: coffee](humanoid-coffee.md) | The same walk under a PDDL plan: a humanoid without hands serves two cups at home | serve_coffee | — | — |
| [DualArm](dual-arm.md) | Two robots, one plan: steps in parallel, required concurrency | conveyor, conveyor_jam, tray | — | — |
| [MicroDuck](micro-duck.md) | A small walking robot in a room: a learned policy, real contacts | walk_forward, tour, drive | — | — |
| [TidyRoom](tidy-room.md) | A robot keeps a room tidy: the nearest toy first, a question, a child who undoes the work | tidy_room | — | — |
| [Reception](reception.md) | People played by a story; a robot that looks at them, greets them and checks their appointment | welcome, check_in, escort | `reception` | — |
| [FactoryLine](../concepts/11-cells-and-factories.md) | Two cells joined by a belt: a factory, its cycle time | load, weld (factory `factories/line.factory.yaml`) | — | — |
| [MachineTending](../tutorials/10-find-the-bottleneck.md) | One arm feeds two machines: the cycle time, the bottleneck, a GRAFCET that cannot block | one_part, two_parts, johnson, wrong_order | — | — |

All demos open from the simulator **Demos** menu, and run with:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/<Plugin>/scenarios/<scenario>.scenario.yaml
```

To write a demo of your own, read [Write a good demo](../guides/write-a-good-demo.md).
