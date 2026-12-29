# 🦆 MicroDuck

A Pollen Robotics Microduck (14 servos, about 25 cm) walks in a small room with the official `velstand` policy: no training is needed. It pushes a toy box, tours the room, and follows the panel. The body comes from [microduck_rl](https://github.com/pollen-robotics/microduck_rl) (branch `develop`, Apache-2.0), the policy from [microduck-policies](https://huggingface.co/pollen-robotics/microduck-policies) (Apache-2.0). 

The STL meshes are **CC BY-NC-SA 4.0**: they are not committed, `plugin.yaml` credits them.

## 🔨 Build and run

To run Pollen's own services with the same commands as the real robot, follow [Install the Pollen MicroDuck simulator](../../doc/guides/install-microduck-simulator.md). The commands below run the RobotIK demo.

```bash
make robotik_microduck  # fetches its repositories and ONNX Runtime, prepares its data once
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/MicroDuck/scenarios/tour.scenario.yaml --trace
./build/linux-gcc-debug/bin/robotik-sim build/linux-gcc-debug/lib/robotik/plugins/MicroDuck/scenarios/drive.scenario.yaml   # Space: play
```

Without ONNX Runtime or the clone, `make` skips the plugin.

| Scenario | World | What happens |
|----------|-------|--------------|
| `walk_forward` | `flat` | Walk straight for 8 s; the trunk moves more than 0.8 m |
| `tour` | `playground` | Push the toy box, turn left, walk, turn left, walk back (behavior tree) |
| `drive` | `playground` | The panel **Micro Duck** drives the duck until you stop the run (see [The panel](#-the-panel)) |
| `pollen_drive` | `flat` | The panel commands the official Pollen simulator through `robotd`; the backend is `external` |
| `pollen_walk_forward` | `flat` | Command eight seconds of walking through `robotd`; assert the external body's height and displacement |

## ▶ Control the official Pollen simulator

First follow [the installation guide](../../doc/guides/install-microduck-simulator.md). Run these commands from the RobotIK repository root. Start the Pollen simulator, then build the plugin and the hosts:

```bash
.cache/microduck-env/duck-sim up
make robotik_microduck robotik-sim robotik-run
```

Open the panel scenario:

```bash
./build/linux-gcc-debug/bin/robotik-sim build/linux-gcc-debug/lib/robotik/plugins/MicroDuck/scenarios/pollen_drive.scenario.yaml
```

Press Space to start. Drive the duck from the panel **Micro Duck** (see [The panel](#-the-panel)). The panel starts at zero velocity. Use **Stop** in the panel to request zero velocity. Use **Pause** in the toolbar to pause RobotIK. Close the window when finished.

If the Pollen simulator does not run, the run fails at once (`duck.connected = 0`). Click **Open the Pollen simulator window** in the panel. The plugin runs `duck-sim up` with `DUCK_SIM_VIEWER=1` in its own session, so Pollen's MuJoCo window opens beside RobotIK and stays open when RobotIK closes. The panel shows "starting" while `up` builds and starts the daemons, then "ready". Press Replay (Ctrl+R) to connect. The output of `up` goes to `.cache/microduck-env/robotik-launch.log`. When Pollen already runs, the button restarts it with its window: `up` first stops the running simulator, so the run loses its link; press Replay after.

The scenario selects `physics: { backend: external }`. The plugin connects to Pollen directly, so omit the host's `--external` option. That option accepts RobotIK's [external session protocol](../../doc/reference/10-external-simulator.md), which differs from Pollen's protocols.

For a finite run without the RobotIK window:

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/MicroDuck/scenarios/pollen_walk_forward.scenario.yaml --trace --report /tmp/pollen-run.json
```

The assertions require a connected transport, a trunk height above 0.09 m, and a displacement above 0.3 m. The checked run moved 1.38 m in eight seconds, with a minimum height of 0.113 m. It requested 0.4 m/s. With the installed policies and body, 0.15 m/s only held the standing posture. The command is a requested velocity; the measured velocity depends on the policy and the simulated motors.

The endpoints are scenario parameters:

| Parameter | Default | Meaning |
|-----------|---------|---------|
| `robot_socket` | `.cache/microduck-env/state/duck-a.sock` | Unix socket of `robotd`, relative to the host's working directory |
| `body_port` | `7801` | TCP port of `duck-body` on `127.0.0.1` |
| `launcher` | `.cache/microduck-env/duck-sim` | Script started by the panel button |
| `launcher_log` | `.cache/microduck-env/robotik-launch.log` | Output of that script |
| `vx`, `vy` | `0` in the panel scenario | Forward and left velocity, m/s |
| `yaw_rate` | `0` | Left turn rate, rad/s |
| `walk_duration` | `0` in the panel scenario | Seconds of walking; zero continues until stopped |

The RobotIK `Walk` skill commands a `pollen_drive` actuator. The transport sends its velocity through `robot.move`, the same JSON-RPC call used on the real robot. Pollen's controller keeps its balance policy and motor loop. The transport reads the body through a second connection and gives its time, base pose, and joints to `ExternalWorld`. The skill never reads that simulation truth. The assertions use it to check the actual movement.

At completion or shutdown, the transport requests zero velocity. Pollen also expires an intent when the client stops renewing it. A lost connection marks the external backend unhealthy and fails the `duck.connected` assertion. A Replay starts a new measurement interval at the current pose; it does not reset Pollen's world.

This adapter needs the simulated body to supply its state. A physical robot needs a separate measurement adapter. The camera and the depth sensor are outside this scenario.

To run the protocol regression checks without installing Pollen:

```bash
python3 tests/scripts/check_pollen.py build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/MicroDuck
```

These checks use local fake peers. They check rejected commands, incompatible protocols, incomplete samples, connection loss, and stops on exit. They also check that a stationary body fails the displacement assertion.

## 🎮 The panel

The panel **Micro Duck** is the same for the scenarios in RobotIK and for the Pollen scenarios.

- **Walk command**: sliders for forward, sideways, and turning speeds, and **Stop**.
- **Keys**: click the panel first. The keys act only while the panel has the keyboard focus, so they do not move the 3D camera.
  The arrows walk forward or back and turn. B and N step left and right. A walk key gives a fixed speed (0.3 m/s, 0.2 m/s, 0.8 rad/s); releasing it stops the duck.
  I/K, J/L and U/O turn the head (pitch, yaw, roll). The keys have the same place on AZERTY and QWERTY keyboards.
- **Activities** (a grid of buttons): **Spin**, **Square**, **Circle** and **Side steps** are skills. Each one preempts `Walk` on the same resource, plays its moves, and gives the body back to `Walk`. **Cancel the activity** stops it.
- **Quack**: Quack, Hello, Ask, Honk, Coo and Bwep. With Pollen, `robotd` plays the sound of its voice bank on the speaker of the computer (`robot.sound`). RobotIK has no audio: the panel shows the sound for 1.5 s.
- **Head**: neck pitch, head pitch, head yaw, and head roll, as offsets from the home posture (±34°). In RobotIK the offsets go into the head command of the policy observation. With Pollen they go to `robot.head`.
- **Speeds**: the commanded and measured forward speeds over the last ten seconds. The measured speed comes from the ground truth of the trunk; it is shown, never given to a skill.

The activities use speeds inside `max_command` of the policy (0.4 m/s, 0.3 m/s, 1.0 rad/s). Below about 0.2 m/s forward, the policy holds a standing posture instead of walking.

## 📁 The files

```text
data/microduck/     the duck: URDF, meshes, walk.onnx, walk.yaml, pack.yaml
                    (made by prepare_assets.py, gitignored)
data/playground/    the room: one URDF (walls, sofa, pouf, shelf, rug), pack.yaml
worlds/             flat.world.yaml, playground.world.yaml (written by hand)
scenarios/          walk_forward, tour, drive and their behavior trees
src/                DuckPolicy (ONNX), DuckSkills (Stand, Walk), DuckScenario, Plugin
                    DuckDriver (what the panel drives: commands, activities, speeds)
                    PollenLink (socket transport), PollenScenario (external scenarios)
```

The room is one fixed body of MuJoCo: the duck bumps into its walls and furniture for real. The toy box is a prop that the scenario makes rigid (`physics.overrides: { toy: rigid }`): a free body of 80 g that the duck pushes. The rug is drawn only.

## ⚙ How it works

- **Physics.** `DuckScenario::setup` tunes `Simulation::physicsOptions()`: a
  floating base, no gravity compensation, the 5 ms step of the training,
  and `exact_inertia` to keep the rotor armature (0.0018) and the damping
  (0.053) of the small servos; the default floors (0.1 and 0.5) would make
  the legs unusable. The core then builds the physics with the room and
  the box, as for any other world.
- **Clock.** The plugin owns the clock: it steps the simulation every 5 ms,
  and a walk skill runs the policy every 4 steps (50 Hz) on the IMU and the
  joint encoders only. Ground truth only feeds the metrics.
- **Policy.** Observation 61, action 14, in the order of the official
  policies: gyro, projected gravity, joint position minus home, joint
  velocity, previous action, then the command (forward, left, yaw, and
  zeros for the head and the trunk pose). Target of a joint: action + home.
- **Skills.** `Stand` holds the home posture for one IMU sample (longer, the
  duck sits down). `Walk` runs the policy with the command of the panel;
  `Forward` and `TurnLeft` with a fixed command (scenario parameters
  `forward_speed`, `forward_duration`, `turn_rate`, `turn_duration`). The
  policy keeps its last action from one walk to the next.
- **A fall.** A tilt does not fail a walk: this policy is trained to stand
  back up. A walk fails only when the IMU is lost, and the joints then go
  to damping mode.

## 🦿 PD actuators

The policy was trained with the BAM motor model (XL330, voltage, friction). This plugin uses the PD gains of the MuJoCo file (`kp` 0.55, `kd` 0, joint damping 0.053, torque limit 0.96 N·m), the same fallback as `infer_policy.py --no-bam`. The duck then walks slower than asked: 0.4 m/s gives about 0.14 m/s, 0.25 m/s about 0.09 m/s, and 0.15 m/s only holds the stand. A BAM actuator would be the closer match to training.

Metrics: `duck.height_min` (m), `duck.distance` (m, path length in the plane, sway included), `duck.displacement` (m, from the start to now).

The official policy set can also sit, pick an object from the floor, roll, kick a ball and skate. This plugin only loads the walk (`velstand`).
