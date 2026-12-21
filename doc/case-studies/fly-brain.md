# 🪰 Fly brain

[⏫ Case studies](README.md)

Can a model of a real brain drive a robot? A fly a hundred times larger than life (about 28 cm) must reach a yellow cube of food between two obstacles. Its brain is no rule written for robots: it is the network of integrate-and-fire neurons of Shiu et al. 2024, which can load the wiring of the brain of a real fly (the FlyWire connectome). The brain gets 9 numbers from the eyes and returns 3 numbers: go forward, turn, climb. It knows nothing else: no MuJoCo, no Compages, no URDF. [Video](https://youtu.be/ao2lA3Rlmrc?si=DECtcn7l44Q-iMCo).

![The fly between two obstacles, at 4 s, with the beams of its eyes and its trail; the food is the yellow cube.](images/fly-brain.png)

## ▶ Watch it

```bash
./build/linux-gcc-debug/bin/robotik-run build/linux-gcc-debug/lib/robotik/plugins/FlyBrain/scenarios/fly_obstacle_avoidance.scenario.yaml
```

```text
[PASS] fly.reached  (fly.reached = 1)
[PASS] (< time 40)  (time = 8.07)
[PASS] default                  seed=123456 controller succeeded at 8.07 s  time=8.07
fly_obstacle_avoidance: 1/1 runs passed
```

In the simulator (**Demos → Fly brain**), the **Fly brain** panel shows the state of the brain and chooses it: the small circuit, or the FlyWire connectome (loaded in the background, a few seconds). The **Cameras** panel shows what each eye sees.

## 🔍 How it works

![Sensors, observation, brain, action, controller, body.](images/fly-brain-chain.svg)

Every 10 ms, the eyes, the altitude and the direction of the food become an observation of 9 numbers. The brain turns them into firing rates on its input neurons, integrates the network for 10 ms, and reads the spikes of its output neurons as an action. Two brains share this interface: a reflex rule, and the neurons of Shiu et al. Without the FlyWire files, the network is a small circuit of 13 neurons with the same equations; with them (`--edges`, `--binding`), it is the connectome.

This is the pattern of an agent in RobotIK: the brain sees only an observation and returns an action (`Agent`, `AgentObservation`, `AgentAction`), so the same brain could drive another body. Flight is plain kinematics: the wings, the legs and the neck are a posture, not a wind tunnel. The flight model is the robot backend (`FlyBackend`), the brain is the agent that the scenario logic runs. The beams of the eyes and the trail are decorations: grasping, range sensors and the truth ignore them.

The neuron, its constants and its equations are in [demos/FlyBrain/README.md](../../demos/FlyBrain/README.md).

## 🧪 Try this

The program `robotik-demo-fly` runs the same fly without the simulator. Compare the two brains, then run eight flies at once:

```bash
./build/linux-gcc-debug/bin/robotik-demo-fly --brain reflex     # 1 / 1 episodes reached the target (seed 123456, reflex brain)
./build/linux-gcc-debug/bin/robotik-demo-fly                    # 1 / 1 episodes reached the target (seed 123456, Shiu brain)
./build/linux-gcc-debug/bin/robotik-demo-fly --headless --envs 8 --episodes 8 --seed 123456
./build/linux-gcc-debug/bin/robotik-demo-fly --view             # a window
```

Both brains find the food. The reflex is a formula of a few lines; the network finds the same path with spikes. The reflex is the test of the loop: if the reflex fails, the bug is in the observation or in the controller, not in the neurons.

## 🔗 See also

- [Build reinforcement learning environments](../guides/reinforcement-learning.md): the same agent interface, and many environments at a time.
- [Backends](../architecture/07-backends.md): a flight model in the place of a physics engine.
