# 🎲 Pick and place RL

[⏫ Case studies](README.md)

Reinforcement learning (RL) teaches a robot by trial and error: the robot acts, gets a reward, and a learning algorithm changes its policy so that the reward grows. It needs thousands of episodes, so the simulation must run many copies of the world at once, faster than real time, and give the same result when an episode is played again. This demo checks exactly that on the cell of [Pick and place](pick-and-place.md): 16 copies of the cell, 8 threads, a reward, and a replay that must give the same numbers. Training a real PPO or SAC policy is not the goal here: the demo tests the infrastructure, and the learning algorithm is yours.

## ▶ Watch it

```bash
./build/linux-gcc-debug/bin/robotik-demo-pick-and-place-rl --policy converged --envs 16 --threads 8 --episodes 32 --log episodes.json
```

```text
converged policy: 32/32 delivered, mean return 42.46
16 environments on 8 threads: 2112 steps in 1.31 s (1608.87 steps/s, 160.89x real time)
episodes: episodes.json
replay on 1 thread: identical
```

The `converged` policy is written by hand, as a trained policy would act: it delivers the cube in every episode. The last line is the test: the 32 episodes are played again on one thread, and every step gives the same numbers as on 8 threads. Each episode has its own seed, printed in the table above these lines, so a single episode can be played again.

## 🔍 How it works

- An `Environment` gives an observation, takes an action, and returns a reward and the end of the episode. `EnvironmentPool` holds many environments and steps them on a pool of threads.
- The scenario `pick_and_place_rl` lives in the PickAndPlace plugin, beside the behavior tree scenarios (submenu **Reinforcement learning** of the **Demos** menu). Its entry in `plugin.yaml` has `clock: plugin`: the plugin `update` advances the simulation.
- The pool and the plugin share `PickPlaceControl.cpp`: the same control in the simulator and in the program.

[Build reinforcement learning environments](../guides/reinforcement-learning.md) explains the environments, the spaces, the end of an episode and the pool.

## 🧪 Try this

Give the robot a random policy, the starting point of every learning algorithm:

```bash
./build/linux-gcc-debug/bin/robotik-demo-pick-and-place-rl --policy random --envs 16 --threads 8 --episodes 32 --no-replay
```

```text
  15        1  15503939052032821867   -23.36     100  time limit
random policy: 0/32 delivered, mean return -28.46
16 environments on 8 threads: 3200 steps in 5.10 s (627.90 steps/s, 62.79x real time)
```

No cube reaches the box, and every episode ends at the time limit with a negative return. The distance between -28 and +42 is what a learning algorithm must climb. `--train` shows the shape of such a climb without a real algorithm: it mixes the random policy with the scripted one, and moves the mix toward the scripted policy as the run goes on. Plug your own algorithm on `Environment` to climb it for real.

## 🔗 See also

- [Build reinforcement learning environments](../guides/reinforcement-learning.md): the API, step by step.
- [Fly brain](fly-brain.md): the same agent interface with a brain of neurons.
- [PyRobotIK](https://github.com/Lecrapouille/PyRobotik): the environments from Python.
