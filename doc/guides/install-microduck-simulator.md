# 🦆 Install the Pollen MicroDuck simulator

[⏫ Guides](README.md)

This guide installs Pollen's MicroDuck simulator and checks that it runs alone, before RobotIK drives it. The simulator has two programs. `robotd` is Pollen's robot service: it runs the walking policies and accepts the same commands as the real robot. `duck-body` is a Python program that replaces the real body with a body simulated in MuJoCo. See [Pollen's simulation guide](https://github.com/pollen-robotics/microduck/blob/main/docs/robot/simulation.md) for the upstream commands.

The original scenarios of the [RobotIK MicroDuck demo](../../demos/MicroDuck/README.md) run their controller inside RobotIK. The `pollen_drive` and `pollen_walk_forward` scenarios use these external services. You can install the Pollen simulator before building the demo.

## 📦 Requirements

Use Linux with Git, curl, a C/C++ compiler, `make`, and Python 3. For the window, use a graphical session with an OpenGL driver. The first installation needs access to GitHub, PyPI, the Rust servers, and Hugging Face.

These steps install Rust, `uv`, and Python 3.12 inside the project. `uv` manages Python environments and installs Python packages. The system Python and the shell configuration stay unchanged. Docker and administrator access are not required.

The installation was checked on Fedora 44 with these versions:

| Component | Version checked |
|-----------|-----------------|
| `microduck` | [`600d1236da80`](https://github.com/pollen-robotics/microduck/commit/600d1236da80cde78352cdf07cb6efb3da3f2020) |
| `microduck_rl` | [`e3b30dda7017`](https://github.com/pollen-robotics/microduck_rl/commit/e3b30dda70177647781a87e5b37ee48e658cc756), from `develop` |
| Rust | 1.100.1 |
| Python | 3.12.16 |
| MuJoCo | 3.10.0 |
| ONNX Runtime | 1.28.0 |
| Official policies | `v10` |

## 📁 1. Prepare the folders

Run the commands from the RobotIK repository root. Keep the same shell for the installation.

```bash
export DUCK_ENV="$PWD/.cache/microduck-env"
export CARGO_HOME="$DUCK_ENV/cargo"
export RUSTUP_HOME="$DUCK_ENV/rustup"
export UV_CACHE_DIR="$DUCK_ENV/uv-cache"
export UV_PYTHON_INSTALL_DIR="$DUCK_ENV/python"
export PATH="$CARGO_HOME/bin:$DUCK_ENV/bin:$PATH"
export CARGO_BUILD_JOBS=4
export CARGO_NET_GIT_FETCH_WITH_CLI=true
mkdir -p "$DUCK_ENV/downloads"
```

If `external/microduck` is absent, clone it and select the checked revision:

```bash
git clone https://github.com/pollen-robotics/microduck.git external/microduck
git -C external/microduck checkout 600d1236da80cde78352cdf07cb6efb3da3f2020
```

RobotIK may already provide `external/microduck_rl` through its build system. Keep that checkout if it exists. If it is absent, run:

```bash
git clone --branch develop https://github.com/pollen-robotics/microduck_rl.git external/microduck_rl
git -C external/microduck_rl checkout e3b30dda70177647781a87e5b37ee48e658cc756
```

Check the revisions of both repositories:

```bash
git -C external/microduck rev-parse HEAD
git -C external/microduck_rl rev-parse HEAD
```

If an existing checkout differs, check its upstream instructions before using this recipe. Do not replace local changes.

## 🔨 2. Install Rust and Python

Download the official installers:

```bash
curl --fail --location --retry 2 https://sh.rustup.rs \
    --output "$DUCK_ENV/downloads/rustup-init.sh"
curl --fail --location --retry 2 https://astral.sh/uv/install.sh \
    --output "$DUCK_ENV/downloads/uv-install.sh"
```

Install the tools in the project:

```bash
sh "$DUCK_ENV/downloads/rustup-init.sh" -y --no-modify-path \
    --profile minimal --default-toolchain 1.100.1
UV_UNMANAGED_INSTALL="$DUCK_ENV/bin" sh "$DUCK_ENV/downloads/uv-install.sh"
```

This procedure expects a new virtual environment, a folder with its own Python and packages. If `.venv` already exists, inspect it before changing its packages.

```bash
uv venv --python 3.12 external/microduck_rl/.venv
```

Install the dependencies used by the body simulator:

```bash
uv pip install --python external/microduck_rl/.venv/bin/python \
    'mujoco==3.10.0' 'numpy==2.4.3' 'onnxruntime==1.28.0'
uv pip install --python external/microduck_rl/.venv/bin/python \
    --no-deps --editable external/microduck_rl
```

`--no-deps` limits this installation to simulation. It omits the reinforcement learning tools, PyTorch, and the CUDA packages. For training, follow the [microduck_rl instructions](https://github.com/pollen-robotics/microduck_rl) in a separate environment.

Check that Python can load the simulator:

```bash
external/microduck_rl/.venv/bin/python -m mjlab_microduck.sim.body_server --help
```

## 🔨 3. Build the services and fetch the policies

```bash
cargo build --locked --manifest-path external/microduck/Cargo.toml \
    -p robotd -p robotctl -p tof -p sounds -p configd -p updater
sh external/microduck/scripts/seed-policies.sh "$DUCK_ENV/state/policies"
```

The services stay in `external/microduck/target/debug/`.
The policies are the trained networks that make the duck stand and walk.
The seed script fetches the official set from Hugging Face.

## ▶ 4. Create a launcher

Save this launcher so that later shells use the same environment:

```bash
cat > "$DUCK_ENV/duck-sim" <<'SH'
#!/bin/sh
set -eu
ENV_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
PROJECT_DIR=$(CDPATH= cd -- "$ENV_DIR/../.." && pwd)
export CARGO_HOME="$ENV_DIR/cargo"
export RUSTUP_HOME="$ENV_DIR/rustup"
export PATH="$CARGO_HOME/bin:$ENV_DIR/bin:$PATH"
export CARGO_NET_GIT_FETCH_WITH_CLI=true
export CARGO_BUILD_JOBS="${CARGO_BUILD_JOBS:-4}"
export DUCK_SIM_STATE="${DUCK_SIM_STATE:-$ENV_DIR/state}"
export DUCK_SIM_RL="${DUCK_SIM_RL:-$PROJECT_DIR/external/microduck_rl}"
exec "$PROJECT_DIR/external/microduck/scripts/duck-sim" "$@"
SH
chmod +x "$DUCK_ENV/duck-sim"
```

The launcher and the service files live under `.cache/`, which Git ignores.
The project path must be short enough for Unix sockets: their paths must fit within about 108 bytes. If necessary, set `DUCK_SIM_STATE` to a shorter private directory before starting the simulator.

## ✅ 5. Start and check the duck

```bash
.cache/microduck-env/duck-sim up
.cache/microduck-env/duck-sim status
.cache/microduck-env/duck-sim realtime
```

A MuJoCo window opens. The duck starts seated, then stands through the official policies.
The verified run reported:

```text
robot     healthy
  loop      50.0 of 50.0 Hz · 988 ticks · 0 missed · last 13 ms ago
```

The trunk height was 0.116 m, and the simulation ran at 1.00 times real time.
The tick count and the height vary between runs.

Read the complete health report with:

```bash
.cache/microduck-env/duck-sim ctl health
```

The `units` section can say `stopped`: this mode runs plain processes rather than systemd services.
Check `robot healthy` and the loop frequency to judge the running controller.

Stop the simulator with:

```bash
.cache/microduck-env/duck-sim down
```

For a run without a window, start it with:

```bash
DUCK_SIM_VIEWER=0 .cache/microduck-env/duck-sim up
```

The window, the standing policy, and a run without a window were checked.

## 🐞 Installation errors

If Git rewrites GitHub HTTPS addresses to SSH and cloning fails, use HTTPS for this shell:

```bash
export GIT_CONFIG_GLOBAL=/dev/null
```

This bypasses the global Git configuration. Keep `CARGO_NET_GIT_FETCH_WITH_CLI=true` so Cargo uses the same setting.
If later starts need to fetch dependencies, export both settings before running the launcher.

If the body does not start, read `.cache/microduck-env/state/body.log`.
The controller log is `.cache/microduck-env/state/duck-a.log`.
If the world cannot keep real time, stop it and try `DUCK_SIM_VIEWER=0`.

An execution sandbox may refuse TCP or Unix sockets with `Operation not permitted`.
Run the launcher from a local terminal with access to the graphical session and local sockets.

## 🔗 Control it from RobotIK

The body listens on TCP port 7801 by default.
The controller accepts JSON-RPC requests on `.cache/microduck-env/state/duck-a.sock`.
The launcher directs `robotctl` to that socket through its `ctl` command.
Camera streaming and remote account access are outside this installation.

The MicroDuck plugin provides `pollen_drive` for panel control and `pollen_walk_forward` for a finite run with assertions.
Follow [Control the official Pollen simulator](../../demos/MicroDuck/README.md#-control-the-official-pollen-simulator) to build and run them.
The adapter sends commands through `robotd` and feeds the body measurements to RobotIK's `external` backend.
