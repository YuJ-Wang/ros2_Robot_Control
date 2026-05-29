# FR5 Simulation

This directory holds the FR5-specific MuJoCo simulation assets used by `FR5_SIM`.

## Structure

- `models/`
  Stores the FR5 MuJoCo model files.
- `config/`
  Stores simulation configuration such as gains and default pose.
- `scripts/`
  Stores simulation entry scripts.
- `scenes/`
  Reserved for task/world scene files.

## Current FR5 model

The main model is:

- `models/fr5.xml`

It references the original Fairino mesh assets in:

- `../../frcobot_ros2/fairino_description/meshes/fairino5_v6/`

This means the model is now organized under `FR5_SIM/simulation`, but still reuses the original mesh files from the workspace.

## Current simulation config

The default runtime config is:

- `config/fr5_simulation.json`

It defines:

- FR5 joint names
- a stable home pose
- PD gains
- damping
- effort limits

## Run the simulation

From the workspace root:

```bash
cd /home/machine-vision/Robotik
python3 FR5_SIM/simulation/scripts/run_fr5_sim.py
```

Headless smoke test:

```bash
cd /home/machine-vision/Robotik
python3 FR5_SIM/simulation/scripts/run_fr5_sim.py --headless
```

## C++ version

There is also a minimal C++ simulation entry under:

- `src/run_fr5_sim.cpp`

To build it:

```bash
cd /home/machine-vision/Robotik/FR5_SIM/simulation
export MUJOCO_ROOT=$HOME/anaconda3/envs/i2dl/lib/python3.11/site-packages/mujoco
cmake -S . -B build
cmake --build build
```

To run the headless C++ version:

```bash
cd /home/machine-vision/Robotik
FR5_SIM/simulation/build/run_fr5_sim_cpp --headless --seconds 0.2
```

To run the viewer version:

```bash
cd /home/machine-vision/Robotik
FR5_SIM/simulation/build/run_fr5_sim_cpp
```

Keyboard controls in the viewer:

- `q / a`: `j1 + / -`
- `w / s`: `j2 + / -`
- `e / d`: `j3 + / -`
- `r / f`: `j4 + / -`
- `t / g`: `j5 + / -`
- `y / h`: `j6 + / -`
- `z`: reset all joint targets to the home pose
- `p`: print the current `target_q`
- `/`: print the keyboard help again

Notes:

- The current C++ version now supports viewer mode and keyboard joint-space control.
- It tracks a joint target `target_q` with a PD torque loop.

## What this gives you now

This is a minimal FR5 MuJoCo simulation layer with:

- a dedicated FR5 model under `FR5_SIM/simulation`
- a reusable simulation config
- a runnable simulation entry script

## Suggested next steps

The next practical additions are:

1. Add a keyboard joint-space controller under `FR5_SIM/controller/`
2. Add task/world scene files under `FR5_SIM/simulation/scenes/`
3. Add a ROS2-MuJoCo bridge under `FR5_SIM/simulation_bridge/`
