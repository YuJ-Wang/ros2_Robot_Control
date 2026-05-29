#!/usr/bin/env python3

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import mujoco
import mujoco.viewer


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run the FR5 MuJoCo simulation from FR5_SIM/simulation."
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=Path("FR5_SIM/simulation/config/fr5_simulation.json"),
        help="Path to the FR5 simulation JSON config.",
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="Run without the MuJoCo viewer and print final joint positions.",
    )
    parser.add_argument(
        "--seconds",
        type=float,
        default=None,
        help="Simulation duration in seconds in headless mode. Defaults to config value.",
    )
    return parser.parse_args()


def load_config(config_path: Path) -> dict:
    with config_path.open("r", encoding="utf-8") as f:
        return json.load(f)


def main() -> None:
    args = parse_args()
    config_path = args.config.resolve()
    if not config_path.exists():
        raise FileNotFoundError(f"Simulation config not found: {config_path}")

    config = load_config(config_path)
    simulation_root = config_path.parent.parent
    model_path = (simulation_root / config["model_path"]).resolve()
    if not model_path.exists():
        raise FileNotFoundError(f"Simulation model not found: {model_path}")

    joint_names = config["joint_names"]
    home_qpos = config["home_qpos"]
    kp = config["kp"]
    kd = config["kd"]
    damping = config["damping"]
    effort_limits = config["effort_limits"]

    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)

    joint_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) for name in joint_names]
    dof_ids = [model.jnt_dofadr[jid] for jid in joint_ids]
    qpos_ids = [model.jnt_qposadr[jid] for jid in joint_ids]

    for dof_id, value in zip(dof_ids, damping):
        model.dof_damping[dof_id] = max(model.dof_damping[dof_id], value)

    for qpos_id, target in zip(qpos_ids, home_qpos):
        data.qpos[qpos_id] = target
    data.qvel[:] = 0.0
    mujoco.mj_forward(model, data)

    def control_step() -> None:
        mujoco.mj_rnePostConstraint(model, data)
        data.qfrc_applied[:] = 0.0
        for i, dof_id in enumerate(dof_ids):
            q = data.qpos[qpos_ids[i]]
            dq = data.qvel[dof_id]
            tau = data.qfrc_bias[dof_id] + kp[i] * (home_qpos[i] - q) - kd[i] * dq
            limit = effort_limits[i]
            data.qfrc_applied[dof_id] = max(-limit, min(limit, tau))

    if args.headless:
        seconds = args.seconds if args.seconds is not None else float(config["headless_seconds"])
        steps = int(seconds / model.opt.timestep)
        for _ in range(steps):
            control_step()
            mujoco.mj_step(model, data)
        print("Final qpos:", [round(float(data.qpos[idx]), 4) for idx in qpos_ids])
        return

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_JOINT] = True
        while viewer.is_running():
            step_start = time.time()
            control_step()
            mujoco.mj_step(model, data)
            viewer.sync()
            sleep_time = model.opt.timestep - (time.time() - step_start)
            if sleep_time > 0:
                time.sleep(sleep_time)


if __name__ == "__main__":
    main()
