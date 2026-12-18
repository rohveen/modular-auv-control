"""Runs both scenarios, writes plots + metrics.json into results/.

    python run_demo.py
"""
import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from auv.scenarios import CURRENT, GUST, MISSION_SEEDS, run_mission, run_step
from auv.thrusters import NAMES

OUT = Path(__file__).parent / "results"
OUT.mkdir(exist_ok=True)


def step_scenario(noise=True, seed=None):
    log, metrics = run_step(noise=noise, seed=seed)
    t = log["t"]
    heading_deg = np.degrees(np.unwrap(log["eta"][:, 5]))

    fig, ax = plt.subplots(2, 2, figsize=(11, 7), sharex=True)
    ax[0, 0].plot(t, log["ref_depth"], "k--", label="reference")
    ax[0, 0].plot(t, log["depth_raw"], color="tab:blue", alpha=0.35, lw=1, label="measured depth")
    ax[0, 0].plot(t, log["depth_est"], color="tab:orange", lw=1.5, label="Kalman estimate")
    ax[0, 0].plot(t, log["eta"][:, 2], color="k", lw=0.8, label="true depth")
    ax[0, 0].set(ylabel="depth [m]", title="Depth step")
    ax[0, 1].plot(t, np.degrees(log["ref_heading"]), "k--", label="reference")
    ax[0, 1].plot(t, heading_deg, label="heading")
    ax[0, 1].set(ylabel="heading [deg]", title="Heading step")
    ax[1, 0].plot(t, np.degrees(log["eta"][:, 3]), label="roll")
    ax[1, 0].plot(t, np.degrees(log["eta"][:, 4]), label="pitch")
    ax[1, 0].set(ylabel="angle [deg]", xlabel="time [s]", title="Attitude (should stay near 0)")
    for i, n in enumerate(NAMES):
        ax[1, 1].plot(t, log["u_act"][:, i], label=n, lw=1)
    ax[1, 1].set(ylabel="thrust [N]", xlabel="time [s]", title="Thruster forces")
    ax[1, 1].legend(ncol=2, fontsize=7)
    ax[0, 0].axhspan(2.46, 2.54, color="green", alpha=0.12, label="±2% band")
    ax[0, 1].axhspan(58.8, 61.2, color="green", alpha=0.12, label="±2% band")
    for a in ax.flat:
        a.minorticks_on()
        a.grid(which="major", alpha=0.35)
        a.grid(which="minor", alpha=0.12)
    for a in ax.flat[:3]:
        a.legend()
    fig.suptitle("Step response with current (0.18 m/s) + gusts + sensor noise")
    fig.tight_layout()
    fig.savefig(OUT / "step_response.png", dpi=130)
    plt.close(fig)
    np.savetxt(OUT / "step_log.csv",
               np.column_stack([t, log["depth_raw"], log["depth_est"], log["eta"][:, 2],
                                np.degrees(log["ref_heading"]),
                                heading_deg]),
               delimiter=",",
               header="t,depth_raw,depth_est,depth_true,ref_heading_deg,heading_deg",
               comments="")
    return metrics


def waypoint_all(noise=True, seed=None):
    log_c, path, cte_c, sum_c = run_mission(CURRENT, GUST, noise=noise,
                                            seed=MISSION_SEEDS["current"] if seed is None else seed)
    log_n, _, cte_n, sum_n = run_mission((0, 0, 0), 0.0, noise=noise,
                                         seed=MISSION_SEEDS["still"] if seed is None else seed)

    fig, ax = plt.subplots(1, 3, figsize=(15, 4.8))
    ax[0].plot(path[:, 1], path[:, 0], "k--", marker="o", label="planned path")
    ax[0].plot(log_n["eta"][:, 1], log_n["eta"][:, 0], label="no current")
    ax[0].plot(log_c["eta"][:, 1], log_c["eta"][:, 0], label="with current")
    ax[0].set(xlabel="East y [m]", ylabel="North x [m]", title="Path following (top view)")
    ax[0].axis("equal")
    ax[1].plot(log_n["t"], cte_n, label="no current")
    ax[1].plot(log_c["t"], cte_c, label="with current")
    ax[1].set(xlabel="time [s]", ylabel="cross-track error [m]", title="Cross-track error")
    ax[2].plot(log_c["t"], log_c["ref_depth"], "k--", label="reference")
    ax[2].plot(log_c["t"], log_c["eta"][:, 2], label="depth (with current)")
    ax[2].invert_yaxis()
    ax[2].set(xlabel="time [s]", ylabel="depth [m]", title="Depth along mission")
    for a in ax:
        a.legend()
        a.minorticks_on()
        a.grid(which="major", alpha=0.35)
        a.grid(which="minor", alpha=0.12)
    fig.suptitle("Waypoint mission: with current (0.18 m/s) vs no current")
    fig.tight_layout()
    fig.savefig(OUT / "waypoint_mission.png", dpi=130)
    plt.close(fig)
    np.savetxt(OUT / "waypoint_log.csv",
               np.column_stack([log_c["t"], log_c["eta"][:, :3], cte_c]),
               delimiter=",",
               header="t,x,y,depth,cross_track_error",
               comments="")
    return {"with_current": sum_c, "no_current": sum_n}


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--no-noise", action="store_true",
                        help="Disable sensor noise in the simulator")
    parser.add_argument("--seed", type=int, default=None,
                        help="Noise seed for every scenario (default: fixed per-scenario seeds, so runs are reproducible)")
    args = parser.parse_args()
    metrics = {
        "step_response": step_scenario(noise=not args.no_noise, seed=args.seed),
        "waypoint_mission": waypoint_all(noise=not args.no_noise, seed=args.seed),
    }
    (OUT / "metrics.json").write_text(json.dumps(metrics, indent=2))
    print(json.dumps(metrics, indent=2))
