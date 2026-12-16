"""Chapter 5 flight matrix. Run from repository root on a dedicated simulator."""

import argparse
import json
from pathlib import Path

from iet_ch5.controllers import make_controller
from iet_ch5.experiments.configuration import (
    build_runtime,
    load_controller_configs,
    load_trajectory,
)
from iet_ch5.runner import run

ROOT = Path(__file__).resolve().parents[1]


def read(p):
    return json.loads(Path(p).read_text())


def task(route, wind=0, stretch=1.0):
    tr = load_trajectory(route)
    for key in ("duration_s", "ramp_s"):
        if key in tr["timing"]:
            tr["timing"][key] *= stretch
    cond = dict(
        id="steady" if wind else "calm",
        kind="wind" if wind else "nominal",
        velocity_nwu_m_s=[wind, 0.0, 0.0],
        duration_s=100.0,
    )
    return dict(
        build_runtime(tr, cond, read("configs/experiments/runtime.json")), disturbance_onset=0.0
    )


def nominal_task(route):
    """Retain the archived nominal suite settings, including inactive wind defaults."""
    condition = read("configs/experiments/case_study.json")["conditions"][0]
    return build_runtime(
        load_trajectory(route), condition, read("configs/experiments/runtime.json")
    )


def fly(name, method, config, runtime, factory=make_controller, seed=0, label=None):
    label = label or runtime["trajectory"]["id"]
    out = args.output / name
    print("START", name, flush=True)
    result = run(
        read(args.local_config),
        {method: config},
        runtime,
        method,
        label,
        out,
        seed=seed,
        controller_factory=factory,
    )
    print("END", name, result.status, result.failure, flush=True)
    if not (out / "log.jsonl").exists():
        raise RuntimeError((out / "failure.txt").read_text())


def train():
    from iet_ch5.learning.ppo import train_all

    train_all(args.output, ROOT / "models/predictors/nonlinear.npz")


def collect():
    for i, route in enumerate(
        ("wide_turn", "reverse_turn", "fast_eight", "climb_turn", "validation_turn")
    ):
        rt = task("case_studies/routes/" + route + ".json", 7.0)
        fly("ii1_" + ("train_" if i < 4 else "val_") + route, "nmpc", C["nmpc"], rt)


def wind():
    from iet_ch5.learning.gp import sha256
    from iet_ch5.learning.wind import fit

    fit(args.output)
    for r in range(2):
        for variant in ("nominal", "drag", "gp"):
            cfg = C["nmpc"].copy()
            if variant != "nominal":
                path = args.output / (variant + ".json")
                cfg["residual"] = dict(
                    enabled=True, kind=variant, model_path=str(path), model_sha256=sha256(path)
                )
            fly(f"ii1_{variant}_{r}", "nmpc", cfg, task("agile_course", 7.0))


def rl():
    from iet_ch5.learning.gp import sha256
    from iet_ch5.learning.ppo import SEEDS, Actor

    for seed in SEEDS:
        for mode in ("calm", "crosswind", "limit"):
            rt = task("agile_course" if mode == "limit" else "spatial_course")
            if mode == "crosswind":
                rt.update(
                    condition=dict(kind="wind", id=mode),
                    wind_velocity_nwu_m_s=[0.0, 7.0, 0.0],
                    disturbance_onset=2.0,
                    disturbance_duration=9.0,
                )
            for toggle in (0, 1):
                dr = 1 if mode == "limit" else toggle
                path = args.output / f"actor_{dr}_{seed}.npz"
                cfg = {
                    "file": str(path),
                    "sha256": sha256(path),
                    "filter": bool(mode == "limit" and toggle),
                    "guard_deg": 26.0,
                    "limit_deg": 30.0,
                    "gain": 13.0,
                    "dr": dr,
                }
                name = ("ii3" if mode == "limit" else "ii2") + f"_{mode}_{toggle}_{seed}"
                fly(name, "ppo", cfg, rt, lambda _, c: Actor(c), seed)


def backup():
    from iet_ch5.learning.gp import sha256
    from iet_ch5.learning.ppo import SEEDS, Actor

    for seed in SEEDS:
        path = args.output / f"actor_1_{seed}.npz"
        cfg = {
            "file": str(path),
            "sha256": sha256(path),
            "filter": True,
            "guard_deg": 26.0,
            "limit_deg": 30.0,
            "gain": 13.0,
            "dr": 1,
            "preview_s": 0.22,
        }
        fly(f"ii3_limit_2_{seed}", "ppo", cfg, task("agile_course"), lambda _, c: Actor(c), seed)


def prime(altitude):
    """Install the correct starting altitude before getDynamicsParameters samples density."""
    import numpy as np

    from iet_ch5.allocation import Allocator
    from iet_ch5.simulation import create_backend
    from iet_ch5.types import WrenchCommand

    b = create_backend(read(args.local_config), exclusive=True)
    try:
        b.initialize([0.0, 0.0, float(altitude)])
        p = b.parameters
        hover = Allocator(p).allocate(WrenchCommand(p.mass * p.gravity, np.zeros(3)))
        for _ in range(8):
            b.step(hover.pwm, 0.012)
    finally:
        b.stop()
        b.close()


def matched():
    prime(2)
    rt = dict(
        read("configs/tasks.json"),
        duration=8.0,
        transfer_onset=1.0,
        transfer_duration=2.6,
        transfer_displacement=[2.0, 0.0, 0.0],
    )
    fly("i1_pid_matched", "pid", C["pid"], rt, label="hover_transfer")
    fly(
        "i3_high_matched",
        "dob",
        dict(C["dob"], bandwidth_rad_s=30.0),
        read("configs/tasks.json"),
        label="disturbance",
    )
    prime(3)
    fly("i2_slow_pid_matched", "pid", C["pid"], task("agile_course", stretch=1.9))


def classic():
    backup()
    from dataclasses import replace

    import numpy as np

    from iet_ch5.controllers.lqr.controller import LQR

    class SetpointLQR(LQR):
        def update(self, s, r, dt):
            # Track the smooth position and velocity. Hold reference attitude level.
            command, d = super().update(
                s, replace(r, a=np.zeros(3), jerk=np.zeros(3), snap=np.zeros(3)), dt
            )
            return command, dict(d, desired_R=np.eye(3))

    rt = dict(
        read("configs/tasks.json"),
        duration=8.0,
        transfer_onset=1.0,
        transfer_duration=2.6,
        transfer_displacement=[2.0, 0.0, 0.0],
    )
    fly("i1_pid", "pid", C["pid"], rt, label="hover_transfer")
    for name, q in [("low", 0.5), ("base", 8.0), ("high", 160.0)]:
        c = dict(C["lqr"], Q=[q, q] + C["lqr"]["Q"][2:], reference_mode="position_velocity_only")
        fly("i1_" + name, "lqr", c, rt, lambda _, c: SetpointLQR(c), label="hover_transfer")
    for r in range(2):
        for m in ("pid", "lqr", "geometric"):
            fly(f"i2_slow_{m}_{r}", m, C[m], task("agile_course", stretch=1.9))
    fly(
        "i3_high",
        "dob",
        dict(C["dob"], bandwidth_rad_s=30.0),
        read("configs/tasks.json"),
        label="disturbance",
    )


def repeat_archive():
    """Optional new matching flights in place of the dated archives."""
    import numpy as np

    from iet_ch5.controllers.mpc.controller import MPC

    class Bounds(MPC):
        def reset(self, *a):
            super().reset(*a)
            if not self.c["book_velocity_constraints_enabled"]:
                self.state_bound.reshape(-1, 5)[:, :3] = np.inf

    for r in range(2):
        prime(3)
        for m in ("pid", "lqr", "geometric", "mpc", "nmpc"):
            name = ("i2_fast_" if m in ("pid", "lqr", "geometric") else "i4b_") + m
            cfg = C[m].copy()
            if m == "nmpc":
                # This nominal run predates the optional residual model.
                cfg.pop("residual", None)
            fly(f"{name}_{r}", m, cfg, nominal_task("agile_course"))
        rt = dict(
            read("configs/tasks.json"),
            duration=14.0,
            transfer_duration=5.0,
            transfer_displacement=[2.0, 0.0, 0.0],
            evaluation_speed_limit=0.6,
            evaluation_tilt_limit=0.3,
        )
        prime(2)
        for name in ("on", "off"):
            c = dict(
                C["mpc"],
                speed_limit=0.6,
                max_iter=10000,
                solver_time_limit_s=0.1,
                book_velocity_constraints_enabled=name == "on",
            )
            fly(f"i4a_{name}_{r}", "mpc", c, rt, lambda _, c: Bounds(c), label="hover_transfer")
    for name in ("off", "base"):
        fly(
            "i3_" + name,
            "dob",
            dict(C["dob"], enabled=name == "base"),
            read("configs/tasks.json"),
            label="disturbance",
        )


def full():
    from iet_ch5.learning.identified_mpc import IdentifiedMPC, WideMPC

    prime(3)
    old = Path("case_studies/models/predictors/model.npz")
    wide = Path("case_studies/models/predictors")
    for route in ("agile_course", "heldout_turn"):
        rt = nominal_task(
            route if route == "agile_course" else "case_studies/routes/heldout_turn.json"
        )
        for key, cls, model in [
            ("old_mpc", IdentifiedMPC, old),
            ("wide_linear_same_mpc", IdentifiedMPC, wide / "linear.npz"),
            ("wide_linear_preview", WideMPC, wide / "linear.npz"),
            ("wide_nonlinear", WideMPC, wide / "nonlinear.npz"),
        ]:
            fly(route + "-" + key, key, dict(model=str(model)), rt, lambda _, c: cls(c))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument(
        "stage",
        choices=["train", "collect", "wind", "rl", "classic", "matched", "repeat_archive", "full"],
    )
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--local-config", default=".local/environment.json")
    p.add_argument("--exclusive-simulator", action="store_true")
    args = p.parse_args()
    if args.stage != "train" and not args.exclusive_simulator:
        p.error("Flight stages require --exclusive-simulator")
    C = load_controller_configs()
    globals()[args.stage]()
