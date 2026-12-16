"""Extract decision and physics grids without resampling. Run from the repository root."""

import json
import shutil
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from iet_ch5.controllers.common import attitude_error, desired_attitude
from iet_ch5.controllers.nmpc.drag import Drag
from iet_ch5.frames import state_from_sample
from iet_ch5.learning.dataset import aligned_flight
from iet_ch5.learning.gp import ForceGP, sha256

ROOT = Path(__file__).resolve().parents[1]
OLD = Path("results/examples/learning_retrained")


def read(p):
    return json.loads(p.read_text())


def sources(d, archive):
    paths = {p.parent.name: p.parent for p in sorted(d.glob("*/result.json"))}
    for n, old in [("off", "50-dob-disturbance-s0-r0-off"), ("base", "33-dob-disturbance-s0-r0")]:
        paths.setdefault("i3_" + n, Path("results/runs/frozen-m3-final-20261020") / old)
    for r in range(2):
        for m in ("pid", "lqr", "geometric", "mpc", "nmpc"):
            classic = m not in ("mpc", "nmpc")
            folder = "modular-case-study" if classic else "rigid-body-mpc"
            name = ("i2_fast_" if classic else "i4b_") + m + "_" + str(r)
            if name not in paths:
                paths[name] = next(
                    Path(f"results/runs/{folder}-20261021/runs").glob(
                        f"*-{m}-agile_course-nominal-s0-r{r}"
                    )
                )
        for s in ("on", "off"):
            paths.setdefault(
                f"i4a_{s}_{r}", Path(f".local/book-case-20261021/data/formal-mpc-bounds-{s}-r{r}")
            )
    for route in ("agile_course", "heldout_turn"):
        for method in ("old_mpc", "wide_linear_same_mpc", "wide_linear_preview", "wide_nonlinear"):
            paths[f"ii1_full_{route}_{method}"] = archive / (route + "-" + method)
    return paths


def flight(path, name, d):
    meta = read(path / "metadata.json")
    result = read(path / "result.json")
    c = meta["config"]
    task = c["task_config"]
    cfg = c["controllers"][c["controller_id"]]
    rows = [json.loads(line) for line in (path / "log.jsonl").open()]

    def get(*keys):
        def val(r):
            for k in keys:
                r = r[k]
            return r

        return np.array([val(r) for r in rows])

    def diag(k, default=np.nan):
        return np.array([r["diagnostics"].get(k, default) for r in rows])

    t = get("t")
    a = {k: get("truth", k) for k in ("p", "v", "R", "omega")}
    a.update(
        {
            k + "_d": get("reference", k)
            for k in (
                "p",
                "v",
                "a",
                "jerk",
                "snap",
                "heading",
                "heading_rate",
                "heading_acceleration",
            )
        }
    )
    u = get("requested_wrench")
    a.update(
        t=t,
        dt=get("dt"),
        timestamp_ns=get("simulation_timestamp_ns"),
        pwm=get("motor_pwm"),
        T_c=u[:, 0],
        tau_c=u[:, 1:],
        saturation=get("saturation"),
        applied=get("telemetry_estimated_wrench"),
        allocated=get("steady_predicted_wrench"),
        wind_nwu=get("disturbance", "velocity_m_s"),
        controller_ms=1e3 * get("timing", "controller_s"),
        backup_active=diag("fallback", False),
        solver_status=diag("solver_status", ""),
        solved=diag("qp_solved_this_update", False),
        tilt_deg=np.degrees(get("constraints", "tilt_rad")),
        ep=a["p_d"] - a["p"],
    )
    a["error"] = np.linalg.norm(a["ep"], axis=1)
    a["solve_time_ms"] = np.where(a["solved"], diag("solver_time_s") * 1e3, np.nan)
    if "actor_ms" in rows[0]["diagnostics"]:
        cand = diag("candidate")
        a.update(
            actor_ms=diag("actor_ms"),
            T_cand=cand[:, 0],
            tau_cand=cand[:, 1:],
            filter_mode=diag("filter_mode"),
            constraint_margin=30 - a["tilt_deg"],
            action=diag("action"),
            blend=diag("blend"),
            risk_deg=diag("risk_deg"),
        )
    if "desired_R" in rows[0]["diagnostics"]:
        a["R_d"] = diag("desired_R")
    elif c["controller_id"] in ("lqr", "mpc", "old_mpc", "wide_linear_same_mpc"):
        a["R_d"] = Rotation.from_euler(
            "xyz",
            np.c_[
                -a["a_d"][:, 1] / meta["parameters"]["gravity"],
                a["a_d"][:, 0] / meta["parameters"]["gravity"],
                a["heading_d"],
            ],
        ).as_matrix()
    else:
        a["R_d"] = np.array(
            [
                desired_attitude(acc + [0, 0, meta["parameters"]["gravity"]], hd)[0]
                for acc, hd in zip(a["a_d"], a["heading_d"])
            ]
        )
    a["e_R"] = np.array([attitude_error(r, rd) for r, rd in zip(a["R"], a["R_d"])])
    for k in ("R", "R_d"):
        a["pitch" + k[1:]] = Rotation.from_matrix(a[k]).as_euler("xyz", degrees=True)[:, 1]
    a.update(meta.get("design_matrices", {}))
    if name.startswith("i1_pid"):
        a["v_c"] = diag("velocity_command")
    if name.startswith("i3_"):
        a.update(d_f_hat=diag("force_estimate_nwu_N"), force_c=diag("desired_force_nwu"))
    if name.startswith("i4a_"):
        a["vx_limit"] = cfg["speed_limit"] / np.sqrt(3)
        if "predicted_states" in rows[0]["diagnostics"]:
            a["predicted_states"] = diag("predicted_states", np.full((30, 12), np.nan))
    if name.startswith("ii1_") and "full" not in name:
        v, _ = aligned_flight(path)
        rot = Rotation.from_quat(v["x"][:, [7, 8, 9, 6]])
        j = np.searchsorted(v["t"], v["label_t"])
        mid = rot[j]
        a.update(
            label_t=v["label_t"],
            features=v["features"],
            lab_B=v["target_force_N"],
            d_f_lab=mid.apply(v["target_force_N"]),
            label_R=mid.as_matrix(),
        )
        for key, model in [("gp", ForceGP), ("drag", Drag)]:
            m = model(read(d / (key + ".json")))
            a[key + "_hat"] = mid.apply(m.predict(v["features"]))
        a["d_f_hat"] = (
            a["gp_hat"]
            if "_gp_" in name
            else a["drag_hat"]
            if "_drag_" in name
            else np.zeros_like(a["d_f_lab"])
        )
    raw = [json.loads(line) for line in (path / "physics.jsonl").open()]
    states = [state_from_sample(r) for r in raw]
    for k in ("p", "v", "omega", "R"):
        a["physics_" + k] = np.array([getattr(s, k) for s in states])
    a.update(
        physics_ns=np.array([s.timestamp_ns for s in states]),
        collision=np.array([r["has_collided"] for r in raw]),
        rotor=np.array(
            [
                [
                    [
                        m[k]
                        for k in (
                            "control_signal_input",
                            "control_signal_filtered",
                            "speed",
                            "thrust",
                            "torque_scaler",
                        )
                    ]
                    for m in r["rotors"]
                ]
                for r in raw
            ]
        ),
    )
    a["physics_t"] = (a["physics_ns"] - a["timestamp_ns"][0]) * 1e-9
    assert np.all(np.diff(t) > 0) and np.isin(a["timestamp_ns"], a["physics_ns"]).all()
    start = meta["verified_initial_state"]
    prov = meta["backend_provenance"]
    entry = dict(
        run_id=path.name,
        method=c["controller_id"],
        seed=c["seed"],
        controller=cfg,
        task=task,
        software=meta["software"],
        parameters=meta["parameters"],
        initial=start,
        config_sha256=meta["config_sha256"],
        source_hashes={
            f: sha256(path / f)
            for f in ("metadata.json", "log.jsonl", "physics.jsonl", "result.json")
        },
        solver=meta.get("controller_provenance"),
        airsim={k: prov[k] for k in ("upstream_commit", "hashes")},
        status=result["status"],
        failure=result["failure"],
        original_metrics=result["metrics"],
    )
    return a, entry


def save(target, name, a):
    target.parent.mkdir(parents=True, exist_ok=True)
    assert not any(np.asarray(v).dtype.hasobject for v in a.values()), name
    np.savez_compressed(target, **a)


def full_validation():
    sys.path.insert(0, "examples/learning_comparison")
    from wide_model import step

    val = np.load(OLD / "validation_flight.npz")
    x, u = val["state"], val["action"]
    starts = np.arange(0, len(x) - 72, 72)
    out = dict(horizon_t=0.012 * np.arange(73))
    for name, path in [
        ("old", Path("results/examples/learning_comparison/model.npz")),
        ("wide", OLD / "linear.npz"),
        ("nonlinear", OLD / "nonlinear.npz"),
    ]:
        m = dict(np.load(path))
        y = x[starts].copy()
        errors = [np.zeros((len(starts), 6))]
        for k in range(72):
            action = u[starts + k]
            y = step(y, action, m) if "coef" in m else y @ m["A"].T + action @ m["B"].T + m["bias"]
            errors.append(y[:, :6] - x[starts + k + 1, :6])
        out[name] = np.stack(errors, axis=1)
        np.testing.assert_allclose(
            np.sqrt(np.mean(np.sum(out[name][:, -1, :3] ** 2, axis=1))),
            read(OLD / "validation.json")[name]["72"]["position_m"],
        )
    return out


def main(d, archive):
    raw = ROOT / "raw_data"
    models = ROOT / "models"
    models.mkdir(exist_ok=True)
    for f in [*sorted(d.glob("actor*.npz")), d / "gp.json", d / "drag.json"]:
        shutil.copyfile(f, models / f.name)
    shutil.copyfile(d / "validation.npz", raw / "ii1_validation.npz")
    save(raw / "ii1_full_validation.npz", "full", full_validation())
    manifest = {}
    for name, path in sources(d, archive).items():
        print(name, flush=True)
        target = raw / (name + ".npz")
        cache = d / (name + ".receipt.json")
        if (
            target.exists()
            and cache.exists()
            and read(cache).get("packed") == sha256(target)
            and all(sha256(path / k) == v for k, v in read(cache)["source_hashes"].items())
        ):
            manifest[name] = read(cache)
            continue
        data, entry = flight(path, name, d)
        save(target, name, data)
        entry["packed"] = sha256(target)
        cache.write_text(json.dumps(entry))
        manifest[name] = entry
    protocol = dict(
        primary_replacements={
            "i1_pid": "i1_pid_matched",
            "i2_slow_pid_0": "i2_slow_pid_matched",
            "i3_high": "i3_high_matched",
        },
        platform="Blocks / SimpleFlight, direct PWM, paused physics truth NWU/FLU",
        flights=manifest,
        full_model_validation=read(OLD / "validation.json"),
        full_training=sorted(p.stem[4:] for p in OLD.glob("fit-*.npz")),
        full_validation="validation_turn",
        full_test=["agile_course (diagnostic)", "heldout_turn"],
        residual_split=dict(
            train=[n for n in manifest if n.startswith("ii1_train")],
            validation=["ii1_val_validation_turn"],
            test="agile_course",
        ),
        ppo=dict(
            training=["circle", "helix", "transfer", "figure_eight"],
            seed=[731, 732, 733],
            updates=96,
            batch=[96, 128],
            dt=0.012,
            hidden=[64, 64],
            dr_accel_bound=[1.1, 1.1, 0.22],
            scales=[0.8, 0.038, 0.038, 0.012],
            test=["spatial_course", "agile_course"],
        ),
    )
    (ROOT / "protocol.json").write_text(json.dumps(protocol, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]))
