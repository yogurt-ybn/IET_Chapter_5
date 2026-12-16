"""Recompute metrics from actual control timestamps. Keep aborted runs censored."""

import json
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def stats(x):
    x = np.array(x)
    x = x[np.isfinite(x)]
    return dict(zip(("median", "p95", "max"), np.percentile(x, [50, 95, 100]))) if len(x) else None


def rms(t, e):
    return np.sqrt(np.trapezoid(e**2, t) / (t[-1] - t[0]))


def summarize():
    docs = json.loads((ROOT / "protocol.json").read_text())
    runs = {}
    pooled = {}
    for n, f in sorted(docs["flights"].items()):
        z = dict(np.load(ROOT / "data" / (n + ".npz")))
        c = f["task"]
        t = z["t"]
        e = z["error"]
        end = c["transfer_onset"] + c["transfer_duration"]
        mask = (t >= c["transfer_onset"]) & (t <= end)
        abort = bool(f["failure"] and "abort" in f["failure"])
        tilt = np.degrees(np.arccos(np.clip(z["physics_R"][:, 2, 2], -1, 1)))
        solved = z["solved"]
        sat = z["saturation"].any(1)
        s = dict(
            status=f["status"],
            failure=f["failure"],
            aborted=abort,
            observed_end_s=t[-1],
            rms_m=rms(t[mask], e[mask]) if not abort and t[-1] >= end else None,
            observed_rms_m=rms(t, e),
            max_m=e.max(),
            tilt_deg=tilt.max(),
            peak_speed=np.linalg.norm(z["v"], axis=1).max(),
            peak_ref_speed=np.linalg.norm(z["v_d"], axis=1).max(),
            max_vx=z["v"][:, 0].max(),
            saturation_fraction=sat.mean(),
            backup_fraction=z["backup_active"].mean(),
            mean_abs_pwm_change=np.abs(np.diff(z["pwm"], axis=0)).mean(),
            controller_ms=stats(z["controller_ms"]),
            solve_ms=stats(z["solve_time_ms"]),
            controller_solve_ticks_ms=stats(z["controller_ms"][solved]),
            status_counts=dict(Counter(z["solver_status"][solved])),
            backup_solves=int(z["backup_active"][solved].sum()),
            n_solves=int(solved.sum()),
            control_intervals_us=dict(Counter(np.rint(np.diff(t) * 1e6).astype(int).astype(str))),
        )
        if (
            n.startswith("ii1_")
            and "full" not in n
            and "train" not in n
            and "val" not in n
            or n.startswith("i4b_")
        ):
            pooled.setdefault(n[:-2], []).extend(z["solve_time_ms"][solved])
        if "actor_ms" in z:
            s.update(
                actor_ms=stats(z["actor_ms"]),
                action_delta_rms=np.sqrt(np.mean(np.diff(z["action"], axis=0) ** 2)),
                mode_counts=np.bincount(z["filter_mode"], minlength=3).tolist(),
                full_backup_ticks=int((z["blend"] == 1).sum()),
                violations_30deg=int((tilt > 30).sum()),
                violation_margin_deg=30 - tilt.max(),
                max_correction_Nm=np.linalg.norm(z["tau_c"] - z["tau_cand"], axis=1).max(),
            )
            if n.startswith("ii2") and n not in docs["supplementary_not_in_book"]:
                pooled.setdefault("actor", []).extend(z["actor_ms"])
        if n.startswith("i1_"):
            x = z["p"][:, 0]
            s.update(
                rise_s=t[x >= 1.8][0] - t[x >= 0.2][0],
                overshoot_m=x.max() - 2,
                peak_pitch_deg=np.max(abs(z["pitch"])),
                peak_pitch_moment_Nm=np.max(abs(z["tau_c"][:, 1])),
            )
        if n.startswith("i3_"):
            m = (t >= 7) & (t <= 10)
            hat = z["d_f_hat"][:, 0]
            s.update(
                wind_max_m=e[m].max(),
                t90_s=t[(t >= 7) & (hat >= 0.9 * hat[(t > 8.7) & (t < 9)].mean())][0] - 7,
                max_step_pwm=np.max(abs(np.diff(z["pwm"][m], axis=0))),
                wind_rms_m=rms(t[m], e[m]),
            )
        runs[n] = s
    groups = {}
    for key in (
        "ii2_calm_0",
        "ii2_calm_1",
        "ii2_crosswind_0",
        "ii2_crosswind_1",
        "ii3_limit_0",
        "ii3_limit_1",
        "ii3_limit_2",
    ):
        rows = [s for n, s in runs.items() if n.startswith(key + "_")]
        assert len(rows) == 3
        y = [r["rms_m"] for r in rows]
        groups[key] = dict(
            mean_m=np.mean(y),
            min_m=min(y),
            max_m=max(y),
            passed=sum(r["status"] == "passed" for r in rows),
            tilt_max_deg=max(r["tilt_deg"] for r in rows),
        )
    val = dict(np.load(ROOT / "data/ii1_validation.npz"))
    prediction = {}
    for k in ("nominal", "drag", "gp"):
        error = val[k]
        prediction[k] = dict(
            windows=len(error),
            force_rms_N=np.sqrt(np.mean(np.sum((val[k + "_B"] - val["lab_B"]) ** 2, axis=1))),
            **{
                name: np.sqrt(np.mean(np.sum(error[:, idx, :3] ** 2, axis=1)))
                for name, idx in [("step_m", 8), ("horizon_m", -1)]
            },
        )
    doc = dict(
        flights=runs,
        groups=groups,
        prediction=prediction,
        full=docs["full_model_validation"],
        pooled_ms={k: stats(v) for k, v in pooled.items()},
    )
    (ROOT / "summary.json").write_text(json.dumps(doc, indent=2, allow_nan=False) + "\n")
    return doc


if __name__ == "__main__":
    summary = summarize()
    for mode in ("calm", "crosswind"):
        group = summary["groups"]["ii2_" + mode + "_0"]
        print(
            f"{mode}: {100 * group['mean_m']:.2f} cm [{100 * group['min_m']:.2f}, {100 * group['max_m']:.2f}]"
        )
    print("Computation (ms)       P50         P95        Maximum")
    for name, times in summary["pooled_ms"].items():
        print(f"{name:16} {times['median']:11.6f} {times['p95']:11.6f} {times['max']:11.6f}")
