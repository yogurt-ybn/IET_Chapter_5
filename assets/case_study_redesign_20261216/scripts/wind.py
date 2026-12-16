"""Whole-flight fit and held-out free rollouts with no state resets within a window."""

import json

import numpy as np

from iet_ch5.controllers.nmpc.drag import Drag
from iet_ch5.learning.dataset import aligned_flight, vehicle
from iet_ch5.learning.gp import fit_force_gp
from iet_ch5.learning.workflow import rk4_function
from iet_ch5.logging import dump


def fit(data):
    names = ["ii1_train_" + s for s in ("wide_turn", "reverse_turn", "fast_eight", "climb_turn")]
    val = "ii1_val_validation_turn"

    def extract(n):
        if json.loads((data / n / "result.json").read_text())["status"] != "passed":
            raise ValueError("Collection failed " + n)
        return aligned_flight(data / n)

    flights = [extract(n) for n in names]
    v, receipt = extract(val)
    params = vehicle(receipt["controller_parameters"])
    X, Y = [np.vstack([f[0][k] for f in flights]) for k in ("features", "target_force_N")]
    ctx = {
        "nominal_mass_kg": params.mass,
        "training_flights": names,
        "validation_flights": [val],
        "training_hashes": {n: f[1]["raw_files"] for n, f in zip(names, flights)},
    }
    V = X[:, :3]
    D = np.maximum(0.0, -(V * Y).sum(0) / (V * V).sum(0))
    drag = Drag(dict(schema="iet-ch5/drag-v1", context=ctx, D=D))
    gp = fit_force_gp(X, Y, support_count=64, context=ctx)
    for k, m in [("drag", drag), ("gp", gp)]:
        (data / (k + ".json")).write_text(dump(m.document) + "\n")
    dt = receipt["physics_dt_s"]
    n = round(0.96 / dt)
    starts = np.arange(round(0.12 / dt), len(v["t"]) - n, n)
    out = dict(
        start_t=v["t"][starts],
        horizon_t=np.arange(n + 1) * dt,
        label_t=v["label_t"],
        lab_B=v["target_force_N"],
    )
    for k, m in [("nominal", None), ("drag", drag), ("gp", gp)]:
        out[k + "_B"] = m.predict(v["features"]) if m else np.zeros_like(out["lab_B"])
        step = rk4_function(params, m)
        errors = np.zeros((len(starts), n + 1, 6))
        for j, start in enumerate(starts):
            x = v["x"][start].copy()
            for idx in range(start, start + n):
                x = np.asarray(step(x, v["command"][idx], v["t"][idx + 1] - v["t"][idx])).ravel()
                x[6:10] /= np.linalg.norm(x[6:10])
                errors[j, idx + 1 - start] = x[:6] - v["x"][idx + 1, :6]
        assert np.isfinite(errors).all()
        out[k] = errors
        print(
            k,
            np.sqrt(np.mean(np.sum(errors[:, [round(0.024 / dt), -1], :3] ** 2, axis=2), axis=0)),
            flush=True,
        )
    np.savez_compressed(data / "validation.npz", **out)
