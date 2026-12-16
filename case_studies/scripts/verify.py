"""Check file integrity, paired comparisons and physical evidence in a standalone archive."""

import hashlib
import json
from pathlib import Path

import numpy as np

root = Path(__file__).resolve().parents[1]


def read(n):
    return json.loads((root / n).read_text())


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


if not __debug__:
    raise RuntimeError("Run verification without Python optimisation so all assertions execute.")

p = read("protocol.json")
d = p["flights"]
s = read("summary.json")["flights"]
assert len(d) == 70 and set(d) == set(s)
ledger = read("provenance.json")
if ledger["archive_base"] is not None:
    for k, h in ledger["inputs"].items():
        assert sha(root.parent / k) == h, k
assert set(p["supplementary_not_in_book"]) == {
    n for n in d if n.startswith(("ii2_calm_1_", "ii2_crosswind_1_"))
}
for k, h in ledger["files"].items():
    assert sha(root / k) == h, k
print(f"Verified {len(ledger['files'])} archive files", end="")
if ledger["archive_base"] is not None:
    print(f" and {len(ledger['inputs'])} source and configuration files", end="")
print()
for n, v in d.items():
    file = root / "data" / (n + ".npz")
    assert sha(file) == v["packed"]
    with np.load(file) as z:
        t = z["t"]
        assert np.all(np.diff(t) > 0) and np.isin(z["timestamp_ns"], z["physics_ns"]).all()
        assert z["pwm"].shape == (len(t), 4) and np.all((z["pwm"] >= 0) & (z["pwm"] <= 1))
        np.testing.assert_allclose(z["ep"], z["p_d"] - z["p"])
        assert np.isfinite(z["solve_time_ms"]).sum() == s[n]["n_solves"]
        if s[n]["aborted"]:
            assert s[n]["rms_m"] is None
        if "filter_mode" in z:
            m = z["filter_mode"] == 0
            np.testing.assert_array_equal(z["tau_c"][m], z["tau_cand"][m])
            np.testing.assert_array_equal(z["T_c"], z["T_cand"])
            assert (
                sha(root / "models" / Path(v["controller"]["file"]).name)
                == v["controller"]["sha256"]
            )
        if n.startswith(("ii1_gp", "ii1_drag")):
            c = v["controller"]["residual"]
            assert sha(root / "models" / Path(c["model_path"]).name) == c["model_sha256"]
groups = {}
for n, v in d.items():
    if n in p["primary_replacements"] or n.startswith(("ii1_val", "ii1_train")):
        continue
    k = n.split("_")[0]
    if k in ("ii1", "ii2"):
        k += v["task"]["trajectory"]["id"] + v["task"]["condition"]["kind"]
    groups.setdefault(k, []).append(n)
for k, names in groups.items():
    base = d[names[0]]
    for n in names:
        v = d[n]
        assert v["parameters"] == base["parameters"], n
        assert v["airsim"]["hashes"] == base["airsim"]["hashes"], n
        for key in ("p", "v", "R", "omega"):
            assert v["initial"][key] == base["initial"][key], n
        for key in ("abort_speed", "abort_tilt_rad", "abort_position_error", "control_period"):
            assert v["task"][key] == base["task"][key], n
        if k == "i2":
            for key in ("shape", "heading", "initial_position"):
                assert v["task"]["trajectory"][key] == base["task"]["trajectory"][key]
        else:
            assert v["task"] == base["task"], n
for seed in (731, 732, 733):
    assert len({d[f"ii3_limit_{i}_{seed}"]["controller"]["sha256"] for i in range(3)}) == 1
for k in ["low", "base", "high"]:
    with (
        np.load(root / "data" / ("i1_" + k + ".npz")) as z,
        np.load(root / "data/i1_base.npz") as ref,
    ):
        for name in ("A", "B", "W"):
            np.testing.assert_array_equal(z[name], ref[name])
        np.testing.assert_array_equal(z["Q"][2:], ref["Q"][2:])
print("Verified", len(d), "flights and", len(groups), "matched groups")
