"""Create the per-file ledger, excluding this ledger itself and generated caches."""

import hashlib
import json
import platform
import subprocess
import sys
from importlib.metadata import version
from pathlib import Path

import numpy as np

root = Path(__file__).resolve().parents[1]


def hashfile(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


paths = [
    p
    for p in root.rglob("*")
    if p.is_file() and p.name != "provenance.json" and "__pycache__" not in p.parts
]
old = Path("results/examples/learning_retrained")
inputs = [
    *old.glob("fit-*.npz"),
    old / "validation_flight.npz",
    old / "vehicle.json",
    old / "nonlinear.npz",
    old / "linear.npz",
    Path("results/examples/learning_comparison/model.npz"),
    Path("configs/experiments/runtime.json"),
    *Path("examples/learning_comparison").glob("*.py"),
    *Path("src/iet_ch5").rglob("*.py"),
]
cpu = next(
    line.split(":")[-1].strip()
    for line in Path("/proc/cpuinfo").read_text().splitlines()
    if line.startswith("model name")
)
doc = dict(
    flight_sources="protocol.json gives acquisition revisions, raw SHA-256, dirty flags and AirSim plugin hashes",
    implementation="2f2af30cf030aaab0e75fbf824c708a1e6403a31",
    packaging_base=subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip(),
    python=sys.version,
    platform=platform.system(),
    cpu=cpu,
    torch=str(np.load(root / "models/actor_0_731.npz")["torch_version"]),
    libraries={k: version(k) for k in ("numpy", "scipy", "matplotlib", "casadi", "osqp")},
    inputs={str(p): hashfile(p) for p in sorted(inputs)},
    files={str(p.relative_to(root)): hashfile(p) for p in sorted(paths)},
)
(root / "provenance.json").write_text(json.dumps(doc, indent=2) + "\n")
