"""Check frozen book policies against logged actions without importing torch."""

import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from iet_ch5.learning.gp import sha256
from iet_ch5.learning.ppo import SCALE, SEEDS, FrozenActor, obs

ROOT = Path("case_studies")


@pytest.mark.parametrize("seed", SEEDS)
def test_frozen_actor(seed):
    path = ROOT / "models" / f"actor_0_{seed}.npz"
    key = f"ii2_calm_0_{seed}"
    checksum = json.loads((ROOT / "protocol.json").read_text())["flights"][key]["controller"][
        "sha256"
    ]
    actor = FrozenActor(path, checksum)
    with pytest.raises(ValueError, match="Checkpoint"):
        FrozenActor(path, "0" * 64)
    for z in (np.zeros(18), np.linspace(-50, 50, 18)):
        result = actor(z)
        assert result.shape == (4,)
        assert np.all(np.abs(result * SCALE) <= SCALE)
    with np.load(ROOT / "data" / (key + ".npz")) as flight:
        x = np.column_stack(
            (
                flight["p"],
                flight["v"],
                Rotation.from_matrix(flight["R"]).as_euler("xyz"),
                flight["omega"],
            )
        )
        ref = np.column_stack((flight["p_d"], flight["v_d"]))
        # The first second is at rest and uses the same reference on both clocks.
        integral = np.cumsum(0.012 * (ref[:60, :3] - x[:60, :3]), axis=0)
        output = np.stack([actor(z) for z in obs(x[:60], ref[:60], integral)])
        np.testing.assert_allclose(output, flight["action"][:60], atol=1e-9)


def test_numpy_deployment_does_not_import_torch():
    subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys; from iet_ch5.learning.ppo import FrozenActor; assert 'torch' not in sys.modules",
        ],
        check=True,
    )


def test_tampered_checkpoint(tmp_path):
    bad = tmp_path / "bad.npz"
    np.savez(bad, std=np.ones(18), scale=SCALE)
    with pytest.raises(ValueError, match="scaling"):
        FrozenActor(bad, sha256(bad))
