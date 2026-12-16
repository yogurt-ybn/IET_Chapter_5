"""Check the local moment projection and the handover against all recorded filter modes."""

import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from iet_ch5.learning.safety_filter import Mode, project

J = np.diag([0.0067, 0.008, 0.014])
U = np.array([9.81, 0.0, 0.08, 0.0])


def state(deg):
    return SimpleNamespace(
        R=Rotation.from_euler("y", deg, degrees=True).as_matrix(), omega=np.zeros(3)
    )


def test_pass():
    decision = project(state(0), U, J, 0.0)
    assert decision.mode == Mode.Pass and decision.blend == 0.0
    np.testing.assert_array_equal(decision.command, U)


def test_projection_binds():
    angle = np.radians(25.9)
    decision = project(state(25.9), U, J, 0.0)
    assert decision.mode == Mode.Project
    # Pure pitch at rest gives a scalar upper limit on pitch moment.
    bound = 13**2 * (np.cos(angle) - np.cos(np.radians(26))) * J[1, 1] / np.sin(angle)
    assert decision.command[2] == pytest.approx(bound, abs=1e-12)
    np.testing.assert_array_equal(decision.command[[0, 1, 3]], U[[0, 1, 3]])


def test_recovery():
    decision = project(state(29), U, J, 0.0)
    assert decision.mode == Mode.Backup
    assert decision.blend == pytest.approx(0.5)
    assert decision.command[2] < 0
    assert project(state(31), U, J, 0.0).blend == 1.0


@pytest.mark.parametrize("seed", [731, 732, 733])
@pytest.mark.parametrize("variant,preview", [(1, 0.08), (2, 0.22)])
def test_recorded_moments(seed, variant, preview):
    root = Path("case_studies")
    key = f"ii3_limit_{variant}_{seed}"
    inertia = np.array(
        json.loads((root / "protocol.json").read_text())["flights"][key]["parameters"]["J"]
    )
    with np.load(root / "data" / (key + ".npz")) as z:
        u = np.column_stack((z["T_cand"], z["tau_cand"]))
        # The backup takes the yaw of the planned attitude, including the tilt.
        yaw = Rotation.from_matrix(z["R_d"]).as_euler("xyz")[:, 2]
        output = [
            project(
                SimpleNamespace(R=r, omega=w),
                cmd,
                inertia,
                heading,
                preview_s=preview,
            )
            for r, w, cmd, heading in zip(z["R"], z["omega"], u, yaw)
        ]
        np.testing.assert_array_equal([o.mode for o in output], z["filter_mode"])
        np.testing.assert_allclose([o.command[1:] for o in output], z["tau_c"], atol=1e-12)
