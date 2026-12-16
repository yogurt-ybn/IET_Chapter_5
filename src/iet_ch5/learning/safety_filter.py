"""Local tilt barrier with a preview-triggered roll and pitch recovery law."""

from enum import IntEnum
from typing import NamedTuple

import numpy as np
from scipy.spatial.transform import Rotation

from ..controllers.common import attitude_error
from ..frames import hat


class Mode(IntEnum):
    Pass = 0
    Project = 1
    Backup = 2


class Decision(NamedTuple):
    command: np.ndarray
    mode: Mode
    risk_deg: float
    blend: float


def project(state, candidate, J, heading, *, guard_deg=26.0, gain=13.0, preview_s=0.22):
    """Project the requested moment onto b + a @ tau >= 0 after optional recovery."""
    R, w = state.R, state.omega
    h = R[2, 2] - np.cos(np.radians(guard_deg))
    dh = (R @ hat(w))[2, 2]
    gyro = np.cross(w, J @ w)
    a = np.array([-R[2, 1], R[2, 0], 0.0]) @ np.linalg.inv(J)
    b = (R @ hat(w) @ hat(w))[2, 2] - a @ gyro + 2 * gain * dh + gain * gain * h
    risk = np.degrees(np.arccos(np.clip(R[2, 2] + preview_s * dh, -1, 1)))
    blend = np.clip((risk - 28.0) / 2.0, 0.0, 1.0)
    u = candidate.copy()
    if blend > 0:
        level = Rotation.from_euler("z", heading).as_matrix()
        recover = gyro - 0.6 * attitude_error(R, level) - 0.12 * w
        u[1:] += blend * (recover - candidate[1:])
    gap = b + a @ u[1:]
    if gap < 0 and a @ a > 1e-12:
        u[1:] -= gap * a / (a @ a)
    mode = Mode.Backup if blend else Mode.Project if gap < 0 else Mode.Pass
    return Decision(u, mode, risk, blend)
