"""Frozen PPO residual wrench with an optional second-order tilt constraint."""

import sys
from time import perf_counter_ns

import numpy as np
from policy import SCALE, STD, base, infer, obs
from scipy.spatial.transform import Rotation

from iet_ch5.controllers.common import attitude_error
from iet_ch5.controllers.lqr.controller import state_vector
from iet_ch5.frames import hat
from iet_ch5.learning.gp import sha256
from iet_ch5.types import WrenchCommand

sys.path.insert(0, "examples/learning_comparison")
from wide_control import ReferenceController


class Actor(ReferenceController):
    def reset(self, state, ref, params):
        super().reset(state, ref, params)
        if sha256(self.config["file"]) != self.config["sha256"]:
            raise ValueError("Checkpoint changed")
        self.weights = dict(np.load(self.config["file"]))
        assert np.array_equal(self.weights["std"], STD) and np.array_equal(
            self.weights["scale"], SCALE
        )
        self.integral = np.zeros(3)
        self.blend = 0.0

    def protect(self, state, cand):
        R, w, J = state.R, state.omega, self.params.J
        h = R[2, 2] - np.cos(np.radians(self.config["guard_deg"]))
        dh = (R @ hat(w))[2, 2]
        gyro = np.cross(w, J @ w)
        # Second-order tilt margin with an exponential recovery condition.
        a = np.array([-R[2, 1], R[2, 0], 0.0]) @ np.linalg.inv(J)
        k = self.config["gain"]
        b = (R @ hat(w) @ hat(w))[2, 2] - a @ gyro + 2 * k * dh + k * k * h
        # Short ballistic prediction triggers a smooth handover to a level SO(3) PD.
        risk = np.degrees(
            np.arccos(np.clip(R[2, 2] + self.config.get("preview_s", 0.08) * dh, -1, 1))
        )
        self.blend = np.clip((risk - 28.0) / 2.0, 0.0, 1.0)
        u = cand.copy()
        if self.blend > 0:
            level = Rotation.from_euler("z", self.ref[self.index, 8]).as_matrix()
            recover = gyro - 0.6 * attitude_error(R, level) - 0.12 * w
            u[1:] += self.blend * (recover - cand[1:])
        gap = b + a @ u[1:]
        if gap < 0 and a @ a > 1e-12:
            u[1:] -= gap * a / (a @ a)
        return u, 2 if self.blend else int(gap < 0), risk

    def update(self, state, ref, dt):
        i = self.index
        x = state_vector(state)[None, :]
        target = self.ref[i : i + 1]
        self.integral = np.clip(self.integral + 0.012 * (target[0, :3] - state.p), -0.25, 0.25)
        z = obs(x, target, self.integral[None, :])[0]
        t = perf_counter_ns()
        residual = infer(self.weights, z)
        ms = (perf_counter_ns() - t) / 1e6
        cand = base(x, target, self.feed[i : i + 1], self.weights["K"])[0] + SCALE * residual
        u, mode, risk = self.protect(state, cand) if self.config["filter"] else (cand, 0, 0.0)
        return WrenchCommand(u[0], u[1:]), dict(
            actor_ms=ms,
            action=residual,
            candidate=cand,
            filter_mode=mode,
            fallback=mode == 2,
            blend=self.blend,
            risk_deg=risk,
            desired_R=Rotation.from_euler("xyz", target[0, 6:9]).as_matrix(),
        )
