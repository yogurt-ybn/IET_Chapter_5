"""Analytic trajectory sampling and the common feedforward wrench."""

import numpy as np
from scipy.spatial.transform import Rotation

from ..allocation import Allocator
from ..controllers.common import desired_attitude

DT = 0.012


def reference_grid(source, duration, params):
    ts = np.arange(0, duration + 1.3, DT)
    refs = [source(t) for t in ts]
    force = np.array([r.a + [0.0, 0.0, params.gravity] for r in refs]) * params.mass
    rotations = Rotation.from_matrix(
        [desired_attitude(f, r.heading)[0] for f, r in zip(force, refs)]
    )
    rates = (rotations[:-1].inv() * rotations[1:]).as_rotvec() / DT
    rates = np.vstack((rates[0], 0.5 * (rates[:-1] + rates[1:]), rates[-1]))
    torque = np.gradient(rates, DT, axis=0) @ params.J.T + np.cross(rates, rates @ params.J.T)
    feed = np.column_stack((np.linalg.norm(force, axis=1), torque))
    desired = np.column_stack(
        ([r.p for r in refs], [r.v for r in refs], rotations.as_euler("xyz"), rates)
    )
    return desired, feed


class ReferenceController:
    def __init__(self, config):
        self.config = config

    def reset(self, state, ref, params):
        self.params = params
        self.allocator = Allocator(params)
        self.hover = np.array([params.mass * params.gravity, 0.0, 0.0, 0.0])
        self.applied = self.hover

    def prepare_reference(self, source, duration):
        self.ref, self.feed = reference_grid(source, duration, self.params)

    def set_reference_source(self, source, t):
        self.index = int(round(t / DT))

    def set_applied_wrench(self, wrench):
        self.applied = wrench
