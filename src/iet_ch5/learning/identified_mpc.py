"""Full learned predictors under the original and preview control laws."""

import numpy as np
import osqp
from scipy import sparse
from scipy.linalg import block_diag, cho_factor, cho_solve, solve

from iet_ch5.allocation import Allocator
from iet_ch5.controllers.lqr.controller import reference_vector, state_vector
from iet_ch5.types import WrenchCommand

from .predictor import step
from .reference import ReferenceController


class IdentifiedMPC:
    def __init__(self, config):
        self.model = np.load(config["model"])

    def reset(self, state, ref, params):
        self.params = params
        A, B, bias, self.hover = [self.model[k] for k in ("A", "B", "bias", "hover")]
        # Twelve constant-wrench blocks, each six control ticks; resolve every tick.
        count, ticks = 12, 6
        self.preview = (1 + np.arange(count)) * ticks * 0.012
        lift = sum(np.linalg.matrix_power(A, i) for i in range(ticks))
        F, G, offset = np.linalg.matrix_power(A, ticks), lift @ B, lift @ bias
        transition, moves, drift = np.eye(16), np.zeros((16, 4 * count)), np.zeros(16)
        ss, uu, cc = [], [], []
        for i in range(count):
            transition, moves, drift = F @ transition, F @ moves, F @ drift + offset
            moves[:, 4 * i : 4 * i + 4] += G
            ss.append(transition.copy())
            uu.append(moves.copy())
            cc.append(drift.copy())
        self.states, controls, self.offset = np.vstack(ss), np.vstack(uu), np.concatenate(cc)
        weights = np.tile([50, 50, 70, 5, 5, 8, 3, 3, 5, 0.08, 0.08, 0.15, 0, 0, 0, 0], count)
        self.gradient = controls.T * weights
        H = self.gradient @ controls + np.diag(np.tile([0.06, 9, 9, 12], count))
        self.factor = cho_factor(H)
        inv = Allocator(params).inverse
        self.mixer = block_diag(*([inv] * count))
        self.lower = -np.tile(inv @ self.hover, count)
        self.upper = 1 + self.lower
        self.qp = osqp.OSQP()
        self.qp.setup(
            P=sparse.csc_matrix(np.triu(H)),
            q=np.zeros(4 * count),
            A=sparse.csc_matrix(self.mixer),
            l=self.lower,
            u=self.upper,
            verbose=False,
            eps_abs=1e-6,
            eps_rel=1e-6,
        )
        self.applied = self.hover.copy()

    def set_reference_source(self, source, t):
        self.source, self.t = source, t

    def prepare_reference(self, source, duration):
        self.times = np.arange(0, duration + 1.2, 0.012)
        self.refs = np.array(
            [np.r_[reference_vector(source(t), self.params), np.zeros(4)] for t in self.times]
        )

    def set_applied_wrench(self, applied):
        self.applied = applied

    def update(self, state, reference, dt):
        x = np.r_[state_vector(state), self.applied - self.hover]
        ids = np.rint((self.t + self.preview) / 0.012).astype(int).clip(0, len(self.times) - 1)
        gradient = self.gradient @ (self.states @ x + self.offset - self.refs[ids].ravel())
        moves = cho_solve(self.factor, -gradient)
        rotor = self.mixer @ moves
        bounded = np.any((rotor < self.lower) | (rotor > self.upper))
        if bounded:
            self.qp.update(q=gradient)
            sol = self.qp.solve()
            if sol.info.status_val not in (1, 2):
                raise RuntimeError(sol.info.status)
            moves = sol.x
        u = moves[:4] + self.hover
        return WrenchCommand(u[0], u[1:]), {"constrained_solve": bool(bounded)}


class WideMPC(ReferenceController):
    """Reference-linearised MPC. Recompute the constrained optimum on each state update."""

    def prepare_reference(self, source, duration):
        super().prepare_reference(source, duration)
        with np.load(self.config["model"]) as data:
            model = dict(data)
        self.targets = np.column_stack((self.ref, self.feed - self.hover))
        us = self.feed - self.hover
        x = self.targets

        def predict(states, actions):
            if "coef" in model:
                return step(states, actions, model)
            return states @ model["A"].T + actions @ model["B"].T + model["bias"]

        val = predict(x, us)
        # Batch central differences along the frozen reference, including actuators.
        dx = np.eye(16) * 1e-5
        du = np.eye(4) * 1e-5
        a = np.stack([(predict(x + d, us) - predict(x - d, us)) / 2e-5 for d in dx], axis=2)
        b = np.stack([(predict(x, us + d) - predict(x, us - d)) / 2e-5 for d in du], axis=2)
        c = val - np.einsum("nij,nj->ni", a, x) - np.einsum("nij,nj->ni", b, us)
        # Six successive 12 ms linearizations per constant-action block.
        n = len(x) - 6
        F = np.broadcast_to(np.eye(16), (n, 16, 16)).copy()
        G = np.zeros((n, 16, 4))
        offset = np.zeros((n, 16))
        for k in range(6):
            ak = a[k : k + n]
            F = ak @ F
            G = ak @ G + b[k : k + n]
            offset = np.einsum("nij,nj->ni", ak, offset) + c[k : k + n]
        self.blocks = F, G, offset
        self.W = np.tile([50, 50, 70, 5, 5, 8, 3, 3, 5, 0.08, 0.08, 0.15, 0, 0, 0, 0], 12)
        self.U = np.tile([0.06, 9, 9, 12], 12)
        self.mixer = block_diag(*([self.allocator.inverse] * 12))
        self.lower = -np.tile(self.allocator.inverse @ self.hover, 12)

    def update(self, state, ref, dt):
        i = self.index
        pos = np.r_[state_vector(state), self.applied - self.hover]
        moves = np.zeros((16, 48))
        designs = []
        errors = []
        F, G, c = self.blocks
        for j in range(12):
            k = i + 6 * j
            pos = F[k] @ pos + c[k]
            moves = F[k] @ moves
            moves[:, 4 * j : 4 * j + 4] += G[k]
            designs.append(moves.copy())
            errors.append(pos - self.targets[k + 6])
        design = np.vstack(designs)
        grad = design.T * self.W
        H = grad @ design + np.diag(self.U)
        aim = (self.feed[i + 3 : i + 72 : 6] - self.hover).ravel()
        g = grad @ np.concatenate(errors) - self.U * aim
        sol = solve(H, -g, assume_a="pos")
        rotor = self.mixer @ sol
        if np.any((rotor < self.lower) | (rotor > self.lower + 1)):
            qp = osqp.OSQP()
            qp.setup(
                P=sparse.csc_matrix(np.triu(H)),
                q=g,
                A=sparse.csc_matrix(self.mixer),
                l=self.lower,
                u=self.lower + 1,
                verbose=False,
                eps_abs=1e-6,
                eps_rel=1e-6,
            )
            res = qp.solve()
            if res.info.status_val not in (1, 2):
                raise RuntimeError(res.info.status)
            sol = res.x
        u = sol[:4] + self.hover
        return WrenchCommand(u[0], u[1:]), {}
