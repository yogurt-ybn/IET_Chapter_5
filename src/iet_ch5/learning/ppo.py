"""Identical actor inputs and physical action map in training and deployment."""

from pathlib import Path
from time import perf_counter_ns

import numpy as np
from scipy.spatial.transform import Rotation

from ..controllers.lqr.controller import state_vector
from ..types import WrenchCommand
from .gp import sha256
from .predictor import step
from .reference import ReferenceController
from .safety_filter import project

SCALE = np.array([0.8, 0.038, 0.038, 0.012])
# R^T ep, R^T ev, first two rotation columns, rates and body integral
STD = np.array([0.08] * 3 + [0.2] * 3 + [2.0] * 6 + [4.0] * 3 + [0.12] * 3)
SEEDS = (731, 732, 733)


def obs(x, ref, integral):
    R = Rotation.from_euler("xyz", x[:, 6:9]).as_matrix()
    delta = (ref[:, :6] - x[:, :6]).reshape(-1, 2, 3)
    local = delta @ R
    return (
        np.column_stack(
            [
                local.reshape(-1, 6),
                R[:, :, 0],
                R[:, :, 1],
                x[:, 9:12],
                np.einsum("bi,bij->bj", integral, R),
            ]
        )
        / STD
    )


def base(x, ref, feed, K):
    d = x[:, :12] - ref
    c, s = np.cos(ref[:, 8]), np.sin(ref[:, 8])
    for i in (0, 3):
        a, b = d[:, i].copy(), d[:, i + 1].copy()
        d[:, i] = c * a + s * b
        d[:, i + 1] = c * b - s * a
    return feed + d @ K.T


def infer(weights, z):
    for i in (0, 2, 4):
        z = np.tanh(weights[str(i) + ".weight"] @ z + weights[str(i) + ".bias"])
    return z


# Each row selects tracking errors for a single wrench channel; coefficients are
# trainable. Signs encode the chapter's NWU/FLU convention.
FEATURES = [[2, 5], [1, 4, 6, 9], [0, 3, 7, 10], [8, 11]]
START = np.array([-2.0, -2.0, 0.06, 0.08, -0.38, -0.09, -0.06, -0.08, -0.38, -0.09, -0.22, -0.09])


def policy_matrix(theta):
    matrix = np.zeros(theta.shape[:-1] + (4, 12))
    offset = 0
    for axis, columns in enumerate(FEATURES):
        for column in columns:
            matrix[..., axis, column] = START[offset] * np.exp(theta[..., offset])
            offset += 1
    return matrix


class FrozenActor:
    """NumPy forward pass. The input is an already normalised 18-component observation."""

    def __init__(self, path, expected_sha256):
        if sha256(path) != expected_sha256:
            raise ValueError("Checkpoint changed")
        with np.load(path, allow_pickle=False) as weights:
            self.weights = dict(weights)
        if not (
            np.array_equal(self.weights["std"], STD)
            and np.array_equal(self.weights["scale"], SCALE)
        ):
            raise ValueError("Checkpoint observation or action scaling mismatch")

    def __call__(self, z):
        return infer(self.weights, z)


class Actor(ReferenceController):
    def reset(self, state, ref, params):
        super().reset(state, ref, params)
        self.policy = FrozenActor(self.config["file"], self.config["sha256"])
        self.integral = np.zeros(3)
        self.blend = 0.0

    def protect(self, state, cand):
        result = project(
            state,
            cand,
            self.params.J,
            self.ref[self.index, 8],
            guard_deg=self.config["guard_deg"],
            gain=self.config["gain"],
            preview_s=self.config.get("preview_s", 0.08),
        )
        self.blend = result.blend
        return result.command, int(result.mode), result.risk_deg

    def update(self, state, ref, dt):
        i = self.index
        x = state_vector(state)[None, :]
        target = self.ref[i : i + 1]
        self.integral = np.clip(self.integral + 0.012 * (target[0, :3] - state.p), -0.25, 0.25)
        z = obs(x, target, self.integral[None, :])[0]
        t = perf_counter_ns()
        residual = self.policy(z)
        ms = (perf_counter_ns() - t) / 1e6
        cand = base(x, target, self.feed[i : i + 1], self.policy.weights["K"])[0] + SCALE * residual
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


N, H, IT = 96, 128, 96


def network(out):
    from torch import nn

    net = nn.Sequential(
        nn.Linear(18, 64), nn.Tanh(), nn.Linear(64, 64), nn.Tanh(), nn.Linear(64, out)
    )
    for layer in net[::2]:
        nn.init.orthogonal_(layer.weight, gain=1.414)
        nn.init.zeros_(layer.bias)
    nn.init.orthogonal_(net[-1].weight, gain=0.01 if out == 4 else 1)
    return net


def train(seed, dr, episodes, model, dest):
    import torch
    from torch import nn

    rng = np.random.default_rng(seed)
    torch.manual_seed(seed)
    actor, critic = network(4), network(1)
    params = list(actor.parameters()) + list(critic.parameters())
    opt = torch.optim.Adam(params, lr=0.00055, eps=1e-5)
    history = []
    for it in range(IT):
        series = episodes[str(it % 4)]
        idx = rng.integers(0, len(series) - H - 1, N)
        x = np.column_stack([series[idx, :12], series[idx, 12:] - model["hover"]])
        x[:, :6] += rng.normal(size=(N, 6)) * np.array([0.035, 0.035, 0.035, 0.06, 0.06, 0.06])
        bias = rng.uniform(-1.1, 1.1, (N, 3)) * [1.0, 1.0, 0.2] * dr
        integral = np.zeros((N, 3))
        sigma = 0.28 - 0.16 * it / IT
        batch = []
        with torch.no_grad():
            for j in range(H):
                ref = series[idx + j, :12]
                integral = np.clip(integral + 0.012 * (ref[:, :3] - x[:, :3]), -0.25, 0.25)
                z = torch.tensor(obs(x, ref, integral), dtype=torch.float32)
                mu = actor(z)
                a = mu + sigma * torch.randn_like(mu)
                delta = np.tanh(a.numpy())
                u = base(x, ref, series[idx + j, 12:], episodes["K"]) + SCALE * delta
                pwm = u @ episodes["inverse"].T
                assert np.all((pwm >= 0) & (pwm <= 1))
                x = step(x, u - model["hover"], model)
                x[:, 3:6] += 0.012 * bias
                err = x[:, :6] - series[idx + j + 1, :6]
                e2 = np.sum(err[:, :3] ** 2, 1)
                reward = -(28 * e2 + 0.7 * np.sum(err[:, 3:] ** 2, 1) + 0.012 * np.sum(delta**2, 1))
                batch.append(
                    (z, a, mu, critic(z).flatten(), torch.Tensor(reward), torch.Tensor(e2))
                )
            zs, actions, old, value, reward, err = [torch.stack(f) for f in zip(*batch)]
            adv = torch.zeros_like(value)
            gae = next_v = 0.0
            for j in reversed(range(H)):
                gae = reward[j] + 0.99 * next_v - value[j] + 0.99 * 0.97 * gae
                adv[j] = gae
                next_v = value[j]
            ret = (value + adv).flatten()
            adv = ((adv - adv.mean()) / (adv.std() + 1e-8)).flatten()
            z, a, old = [w.flatten(0, 1) for w in (zs, actions, old)]
        for _ in range(4):
            for b in torch.randperm(H * N).split(1024):
                ratio = (
                    ((a[b] - old[b]) ** 2 - (a[b] - actor(z[b])) ** 2).sum(1) / (2 * sigma**2)
                ).exp()
                loss = -torch.minimum(ratio * adv[b], ratio.clamp(0.8, 1.2) * adv[b]).mean()
                loss += 0.5 * (critic(z[b]).flatten() - ret[b]).square().mean()
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(params, 0.5)
                opt.step()
        history.append([(it + 1) * N * H, reward.sum(0).mean().item(), err.mean().sqrt().item()])
    weights = {k: v.detach().numpy() for k, v in actor.state_dict().items()}
    np.testing.assert_allclose(
        infer(weights, z[0].numpy()), actor(z[0]).tanh().detach().numpy(), atol=2e-6
    )
    np.savez_compressed(
        dest / f"actor_{dr}_{seed}.npz",
        **weights,
        K=episodes["K"],
        scale=SCALE,
        std=STD,
        history=history,
        seed=seed,
        dr=dr,
        torch_version=str(torch.__version__),
    )
    print(seed, dr, np.mean(history[:8], axis=0), np.mean(history[-8:], axis=0), flush=True)


def train_all(dest, model_path):
    import torch

    torch.set_num_threads(1)
    dest = Path(dest)
    episodes = dict(np.load(dest / "episodes.npz"))
    model = dict(np.load(model_path))
    for seed in SEEDS:
        for dr in (0, 1):
            train(seed, dr, episodes, model, dest)
