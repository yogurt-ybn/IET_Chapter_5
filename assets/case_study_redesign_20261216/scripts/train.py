"""Continuous Gaussian PPO. Fixed exploration, tanh action map, clipped surrogate and GAE."""

import sys
from pathlib import Path

import numpy as np
import torch
from policy import SCALE, SEEDS, STD, base, infer, obs
from torch import nn

sys.path.insert(0, "examples/learning_comparison")
from wide_model import step

N, H, IT = 96, 128, 96


def network(out):
    net = nn.Sequential(
        nn.Linear(18, 64), nn.Tanh(), nn.Linear(64, 64), nn.Tanh(), nn.Linear(64, out)
    )
    for l in net[::2]:
        nn.init.orthogonal_(l.weight, gain=1.414)
        nn.init.zeros_(l.bias)
    nn.init.orthogonal_(net[-1].weight, gain=0.01 if out == 4 else 1)
    return net


def train(seed, dr, episodes, model, dest):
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


if __name__ == "__main__":
    torch.set_num_threads(1)
    dest = Path(sys.argv[1])
    episodes = dict(np.load(dest / "episodes.npz"))
    model = dict(np.load("results/examples/learning_retrained/nonlinear.npz"))
    for seed in SEEDS:
        for dr in (0, 1):
            train(seed, dr, episodes, model, dest)
