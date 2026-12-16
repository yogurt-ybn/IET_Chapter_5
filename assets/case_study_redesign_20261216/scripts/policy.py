"""Identical actor inputs and physical action map in training and deployment."""

import numpy as np
from scipy.spatial.transform import Rotation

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
