"""Structured 16-state increment model used for validation and PPO rollouts."""

import numpy as np


def features(x, u, hover):
    roll, pitch, yaw = x[:, 6:9].T
    sr, sp, sy = np.sin([roll, pitch, yaw])
    cr, cp, cy = np.cos([roll, pitch, yaw])
    axis = np.column_stack((cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr))
    p, q, r = x[:, 9:12].T
    qr = q * sr + r * cr
    # Kinematic features for Euler rates, projected rotor thrust, and gyroscopic products.
    return np.column_stack(
        (
            x[:, 3:],
            u,
            axis * (hover[0] + x[:, 12:13]),
            axis * (hover[0] + u[:, :1]),
            sp / np.maximum(cp, 0.2) * qr,
            (cr - 1) * q - sr * r,
            qr / np.maximum(cp, 0.2) - r,
            p * q,
            q * r,
            p * r,
            np.ones(len(x)),
        )
    )


def step(x, u, model):
    return x + features(x, u, model["hover"]) @ model["coef"]
