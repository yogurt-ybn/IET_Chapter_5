"""Frozen passive diagonal body drag for matched nominal/GP ablations."""

import json
from pathlib import Path

import numpy as np

from .gp import sha256


class Drag:
    def __init__(self, document):
        self.document = document
        self.d = np.asarray(document["D"], float)
        if (
            document["schema"] != "iet-ch5/drag-v1"
            or self.d.shape != (3,)
            or not np.isfinite(self.d).all()
            or (self.d < 0).any()
        ):
            raise ValueError("Invalid body drag")

    @classmethod
    def fit(cls, features, labels, context):
        """Passive least-squares fit in FLU, with no intercept or thrust term."""
        V = features[:, :3]
        D = np.maximum(0.0, -(V * labels).sum(0) / (V * V).sum(0))
        return cls(dict(schema="iet-ch5/drag-v1", context=context, D=D))

    @classmethod
    def load(cls, path, expected_hash):
        if sha256(path) != expected_hash:
            raise ValueError("Drag checksum mismatch")
        return cls(json.loads(Path(path).read_text()))

    def symbolic(self, features):
        import casadi as ca

        return -ca.DM(self.d) * features[:3]

    def predict(self, features):
        return -self.d * np.atleast_2d(features)[:, :3]
