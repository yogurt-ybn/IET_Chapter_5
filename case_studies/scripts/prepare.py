"""Reference-only episodes, using a model validated on a separate nominal flight."""

import json
import sys
from pathlib import Path

import numpy as np

from iet_ch5.allocation import Allocator
from iet_ch5.learning.dataset import vehicle
from iet_ch5.learning.ppo import policy_matrix
from iet_ch5.learning.reference import DT, reference_grid
from iet_ch5.trajectories import Trajectory, load_trajectory


def prepare(path):
    p = vehicle(json.loads(Path("case_studies/models/predictors/vehicle.json").read_text()))
    # Deliberately limit manoeuvre range in training.
    data = dict(K=policy_matrix(np.zeros(12)), inverse=Allocator(p).inverse)
    for i, name in enumerate(["circle", "helix", "transfer", "figure_eight"]):
        tr = Trajectory(load_trajectory(name))
        ref, feed = reference_grid(tr.at, tr.duration, p)
        data[str(i)] = np.column_stack((ref, feed))[: int(tr.duration / DT)]
    np.savez(path, **data)


if __name__ == "__main__":
    prepare(sys.argv[1])
