# Dynamics learning and policy control

## Section 5.4.2

[dataset.py](dataset.py) matches physical timestamps to held commands. [drag.py](drag.py) fits a non-negative diagonal model. [gp.py](gp.py) fits independent RBF posterior means using a deterministic 64-point subset. [wind.py](wind.py) fits both to the same flights and replays commands through the Runge–Kutta integrator in [workflow.py](workflow.py). The [structured predictor](predictor.py) and [identified MPC](identified_mpc.py) use a separate calm-air dataset.

## Section 5.4.3

[ppo.py](ppo.py) defines the actor and critic, each with two 64-unit tanh hidden layers. PyTorch is imported only during training. The policy observes body-frame position and velocity errors, the first two rotation columns, body rates and a rotated position-error integral. The 18 components use group scales of 0.08 m, 0.2 m/s, 2, 4 rad/s and 0.12 m s. The integral is clipped per inertial axis at ±0.25 m s.

The training loop uses 96 updates, 96 parallel episodes of 128 steps per update, four epochs, minibatches of 1,024, discount 0.99, GAE factor 0.97 and probability ratio clipping to [0.8, 1.2]. The negative reward weights squared position error, squared velocity error and squared normalised correction by 28, 0.7 and 0.012. The simulator for training is the frozen identified model. The [flight driver](../../../case_studies/scripts/run_experiments.py) evaluates the exported actors in AirSim.

Use the checksum from the flight protocol to load a frozen actor. The following example takes a normalised observation and returns a dimensionless correction.

```python
import json
from pathlib import Path
import numpy as np
from iet_ch5.learning.ppo import FrozenActor, SCALE

root = Path("case_studies")
flight = json.loads((root / "protocol.json").read_text())["flights"]["ii2_calm_0_731"]
actor = FrozenActor(root / "models/actor_0_731.npz", flight["controller"]["sha256"])
correction = SCALE * actor(np.zeros(18))
```

The four corrections are bounded by 0.8 N, 0.038 N m, 0.038 N m and 0.012 N m. The controller adds them to trajectory feedforward and fixed state feedback. It sends the resulting wrench to the common allocator.

## Section 5.4.4

[safety_filter.py](safety_filter.py) returns a command, mode, predicted tilt and mixing fraction. Pass leaves the candidate unchanged. Project modifies the moment. Backup mixes in the level recovery law before projection. See the [derivation](../../../docs/controller_mapping.md#reconstructing-the-projection).
