# Chapter 5 flight experiments

Use the [report](REPORT.md) to choose a comparison and the [signal dictionary](signal_mapping.md) to inspect its arrays. The [protocol](protocol.json) preserves the original flight settings. The [summary](summary.json) reports each flight and the [file manifest](provenance.json) records SHA-256 digests.

| Experiment | Question | Printed figure |
|---|---|---|
| I-1 | Signal flow and position weights | [5.15](figures/Figure_5_15.pdf) |
| I-2 | The same curve at two speeds | [5.16](figures/Figure_5_16.pdf) |
| I-3 | Force estimation and motor activity | [5.17](figures/Figure_5_17.pdf) |
| I-4 | Velocity constraints and model limits | [5.18](figures/Figure_5_18.pdf), [5.19](figures/Figure_5_19.pdf) |
| II-1 | Residual forces and full predictors | [5.24](figures/Figure_5_24.pdf) |
| II-2 | Three frozen PPO policies | [5.25](figures/Figure_5_25.pdf) |
| II-3 | Tilt protection and recovery | [5.26](figures/Figure_5_26.pdf) |

[Figure 5.24_S](figures/Figure_5_24_S.pdf) is a **companion repository supplementary figure (not in printed chapter)**. It shows two interrupted trajectories and motor saturation. All figures have a 4.657-inch canvas, a vector PDF and a 600 dpi PNG.

## Offline analysis

From the repository root, follow [Path A](../README.md#path-a--reproduce-the-figures-without-airsim). To redraw just one case, add `--case I` or `--case II` to the plotting command. To inspect one flight, use the arrays directly.

```python
import numpy as np

with np.load("case_studies/data/ii1_gp_0.npz") as flight:
    error = np.linalg.norm(flight["p_d"] - flight["p"], axis=1)
    print(f"Peak error {100 * error.max():.2f} cm")
```

The [data directory](data/) contains 70 flights and two open-loop prediction arrays. The [models directory](models/) contains the three standard policies, additional checkpoints needed to reproduce the filter experiment, drag and GP documents and the [predictor training and validation files](models/predictors/). The supplementary list in the protocol distinguishes the additional policy ablation from Figure 5.25. The three entries in `primary_replacements` identify repeated flights with matched initial air-density readings. The original observations remain available.

The protocol retains historical paths inside acquisition receipts. Resolve actor, drag and GP files by basename under `case_studies/models/` and full predictors under `case_studies/models/predictors/`. The original JSONL hashes identify the source logs. The distributed arrays contain unsmoothed control and physics samples, including failures. The [verification script](scripts/verify.py) checks both time bases and paired settings before analysis. Generate a new manifest only for a new export. Regenerating it cannot independently authenticate a modified dataset.

## Full simulator run

Follow [Path B](../docs/airsim_setup.md) first. Use a dedicated simulator and a new directory. The script runs the following stages from the repository root.

1. Collect four training flights and one held-out flight in steady wind. Fit drag and GP models, replay the held-out commands and fly six matched tests.
2. Prepare reference episodes using the frozen structured predictor. Train PPO on the CPU, then deploy frozen actors in AirSim. The filter tests use the same checkpoint within each pair.
3. Run the weight, speed, wind and constraint experiments. Repeat the density-sensitive cases after initialising at their target altitudes.
4. Fly the existing full predictors on the diagnostic and held-out routes. Pack the observations into a new export, calculate metrics, redraw figures and verify the export.

The [flight driver](scripts/run_experiments.py) accepts individual stages. Use `--help` to see the interface. Figures, summaries and verification in a new export apply to the new measurements. Solver status, clock jitter, training outcomes and wall times can differ between machines. The original archive stays untouched.
