# Chapter 5 · UAV Control Systems

Companion code for *UAV Systems: From Theory to Design and Practice* (IET).

What happens when a quadrotor flies the same three-dimensional curve almost twice as fast? Start with [Figure 5.16](case_studies/figures/Figure_5_16.pdf). Then follow a controller from its JSON gains to the requested thrust and body moments, through a shared motor allocator, and into a recorded AirSim flight.

[Case studies](case_studies/README.md) · [Measured results](case_studies/REPORT.md) · [Signal dictionary](case_studies/signal_mapping.md) · [AirSim setup](docs/airsim_setup.md)

![Position errors and tilt on the same spatial course at two speeds](case_studies/figures/Figure_5_16.png)

## Chapter-to-code-to-figure map

| Section | Question or method | Source | Figure |
|---|---|---|---|
| 5.3.2 | How does braking propagate through a cascade? | [PID](src/iet_ch5/controllers/pid/) | [5.15a–d](case_studies/figures/Figure_5_15.pdf), 5.16 |
| 5.3.3 | How do state weights change the response? | [Discrete LQR](src/iet_ch5/controllers/lqr/) | [5.15e–f](case_studies/figures/Figure_5_15.pdf), 5.16 |
| 5.3.4 | How does geometric control handle large tilts? | [Geometric control](src/iet_ch5/controllers/geometric/) | 5.14, [5.16](case_studies/figures/Figure_5_16.pdf), 5.17 |
| 5.3.5 | How quickly should a force observer respond? | [DOB](src/iet_ch5/controllers/dob/) | [5.17](case_studies/figures/Figure_5_17.pdf) |
| 5.3.6 | What limits the prediction model? | [Linear MPC](src/iet_ch5/controllers/mpc/) and [NMPC](src/iet_ch5/controllers/nmpc/) | [5.18](case_studies/figures/Figure_5_18.pdf), [5.19](case_studies/figures/Figure_5_19.pdf) |
| 5.3.7 | Case Study I | [Experiments I-1 to I-4](case_studies/REPORT.md#case-study-i) | 5.15–5.19 |
| 5.4.2 | Can learned dynamics improve tracking in wind? | [Drag](src/iet_ch5/learning/drag.py), [GP](src/iet_ch5/learning/gp.py), [full models](src/iet_ch5/learning/identified_mpc.py) | [5.24](case_studies/figures/Figure_5_24.pdf) |
| 5.4.3 | What does a neural policy learn across three seeds? | [PPO](src/iet_ch5/learning/ppo.py) | [5.25](case_studies/figures/Figure_5_25.pdf) |
| 5.4.4 | When does a tilt filter intervene? | [Projection and backup](src/iet_ch5/learning/safety_filter.py) | [5.26](case_studies/figures/Figure_5_26.pdf) |
| 5.4.5 | Case Study II | [Experiments II-1 to II-3](case_studies/REPORT.md#case-study-ii) | 5.24–5.26 |

## Path A · Reproduce the figures without AirSim

Allow about three minutes on a prepared Linux machine. Install [uv](https://docs.astral.sh/uv/) and make Times New Roman available to Matplotlib for print output. The repository includes all nine figure pairs. Reading them requires no Python installation.

```bash
git clone https://github.com/yogurt-ybn/IET_Chapter_5.git
cd IET_Chapter_5
uv sync --extra dev --extra plots --extra mpc --locked
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/pytest -q
.venv/bin/python case_studies/scripts/verify.py
.venv/bin/python case_studies/scripts/summarize.py
.venv/bin/python case_studies/scripts/plot_all_case_figures.py
```

Run verification before regenerating files. The checksum list describes the distributed files. PDF and font renderers can produce different bytes on other systems. Tests that require CasADi, acados or an explicitly selected AirSim instance skip when those dependencies are absent. Frozen policy inference uses NumPy.

## Path B · Fly the closed-loop experiments

Follow the [installation and telemetry checks](docs/airsim_setup.md), then use the [reproduction script](case_studies/scripts/reproduce.sh) on a dedicated Blocks instance. The simulator must expose the dynamics and rotor telemetry extension. Set aside a fresh output directory and a separate CPU training environment. See [the experiment guide](case_studies/README.md) for the stages.

## Quantitative highlights

* On the fast course, position RMS was **111.69 cm for cascaded PID, 31.53 cm for LQR and 1.53 cm for geometric control**. The PID cascade also had internal speed and acceleration limits.
* In a sustained 7 m/s wind, the rigid-body, linear-drag and GP residual NMPC variants recorded **3.97, 3.56 and 1.34 cm** respectively. The GP reduced tracking error at higher computational cost.
* For three PPO seeds, mean traversal RMS rose from **0.73 cm in calm air to 5.04 cm in crosswind**. A separate tilt-protection experiment kept all three flights within 30° at the cost of larger position errors.

## Scope and limitations

The 70 flight records include training, validation, repeated, supplementary and interrupted flights. The case studies use paused simulation time, ground-truth state feedback and bounded motor PWM. Solver and inference timings measure selected computations on the host. They give no guarantee of airborne real-time performance or safety. See [coordinates and notation](docs/model_and_conventions.md), [controller equations](docs/controller_mapping.md) and [third-party notices](THIRD_PARTY_NOTICES.md).

## Licence

The original code is available under the [MIT Licence](LICENSE). See the [third-party notices](THIRD_PARTY_NOTICES.md) for upstream components.

## Historical development branches

Earlier experiments and development records remain on the four `feat/ch5-*` branches.
