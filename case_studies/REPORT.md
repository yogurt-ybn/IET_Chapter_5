# Chapter 5 experimental results

The [archive](protocol.json) contains 70 paused AirSim flights. The controller receives ground-truth state and commands the same bounded four-motor allocator in every case. Position RMS uses trapezoidal integration over actual decision timestamps within the reference traversal. Peak position error covers the recorded control interval. Peak tilt uses the finer physics grid. Interrupted flights have no complete-traversal RMS.

## Case Study I

### I-1 · Cascade signals and LQR weights

[Figure 5.15](figures/Figure_5_15.pdf) follows a smooth horizontal transfer of 2 m between 1.0 and 3.6 s. The PID velocity command includes position feedback. At 2.340 s the commanded pitch becomes negative while forward speed is still positive. This initiates braking. The front and rear motor pairs nearly coincide within each pair.

For the LQR comparison, all three designs track position and velocity with a level attitude reference and no higher-order feedforward. Only the first two diagonal entries of the state weight change. The input weight and the 12-state model stay fixed.

| Horizontal position weight | 10–90% rise (s) | Peak pitch (°) | Peak pitch moment (mN m) | Overshoot (cm) | Mean absolute PWM step × 1000 |
|---:|---:|---:|---:|---:|---:|
| 0.5 | 0.972 | 15.75 | 20.31 | 17.23 | 0.129 |
| 8 | 0.864 | 20.65 | 26.71 | 31.16 | 0.196 |
| 160 | 0.804 | 24.78 | 36.73 | 22.55 | 0.275 |

Greater position weight shortens the rise and increases the peak moment. Overshoot is largest at the intermediate weight.

### I-2 · One spatial curve at two speeds

[Figure 5.16](figures/Figure_5_16.pdf) stretches the traversal and ramp times by a factor of 1.9 for the slower flight. The shape and heading law remain fixed. Peak reference speeds are 2.12 and 4.02 m/s. All controllers request updates every 12 ms. The PID outer loop runs every 36 ms. LQR uses its usual feedforward here. Each combination was flown twice. The table uses the first density-matched repeat.

| Course | Controller | RMS (cm) | Maximum (cm) | Peak tilt (°) |
|---|---|---:|---:|---:|
| Slow | Cascaded PID | 6.20 | 13.05 | 14.19 |
| Slow | LQR | 9.00 | 16.07 | 11.54 |
| Slow | Geometric | 0.47 | 0.88 | 11.38 |
| Fast | Cascaded PID | 111.69 | 216.94 | 23.76 |
| Fast | LQR | 31.53 | 52.65 | 42.46 |
| Fast | Geometric | 1.53 | 2.50 | 39.82 |

All slow trials met the 15 cm threshold. Both fast repeats of PID and LQR missed it. They completed the course without motor saturation. The PID cascade also limits each velocity command to 2 m/s and each acceleration command to 2.5 m/s². Attitude representation alone cannot explain the differences.

### I-3 · Wind rejection and observer bandwidth

In [Figure 5.17](figures/Figure_5_17.pdf) the simulator applies a wind velocity of (8, −4, 0) m/s in NWU from 7 to 9 s. The geometric gains are unchanged. The displacement and motor statistics use the 7–10 s window.

| Compensation | Peak displacement (cm) | Time to 90% (s) | Largest single-motor PWM step |
|---|---:|---:|---:|
| Off | 17.61 | — | 0.000666 |
| 5 rad/s | 8.10 | 0.521 | 0.001441 |
| 30 rad/s | 7.25 | 0.104 | 0.003972 |

The higher bandwidth brings the estimated x force to 90% of its mean over 8.7–9.0 s sooner. The largest PWM changes occur around wind transitions. The force estimate includes model discrepancy. The simulator supplies wind velocity, not a force measurement.

### I-4 · Constraints and prediction models

[Figure 5.18](figures/Figure_5_18.pdf) changes only the predicted component velocity bounds. In the first repeat, disabling the box gives a peak x velocity of 0.98374 m/s and a maximum position error of 0.43 cm. With the box enabled, these become 0.34785 m/s and 92.76 cm. Both repeats slightly exceed the nominal component bound of 0.6/√3 ≈ 0.34641 m/s. The second peak is 0.34808 m/s.

[Figure 5.19](figures/Figure_5_19.pdf) compares two complete implementations. In each fast flight the linear MPC rejected 231 of 292 solver updates and handed control to LQR. Across both repeats there were 389 primal infeasibility reports, two inaccurate infeasibility reports, 30 inaccurate solutions and 41 timeouts. NMPC accepted all 875 updates across its two flights (438 and 437). Figure 5.19 shows the first flight of each pair. Its 231 linear MPC rejections comprise 194 primal infeasibility reports, one inaccurate infeasibility report, 14 inaccurate solutions and 22 timeouts. A successful real-time iteration reports an accepted step without guaranteeing convergence of the nonlinear programme.

| Controller | Traversal RMS (cm) | Solver P50 (ms) | P95 (ms) | Maximum (ms) |
|---|---:|---:|---:|---:|
| Linear MPC with LQR backup | 33.2 | 0.505 | 8.053 | 8.351 |
| Rigid-body NMPC | 0.384 | 2.044 | 3.653 | 7.888 |

The linear model uses 36 ms stages and state boxes. NMPC uses 24 ms stages, motor lag and coupled actuator bounds. The time distributions include failed calls and exclude held commands. Only the bound switch in Figure 5.18 isolates a single constraint.

## Case Study II

### II-1 · Force learning and full predictors

[Figure 5.24](figures/Figure_5_24.pdf) uses a steady 7 m/s wind along the NWU x axis. The nominal mass is 1 kg. Four complete flights train the diagonal drag and 64-support-point Gaussian process models. An independent flight supplies 11 non-overlapping command-replay windows. Each starts from the measured state and runs without further resets. Each model then flies the same separate test course twice.

| Model | Force RMS (N) | 24 ms position RMS (mm) | 0.96 s position RMS (cm) | Closed-loop RMS / maximum (cm) | Peak tilt (°) |
|---|---:|---:|---:|---:|---:|
| Rigid body | 0.465 | 0.148 | 21.06 | 3.97 / 6.54 | 40.69 |
| Linear drag | 0.367 | 0.110 | 16.14 | 3.56 / 4.12 | 41.00 |
| GP residual | 0.331 | 0.113 | 15.02 | 1.34 / 2.27 | 40.83 |

Linear drag gives the smallest one-step position error. The GP gives the smallest horizon and closed-loop errors. The drag term vanishes at rest, even in a steady wind. The GP can learn a non-zero offset in this particular wind field. These flights do not test generalisation to a different wind direction.

Panel (d) uses a **separate calm-air dataset**. Training coverage increases from three flights reaching 11.2° to nine reaching 42.1°. Over a 0.864 s horizon the narrow linear, wider linear and structured nonlinear models have endpoint RMS values of 39.14, 34.41 and 1.53 cm. The [supplementary figure](figures/Figure_5_24_S.pdf) marks interrupted flights with crosses. Panel (d) uses the legend order from bottom to top, with a rise marking saturation.

| Full predictor and controller | Diagnostic RMS (cm) | Held-out RMS or interruption | Held-out saturation |
|---|---:|---|---:|
| Narrow linear, original MPC | 15.53 | 13.86 cm | 0% |
| Wide linear, original MPC | 14.26 | Tilt abort at 7.43 s | 11.94% |
| Wide linear, preview MPC | 8.58 | Tilt abort at 5.23 s | 21.28% |
| Structured, preview MPC | 0.56 | 0.60 cm | 0% |

The first two rows isolate training coverage. The last two share a preview law. These full-predictor logs contain total controller update times only.

### II-2 · Neural policy learning

[Figure 5.25](figures/Figure_5_25.pdf) shows three standard PPO policies, seeded with 731, 732 and 733. Each received 1,179,648 training transitions. The final network adds a bounded wrench correction to feedforward and fixed feedback. On the same spatial course the crosswind is 7 m/s along positive NWU y from 2 to 11 s.

| Condition | Mean traversal RMS (cm) | Range over three seeds (cm) | Below 10 cm |
|---|---:|---:|---:|
| Calm | 0.73 | 0.33–1.31 | 3/3 |
| Crosswind | 5.04 | 4.53–5.48 | 3/3 |

| Computation | Median (ms) | P95 (ms) | Maximum (ms) |
|---|---:|---:|---:|
| NumPy actor | 0.01314 | 0.02300 | 0.08535 |
| Rigid-body NMPC | 0.956 | 1.635 | 4.364 |
| Linear-drag NMPC | 1.101 | 1.503 | 3.121 |
| GP NMPC | 7.994 | 14.269 | 26.090 |

Actor timing pools the six standard-policy test flights and covers the neural forward pass. The largest observation was 0.085351 ms on the crosswind flight with seed 733. NMPC timings pool actual acados calls on the corresponding two windy flights in II-1. The routes differ. Neither timing includes communication, allocation or reference preparation. The longest GP solve exceeded the 24 ms design period.

### II-3 · Predictive tilt protection

[Figure 5.26](figures/Figure_5_26.pdf) uses seed 731 and 220 ms preview. For each seed, the unprotected and protected flights share the same frozen checkpoint and the same aggressive reference. The action panels show 1.8–4.4 s. The correction norm is in N m because the collective is unchanged.

| Setting | Mean RMS (cm) | Peak tilt (°) | Within 30° | Below 15 cm RMS |
|---|---:|---:|---:|---:|
| Motor limits only | 6.44 | 40.48 | 0/3 | 3/3 |
| 80 ms preview | 40.24 | 26.00 | 3/3 | 0/3 |
| 220 ms preview | 42.81 | 26.00 | 3/3 | 0/3 |

The shorter preview produced 230, 224 and 229 projections without backup. The longer preview activated recovery blending for 24, 24 and 25 updates, including two fully blended updates per seed. All protected flights stayed within the teaching boundary. All missed the position criterion. The separate simulator abort threshold was 1.1 rad. These observations establish neither safety certification nor real-time deployment.
