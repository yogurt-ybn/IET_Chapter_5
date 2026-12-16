# Controller and equation guide

The links below follow the signal path from the rigid-body model in (5.8) to the safety projection in (5.29). See [notation](model_and_conventions.md) for frames and the [signal dictionary](../case_studies/signal_mapping.md) for the recorded quantities.

| Section | Implementation | Interpretation |
|---|---|---|
| 5.3.1 · (5.8) | [Physical records](../src/iet_ch5/types.py), [dynamics](../src/iet_ch5/controllers/nmpc/model.py), [allocation](../src/iet_ch5/allocation.py) | The model propagates applied thrust and moments. The controller requests a wrench before allocation. |
| 5.3.2 · (5.9)–(5.10) | [PID](../src/iet_ch5/controllers/pid/controller.py) | Position feedback generates a bounded velocity command. Velocity feedback and acceleration feedforward determine the desired thrust axis. The pitch example extends to three axes. The rate loop uses filtered PI feedback with a bounded integral and gyroscopic compensation. There is no explicit derivative term. |
| 5.3.3 · (5.11)–(5.12) | [LQR](../src/iet_ch5/controllers/lqr/controller.py) | The chapter develops continuous horizontal feedback. The implementation discretises the 12-state hover model by matrix exponential and solves the discrete Riccati equation. With actual-minus-reference deviation the controller subtracts the gain times this deviation. |
| 5.3.4 · (5.13)–(5.15) | [Geometric](../src/iet_ch5/controllers/geometric/controller.py) and [rotation helpers](../src/iet_ch5/controllers/common.py) | The commanded thrust direction and heading determine attitude. The implementation uses actual-minus-desired rotation and rate errors with negative feedback, equivalent to the opposite error sign and positive gains in (5.14)–(5.15). |
| 5.3.5 · (5.16)–(5.17) | [DOB](../src/iet_ch5/controllers/dob/controller.py) | The flight experiment applies the cancellation principle of (5.16) to inertial force. It subtracts the estimated force before constructing the desired attitude. The chapter also discusses moment cancellation and the sliding-mode example (5.17). Neither is flown here. |
| 5.3.6 · (5.18)–(5.20) | [Linear MPC](../src/iet_ch5/controllers/mpc/controller.py) and [NMPC](../src/iet_ch5/controllers/nmpc/controller.py) | Both optimise a horizon then apply the first command. The [allocator](../src/iet_ch5/allocation.py) links motor bounds to the commanded wrench in (5.19). OSQP enforces near-hover state and actuator boxes. acados uses a 17-state model with quaternion and motor dynamics. Failed calls trigger LQR or geometric backup respectively. |
| 5.3.7 · (5.21) | [Case Study I](../case_studies/REPORT.md#case-study-i) | All controllers return thrust and body moments through the [same loop](../src/iet_ch5/runner.py). The experiment driver isolates the horizontal position weight, trajectory timing, observer bandwidth and predicted component limits. |
| 5.4.2 · (5.22)–(5.25) | [Labels](../src/iet_ch5/learning/dataset.py), [drag](../src/iet_ch5/learning/drag.py), [GP](../src/iet_ch5/learning/gp.py), [wind experiment](../src/iet_ch5/learning/wind.py) | The implementation of (5.23) integrates nominal acceleration across the measurement window and expresses the force discrepancy in body coordinates. Equation (5.24) illustrates a squared-error objective. The GP implementation estimates hyperparameters by minimising the negative log marginal likelihood on 64 training points. Both models enter the translation equation through the same rotation and mass. |
| 5.4.2 | [Full prediction](../src/iet_ch5/learning/predictor.py) and [learned MPC](../src/iet_ch5/learning/identified_mpc.py) | Regress the increments of all 16 states, including actuator channels. A common preview law isolates the predictor structure. |
| 5.4.3 · (5.26)–(5.27) | [PPO](../src/iet_ch5/learning/ppo.py) and [reference table](../src/iet_ch5/learning/reference.py) | The observation, stochastic training policy, clipped surrogate, value estimate and deterministic frozen policy share the same physical action map. |
| 5.4.4 · (5.28)–(5.29) | [Safety filter](../src/iet_ch5/learning/safety_filter.py) | The actor adds a learned correction to feedforward and fixed feedback in (5.28). The local version of (5.29) uses identity moment weights and preserves collective thrust. |
| 5.4.5 | [Case Study II](../case_studies/REPORT.md#case-study-ii) | Command replay, independent tracking, three policy seeds and paired protection tests. |

## Reconstructing the projection

The 30° teaching limit has a 26° internal guard. Define $h=R_{33}-\cos(26^\circ)$ and impose $\ddot h+2k\dot h+k^2h\geq0$ with $k=13$ per second. Substitution of the instantaneous rigid-body acceleration gives $\boldsymbol a^{\mathrm T}\boldsymbol\tau+b\geq0$. Let $\boldsymbol\tau_0$ denote the candidate after any recovery blend. When the margin is negative and the normal is non-degenerate, the controller adds

$$
\Delta\boldsymbol\tau=-\frac{\boldsymbol a^{\mathrm T}\boldsymbol\tau_0+b}{\boldsymbol a^{\mathrm T}\boldsymbol a}\boldsymbol a.
$$

The preview extrapolates the vertical component of the thrust axis. Predicted tilt from 28° to 30° blends in a level-attitude proportional–derivative recovery moment, using yaw from the planned rotation matrix. The projection follows this blend. The collective passes through unchanged. Figure 5.26 uses 220 ms preview. The archive also contains shorter 80 ms trials. These settings were evaluated only on the recorded simulation tasks.
