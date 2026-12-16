# Model and conventions

## Coordinates and signals

The inertial frame is north, west, up (NWU). The body frame is forward, left, up (FLU). The matrix $\boldsymbol R\in SO(3)$ maps body coordinates into inertial coordinates. Both AirSim basis changes use $\boldsymbol C=\operatorname{diag}(1,-1,-1)$, so $\boldsymbol R=\boldsymbol C\boldsymbol R_{\mathrm{NED}\leftarrow\mathrm{FRD}}\boldsymbol C$. See [frames.py](../src/iet_ch5/frames.py).

The rigid-body state $\boldsymbol x$ comprises position $\boldsymbol p$, velocity $\boldsymbol v$, rotation $\boldsymbol R$ and body angular velocity $\boldsymbol\omega$. The controlled output is $\boldsymbol y=\boldsymbol c(\boldsymbol x)$. The sensor model is $\boldsymbol y_{\mathrm m}=\boldsymbol h(\boldsymbol x)+\boldsymbol n$. The book flights feed back simulator truth. Translation errors use desired minus actual, for example $\boldsymbol e_{\mathrm p}=\boldsymbol p_{\mathrm d}-\boldsymbol p$.

## Dynamics

For mass $m$, body inertia $\boldsymbol J$, gravity magnitude $g$ and $\boldsymbol e_3=[0,0,1]^{\mathrm T}$, the positive-thrust convention in (5.8) gives

$$
\dot{\boldsymbol p}=\boldsymbol v,\qquad
m\dot{\boldsymbol v}=T\boldsymbol R\boldsymbol e_3-mg\boldsymbol e_3+\boldsymbol d_{\mathrm f}.
$$

$$
\dot{\boldsymbol R}=\boldsymbol R[\boldsymbol\omega]_\times,\qquad
\boldsymbol J\dot{\boldsymbol\omega}=\boldsymbol\tau-\boldsymbol\omega\times(\boldsymbol J\boldsymbol\omega)+\boldsymbol d_\tau.
$$

The skew matrix satisfies $[\boldsymbol\omega]_\times\boldsymbol a=\boldsymbol\omega\times\boldsymbol a$. Hats denote estimates. The disturbance force $\boldsymbol d_{\mathrm f}$ is in NWU. The disturbance moment $\boldsymbol d_\tau$ is in FLU.

The physical input is $\boldsymbol u=[T,\boldsymbol\tau^{\mathrm T}]^{\mathrm T}$. The request is $\boldsymbol u_{\mathrm c}=[T_{\mathrm c},\boldsymbol\tau_{\mathrm c}^{\mathrm T}]^{\mathrm T}$. The geometric controller constructs the desired inertial **vector** $\boldsymbol f_{\mathrm c}$, then projects it onto the current thrust axis to obtain the **scalar** $T_{\mathrm c}=\boldsymbol f_{\mathrm c}^{\mathrm T}\boldsymbol R\boldsymbol e_3$, limited below by zero.

## Allocation and constraints

[Allocation](../src/iet_ch5/allocation.py) derives each column of the mixing matrix from the rotor position, normal, spin direction, maximum thrust, reaction moment and air-density ratio. It first tries the inverse map. When any motor would exceed the interval [0, 1], a weighted bounded least-squares problem allocates the request. Filtered rotor telemetry gives a separate applied-wrench estimate. The motor commands and the measured rotor state can differ during transients.

The inertia matrix $\boldsymbol J$ is distinct from the optimisation cost $\mathcal J$ and its terminal term $V_{\mathrm f}$. Input weights use $\boldsymbol W$, while $\boldsymbol R$ denotes rotation. Model and policy parameters use $\boldsymbol\vartheta$. Pitch uses $\theta$. Thrust-axis tilt is $\arccos(\boldsymbol e_3^{\mathrm T}\boldsymbol R\boldsymbol e_3)$ and can differ from pitch.

A certified input set $\mathcal U_{\mathrm{cert}}$ concerns constraints on predicted motion. A motor box only limits individual actuator amplitudes. The local half-space in [the filter](../src/iet_ch5/learning/safety_filter.py) illustrates projection, without a certificate of forward invariance under lag and actuator saturation.
