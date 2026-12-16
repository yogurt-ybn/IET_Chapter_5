# Signal dictionary

Use SI units and the [NWU and FLU conventions](../docs/model_and_conventions.md). Every flight has a decision clock and a physical sampling clock. No smoothing or subsampling is applied to either record.

| Quantity | Array | Meaning |
|---|---|---|
| Time | `t`, `dt`, `timestamp_ns` | Relative simulation time and control interval in seconds, absolute timestamp in ns |
| Reference | `p_d`, `v_d`, `a_d`, `jerk_d`, `snap_d` | NWU reference and its first four derivatives |
| Measured state | `p`, `v`, `R`, `omega` | NWU position and velocity, body-to-world rotation, FLU angular rate in rad/s |
| Position error | `ep`, `error` | Desired minus actual position and its Euclidean norm in metres |
| Attitude | `R_d`, `pitch_d`, `pitch`, `tilt_deg`, `e_R` | Method-specific target, desired and actual Euler pitch in degrees, tilt from the thrust axis in degrees and signed rotation error |
| Requested input | `T_c`, `tau_c` | Scalar collective in N and FLU moment vector in N m before allocation |
| Allocator | `pwm`, `saturation`, `allocated`, `applied` | Four bounded commands and limit flags, steady mapped wrench and telemetry-based applied wrench |
| Computation | `controller_ms`, `solve_time_ms`, `solved`, `solver_status` | Whole update, internal solve time, solver invocation and reported status. A failed call still counts as an invocation. Held commands have no new solve time. |
| Recovery | `backup_active` | Backup command or blended recovery, including held updates |

The Python record WrenchCommand retains its historical scalar member name for compatibility. Its first vector entry maps to T_c. The geometric vector maps to force_c. LQR uses actual-minus-reference state deviation with a negative gain. The geometric controller also pairs its internal attitude-error sign with negative feedback.

## Experiment-specific arrays

* **I-1** uses v_c for the held PID velocity demand. A, B, Q, W, P and K are the LQR plant, weights, Riccati solution and gain. The isolated weight study uses level reference attitude. The usual near-hover tilt reference is reconstructed in I-2.
* **I-3** uses wind_nwu for injected velocity, d_f_hat for the observer estimate and force_c for the inertial thrust demand. The disabled observer still computes its estimate. Only compensation is disabled.
* **I-4** records vx_limit for the nominal component bound. Check solved before counting fallback events. The fraction of time spent in backup and the fraction of rejected solves have different denominators.
* **II-1** uses label_t for the separate 24 ms force windows after the 0.12 s warm-up. Features are mean body velocity and applied collective. The body target lab_B is the mass-scaled difference between observed velocity change per second and integrated mean nominal acceleration, rotated at the window midpoint. The d_f_lab, drag_hat, gp_hat and d_f_hat arrays express forces in NWU. A label can include discretisation and rotor phase errors. The two validation files contain prediction minus observation with axes for window, horizon time and six position and velocity components.
* **II-2** stores normalised action corrections in action and forward-pass time in actor_ms. The history columns in each actor checkpoint are cumulative transitions, mean episode return and position RMS in metres. Use the three actor_0 checkpoints for Figure 5.25.
* **II-3** uses the actor_1 checkpoint for each matched seed. T_cand and tau_cand are the candidate wrench. The margin constraint_margin equals 30° minus measured tilt. Modes 0, 1 and 2 mean Pass, Project and Backup. The variable blend gives the recovery fraction and risk_deg the extrapolated tilt. Figure 5.26 shows the moment correction norm because the filter leaves the collective unchanged.

## Physics samples

The arrays physics_t and physics_ns index physics_p, physics_v, physics_R, physics_omega, collision and rotor. Rotor channels contain the raw command, filtered command, speed, thrust and reaction torque scaler in that order. The physical record includes the response after the final decision. Match timestamps instead of assuming four samples per decision. A few intervals last about 15 ms.
