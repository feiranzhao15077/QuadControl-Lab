# Final figure captions

These captions accompany the frozen Phase 3.7.10 evidence map. All plots show one
synthetic, noiseless, disturbance-free `ATTITUDE_STEP` condition with seed 0 unless a
caption explicitly identifies a controlled estimator-input case. The panels do not
establish real-flight behavior, robustness, stability, or general estimator accuracy.

## Figure 1. Paired observation-source architecture

The formal pair shares the plant, controller, mixer, actuator, RK4 integration,
reference, and initialization. The IDEAL_BENCHMARK arm supplies a truth observation;
the ESTIMATED_ATTITUDE_LOOP arm passes an Ideal IMU sample through the
MinimalAttitudeEstimator and consumer adapter before the same controller. This is a
schematic of the frozen experiment design, sourced from the Phase 3.7.1 paired and
Phase 3.7.8 Layer B protocols. It is neither a full flight-stack diagram nor a
measured-performance result. No hardware or real flight is represented.

## Figure 2. Formal paired closed-loop response

Phase 3.7.2 published IDEAL_BENCHMARK and ESTIMATED_ATTITUDE_LOOP trajectories
(P-I/P-E) under the fixed +10° roll command, seed 0, and 10 s horizon. Panels show
(a) committed-state true ZYX roll, (b) committed-state true body roll rate, and
(c) control-event roll torque command, without smoothing or point exclusion. The
displayed paired attitude, body-rate, and torque-vector RMS distances are the
Phase 3.7.3 predeclared values; the torque-vector number is not the RMS of the
single roll-torque component plotted in panel (c). The pair demonstrates trajectory
separation after replacing the observation source under matched simulation
conditions. It does not compare controller algorithms or establish stability or
superiority.

## Figure 3. Recorded observation, command, and state separation

The same Phase 3.7.2 published trajectory pair (P-I/P-E) supplies (a) consumed
ESTIMATED observation roll and same-side committed truth at its sample index,
(b) their quaternion angular distance, (c) the predeclared pointwise Euclidean
distance between paired three-axis controller torque commands, and (d) the
predeclared pointwise paired true-attitude quaternion angular distance. Observation
samples use the frozen same-side alignment rule and exclude sample 0, leaving 999
eligible consumed observations. These pointwise traces show recorded temporal
context only. They do not identify a causal lag or attribute the vehicle-trajectory
separation to a single mechanism.

## Figure 4. Layer A controlled estimator-input mechanism

The published Layer A A1 and A2 cases (A-1/A-2/A-X) share gyro input,
specific-force norm, initialization, and event timing; only the prescribed
specific-force direction changes. Panel (a) schematizes gravity-consistent A1
versus body-z A2 input. Panels (b) and (c) show the directly stored signed
cumulative roll correction and terminal estimator roll error from the formal
analysis artifact. The controlled result supports the frozen estimator-level
mechanism judgment. It is not a full-plant counterfactual or a real-sensor test.

## Figure 5. Layer B full-loop estimator roll-error budget

The published Layer B analysis and t0 diagnostic record (B-X/B-D) provide the
signed net budget: propagation `S_P = +0.0010590188090782893 rad`, correction
`S_C = -2.074123335176487 rad`, and net estimator roll-error change
`E_n - E_0 = -2.0730643163674087 rad`. `E_0` is reconstructed from the two
stored t0 quaternions by the frozen pure-roll rule. The inset repeats frozen B-1,
B-2, `R_C`, and closure checks. `R_C = 0.9994896743377543` compares the two
signed net cumulative estimator-error budget terms. It is not the causal fraction
of IDEAL-versus-ESTIMATED vehicle-trajectory divergence. The result is restricted
to this synthetic plant, estimator, source assumption, seed, and reference.
