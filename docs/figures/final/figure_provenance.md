# Final figure provenance

## Source and generation contract

The sole generator is [`scripts/visualization/generate_final_figures.py`](../../../scripts/visualization/generate_final_figures.py).
It reads the 11-file raw SHA-256 catalog in
[`phase3_7_10_final_result_freeze.md`](../../experiments/phase3_7_10_final_result_freeze.md)
and aborts before output creation if any file is missing or differs. It uses
read-only published Layer A/B validators, does not run simulation, and does not
modify the source artifacts. `--audit-only` checks the complete source set without
rendering. The default render produces five SVG/PNG pairs in this directory.
Existing outputs require explicit `--overwrite` for a repeat render.

The parent experiment is `phase3-paired-attitude_step-f10822c4aecb` with protocol
commit `cf13a880b1a94fefc6483f9084baf0cda9e85301`; Layer A is
`phase3-layer-a-6de46f1badbadf8e`; Layer B is
`phase3-layer-b-6f94328e3370c73d`. Figure 1 additionally draws on the
committed Phase 3.7.1 paired protocol and Phase 3.7.8 Layer B protocol, identified
by the final freeze document. The figure 1 geometry is conceptual, not numeric.

| Figure 1 source document | SHA-256 |
| --- | --- |
| `docs/experiments/phase3_7_1_formal_paired_protocol.md` | `e6092102369beb73f8570dca450df7e05b7c0eac0854ef93dbff6d5fcef7d0a0` |
| `docs/experiments/phase3_7_8_layer_b_protocol.md` | `f360c441de4801b6907b49aa9eaf2336b024d6a74d74071d5d3aa4eadd58eb32` |

| Source key | Published artifact | Raw SHA-256 |
| --- | --- | --- |
| P-M | Parent `manifest.json` | `98c1dd2d861adccd6633a7fc2a8644614e29e517e6e79e390fadc47db8b5e8a7` |
| P-I | Parent `IDEAL_BENCHMARK.json` | `ace54199fc8b9e65c45bc8f037def161e2092dc25d988446e6b58cd3cb0dfd53` |
| P-E | Parent `ESTIMATED_ATTITUDE_LOOP.json` | `4a2fe35e45112cd7a59acf681dd794cc0abd47c4de8baac085201f6cd8e88951` |
| A-M | Layer A `manifest.json` | `cb99d22ee9e30e88df6509987a660afd015fc2045b11e923e2af2b2d2328dbb0` |
| A-1 | `LAYER_A1_GRAVITY_CONSISTENT.json` | `5e346ea9772fe874223726939d44db4eaf088f3173226d6d5b4d9abe0de9bbf1` |
| A-2 | `LAYER_A2_BODY_Z_DIRECTION.json` | `c8281a4a052cc18d37221bc561ee810dafb2f60b52353da0f3f638ba7f14e237` |
| A-X | Layer A `analysis.json` | `e645f42e2bc3e3a8543083de1aefe6f03c8c25112b101186831c7ed59288a795` |
| B-M | Layer B `manifest.json` | `2255801d96128f30938303bb6551ea74d39849a05fec7e0c84f3e6a9bf25a97e` |
| B-R | Layer B `replay.json` | `0eaf664db7ea3b61f324c433d717cd3606f4846206a8d41f19f4276166b30d9e` |
| B-D | Layer B `diagnostics.json` | `8cedbf8f76336ad7c56278a2f0e2863452e12c2a6a9c9e531eaca88128a2ce51` |
| B-X | Layer B `analysis.json` | `779a962f36500323c115fd7650d89fa90d9ac1377d1557e1f6956530c6e3f700` |

## Field-level map

| Figure | Source experiment and artifact | JSON fields used | Display reconstruction |
| --- | --- | --- | --- |
| 1 | Frozen paired/Layer B protocols; parent catalog hash check | Source labels and shared execution-path contract | Schematic only; no numeric reconstruction. |
| 2 | Parent P-I/P-E | `trajectory[*].timestamp`, `.attitude_truth`, `.angular_velocity_truth`, `.step_index`, `.controller_output.wrench.torque_body_Nm` | Project ZYX quaternion-to-roll and body-rate x component; control rows aligned by step. Frozen RMS annotations are literal values from the final result freeze. |
| 3 | Parent P-I/P-E | `.observation_timestamp`, `.sample_index`, `.attitude`, `.attitude_truth`, `.state_index`, `.timestamp`, `.controller_output.wrench.torque_body_Nm` | Observation roll and same-side truth at `state_index=sample_index`; frozen pointwise quaternion geodesic distance and torque-vector Euclidean distance. Sample 0 excluded by the frozen same-side rule. |
| 4 | Layer A A-1/A-2/A-X | A1/A2 case identities and frozen input contract; A-X `case_results.*.frozen_outputs.signed_cumulative_correction_roll_rad`, `.terminal_roll_error_rad` | Direction panel is schematic; correction and error are direct stored fields. A1/A2 raw files are hash-checked, not read for a plotted numeric series. |
| 5 | Layer B B-D/B-X | B-D `[0].q_after_correction_wb`, `[0].truth_q_wb`; B-X `B1_result.eligible_count`, `.simultaneous_pass_count`, `B2_result.prefix_violation_count`, `B3_result.S_P`, `.S_C`, `.terminal_roll_error`, `.R_C`, `.closure_residual` | `E_0=roll(q_after,0)-roll(q_truth,0)` via frozen pure-roll ZYX extraction; displayed `E_n-E_0` subtracts this from the direct terminal error. Other values are direct. |

Parent committed-state traces have 10,000 paired points at post-step timestamps
0.001–10.000 s; controller traces have 1,000 matching control events. Figure 3's
same-side observation trace has 999 eligible samples. Plots use the entire frozen
time range, without smoothing, interpolation, clipping, or onset thresholds.

## Published output hashes

SVG is vector output; PNG is an opaque 360 dpi rendering. All hashes below are
SHA-256 of the exact files generated from the verified source catalog.

| Figure | SVG SHA-256 | PNG SHA-256 |
| --- | --- | --- |
| 1 `figure_01_paired_architecture` | `d56acb62397de943595d9277d21f280153eb15ad819018759cc1cdf18f63c13f` | `59596b156709e6664e51bf61fc6701df4582ba1d2e7f85aa00a04916c798f777` |
| 2 `figure_02_formal_closed_loop_response` | `b5afead0164024d2ad5f2109d380f8d5ac0b36d995410e6211c85587b3983a58` | `5a165ad5cfd74d272d1f2e16410ef7d1ae85cb888267a7be0aa6c2cb2c326309` |
| 3 `figure_03_divergence_timeline` | `acec4f3211bed2ab2c1232f10df97cdd146b02089306b03833f0ad41e59f557a` | `05a149ce86b88994f72684b22b11dd62e0979eb2b43958a40fe5223935fc992c` |
| 4 `figure_04_layer_a_mechanism` | `abee3245bca365d97f9da4325341fef844fd2d6baa72e3a7d48ffe39f7da5961` | `2f4ca56251458ee23143b67f78dcaa1d78e3751dac26851d0c857fd026f647bb` |
| 5 `figure_05_layer_b_roll_error_budget` | `7db2c1a2281c0356c7c3d21a74db3ea47206f846c08f5d9bbdcebe6740e03fed` | `3b45cd7d3cab0a2ad06e71e45a98fb86edab7fe48b71832236164b4e026ce17c` |

For scientific interpretation and prohibited claims, see the final result freeze
and [`figure_captions.md`](figure_captions.md). An output hash is an identity
check for this rendering environment, not a new experiment result.
