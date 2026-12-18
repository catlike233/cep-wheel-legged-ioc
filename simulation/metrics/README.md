# Simulation results for Tables 1, 2, 3, B.3 and B.4

These CSVs contain stored results from the comparisons in Section 6. The proposed
predictor uses the seven-term training objective and the checkpoint selected at
iteration 1750. The comparison models kept their original fitting objectives.
Differences among predictors reflect both representation and fitting choices.

## Files and coverage

| File | Rows | Contents |
| --- | ---: | --- |
| `table1.csv` | 7 | One-step acceleration errors, mean rollout error and structural checks for each model |
| `rollout_trials.csv` | 168 | One-second state rollout errors for each of seven models on the same 24 withheld trajectories |
| `table2.csv` | 7 | Complete 10 s simulations with one controller and the same initial state for each model |
| `paired_runs.csv` | 80 | Actual initial states and four metrics for each paired run in Table 3 |
| `table3.csv` | 8 | Means and sample standard deviations over ten repetitions per scenario and controller |
| `tableB3.csv` | 8 | S3 and S4 base runs with the unperturbed initial states |
| `tableB4.csv` | 6 | A1, A2 and A3 stress tests, including the incomplete run |

## Prediction and model comparison

The first two NRMSE columns in Table 1 combine translation and pitch acceleration
errors against the complete acceleration labels. The normalizers are training-residual
standard deviations. The ordinary test split contains 8,414 samples. The height
holdout contains 14,424 samples from 0.21717 m and 0.31677 m. All NRMSEs are
dimensionless.

For each model, the arithmetic mean of the 24 `rollout_nrmse` values in
`rollout_trials.csv` gives the corresponding value in Table 1. The identifier
`trial_global` links the same source trajectory across models. All 24 one-second
rollouts per model completed with 101 samples each.

`affine_defect` is the dimensionless maximum input-affinity defect on the common
216-point screen in Appendix B.4. The screen uses a threshold of 1e-8. A value of
1 in `pd_head` indicates an exposed positive-definite mechanical inertia model.
The finite screen alone cannot establish properties over a continuous domain.

The model identifiers follow the row order of Tables 1 and 2. The Table 2 runs
start at 0.2 m, 0.45 m/s, 7 degrees and 0.4 rad/s, with a 30 N m command budget.

## Paired controller comparison

S3 uses continuous height changes. S4 combines the slope, friction, actuator-gain
and push disturbances specified in Section 6.3. Controller identifiers denote
the proposed adaptive controller, scheduled LQR (Feng), constrained MPC (Yu)
and adaptive optimal control (Sereshki). Appendix B.1 describes their realizations.

Within each scenario, a given `trial_id` from 1 to 10 uses the same initial state
for all four controllers. The two scenarios share the same offset for a given
trial ID. The original protocol used seed 20261024 and the twister generator.
The four initial-state columns are position in m, velocity in m/s, pitch in
radians and pitch rate in rad/s. Reported pitch metrics use degrees.

All 80 runs completed 10 s with 1,001 samples on the 0.01 s grid. To reproduce
Table 3, group `paired_runs.csv` by `scenario` and `controller`. For each metric
compute its arithmetic mean and sample standard deviation across ten runs
(variance divisor 9). Use the per-run RMS values directly when computing their
mean. Table B.3 uses separate base runs starting at 0.04 m and 7 degrees in S3,
and 0.02 m and 5 degrees in S4. Both base states have zero velocity and pitch rate.

## Units and incomplete runs

- Pitch RMS and absolute peak use degrees. Position RMS uses m. Simulated
  wheel-pair command RMS and absolute peak use N m.
- `position_ise_m2s` integrates squared position error in m^2 s.
  `state_ise_s` integrates the squared norm of the normalized state in seconds.
  The scale factors in state order are 0.25 m, 0.8 m/s, 20 degrees expressed in
  radians and 1.5 rad/s.
- `effort_Nm2s` integrates squared command in (N m)^2 s. The integrals use
  trapezoidal quadrature. RMS values summarize discrete samples.
- Table B.4 compares adaptation in A1, command clipping in A2 and barrier
  shaping in A3. Times are in seconds. Completed runs have `completed = 1`
  and blank failure fields. The A3 run without the barrier has `completed = 0`.
  Its last valid state and command pair is at 0.63 s. The next state reached
  -20.023 degrees at 0.64 s and triggered the pitch guard. Full-horizon RMS,
  peak and effort are blank for this run. Treat blank metrics as unavailable.

## Validation and scope

The export checked the selected model and bundle against the evaluation,
comparison and paired-run records. It matched all 80 paired trajectory hashes
to the archived audit and checked the actual initial states against the planned
offsets. Recomputed rollout means and paired means and standard deviations agree
with the saved summaries. All displayed metrics agree with the five tables at
their printed precision. The CSVs retain additional digits from the records.

These files support comparison and aggregation of saved metrics. They do not
contain every simulation time series or the training observations.
