# Hardware model and controller tables

These frozen numerical tables support offline study of the robot experiments in Section 7 and Table B.5. Start with `controller_variants.json` to identify each record's budget, then use `hardware_core.json`. Only the independent SD-B75 demonstration also requires `sd_b75_schedule.json`.

## Record selection and units

U denotes the controller's storage unit and T_tau denotes the wheel-pair input unit in Section 4. Both columns use N m for T_tau, with the hardware interpretation given below.

[Table B.5](tableB5.csv) lists the base settings. The simulation column uses a unit adaptation multiplier and leaves the unused gradient scale blank. For the hardware multiplier use 1 / (1 + (b / b_s)^2). In simulation A3 the barrier weight is 45 with the barrier and 0 in the ablation. H-G4 and SD-B75 use the allocations below. [Static clearance](static_clearance.csv) gives the three loaded ruler readings underlying Tables S3–S4. The reading uncertainty does not quantify the error in identifying the center of mass.

The archived V10.7 controller with input cost R = 12 supplies the base tables. Q-H1, Q-H2, all three H-G3 records, both H-G5 records and H-G6-03 used byte-identical controller input files. H-G4 and SD-B75 used separate inputs. The selected core fields match exactly across the three variants. Trial settings and enabled functions differ.

| Variant | Pair limit | Nominal | Adaptive radius | Separate pulse reserve | Per wheel |
|---|---:|---:|---:|---:|---:|
| base | 6 | 5.1 | 0.9 | 0 | 3 |
| derated (H-G4) | 3 | 2.38 | 0.42 | 0.20 | 1.5 |
| sd_b75 | 6 | 4.9 | 0.9 | 0.20 | 3 |

All command values are in nominal N m at the drive interface. The drives ran in voltage mode. Shaft torque was not independently measured. An OFF record keeps the same nominal limit with zero adaptive compensation. In H-G3 the programmed pulses enter after the policy and before amplitude protection, without a separate reserve. The `pulses` flag records whether excitation was enabled. The gyro bias in degrees per second is subtracted from the raw measurement before conversion to rad/s. Do not subtract it again from corrected data.

## Reading the core tables

- The four-state order is position error (m), velocity error (m/s), pitch error (rad), and corrected pitch rate (rad/s). The paper rounds the fixed sensor references to −4.178° for Q-H1/Q-H2 and −3.477° for H-G3 through H-G6.
- In `configuration`, linearly map packet height in metres from `command_input_nodes_m` to `command_clearance_nodes_m` with endpoint clamping. The resulting lookup coordinate runs from 0.125 to 0.155 m. The proxy input and clearance output nodes describe the separate commissioning map for linkage geometry. Neither map establishes physical axle-to-centre-of-mass height.
- Each table row follows `height_nodes_m`. Interpolate each column linearly at the lookup coordinate between the 41 nodes. The refitted `coefficient_table` has six translation columns followed by six pitch columns, ordered by the two feature-name arrays. Multiply each block by its features to obtain acceleration corrections in m/s² and rad/s². A coefficient has units of its acceleration divided by the corresponding feature's units. Vertical bars indicate absolute value.
- `mechanical_parameterization.parameter_table` gives body mass, inertia and damping scale factors, the original actuator gain and additional Coulomb force (N). The first four columns are dimensionless. `input_channel.positive_gain_table` already includes the 1.50 adjustment. Apply its polarity once. No free input residual is fitted.
- `nominal_parameters` uses m, s, kg and rad. Inertias are in kg m², wheel damping in N s/m and body damping in N m s/rad. Use the lookup coordinate plus the 0.005 m effective length offset in the mechanical model. Mechanical friction uses a smoothing speed of 0.03 m/s. The adaptive feature uses the separate `coulomb_velocity_scale` of 0.05 m/s.
- Each `clf_p_table` row stores a symmetric 4 × 4 matrix in row-major order for the quadratic storage term. With state units E_i and storage unit U, P_ij has units U/(E_i E_j). `lqr_k_table` holds archived auxiliary linear gains in command units per state unit. The nonlinear IOC policy uses P and the input direction directly. Substituting these auxiliary gains changes the policy.

## Offline evaluation

Use the 20 ms constant-rate prediction for position and pitch in the model and quadratic gradient. Write v, θ and ω for the predicted state's velocity, pitch and pitch rate. Let m, I and b denote scaled body mass, inertia and damping, L the effective length, r the wheel radius, and k the adjusted positive input gain. For pair command u, the structured acceleration is the solution of the following system. Add the compact corrections only after solving.

```text
M11 = m + 2 wheel_mass_each + 2 wheel_inertia_each / r²
M12 = M21 = m L cos(θ)
M22 = I + m L²
rhs1 = -k u/r + m L ω² sin(θ) - wheel_damping v - additional_coulomb_N tanh(v/0.03)
rhs2 =  k u   + m gravity L sin(θ) - b ω
M [translation_acceleration, pitch_acceleration]^T = [rhs1, rhs2]^T
```

Evaluate at u = 0 and 1. Insert the acceleration difference at state entries two and four with zeros elsewhere to form the input vector. Use the raw pitch error and rate for the log barrier in Eq. (21). Its gradient plus twice P times the predicted state gives the gradient used for the Lie derivatives. Apply Eq. (25) with R = 12 and the variant's nominal limit. The nominal rate is 100 Hz. The host also applies startup and output processing, so the nominal value alone will differ from a final command.

In `adaptation.feature_names`, u means the **nominal pair command**. Divide by `feature_scale` in the listed order, then normalize as in Eq. (27). Start with six zero weights. For an enabled update the Lie multiplier is 1/(1 + b²) with b now the input Lie derivative in Eq. (22). Use gain 0.4, leakage 0.12 per second and the variant's Euclidean projection radius. The `uub_gate` entries give the maximum absolute velocity, pitch and rate errors and minimum input-vector norm for the update. These are implementation thresholds.

## SD-B75 extension

In `sd_b75_schedule.json`, index `P_banks` by return weight, height and flattened row-major entry. Interpolate linearly on both axes. Weight 0 is capture and weight 1 is the shared return matrix. R remains 12. The 0.75 fraction refers to the local velocity feedback at zero state including the predictor, evaluated at the design nodes. It is not a multiplier for the complete controller.

The weight starts at 1. For the continuous schedule, linearly scale each absolute value over the intervals below and clip to [0, 1]. Angles here are in degrees.

- Use pitch error from 1.2 to 2 and rate from 3 to 8 degrees/s.
- For outward motion with absolute rate at least 1 degree/s, also use the absolute pitch error predicted 0.12 s ahead from 0.6 to 1.5 degrees. Otherwise this risk term is zero.
- Subtract the largest risk from 1. Cap that target by 1 − 0.75 z²(3 − 2z), where z is absolute speed scaled over 0.025–0.10 m/s and clipped to [0, 1]. Limit weight decrease to 5/s and increase to 0.2/s.

## Verification and scope

`checks.json` reports source controller hashes and snapshot counts, distinct from hashes of these public extracts. All 41 reference matrices and 861 scheduled matrices were checked for symmetry and positive definiteness. The return matrices match the reference exactly. An independent numerical check sampled every 100th logged row starting at the first in the declared H-G3 through H-G6 and SD-B75 windows. It used recorded position and velocity errors and the logged SD-B75 weight. Across 382 samples the maximum absolute difference from the logged nominal pair command was below 5 × 10⁻¹⁶. The source spot checks cover the nine non-Q windows. The separate `check_model.py` script verifies nominal requests across all 46,982 public rows, including Q-H1 and Q-H2.

The 4,173 commissioning sample counts come from the frozen residual-refit metadata, with chronological splits within height. These tables reproduce deployed numerical parameters. They exclude raw training data, training checkpoints, device software and supervisory logic. The simulation model is separate. Numerical checks do not establish physical calibration, closed-loop safety or transfer of the original guarantees to the modified variants.
