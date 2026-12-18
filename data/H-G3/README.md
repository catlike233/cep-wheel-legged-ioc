# H-G3 | Fixed-height command pulses

Section 7.2, Table 4, Figure 4 and Supplementary Section S5 cover three complete trials at
165 mm. Each CSV contains every sample with `0 <= t_s < 30` in one trial.

| File | Adaptation | Pulses | Samples | Pitch RMS (deg) | Pitch peak (deg) | Command peak per wheel (N m) | Maximum weight norm (N m) |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: |
| `on_no_pulse.csv` | On | None | 2922 | 0.176 | 0.573 | 0.178 | 0.0839 |
| `off_no_pulse.csv` | Off | None | 2919 | 0.279 | 0.876 | 0.222 | 0 |
| `on_pulses.csv` | On | Yes | 2910 | 0.235 | 0.596 | 0.119 | 0.1392 |

One additional adaptation-off trial scheduled for pulses stopped before the first pulse
at 8 s. Its incomplete record is outside the scope of Table 4 and this export. The three
completed trials do not support an on/off comparison under pulses.

## Columns

| Column | Unit | Meaning |
| --- | --- | --- |
| `t_s` | s | Original elapsed host controller time. The first sample has a small positive timestamp. |
| `pitch_error_deg` | deg | Current measured pitch in degrees minus the fixed installation reference of -3.4771624349849852 degrees (shown as -3.477 in the article). |
| `left_command_Nm`, `right_command_Nm` | N m per wheel | Signed final host commands after allocation, startup scaling and command protection. |
| `weight_norm_Nm` | N m | Euclidean norm of the six projected adaptive coefficients recorded at this sample. |
| `height_command_mm` | mm | Nominal commanded posture height. Physical axle-to-centre-of-mass height was uncalibrated. |
| `pulse_request_Nm` | N m per wheel pair | Programmed signed request before amplitude protection. Each wheel receives half the request. |
| `position_error_m`, `velocity_error_m_s` | m, m/s | Wheel-based feedback errors supplied to the controller before prediction. Independent ground displacement was unmeasured. |
| `pitch_rate_corrected_deg_s` | deg/s | Measured pitch rate less the recorded bias of -0.35851897741149646 deg/s. |
| `packet_height_m` | m | Packet field used to select the model tables through the command map. |
| `nominal_pair_request_Nm` | N m per wheel pair | Nominal policy output before adaptation, pulses and host processing. |
| `lie_f`, `lie_g` | U/s, U/(s N m) | Logged Lie derivatives along drift and input directions in storage units U. |

The voltage-mode drives use nominal model-reference command units. These channels describe
host output. They do not measure shaft torque or report device readback. The two wheel
commands coincide in these records. The final commands already include the pulse contribution.

Samples retain their original order and spacing, including startup. The pulse clock starts
at the first logged sample, so its elapsed time is `t_s - t_s[0]`. Each pulse has a one-second
raised-cosine rise, a one-second plateau and a one-second fall.

For signed pitch errors e, use equal sample weights. Compute RMS as
`sqrt(sum(e**2) / N)` and peak as `max(abs(e))`. The command peak is the maximum absolute
value across both wheel columns and all samples. No smoothing, resampling or interpolation
is required.

## Reproducing Figure 4 and Table 4

Plot against `t_s`. Panel (a) uses pitch error. Panel (b) uses the signed sum
`left_command_Nm + right_command_Nm`. Panel (c) uses `pulse_request_Nm`, with requests of
+0.2, -0.2 and +0.2 N m starting at 8, 16 and 24 s in the pulsed trial. Panel (d) uses
`weight_norm_Nm`. For Table 4, use the per-wheel peak defined above and the maximum of
`weight_norm_Nm` across each file. The command limit was 3 N m per wheel.
