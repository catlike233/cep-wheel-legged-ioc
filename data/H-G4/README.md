# H-G4 | Varying height with reduced command allocation

Section 7.3, Figure 5, Supplementary Section S5 and Figure S3 describe one pair of
trials, adaptation on followed by off. Each CSV retains every sample in the declared
window `0 <= t_s < 60`. Both trials ran for 75 s. The planned assisted ending
`60 <= t_s < 75` is excluded from the analysis and these files.

| File | Samples retained | Assisted samples excluded | Pitch RMS (deg) | Pitch peak (deg) | Mean (deg) | Population SD (deg) | Peak command use (%) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `on.csv` | 5741 | 1437 | 0.2908 | 1.3799 | 0.2414 | 0.1622 | 15.14 |
| `off.csv` | 5771 | 1442 | 0.2254 | 1.4531 | 0.0685 | 0.2147 | 13.87 |

Both trials followed the 165, 180, 150, 180, 165 mm schedule. The wheel-pair allocations
were 2.38 N m nominal, 0.42 N m adaptive and 0.20 N m for excitation. The per-wheel
limit was 1.50 N m. Pulses of +0.2, -0.2 and +0.2 N m began at 8, 20 and 32 s.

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

## Reproducing Figures 5 and S3

Plot each trial on its own `t_s` grid. Figure 5 shows (a) pitch error, (b) signed
per-wheel command and (c) weight norm. Figure S3 shows (a) the common commanded
height schedule, (b) pitch error, (c) the larger absolute wheel command at each sample
divided by 1.50 and (d) weight norm divided by 0.42. The maximum of panel (c) times
100 gives peak command use as a percentage.

The mean is the arithmetic mean of signed errors. Population SD is
`sqrt(sum((e - mean)**2) / N)`. RMS uses the original fixed reference. In this pair,
adaptation on had higher RMS and lower variation about its own mean. The mean and SD
are descriptive statistics from a single ordered pair.
