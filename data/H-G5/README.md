# H-G5 | Commanded height cycles

Main Fig. 6 and Supplement S7. Each file contains all controller samples in
0 <= t < 30 s. Both trials ran with adaptation enabled and software pulses
disabled. Each contains two 165-175-165 mm cycles. The file names give
the half-cosine transition duration in seconds. The 3 s trial continued
beyond the declared window. Its subsequent samples are excluded.

For Fig. 6 plot height_command_mm and pitch_error_deg against t_s for
each trial. Keep each trial on its own sample grid. Fig. 7, Fig. S5 and
the 55 s Supplementary Video S2 show an independent demonstration.
No frame-to-sample correspondence exists for these two records.

## Fields and interpretation

The CSV files retain one row per logged sample in acquisition order.
Use the original times without resampling. All command quantities marked
Nm use the nominal N m convention of the voltage-mode drive interface.
They do not measure physical shaft torque.

- t_s is controller elapsed time in seconds. The first recorded time can
  be slightly positive. Sampling intervals vary.
- pitch_deg is the logged attitude in degrees. pitch_error_deg subtracts
  the fixed reference of -3.4771624349849852 degrees from pitch_deg.
- pitch_rate_corrected_deg_s is the measured pitch rate in degrees per
  second minus the logged bias of -0.35851897741149646 degrees per second.
- height_command_mm is the nominal posture command in mm. Actual clearance
  and physical axle-to-center-of-mass height require separate measurements.
- pulse_request_Nm is the total programmed wheel-pair excitation before
  amplitude protection. It excludes manual pushes.
- left_command_Nm and right_command_Nm are the final host commands. The
  two values coincide in this window. pair_command_Nm is their sum.
- left_target_Nm and right_target_Nm are the target values returned by
  the device in the logged feedback packet. No time shift was applied.
- weight_norm_Nm is the Euclidean norm of six projected adaptive coefficients.
- amplitude_limited is 1 if amplitude protection activated and 0 otherwise.
  All samples have value 0. Host slew limiting was disabled.
- position_error_m and velocity_error_m_s are wheel-based controller
  feedback errors in m and m/s before prediction. Independent ground
  displacement was unmeasured.
- packet_height_m is the packet field in metres used to select the model
  tables through the command map.
- nominal_pair_request_Nm is the nominal wheel-pair request before
  adaptation, pulses and host processing.
- lie_f and lie_g are the logged Lie derivatives along the drift and input
  directions in U/s and U/(s N m), with storage unit U.

## Window checks

RMS is the square root of the arithmetic mean of squared pitch errors.
Peaks use absolute values over all rows, including startup. Wheel peak
uses both final host command channels. Metrics below retain extra digits
for comparison with the rounded values in the paper.

| File | Samples | Last t (s) | Pitch RMS (deg) | Pitch peak (deg) | Wheel peak (N m) | Max norm (N m) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| cycle_4s.csv | 2889 | 29.994063 | 0.2182254 | 0.9232574 | 0.1892297 | 0.1201186 |
| cycle_3s.csv | 2915 | 29.993686 | 0.8887934 | 1.4004494 | 0.3206998 | 0.3402390 |
