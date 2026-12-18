# SD-B75 | Independent capture-return scheduling demonstration

Supplementary Note SD-B75 and Fig. S7. The modified controller used
continuous capture-return interpolation and enabled adaptation. This
demonstration is separate from the original H-G6-03 trial. The file
contains all 7,240 samples in 0 <= t < 75 s. The planned assisted
ending at 75 <= t < 90 s (1,445 samples) is excluded.

The nominal posture sequence was 165-180-150-180-165 mm. The three
programmed wheel-pair pulses ran over 8-11, 20-23 and 32-35 s with
nominal peaks +0.20, -0.20 and +0.20 N m, split equally between wheels.
Unscheduled manual pushes were uncalibrated. Supplementary Video SD-B75
uses its own camera clock. Visible pushes have no exact sample alignment.

For Fig. S7 plot pitch_error_deg, pitch_rate_corrected_deg_s, both
left_command_Nm and left_target_Nm on one panel, then command_usage_pct,
all against t_s. Shade the three programmed intervals.

- command_usage_pct is 100 times the larger absolute final host command
  divided by the per-wheel budget of 3 N m. Peak utilization is 10.03%.
- return_weight is the dimensionless interpolation weight w, with 0 for
  capture and 1 for return.
- position_error_mm is the Hall wheel-speed integral relative to the initial
  estimate. Its absolute peak is 17.44 mm. This proxy cannot establish
  world-frame displacement.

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
| primary.csv | 7240 | 74.991104 | 0.3296786 | 0.7874681 | 0.3007737 | 0.1544105 |
