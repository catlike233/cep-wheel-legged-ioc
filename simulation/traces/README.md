# Simulation records for Fig. 3 and the A2 command comparison

Run **replay_traces** from this folder in MATLAB. The function reads the
six local CSVs and prints the S3 rows of Table B.3 and the A2 rows of
Table B.4. It checks the printed precision and reports the command peaks,
clipping count and largest gap. It writes figure3.png and a2.png to a
local plots folder. Pass a different output folder as the first argument
to change the destination. The replay uses base MATLAB and was tested in
R2024b. It draws the archived trajectories without running a controller,
training a model or connecting to hardware.

## S3 continuous-height recovery

Each file retains 1,001 samples from 0 to 10 s inclusive on the 10 ms
simulation grid. The common initial condition includes 0.04 m of position
and 7 degrees of pitch. These are the four base runs for Fig. 3. The
paired initial-condition repetitions in Table 3 form a separate study.

| File | Controller | Pitch RMS (deg) | Pitch peak (deg) | Position RMS (m) | Command RMS (N m) | Effort (N^2 m^2 s) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| S3_proposed.csv | Proposed adaptive | 1.003 | 7.000 | 0.0902 | 0.997 | 9.351 |
| S3_lqr.csv | Scheduled LQR | 1.164 | 7.000 | 0.0891 | 0.946 | 8.421 |
| S3_mpc.csv | Constrained MPC | 1.211 | 7.000 | 0.0932 | 0.931 | 8.334 |
| S3_adaptive.csv | Adaptive optimal | 2.276 | 7.000 | 0.1032 | 1.314 | 17.166 |

The height follows 0.26697 + 0.06972 sin(0.06 t / 0.06972) m.
The common disturbance includes 2.2 N m of body torque on
2.25 <= t < 2.43 s plus a 0.30 N m sinusoid at 0.55 Hz throughout.
The recording grid retains held MPC commands.

## A2 saturation stress test

Both runs start at 12 degrees of pitch and 1.25 rad/s at a height of
0.36657 m. Each file includes all 601 samples from 0 to 6 s inclusive.
The graphical abstract highlights the opening 0.15 s. The script also
plots the full horizon for context.

| File | Controller | Pitch RMS (deg) | Pitch peak (deg) | Effort (N^2 m^2 s) |
| --- | --- | ---: | ---: | ---: |
| A2_proposed.csv | Proposed adaptive | 4.917 | 14.121 | 104.13 |
| A2_quadratic.csv | Quadratic with clipping | 4.986 | 13.775 | 105.54 |

The quadratic request peaks at 68.265 N m. Six of 601 requests exceed
the 30 N m limit. The largest gap is 38.265 N m. The proposed command
peaks at 26.454 N m. These statistics use the complete simulation window.

## Data definition and provenance

The source records are the completed base runs in selected_model_comparison_v1.
The A2 time, request, command, clip flag and parameter norm were checked
against the independent full-precision constraint audit and native CSV.
Only numerical series are included. Each row is a single recorded instant.

- t_s is simulation time in seconds.
- position_m and velocity_m_s are horizontal position in m and velocity in m/s.
- pitch_deg is pitch converted from radians to degrees. pitch_rate_rad_s
  is angular velocity in rad/s.
- height_m is the simulated axle-to-center-of-mass height in m.
- request_Nm is the logged total wheel-pair request before hard clipping.
- command_Nm is the final total wheel-pair command in N m.
- hard_clip equals 1 when clipping modifies the request, otherwise 0.
- weight_norm_Nm is the logged adaptive parameter norm in A2, with
  zero logged for the nonadaptive quadratic controller.

RMS uses the arithmetic mean of squared samples including both endpoints.
Peaks use absolute magnitudes. Effort is the trapezoidal integral of
the squared final command over the recorded time grid.
