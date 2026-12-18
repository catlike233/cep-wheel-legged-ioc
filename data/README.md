# Hardware data

This guide covers the two full-authority records Q-H1 and Q-H2. The H-G3,
H-G4, H-G5, H-G6 and SD-B75 directories have separate guides for their
measurement windows, command budgets and reference conventions.

| File | Configuration | Samples | Elapsed time (s) | Mean rate (Hz) | Supplementary material |
| --- | --- | ---: | ---: | ---: | --- |
| [Q-H1/fixed.csv](Q-H1/fixed.csv) | Fixed at 165 mm | 2935 | 29.994 | 97.820 | Table S1 and Figures S1 and S2 |
| [Q-H2/variable.csv](Q-H2/variable.csv) | 165, 150, 180, 150, 165 mm | 6363 | 64.996 | Table S2 and Figures S1 and S4 |

Each file includes all samples in the original controller record, including
startup. The export checked every row against the archived command layers and
figure traces. Both trials used one fixed pitch reference of -4.178 degrees.
Use each trial's native time grid without resampling.

## Time and attitude

| Column | Description |
| --- | --- |
| `t_s` | Original elapsed host controller time in seconds |
| `plot_time_s` | Seconds since the first sample, used in the supplementary figures |
| `pitch_deg` | Measured pitch in degrees |
| `pitch_error_deg` | Current pitch minus the fixed reference in degrees |
| `pitch_rate_corrected_deg_s` | Measured pitch rate in degrees/s minus the logged bias of -0.457 degrees/s |

## Command layers

All fields ending in `_Nm` use the nominal model-reference command coordinate.
The wheel drives operated in voltage mode. No independent shaft torque was measured.

| Column | Description |
| --- | --- |
| `nominal_pair_request_Nm`, `adaptive_pair_request_Nm` | Signed nominal and adaptive contributions for the wheel pair before startup scaling |
| `request_per_wheel_Nm` | Half the sum of the two contributions |
| `allocation_per_wheel_Nm` | Per-wheel request after applying the +/-3 N m amplitude bound |
| `startup_authority` | Logged smoothstep command multiplier from 0 to 1 during the 0.35 s startup |
| `left_command_Nm`, `right_command_Nm` | Final signed host outputs after startup scaling |
| `device_left_readback_Nm`, `device_right_readback_Nm` | Device target-command readbacks at the logged sample times |
| `supervisor_blend` | Fraction assigned to the proposed controller. A value of 1 indicates full authority. |
| `amplitude_limit_flag`, `slew_limit_flag` | A value of 1 indicates active limiting. Both remain zero here. Host slew limiting was disabled. |
| `weight_norm_Nm` | Euclidean norm of the six projected adaptive coefficients, with a projection radius of 0.9 N m |

For Figure S1, plot the request, allocation, host output and device readbacks
against `plot_time_s`. Request and allocation coincide. Startup scaling affects
the first 35 samples, while the supervisor blend remains 1 throughout. Left and
right commands coincide within each layer. Preserve the recorded timing of the
device readbacks when comparing them with the host output.

## Configuration and wheel feedback

| Column | Description |
| --- | --- |
| `height_command_mm` | Nominal posture command in mm |
| `packet_height_m`, `packet_height_rate_m_s` | Command-scale packet field in m and its recorded rate in m/s |
| `height_proxy_mm` | Average linkage-geometry estimate from joint feedback in mm |
| `lookup_height_m`, `lookup_height_rate_m_s` | Deployed lookup coordinate and recorded scheduling rate in m and m/s |
| `joint_1_rad` through `joint_4_rad` | Four joint-position readings in radians, in packet order |
| `wheel_position_rad` | Software-integrated wheel position in radians |
| `left_wheel_speed_rad_s`, `right_wheel_speed_rad_s` | Measured wheel-speed fields in rad/s |
| `position_error_m` | Change in integrated wheel position times the 0.069 m wheel radius |
| `velocity_error_m_s` | Mean of the two wheel-speed fields times the wheel radius, with a zero reference |

Supplementary Tables S3 and S4 distinguish the command, packet, linkage and
lookup coordinates. The physical axle-to-centre-of-mass height was uncalibrated.
Figure S4(a) pairs the command and linkage proxy on separate axes. For the
Q-H2 map comparison, convert the proxy to metres and interpolate the commissioning
map in Table S4. The difference from `lookup_height_m` has RMS 7.141 mm and
absolute peak 17.1 mm.

Q-H1's wheel-position field was constant. Its wheel-speed fields retain extremely
small logged floating-point values with no resolvable variation. These channels
cannot establish the distance travelled. The Q-H2 final odometry change was about
-14.5 mm. Neither record provides an independent ground-relative displacement.

## Timing and diagnostic fields

| Column | Description |
| --- | --- |
| `controller_compute_us` | Onboard controller computation time in microseconds per sample |
| `induced_state_cost` | Logged induced state cost in the controller's numerical units |
| `fault_code` | Recorded controller fault code. Zero indicates no flagged fault. |
| `packet_gap` | Gap count in the host state-packet sequence |

The zero packet-gap counts apply to the host state stream. They do not establish
error-free traffic on every internal link. All recorded induced costs were
nonnegative, and no controller computation exceeded 10 ms.

## Reproducing Tables S1 and S2

Compute duration as last minus first timestamp and mean rate as the number of
intervals divided by duration. Compute RMS as the square root of the arithmetic
mean of squared samples and peak as the largest absolute sample. For command
metrics use the **device readbacks** shown in Figures S2(b) and S4(c). Either
wheel gives the same result. Convert computation times to ms by dividing by 1000.
For P99, use the sample at one-based rank `ceil(0.99 * N)` in ascending order.

| Record | Pitch RMS, peak (deg) | Readback RMS, peak (N m) | Max weight norm (N m) | Mean, P99, max compute (ms) |
| --- | --- | --- | --- | --- |
| Q-H1 | 0.179, 1.262 | 0.059, 0.178 | 0.0966 | 0.956, 1.079, 3.023 |
| Q-H2 | 0.326, 0.789 | 0.046, 0.198 | 0.209 | 0.935, 1.037, 3.160 |

Figure S2(a) shows measured pitch and the fixed reference. Figure S4(b) shows
pitch error. The remaining supervisor and adaptation panels use
`supervisor_blend` and `weight_norm_Nm`.
