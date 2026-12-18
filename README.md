# Variable-height wheel-legged robot | Data and simulation code

**Che Zong, Wenfei Tang and Shuli Chen**  
[Input-Constrained Adaptive Inverse-Optimal Control of a Variable-Height Wheel-Legged Robot](https://doi.org/10.1016/j.conengprac.2026.107402)  
*Control Engineering Practice*, article 107402

This release contains the processed experimental records, hardware model and controller parameters, and simulation code associated with the paper. All examples run offline. No robot, network connection or access to the original computers is required.

## Start here

- To find a hardware curve, open [hardware_index.csv](hardware_index.csv). It lists the 11 records, sample counts, time ranges, pitch errors, peak host commands and budgets. The record guides below specify the plotted channels.
- To reproduce a numerical result without MATLAB, run the two commands below from the unpacked directory. Both scripts use only the Python 3 standard library.
- To rerun the closed-loop simulations, follow the [MATLAB instructions](simulation/matlab/README.md). To plot the archived records, use the two replay functions below.

```sh
python verify.py
python check_model.py
```

The first command checks the file hashes, hardware summaries, rollout averages and paired-run statistics. The second evaluates the frozen hardware model and nominal policy at all 46,982 recorded states. It uses the recorded scheduling weight for SD-B75. The largest absolute difference in the nominal wheel-pair request on the release system was 1.06 × 10⁻¹⁵ N m. This check precedes adaptation and command processing.

## Hardware records by figure and table

| Article or supplement | Record and analysis interval | Files and interpretation |
| --- | --- | --- |
| Tables S1–S2, Figs. S1, S2, S4 | Q-H1 fixed posture, Q-H2 variable posture. Both complete records include startup. | [Data guide](data/README.md) · [Q-H1](data/Q-H1/fixed.csv) · [Q-H2](data/Q-H2/variable.csv) |
| Tables S3–S4 and B.5 | Coordinate maps, static clearance measurements and controller settings | [Model guide](model/README.md) · [Frozen hardware tables](model/hardware_core.json) · [Controller variants](model/controller_variants.json) |
| Fig. 4 and Table 4 | H-G3, three complete 30 s fixed-height records | [Pulse and adaptation conditions](data/H-G3/README.md) |
| Figs. 5 and S3 | H-G4, one ordered pair with adaptation on and off, first 60 s of each | [Reduced command allocation](data/H-G4/README.md) |
| Fig. 6 | H-G5, two 30 s records, 4 s and 3 s transitions | [Height cycles](data/H-G5/README.md) |
| Figs. 7 and S5 | Independent 55 s height demonstration | Supplementary Video S2. The frames do not correspond to the Fig. 6 trials. |
| Figs. 8, 9 and S6 | H-G6-03, 45 s quantitative window and a separate video time axis | [Manual pushes](data/H-G6/README.md) · Supplementary Video S1 |
| Fig. S7 and Supplementary Note SD-B75 | Independent 75 s demonstration with modified feedback scheduling | [Record and caveats](data/SD-B75/README.md) · [Additional matrix schedule](model/sd_b75_schedule.json) |

The time windows for H-G3 through H-G6 and SD-B75 include the lower endpoint and exclude the upper endpoint. The time columns retain the original sampling intervals. The two Q records use the full recorded duration and provide a zero-based plotting time. In the index a blank window end denotes a complete Q record. Device RMS and peak in the index refer to Tables S1–S2. Other rows leave those two cells blank.

**Reading the measurements.** Hardware wheel commands and device target readbacks use nominal N m at a voltage-mode interface. The experiments did not independently measure shaft torque. H-G4 used a reduced budget of 1.5 N m per wheel. Its observed command utilization remained below 16%. The manual pushes were uncalibrated and video times were not synchronized to individual controller samples. Use the journal's supplementary videos for the camera views. Figs. 1 and 2 describe the apparatus and method.

**Reading the coordinates.** The posture command, the joint-geometry proxy, the static chassis clearance and the model scheduling coordinate have distinct meanings. For the 150, 165 and 180 mm commands the measured static clearances were approximately 125, 135 and 155 mm, respectively, with ±5 mm reading uncertainty. The offset to the physical axle-to-center-of-mass height remains uncalibrated. Q-H1 has no resolvable wheel motion in its feedback. Q-H2 provides an odometry-equivalent change. Neither record independently measures ground travel.

## Simulation results by figure and table

| Article | Contents | Location |
| --- | --- | --- |
| Tables 1 and 2 | Seven predictor comparisons, 168 rollout results and common-controller summaries | [Processed metrics](simulation/metrics/README.md) |
| Fig. 3 and Tables B.1, B.3 | S3 continuous-height and S4 combined-uncertainty comparisons, four controller implementations | [S3 traces](simulation/traces/README.md) · [Closed-loop code](simulation/matlab/README.md) |
| Table 3 | Ten paired initial conditions for each scenario and controller, 80 runs | [Initial states and outcomes](simulation/metrics/paired_runs.csv) · [Summaries](simulation/metrics/table3.csv) |
| Tables B.4 and B.5 | A1 adaptation, A2 clipping and A3 barrier tests, frozen predictor and numerical settings | [Stress tests](simulation/metrics/tableB4.csv) · [MATLAB inputs](simulation/matlab/parameters.mat) |

The simulations use a separate numerical plant with a 30 N m wheel-pair budget. In A2 the quadratic comparator clipped at six of 601 samples. In A3 the no-barrier ablation exited early. Its incomplete prefix is excluded from full-horizon metrics. The model-comparison tables contain processed results. The training pipeline and the original training observations are outside this release.

## Reproduce the plots and simulation checks

Run the following from the package root in MATLAB. The replay scripts use base MATLAB. The closed-loop suite uses Control System Toolbox and Optimization Toolbox. Tested with MATLAB R2024b.

```matlab
root = pwd;
out = fullfile(tempdir,'cep_replay');
cd(fullfile(root,'data'))
replay_hardware(fullfile(out,'hardware'))
cd(fullfile(root,'simulation','traces'))
replay_traces(fullfile(out,'simulation'))
cd(fullfile(root,'simulation','matlab'))
r = simulate_case("S3","proposed_adaptive");
audit = validate_cases(true);
cd(root)
```

The replay functions draw the underlying curves without reproducing journal typography. The validation suite integrates 14 comparisons and stress tests plus 80 paired runs. See the [validation criteria](simulation/matlab/README.md) for tolerances and failure handling.

## File formats and citation

CSV files use a header row and decimal points. JSON files hold the hardware tables and parameter definitions. The MAT file contains numeric and logical structures for simulation. [SHA256SUMS](SHA256SUMS) covers every release file except the checksum list itself. The release excludes raw video, internal logs, platform firmware, live hardware drivers and publisher files.

When using these records or code, please cite the article above and identify the record, controller variant and time window used.
