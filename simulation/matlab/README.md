# Closed-loop simulations

This folder runs the numerical plant and the feedback controllers in the paper. From MATLAB, change to this folder and run

```matlab
r = simulate_case("S3","proposed_adaptive");
disp(r.metrics)
plot(r.time_s,rad2deg(r.state(3,:)))
xlabel('Time (s)')
ylabel('Pitch (deg)')
audit = validate_cases();         % 8 base comparisons and 6 stress tests
allRuns = validate_cases(true);   % also repeat the 80 runs in Table 3
```

The full suite was tested in MATLAB R2024b with Control System Toolbox and Optimization Toolbox. The prediction code evaluates the exported dense layers directly. It does not require a training environment or a network connection. The separate scripts in `../traces` only need base MATLAB.

## Selecting an experiment

| Argument 1 | Argument 2 | Article comparison |
| --- | --- | --- |
| `S3` or `S4` | `proposed_adaptive`, `feng2023_scheduled_lqr`, `yu2023_mpc`, `sereshki2024_adaptive_optimal` | Continuous height or combined uncertainty, Table B.3 |
| `A1` | `proposed_adaptive`, `proposed_no_adaptation` | Matched gain stress, Table B.4 |
| `A2` | `proposed_adaptive`, `quadratic_ioc_clipped` | Command saturation stress, Table B.4 |
| `A3` | `proposed_adaptive`, `proposed_no_barrier` | Barrier ablation, Table B.4 |

For S3 or S4, pass a third argument from 1 to 10 to select a paired perturbation, for example `simulate_case("S4","proposed_adaptive",3)`. The default of zero uses the base initial condition. Each repeat reads only the four initial state values of the matching row of `../metrics/paired_runs.csv`. The stored performance metrics are used only for validation. Comparator implementations follow the common-plant realizations described in Table B.1. See the corresponding functions under `private/` for settings.

## Numerical inputs and conventions

- `parameters.mat` is a MATLAB v7 data file containing only numeric and logical arrays in four structures. Load it with `D = load('parameters.mat')`. The frozen predictor `D.M` is the iteration-1750 model used in the comparisons. It includes feature indices, coefficient scales, mechanics and the three dense layers W1/b1 through W3/b3. The two hidden layers use tanh. Input normalization and the structured decoder are in `private/structured_pinn_predict.m`.
- `D.p` contains simulation plant parameters. `D.A` contains the adaptation settings and the 30 N m wheel-pair command budget. `D.O` contains numerical protocol settings including Q, R, the barrier parameters, sample period and state scales. The simulated plant and the physical platform use distinct parameter sets.
- The integration uses a 0.01 s control period with a held input and fourth-order Runge–Kutta integration. Each column of `r.state` gives horizontal position (m), velocity (m/s), pitch (rad) and pitch rate (rad/s). `r.input_Nm` is the final wheel-pair command. `r.unsaturated_input_Nm` and `r.hard_saturation` distinguish the pre-clip request and hard clipping.
- In A3 without the barrier, the state at 0.64 s reaches the pitch guard. The last valid point is at 0.63 s. The function returns `r.failure_state`, `r.failure_time_s` and `r.prefix_metrics`. It omits full-horizon performance metrics for this case.

## Validation

The public driver uses the archived plant, controller and scenario functions with a new entry point. It loads the numerical checkpoint, evaluates the network using single-precision matrix operations, and retains the failure state on early exit. The full test compares 94 integrations with the archived CSVs. The error for each checked quantity is the absolute difference divided by the larger of 1 and the absolute archived value. This is a regression check with a threshold of 1e-4. On the release system the maximum was 3.68e-7. Different numerical libraries and quadratic-program solvers can produce small differences.

For Table B.3 the check covers pitch RMS and peak, position RMS, command RMS and effort. For Table B.4 it covers pitch RMS and peak, effort and duration or the early exit time and pitch. For the 80 paired runs it covers pitch RMS, position RMS, normalized state integral and effort. Runtime and processor timing are excluded.

The release supports closed-loop simulations with a frozen predictor. Tables 1 and 2 are supplied as processed comparison results in `../metrics`. Training the seven models and re-running their identification and model-substitution studies are outside the scope of this driver.
