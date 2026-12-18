function [input, next_state, info] = yu2023_mpc_controller( ...
        time, state, p, env, controller_state, options)
%YU2023_MPC_CONTROLLER Architecture-matched constrained linear MPC.
%
% Yu et al. (IEEE RA-L, 2023) use online linearization, forward-Euler
% discretization, a 20-step/0.5-s horizon, input and input-rate penalties,
% and soft state constraints.  Their full 18-state weights are not reported
% and do not transfer to the four-state sagittal plant.  This controller
% preserves the defining MPC architecture and publishes all matched weights.

if nargin < 5 || isempty(controller_state)
    controller_state = struct();
end
if nargin < 6 || isempty(options)
    options = struct();
end
options = local_options(options, p);
state = state(:);

if ~isfield(controller_state, "previous_input_Nm")
    controller_state.previous_input_Nm = 0.0;
end
if ~isfield(controller_state, "held_input_Nm")
    controller_state.held_input_Nm = 0.0;
end
if ~isfield(controller_state, "next_update_time_s")
    controller_state.next_update_time_s = -inf;
end

if time + 1.0e-12 < controller_state.next_update_time_s
    input = controller_state.held_input_Nm;
    next_state = controller_state;
    info = local_info(input, NaN, 0, "held", 0.0);
    return;
end

timer = tic;
[A, B] = baseline_linear_model(time, p, env, options);
Ad = eye(4) + options.prediction_sample_time_s * A;
Bd = options.prediction_sample_time_s * B;
[Sx, Su] = local_prediction_matrices( ...
    Ad, Bd, options.horizon_steps);

Q_blocks = repmat({options.Q}, 1, options.horizon_steps);
try
    [P_terminal, ~, ~] = dare(Ad, Bd, options.Q, options.R);
    Q_blocks{end} = P_terminal;
catch
    Q_blocks{end} = options.terminal_scale * options.Q;
end
Qbar = blkdiag(Q_blocks{:});
Rbar = options.R * eye(options.horizon_steps);

D = eye(options.horizon_steps);
D(2:end, 1:end-1) = D(2:end, 1:end-1) ...
    - eye(options.horizon_steps - 1);
d0 = zeros(options.horizon_steps, 1);
d0(1) = -controller_state.previous_input_Nm;
Rdbar = options.input_rate_weight ...
    * eye(options.horizon_steps);

H_u = Su.' * Qbar * Su + Rbar + D.' * Rdbar * D;
f_u = Su.' * Qbar * Sx * state + D.' * Rdbar * d0;

% One nonnegative slack variable softens the velocity, pitch, and pitch-rate
% limits, following the soft-constraint construction of Yu et al.
selection = zeros(3 * options.horizon_steps, ...
    4 * options.horizon_steps);
upper = zeros(3 * options.horizon_steps, 1);
lower = zeros(3 * options.horizon_steps, 1);
for step = 1:options.horizon_steps
    source = (step - 1) * 4;
    target = (step - 1) * 3;
    selection(target + (1:3), source + [2, 3, 4]) = eye(3);
    upper(target + (1:3)) = [ ...
        options.velocity_limit_m_s; ...
        options.pitch_limit_rad; ...
        options.pitch_rate_limit_rad_s];
    lower(target + (1:3)) = -upper(target + (1:3));
end
predicted_offset = selection * Sx * state;
predicted_input_map = selection * Su;
Aineq = [ ...
    predicted_input_map, -ones(size(predicted_input_map, 1), 1); ...
    -predicted_input_map, -ones(size(predicted_input_map, 1), 1)];
bineq = [upper - predicted_offset; -lower + predicted_offset];

H = 2.0 * blkdiag(H_u, options.slack_weight);
H = 0.5 * (H + H.');
f = 2.0 * [f_u; 0.0];
lower_bound = [ ...
    -options.input_limit_Nm * ones(options.horizon_steps, 1); 0.0];
upper_bound = [ ...
    options.input_limit_Nm * ones(options.horizon_steps, 1); inf];

solver_options = optimoptions("quadprog", ...
    "Display", "off", "Algorithm", "interior-point-convex", ...
    "OptimalityTolerance", 1.0e-7, ...
    "ConstraintTolerance", 1.0e-7);
[solution, ~, exitflag] = quadprog( ...
    H, f, Aineq, bineq, [], [], ...
    lower_bound, upper_bound, [], solver_options);

if isempty(solution) || exitflag <= 0 || any(~isfinite(solution))
    input = controller_state.held_input_Nm;
    slack = NaN;
    status = "fallback";
else
    input = solution(1);
    slack = solution(end);
    status = "solved";
end
input = min(max(input, -options.input_limit_Nm), ...
    options.input_limit_Nm);
elapsed = toc(timer);

next_state = controller_state;
next_state.previous_input_Nm = input;
next_state.held_input_Nm = input;
if isfinite(controller_state.next_update_time_s)
    next_update_time = controller_state.next_update_time_s ...
        + options.prediction_sample_time_s;
    while next_update_time <= time + 1.0e-12
        next_update_time = next_update_time ...
            + options.prediction_sample_time_s;
    end
else
    next_update_time = time + options.prediction_sample_time_s;
end
next_state.next_update_time_s = next_update_time;
info = local_info(input, slack, exitflag, status, elapsed);
end

function [Sx, Su] = local_prediction_matrices(A, B, horizon)
state_count = size(A, 1);
input_count = size(B, 2);
Sx = zeros(state_count * horizon, state_count);
Su = zeros(state_count * horizon, input_count * horizon);
for row = 1:horizon
    rows = (row - 1) * state_count + (1:state_count);
    Sx(rows, :) = A^row;
    for column = 1:row
        columns = (column - 1) * input_count + (1:input_count);
        Su(rows, columns) = A^(row - column) * B;
    end
end
end

function info = local_info(input, slack, exitflag, status, elapsed)
info = struct();
info.nominal_input_Nm = input;
info.adaptive_input_Nm = 0.0;
info.soft_constraint_slack = slack;
info.qp_exitflag = exitflag;
info.qp_status = status;
info.computation_time_s = elapsed;
end

function options = local_options(options, p)
defaults = struct();
defaults.Q = diag([30.0, 4.0, 550.0, 35.0]);
defaults.R = 0.45;
defaults.input_rate_weight = 0.08;
defaults.terminal_scale = 2.0;
defaults.horizon_steps = 20;
defaults.prediction_sample_time_s = 0.025;
defaults.input_limit_Nm = p.maximum_total_wheel_torque;
defaults.velocity_limit_m_s = 1.5;
defaults.pitch_limit_rad = deg2rad(20.0);
defaults.pitch_rate_limit_rad_s = 3.0;
defaults.slack_weight = 1.0e5;
defaults.height_resolution = 1.0e-3;
defaults.linearization_step = 1.0e-6;
names = fieldnames(defaults);
for index = 1:numel(names)
    name = names{index};
    if ~isfield(options, name) || isempty(options.(name))
        options.(name) = defaults.(name);
    end
end
end
