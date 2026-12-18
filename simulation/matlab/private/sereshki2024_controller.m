function [input, next_state, info] = sereshki2024_controller( ...
        time, state, p, env, controller_state, sample_time, options)
%SERESHKI2024_CONTROLLER Matched implementation of Sereshki et al. (2024).
%
% The cited method combines a bounded tanh optimal tracking law with a
% two-layer adaptive neural approximation of the unknown drift.  Here its
% defining equations (27), (32), and (33) are applied to the common
% four-state wheel-legged plant.  The input channel is supplied by the
% nominal mechanics, while the drift is estimated online by this baseline's
% own neural network; the proposed structured PINN is not shared.

if nargin < 5 || isempty(controller_state)
    controller_state = struct();
end
if nargin < 6 || isempty(sample_time)
    sample_time = 0.01;
end
if nargin < 7 || isempty(options)
    options = struct();
end
options = local_options(options, p);
state = state(:);

z = [state ./ options.state_scale; 1.0];
input_dimension = numel(z);
if ~isfield(controller_state, "W") ...
        || ~isequal(size(controller_state.W), ...
        [options.hidden_units, 4])
    controller_state.W = zeros(options.hidden_units, 4);
end
if ~isfield(controller_state, "V") ...
        || ~isequal(size(controller_state.V), ...
        [input_dimension, options.hidden_units])
    generator = RandStream("mt19937ar", ...
        "Seed", options.initialization_seed);
    controller_state.V = options.initial_hidden_scale ...
        * randn(generator, input_dimension, options.hidden_units);
end

[g, measured_height] = local_nominal_input_channel( ...
    time, state, p, env, options);
n = numel(state);
k_matrix = -options.error_decay_rate * eye(n);
K_augmented = blkdiag(k_matrix, k_matrix);
A_lyapunov = K_augmented ...
    - 0.5 * options.discount_factor * eye(2 * n);
[A_local, B_local] = baseline_linear_model( ...
    time, p, env, options);
[P_local, ~, ~] = care(A_local, B_local, options.Q, options.R);
P_target = blkdiag( ...
    options.riccati_scale * P_local, ...
    options.auxiliary_state_weight * eye(n));
Q_augmented = -(A_lyapunov.' * P_target ...
    + P_target * A_lyapunov);
P = lyap(A_lyapunov.', Q_augmented);

y = exp(-options.error_decay_rate * time) * ones(n, 1);
augmented_state = [state; y];
B_augmented = [eye(n); zeros(n)];
G_augmented = [g; zeros(n, 1)];

hidden_argument = controller_state.V.' * z;
sigma = tanh(hidden_argument);
sigma_derivative = 1.0 - sigma.^2;
estimated_modified_drift = controller_state.W.' * sigma;

regularized_inverse = g.' / (g * g.' ...
    + options.pseudoinverse_regularization * eye(n));
optimal_argument = -options.R ...
    * regularized_inverse * estimated_modified_drift ...
    - G_augmented.' * P * augmented_state;
input = options.input_limit_Nm * tanh( ...
    optimal_argument ...
    / (2.0 * options.input_limit_Nm * options.R));
input = min(max(input, -options.input_limit_Nm), ...
    options.input_limit_Nm);

upsilon = options.pseudoinverse_regularization * eye(n) ...
    / (g * g.' + options.pseudoinverse_regularization * eye(n));
row_signal = augmented_state.' * P * B_augmented;
row_effective = row_signal * (eye(n) - upsilon);
row_norm = norm(row_signal);

W_dot = options.output_learning_gain ...
    * sigma * row_effective ...
    - options.output_leakage * options.output_learning_gain ...
    * row_norm * controller_state.W;
hidden_row = (row_signal * controller_state.W.') ...
    .* sigma_derivative.';
V_dot = options.hidden_learning_gain * z * hidden_row ...
    - options.hidden_leakage * options.hidden_learning_gain ...
    * row_norm * controller_state.V;

next_state = controller_state;
next_state.W = local_norm_project( ...
    controller_state.W + sample_time * W_dot, ...
    options.maximum_output_weight_norm);
next_state.V = local_norm_project( ...
    controller_state.V + sample_time * V_dot, ...
    options.maximum_hidden_weight_norm);

info = struct();
info.nominal_input_Nm = input;
info.adaptive_input_Nm = 0.0;
info.measured_height_m = measured_height;
info.estimated_modified_drift = estimated_modified_drift;
info.input_channel = g;
info.optimal_argument = optimal_argument;
info.feedback_argument = -G_augmented.' * P * augmented_state;
info.dynamic_inversion_argument = -options.R ...
    * regularized_inverse * estimated_modified_drift;
info.output_weight_norm = norm(next_state.W, "fro");
info.hidden_weight_norm = norm(next_state.V, "fro");
info.computation_time_s = NaN;
end

function [g, measured_height] = local_nominal_input_channel( ...
        time, state, p, env, options)
[~, measured] = wheel_legged_dynamics( ...
    time, state, 0.0, p, env);
measured_height = measured.leg_length;
nominal_environment = struct();
nominal_environment.height_profile = [measured_height; 0.0; 0.0];
nominal_environment.slope_profile = 0.0;
nominal_environment.force_disturbance_profile = 0.0;
nominal_environment.torque_disturbance_profile = 0.0;
nominal_environment.friction_scale_profile = 1.0;
nominal_environment.additional_coulomb_profile = 0.0;
nominal_environment.actuator_gain_profile = 1.0;
nominal_environment.body_mass_scale_profile = 1.0;
nominal_environment.body_inertia_scale_profile = 1.0;
nominal_environment.body_damping_scale_profile = 1.0;
model_parameters = p;
model_parameters.maximum_total_wheel_torque = 1.0e9;
plus = wheel_legged_dynamics( ...
    0.0, state, options.channel_difference_step_Nm, ...
    model_parameters, nominal_environment);
minus = wheel_legged_dynamics( ...
    0.0, state, -options.channel_difference_step_Nm, ...
    model_parameters, nominal_environment);
g = (plus - minus) / (2.0 * options.channel_difference_step_Nm);
end

function matrix = local_norm_project(matrix, maximum_norm)
matrix_norm = norm(matrix, "fro");
if matrix_norm > maximum_norm
    matrix = matrix * (maximum_norm / matrix_norm);
end
end

function options = local_options(options, p)
defaults = struct();
defaults.Q = diag([30.0, 4.0, 550.0, 35.0]);
defaults.R = 0.45;
defaults.input_limit_Nm = p.maximum_total_wheel_torque;
defaults.state_scale = [0.25; 0.8; deg2rad(20.0); 1.5];
defaults.hidden_units = 12;
defaults.initialization_seed = 3719;
defaults.initial_hidden_scale = 0.35;
defaults.error_decay_rate = 1.0;
defaults.discount_factor = 0.10;
defaults.auxiliary_state_weight = 1.0;
defaults.riccati_scale = 1.0;
defaults.pseudoinverse_regularization = 1.5e-13;
defaults.output_learning_gain = 10.0;
defaults.hidden_learning_gain = 10.0;
defaults.output_leakage = 0.10;
defaults.hidden_leakage = 0.10;
defaults.maximum_output_weight_norm = 120.0;
defaults.maximum_hidden_weight_norm = 60.0;
defaults.channel_difference_step_Nm = 1.0;
names = fieldnames(defaults);
for index = 1:numel(names)
    name = names{index};
    if ~isfield(options, name) || isempty(options.(name))
        options.(name) = defaults.(name);
    end
end
end
