function [total_input, next_adapter_state, info] = ...
        adaptive_pinn_ioc_controller( ...
        t, state, p, env, model, adapter_state, ...
        sample_time, adaptation, options)
%ADAPTIVE_PINN_IOC_CONTROLLER Learned input-constrained IOC plus finite adaptation.
%
% The PINN supplies the frozen-height control-affine model.  The nominal
% inverse-optimal action uses only (1-delta)*u_phys.  The finite projected
% adaptive term uses the remaining delta*u_phys.

if nargin < 9 || isempty(options)
    options = struct();
end
options = local_options(options, adaptation);
state = state(:);

bounded_options = struct();
bounded_options.Q = options.Q;
bounded_options.R = options.R;
bounded_options.pitch_limit_rad = options.pitch_limit_rad;
bounded_options.pitch_barrier_weight = options.pitch_barrier_weight;
bounded_options.pitch_barrier_rate_weight_s = ...
    options.pitch_barrier_rate_weight_s;
bounded_options.require_pitch_barrier = options.require_pitch_barrier;
bounded_options.physical_input_limit = ...
    adaptation.physical_input_limit_Nm;
bounded_options.adaptive_reserve_fraction = ...
    adaptation.adaptive_input_budget_Nm ...
    / adaptation.physical_input_limit_Nm;
[~, nominal_geometry] = bounded_ioc_controller( ...
    t, state, p, env, bounded_options);
height = nominal_geometry.height;

[acceleration_zero, zero_prediction] = structured_pinn_predict( ...
    model, height, state, 0.0);
acceleration_one = structured_pinn_predict( ...
    model, height, state, 1.0);
learned_drift = [ ...
    state(2); acceleration_zero(1); ...
    state(4); acceleration_zero(2)];
learned_input_vector = [ ...
    0.0; acceleration_one(1) - acceleration_zero(1); ...
    0.0; acceleration_one(2) - acceleration_zero(2)];

gradient_V = nominal_geometry.gradient_V;
lie_f = gradient_V.' * learned_drift;
lie_g = gradient_V.' * learned_input_vector;
nominal_limit = adaptation.nominal_input_limit_Nm;
eta = lie_g / (2.0 * nominal_limit * options.R);
nominal_input = -nominal_limit * tanh(eta);

[Theta, ~, ~] = compact_basis_library( ...
    state, nominal_input, model.library_options);
raw_features = Theta(:, adaptation.feature_indices).';
[adaptive_input, next_adapter_state, adaptation_info] = ...
    online_finite_adaptation( ...
    adapter_state, raw_features, lie_g, ...
    sample_time, adaptation);
total_input = nominal_input + adaptive_input;

physical_limit = adaptation.physical_input_limit_Nm;
if abs(total_input) > physical_limit * (1.0 + 1.0e-10)
    error("adaptive_pinn_ioc_controller:PhysicalBudget", ...
        "Nominal and adaptive components exceeded the physical torque.");
end

log_cosh_eta = local_log_cosh(eta);
input_cost = 2.0 * nominal_limit^2 * options.R ...
    * (eta * tanh(eta) - log_cosh_eta);
induced_state_cost = -lie_f - lie_g * nominal_input - input_cost;
moving_height_term = nominal_geometry.height_derivative_term;
V_dot_learned_nominal = lie_f + lie_g * nominal_input ...
    + moving_height_term;
V_dot_learned_total = lie_f + lie_g * total_input ...
    + moving_height_term;

info = nominal_geometry;
info.learned_drift = learned_drift;
info.learned_input_vector = learned_input_vector;
info.learned_control_channel_norm = norm(learned_input_vector);
info.learned_lie_f = lie_f;
info.learned_lie_g = lie_g;
info.nominal_input_Nm = nominal_input;
info.adaptive_input_Nm = adaptive_input;
info.total_input_Nm = total_input;
info.nominal_input_limit = nominal_limit;
info.adaptive_input_budget = ...
    adaptation.adaptive_input_budget_Nm;
info.physical_input_limit = physical_limit;
info.physical_input_margin = physical_limit - abs(total_input);
info.input_cost_learned = input_cost;
info.induced_state_cost_learned = induced_state_cost;
info.V_dot_learned_nominal = V_dot_learned_nominal;
info.V_dot_learned_total = V_dot_learned_total;
info.offline_physical_parameters = ...
    zero_prediction.physical_parameters;
info.adaptation = adaptation_info;
end

function options = local_options(options, adaptation)
defaults = struct();
defaults.Q = diag([30.0, 4.0, 550.0, 35.0]);
defaults.R = 0.45;
defaults.pitch_limit_rad = deg2rad(25.0);
defaults.pitch_barrier_weight = 0.0;
defaults.pitch_barrier_rate_weight_s = 0.10;
defaults.require_pitch_barrier = false;
names = fieldnames(defaults);
for index = 1:numel(names)
    name = names{index};
    if ~isfield(options, name) || isempty(options.(name))
        options.(name) = defaults.(name);
    end
end
if abs(adaptation.nominal_input_limit_Nm ...
        + adaptation.adaptive_input_budget_Nm ...
        - adaptation.physical_input_limit_Nm) > 1.0e-10
    error("adaptive_pinn_ioc_controller:BudgetConfiguration", ...
        "Nominal and adaptive budgets must sum to the physical limit.");
end
end

function value = local_log_cosh(argument)
absolute_argument = abs(argument);
value = absolute_argument ...
    + log1p(exp(-2.0 * absolute_argument)) - log(2.0);
end
