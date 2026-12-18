function [input, info] = comparison_ioc_controller( ...
        t, state, p, env, bundle, model_name, mode, options)
%COMPARISON_IOC_CONTROLLER IOC ablation with the structured predictor.
%
% mode = "bounded"           : intrinsic tanh policy;
% mode = "quadratic_clipped" : quadratic IOC followed by hard clipping.
%
% The CLF, state, scheduling signal, and actuator budget are shared.  Only
% the supplied acceleration model changes in model-to-control comparisons.

if nargin < 8 || isempty(options)
    options = struct();
end
options = local_options(options, p);
state = state(:);
model_name = lower(string(model_name));
mode = lower(string(mode));

reserve_fraction = 1.0 ...
    - options.nominal_input_limit_Nm ...
    / options.physical_input_limit_Nm;
geometry_options = struct();
geometry_options.Q = options.Q;
geometry_options.R = options.R;
geometry_options.pitch_limit_rad = options.pitch_limit_rad;
geometry_options.pitch_barrier_weight = ...
    options.pitch_barrier_weight;
geometry_options.pitch_barrier_rate_weight_s = ...
    options.pitch_barrier_rate_weight_s;
geometry_options.require_pitch_barrier = ...
    options.require_pitch_barrier;
geometry_options.physical_input_limit = ...
    options.physical_input_limit_Nm;
geometry_options.adaptive_reserve_fraction = reserve_fraction;
geometry_options.input_limit = options.nominal_input_limit_Nm;
[~, geometry] = bounded_ioc_controller( ...
    t, state, p, env, geometry_options);

height = geometry.height;
acceleration_zero = structured_pinn_predict( ...
    bundle.proposed_model, height, state, 0.0);
acceleration_one = structured_pinn_predict( ...
    bundle.proposed_model, height, state, 1.0);
drift = [ ...
    state(2); acceleration_zero(1); ...
    state(4); acceleration_zero(2)];
input_vector = [ ...
    0.0; acceleration_one(1) - acceleration_zero(1); ...
    0.0; acceleration_one(2) - acceleration_zero(2)];
gradient_V = geometry.gradient_V;
lie_f = gradient_V.' * drift;
lie_g = gradient_V.' * input_vector;

switch mode
    case "bounded"
        limit = options.nominal_input_limit_Nm;
        eta = lie_g / (2.0 * limit * options.R);
        input = -limit * tanh(eta);
        log_cosh_eta = local_log_cosh(eta);
        input_cost = 2.0 * limit^2 * options.R ...
            * (eta * tanh(eta) - log_cosh_eta);
        unsaturated_input = input;
        saturated = false;

    case "quadratic_clipped"
        unsaturated_input = -lie_g / (2.0 * options.R);
        limit = options.physical_input_limit_Nm;
        input = min(max(unsaturated_input, -limit), limit);
        input_cost = options.R * input^2;
        eta = NaN;
        saturated = abs(input - unsaturated_input) > 1.0e-12;

    otherwise
        error("comparison_ioc_controller:UnknownMode", ...
            "Unknown IOC comparison mode '%s'.", mode);
end

induced_state_cost = -lie_f - lie_g * input - input_cost;
info = geometry;
info.model_name = model_name;
info.mode = mode;
info.learned_drift = drift;
info.learned_input_vector = input_vector;
info.learned_control_channel_norm = norm(input_vector);
info.learned_lie_f = lie_f;
info.learned_lie_g = lie_g;
info.eta = eta;
info.input_cost_learned = input_cost;
info.induced_state_cost_learned = induced_state_cost;
info.unsaturated_input_Nm = unsaturated_input;
info.total_input_Nm = input;
info.nominal_input_Nm = input;
info.adaptive_input_Nm = 0.0;
info.saturated = saturated;
info.physical_input_margin = ...
    options.physical_input_limit_Nm - abs(input);
info.V_dot_learned_total = lie_f + lie_g * input ...
    + geometry.height_derivative_term;
end

function options = local_options(options, p)
defaults = struct();
defaults.Q = diag([30.0, 4.0, 550.0, 35.0]);
defaults.R = 0.45;
defaults.pitch_limit_rad = deg2rad(20.0);
defaults.pitch_barrier_weight = 4.0;
defaults.pitch_barrier_rate_weight_s = 0.10;
defaults.require_pitch_barrier = true;
defaults.physical_input_limit_Nm = ...
    p.maximum_total_wheel_torque;
defaults.nominal_input_limit_Nm = ...
    p.maximum_total_wheel_torque;

names = fieldnames(defaults);
for index = 1:numel(names)
    name = names{index};
    if ~isfield(options, name) || isempty(options.(name))
        options.(name) = defaults.(name);
    end
end
if options.nominal_input_limit_Nm ...
        > options.physical_input_limit_Nm
    error("comparison_ioc_controller:InputBudget", ...
        "The nominal input limit cannot exceed the physical limit.");
end
end

function value = local_log_cosh(argument)
absolute_argument = abs(argument);
value = absolute_argument ...
    + log1p(exp(-2.0 * absolute_argument)) - log(2.0);
end
