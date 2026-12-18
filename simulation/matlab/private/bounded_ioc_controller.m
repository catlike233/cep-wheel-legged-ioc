function [u, info] = bounded_ioc_controller(t, x, p, env, options)
%BOUNDED_IOC_CONTROLLER Intrinsically bounded nonlinear IOC prototype.
%
% The frozen-configuration nominal plant is
%   x_dot = f(x,rho) + g(x,rho)u.
%
% Given V(x,rho), the nonquadratic input cost
%   U(u) = 2*u_nom*R*int_0^u atanh(v/u_nom) dv
% gives the stationary policy
%   u = -u_nom*tanh(L_g V/(2*u_nom*R)).
%
% Unlike a quadratic controller followed by hard clipping, this policy is
% bounded by construction.  The nominal budget is
%   u_nom = (1-adaptive_reserve_fraction)*u_phys,
% leaving a separate budget for the future adaptive compensation layer.
% The induced state cost
%   Q_V = -L_f V - L_g V*u - U(u)
% is returned for numerical screening.  Inverse optimality is claimed only
% on a domain where Q_V is positive definite.
%
% V is allowed to depend on the measured height rho.  The controller also
% reports the moving-configuration derivative contribution
%   V_rho*rho_dot
% so that frozen-configuration inverse optimality and time-varying
% Lyapunov behavior are not conflated.

if nargin < 5 || isempty(options)
    options = struct();
end
options = local_options(options, p);
x = x(:);
if numel(x) ~= 4
    error("bounded_ioc_controller:StateDimension", ...
        "State must be [position; velocity; pitch; pitch_rate].");
end

% Read the measurable scheduling signal from the plant interface.
[~, measured] = wheel_legged_dynamics(t, zeros(4, 1), 0.0, p, env);
rho = measured.leg_length;
rho_dot = measured.leg_rate;

model_parameters = p;
model_parameters.maximum_total_wheel_torque = 1.0e9;

% The inverse-optimal statement is attached to the frozen-rho model.
frozen_env = local_nominal_environment(rho, 0.0, 0.0);
f_frozen = wheel_legged_dynamics( ...
    t, x, 0.0, model_parameters, frozen_env);
unit_response = wheel_legged_dynamics( ...
    t, x, 1.0, model_parameters, frozen_env);
g = unit_response - f_frozen;

% The moving-rho drift is logged separately for the robust/UUB analysis.
moving_env = local_nominal_environment( ...
    rho, measured.leg_rate, measured.leg_acceleration);
f_moving = wheel_legged_dynamics( ...
    t, x, 0.0, model_parameters, moving_env);

[P, K, A, B, scheduled_height] = local_cached_clf( ...
    rho, model_parameters, options);
P_rho = local_clf_height_derivative(rho, model_parameters, options);

[barrier_value, barrier_gradient, pitch_safety_variable] = ...
    pitch_safety_barrier( ...
    x, options.pitch_limit_rad, options.pitch_barrier_weight, ...
    options.pitch_barrier_rate_weight_s);
V = x.' * P * x + barrier_value;
gradient_V = 2.0 * P * x + barrier_gradient;
V_rho = x.' * P_rho * x;

lie_f_frozen = gradient_V.' * f_frozen;
lie_f_moving = gradient_V.' * f_moving;
lie_g = gradient_V.' * g;

input_limit = options.input_limit;
eta = lie_g / (2.0 * input_limit * options.R);
u = -input_limit * tanh(eta);

% Stable closed form for U(u).  Since u/u_max = -tanh(eta),
% U = 2*u_max^2*R*(eta*tanh(eta) - log(cosh(eta))).
log_cosh_eta = local_log_cosh(eta);
input_cost = 2.0 * input_limit^2 * options.R ...
    * (eta * tanh(eta) - log_cosh_eta);
induced_state_cost = -lie_f_frozen - lie_g * u - input_cost;

V_dot_frozen = lie_f_frozen + lie_g * u;
height_derivative_term = V_rho * rho_dot;
V_dot_moving = lie_f_moving + lie_g * u + height_derivative_term;

% Positive feasibility margin means some admissible input can make the
% corresponding nominal Lyapunov derivative nonpositive.
frozen_feasibility_margin = -( ...
    lie_f_frozen - input_limit * abs(lie_g));
moving_feasibility_margin = -( ...
    lie_f_moving + height_derivative_term ...
    - input_limit * abs(lie_g));

if nargout > 1
    info = struct();
    info.P = P;
    info.P_rho = P_rho;
    info.K_local = K;
    info.A_local = A;
    info.B_local = B;
    info.height = rho;
    info.height_rate = measured.leg_rate;
    info.height_acceleration = measured.leg_acceleration;
    info.scheduled_height = scheduled_height;
    info.frozen_drift = f_frozen;
    info.moving_drift = f_moving;
    info.input_vector = g;
    info.control_channel_norm = norm(g);
    info.V = V;
    info.V_rho = V_rho;
    info.gradient_V = gradient_V;
    info.lie_f_frozen = lie_f_frozen;
    info.lie_f_moving = lie_f_moving;
    info.lie_g = lie_g;
    info.eta = eta;
    info.input_cost = input_cost;
    info.induced_state_cost = induced_state_cost;
    info.V_dot_frozen = V_dot_frozen;
    info.height_derivative_term = height_derivative_term;
    info.V_dot_moving = V_dot_moving;
    info.frozen_feasibility_margin = frozen_feasibility_margin;
    info.moving_feasibility_margin = moving_feasibility_margin;
    info.input_limit = input_limit;
    info.nominal_input_limit = input_limit;
    info.physical_input_limit = options.physical_input_limit;
    info.adaptive_input_budget = ...
        options.physical_input_limit - input_limit;
    info.adaptive_reserve_fraction = ...
        info.adaptive_input_budget / options.physical_input_limit;
    info.input_margin = input_limit - abs(u);
    info.input_margin_fraction = 1.0 - abs(u) / input_limit;
    info.physical_margin_after_nominal = ...
        options.physical_input_limit - abs(u);
    info.pitch_limit_rad = options.pitch_limit_rad;
    info.pitch_barrier_weight = options.pitch_barrier_weight;
    info.pitch_barrier_rate_weight_s = ...
        options.pitch_barrier_rate_weight_s;
    info.pitch_safety_variable = pitch_safety_variable;
    info.pitch_barrier_active = options.pitch_barrier_weight > 0.0;
    info.saturated = false;
end
end

function options = local_options(options, p)
defaults = struct();
defaults.Q = diag([30.0, 4.0, 550.0, 35.0]);
defaults.R = 0.45;
defaults.pitch_limit_rad = deg2rad(25.0);
defaults.pitch_barrier_weight = 0.0;
defaults.pitch_barrier_rate_weight_s = 0.10;
defaults.require_pitch_barrier = false;
defaults.height_resolution = 1.0e-3;
defaults.height_derivative_step = 2.0e-3;
defaults.linearization_step = 1.0e-6;
defaults.physical_input_limit = p.maximum_total_wheel_torque;
defaults.adaptive_reserve_fraction = 0.15;

names = fieldnames(defaults);
for i = 1:numel(names)
    name = names{i};
    if ~isfield(options, name) || isempty(options.(name))
        options.(name) = defaults.(name);
    end
end
if ~isfield(options, "input_limit") || isempty(options.input_limit)
    options.input_limit = (1.0 - options.adaptive_reserve_fraction) ...
        * options.physical_input_limit;
end

if ~isequal(size(options.Q), [4, 4]) || ...
        min(eig((options.Q + options.Q.') / 2.0)) <= 0.0
    error("bounded_ioc_controller:InvalidQ", ...
        "Q must be 4-by-4 positive definite.");
end
if ~isscalar(options.R) || options.R <= 0.0
    error("bounded_ioc_controller:InvalidR", ...
        "R must be a positive scalar.");
end
if ~isscalar(options.physical_input_limit) ...
        || options.physical_input_limit <= 0.0 ...
        || options.physical_input_limit > p.maximum_total_wheel_torque
    error("bounded_ioc_controller:InvalidPhysicalInputLimit", ...
        "physical_input_limit must be in (0, plant torque limit].");
end
if ~isscalar(options.adaptive_reserve_fraction) ...
        || options.adaptive_reserve_fraction < 0.0 ...
        || options.adaptive_reserve_fraction >= 1.0
    error("bounded_ioc_controller:InvalidAdaptiveReserve", ...
        "adaptive_reserve_fraction must be in [0,1).");
end
if ~isscalar(options.input_limit) || options.input_limit <= 0.0 ...
        || options.input_limit > options.physical_input_limit
    error("bounded_ioc_controller:InvalidInputLimit", ...
        "input_limit must be in (0, physical_input_limit].");
end
expected_nominal_limit = (1.0 - options.adaptive_reserve_fraction) ...
    * options.physical_input_limit;
if abs(options.input_limit - expected_nominal_limit) ...
        > 1.0e-10 * options.physical_input_limit
    error("bounded_ioc_controller:InconsistentInputBudgets", ...
        ["input_limit must equal (1-adaptive_reserve_fraction)" ...
        "*physical_input_limit."]);
end
if options.pitch_barrier_weight < 0.0
    error("bounded_ioc_controller:InvalidBarrierWeight", ...
        "pitch_barrier_weight must be nonnegative.");
end
if ~isscalar(options.pitch_barrier_rate_weight_s) ...
        || options.pitch_barrier_rate_weight_s < 0.0
    error("bounded_ioc_controller:InvalidBarrierRateWeight", ...
        "pitch_barrier_rate_weight_s must be nonnegative.");
end
if options.require_pitch_barrier ...
        && (options.pitch_barrier_weight <= 0.0 ...
        || options.pitch_barrier_rate_weight_s <= 0.0)
    error("bounded_ioc_controller:BarrierRequired", ...
        ["Safety-certification mode requires a strictly positive " ...
        "barrier weight and a positive relative-degree-one rate weight."]);
end
if options.pitch_limit_rad <= 0.0
    error("bounded_ioc_controller:InvalidPitchLimit", ...
        "pitch_limit_rad must be positive.");
end
end

function env = local_nominal_environment(height, height_rate, height_acceleration)
env = struct();
env.height_profile = [height; height_rate; height_acceleration];
env.slope_profile = 0.0;
env.force_disturbance_profile = 0.0;
env.torque_disturbance_profile = 0.0;
env.friction_scale_profile = 1.0;
env.additional_coulomb_profile = 0.0;
env.actuator_gain_profile = 1.0;
end

function value = local_log_cosh(argument)
absolute_argument = abs(argument);
value = absolute_argument ...
    + log1p(exp(-2.0 * absolute_argument)) - log(2.0);
end

function P_rho = local_clf_height_derivative(height, p, options)
step = options.height_derivative_step;
lower_height = max(p.minimum_operating_height, height - step);
upper_height = min(p.maximum_height, height + step);
if upper_height <= lower_height
    P_rho = zeros(4, 4);
    return;
end
[P_lower, ~, ~, ~] = local_cached_clf(lower_height, p, options);
[P_upper, ~, ~, ~] = local_cached_clf(upper_height, p, options);
P_rho = (P_upper - P_lower) / (upper_height - lower_height);
P_rho = 0.5 * (P_rho + P_rho.');
end

function [P, K, A, B, scheduled_height] = ...
        local_cached_clf(height, p, options)
persistent cache_heights cache_P cache_K cache_A cache_B cache_signature

signature = [ ...
    p.body_mass; p.wheel_mass_each; p.wheel_radius; ...
    p.wheel_inertia_each; p.body_inertia; p.body_damping; ...
    p.wheel_damping; options.Q(:); options.R; ...
    options.height_resolution; options.linearization_step];

if isempty(cache_signature) || ...
        numel(cache_signature) ~= numel(signature) || ...
        norm(cache_signature - signature, inf) > 1.0e-12
    cache_heights = [];
    cache_P = {};
    cache_K = {};
    cache_A = {};
    cache_B = {};
    cache_signature = signature;
end

scheduled_height = round(height / options.height_resolution) ...
    * options.height_resolution;
index = find(abs(cache_heights - scheduled_height) ...
    <= 0.1 * options.height_resolution, 1);

if isempty(index)
    [A, B] = local_linearization( ...
        scheduled_height, p, options.linearization_step);
    controllability_rank = rank(ctrb(A, B));
    if controllability_rank < 4
        error("bounded_ioc_controller:Uncontrollable", ...
            "Local model at height %.4f m has controllability rank %d.", ...
            scheduled_height, controllability_rank);
    end
    [P, ~, K] = care(A, B, options.Q, options.R);

    cache_heights(end + 1) = scheduled_height;
    cache_P{end + 1} = P;
    cache_K{end + 1} = K;
    cache_A{end + 1} = A;
    cache_B{end + 1} = B;
else
    P = cache_P{index};
    K = cache_K{index};
    A = cache_A{index};
    B = cache_B{index};
end
end

function [A, B] = local_linearization(height, p, step)
env = local_nominal_environment(height, 0.0, 0.0);
equilibrium = zeros(4, 1);
A = zeros(4, 4);
for column = 1:4
    perturbation = zeros(4, 1);
    perturbation(column) = step;
    plus = wheel_legged_dynamics( ...
        0.0, equilibrium + perturbation, 0.0, p, env);
    minus = wheel_legged_dynamics( ...
        0.0, equilibrium - perturbation, 0.0, p, env);
    A(:, column) = (plus - minus) / (2.0 * step);
end

plus = wheel_legged_dynamics(0.0, equilibrium, step, p, env);
minus = wheel_legged_dynamics(0.0, equilibrium, -step, p, env);
B = (plus - minus) / (2.0 * step);
end
