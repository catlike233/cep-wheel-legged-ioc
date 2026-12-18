function [A, B, measured_height] = baseline_linear_model( ...
        time, p, env, options)
%BASELINE_LINEAR_MODEL Frozen-height nominal linearization for baselines.
%
% The external baselines are evaluated on the same nonlinear true plant as
% the proposed method.  This helper supplies only the nominal local model
% available to the literature-based LQR and MPC implementations.  Plant
% uncertainty and disturbances are deliberately excluded from the design
% model.

if nargin < 4 || isempty(options)
    options = struct();
end
options = local_options(options);

[~, measured] = wheel_legged_dynamics( ...
    time, zeros(4, 1), 0.0, p, env);
measured_height = measured.leg_length;
scheduled_height = round(measured_height / options.height_resolution) ...
    * options.height_resolution;

persistent cache_height cache_A cache_B cache_signature
signature = [ ...
    p.body_mass; p.wheel_mass_each; p.wheel_radius; ...
    p.wheel_inertia_each; p.body_inertia; p.body_damping; ...
    p.wheel_damping; options.height_resolution; ...
    options.linearization_step];
if isempty(cache_signature) ...
        || numel(cache_signature) ~= numel(signature) ...
        || norm(cache_signature - signature, inf) > 1.0e-12
    cache_height = [];
    cache_A = {};
    cache_B = {};
    cache_signature = signature;
end

index = find(abs(cache_height - scheduled_height) ...
    <= 0.1 * options.height_resolution, 1);
if ~isempty(index)
    A = cache_A{index};
    B = cache_B{index};
    return;
end

nominal_environment = struct();
nominal_environment.height_profile = [scheduled_height; 0.0; 0.0];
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
equilibrium = zeros(4, 1);
A = zeros(4, 4);
for column = 1:4
    perturbation = zeros(4, 1);
    perturbation(column) = options.linearization_step;
    plus = wheel_legged_dynamics( ...
        0.0, equilibrium + perturbation, 0.0, ...
        model_parameters, nominal_environment);
    minus = wheel_legged_dynamics( ...
        0.0, equilibrium - perturbation, 0.0, ...
        model_parameters, nominal_environment);
    A(:, column) = (plus - minus) ...
        / (2.0 * options.linearization_step);
end
plus = wheel_legged_dynamics( ...
    0.0, equilibrium, options.linearization_step, ...
    model_parameters, nominal_environment);
minus = wheel_legged_dynamics( ...
    0.0, equilibrium, -options.linearization_step, ...
    model_parameters, nominal_environment);
B = (plus - minus) / (2.0 * options.linearization_step);

cache_height(end + 1) = scheduled_height;
cache_A{end + 1} = A;
cache_B{end + 1} = B;
end

function options = local_options(options)
defaults = struct();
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
