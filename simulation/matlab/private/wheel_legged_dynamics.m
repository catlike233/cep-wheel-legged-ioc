function [out, aux] = wheel_legged_dynamics(t, x, u, p, env)
%WHEEL_LEGGED_DYNAMICS Nonlinear sagittal-plane wheel-legged robot model.
%
% State:
%   x = [position; velocity; body_pitch; body_pitch_rate]
%
% Input:
%   u = total commanded wheel torque (left wheel + right wheel) [N*m]
%
% The leg motion is represented by the measurable axle-to-CoM distance
% l(t).  A profile returns [l; l_dot; l_ddot], allowing both fixed-height
% and continuously varying-height experiments without introducing a
% separate leg state in this first implementation.
%
% Normal use:
%   dx = wheel_legged_dynamics(t, x, u, p, env)
%
% Default parameters:
%   p = wheel_legged_dynamics("parameters")
%
% Height conversion used in the 2023 reference:
%   [l, derivative_info] = wheel_legged_dynamics( ...
%       "height_from_hip", phi_deg, phi_dot_deg_s, phi_ddot_deg_s2)
%
% All nonlinear model components and small helper routines are local to
% this file so that the dynamics are maintained in one MATLAB source.

if nargin >= 1 && (ischar(t) || isstring(t))
    command = lower(string(t));
    switch command
        case "parameters"
            out = local_default_parameters();
            aux = struct();
            return;
        case "height_from_hip"
            phi = x;
            if nargin < 3 || isempty(u)
                phi_dot = zeros(size(phi));
            else
                phi_dot = u;
            end
            if nargin < 4 || isempty(p)
                phi_ddot = zeros(size(phi));
            else
                phi_ddot = p;
            end
            params = local_default_parameters();
            out = params.height_intercept ...
                - params.height_slope .* phi;
            aux = -params.height_slope .* phi_dot;
            if nargout >= 3
                error("wheel_legged_dynamics:TooManyOutputs", ...
                    "Use a three-element input profile in simulations.");
            end
            if ~isempty(phi_ddot)
                % The third derivative output is returned in a structure to
                % preserve the two-output public function interface.
                aux = struct("height_rate", aux, ...
                    "height_acceleration", ...
                    -params.height_slope .* phi_ddot);
            end
            return;
        otherwise
            error("wheel_legged_dynamics:UnknownCommand", ...
                "Unknown command '%s'.", command);
    end
end

if nargin < 4 || isempty(p)
    p = local_default_parameters();
end
if nargin < 5 || isempty(env)
    env = struct();
end

x = x(:);
if numel(x) ~= 4
    error("wheel_legged_dynamics:StateDimension", ...
        "State must be [position; velocity; pitch; pitch_rate].");
end
if ~isscalar(u) || ~isfinite(u)
    error("wheel_legged_dynamics:InputDimension", ...
        "Wheel torque command must be a finite scalar.");
end

[leg_length, leg_rate, leg_acceleration] = local_height_profile(t, p, env);
if leg_length <= p.minimum_height
    error("wheel_legged_dynamics:InvalidHeight", ...
        "Axle-to-CoM distance must exceed %.4f m.", p.minimum_height);
end

position = x(1); %#ok<NASGU>
velocity = x(2);
pitch = x(3);
pitch_rate = x(4);

sine_pitch = sin(pitch);
cosine_pitch = cos(pitch);

body_mass_scale = local_profile_value( ...
    env, "body_mass_scale_profile", t, 1.0);
body_inertia_scale = local_profile_value( ...
    env, "body_inertia_scale_profile", t, 1.0);
body_damping_scale = local_profile_value( ...
    env, "body_damping_scale_profile", t, 1.0);
if body_mass_scale <= 0.0 || body_inertia_scale <= 0.0 ...
        || body_damping_scale <= 0.0
    error("wheel_legged_dynamics:InvalidPhysicalScale", ...
        "Mass, inertia, and damping scales must be positive.");
end
effective_body_mass = p.body_mass * body_mass_scale;
effective_body_inertia = p.body_inertia * body_inertia_scale;
effective_body_damping = p.body_damping * body_damping_scale;

equivalent_translation_mass = effective_body_mass ...
    + 2.0 * p.wheel_mass_each ...
    + 2.0 * p.wheel_inertia_each / p.wheel_radius^2;

mass_matrix = [ ...
    equivalent_translation_mass, ...
    effective_body_mass * leg_length * cosine_pitch; ...
    effective_body_mass * leg_length * cosine_pitch, ...
    effective_body_inertia + effective_body_mass * leg_length^2];

friction_scale = local_profile_value( ...
    env, "friction_scale_profile", t, 1.0);
additional_coulomb = local_profile_value( ...
    env, "additional_coulomb_profile", t, 0.0);
slope = local_profile_value(env, "slope_profile", t, 0.0);
external_force = local_profile_value( ...
    env, "force_disturbance_profile", t, 0.0);
external_torque = local_profile_value( ...
    env, "torque_disturbance_profile", t, 0.0);
actuator_gain = local_profile_value( ...
    env, "actuator_gain_profile", t, 1.0);

smooth_coulomb = (p.coulomb_force + additional_coulomb) ...
    * tanh(velocity / p.coulomb_smoothing_velocity);

nonlinear_terms = [ ...
    effective_body_mass * leg_acceleration * sine_pitch ...
    + 2.0 * effective_body_mass * leg_rate * pitch_rate * cosine_pitch ...
    - effective_body_mass * leg_length * pitch_rate^2 * sine_pitch ...
    + friction_scale * (p.wheel_damping * velocity + smooth_coulomb) ...
    + (effective_body_mass + 2.0 * p.wheel_mass_each) ...
        * p.gravity * sin(slope); ...
    2.0 * effective_body_mass * leg_length * leg_rate * pitch_rate ...
    - effective_body_mass * p.gravity * leg_length * sine_pitch ...
    + effective_body_damping * pitch_rate];

input_map = [1.0 / p.wheel_radius; -1.0];
commanded_torque = min(max(u, -p.maximum_total_wheel_torque), ...
    p.maximum_total_wheel_torque);
applied_torque = actuator_gain * commanded_torque;
generalized_disturbance = [external_force; external_torque];

acceleration = mass_matrix \ ( ...
    input_map * applied_torque ...
    + generalized_disturbance ...
    - nonlinear_terms);

out = [velocity; acceleration(1); pitch_rate; acceleration(2)];

if nargout > 1
    aux = struct();
    aux.mass_matrix = mass_matrix;
    aux.nonlinear_terms = nonlinear_terms;
    aux.input_map = input_map;
    aux.leg_length = leg_length;
    aux.leg_rate = leg_rate;
    aux.leg_acceleration = leg_acceleration;
    aux.slope = slope;
    aux.friction_scale = friction_scale;
    aux.actuator_gain = actuator_gain;
    aux.body_mass_scale = body_mass_scale;
    aux.body_inertia_scale = body_inertia_scale;
    aux.body_damping_scale = body_damping_scale;
    aux.effective_body_mass = effective_body_mass;
    aux.effective_body_inertia = effective_body_inertia;
    aux.effective_body_damping = effective_body_damping;
    aux.commanded_torque = commanded_torque;
    aux.applied_torque = applied_torque;
    aux.external_force = external_force;
    aux.external_torque = external_torque;
end
end

function p = local_default_parameters()
% Parameters reported in the 2023 wheel-legged robot study.
p = struct();
p.gravity = 9.8;
p.wheel_radius = 0.169;
p.body_mass = 12.8;
p.wheel_mass_each = 2.27;
p.wheel_inertia_each = 0.018;
p.body_inertia = 1.93;
p.body_damping = 0.12;
p.wheel_damping = 0.325;

% Smooth Coulomb friction is disabled in the nominal model and introduced
% explicitly in the uncertain-terrain experiment.
p.coulomb_force = 0.0;
p.coulomb_smoothing_velocity = 0.03;

% The paper reports 15 N*m per hub motor.
p.maximum_total_wheel_torque = 30.0;

% L_m = 831.37 - 6.64*phi [mm], converted to SI units.
p.height_intercept = 0.83137;
p.height_slope = 0.00664;
p.minimum_hip_angle_deg = 70.0;
p.nominal_hip_angle_deg = 85.0;
p.maximum_hip_angle_deg = 100.0;
p.maximum_height = p.height_intercept ...
    - p.height_slope * p.minimum_hip_angle_deg;
p.nominal_height = p.height_intercept ...
    - p.height_slope * p.nominal_hip_angle_deg;
p.minimum_operating_height = p.height_intercept ...
    - p.height_slope * p.maximum_hip_angle_deg;
p.minimum_height = 0.10;
end

function [height, height_rate, height_acceleration] = ...
        local_height_profile(t, p, env)
if isfield(env, "height_profile") && ~isempty(env.height_profile)
    profile = env.height_profile;
    if isa(profile, "function_handle")
        value = profile(t);
    else
        value = profile;
    end
    value = value(:);
    if isscalar(value)
        height = value(1);
        height_rate = 0.0;
        height_acceleration = 0.0;
    elseif numel(value) == 3
        height = value(1);
        height_rate = value(2);
        height_acceleration = value(3);
    else
        error("wheel_legged_dynamics:HeightProfile", ...
            "height_profile must return [height; rate; acceleration].");
    end
elseif isfield(env, "hip_angle_profile") && ~isempty(env.hip_angle_profile)
    profile = env.hip_angle_profile;
    if isa(profile, "function_handle")
        value = profile(t);
    else
        value = profile;
    end
    value = value(:);
    if isscalar(value)
        value = [value; 0.0; 0.0];
    elseif numel(value) ~= 3
        error("wheel_legged_dynamics:HipProfile", ...
            "hip_angle_profile must return [angle; rate; acceleration].");
    end
    height = p.height_intercept - p.height_slope * value(1);
    height_rate = -p.height_slope * value(2);
    height_acceleration = -p.height_slope * value(3);
else
    height = p.nominal_height;
    height_rate = 0.0;
    height_acceleration = 0.0;
end
end

function value = local_profile_value(env, field_name, t, default_value)
if isfield(env, field_name) && ~isempty(env.(field_name))
    profile = env.(field_name);
    if isa(profile, "function_handle")
        value = profile(t);
    else
        value = profile;
    end
else
    value = default_value;
end
if ~isscalar(value) || ~isfinite(value)
    error("wheel_legged_dynamics:EnvironmentProfile", ...
        "%s must evaluate to a finite scalar.", field_name);
end
end
