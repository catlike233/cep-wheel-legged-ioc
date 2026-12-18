function [compact_acceleration, prediction] = structured_pinn_predict( ...
        model_or_file, height_m, state, input_torque)
%STRUCTURED_PINN_PREDICT Evaluate compact and physical PINN heads.
%
% Inputs use one sample per column:
%   height_m      1-by-N (or scalar)
%   state         4-by-N [p; v; theta; omega]
%   input_torque  1-by-N
%
% compact_acceleration is the control-affine model used online.  The
% Euler-Lagrange physics head is retained in prediction for certification
% diagnostics and for the training consistency loss.

model = local_load_model(model_or_file);
sample_count = size(state, 2);
if size(state, 1) ~= 4
    error("structured_pinn_predict:StateDimension", ...
        "state must be 4-by-N.");
end
height_m = local_expand_row(height_m, sample_count, "height_m");
input_torque = local_expand_row( ...
    input_torque, sample_count, "input_torque");

normalized_height = (height_m - model.height_midpoint_m) ...
    / model.height_half_range_m;
% Explicit inference with the three exported dense layers (single precision).
z = single(normalized_height);
z = tanh(model.W1 * z + model.b1);
z = tanh(model.W2 * z + model.b2);
raw = double(model.W3 * z + model.b3);

coefficient_count = model.translation_count + model.pitch_count;
coefficients = model.coefficient_center ...
    + model.coefficient_scale ...
    .* tanh(raw(1:coefficient_count, :));
translation_coefficients = coefficients( ...
    1:model.translation_count, :);
pitch_coefficients = coefficients( ...
    model.translation_count + (1:model.pitch_count), :);
physical_parameters = model.parameter_center ...
    + model.parameter_scale ...
    .* tanh(raw(coefficient_count + (1:5), :));

[Theta, ~, ~] = compact_basis_library( ...
    state, input_torque, model.library_options);
translation_features = Theta(:, ...
    model.translation_feature_indices).';
pitch_features = Theta(:, model.pitch_feature_indices).';
compact_residual = [ ...
    sum(translation_features .* translation_coefficients, 1); ...
    sum(pitch_features .* pitch_coefficients, 1)];

nominal_parameters = repmat([1.0; 1.0; 1.0; 1.0; 0.0], ...
    1, sample_count);
nominal_acceleration = local_physics_acceleration( ...
    state, input_torque, height_m, nominal_parameters, ...
    model.nominal_parameters);
physics_acceleration = local_physics_acceleration( ...
    state, input_torque, height_m, physical_parameters, ...
    model.nominal_parameters);
% The load-bearing online prediction is the positive mechanical
% parameterization plus a compact higher-order residual.  The nominal model
% remains available only as a reference for reporting and initialization.
compact_acceleration = physics_acceleration + compact_residual;

prediction = struct();
prediction.compact_acceleration = compact_acceleration;
prediction.compact_residual_acceleration = compact_residual;
prediction.nominal_acceleration = nominal_acceleration;
prediction.physics_acceleration = physics_acceleration;
prediction.coefficients = coefficients;
prediction.translation_coefficients = translation_coefficients;
prediction.pitch_coefficients = pitch_coefficients;
prediction.physical_parameters = physical_parameters;
prediction.normalized_height = normalized_height;
end

function model = local_load_model(model_or_file)
if ischar(model_or_file) || isstring(model_or_file)
    loaded = load(model_or_file, "model");
    model = loaded.model;
else
    model = model_or_file;
end
end

function value = local_expand_row(value, sample_count, name)
value = reshape(value, 1, []);
if isscalar(value)
    value = repmat(value, 1, sample_count);
elseif numel(value) ~= sample_count
    error("structured_pinn_predict:SampleCount", ...
        "%s must be scalar or contain N values.", name);
end
end

function acceleration = local_physics_acceleration( ...
        state, input_torque, height, parameters, p)
if isfield(p, "configuration_is_center_of_mass_height") ...
        && ~p.configuration_is_center_of_mass_height
    height = p.effective_com_length_offset_m + height;
end
velocity = state(2, :);
pitch = state(3, :);
pitch_rate = state(4, :);
mass_scale = parameters(1, :);
inertia_scale = parameters(2, :);
damping_scale = parameters(3, :);
actuator_gain = parameters(4, :);
additional_coulomb = parameters(5, :);

body_mass = p.body_mass .* mass_scale;
body_inertia = p.body_inertia .* inertia_scale;
body_damping = p.body_damping .* damping_scale;
translation_mass = body_mass + 2.0 * p.wheel_mass_each ...
    + 2.0 * p.wheel_inertia_each / p.wheel_radius^2;
coupling = body_mass .* height .* cos(pitch);
pitch_inertia = body_inertia + body_mass .* height.^2;

coulomb = additional_coulomb ...
    .* tanh(velocity / p.coulomb_smoothing_velocity);
nonlinear_translation = -body_mass .* height ...
    .* pitch_rate.^2 .* sin(pitch) ...
    + p.wheel_damping .* velocity + coulomb;
nonlinear_pitch = -body_mass .* p.gravity .* height ...
    .* sin(pitch) + body_damping .* pitch_rate;

actuator_polarity = 1.0;
if isfield(p, "actuator_polarity")
    actuator_polarity = p.actuator_polarity;
end
applied = actuator_polarity .* actuator_gain .* input_torque;
right_translation = applied / p.wheel_radius ...
    - nonlinear_translation;
right_pitch = -applied - nonlinear_pitch;
determinant = translation_mass .* pitch_inertia - coupling.^2;
acceleration = [ ...
    (pitch_inertia .* right_translation ...
        - coupling .* right_pitch) ./ determinant; ...
    (-coupling .* right_translation ...
        + translation_mass .* right_pitch) ./ determinant];
end
