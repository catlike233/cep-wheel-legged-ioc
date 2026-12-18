function [adaptive_input, next_state, info] = ...
        online_finite_adaptation( ...
        adapter_state, raw_features, clf_channel, sample_time, config)
%ONLINE_FINITE_ADAPTATION Projected sigma-modified matched adaptation.
%
% The dimensionless regressor is normalized so ||psi_bar|| < 1.  With the
% weight projection ||W_hat|| <= u_ad,max, Cauchy-Schwarz gives
%
%   |u_ad| = |W_hat' psi_bar| <= u_ad,max.
%
% Hence the adaptive reserve is respected without adding a final sat().
% The sigma term supplies leakage for UUB in the absence of PE.  PE/finite
% excitation is only needed for a separate parameter-convergence claim.

weights = adapter_state.weights(:);
raw_features = raw_features(:);
scale = config.feature_scale(:);
parameter_count = numel(scale);
if numel(weights) ~= parameter_count ...
        || numel(raw_features) ~= parameter_count
    error("online_finite_adaptation:Dimension", ...
        "Weights, features, and configured scales must have equal size.");
end
if ~isscalar(sample_time) || sample_time <= 0.0
    error("online_finite_adaptation:SampleTime", ...
        "sample_time must be positive.");
end
radius = config.weight_projection_radius_Nm;
if norm(weights) > radius * (1.0 + 1.0e-10)
    error("online_finite_adaptation:InitialProjection", ...
        "Adapter weights start outside the configured projection ball.");
end

scaled_features = raw_features ./ scale;
normalized_features = scaled_features ...
    / sqrt(1.0 + scaled_features.' * scaled_features);
matched_estimate = weights.' * normalized_features;
adaptive_input = -matched_estimate;

raw_derivative = config.adaptation_gain ...
    * normalized_features * clf_channel ...
    - config.sigma_modification * weights;
projected_derivative = raw_derivative;
radial_rate = weights.' * raw_derivative;
at_boundary = norm(weights) >= radius * (1.0 - 1.0e-9);
if at_boundary && radial_rate > 0.0
    projected_derivative = raw_derivative ...
        - (radial_rate / max(weights.' * weights, eps)) * weights;
end

next_weights = weights + sample_time * projected_derivative;
next_norm = norm(next_weights);
discrete_projection_active = next_norm > radius;
if discrete_projection_active
    next_weights = radius * next_weights / next_norm;
end
next_state = adapter_state;
next_state.weights = next_weights;

if abs(adaptive_input) > config.adaptive_input_budget_Nm ...
        * (1.0 + 1.0e-10)
    error("online_finite_adaptation:BudgetViolation", ...
        "Normalized-regressor projection failed the adaptive budget.");
end

info = struct();
info.raw_features = raw_features;
info.scaled_features = scaled_features;
info.normalized_features = normalized_features;
info.normalized_feature_norm = norm(normalized_features);
info.weights = weights;
info.next_weights = next_weights;
info.weight_norm = norm(weights);
info.next_weight_norm = norm(next_weights);
info.matched_estimate_Nm = matched_estimate;
info.adaptive_input_Nm = adaptive_input;
info.raw_weight_derivative = raw_derivative;
info.projected_weight_derivative = projected_derivative;
info.continuous_projection_active = at_boundary && radial_rate > 0.0;
info.discrete_projection_active = discrete_projection_active;
info.clf_channel = clf_channel;
info.adaptive_budget_Nm = config.adaptive_input_budget_Nm;
info.budget_margin_Nm = config.adaptive_input_budget_Nm ...
    - abs(adaptive_input);
end
