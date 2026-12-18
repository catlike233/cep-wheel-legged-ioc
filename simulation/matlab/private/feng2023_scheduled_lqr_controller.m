function [input, info] = feng2023_scheduled_lqr_controller( ...
        time, state, p, env, options)
%FENG2023_SCHEDULED_LQR_CONTROLLER Literature-based LQR realization.
%
% Feng et al. (Scientific Reports, 2023) divide the height coordinate into
% ten operating points and solve a Riccati equation for the corresponding
% linear state-space models.  Their numerical Q and R are not reported.
% This matched reimplementation preserves that ten-point architecture and
% reports the Q/R values used in the present common-plant comparison.

if nargin < 5 || isempty(options)
    options = struct();
end
options = local_options(options, p);
state = state(:);

[~, ~, measured_height] = baseline_linear_model( ...
    time, p, env, options);
[~, node_index] = min(abs(options.height_nodes_m - measured_height));
design_height = options.height_nodes_m(node_index);
design_environment = env;
design_environment.height_profile = [design_height; 0.0; 0.0];
[A, B] = baseline_linear_model( ...
    0.0, p, design_environment, options);
if rank(ctrb(A, B)) < 4
    error("feng2023_scheduled_lqr_controller:Uncontrollable", ...
        "Frozen model is uncontrollable at height %.4f m.", ...
        design_height);
end

K = lqr(A, B, options.Q, options.R);
unconstrained_input = -K * state;
input = min(max(unconstrained_input, -options.input_limit_Nm), ...
    options.input_limit_Nm);

info = struct();
info.nominal_input_Nm = input;
info.adaptive_input_Nm = 0.0;
info.measured_height_m = measured_height;
info.design_height_m = design_height;
info.height_node_index = node_index;
info.K = K;
info.unconstrained_input_Nm = unconstrained_input;
info.saturated = abs(input - unconstrained_input) > 1.0e-12;
end

function options = local_options(options, p)
defaults = struct();
defaults.Q = diag([30.0, 4.0, 550.0, 35.0]);
defaults.R = 0.45;
defaults.input_limit_Nm = p.maximum_total_wheel_torque;
defaults.height_resolution = 1.0e-4;
defaults.linearization_step = 1.0e-6;
hip_nodes_deg = 73.0:3.0:100.0;
defaults.height_nodes_m = p.height_intercept ...
    - p.height_slope * hip_nodes_deg;
names = fieldnames(defaults);
for index = 1:numel(names)
    name = names{index};
    if ~isfield(options, name) || isempty(options.(name))
        options.(name) = defaults.(name);
    end
end
options.height_nodes_m = sort(options.height_nodes_m(:).');
end
