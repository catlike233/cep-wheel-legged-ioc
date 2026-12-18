function [value, gradient, safety_variable] = ...
        pitch_safety_barrier(state, pitch_limit, weight, rate_weight_s)
%PITCH_SAFETY_BARRIER Relative-degree-one logarithmic pitch barrier.
%
% The wheel torque acts on pitch acceleration, not pitch itself.  Therefore
% a barrier depending only on pitch has zero direct control derivative.  The
% filtered safety variable
%
%   s_theta = theta + lambda_theta*theta_dot
%
% has relative degree one for lambda_theta > 0.  Its logarithmic barrier is
% embedded in the Lyapunov candidate so that safety shaping enters L_g V.

state = state(:);
if numel(state) ~= 4
    error("pitch_safety_barrier:StateDimension", ...
        "State must be [position; velocity; pitch; pitch_rate].");
end
if pitch_limit <= 0.0 || weight < 0.0 || rate_weight_s < 0.0
    error("pitch_safety_barrier:Parameters", ...
        "Limit must be positive and weights must be nonnegative.");
end

safety_variable = state(3) + rate_weight_s * state(4);
gradient = zeros(4, 1);
if weight == 0.0
    value = 0.0;
    return;
end

normalized = safety_variable / pitch_limit;
if abs(normalized) >= 1.0
    error("bounded_ioc_controller:PitchOutsideBarrier", ...
        ["Filtered pitch %.3f deg is outside the %.3f deg barrier " ...
        "(theta = %.3f deg)."], ...
        rad2deg(safety_variable), rad2deg(pitch_limit), ...
        rad2deg(state(3)));
end

value = -weight * log1p(-normalized^2);
derivative = 2.0 * weight * safety_variable ...
    / (pitch_limit^2 - safety_variable^2);
gradient(3) = derivative;
gradient(4) = rate_weight_s * derivative;
end
