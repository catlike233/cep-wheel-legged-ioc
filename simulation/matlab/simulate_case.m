function run = simulate_case(scenarioID, controller, repeat)
%SIMULATE_CASE Integrate the numerical plant with the selected feedback law.
%   run = simulate_case("S3","proposed_adaptive")
%   run = simulate_case("S4","feng2023_scheduled_lqr",3)
%   repeat = 0 selects the base run. 1..10 select Table 3 initial states.
arguments
    scenarioID (1,1) string = "S3"
    controller (1,1) string = "proposed_adaptive"
    repeat (1,1) double {mustBeInteger,mustBeNonnegative} = 0
end
root = fileparts(mfilename('fullpath'));
D = load(fullfile(root,'parameters.mat'));
bundle = struct('proposed_model', D.M);
switch scenarioID
    case "S3"
        key = "S3_continuous_height";
    case "S4"
        key = "S4_combined_uncertainty";
    case "A1"
        key = "A1_matched_gain_stress";
    case "A2"
        key = "A2_saturation_stress";
    case "A3"
        key = "A3_barrier_stress";
    otherwise
        error("Expected S3, S4, A1, A2 or A3.");
end
scenario = local_scenario(key,D.p,D.O);
if repeat > 0
    tab = readtable(fullfile(root,'..','metrics','paired_runs.csv'),'TextType','string');
    mask = tab.scenario==scenarioID & tab.trial_id==repeat & tab.controller==controller;
    assert(nnz(mask)==1,"No matching paired run in Table 3.");
    scenario.initial_state = tab{mask,{'p0_m','v0_m_s','theta0_rad','omega0_rad_s'}}.';
end
run = local_simulate(scenario,controller,local_controller_model_name(controller), ...
    bundle,D.p,D.A,D.O);
end

function run = local_simulate( ...
        scenario, controller, model_name, ...
        bundle, p, adaptation, options)
time = 0.0:options.sample_time_s:scenario.duration_s;
sample_count = numel(time);
state = nan(4, sample_count);
state(:, 1) = scenario.initial_state;
input = nan(1, sample_count);
nominal_input = nan(1, sample_count);
adaptive_input = nan(1, sample_count);
height = nan(1, sample_count);
induced_cost = nan(1, sample_count);
weight_norm = nan(1, sample_count);
computation_time = nan(1, sample_count);
lyapunov_value = nan(1, sample_count);
hard_saturation = false(1, sample_count);
unsaturated_input = nan(1, sample_count);
controller_state = local_initial_controller_state( ...
    controller, adaptation);
completed_samples = sample_count;

failure_state = [];
failure_time = NaN;
for sample_index = 1:sample_count
    current_time = time(sample_index);
    current_state = state(:, sample_index);
    try
        [current_input, next_adapter, info] = local_control( ...
            current_time, current_state, controller, model_name, ...
            scenario.environment, bundle, p, adaptation, ...
            controller_state, options);
    catch exception
        if contains(exception.identifier, "PitchOutsideBarrier")
            failure_state = current_state;
            failure_time = current_time;
            completed_samples = sample_index - 1;
            break;
        end
        rethrow(exception);
    end

    input(sample_index) = current_input;
    nominal_input(sample_index) = local_field( ...
        info, "nominal_input_Nm", current_input);
    adaptive_input(sample_index) = local_field( ...
        info, "adaptive_input_Nm", 0.0);
    induced_cost(sample_index) = local_field( ...
        info, "induced_state_cost_learned", NaN);
    lyapunov_value(sample_index) = local_field(info, "V", NaN);
    hard_saturation(sample_index) = logical(local_field( ...
        info, "saturated", false));
    unsaturated_input(sample_index) = local_field( ...
        info, "unsaturated_input_Nm", current_input);
    weight_norm(sample_index) = ...
        local_controller_weight_norm(controller_state);
    computation_time(sample_index) = local_field( ...
        info, "computation_time_s", NaN);
    [~, plant_info] = wheel_legged_dynamics( ...
        current_time, current_state, current_input, ...
        p, scenario.environment);
    height(sample_index) = plant_info.leg_length;
    controller_state = next_adapter;

    if sample_index < sample_count
        state(:, sample_index + 1) = local_true_rk4( ...
            current_time, current_state, current_input, ...
            options.sample_time_s, p, scenario.environment);
        if abs(state(3, sample_index + 1)) ...
                >= 0.995 * options.pitch_limit_rad ...
                || any(~isfinite(state(:, sample_index + 1)))
            failure_state = state(:, sample_index+1);
            failure_time = time(sample_index+1);
            completed_samples = sample_index;
            break;
        end
    end
end

if completed_samples < 1
    error("No valid controller sample. Check the initial condition.");
end
selected = 1:completed_samples;
time = time(selected);
state = state(:, selected);
input = input(selected);
nominal_input = nominal_input(selected);
adaptive_input = adaptive_input(selected);
height = height(selected);
induced_cost = induced_cost(selected);
weight_norm = weight_norm(selected);
computation_time = computation_time(selected);
lyapunov_value = lyapunov_value(selected);
hard_saturation = hard_saturation(selected);
unsaturated_input = unsaturated_input(selected);
pitch_deg = rad2deg(state(3, :));
normalized_state = state ./ options.state_scale;

row = struct();
row.scenario = scenario.name;
row.controller = string(controller);
row.model = string(model_name);
row.completed = completed_samples == sample_count;
row.duration_s = time(end);
row.pitch_rms_deg = sqrt(mean(pitch_deg.^2));
row.pitch_peak_deg = max(abs(pitch_deg));
row.position_rms_m = sqrt(mean(state(1, :).^2));
row.position_peak_m = max(abs(state(1, :)));
row.position_ise_m2s = trapz(time, state(1, :).^2);
row.torque_rms_Nm = sqrt(mean(input.^2));
row.torque_peak_Nm = max(abs(input));
row.control_energy_Nm2s = trapz(time, input.^2);
row.normalized_state_ise = trapz( ...
    time, sum(normalized_state.^2, 1));
row.pitch_safety_margin_deg = ...
    rad2deg(options.pitch_limit_rad) - row.pitch_peak_deg;
row.saturation_fraction = mean( ...
    abs(input) >= 0.999 * adaptation.physical_input_limit_Nm);
row.hard_clip_fraction = mean(hard_saturation);
row.maximum_clipping_gap_Nm = max( ...
    abs(unsaturated_input - input), [], "omitnan");
row.minimum_induced_cost = min( ...
    induced_cost, [], "omitnan");
row.maximum_lyapunov_value = max( ...
    lyapunov_value, [], "omitnan");
valid_V = isfinite(lyapunov_value);
if any(valid_V)
    row.common_set_fraction = mean( ...
        lyapunov_value(valid_V) <= options.common_sublevel_c);
    row.left_common_set = any( ...
        lyapunov_value(valid_V) > options.common_sublevel_c);
else
    row.common_set_fraction = NaN;
    row.left_common_set = false;
end
row.maximum_weight_norm = max(weight_norm);
row.mean_computation_ms = 1.0e3 * mean( ...
    computation_time, "omitnan");
row.maximum_computation_ms = 1.0e3 * max( ...
    computation_time, [], "omitnan");
row.recovery_time_s = local_recovery_time( ...
    time, pitch_deg, scenario.last_disturbance_time_s);

run = struct();
run.scenario = scenario.name;
run.controller = string(controller);
run.model = string(model_name);
run.time_s = time;
run.state = state;
run.input_Nm = input;
run.nominal_input_Nm = nominal_input;
run.adaptive_input_Nm = adaptive_input;
run.height_m = height;
run.induced_state_cost = induced_cost;
run.lyapunov_value = lyapunov_value;
run.hard_saturation = hard_saturation;
run.unsaturated_input_Nm = unsaturated_input;
run.weight_norm = weight_norm;
run.computation_time_s = computation_time;
run.metrics = row;
run.failure_state = failure_state;
run.failure_time_s = failure_time;
if ~row.completed
    % Preserve the prefix but do not label its metrics as full-run metrics.
    run.prefix_metrics = row;
    run.metrics = struct("completed",false,"last_valid_s",time(end));
end
end

function [input, next_adapter, info] = local_control( ...
        time, state, controller, model_name, env, bundle, p, ...
        adaptation, adapter_state, options)
controller_options = local_comparison_controller_options( ...
    options, adaptation.physical_input_limit_Nm);
switch string(controller)
    case "proposed_adaptive"
        timer = tic;
        barrier_weight = local_field( ...
            env, "controller_pitch_barrier_weight", ...
            options.pitch_barrier_weight);
        adaptive_options = struct( ...
            "Q", options.Q, "R", options.R, ...
            "pitch_limit_rad", options.pitch_limit_rad, ...
            "pitch_barrier_weight", ...
            barrier_weight, ...
            "pitch_barrier_rate_weight_s", ...
            options.pitch_barrier_rate_weight_s, ...
            "require_pitch_barrier", true);
        [input, next_adapter, info] = ...
            adaptive_pinn_ioc_controller( ...
            time, state, p, env, bundle.proposed_model, ...
            adapter_state, options.sample_time_s, ...
            adaptation, adaptive_options);
        info.computation_time_s = toc(timer);

    case "proposed_no_barrier"
        timer = tic;
        adaptive_options = struct( ...
            "Q", options.Q, "R", options.R, ...
            "pitch_limit_rad", options.pitch_limit_rad, ...
            "pitch_barrier_weight", 0.0, ...
            "pitch_barrier_rate_weight_s", ...
            options.pitch_barrier_rate_weight_s, ...
            "require_pitch_barrier", false);
        [input, next_adapter, info] = ...
            adaptive_pinn_ioc_controller( ...
            time, state, p, env, bundle.proposed_model, ...
            adapter_state, options.sample_time_s, ...
            adaptation, adaptive_options);
        info.computation_time_s = toc(timer);

    case "feng2023_scheduled_lqr"
        timer = tic;
        baseline_options = struct( ...
            "Q", options.Q, "R", options.R, ...
            "input_limit_Nm", adaptation.physical_input_limit_Nm);
        [input, info] = feng2023_scheduled_lqr_controller( ...
            time, state, p, env, baseline_options);
        info.computation_time_s = toc(timer);
        next_adapter = adapter_state;

    case "yu2023_mpc"
        baseline_options = struct( ...
            "Q", options.Q, "R", options.R, ...
            "pitch_limit_rad", options.pitch_limit_rad, ...
            "input_limit_Nm", adaptation.physical_input_limit_Nm);
        [input, next_adapter, info] = yu2023_mpc_controller( ...
            time, state, p, env, adapter_state, baseline_options);

    case "sereshki2024_adaptive_optimal"
        timer = tic;
        baseline_options = struct( ...
            "Q", options.Q, "R", options.R, ...
            "state_scale", options.state_scale, ...
            "input_limit_Nm", adaptation.physical_input_limit_Nm);
        [input, next_adapter, info] = sereshki2024_controller( ...
            time, state, p, env, adapter_state, ...
            options.sample_time_s, baseline_options);
        info.computation_time_s = toc(timer);

    case "proposed_no_adaptation"
        timer = tic;
        controller_options.nominal_input_limit_Nm = ...
            adaptation.nominal_input_limit_Nm;
        [input, info] = comparison_ioc_controller( ...
            time, state, p, env, bundle, ...
            "proposed_structured_pinn", "bounded", ...
            controller_options);
        next_adapter = adapter_state;
        info.computation_time_s = toc(timer);

    case "quadratic_ioc_clipped"
        timer = tic;
        controller_options.nominal_input_limit_Nm = ...
            adaptation.physical_input_limit_Nm;
        [input, info] = comparison_ioc_controller( ...
            time, state, p, env, bundle, ...
            "proposed_structured_pinn", ...
            "quadratic_clipped", controller_options);
        next_adapter = adapter_state;
        info.computation_time_s = toc(timer);

    otherwise
        error("run_comparison_experiments:UnknownController", ...
            "Unknown controller '%s'.", controller);
end
end

function controller_options = ...
        local_comparison_controller_options( ...
        options, physical_input_limit)
controller_options = struct();
controller_options.Q = options.Q;
controller_options.R = options.R;
controller_options.pitch_limit_rad = options.pitch_limit_rad;
controller_options.pitch_barrier_weight = ...
    options.pitch_barrier_weight;
controller_options.pitch_barrier_rate_weight_s = ...
    options.pitch_barrier_rate_weight_s;
controller_options.require_pitch_barrier = true;
controller_options.physical_input_limit_Nm = ...
    physical_input_limit;
controller_options.nominal_input_limit_Nm = ...
    physical_input_limit;
end

function scenario = local_scenario(name, p, options)
name = string(name);
scenario = struct();
scenario.name = name;
scenario.duration_s = 6.0;
scenario.initial_state = [0.04; 0.0; deg2rad(6.0); 0.0];
scenario.last_disturbance_time_s = 0.0;
scenario.environment = local_base_environment(p.nominal_height);

switch name
    case "S3_continuous_height"
        scenario.duration_s = 10.0;
        scenario.initial_state = [0.04; 0.0; deg2rad(7.0); 0.0];
        scenario.environment.height_profile = @(time) ...
            local_sinusoidal_height(time, p, 0.06);
        scenario.environment.body_mass_scale_profile = 1.12;
        scenario.environment.body_inertia_scale_profile = 1.08;
        scenario.environment.body_damping_scale_profile = 0.90;
        scenario.environment.actuator_gain_profile = 0.86;
        scenario.environment.additional_coulomb_profile = 0.48;
        scenario.environment.torque_disturbance_profile = @(time) ...
            2.2 * double(time >= 2.25 && time < 2.43) ...
            + 0.30 * sin(2.0 * pi * 0.55 * time);
        scenario.last_disturbance_time_s = 2.43;

    case "S4_combined_uncertainty"
        scenario.duration_s = 10.0;
        scenario.initial_state = [0.02; 0.0; deg2rad(5.0); 0.0];
        scenario.environment.slope_profile = @(time) ...
            local_smooth_change(time, 1.5, 3.0, 0.0, deg2rad(5.0));
        scenario.environment.friction_scale_profile = @(time) ...
            local_smooth_change(time, 3.5, 4.5, 1.0, 2.0);
        scenario.environment.additional_coulomb_profile = @(time) ...
            local_smooth_change(time, 3.5, 4.5, 0.0, 0.8);
        scenario.environment.actuator_gain_profile = @(time) ...
            local_smooth_change(time, 3.5, 4.5, 1.0, 0.82);
        scenario.environment.body_mass_scale_profile = 1.10;
        scenario.environment.body_inertia_scale_profile = 1.08;
        scenario.environment.force_disturbance_profile = @(time) ...
            42.0 * double(time >= 6.0 && time < 6.15);
        scenario.last_disturbance_time_s = 6.15;

    case "A1_matched_gain_stress"
        scenario.duration_s = options.A1_duration_s;
        scenario.initial_state = [ ...
            0.04; 0.0; deg2rad(7.0); 0.0];
        scenario.environment.height_profile = @(time) ...
            local_sinusoidal_height(time, p, 0.06);
        scenario.environment.body_mass_scale_profile = 1.12;
        scenario.environment.body_inertia_scale_profile = 1.08;
        scenario.environment.body_damping_scale_profile = 0.90;
        scenario.environment.actuator_gain_profile = @(time) ...
            local_smooth_change( ...
            time, 1.5, 2.5, 1.0, options.A1_final_actuator_gain);
        scenario.environment.torque_disturbance_profile = @(time) ...
            options.A1_disturbance_torque_Nm * double( ...
            time >= 3.5 && time < scenario.duration_s);
        scenario.last_disturbance_time_s = scenario.duration_s;

    case "A2_saturation_stress"
        scenario.duration_s = 6.0;
        scenario.initial_state = [ ...
            0.0; 0.0; deg2rad(options.A2_initial_pitch_deg); ...
            options.A2_initial_pitch_rate_rad_s];
        scenario.environment.height_profile = [ ...
            p.maximum_height; 0.0; 0.0];
        scenario.environment.force_disturbance_profile = @(time) ...
            options.A2_push_force_N * double( ...
            time >= 1.8 && time < 1.95);
        scenario.last_disturbance_time_s = 1.95;

    case "A3_barrier_stress"
        scenario.duration_s = 5.0;
        scenario.initial_state = [ ...
            0.0; 0.0; deg2rad(options.A3_initial_pitch_deg); ...
            options.A3_initial_pitch_rate_rad_s];
        scenario.environment.height_profile = [ ...
            p.maximum_height; 0.0; 0.0];
        scenario.environment.controller_pitch_barrier_weight = ...
            options.A3_barrier_weight;
        scenario.environment.torque_disturbance_profile = @(time) ...
            options.A3_push_torque_Nm * double( ...
            time >= options.A3_push_start_s ...
            && time < options.A3_push_start_s ...
            + options.A3_push_duration_s);
        scenario.last_disturbance_time_s = ...
            options.A3_push_start_s + options.A3_push_duration_s;

    otherwise
        error("run_comparison_experiments:UnknownScenario", ...
            "Unknown scenario '%s'.", name);
end
end

function env = local_base_environment(height)
env = struct();
env.height_profile = [height; 0.0; 0.0];
env.slope_profile = 0.0;
env.force_disturbance_profile = 0.0;
env.torque_disturbance_profile = 0.0;
env.friction_scale_profile = 1.0;
env.additional_coulomb_profile = 0.0;
env.actuator_gain_profile = 1.0;
env.body_mass_scale_profile = 1.0;
env.body_inertia_scale_profile = 1.0;
env.body_damping_scale_profile = 1.0;
end

function profile = local_sinusoidal_height(time, p, peak_rate)
midpoint = p.nominal_height;
amplitude = 0.35 * ...
    (p.maximum_height - p.minimum_operating_height);
frequency = peak_rate / max(2.0 * pi * amplitude, eps);
phase = 2.0 * pi * frequency * time;
profile = [ ...
    midpoint + amplitude * sin(phase); ...
    peak_rate * cos(phase); ...
    -amplitude * (2.0 * pi * frequency)^2 * sin(phase)];
end

function value = local_smooth_change( ...
        time, start_time, end_time, start_value, end_value)
if time <= start_time
    value = start_value;
elseif time >= end_time
    value = end_value;
else
    duration = end_time - start_time;
    normalized_time = (time - start_time) / duration;
    shape = 10.0 * normalized_time^3 ...
        - 15.0 * normalized_time^4 ...
        + 6.0 * normalized_time^5;
    value = start_value + (end_value - start_value) * shape;
end
end

function next_state = local_true_rk4( ...
        time, state, input, dt, p, env)
rhs = @(evaluation_time, evaluation_state) ...
    wheel_legged_dynamics( ...
    evaluation_time, evaluation_state, input, p, env);
k1 = rhs(time, state);
k2 = rhs(time + 0.5 * dt, state + 0.5 * dt * k1);
k3 = rhs(time + 0.5 * dt, state + 0.5 * dt * k2);
k4 = rhs(time + dt, state + dt * k3);
next_state = state + dt * ...
    (k1 + 2.0 * k2 + 2.0 * k3 + k4) / 6.0;
end

function value = local_field(structure, name, default)
if isfield(structure, name)
    value = structure.(name);
else
    value = default;
end
end

function recovery_time = local_recovery_time( ...
        time, pitch_deg, last_disturbance_time)
eligible = find(time >= last_disturbance_time);
recovery_time = NaN;
for index = reshape(eligible, 1, [])
    if all(abs(pitch_deg(index:end)) <= 1.0)
        recovery_time = time(index) - last_disturbance_time;
        return;
    end
end
end

function value = local_controller_weight_norm(controller_state)
if isfield(controller_state, "weights")
    value = norm(controller_state.weights);
elseif isfield(controller_state, "W") && isfield(controller_state, "V")
    value = hypot(norm(controller_state.W, "fro"), ...
        norm(controller_state.V, "fro"));
else
    value = NaN;
end
end

function controller_state = ...
        local_initial_controller_state(controller, adaptation)
switch string(controller)
    case {"proposed_adaptive", "proposed_no_barrier", ...
            "proposed_no_adaptation", ...
            "quadratic_ioc_clipped", "model_bridge"}
        controller_state = struct( ...
            "weights", adaptation.initial_weights);
    otherwise
        controller_state = struct();
end
end

function model_name = local_controller_model_name(controller)
switch string(controller)
    case "feng2023_scheduled_lqr"
        model_name = "ten_point_linear_schedule";
    case "yu2023_mpc"
        model_name = "online_linear_prediction_model";
    case "sereshki2024_adaptive_optimal"
        model_name = "online_nn_drift_known_input_channel";
    otherwise
        model_name = "proposed_structured_pinn";
end
end

