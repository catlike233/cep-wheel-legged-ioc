"""Read-only numerical check of the published hardware tables and CSV windows.

Run python check_model.py from the unpacked archive. Python 3 standard library.
This checks the nominal wheel-pair request at each recorded state, with the
logged SD-B75 return weight. Q-H1 and Q-H2 additionally report the induced
state cost. The other nine files report the Lie derivatives. Adaptive compensation,
software pulses, startup, limits, host timing and motor response are downstream
of the checked request. No controller session or hardware access is required.
"""
from bisect import bisect_right
import csv
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent
# Absolute tolerance in the exported units. This allows roundoff in the
# radians/degrees round trip, table interpolation and small matrix operations.
TOLERANCE = 1e-10
# CSV relative to data/, key in controller_variants.json, full window row count.
WINDOWS = (
    ("Q-H1/fixed.csv", "Q-H1", 2935),
    ("Q-H2/variable.csv", "Q-H2", 6363),
    ("H-G3/on_no_pulse.csv", "H-G3 on", 2922),
    ("H-G3/off_no_pulse.csv", "H-G3 off", 2919),
    ("H-G3/on_pulses.csv", "H-G3 on with pulses", 2910),
    ("H-G4/on.csv", "H-G4 on", 5741),
    ("H-G4/off.csv", "H-G4 off", 5771),
    ("H-G5/cycle_4s.csv", "H-G5 4 s", 2889),
    ("H-G5/cycle_3s.csv", "H-G5 3 s", 2915),
    ("H-G6/push_03.csv", "H-G6-03", 4377),
    ("SD-B75/primary.csv", "SD-B75", 7240),
)
OUTPUTS = ("nominal_pair_request_Nm", "lie_f", "lie_g", "induced_state_cost")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_model(filename):
    return json.loads((ROOT / "model" / filename).read_text(encoding="utf-8"))


def interval(nodes, value):
    """Linear interpolation with endpoint clamping."""
    value = min(max(value, nodes[0]), nodes[-1])
    i = min(len(nodes) - 2, bisect_right(nodes, value) - 1)
    return i, (value - nodes[i]) / (nodes[i+1] - nodes[i])


def linear(table, index):
    i, fraction = index
    return table[i] + fraction * (table[i+1] - table[i])


def blend(a, b, fraction):
    return [x + fraction * (y - x) for x, y in zip(a, b)]


def interpolate(table, index):
    i, fraction = index
    return blend(table[i], table[i+1], fraction)


def dot(x, y):
    return sum(a*b for a, b in zip(x, y))


def check_matrix(matrix):
    """Test symmetry and positive definiteness by Cholesky factorization."""
    require(len(matrix) == 16 and all(map(math.isfinite, matrix)), "Invalid 4x4 matrix")
    lower = [[0.0]*4 for i in range(4)]
    for i in range(4):
        for j in range(i+1):
            a = matrix[4*i+j]
            require(abs(a - matrix[4*j+i]) < TOLERANCE, "Asymmetric P")
            residual = a - dot(lower[i][:j], lower[j][:j])
            if i == j:
                require(residual > 0, "P failed positive-definiteness check")
                lower[i][i] = math.sqrt(residual)
            else:
                lower[i][j] = residual / lower[j][j]


def check_tables(core, schedule):
    nodes = core["height_nodes_m"]
    weights = schedule["weight_nodes"]
    require(len(nodes) == 41 and nodes == schedule["height_nodes_m"], "Height grids differ")
    require(len(weights) == 21, "Unexpected weight grid")
    for grid, lo, hi in ((nodes, 0.125, 0.155), (weights, 0, 1)):
        require(grid[0] == lo and grid[-1] == hi and
                all(a < b for a, b in zip(grid, grid[1:])), "Invalid lookup grid")
    mech = core["mechanical_parameterization"]["parameter_table"]
    gains = core["input_channel"]["positive_gain_table"]
    require(len(gains) == len(nodes), "Input-gain count")
    for table, width in ((mech, 5), (core["coefficient_table"], 12), (core["lqr_k_table"], 4)):
        require(len(table) == len(nodes) and all(len(r) == width and
                all(map(math.isfinite, r)) for r in table), "Invalid coefficient table")
    for row, gain in zip(mech, gains):
        require(min(row[:4]) > 0 and row[4] >= 0 and abs(1.5*row[3]-gain) < TOLERANCE,
                "Mechanical parameters or adjusted gain")
    banks = schedule["P_banks"]
    require(len(banks) == len(weights) == len(schedule["R_values"]), "Bank size")
    require(banks[-1] == core["clf_p_table"], "Return and reference tables differ")
    require(all(r == core["control"]["R"] == 12 for r in schedule["R_values"]), "Input cost")
    for table in [core["clf_p_table"]] + banks:
        require(len(table) == len(nodes), "P height count")
        for matrix in table:
            check_matrix(matrix)
    print("Checked 41 reference matrices and 861 SD-B75 matrices.")


def evaluate(core, schedule, row, nominal_limit, use_schedule):
    """Compute the nominal policy from state fields before reading logged outputs."""
    cfg = core["configuration"]
    ctrl = core["control"]
    packet = interval(cfg["command_input_nodes_m"], float(row["packet_height_m"]))
    rho = linear(cfg["command_clearance_nodes_m"], packet)
    idx = interval(core["height_nodes_m"], rho)
    if use_schedule:
        weight = float(row["return_weight"])
        require(0 <= weight <= 1, "Invalid return weight")
        i, alpha = interval(schedule["weight_nodes"], weight)
        banks = schedule["P_banks"]
        matrix = blend(interpolate(banks[i], idx), interpolate(banks[i+1], idx), alpha)
    else:
        matrix = interpolate(core["clf_p_table"], idx)

    v = float(row["velocity_error_m_s"])
    omega = math.radians(float(row["pitch_rate_corrected_deg_s"]))
    raw_angle = math.radians(float(row["pitch_error_deg"]))
    horizon = ctrl["measurement_prediction_horizon_s"]
    angle = raw_angle + horizon*omega
    state = [float(row["position_error_m"]) + horizon*v, v, angle, omega]
    gradient = [2*dot(matrix[j:j+4], state) for j in range(0, 16, 4)]
    # Eq. (21) uses measured attitude in the barrier term.
    rate_weight = ctrl["barrier_rate_weight_s"]
    s = raw_angle + rate_weight*omega
    require(abs(s) < ctrl["pitch_limit_rad"], "Filtered pitch outside barrier")
    derivative = 2*ctrl["barrier_weight"]*s/(ctrl["pitch_limit_rad"]**2-s*s)
    gradient[2] += derivative
    gradient[3] += rate_weight*derivative

    p = core["nominal_parameters"]
    length = rho + p["effective_com_length_offset_m"]
    radius = p["wheel_radius"]
    sm, si, sd, _, friction = interpolate(
        core["mechanical_parameterization"]["parameter_table"], idx)
    mass = sm*p["body_mass"]
    sine, cosine = math.sin(angle), math.cos(angle)
    m11 = mass + 2*p["wheel_mass_each"] + 2*p["wheel_inertia_each"]/radius**2
    m12 = mass*length*cosine
    m22 = si*p["body_inertia"] + mass*length**2
    determinant = m11*m22 - m12*m12
    require(determinant > 0, "Singular or indefinite inertia")

    def solve(x, y):
        return (m22*x-m12*y)/determinant, (m11*y-m12*x)/determinant

    # Solve separately for the drift and the input column of the affine model.
    force = (mass*length*sine*omega**2 - p["wheel_damping"]*v
             - friction*math.tanh(v/p["coulomb_smoothing_velocity"]))
    moment = mass*p["gravity"]*length*sine - sd*p["body_damping"]*omega
    drift_v, drift_omega = solve(force, moment)
    channel = core["input_channel"]
    gain = channel["actuator_polarity"] * linear(channel["positive_gain_table"], idx)
    input_v, input_omega = solve(gain/radius, -gain)

    values = {"v": v, "v|v|": v*abs(v), "theta^3": angle**3, "sin(theta)": sine,
              "omega": omega, "omega|omega|": omega*abs(omega),
              "sin(theta)omega^2": sine*omega**2, "cos(theta)omega^2": cosine*omega**2}
    coefficients = interpolate(core["coefficient_table"], idx)
    drift_v += dot(coefficients[:6], [values[k] for k in core["translation_feature_names"]])
    drift_omega += dot(coefficients[6:], [values[k] for k in core["pitch_feature_names"]])
    lie_f = dot(gradient, [v, drift_v, omega, drift_omega])
    lie_g = gradient[1]*input_v + gradient[3]*input_omega
    eta = lie_g / (2*nominal_limit*ctrl["R"])
    nominal = -nominal_limit * math.tanh(eta)
    # Eq. (26) after cancellation of the nominal control term in the Hamiltonian.
    log_cosh = abs(eta) + math.log1p(math.exp(-2*abs(eta))) - math.log(2)
    cost = -lie_f + 2*nominal_limit**2*ctrl["R"]*log_cosh
    return nominal, lie_f, lie_g, cost


def main():
    core = read_model("hardware_core.json")
    schedule = read_model("sd_b75_schedule.json")
    variants = read_model("controller_variants.json")
    check_tables(core, schedule)
    total = 0
    worst = [0.0]*len(OUTPUTS)
    print("Maximum absolute errors per window. A dash indicates an unrecorded quantity.")
    print("record                    rows     nominal       lie_f       lie_g  state_cost")
    for name, key, expected in WINDOWS:
        variant = variants["records"][key]["variant"]
        limit = variants["budgets"][variant]["nominal_limit"]
        maximum = [0.0]*len(OUTPUTS)
        reported = (0, 3) if key.startswith("Q-H") else (0, 1, 2)
        count = 0
        with (ROOT / "data" / name).open(encoding="utf-8-sig", newline="") as stream:
            for count, row in enumerate(csv.DictReader(stream), 1):
                result = evaluate(core, schedule, row, limit, variant == "sd_b75")
                for j in reported:
                    field = OUTPUTS[j]
                    delta = abs(result[j]-float(row[field]))
                    require(delta <= TOLERANCE,
                            f"{name}, sample {count}, {field}: absolute error {delta}")
                    maximum[j] = max(maximum[j], delta)
                    worst[j] = max(worst[j], delta)
        require(count == expected, f"{name}: expected {expected} rows, found {count}")
        total += count
        print(f"{key:<24} {count:5d}" + "".join(
            f"{v:12.3g}" if j in reported else "-".rjust(12)
            for j, v in enumerate(maximum)))
    print(f"PASS for {total} rows with absolute tolerance {TOLERANCE:g}.")
    print(f"Maximum nominal pair request difference {worst[0]:.4g} N m.")
    print("Checks apply to pre-adaptation requests in the nominal command coordinate.")
    print("They do not verify delivered torque, closed-loop stability or physical safety.")


if __name__ == "__main__":
    main()
