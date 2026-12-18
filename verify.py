"""Offline checks for archive integrity, hardware summaries and simulation tables."""
from pathlib import Path
import csv
import hashlib
import math
import statistics

ROOT = Path(__file__).resolve().parent


def check(test, label):
    if not test:
        raise ValueError(label)


def read(path):
    with (ROOT / path).open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def close(a, b, label, tol=1e-10):
    check(math.isclose(float(a), float(b), rel_tol=tol, abs_tol=tol),
          f"{label}: {a} versus {b}")


def check_files():
    entries = (ROOT / "SHA256SUMS").read_text(encoding="ascii").splitlines()
    files = set()
    for entry in entries:
        digest, path = entry.split("  ", 1)
        p = (ROOT / path).resolve()
        check(ROOT in p.parents and p not in files, path)
        check(hashlib.sha256(p.read_bytes()).hexdigest() == digest, path)
        files.add(p)
    print(f"SHA-256 checks passed for {len(files)} files.")


def hardware():
    records = read("hardware_index.csv")
    print("Record                      n     pitch RMS    peak   max wheel command")
    total = 0
    for info in records:
        name = info["file"]
        data = read(name)
        t = [float(r["t_s"]) for r in data]
        check(all(a < b for a, b in zip(t, t[1:])), name)
        check(len(data) == int(info["samples"]), name)
        check(all(math.isfinite(float(v)) for r in data for v in r.values()), name)
        if not name.startswith("data/Q-"):
            check(0 <= t[0] and t[-1] < float(info["window_end_s"]), name)
        e = [float(r["pitch_error_deg"]) for r in data]
        rms = math.sqrt(statistics.mean(x*x for x in e))
        peak = max(map(abs, e))
        w = max(float(r["weight_norm_Nm"]) for r in data)
        u = max(abs(float(r[k])) for r in data for k in ("left_command_Nm","right_command_Nm"))
        for value, key in [(rms,"pitch_rms_deg"),(peak,"pitch_peak_deg"),
                           (u,"peak_host_per_wheel_Nm"),(w,"max_weight_norm_Nm")]:
            close(value, info[key], f"{name}: {key}", 1e-8)
        check(u <= float(info["per_wheel_budget_Nm"]), name)
        if name.startswith("data/Q-"):
            for r in data:
                close(float(r["allocation_per_wheel_Nm"]) * float(r["startup_authority"]),
                      r["left_command_Nm"], "startup allocation")
                check(float(r["fault_code"]) == 0 and float(r["packet_gap"]) == 0, name)
            ref = [float(r["device_left_readback_Nm"]) for r in data]
            close(math.sqrt(statistics.mean(u*u for u in ref)),info["device_rms_Nm"],name,1e-8)
            close(max(map(abs,ref)),info["device_peak_Nm"],name,1e-8)
        print(f"{name[5:]:26} {len(t):5d}     {rms:.4f}    {peak:.4f}    {u:.4f}")
        total += len(t)
    check(len(records) == 11 and total == 46982, "Incomplete hardware index.")
    print(f"{total:,} hardware rows. Pitch in degrees and host commands in nominal N m.")


def simulation():
    base = "simulation/metrics/"
    rows = read(base+"rollout_trials.csv")
    check(len(rows)==168,"Rollout count")
    for r in read(base+"table1.csv"):
        x = [float(t["rollout_nrmse"]) for t in rows if t["model"] == r["model"]]
        check(len(x)==24, r["model"])
        close(statistics.mean(x), r["rollout_nrmse"], r["model"])
    pairs = read(base+"paired_runs.csv")
    check(len(pairs)==80,"Repeat count")
    initial = {}
    for t in pairs:
        key = (t["scenario"], t["trial_id"])
        x0 = tuple(float(t[k]) for k in ("p0_m","v0_m_s","theta0_rad","omega0_rad_s"))
        check(x0 == initial.setdefault(key,x0), f"Unpaired state: {key}")
    for ref in read(base+"table3.csv"):
        group = [r for r in pairs if r["controller"]==ref["controller"]
                 and r["scenario"] == ref["scenario"]]
        check({int(r["trial_id"]) for r in group} == set(range(1,11)), "Pairing")
        for prefix, unit in [("pitch_rms","deg"),("position_rms","m"),("state_ise","s"),
                             ("effort","Nm2s")]:
            x = [float(r[prefix+"_"+unit]) for r in group]
            close(statistics.mean(x),ref[prefix+"_mean_"+unit],prefix)
            close(statistics.stdev(x),ref[prefix+"_sd_"+unit],prefix)
    print("Verified 168 rollout results and 80 paired runs against Tables 1 and 3.")


if __name__ == "__main__":
    check_files()
    hardware()
    simulation()
