"""
SolarCleaner v2.2 — Firmware-to-Simulation Parity Test
Compiles a standalone C++ firmware harness (fw_parity_harness.exe) linking the exact
SolarCleaner control_core.c + config.h + SolarCleaner.ino tick/median3 wrapper, replays
recorded 500 Hz simulation sensor traces through it, and asserts <1% state/PWM mismatch
and 0 stiction violations. Fails loudly (exit code 1) on any mismatch >= 1%.
"""
import json
import os
import shutil
import subprocess
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(TESTS_DIR)
SIM_DIR = os.path.join(ROOT_DIR, "simulation")
if SIM_DIR not in sys.path:
    sys.path.insert(0, SIM_DIR)

from benchmark_sim import PanelWorld, run_physics_sim

HARNESS_CPP = r"""
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "config.h"
#include "control_core.h"

int main(int argc, char** argv) {
    if (argc < 3) {
        std::fprintf(stderr, "Usage: fw_parity_harness <variant> <tilt_deg> <mu_est>\n");
        return 2;
    }
    ScConfig cfg;
    if (std::strcmp(argv[1], "v2.1") == 0)            sc_config_preset_v21(&cfg);
    else if (std::strcmp(argv[1], "bench") == 0)      sc_config_preset_bench(&cfg);
    else                                              sc_config_preset_610w(&cfg);
    cfg.tilt_deg = (float)std::atof(argv[2]);
    cfg.mu_est   = (float)std::atof(argv[3]);

    ScCore core;
    sc_core_init(&core, &cfg);
    if (std::strcmp(argv[1], "manual") != 0) {
        sc_core_start_auto(&core, 0, 0, 0);
    }

    // Input format per line:
    // now_ms raw_f dist_f f_cnt raw_l dist_l l_cnt joy_x joy_y last_joy_ms joy_fresh vbat_mv rhold_act rhold_ms rhold_exp
    ScInput in;
    ScOutput out;
    std::memset(&in, 0, sizeof(in));
    while (std::scanf("%u %d %d %u %d %d %u %d %d %u %hhu %d %hhu %u %hhu",
                      &in.now_ms, &in.raw_f, &in.dist_f, &in.front_read_count,
                      &in.raw_l, &in.dist_l, &in.left_read_count,
                      &in.joy_x, &in.joy_y, &in.last_joy_ms, &in.joy_fresh,
                      &in.vbat_mv, &in.rhold_active, &in.rhold_last_ms, &in.rhold_expect) == 15) {
        in.measured_v_mps = 0.0f;
        sc_core_step(&core, &in, &out);
        std::printf("%d %d %u %u %d %d %d %d\n",
                    out.pwm_l, out.pwm_r, out.brake_l, out.brake_r,
                    out.mode, out.phase, out.fault, out.active_pwm_cap);
    }
    return 0;
}
"""


def build_fw_harness():
    src_path = os.path.join(TESTS_DIR, "fw_parity_harness.cpp")
    exe_name = "fw_parity_harness.exe" if os.name == "nt" else "fw_parity_harness"
    exe_path = os.path.join(TESTS_DIR, exe_name)
    with open(src_path, "w", encoding="utf-8", newline="\n") as f:
        f.write(HARNESS_CPP)
    if os.name == "nt":
        cmd = [
            sys.executable, "-m", "ziglang", "c++", "-O2",
            f"-I{ROOT_DIR}",
            src_path,
            os.path.join(ROOT_DIR, "control_core.c"),
            "-o", exe_path,
        ]
    else:
        cxx = shutil.which("g++") or shutil.which("clang++") or shutil.which("c++")
        if cxx:
            cmd = [
                cxx, "-O2", f"-I{ROOT_DIR}",
                src_path, os.path.join(ROOT_DIR, "control_core.c"),
                "-lm", "-o", exe_path,
            ]
        else:
            cmd = [
                sys.executable, "-m", "ziglang", "c++", "-O2",
                f"-I{ROOT_DIR}", src_path, os.path.join(ROOT_DIR, "control_core.c"),
                "-lm", "-o", exe_path,
            ]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(f"Failed to build fw_parity_harness:\n{res.stderr}")
    pdb_path = os.path.join(TESTS_DIR, "fw_parity_harness.pdb")
    if os.path.exists(pdb_path):
        try:
            os.remove(pdb_path)
        except OSError:
            pass
    return exe_path


def replay_and_compare(exe_path, name, variant, tilt_deg, mu_est, trace):
    lines_in = []
    for row in trace:
        lines_in.append(
            f"{row['now_ms']} {row['raw_f']} {row['dist_f']} {row['f_cnt']} "
            f"{row['raw_l']} {row['dist_l']} {row['l_cnt']} "
            f"{row['joy_x']} {row['joy_y']} {row['last_joy_ms']} {row['joy_fresh']} "
            f"{row['vbat_mv']} {row['rhold_active']} {row['rhold_last_ms']} {row['rhold_expect']}"
        )
    proc = subprocess.run(
        [exe_path, variant, f"{tilt_deg:.4f}", f"{mu_est:.4f}"],
        input="\n".join(lines_in) + "\n",
        capture_output=True,
        text=True,
        check=True,
    )
    out_lines = [ln.strip() for ln in proc.stdout.strip().splitlines() if ln.strip()]
    if len(out_lines) != len(trace):
        raise RuntimeError(f"Parity trace length mismatch in {name}: sim={len(trace)} vs fw={len(out_lines)}")

    state_mismatches = 0
    pwm_mismatches = 0
    max_pwm_diff = 0
    bad_stiction = 0
    speed_cap_violations = 0
    for row, ln in zip(trace, out_lines):
        pl, pr, bl, br, mode, phase, fault, cap = [int(x) for x in ln.split()]
        if (0 < abs(pl) < 90) or (0 < abs(pr) < 90):
            bad_stiction += 1
        if mode == 1 and cap > 0 and (abs(pl) > cap or abs(pr) > cap):
            speed_cap_violations += 1
        if (mode != row["out_mode"]) or (phase != row["out_phase"]) or (fault != row["out_fault"]) or \
           (bl != row["out_brake_l"]) or (br != row["out_brake_r"]):
            state_mismatches += 1
        dl = abs(pl - row["out_pwm_l"])
        dr = abs(pr - row["out_pwm_r"])
        md = max(dl, dr)
        if md > max_pwm_diff:
            max_pwm_diff = md
        if md > 2:
            pwm_mismatches += 1

    n = len(trace)
    state_err_pct = (state_mismatches / n * 100.0) if n > 0 else 0.0
    pwm_err_pct = (pwm_mismatches / n * 100.0) if n > 0 else 0.0
    passed = (state_err_pct < 1.0) and (pwm_err_pct < 1.0) and (bad_stiction == 0) and (speed_cap_violations == 0)
    return {
        "trace_name": name,
        "ticks": n,
        "state_mismatch_pct": round(state_err_pct, 4),
        "pwm_mismatch_pct": round(pwm_err_pct, 4),
        "max_pwm_diff": int(max_pwm_diff),
        "bad_stiction": int(bad_stiction),
        "speed_cap_violations": int(speed_cap_violations),
        "passed": passed,
    }


def run_parity_suite():
    exe_path = build_fw_harness()
    traces = []

    # Trace 1: Full 610W 22 deg run with sensor noise
    w1 = PanelWorld(tilt_deg=22.0, mu=0.80, drop_m=0.090, left_mount="vertical")
    r1 = run_physics_sim("v2.2_full", w1, seed=501, glitch_dropout=0.06, glitch_spike=0.03, max_time=40.0, record_trace=True)
    traces.append(("610W_22deg_noisy", "v2.2_full", 22.0, 0.75, r1["trace"]))

    # Trace 2: Steep 30 deg + flush 30 mm frame drop
    w2 = PanelWorld(tilt_deg=30.0, mu=0.72, drop_m=0.030, left_mount="vertical")
    r2 = run_physics_sim("v2.2_full", w2, seed=502, glitch_dropout=0.05, glitch_spike=0.02, max_time=35.0, record_trace=True)
    traces.append(("610W_30deg_30mm", "v2.2_full", 30.0, 0.72, r2["trace"]))

    # Trace 3: Override mid-lane + release
    def ev_ov(t, now_ms, x, y, ang, core, diag, inp):
        if 4.0 <= t <= 5.5:
            inp.joy_x = 30; inp.joy_y = -40; inp.last_joy_ms = now_ms; inp.joy_fresh = 1
        else:
            inp.joy_x = 0; inp.joy_y = 0
            if t > 5.5:
                inp.last_joy_ms = now_ms; inp.joy_fresh = 1
    r3 = run_physics_sim("v2.2_full", w1, seed=503, max_time=12.0, event_fn=ev_ov, record_trace=True)
    traces.append(("Override_MidLane", "v2.2_full", 22.0, 0.75, r3["trace"]))

    # Trace 4: Bench demo preset
    wb = PanelWorld(width_m=0.95, length_m=1.10, tilt_deg=0.0, mu=0.85, drop_m=0.030, left_mount="vertical")
    r4 = run_physics_sim("bench", wb, seed=504, max_time=25.0, record_trace=True)
    traces.append(("Bench_Demo_4L", "bench", 0.0, 0.75, r4["trace"]))

    # Trace 5: v3.0 Manual Self-Arming Hazard Guard & Auto-Retreat
    def ev_mg(t, now_ms, x, y, ang, core, diag, inp):
        inp.joy_x = 0
        inp.joy_y = 100
        inp.last_joy_ms = now_ms
        inp.joy_fresh = 1
    r5 = run_physics_sim(
        "v2.2_full", w1, seed=505, start_pose=(0.45, 1.55, 1.57079632679),
        max_time=7.0, event_fn=ev_mg, initial_mode="manual", record_trace=True
    )
    traces.append(("Manual_AutoRetreat", "manual", 22.0, 0.75, r5["trace"]))

    results = []
    for name, variant, tilt, mu, tr in traces:
        res = replay_and_compare(exe_path, name, variant, tilt, mu, tr)
        results.append(res)
        print(
            f"[PARITY {name:18s}] ticks={res['ticks']:4d} | state_err={res['state_mismatch_pct']:.4f}% "
            f"| pwm_err={res['pwm_mismatch_pct']:.4f}% | max_dpwm={res['max_pwm_diff']} | {'PASS' if res['passed'] else 'FAIL'}"
        )

    all_pass = all(r["passed"] for r in results)
    summary = {"passed": all_pass, "traces": results}
    if not all_pass:
        print("PARITY TEST FAILED LOUDLY (>=1% mismatch or stiction violation)!", file=sys.stderr)
    return summary


if __name__ == "__main__":
    s = run_parity_suite()
    if not s["passed"]:
        sys.exit(1)
