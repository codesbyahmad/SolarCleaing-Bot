"""
SolarCleaner v2.2 — Hard Speed Ceiling & Live Slider-Change Verification Suite
Tests user autoSpeedPct = 35%, 45%, 55% and mid-lane slider change (55% -> 35% -> 45%).
Asserts:
  1. Executed forward/shift/back PWM <= user_fwd_pwm_cap on EVERY steady auto tick (0 violations).
  2. Executed turn PWM <= user_turn_pwm_cap on EVERY turn tick (0 violations).
  3. At 35% (raw 89 < 90), runs at minimum moving PWM (90) and raises speed_floor_warn in /status.
  4. Mid-lane slider change ramps smoothly via S-curve with zero abrupt PWM step jump.
  5. Zero falls and full lane-step progress across all tested speeds.
"""
import ctypes
import json
import os
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.join(os.path.dirname(TESTS_DIR), "simulation")
if SIM_DIR not in sys.path:
    sys.path.insert(0, SIM_DIR)

from benchmark_sim import PanelWorld, run_physics_sim
from core_wrapper import LIB, MODE_AUTO, PHASE_FWD, PHASE_TURN1, PHASE_TURN2


def expected_cap(pct: int):
    warn = ctypes.c_uint8(0)
    cap = int(LIB.sc_pct_to_pwm_v22(int(pct), ctypes.byref(warn)))
    return cap, bool(warn.value)


def run_speed_ceiling_suite():
    w = PanelWorld(tilt_deg=22.0, mu=0.80, drop_m=0.090, left_mount="vertical")
    results = {}

    for sp in (35, 45, 55):
        cap_exp, warn_exp = expected_cap(sp)
        res = run_physics_sim(
            variant="v2.2_full",
            world=w,
            seed=700 + sp,
            glitch_dropout=0.04,
            glitch_spike=0.02,
            max_time=240.0,
            speed_pct=sp,
        )
        passed = (
            (not res["fell_off"])
            and (res["bad_stiction"] == 0)
            and (res["speed_cap_violations"] == 0)
            and (res["max_exec_fwd_pwm"] <= cap_exp)
            and (res["max_exec_turn_pwm"] <= res["user_turn_pwm_cap"])
            and (res["speed_floor_warn"] == warn_exp)
            and (res["lane_count"] >= 6)
        )
        results[f"Speed_{sp}pct"] = {
            "user_speed_pct": sp,
            "expected_fwd_cap_pwm": cap_exp,
            "max_exec_fwd_pwm": res["max_exec_fwd_pwm"],
            "user_turn_cap_pwm": res["user_turn_pwm_cap"],
            "max_exec_turn_pwm": res["max_exec_turn_pwm"],
            "speed_cap_violations": res["speed_cap_violations"],
            "speed_floor_warn": res["speed_floor_warn"],
            "expected_floor_warn": warn_exp,
            "lane_count": res["lane_count"],
            "lane_spacing_mm": res["lane_spacing_mm"],
            "lane_heading_err_deg": res["lane_heading_err_deg"],
            "backoff_clearance_cm": res["backoff_clearance_cm"],
            "duration_s": res["duration_s"],
            "coverage_pct": res["coverage_pct"],
            "fell_off": res["fell_off"],
            "passed": passed,
        }
        print(
            f"[SPEED {sp:2d}%] max_fwd={res['max_exec_fwd_pwm']:3d}/{cap_exp:3d} (viol={res['speed_cap_violations']}) "
            f"| warn={res['speed_floor_warn']} (exp={warn_exp}) | lanes={res['lane_count']} "
            f"| step={res['lane_spacing_mm']:.1f}mm | hdg={res['lane_heading_err_deg']:.2f}° "
            f"| back={res['backoff_clearance_cm']:.1f}cm | falls={int(res['fell_off'])} "
            f"| {'PASS' if passed else 'FAIL'}",
            flush=True,
        )

    # Test 4: Live mid-lane slider change 55% -> 35% at t=3.8 s, then 35% -> 45% at t=7.0 s
    changed_to_35 = {"done": False, "t": None}
    changed_to_45 = {"done": False, "t": None}

    def ev_slider(t, now_ms, x, y, ang, core, diag, inp):
        if (not changed_to_35["done"]) and t >= 3.8 and diag.mode == MODE_AUTO and diag.phase == PHASE_FWD:
            core.set_speed_pct(35)
            changed_to_35["done"] = True
            changed_to_35["t"] = t
        elif changed_to_35["done"] and (not changed_to_45["done"]) and t >= 7.0:
            core.set_speed_pct(45)
            changed_to_45["done"] = True
            changed_to_45["t"] = t

    res_sl = run_physics_sim(
        variant="v2.2_full",
        world=w,
        seed=799,
        glitch_dropout=0.0,
        glitch_spike=0.0,
        max_time=12.0,
        speed_pct=55,
        event_fn=ev_slider,
        record_kinematics=True,
    )
    # Inspect PWM jump smoothness right around both slider transitions
    kl = res_sl["kin_log"] or []
    max_step_jump_down = 0
    max_step_jump_up = 0
    settled_at_35_ok = False
    settled_at_45_ok = False
    for i in range(1, len(kl)):
        t_k = kl[i]["t"]
        dpwm = abs(kl[i]["pwm_l"] - kl[i - 1]["pwm_l"])
        if changed_to_35["t"] and changed_to_35["t"] <= t_k <= changed_to_35["t"] + 0.50:
            if kl[i]["brake"] == 0 and kl[i - 1]["brake"] == 0:
                max_step_jump_down = max(max_step_jump_down, dpwm)
        if changed_to_35["t"] and changed_to_35["t"] + 0.35 <= t_k <= 6.8:
            if kl[i]["pwm_l"] <= 90:
                settled_at_35_ok = True
        if changed_to_45["t"] and changed_to_45["t"] <= t_k <= changed_to_45["t"] + 0.50:
            if kl[i]["brake"] == 0 and kl[i - 1]["brake"] == 0:
                max_step_jump_up = max(max_step_jump_up, dpwm)
        if changed_to_45["t"] and changed_to_45["t"] + 0.35 <= t_k <= 10.0:
            if 90 <= kl[i]["pwm_l"] <= 115:
                settled_at_45_ok = True

    sl_pass = (
        (not res_sl["fell_off"])
        and changed_to_35["done"]
        and changed_to_45["done"]
        and (res_sl["bad_stiction"] == 0)
        and (res_sl["speed_cap_violations"] == 0)
        and (max_step_jump_down <= 25)
        and (max_step_jump_up <= 25)
        and settled_at_35_ok
        and settled_at_45_ok
    )
    results["MidLane_SliderChange_55_35_45"] = {
        "changed_to_35": changed_to_35["done"],
        "changed_to_45": changed_to_45["done"],
        "max_step_jump_down_pwm": int(max_step_jump_down),
        "max_step_jump_up_pwm": int(max_step_jump_up),
        "settled_at_35_ok": settled_at_35_ok,
        "settled_at_45_ok": settled_at_45_ok,
        "speed_cap_violations": res_sl["speed_cap_violations"],
        "fell_off": res_sl["fell_off"],
        "passed": sl_pass,
    }
    print(
        f"[SLIDER 55->35->45] jump_dn={max_step_jump_down} PWM, jump_up={max_step_jump_up} PWM, "
        f"set35={settled_at_35_ok}, set45={settled_at_45_ok}, viol={res_sl['speed_cap_violations']} "
        f"| {'PASS' if sl_pass else 'FAIL'}",
        flush=True,
    )

    all_passed = all(v["passed"] for v in results.values())
    total_violations = sum(v["speed_cap_violations"] for v in results.values())
    return {
        "scenarios": results,
        "all_passed": all_passed,
        "total_speed_cap_violations": int(total_violations),
    }


if __name__ == "__main__":
    summary = run_speed_ceiling_suite()
    print(json.dumps(summary, indent=2))
    if not summary["all_passed"]:
        sys.exit(1)
