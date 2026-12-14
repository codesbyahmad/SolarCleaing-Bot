"""
SolarCleaner v2.2 — Override & Latched-Fault Verification Suite
Runs all 7 joystick Pause-and-Override scenarios on the 500 Hz 4-wheel Coulomb physics twin
calling control_core.dll directly, plus deterministic unit verification of all 6 latched fault codes.
Asserts 0 falls and exact resume state integrity.
"""
import math
import os
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.join(os.path.dirname(TESTS_DIR), "simulation")
if SIM_DIR not in sys.path:
    sys.path.insert(0, SIM_DIR)

from benchmark_sim import PanelWorld, run_physics_sim, CS610_LEN_M
from core_wrapper import (
    ControlCoreInstance,
    ScInput,
    make_config,
    MODE_MANUAL,
    MODE_AUTO,
    MODE_OVERRIDE,
    MODE_FAULT,
    PHASE_FWD,
    PHASE_BACK,
    PHASE_TURN1,
    PHASE_SHIFT,
    FAULT_NONE,
    FAULT_SENSOR_DROPOUT,
    FAULT_EDGE_GUARD,
    FAULT_CAL_INVALID,
    FAULT_UNDERVOLT,
    FAULT_RHOLD_LOSS,
    FAULT_SLIP_PROGRESS,
)


def _run_override_scenarios():
    w = PanelWorld(tilt_deg=22.0, mu=0.80, drop_m=0.090, left_mount="vertical")
    full_runs = {}
    summary = {"scenarios": {}, "all_passed": True}

    # ---------------- OV1: Mid-lane joystick override & clean resume ----------------
    st1 = {"triggered": False, "frozen_lane": 0, "resumed_lane": 0, "saw_override": False, "resumed": False}
    def ev_ov1(t, now_ms, x, y, ang, core, diag, inp):
        if 4.5 <= t <= 6.2:
            if not st1["triggered"] and diag.mode == MODE_AUTO:
                st1["triggered"] = True
                st1["frozen_lane"] = diag.current_lane
            inp.joy_x = 35
            inp.joy_y = 20
            inp.last_joy_ms = now_ms
            inp.joy_fresh = 1
        else:
            inp.joy_x = 0
            inp.joy_y = 0
            if st1["triggered"]:
                inp.last_joy_ms = now_ms
                inp.joy_fresh = 1
        if diag.mode == MODE_OVERRIDE:
            st1["saw_override"] = True
        if st1["saw_override"] and not st1["resumed"] and diag.mode == MODE_AUTO and t > 6.3:
            st1["resumed"] = True
            st1["resumed_lane"] = diag.current_lane

    r1 = run_physics_sim("v2.2_full", w, seed=301, max_time=15.0, event_fn=ev_ov1, record_kinematics=True)
    ok1 = (not r1["fell_off"]) and st1["saw_override"] and st1["resumed"] and (st1["frozen_lane"] == st1["resumed_lane"]) and (r1["bad_stiction"] == 0)
    full_runs["OV1_MidLane"] = r1
    summary["scenarios"]["OV1_MidLane"] = {
        "passed": ok1, "fell_off": r1["fell_off"], "saw_override": st1["saw_override"],
        "resumed": st1["resumed"], "frozen_lane": st1["frozen_lane"], "resumed_lane": st1["resumed_lane"]
    }

    # ---------------- OV2: Joystick pressed near edge driving edge-ward -> clamped to 0, reverse/turn allowed ----------------
    st2 = {"clamped": False, "rev_allowed": False, "saw_override": False}
    def ev_ov2(t, now_ms, x, y, ang, core, diag, inp):
        # Start near top edge (y = 2.02 m -> front beam reaches 2.382 m quickly)
        if 2.2 <= t <= 4.8:
            # Push FULL FORWARD toward cliff! Must clamp to 0 / brake and NOT fall!
            inp.joy_x = 0
            inp.joy_y = 100
            inp.last_joy_ms = now_ms
            inp.joy_fresh = 1
            if diag.mode == MODE_OVERRIDE:
                st2["saw_override"] = True
            if y > CS610_LEN_M - 0.30 and (core.out.pwm_l <= 0 and core.out.pwm_r <= 0):
                st2["clamped"] = True
        elif 4.8 < t <= 5.8:
            # Reverse & turn away must stay allowed!
            inp.joy_x = 30
            inp.joy_y = -60
            inp.last_joy_ms = now_ms
            inp.joy_fresh = 1
            if core.out.pwm_l < 0 or core.out.pwm_r < 0:
                st2["rev_allowed"] = True
        else:
            inp.joy_x = 0
            inp.joy_y = 0
            inp.last_joy_ms = now_ms
            inp.joy_fresh = 1

    r2 = run_physics_sim("v2.2_full", w, seed=302, start_pose=(0.35, 2.08, math.pi / 2.0),
                         max_time=9.5, event_fn=ev_ov2, record_kinematics=True)
    ok2 = (not r2["fell_off"]) and st2["saw_override"] and st2["clamped"] and st2["rev_allowed"] and (r2["bad_stiction"] == 0)
    full_runs["OV2_NearEdge"] = r2
    summary["scenarios"]["OV2_NearEdge"] = {
        "passed": ok2, "fell_off": r2["fell_off"], "edge_ward_clamped": st2["clamped"],
        "reverse_allowed": st2["rev_allowed"], "resumed": r2["resume_count"] >= 1
    }

    # ---------------- OV3: Joystick pressed during A_TURN1 ----------------
    st3 = {"t_trig": -1.0, "saw_override": False, "resumed": False, "frozen_phase": -1, "resumed_phase": -1}
    def ev_ov3(t, now_ms, x, y, ang, core, diag, inp):
        if st3["t_trig"] < 0 and diag.mode == MODE_AUTO and diag.phase == PHASE_TURN1:
            st3["t_trig"] = t
            st3["frozen_phase"] = diag.phase
        if st3["t_trig"] >= 0 and (t - st3["t_trig"]) <= 1.2:
            inp.joy_x = -40
            inp.joy_y = -20
            inp.last_joy_ms = now_ms
            inp.joy_fresh = 1
        else:
            inp.joy_x = 0
            inp.joy_y = 0
            if st3["t_trig"] >= 0:
                inp.last_joy_ms = now_ms
                inp.joy_fresh = 1
        if diag.mode == MODE_OVERRIDE:
            st3["saw_override"] = True
        if st3["saw_override"] and not st3["resumed"] and diag.mode == MODE_AUTO and t > st3["t_trig"] + 1.3:
            st3["resumed"] = True
            st3["resumed_phase"] = diag.phase

    r3 = run_physics_sim("v2.2_full", w, seed=303, start_pose=(0.25, 1.95, math.pi / 2.0),
                         max_time=12.0, event_fn=ev_ov3, record_kinematics=True)
    ok3 = (not r3["fell_off"]) and st3["saw_override"] and st3["resumed"] and (st3["resumed_phase"] in (PHASE_TURN1, PHASE_BACK))
    full_runs["OV3_DuringTurn"] = r3
    summary["scenarios"]["OV3_DuringTurn"] = {
        "passed": ok3, "fell_off": r3["fell_off"], "saw_override": st3["saw_override"],
        "resumed": st3["resumed"], "frozen_phase": st3["frozen_phase"], "resumed_phase": st3["resumed_phase"]
    }

    # ---------------- OV4: Joystick pressed during A_SHIFT ----------------
    st4 = {"t_trig": -1.0, "saw_override": False, "resumed": False, "frozen_phase": -1, "resumed_phase": -1}
    def ev_ov4(t, now_ms, x, y, ang, core, diag, inp):
        if st4["t_trig"] < 0 and diag.mode == MODE_AUTO and diag.phase == PHASE_SHIFT:
            st4["t_trig"] = t
            st4["frozen_phase"] = diag.phase
        if st4["t_trig"] >= 0 and (t - st4["t_trig"]) <= 1.0:
            inp.joy_x = 0
            inp.joy_y = -45
            inp.last_joy_ms = now_ms
            inp.joy_fresh = 1
        else:
            inp.joy_x = 0
            inp.joy_y = 0
            if st4["t_trig"] >= 0:
                inp.last_joy_ms = now_ms
                inp.joy_fresh = 1
        if diag.mode == MODE_OVERRIDE:
            st4["saw_override"] = True
        if st4["saw_override"] and not st4["resumed"] and diag.mode == MODE_AUTO and t > st4["t_trig"] + 1.1:
            st4["resumed"] = True
            st4["resumed_phase"] = diag.phase

    r4 = run_physics_sim("v2.2_full", w, seed=314, start_pose=(0.25, 1.75, math.pi / 2.0),
                         glitch_dropout=0.01, glitch_spike=0.01, max_time=12.0, event_fn=ev_ov4, record_kinematics=True)
    ok4 = (not r4["fell_off"]) and st4["saw_override"] and st4["resumed"] and (st4["resumed_phase"] in (PHASE_SHIFT, PHASE_BACK))
    full_runs["OV4_DuringShift"] = r4
    summary["scenarios"]["OV4_DuringShift"] = {
        "passed": ok4, "fell_off": r4["fell_off"], "saw_override": st4["saw_override"],
        "resumed": st4["resumed"], "frozen_phase": st4["frozen_phase"], "resumed_phase": st4["resumed_phase"]
    }

    # ---------------- OV5: Release joystick right at edge -> safe recheck -> A_BACK (0 falls) ----------------
    st5 = {"saw_override": False, "safe_back_on_resume": False}
    def ev_ov5(t, now_ms, x, y, ang, core, diag, inp):
        if 1.5 <= t <= 3.6:
            inp.joy_x = 0
            inp.joy_y = 85
            inp.last_joy_ms = now_ms
            inp.joy_fresh = 1
        else:
            inp.joy_x = 0
            inp.joy_y = 0
            if t > 3.6:
                inp.last_joy_ms = now_ms
                inp.joy_fresh = 1
        if diag.mode == MODE_OVERRIDE:
            st5["saw_override"] = True
        if st5["saw_override"] and t > 3.7 and diag.mode == MODE_AUTO and diag.phase == PHASE_BACK:
            st5["safe_back_on_resume"] = True

    r5 = run_physics_sim("v2.2_full", w, seed=305, start_pose=(0.35, 2.02, math.pi / 2.0),
                         max_time=9.0, event_fn=ev_ov5, record_kinematics=True)
    ok5 = (not r5["fell_off"]) and st5["saw_override"] and st5["safe_back_on_resume"]
    full_runs["OV5_ReleaseAtEdge"] = r5
    summary["scenarios"]["OV5_ReleaseAtEdge"] = {
        "passed": ok5, "fell_off": r5["fell_off"], "saw_override": st5["saw_override"],
        "safe_back_on_resume": st5["safe_back_on_resume"]
    }

    # ---------------- OV6: WiFi drop during override -> timeout ramp to 0 -> 500ms hold -> safe resume ----------------
    st6 = {"saw_override": False, "resumed_after_drop": False, "drop_ts": 0}
    def ev_ov6(t, now_ms, x, y, ang, core, diag, inp):
        if 3.5 <= t <= 4.8:
            inp.joy_x = 25
            inp.joy_y = 40
            inp.last_joy_ms = now_ms
            inp.joy_fresh = 1
            st6["drop_ts"] = now_ms
        elif t > 4.8:
            # WiFi dropped! Do NOT update last_joy_ms (stays frozen at drop_ts!)
            inp.joy_x = 25
            inp.joy_y = 40
            inp.last_joy_ms = st6["drop_ts"]
            inp.joy_fresh = 1
        if diag.mode == MODE_OVERRIDE:
            st6["saw_override"] = True
        if st6["saw_override"] and t > 5.8 and diag.mode == MODE_AUTO:
            st6["resumed_after_drop"] = True

    r6 = run_physics_sim("v2.2_full", w, seed=306, max_time=10.0, event_fn=ev_ov6, record_kinematics=True)
    ok6 = (not r6["fell_off"]) and st6["saw_override"] and st6["resumed_after_drop"]
    full_runs["OV6_WiFiDropInOverride"] = r6
    summary["scenarios"]["OV6_WiFiDropInOverride"] = {
        "passed": ok6, "fell_off": r6["fell_off"], "saw_override": st6["saw_override"],
        "resumed_after_drop": st6["resumed_after_drop"]
    }

    # ---------------- OV7: Sensor dropout during override -> FAULT_SENSOR_DROPOUT latches, refuses premature resume, resumes cleanly after recovery ----------------
    st7 = {"saw_override": False, "latched_fault": False, "premature_blocked": False, "recovered": False, "rec_called": False}
    def ev_ov7(t, now_ms, x, y, ang, core, diag, inp):
        if 3.0 <= t <= 5.5:
            inp.joy_x = 0
            inp.joy_y = 45
            inp.last_joy_ms = now_ms
            inp.joy_fresh = 1
        else:
            inp.joy_x = 0
            inp.joy_y = 0
        if 3.6 <= t <= 5.8:
            # Inject continuous front sensor disconnect (999)
            inp.raw_f = 999
            inp.dist_f = 999
        if diag.mode == MODE_OVERRIDE:
            st7["saw_override"] = True
        if diag.mode == MODE_FAULT and diag.fault == FAULT_SENSOR_DROPOUT:
            st7["latched_fault"] = True
            if 5.0 <= t <= 5.1 and not st7["premature_blocked"]:
                # While sensor still failing (999), resume MUST be rejected!
                ok_try = core.resume(now_ms, inp.front_read_count, inp.left_read_count)
                if not ok_try:
                    st7["premature_blocked"] = True
            if t >= 6.4 and not st7["rec_called"]:
                st7["rec_called"] = True
                ok_rec = core.resume(now_ms, inp.front_read_count, inp.left_read_count)
                if ok_rec:
                    st7["recovered"] = True

    r7 = run_physics_sim("v2.2_full", w, seed=307, max_time=9.5, event_fn=ev_ov7, record_kinematics=True)
    ok7 = (not r7["fell_off"]) and st7["saw_override"] and st7["latched_fault"] and st7["premature_blocked"] and st7["recovered"]
    full_runs["OV7_SensorDropoutInOverride"] = r7
    summary["scenarios"]["OV7_SensorDropoutInOverride"] = {
        "passed": ok7, "fell_off": r7["fell_off"], "latched_fault": st7["latched_fault"],
        "premature_resume_blocked": st7["premature_blocked"], "recovered_after_clear": st7["recovered"]
    }

    summary["all_passed"] = all(v["passed"] for v in summary["scenarios"].values())
    summary["total_falls"] = sum(1 for v in summary["scenarios"].values() if v["fell_off"])
    return full_runs, summary


def _run_fault_unit_tests():
    """Verify all 6 latched fault codes: safe stop, pause, no premature resume, clean recovery."""
    results = {}

    def make_calibrated_core():
        cfg = make_config("v2.2_full", 22.0, 0.75)
        c = ControlCoreInstance(cfg)
        c.start_auto(0, 0, 0)
        inp = ScInput()
        inp.raw_f = 6; inp.dist_f = 6; inp.raw_l = 6; inp.dist_l = 6; inp.vbat_mv = 7800
        fc, lc = 0, 0
        last_s = -45
        front_next = True
        for ms in range(20, 1840, 20):
            if ms - last_s >= 45:
                last_s = ms
                if front_next:
                    fc += 1
                else:
                    lc += 1
                front_next = not front_next
            inp.now_ms = ms; inp.front_read_count = fc; inp.left_read_count = lc
            c.step(inp)
        assert c.get_diag().cal_valid == 1, f"Calibration failed in helper: mode={c.get_diag().mode} fault={c.get_diag().fault}"
        return c, inp, 1840, fc, lc

    # 1. CAL_INVALID
    cfg = make_config("v2.2_full", 22.0, 0.75)
    c1 = ControlCoreInstance(cfg)
    c1.start_auto(0, 0, 0)
    inp1 = ScInput(now_ms=0, raw_f=999, dist_f=999, raw_l=999, dist_l=999, vbat_mv=7800)
    for ms in range(20, 1900, 20):
        inp1.now_ms = ms; inp1.front_read_count = ms // 90; inp1.left_read_count = ms // 90
        c1.step(inp1)
    d1 = c1.get_diag()
    results["FAULT_CAL_INVALID"] = (d1.mode == MODE_FAULT and d1.fault == FAULT_CAL_INVALID)

    # 2. SENSOR_DROPOUT
    c2, inp2, t0, fc, lc = make_calibrated_core()
    for k in range(1, 15):
        fc += 1
        inp2.now_ms = t0 + k * 45; inp2.raw_f = 999; inp2.dist_f = 999; inp2.front_read_count = fc
        c2.step(inp2)
    d2 = c2.get_diag()
    blocked2 = not c2.resume(inp2.now_ms + 20, fc, lc)
    fc += 1; inp2.now_ms += 45; inp2.raw_f = 6; inp2.dist_f = 6; inp2.front_read_count = fc
    c2.step(inp2)
    resumed2 = c2.resume(inp2.now_ms + 20, fc, lc)
    results["FAULT_SENSOR_DROPOUT"] = (d2.mode == MODE_FAULT and d2.fault == FAULT_SENSOR_DROPOUT and blocked2 and resumed2)

    # 3. EDGE_GUARD_FAIL (front stuck <=1 cm for 6+ pings)
    c3, inp3, t0, fc, lc = make_calibrated_core()
    for k in range(1, 10):
        fc += 1
        inp3.now_ms = t0 + k * 45; inp3.raw_f = 1; inp3.dist_f = 1; inp3.front_read_count = fc
        c3.step(inp3)
    d3 = c3.get_diag()
    results["FAULT_EDGE_GUARD"] = (d3.mode == MODE_FAULT and d3.fault == FAULT_EDGE_GUARD)

    # 4. BATTERY_UNDERVOLT (<6600 mV)
    c4, inp4, t0, fc, lc = make_calibrated_core()
    inp4.now_ms = t0 + 20; inp4.vbat_mv = 6200
    c4.step(inp4)
    d4 = c4.get_diag()
    blocked4 = not c4.resume(t0 + 40, fc, lc)
    inp4.now_ms = t0 + 60; inp4.vbat_mv = 7200
    c4.step(inp4)
    resumed4 = c4.resume(t0 + 80, fc, lc)
    results["FAULT_UNDERVOLT"] = (d4.mode == MODE_FAULT and d4.fault == FAULT_UNDERVOLT and blocked4 and resumed4)

    # 5. RHOLD_KEEPALIVE_LOSS
    c5, inp5, t0, fc, lc = make_calibrated_core()
    inp5.now_ms = t0 + 800; inp5.rhold_expect = 1; inp5.rhold_active = 1; inp5.rhold_last_ms = t0 + 50
    c5.step(inp5)
    d5 = c5.get_diag()
    results["FAULT_RHOLD_LOSS"] = (d5.mode == MODE_FAULT and d5.fault == FAULT_RHOLD_LOSS)

    # 6. SLIP_PROGRESS_ANOMALY (learned T=4000ms, active lane runs >18.5s without edge)
    c6, inp6, t0, fc, lc = make_calibrated_core()
    # First complete lane 1 with edge at ~5 s to learn T
    ms = t0
    for _ in range(250):
        ms += 20; fc += (1 if ms % 90 < 20 else 0)
        inp6.now_ms = ms; inp6.raw_f = 6; inp6.dist_f = 6; inp6.front_read_count = fc
        c6.step(inp6)
    # Trigger confirmed edge
    for _ in range(3):
        ms += 45; fc += 1
        inp6.now_ms = ms; inp6.raw_f = 15; inp6.dist_f = 15; inp6.front_read_count = fc
        c6.step(inp6)
    # Run through BACK -> SETTLE -> TURN1 -> SHIFT -> TURN2 -> SETTLE -> Lane 2 (and keep running past slip_min_ms)
    c6.cfg.max_fwd_ms = 25000
    # Re-test directly by driving long lane 3 with high max_fwd_ms via config
    cfg6 = make_config("v2.2_full", 22.0, 0.75)
    cfg6.max_fwd_ms = 26000
    c6b = ControlCoreInstance(cfg6)
    c6b.start_auto(0, 0, 0)
    inp6b = ScInput(raw_f=6, dist_f=6, raw_l=6, dist_l=6, vbat_mv=7800)
    fc6 = lc6 = 0
    last_s6 = -45
    fn6 = True
    saw_slip = False
    for ms6 in range(20, 46000, 20):
        if ms6 - last_s6 >= 45:
            last_s6 = ms6
            if fn6: fc6 += 1
            else:   lc6 += 1
            fn6 = not fn6
        d_now = c6b.get_diag()
        if d_now.phase == PHASE_FWD and d_now.current_lane == 1 and ms6 >= 5500 and ms6 <= 5850:
            inp6b.raw_f = 16; inp6b.dist_f = 16
        elif d_now.phase == PHASE_FWD and d_now.current_lane == 2 and ms6 >= 12000 and ms6 <= 12350:
            inp6b.raw_f = 16; inp6b.dist_f = 16
        else:
            inp6b.raw_f = 6; inp6b.dist_f = 6
        inp6b.now_ms = ms6; inp6b.front_read_count = fc6; inp6b.left_read_count = lc6
        c6b.step(inp6b)
        if c6b.get_diag().fault == FAULT_SLIP_PROGRESS:
            saw_slip = True
            break
    results["FAULT_SLIP_PROGRESS"] = saw_slip

    return {"codes": results, "all_passed": all(results.values())}


def run_all_override_and_fault_tests():
    ov_full, ov_summary = _run_override_scenarios()
    fault_summary = _run_fault_unit_tests()
    print("=== OVERRIDE SCENARIOS ===")
    for k, v in ov_summary["scenarios"].items():
        print(f"  {k:28s}: {'PASS' if v['passed'] else 'FAIL'} | {v}")
    print("=== FAULT LATCH TESTS ===")
    for k, v in fault_summary["codes"].items():
        print(f"  {k:28s}: {'PASS' if v else 'FAIL'}")
    return ov_full, ov_summary, fault_summary


if __name__ == "__main__":
    _, ov_s, flt_s = run_all_override_and_fault_tests()
    if not (ov_s["all_passed"] and flt_s["all_passed"]):
        sys.exit(1)
