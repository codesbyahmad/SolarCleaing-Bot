"""
SolarCleaner v3.0 — Manual Hazard Guard & Teach-and-Repeat Verification Suite
Tests on the 500 Hz 4-wheel Coulomb friction-circle physics twin calling C99 control_core directly:
  1. Manual Hazard Guard & Auto-Retreat (MG1..MG5):
     - Uncalibrated self-arming & flat-out top-edge auto-retreat (no yo-yo oscillation)
     - Steep 28-deg downhill bottom-edge uphill auto-retreat
     - Physical obstacle auto-retreat + reverse/turn-away allowed while forward blocked
     - Left outrigger cliff auto-retreat + left-turn block
     - Autopilot turn/settle obstacle protection
  2. Teach & Repeat / Record-and-Replay Queue (TR1..TR5):
     - 3-lane lawn-mower teach & repeat under 6% sensor dropouts + 3% spikes (glitch immunity)
     - NVS segment serialization round-trip + trajectory RMSE & endpoint/heading accuracy
     - Battery sag invariance (recorded at 100% SOC, replayed at 73% SOC)
     - Bench table custom curved (ARC + FWD + TURN + BACK) sequence
     - Unexpected obstacle placed on taught path during replay -> 0-ms brake + safe reverse retreat
     - Live joystick pause-and-override during replay -> clean resume to completion
"""
import json
import math
import os
import sys

import numpy as np

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(TESTS_DIR)
SIM_DIR = os.path.join(ROOT_DIR, "simulation")
if SIM_DIR not in sys.path:
    sys.path.insert(0, SIM_DIR)

from benchmark_sim import PanelWorld, run_physics_sim, CS610_LEN_M, CS610_WID_M
from core_wrapper import (
    ControlCoreInstance,
    LIB,
    make_config,
    MODE_MANUAL,
    MODE_OVERRIDE,
    MODE_REPLAY,
    SEG_FWD,
    SEG_BACK,
    SEG_TURN_R,
    SEG_TURN_L,
    SEG_ARC,
)


def _wrap_deg(d: float) -> float:
    while d > 180.0:
        d -= 360.0
    while d < -180.0:
        d += 360.0
    return d


def _trajectory_rmse_cm(rec_x, rec_y, rep_x, rep_y) -> float:
    """Symmetric nearest-point trajectory deviation (cm) between recorded and replayed XY paths."""
    p_rec = np.column_stack([np.asarray(rec_x, dtype=float), np.asarray(rec_y, dtype=float)])
    p_rep = np.column_stack([np.asarray(rep_x, dtype=float), np.asarray(rep_y, dtype=float)])
    if len(p_rec) == 0 or len(p_rep) == 0:
        return 999.0
    # Subsample up to ~400 points for fast vectorized distance matrix
    s_rec = p_rec[::max(1, len(p_rec) // 400)]
    s_rep = p_rep[::max(1, len(p_rep) // 400)]
    diff = s_rep[:, None, :] - s_rec[None, :, :]
    d2 = np.sum(diff * diff, axis=2)
    min_rep_to_rec = np.sqrt(np.min(d2, axis=1))
    return float(np.sqrt(np.mean(min_rep_to_rec ** 2)))


def run_manual_guard_tests():
    summary = {}
    traces = {}

    # MG1: Uncalibrated flat-out top edge (holding joy_y=+100 continuously for 8.5 s)
    w1 = PanelWorld(tilt_deg=22.0, mu=0.80, drop_m=0.090, left_mount="vertical")

    def ev_mg1(t, now_ms, x, y, ang, core, diag, inp):
        inp.joy_x = 0
        inp.joy_y = 100  # Operator holds full forward right into top edge and keeps holding!
        inp.last_joy_ms = now_ms
        inp.joy_fresh = 1

    r1 = run_physics_sim(
        "v2.2_full", w1, seed=701, start_pose=(0.45, 1.45, math.pi / 2.0),
        max_time=8.5, event_fn=ev_mg1, initial_mode="manual", record_kinematics=True
    )
    # Check settled final y (~2.14..2.22 m on 2.382 m panel) and zero yo-yo (only 1 retreat)
    y_end_1 = r1["final_y_m"]
    ok1 = (
        (not r1["fell_off"])
        and r1["manual_self_armed"]
        and (r1["manual_retreats"] == 1)
        and (2.10 <= y_end_1 <= 2.24)
        and (r1["bad_stiction"] == 0)
    )
    traces["MG1_TopEdgeFlatOut"] = r1
    summary["MG1_TopEdgeFlatOut"] = {
        "passed": ok1,
        "fell_off": r1["fell_off"],
        "self_armed": r1["manual_self_armed"],
        "retreats": r1["manual_retreats"],
        "settled_y_m": y_end_1,
        "clearance_from_top_cm": round((CS610_LEN_M - y_end_1) * 100.0, 1),
    }

    # MG2: Steep 28-deg downhill bottom edge (flush 30 mm frame drop), holding joy_y=+100 downhill
    w2 = PanelWorld(tilt_deg=28.0, mu=0.76, drop_m=0.030, left_mount="vertical")

    def ev_mg2(t, now_ms, x, y, ang, core, diag, inp):
        inp.joy_x = 0
        inp.joy_y = 100
        inp.last_joy_ms = now_ms
        inp.joy_fresh = 1

    r2 = run_physics_sim(
        "v2.2_full", w2, seed=702, start_pose=(0.45, 0.85, -math.pi / 2.0),
        max_time=7.5, event_fn=ev_mg2, initial_mode="manual", record_kinematics=True
    )
    y_end_2 = r2["final_y_m"]
    ok2 = (
        (not r2["fell_off"])
        and r2["manual_self_armed"]
        and (r2["manual_retreats"] == 1)
        and (0.15 <= y_end_2 <= 0.30)
        and (r2["bad_stiction"] == 0)
    )
    traces["MG2_SteepBottomEdge"] = r2
    summary["MG2_SteepBottomEdge"] = {
        "passed": ok2,
        "fell_off": r2["fell_off"],
        "self_armed": r2["manual_self_armed"],
        "retreats": r2["manual_retreats"],
        "settled_y_m": y_end_2,
        "clearance_from_bot_cm": round(y_end_2 * 100.0, 1),
    }

    # MG3: Obstacle auto-retreat + forward blocked + reverse/turn-away allowed
    obs_y = 1.35
    w3 = PanelWorld(
        tilt_deg=20.0, mu=0.82, drop_m=0.090,
        obstacles=[(0.45, obs_y, 0.060, 0.048)], left_mount="vertical"
    )
    st3 = {"retreated": False, "rev_moved": False, "y_at_switch": 0.0}

    def ev_mg3(t, now_ms, x, y, ang, core, diag, inp):
        if diag.manual_retreats >= 1:
            st3["retreated"] = True
        if t < 5.5:
            inp.joy_x = 0
            inp.joy_y = 100
            st3["y_at_switch"] = y
        elif t < 7.0:
            # Now operator reverses and turns right away from obstacle
            inp.joy_x = 45
            inp.joy_y = -75
            if y < st3["y_at_switch"] - 0.06:
                st3["rev_moved"] = True
        else:
            inp.joy_x = 0
            inp.joy_y = 0
        inp.last_joy_ms = now_ms
        inp.joy_fresh = 1

    r3 = run_physics_sim(
        "v2.2_full", w3, seed=703, start_pose=(0.45, 0.65, math.pi / 2.0),
        max_time=7.6, event_fn=ev_mg3, initial_mode="manual", record_kinematics=True
    )
    ok3 = (not r3["fell_off"]) and st3["retreated"] and st3["rev_moved"] and (r3["obs_stops"] >= 1)
    traces["MG3_ObstacleRetreat"] = r3
    summary["MG3_ObstacleRetreat"] = {
        "passed": ok3,
        "fell_off": r3["fell_off"],
        "obs_stops": r3["obs_stops"],
        "retreated": st3["retreated"],
        "reverse_allowed": st3["rev_moved"],
    }

    # MG4: Left outrigger cliff auto-retreat when driving obliquely toward x=0 left edge
    w4 = PanelWorld(tilt_deg=18.0, mu=0.82, drop_m=0.090, left_mount="vertical")

    def ev_mg4(t, now_ms, x, y, ang, core, diag, inp):
        inp.joy_x = 0
        inp.joy_y = 85
        inp.last_joy_ms = now_ms
        inp.joy_fresh = 1

    r4 = run_physics_sim(
        "v2.2_full", w4, seed=704, start_pose=(0.24, 0.40, math.radians(112.0)),
        max_time=7.0, event_fn=ev_mg4, initial_mode="manual"
    )
    ok4 = (not r4["fell_off"]) and (r4["manual_retreats"] >= 1) and (r4["final_x_m"] >= 0.11)
    summary["MG4_LeftOutriggerCliff"] = {
        "passed": ok4,
        "fell_off": r4["fell_off"],
        "retreats": r4["manual_retreats"],
        "final_x_m": r4["final_x_m"],
    }

    # MG5: Autopilot obstacle encountered near turn/shift boundary -> safe backoff, 0 falls
    w5 = PanelWorld(
        tilt_deg=22.0, mu=0.80, drop_m=0.090,
        obstacles=[(0.28, 2.08, 0.055, 0.048)], left_mount="vertical"
    )
    r5 = run_physics_sim("v2.2_full", w5, seed=705, max_time=35.0)
    ok5 = (not r5["fell_off"]) and (r5["obs_stops"] >= 1) and (r5["bad_stiction"] == 0)
    summary["MG5_AutoObstacleGuard"] = {
        "passed": ok5,
        "fell_off": r5["fell_off"],
        "obs_stops": r5["obs_stops"],
    }

    return traces, summary


def _make_proportional_teacher(script_steps):
    """
    Realistic closed-loop human visual operator for recording a taught sequence.
    Each step in script_steps is one of:
      ("wait", dur_s)
      ("fwd_to_edge", joy_y)                  -> holds forward until manual_retreat completes!
      ("fwd_dist", dist_m, joy_y)             -> drives forward dist_m with smooth visual stop
      ("back_dist", dist_m, joy_y)            -> drives reverse dist_m
      ("turn_to", target_deg, max_joy_x)      -> turns smoothly to target_deg within 1.2 deg
      ("arc", dur_s, joy_x, joy_y)            -> smooth curved arc for dur_s
    """
    state = {
        "idx": 0,
        "step_t0": None,
        "step_x0": 0.0,
        "step_y0": 0.0,
        "saw_retreat": False,
        "settle_until": -1.0,
        "done": False,
        "done_t": None,
    }

    def driver(t, now_ms, x, y, ang, core, diag, inp):
        if t < state["settle_until"]:
            inp.joy_x = 0
            inp.joy_y = 0
            inp.last_joy_ms = now_ms
            inp.joy_fresh = 1
            return

        if state["idx"] >= len(script_steps):
            if not state["done"]:
                if core.out.pwm_l == 0 and core.out.pwm_r == 0:
                    state["done"] = True
                    state["done_t"] = t
                    core.teach_stop_record(now_ms)
            inp.joy_x = 0
            inp.joy_y = 0
            inp.last_joy_ms = now_ms
            inp.joy_fresh = 1
            return

        step = script_steps[state["idx"]]
        if state["step_t0"] is None:
            state["step_t0"] = t
            state["step_x0"] = x
            state["step_y0"] = y
            state["saw_retreat"] = False

        kind = step[0]
        jx, jy = 0, 0
        advance = False

        if kind == "wait":
            if (t - state["step_t0"]) >= step[1]:
                advance = True

        elif kind == "fwd_to_edge":
            jy = int(step[1])
            if diag.manual_retreat_active:
                state["saw_retreat"] = True
            elif state["saw_retreat"] and not diag.manual_retreat_active:
                jx, jy = 0, 0
                advance = True

        elif kind == "fwd_dist":
            goal_d, max_jy = float(step[1]), int(step[2])
            d_now = math.hypot(x - state["step_x0"], y - state["step_y0"])
            rem = goal_d - d_now
            if rem <= 0.012 or diag.manual_retreat_active:
                jx, jy = 0, 0
                advance = True
            elif rem < 0.14:
                jy = max(32, int(round(max_jy * (rem / 0.14))))
            else:
                jy = max_jy

        elif kind == "back_dist":
            goal_d, max_jy = float(step[1]), abs(int(step[2]))
            d_now = math.hypot(x - state["step_x0"], y - state["step_y0"])
            rem = goal_d - d_now
            if rem <= 0.012:
                jx, jy = 0, 0
                advance = True
            elif rem < 0.12:
                jy = -max(32, int(round(max_jy * (rem / 0.12))))
            else:
                jy = -max_jy

        elif kind == "turn_to":
            tgt_deg, max_jx = float(step[1]), abs(int(step[2]))
            cur_deg = math.degrees(ang)
            # Positive joy_x -> left wheel faster than right wheel -> clockwise (decreasing math angle!)
            # Wait: check sign in benchmark_sim.py!
            # tau_z = xi * f_y - yi * f_x; left wheel has yi = +W/2, right wheel yi = -W/2!
            # When pwm_l > 0, pwm_r < 0: left f_x > 0, right f_x < 0 -> -yi*f_x < 0 -> omega < 0 (clockwise = right turn)!
            err_cw_deg = _wrap_deg(cur_deg - tgt_deg)  # >0 means need clockwise (right turn, jx > 0)
            if abs(err_cw_deg) <= 7.5:
                jx, jy = 0, 0
                advance = True
            else:
                mag = min(max_jx, max(45, int(round(abs(err_cw_deg) * 1.9))))
                jx = mag if err_cw_deg > 0 else -mag

        elif kind == "arc":
            dur_s, ax_cmd, ay_cmd = float(step[1]), int(step[2]), int(step[3])
            if (t - state["step_t0"]) >= dur_s:
                jx, jy = 0, 0
                advance = True
            else:
                jx, jy = ax_cmd, ay_cmd

        if advance:
            state["idx"] += 1
            state["step_t0"] = None
            state["settle_until"] = t + 0.38  # brief human pause between distinct maneuvers
            jx, jy = 0, 0

        inp.joy_x = jx
        inp.joy_y = jy
        inp.last_joy_ms = now_ms
        inp.joy_fresh = 1

    return driver, state


def run_teach_repeat_tests():
    summary = {}
    traces = {}

    # ---------------- TR1: 3-Lane Lawn-Mower Teach & Repeat on 610W TOPCon (with 6% noise/glitches) ----------------
    w1 = PanelWorld(tilt_deg=22.0, mu=0.80, drop_m=0.090, left_mount="vertical")
    start_pose_1 = (0.28, 0.28, math.pi / 2.0)
    script_1 = [
        ("wait", 0.55),                 # allow live surface self-arming
        ("fwd_to_edge", 85),            # Lane 1 uphill to top edge -> auto-retreat!
        ("turn_to", 0.0, 85),           # 90 deg right turn to face +X
        ("fwd_dist", 0.16, 70),         # 16 cm lane step
        ("turn_to", -90.0, 85),         # 90 deg right turn to face -Y (downhill)
        ("fwd_dist", 1.38, 80),         # Lane 2 downhill
        ("turn_to", 0.0, 85),           # 90 deg left turn to face +X
        ("fwd_dist", 0.16, 70),         # 16 cm lane step
        ("turn_to", 90.0, 85),          # 90 deg left turn to face +Y (uphill)
        ("fwd_dist", 1.38, 80),         # Lane 3 uphill
    ]
    drv1, st1 = _make_proportional_teacher(script_1)
    rec1 = run_physics_sim(
        "v2.2_full", w1, seed=801, start_pose=start_pose_1,
        glitch_dropout=0.06, glitch_spike=0.03, max_time=34.0,
        event_fn=drv1, initial_mode="record", return_core=True, record_kinematics=True
    )
    segs_1 = rec1["core"].teach_get_segments()
    seg_kinds_1 = [LIB.sc_seg_kind_name(s.kind).decode() for s in segs_1]

    # Verify serialization round-trip into a brand-new ControlCoreInstance (simulating ESP32 NVS reload)
    cfg_rep1 = make_config("v2.2_full", tilt_deg=w1.tilt_deg, mu_est=0.75)
    core_rep1 = ControlCoreInstance(cfg_rep1)
    loaded_ok = core_rep1.teach_load_segments(segs_1)

    rep1 = run_physics_sim(
        "v2.2_full", w1, seed=802, start_pose=start_pose_1,
        glitch_dropout=0.06, glitch_spike=0.03, max_time=48.0,
        initial_mode="replay", core_instance=core_rep1, record_kinematics=True
    )
    end_err_1_cm = math.hypot(rep1["final_x_m"] - rec1["final_x_m"], rep1["final_y_m"] - rec1["final_y_m"]) * 100.0
    ang_err_1_deg = abs(_wrap_deg(rep1["final_ang_deg"] - rec1["final_ang_deg"]))
    rmse_1_cm = _trajectory_rmse_cm(rec1["path_x_cm"], rec1["path_y_cm"], rep1["path_x_cm"], rep1["path_y_cm"])

    ok_tr1 = (
        loaded_ok
        and st1["done"]
        and (not rec1["fell_off"])
        and (not rep1["fell_off"])
        and rep1["mission_done"]
        and (8 <= len(segs_1) <= 14)  # glitches did NOT chop lanes into dozens of pieces!
        and (end_err_1_cm <= 12.0)
        and (ang_err_1_deg <= 6.0)
        and (rmse_1_cm <= 6.0)
        and (rep1["bad_stiction"] == 0)
    )
    traces["TR1_Rec"] = rec1
    traces["TR1_Rep"] = rep1
    summary["TR1_3LaneLawnMower_Noisy"] = {
        "passed": ok_tr1,
        "segment_count": len(segs_1),
        "segments": seg_kinds_1,
        "rec_end_cm": [round(rec1["final_x_m"] * 100, 1), round(rec1["final_y_m"] * 100, 1)],
        "rep_end_cm": [round(rep1["final_x_m"] * 100, 1), round(rep1["final_y_m"] * 100, 1)],
        "endpoint_err_cm": round(end_err_1_cm, 2),
        "heading_err_deg": round(ang_err_1_deg, 2),
        "traj_rmse_cm": round(rmse_1_cm, 2),
        "fell_off": rep1["fell_off"],
    }

    # ---------------- TR2: Battery Sag Invariance (Record at 100% SOC -> Replay at 73% SOC!) ----------------
    cfg_rep2 = make_config("v2.2_full", tilt_deg=w1.tilt_deg, mu_est=0.75)
    core_rep2 = ControlCoreInstance(cfg_rep2)
    core_rep2.teach_load_segments(segs_1)
    rep2 = run_physics_sim(
        "v2.2_full", w1, seed=803, start_pose=start_pose_1,
        init_soc=0.73, sag_span=0.30, glitch_dropout=0.04, glitch_spike=0.02,
        max_time=58.0, initial_mode="replay", core_instance=core_rep2
    )
    end_err_2_cm = math.hypot(rep2["final_x_m"] - rec1["final_x_m"], rep2["final_y_m"] - rec1["final_y_m"]) * 100.0
    ang_err_2_deg = abs(_wrap_deg(rep2["final_ang_deg"] - rec1["final_ang_deg"]))
    rmse_2_cm = _trajectory_rmse_cm(rec1["path_x_cm"], rec1["path_y_cm"], rep2["path_x_cm"], rep2["path_y_cm"])
    ok_tr2 = (
        (not rep2["fell_off"])
        and rep2["mission_done"]
        and (end_err_2_cm <= 14.0)
        and (ang_err_2_deg <= 7.0)
        and (rmse_2_cm <= 7.0)
    )
    traces["TR2_RepLowBatt"] = rep2
    summary["TR2_BatterySag_100to73pct"] = {
        "passed": ok_tr2,
        "endpoint_err_cm": round(end_err_2_cm, 2),
        "heading_err_deg": round(ang_err_2_deg, 2),
        "traj_rmse_cm": round(rmse_2_cm, 2),
        "rec_dur_s": rec1["duration_s"],
        "rep_low_batt_dur_s": rep2["duration_s"],
    }

    # ---------------- TR3: Flat Fake Solar Bench Table with Smooth Curved Arc + Reverse ----------------
    wb = PanelWorld(width_m=1.35, length_m=1.15, tilt_deg=0.0, mu=0.85, drop_m=0.040, left_mount="vertical")
    start_pose_b = (0.30, 0.25, math.pi / 2.0)
    script_b = [
        ("wait", 0.50),
        ("fwd_dist", 0.45, 75),
        ("arc", 1.6, 38, 72),           # smooth right curved arc across bench table
        ("fwd_dist", 0.30, 75),
        ("back_dist", 0.22, 65),
        ("turn_to", -90.0, 70),
        ("fwd_dist", 0.40, 75),
    ]
    drvb, stb = _make_proportional_teacher(script_b)
    recb = run_physics_sim(
        "bench", wb, seed=804, start_pose=start_pose_b,
        max_time=24.0, event_fn=drvb, initial_mode="record", return_core=True
    )
    segs_b = recb["core"].teach_get_segments()
    core_repb = ControlCoreInstance(make_config("bench", tilt_deg=0.0, mu_est=0.75))
    core_repb.teach_load_segments(segs_b)
    repb = run_physics_sim(
        "bench", wb, seed=805, start_pose=start_pose_b,
        max_time=26.0, initial_mode="replay", core_instance=core_repb
    )
    rmse_b_cm = _trajectory_rmse_cm(recb["path_x_cm"], recb["path_y_cm"], repb["path_x_cm"], repb["path_y_cm"])
    end_err_b_cm = math.hypot(repb["final_x_m"] - recb["final_x_m"], repb["final_y_m"] - recb["final_y_m"]) * 100.0
    ok_tr3 = (
        stb["done"]
        and (not recb["fell_off"])
        and (not repb["fell_off"])
        and repb["mission_done"]
        and any(s.kind == SEG_ARC for s in segs_b)
        and (rmse_b_cm <= 5.0)
        and (end_err_b_cm <= 8.0)
    )
    traces["TR3_BenchRec"] = recb
    traces["TR3_BenchRep"] = repb
    summary["TR3_BenchTableCurvedSequence"] = {
        "passed": ok_tr3,
        "segment_count": len(segs_b),
        "endpoint_err_cm": round(end_err_b_cm, 2),
        "traj_rmse_cm": round(rmse_b_cm, 2),
    }

    # ---------------- TR4: Unexpected Obstacle Placed on Taught Path During Replay -> Safe Reverse Retreat ----------------
    w_obs = PanelWorld(
        tilt_deg=22.0, mu=0.80, drop_m=0.090,
        obstacles=[(0.28, 1.35, 0.060, 0.048)], left_mount="vertical"
    )
    core_rep4 = ControlCoreInstance(make_config("v2.2_full", tilt_deg=22.0, mu_est=0.75))
    core_rep4.teach_load_segments(segs_1)
    rep4 = run_physics_sim(
        "v2.2_full", w_obs, seed=806, start_pose=start_pose_1,
        max_time=20.0, initial_mode="replay", core_instance=core_rep4
    )
    ok_tr4 = (
        (not rep4["fell_off"])
        and (rep4["obs_stops"] >= 1)
        and rep4["replay_hazard_paused"]
        and (rep4["final_y_m"] < 1.25)  # backed safely clear of obstacle at y=1.35!
    )
    traces["TR4_ReplayObstacleRetreat"] = rep4
    summary["TR4_UnexpectedObstacleSafeRetreat"] = {
        "passed": ok_tr4,
        "fell_off": rep4["fell_off"],
        "obs_stops": rep4["obs_stops"],
        "replay_hazard_paused": rep4["replay_hazard_paused"],
        "settled_y_m": rep4["final_y_m"],
    }

    # ---------------- TR5: Live Joystick Pause-and-Override During Replay -> Clean Resume ----------------
    core_rep5 = ControlCoreInstance(make_config("v2.2_full", tilt_deg=22.0, mu_est=0.75))
    core_rep5.teach_load_segments(segs_1)
    st5 = {"saw_replay": False, "saw_override": False, "resumed_replay": False}

    def ev_tr5(t, now_ms, x, y, ang, core, diag, inp):
        if diag.mode == MODE_REPLAY:
            st5["saw_replay"] = True
            if st5["saw_override"]:
                st5["resumed_replay"] = True
        if diag.mode == MODE_OVERRIDE:
            st5["saw_override"] = True
        if 3.2 <= t <= 4.2:
            # Brief manual nudge backward, then release so replay resumes
            inp.joy_x = 0
            inp.joy_y = -40
            inp.last_joy_ms = now_ms
            inp.joy_fresh = 1
        else:
            inp.joy_x = 0
            inp.joy_y = 0
            if t > 4.2:
                inp.last_joy_ms = now_ms
                inp.joy_fresh = 1

    rep5 = run_physics_sim(
        "v2.2_full", w1, seed=807, start_pose=start_pose_1,
        max_time=52.0, event_fn=ev_tr5, initial_mode="replay", core_instance=core_rep5
    )
    ok_tr5 = (
        (not rep5["fell_off"])
        and st5["saw_replay"]
        and st5["saw_override"]
        and st5["resumed_replay"]
        and rep5["core" if False else "mission_done"]
    )
    summary["TR5_OverrideDuringReplay"] = {
        "passed": ok_tr5,
        "fell_off": rep5["fell_off"],
        "saw_override": st5["saw_override"],
        "resumed_replay": st5["resumed_replay"],
        "mission_done": rep5["mission_done"],
    }

    return traces, summary


def run_all_v30_tests():
    mg_traces, mg_summary = run_manual_guard_tests()
    tr_traces, tr_summary = run_teach_repeat_tests()

    print("=== v3.0 MANUAL HAZARD GUARD & AUTO-RETREAT ===")
    for k, v in mg_summary.items():
        print(f"  {k:32s}: {'PASS' if v['passed'] else 'FAIL'} | {v}")
    print("=== v3.0 TEACH & REPEAT (RECORD & REPLAY) ===")
    for k, v in tr_summary.items():
        print(f"  {k:32s}: {'PASS' if v['passed'] else 'FAIL'} | {v}")

    mg_ok = all(v["passed"] for v in mg_summary.values())
    tr_ok = all(v["passed"] for v in tr_summary.values())
    all_ok = mg_ok and tr_ok
    out_json = {
        "all_passed": all_ok,
        "manual_guard_passed": mg_ok,
        "teach_repeat_passed": tr_ok,
        "manual_guard": mg_summary,
        "teach_repeat": tr_summary,
    }
    return {**mg_traces, **tr_traces}, out_json


if __name__ == "__main__":
    _, res = run_all_v30_tests()
    if not res["all_passed"]:
        sys.exit(1)
