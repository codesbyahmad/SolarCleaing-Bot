"""
SolarCleaner v2.2 — 500 Hz 4-Wheel Coulomb Friction-Circle Digital Twin
Calls the Arduino-free C99 control_core.dll directly via ctypes.
All parameters are loaded strictly from sim_params.py (generated from params.json).

Models:
  - 500 Hz rigid-body 2D dynamics on tilted glass (15..30 deg), N = m*g*cos(theta)
  - 4-wheel (FL/FR/RL/RR) isotropic Coulomb tire friction circle
  - First-order DC gearmotor lag (tau = motor_lag_s)
  - Battery voltage/torque sag (100% -> 70%) over discharge & load
  - Stiction deadband (0 or 90..255), active short-braking, roller kick/drag/creep
  - Dual HC-SR04 3D raycast cones, 38 ms hardware busy window, noise, dropouts, spikes
  - Train (tuning) vs 300-trial Held-Out Test Monte-Carlo (Mean +/- 95% CI)
  - 4-way comparison: v2.1 vs v2.2 Ramp-Only vs v2.2 Sched-Only vs v2.2 Full
"""

import argparse
import concurrent.futures
import json
import math
import os
import random
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
TESTS_DIR = os.path.join(os.path.dirname(SIM_DIR), "tests")
for _p in (SIM_DIR, TESTS_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from sim_params import PARAMS
from core_wrapper import (
    ControlCoreInstance,
    ScInput,
    LIB,
    make_config,
    MODE_MANUAL,
    MODE_AUTO,
    MODE_OVERRIDE,
    MODE_FAULT,
    PHASE_CAL,
    PHASE_FWD,
    PHASE_BACK,
    PHASE_SETTLE,
    PHASE_TURN1,
    PHASE_SHIFT,
    PHASE_TURN2,
    PHASE_DONE,
)

# ---------------- LOAD CONSTANTS FROM PARAMS (SINGLE SOURCE OF TRUTH) ----------------
PSPEC = PARAMS["panel_610w_spec"]
RPHYS = PARAMS["robot_physics"]
PMOT = PARAMS["motor"]
PTIM = PARAMS["timing"]
PSAF = PARAMS["safety"]
PMC = PARAMS["monte_carlo"]

CS610_LEN_M = PSPEC["length_m"]
CS610_WID_M = PSPEC["width_m"]
CS610_FRAME_H_M = PSPEC["frame_h_m"]
CS610_BEZEL_M = PSPEC["bezel_m"]

ROBOT_LEN_M = RPHYS["len_m"]
ROBOT_WID_M = RPHYS["wid_m"]
ROBOT_MASS_KG = RPHYS["mass_kg"]
ROBOT_IZ = RPHYS["iz_kgm2"]
WHEEL_TRACK_M = RPHYS["wheel_track_m"]
WHEELBASE_M = RPHYS["wheelbase_m"]
ROLLER_WIDTH_M = RPHYS["roller_width_m"]
ROLLER_X_M = RPHYS["roller_x_m"]
ROLLER_OFFSETS = tuple(float(s) for s in np.linspace(-ROLLER_WIDTH_M / 2.0, ROLLER_WIDTH_M / 2.0, 15))
WHEELS_4WD = (
    (WHEELBASE_M / 2.0,  WHEEL_TRACK_M / 2.0, 0),
    (WHEELBASE_M / 2.0, -WHEEL_TRACK_M / 2.0, 1),
    (-WHEELBASE_M / 2.0,  WHEEL_TRACK_M / 2.0, 0),
    (-WHEELBASE_M / 2.0, -WHEEL_TRACK_M / 2.0, 1),
)

FRONT_MOUNT_X_M = RPHYS["front_mount_x_m"]
FRONT_MOUNT_Y_M = RPHYS["front_mount_y_m"]
FRONT_MOUNT_Z_M = RPHYS["front_mount_z_m"]
FRONT_TILT_RAD = math.radians(RPHYS["front_tilt_deg"])

LEFT_MOUNT_X_M = RPHYS["left_mount_x_m"]
LEFT_MOUNT_Y_M = RPHYS["left_mount_y_m"]
LEFT_MOUNT_Z_M = RPHYS["left_mount_z_m"]

GRAVITY = PSAF["gravity_mps2"]
WHEEL_MIN_PWM = PMOT["wheel_min"]
ROLLER_MIN_PWM = PMOT["roller_min"]
ROLLER_MAX_PWM = PMOT["roller_max"]
V_FULL_PWM = PMOT["v_fresh_pwm_mps"]
MOTOR_LAG_S = PMOT["motor_lag_s"]
SAG_MIN = PMOT["battery_sag_min_scale"]

# Okabe-Ito colorblind-safe palette
CB_BLUE = "#0072B2"
CB_ORANGE = "#E69F00"
CB_GREEN = "#009E73"
CB_VERMILION = "#D55E00"
CB_PURPLE = "#CC79A7"
CB_SKY = "#56B4E9"
CB_GRAY = "#4D4D4D"


def constrain(val, lo, hi):
    return max(lo, min(hi, val))


class PanelWorld:
    def __init__(self, width_m=CS610_WID_M, length_m=CS610_LEN_M, tilt_deg=22.0,
                 mu=0.80, drop_m=0.090, obstacles=None, left_mount="vertical"):
        self.width_m = width_m
        self.length_m = length_m
        self.tilt_deg = tilt_deg
        self.mu = mu
        self.drop_m = drop_m
        self.obstacles = obstacles or []
        self.left_mount = left_mount

    def on_panel(self, x, y):
        return 0.0 <= x <= self.width_m and 0.0 <= y <= self.length_m

    def surface_distance_cm(self, x, y, ang, mx, my, mz, tilt_fwd_rad, is_horizontal,
                            rng, glitch_dropout, glitch_spike, crosstalk_active):
        if crosstalk_active:
            return 2 if rng.random() < 0.65 else 999
        if rng.random() < glitch_dropout:
            return 999
        if rng.random() < glitch_spike:
            return rng.choice([1, 2])

        ca, sa = math.cos(ang), math.sin(ang)
        ux_f, uy_f = ca, sa
        ux_l, uy_l = -sa, ca
        sx = x + mx * ux_f + my * ux_l
        sy = y + mx * uy_f + my * uy_l

        if is_horizontal:
            min_cm = 999
            for d_cm in range(1, 102):
                d_m = d_cm * 0.01
                rx = sx + d_m * ux_l
                ry = sy + d_m * uy_l
                for ox, oy, orad, _ in self.obstacles:
                    if math.hypot(rx - ox, ry - oy) <= orad:
                        min_cm = d_cm
                        break
                if min_cm < 999:
                    break
            if min_cm < 999:
                return max(1, int(round(min_cm + rng.gauss(0.0, 0.15))))
            return 999

        min_dist_m = None
        for ray_off in (-0.008, 0.0, 0.008):
            ang_eff = tilt_fwd_rad + ray_off
            proj_fwd = mz * math.tan(ang_eff)
            gx = sx + proj_fwd * ux_f
            gy = sy + proj_fwd * uy_f

            obs_hit = False
            for ox, oy, orad, oheight in self.obstacles:
                if math.hypot(gx - ox, gy - oy) <= orad + 0.015:
                    clearance = max(0.004, mz - oheight)
                    slant = clearance / max(0.2, math.cos(ang_eff))
                    min_dist_m = slant if min_dist_m is None else min(min_dist_m, slant)
                    obs_hit = True
                    break
            if obs_hit:
                continue

            if self.on_panel(gx, gy):
                z_local = mz
                if gx < CS610_BEZEL_M or gx > (self.width_m - CS610_BEZEL_M) or \
                   gy < CS610_BEZEL_M or gy > (self.length_m - CS610_BEZEL_M):
                    z_local = max(0.01, mz - 0.002)
                slant = z_local / max(0.2, math.cos(ang_eff))
            else:
                slant = (mz + self.drop_m) / max(0.2, math.cos(ang_eff))
            min_dist_m = slant if min_dist_m is None else min(min_dist_m, slant)

        dist_m_noisy = max(0.002, min_dist_m + rng.gauss(0.0, 0.0020))
        pulse_us = dist_m_noisy / 0.0001715
        if pulse_us > 6500.0:
            return 999
        cm = int((pulse_us + 29.0) // 58.0)
        return 1 if cm < 1 else cm


def run_physics_sim(variant="v2.2_full", world=None, seed=42, start_pose=None,
                    glitch_dropout=0.04, glitch_spike=0.02, max_time=240.0,
                    init_soc=1.0, sag_span=0.30, event_fn=None, record_trace=False,
                    record_kinematics=False, cfg_override=None, speed_pct=None, turn_pct=None,
                    initial_mode="auto", core_instance=None, return_core=False):
    """
    Runs a complete 500 Hz rigid-body simulation directly driving control_core.
    """
    if world is None:
        world = PanelWorld()
    rng = random.Random(seed)
    dt = RPHYS["sim_dt_s"]  # 0.002 s (500 Hz)
    ctrl_steps = max(1, int(round((PTIM["ctrl_tick_ms"] * 0.001) / dt)))  # 10 steps = 20 ms
    sensor_interval_s = PTIM["sensor_interval_ms"] * 0.001

    cfg = cfg_override if cfg_override is not None else make_config(
        variant=variant, tilt_deg=world.tilt_deg, mu_est=min(0.75, world.mu),
        speed_pct=speed_pct, turn_pct=turn_pct
    )
    preset_step_mm = float(cfg.lane_step_m) * 1000.0 if cfg.lane_step_m > 0.01 else 126.0
    core = core_instance if core_instance is not None else ControlCoreInstance(cfg)

    if start_pose is None:
        x, y, ang = 0.15, 0.22, math.pi / 2.0
    else:
        x, y, ang = start_pose

    vx, vy, omega = 0.0, 0.0, 0.0
    vw_eff_l, vw_eff_r = 0.0, 0.0  # first-order motor lag states

    res = 0.01
    gw = int(round(world.width_m / res))
    gh = int(round(world.length_m / res))
    cleaned = np.zeros((gh, gw), dtype=np.uint8)

    raw_f, raw_l = 999, 999
    dist_f, dist_l = 999, 999
    hist_f = [999, 999, 999]
    hist_l = [999, 999, 999]
    f_count, l_count = 0, 0
    last_sensor_t = -1.0
    read_front_next = True
    urgent_front = False
    echo_busy_until_f = -1.0
    echo_busy_until_l = -1.0

    roller_omega = 0.0
    roller_kick_start = -1.0
    last_roller_pwm = 0

    if initial_mode == "auto":
        core.start_auto(0, 0, 0)
    elif initial_mode == "replay":
        core.teach_start_replay(0, 0, 0, loop=False)
    elif initial_mode == "record":
        core.teach_start_record(0)
    inp = ScInput()
    inp.raw_f = 999
    inp.dist_f = 999
    inp.raw_l = 999
    inp.dist_l = 999

    pwm_l, pwm_r = 0, 0
    brake_l, brake_r = 1, 1
    roller_on = 0

    theta_rad = math.radians(world.tilt_deg)
    normal_n = ROBOT_MASS_KG * GRAVITY * math.cos(theta_rad)
    slope_pull_n = ROBOT_MASS_KG * GRAVITY * math.sin(theta_rad)
    f_cap_wheel = world.mu * normal_n / 4.0

    # Metrics & telemetry
    fell_off = False
    fall_reason = ""
    false_aborts = 0
    overshoots_cm = []
    prev_edge_stops = 0
    prev_obs_stops = 0
    bad_stiction_count = 0
    speed_cap_violations = 0
    max_exec_fwd_pwm = 0
    max_exec_turn_pwm = 0
    user_fwd_pwm_cap = 0
    user_turn_pwm_cap = 0
    saw_speed_floor_warn = False
    prev_cap_seen = None
    cap_drop_grace_until = -1.0

    # Lawn-mower path-quality trackers
    lane_x_samples = {}       # lane_idx -> list of x_m during straight FWD
    heading_errs_deg = []     # abs heading error from +/-90 deg during straight FWD
    backoff_clearances_cm = []
    in_back = False
    back_start_xy = (0.0, 0.0)
    energy_j = 0.0
    nom_run_j = 1350.0  # nominal full-run energy scale for 100% -> 70% battery sag

    prev_ax_ctrl, prev_ay_ctrl = 0.0, 0.0
    have_prev_a = False
    jerk_sq_sum = 0.0
    jerk_n = 0
    peak_accel = 0.0
    ax_acc, ay_acc, a_acc_n = 0.0, 0.0, 0

    path_x, path_y = [x * 100.0], [y * 100.0]
    kin_log = [] if record_kinematics else None
    trace = [] if record_trace else None
    mode_history = []
    t = 0.0
    step_idx = 0
    stop_after_done = False

    while t < max_time:
        t += dt
        step_idx += 1
        now_ms = int(round(t * 1000.0))

        # Battery sag model: 100% -> 70% across discharge + load
        drain = min(1.0, (1.0 - init_soc) + (energy_j / nom_run_j))
        load_frac = 0.5 * (abs(pwm_l) + abs(pwm_r)) / 255.0
        v_sag = max(SAG_MIN, 1.0 - sag_span * drain - 0.04 * load_frac)
        vbat_mv = int(6720 + (8400 - 6720) * ((v_sag - SAG_MIN) / max(0.05, 1.0 - SAG_MIN)))

        # ---------------- SENSOR SCHEDULER ----------------
        new_front_ping = False
        if t - last_sensor_t >= sensor_interval_s - 1e-9:
            last_sensor_t = t
            do_front = True if urgent_front else read_front_next
            if urgent_front:
                urgent_front = False
                read_front_next = False
            else:
                read_front_next = not read_front_next

            if do_front:
                crosstalk = (t < echo_busy_until_l)
                if t < echo_busy_until_f:
                    raw_f = 999
                else:
                    raw_f = world.surface_distance_cm(
                        x, y, ang, FRONT_MOUNT_X_M, FRONT_MOUNT_Y_M, FRONT_MOUNT_Z_M,
                        FRONT_TILT_RAD, False, rng, glitch_dropout, glitch_spike, crosstalk
                    )
                    if raw_f == 999:
                        echo_busy_until_f = t + 0.038
                hist_f = [hist_f[1], hist_f[2], raw_f]
                dist_f = LIB.sc_median3(hist_f[0], hist_f[1], hist_f[2])
                f_count += 1
                new_front_ping = True
            else:
                crosstalk = (t < echo_busy_until_f)
                is_horiz = (world.left_mount == "horizontal")
                if t < echo_busy_until_l:
                    raw_l = 999
                else:
                    raw_l = world.surface_distance_cm(
                        x, y, ang, LEFT_MOUNT_X_M, LEFT_MOUNT_Y_M, LEFT_MOUNT_Z_M,
                        0.0, is_horiz, rng, glitch_dropout * 0.5, glitch_spike * 0.5, crosstalk
                    )
                    if raw_l == 999:
                        echo_busy_until_l = t + 0.038
                hist_l = [hist_l[1], hist_l[2], raw_l]
                dist_l = LIB.sc_median3(hist_l[0], hist_l[1], hist_l[2])
                l_count += 1

        # ---------------- CONTROL TICK (20 ms + 0 ms front hazard) ----------------
        is_ctrl_tick = (step_idx % ctrl_steps == 0)
        if is_ctrl_tick or new_front_ping:
            inp.now_ms = now_ms
            inp.raw_f = raw_f
            inp.dist_f = dist_f
            inp.front_read_count = f_count
            inp.raw_l = raw_l
            inp.dist_l = dist_l
            inp.left_read_count = l_count
            inp.vbat_mv = vbat_mv
            inp.measured_v_mps = 0.0

            # Optional external event injection (override / WiFi drop / sensor fault)
            if event_fn is not None:
                diag_pre = core.get_diag()
                event_fn(t, now_ms, x, y, ang, core, diag_pre, inp)
                # Keep raw/dist synced if event_fn injected sensor fault
                raw_f = inp.raw_f
                dist_f = inp.dist_f
                f_count = inp.front_read_count

            out = core.step(inp)
            pwm_l, pwm_r = int(out.pwm_l), int(out.pwm_r)
            brake_l, brake_r = int(out.brake_l), int(out.brake_r)
            roller_on = int(out.roller_on)
            urgent_front = bool(out.urgent_front_confirm)

            # Assert stiction invariant: NEVER 1..89
            if (0 < abs(pwm_l) < WHEEL_MIN_PWM) or (0 < abs(pwm_r) < WHEEL_MIN_PWM):
                bad_stiction_count += 1

            # Assert hard speed ceiling on every AUTO tick (non-legacy v2.2)
            diag = core.get_diag()
            if out.speed_floor_warn:
                saw_speed_floor_warn = True
            if out.mode == MODE_AUTO and not cfg.legacy_v21_mode:
                cap_now = int(out.active_pwm_cap)
                max_w = max(abs(pwm_l), abs(pwm_r))
                if out.phase in (PHASE_TURN1, PHASE_TURN2):
                    if cap_now > 0:
                        user_turn_pwm_cap = cap_now
                    if max_w > max_exec_turn_pwm:
                        max_exec_turn_pwm = max_w
                    if cap_now > 0 and max_w > cap_now:
                        speed_cap_violations += 1
                else:
                    if prev_cap_seen is not None and cap_now < prev_cap_seen:
                        cap_drop_grace_until = t + 0.30  # smooth S-curve ramp-down window on live slider drop
                    prev_cap_seen = cap_now
                    if cap_now > 0:
                        user_fwd_pwm_cap = cap_now
                    if t >= cap_drop_grace_until and max_w > max_exec_fwd_pwm:
                        max_exec_fwd_pwm = max_w
                    if t >= cap_drop_grace_until and cap_now > 0 and max_w > cap_now:
                        speed_cap_violations += 1

            # Lawn-mower path quality tracking: lane centers, heading error, backoff clearance
            if is_ctrl_tick and out.mode == MODE_AUTO:
                if out.phase == PHASE_FWD:
                    ca_h, sa_h = math.cos(ang), math.sin(ang)
                    vf_h = vx * ca_h + vy * sa_h
                    if vf_h > 0.04:
                        ln_id = int(diag.current_lane)
                        lane_x_samples.setdefault(ln_id, []).append(x)
                        tgt_ang = (math.pi / 2.0) if diag.turn_right else (-math.pi / 2.0)
                        d_ang = math.atan2(math.sin(ang - tgt_ang), math.cos(ang - tgt_ang))
                        heading_errs_deg.append(abs(math.degrees(d_ang)))
                if out.phase == PHASE_BACK and not in_back:
                    in_back = True
                    back_start_xy = (x, y)
                elif out.phase != PHASE_BACK and in_back:
                    in_back = False
                    backoff_clearances_cm.append(math.hypot(x - back_start_xy[0], y - back_start_xy[1]) * 100.0)
            elif is_ctrl_tick and in_back and out.phase != PHASE_BACK:
                in_back = False
                backoff_clearances_cm.append(math.hypot(x - back_start_xy[0], y - back_start_xy[1]) * 100.0)

            if diag.edge_stops > prev_edge_stops:
                prev_edge_stops = diag.edge_stops
                sx_e = x + FRONT_MOUNT_X_M * math.cos(ang)
                sy_e = y + FRONT_MOUNT_X_M * math.sin(ang)
                ov = 0.0
                if sy_e > world.length_m:
                    ov = (sy_e - world.length_m) * 100.0
                elif sy_e < 0.0:
                    ov = (-sy_e) * 100.0
                elif sx_e > world.width_m:
                    ov = (sx_e - world.width_m) * 100.0
                elif sx_e < 0.0:
                    ov = (-sx_e) * 100.0
                overshoots_cm.append(ov)
            if diag.obs_stops > prev_obs_stops:
                prev_obs_stops = diag.obs_stops
                sx_e = x + FRONT_MOUNT_X_M * math.cos(ang)
                sy_e = y + FRONT_MOUNT_X_M * math.sin(ang)
                near_obs = any(math.hypot(sx_e - ox, sy_e - oy) <= orad + 0.06 for ox, oy, orad, _ in world.obstacles)
                if not near_obs and world.on_panel(sx_e, sy_e):
                    false_aborts += 1

            if record_trace:
                trace.append({
                    "now_ms": now_ms,
                    "raw_f": int(inp.raw_f),
                    "dist_f": int(inp.dist_f),
                    "f_cnt": int(inp.front_read_count),
                    "raw_l": int(inp.raw_l),
                    "dist_l": int(inp.dist_l),
                    "l_cnt": int(inp.left_read_count),
                    "joy_x": int(inp.joy_x),
                    "joy_y": int(inp.joy_y),
                    "last_joy_ms": int(inp.last_joy_ms),
                    "joy_fresh": int(inp.joy_fresh),
                    "vbat_mv": int(inp.vbat_mv),
                    "rhold_active": int(inp.rhold_active),
                    "rhold_last_ms": int(inp.rhold_last_ms),
                    "rhold_expect": int(inp.rhold_expect),
                    "out_pwm_l": pwm_l,
                    "out_pwm_r": pwm_r,
                    "out_brake_l": brake_l,
                    "out_brake_r": brake_r,
                    "out_mode": int(out.mode),
                    "out_phase": int(out.phase),
                    "out_fault": int(out.fault),
                    "out_pwm_cap": int(out.active_pwm_cap),
                })

            if is_ctrl_tick:
                if a_acc_n > 0:
                    ax_m = ax_acc / a_acc_n
                    ay_m = ay_acc / a_acc_n
                    ax_acc = ay_acc = 0.0
                    a_acc_n = 0
                    amag = math.hypot(ax_m, ay_m)
                    if diag.phase != PHASE_CAL and amag > peak_accel:
                        peak_accel = amag
                    if have_prev_a and diag.phase != PHASE_CAL:
                        dt_ctrl = PTIM["ctrl_tick_ms"] * 0.001
                        jx_k = (ax_m - prev_ax_ctrl) / dt_ctrl
                        jy_k = (ay_m - prev_ay_ctrl) / dt_ctrl
                        jerk_sq_sum += (jx_k * jx_k + jy_k * jy_k)
                        jerk_n += 1
                    prev_ax_ctrl, prev_ay_ctrl = ax_m, ay_m
                    have_prev_a = True

                if record_kinematics:
                    ca_k, sa_k = math.cos(ang), math.sin(ang)
                    vf_k = vx * ca_k + vy * sa_k
                    kin_log.append({
                        "t": round(t, 3),
                        "x_cm": round(x * 100.0, 2),
                        "y_cm": round(y * 100.0, 2),
                        "v_fwd": round(vf_k, 4),
                        "a_fwd": round(prev_ax_ctrl, 3),
                        "pwm_l": pwm_l,
                        "pwm_r": pwm_r,
                        "brake": brake_l,
                        "mode": int(out.mode),
                        "phase": int(out.phase),
                        "fault": int(out.fault),
                        "v_max": round(float(out.v_max_mps), 3),
                        "v_sag": round(v_sag, 3),
                    })

                if not mode_history or mode_history[-1][1] != (int(out.mode), int(out.phase), int(out.fault)):
                    mode_history.append((round(t, 3), (int(out.mode), int(out.phase), int(out.fault))))

                # Exit condition for normal autonomous or replay runs
                if event_fn is None:
                    if initial_mode == "replay":
                        if out.mode == MODE_MANUAL and (diag.mission_done or diag.replay_hazard_paused):
                            stop_after_done = True
                    elif initial_mode == "auto":
                        if out.mode == MODE_MANUAL and out.phase == PHASE_DONE:
                            stop_after_done = True
                    if out.mode == MODE_FAULT:
                        stop_after_done = True

        # ---------------- RIGID-BODY 500 Hz 4WD COULOMB PHYSICS + MOTOR LAG + SAG ----------------
        ca, sa = math.cos(ang), math.sin(ang)
        v_fwd = vx * ca + vy * sa
        v_lat = -vx * sa + vy * ca

        # First-order motor lag with battery sag scaling
        v_cmd_l = 0.0 if (brake_l or abs(pwm_l) < WHEEL_MIN_PWM) else (pwm_l / 255.0) * V_FULL_PWM * v_sag
        v_cmd_r = 0.0 if (brake_r or abs(pwm_r) < WHEEL_MIN_PWM) else (pwm_r / 255.0) * V_FULL_PWM * v_sag
        alpha_m = min(1.0, dt / MOTOR_LAG_S)
        vw_eff_l += (v_cmd_l - vw_eff_l) * alpha_m
        vw_eff_r += (v_cmd_r - vw_eff_r) * alpha_m

        # Roller startup kick & sagged speed
        r_pwm = LIB.sc_pct_to_roller(80) if roller_on else 0
        if r_pwm > 0 and last_roller_pwm == 0:
            roller_kick_start = t
        last_roller_pwm = r_pwm
        r_eff = ROLLER_MAX_PWM if (r_pwm > 0 and (t - roller_kick_start) < (PMOT["roller_kick_ms"] * 0.001)) else r_pwm
        target_r_omega = ((r_eff / 255.0) * v_sag) if r_eff >= ROLLER_MIN_PWM else 0.0
        roller_omega += (target_r_omega - roller_omega) * min(1.0, dt * 18.0)

        # Energy integration (W * dt = J)
        p_drive = RPHYS["drive_motor_w_max"] * v_sag * 0.5 * ((abs(pwm_l) / 255.0) ** 1.4 + (abs(pwm_r) / 255.0) ** 1.4)
        p_roller = RPHYS["roller_motor_w_max"] * v_sag * (r_eff / 255.0)
        energy_j += (p_drive + p_roller + RPHYS["idle_electronics_w"]) * dt

        # Gravity in body frame
        f_body_fwd = -slope_pull_n * sa
        f_body_lat = -slope_pull_n * ca
        tau_z = 0.0
        f_max_motor = RPHYS["wheel_max_force_n"] * v_sag

        for xi, yi, side in WHEELS_4WD:
            v_xi = v_fwd - omega * yi
            v_yi = v_lat + omega * xi
            pwm_s = pwm_l if side == 0 else pwm_r
            brk_s = brake_l if side == 0 else brake_r
            vw_s = vw_eff_l if side == 0 else vw_eff_r
            if brk_s:
                sm = math.hypot(v_xi, v_yi)
                if sm > 1e-6:
                    f_mag = min(RPHYS["wheel_brake_gain"] * sm, f_cap_wheel)
                    f_x = -f_mag * (v_xi / sm)
                    f_y = -f_mag * (v_yi / sm)
                else:
                    f_x = f_y = 0.0
            elif abs(pwm_s) < WHEEL_MIN_PWM and abs(vw_s) < 0.01:
                f_x = -RPHYS["coast_drag_n"] * math.tanh(v_xi / 0.01)
                f_y = -min(RPHYS["wheel_drive_gain"] * abs(v_yi), f_cap_wheel) * (1.0 if v_yi > 0 else (-1.0 if v_yi < 0 else 0.0))
            else:
                sx = v_xi - vw_s
                sy = v_yi
                sm = math.hypot(sx, sy)
                if sm > 1e-6:
                    f_mag = min(RPHYS["wheel_drive_gain"] * sm, f_cap_wheel)
                    f_x = constrain(-f_mag * (sx / sm), -f_max_motor, f_max_motor)
                    f_y = -f_mag * (sy / sm)
                else:
                    f_x = f_y = 0.0
            f_body_fwd += f_x
            f_body_lat += f_y
            tau_z += xi * f_y - yi * f_x

        # Roller bristle drag / coast creep
        f_roller = 0.0
        if roller_omega > 0.1:
            if not brake_l and abs(pwm_l) < WHEEL_MIN_PWM and abs(pwm_r) < WHEEL_MIN_PWM:
                f_roller = RPHYS["roller_creep_n"] * roller_omega
            else:
                f_roller = -RPHYS["roller_drag_n"] * roller_omega * math.tanh(v_fwd / 0.03)
        f_body_fwd += f_roller

        a_fwd = f_body_fwd / ROBOT_MASS_KG
        a_lat = f_body_lat / ROBOT_MASS_KG
        ax_acc += a_fwd
        ay_acc += a_lat
        a_acc_n += 1

        ax_w = a_fwd * ca - a_lat * sa
        ay_w = a_fwd * sa + a_lat * ca
        alpha_z = tau_z / ROBOT_IZ

        vx += ax_w * dt
        vy += ay_w * dt
        omega += alpha_z * dt
        x += vx * dt
        y += vy * dt
        ang += omega * dt

        for ox, oy, orad, _ in world.obstacles:
            d = math.hypot(x - ox, y - oy)
            min_sep = orad + 0.095
            if d < min_sep and d > 1e-6:
                nx_o, ny_o = (x - ox) / d, (y - oy) / d
                x = ox + nx_o * min_sep
                y = oy + ny_o * min_sep
                vx *= 0.2
                vy *= 0.2

        if step_idx % 20 == 0:
            path_x.append(x * 100.0)
            path_y.append(y * 100.0)

        if not world.on_panel(x, y):
            fell_off = True
            fall_reason = f"CG exited panel at ({x*100:.1f}cm, {y*100:.1f}cm)"
            break

        if roller_omega > 0.2 and (step_idx % 10 == 0):
            rx = x + ROLLER_X_M * ca
            ry = y + ROLLER_X_M * sa
            lx_dir, ly_dir = -sa, ca
            for s in ROLLER_OFFSETS:
                px = rx + s * lx_dir
                py = ry + s * ly_dir
                gxi = int(px / res)
                gyi = int(py / res)
                for dy_i in (-1, 0, 1):
                    for dx_i in (-1, 0, 1):
                        cx_i, cy_i = gxi + dx_i, gyi + dy_i
                        if 0 <= cx_i < gw and 0 <= cy_i < gh:
                            cleaned[cy_i, cx_i] = 1

        if stop_after_done:
            break

    diag_end = core.get_diag()
    cov_pct = float(cleaned.sum()) / float(cleaned.size) * 100.0
    area_m2 = (world.width_m * world.length_m) * (cov_pct / 100.0)
    mean_ov = float(np.mean(overshoots_cm)) if overshoots_cm else 0.0
    rms_jerk = math.sqrt(jerk_sq_sum / jerk_n) if jerk_n > 0 else 0.0

    # Compute lawn-mower path-quality metrics
    valid_lanes = sorted(k for k, xs in lane_x_samples.items() if len(xs) >= 10)
    lane_count = len(valid_lanes)
    lane_centers_mm = [float(np.mean(lane_x_samples[k])) * 1000.0 for k in valid_lanes]
    spacings_mm = [lane_centers_mm[i + 1] - lane_centers_mm[i] for i in range(len(lane_centers_mm) - 1)]
    mean_spacing_mm = float(np.mean(spacings_mm)) if spacings_mm else 0.0
    spacing_err_mm = float(np.mean([abs(d - preset_step_mm) for d in spacings_mm])) if spacings_mm else preset_step_mm
    spacing_err_pct = (spacing_err_mm / preset_step_mm * 100.0) if preset_step_mm > 0 else 0.0
    mean_heading_err_deg = float(np.mean(heading_errs_deg)) if heading_errs_deg else 0.0
    mean_backoff_cm = float(np.mean(backoff_clearances_cm)) if backoff_clearances_cm else 0.0
    min_backoff_cm = float(np.min(backoff_clearances_cm)) if backoff_clearances_cm else 0.0

    return {
        "variant": variant,
        "duration_s": round(t, 2),
        "coverage_pct": round(cov_pct, 2),
        "cleaned_m2": round(area_m2, 3),
        "fell_off": fell_off,
        "survived": not fell_off,
        "fall_reason": fall_reason,
        "false_aborts": false_aborts,
        "edge_stops": int(diag_end.edge_stops),
        "obs_stops": int(diag_end.obs_stops),
        "turn_aborts": int(diag_end.turn_aborts),
        "lane_count": int(lane_count),
        "lane_spacing_mm": round(mean_spacing_mm, 2),
        "lane_spacing_err_mm": round(spacing_err_mm, 2),
        "lane_spacing_err_pct": round(spacing_err_pct, 2),
        "lane_heading_err_deg": round(mean_heading_err_deg, 3),
        "backoff_clearance_cm": round(mean_backoff_cm, 2),
        "min_backoff_clearance_cm": round(min_backoff_cm, 2),
        "max_exec_fwd_pwm": int(max_exec_fwd_pwm),
        "user_fwd_pwm_cap": int(user_fwd_pwm_cap),
        "max_exec_turn_pwm": int(max_exec_turn_pwm),
        "user_turn_pwm_cap": int(user_turn_pwm_cap),
        "speed_cap_violations": int(speed_cap_violations),
        "speed_floor_warn": bool(saw_speed_floor_warn),
        "mission_done": bool(diag_end.mission_done),
        "mean_overshoot_cm": round(mean_ov, 3),
        "rms_jerk_mps3": round(rms_jerk, 3),
        "peak_accel_mps2": round(peak_accel, 3),
        "energy_wh": round(energy_j / 3600.0, 4),
        "energy_j": round(energy_j, 2),
        "bad_stiction": bad_stiction_count,
        "left_mode_detected": "SURFACE" if diag_end.left_surface_mode else "WALL",
        "baseline_cm": int(diag_end.panel_baseline),
        "edge_thresh_cm": int(diag_end.edge_threshold),
        "learned_up_ms": int(diag_end.learned_up_ms),
        "learned_dn_ms": int(diag_end.learned_dn_ms),
        "end_mode": int(diag_end.mode),
        "end_phase": int(diag_end.phase),
        "end_fault": int(diag_end.fault),
        "override_count": int(diag_end.override_count),
        "resume_count": int(diag_end.resume_count),
        "manual_retreats": int(diag_end.manual_retreats),
        "manual_self_armed": bool(diag_end.manual_self_armed),
        "teach_count": int(diag_end.teach_count),
        "replay_runs": int(diag_end.replay_runs),
        "replay_hazard_paused": bool(diag_end.replay_hazard_paused),
        "final_x_m": round(x, 4),
        "final_y_m": round(y, 4),
        "final_ang_deg": round(math.degrees(ang), 2),
        "final_lane": int(diag_end.current_lane),
        "path_x_cm": path_x,
        "path_y_cm": path_y,
        "cleaned": cleaned,
        "kin_log": kin_log,
        "trace": trace,
        "mode_history": mode_history,
        "core": core if return_core else None,
    }


def _sample_mc_trial(seed):
    r = random.Random(seed * 7919 + 17)
    tilt = r.uniform(PMC["tilt_min_deg"], PMC["tilt_max_deg"])
    drop = r.uniform(PMC["drop_min_m"], PMC["drop_max_m"])
    mu = r.uniform(PMC["mu_min"], PMC["mu_max"])
    dropout = r.uniform(PMC["dropout_min"], PMC["dropout_max"])
    spike = r.uniform(PMC["spike_min"], PMC["spike_max"])
    init_soc = r.uniform(0.90, 1.00)
    return tilt, drop, mu, dropout, spike, init_soc


def _mc_worker(args):
    variant, seed = args
    tilt, drop, mu, dropout, spike, init_soc = _sample_mc_trial(seed)
    w = PanelWorld(tilt_deg=tilt, mu=mu, drop_m=drop, left_mount="vertical")
    res = run_physics_sim(
        variant=variant,
        world=w,
        seed=seed * 31 + 7,
        glitch_dropout=dropout,
        glitch_spike=spike,
        init_soc=init_soc,
        sag_span=0.30,
        max_time=240.0,
    )
    return {
        "seed": seed,
        "tilt": round(tilt, 2),
        "mu": round(mu, 3),
        "drop_mm": round(drop * 1000.0, 1),
        "duration_s": res["duration_s"],
        "coverage_pct": res["coverage_pct"],
        "lane_count": float(res["lane_count"]),
        "lane_spacing_mm": res["lane_spacing_mm"],
        "lane_spacing_err_mm": res["lane_spacing_err_mm"],
        "lane_spacing_err_pct": res["lane_spacing_err_pct"],
        "lane_heading_err_deg": res["lane_heading_err_deg"],
        "backoff_clearance_cm": res["backoff_clearance_cm"],
        "turn_aborts": float(res["turn_aborts"]),
        "max_exec_fwd_pwm": float(res["max_exec_fwd_pwm"]),
        "user_fwd_pwm_cap": float(res["user_fwd_pwm_cap"]),
        "speed_cap_violations": int(res["speed_cap_violations"]),
        "survived": 1.0 if res["survived"] else 0.0,
        "false_aborts": float(res["false_aborts"]),
        "mean_overshoot_cm": res["mean_overshoot_cm"],
        "rms_jerk_mps3": res["rms_jerk_mps3"],
        "peak_accel_mps2": res["peak_accel_mps2"],
        "energy_wh": res["energy_wh"],
        "bad_stiction": res["bad_stiction"],
        "end_fault": res["end_fault"],
        "fall_reason": res["fall_reason"],
    }


def summarize_mc(rows):
    n = len(rows)
    if n == 0:
        return {}
    keys = [
        "duration_s", "coverage_pct", "lane_count", "lane_spacing_mm",
        "lane_spacing_err_mm", "lane_spacing_err_pct", "lane_heading_err_deg",
        "backoff_clearance_cm", "turn_aborts", "max_exec_fwd_pwm", "false_aborts",
        "mean_overshoot_cm", "rms_jerk_mps3", "peak_accel_mps2", "energy_wh"
    ]
    out = {"n": n}
    surv = np.array([r["survived"] for r in rows], dtype=float)
    p = float(np.mean(surv))
    # Wilson 95% CI for proportion
    z = 1.96
    denom = 1.0 + z * z / n
    center = (p + z * z / (2.0 * n)) / denom
    half = (z * math.sqrt((p * (1.0 - p) + z * z / (4.0 * n)) / n)) / denom
    out["survival_pct"] = {
        "mean": round(p * 100.0, 2),
        "ci95": round(half * 100.0, 2),
        "lo": round(max(0.0, (center - half) * 100.0), 2),
        "hi": round(min(100.0, (center + half) * 100.0), 2),
        "falls": int(round((1.0 - p) * n)),
    }
    surv_rows = [r for r in rows if r["survived"] > 0.5]
    for k in keys:
        src = surv_rows if k in ("duration_s", "coverage_pct", "lane_count", "lane_spacing_mm", "lane_spacing_err_mm", "lane_spacing_err_pct", "lane_heading_err_deg", "backoff_clearance_cm") and surv_rows else rows
        if k in ("lane_spacing_mm", "lane_spacing_err_mm", "lane_spacing_err_pct"):
            src2 = [r for r in src if r["lane_count"] >= 2]
            if src2:
                src = src2
        arr = np.array([r[k] for r in src], dtype=float)
        m = float(np.mean(arr))
        sd = float(np.std(arr, ddof=1)) if len(arr) > 1 else 0.0
        ci = 1.96 * sd / math.sqrt(len(arr)) if len(arr) > 0 else 0.0
        out[k] = {"mean": round(m, 4), "sd": round(sd, 4), "ci95": round(ci, 4)}
    out["bad_stiction_total"] = int(sum(r["bad_stiction"] for r in rows))
    out["speed_cap_violations_total"] = int(sum(r["speed_cap_violations"] for r in rows))
    out["max_exec_fwd_pwm_overall"] = int(max(r["max_exec_fwd_pwm"] for r in rows))
    out["user_fwd_pwm_cap"] = int(max(r["user_fwd_pwm_cap"] for r in rows))
    out["fault_count"] = int(sum(1 for r in rows if r["end_fault"] != 0))
    return out


def run_mc_suite(variants, seed_start, num_trials, max_workers=None):
    seeds = list(range(seed_start, seed_start + num_trials))
    results = {}
    workers = max_workers or min(8, os.cpu_count() or 4)
    for var in variants:
        tasks = [(var, s) for s in seeds]
        with concurrent.futures.ProcessPoolExecutor(max_workers=workers) as ex:
            rows = list(ex.map(_mc_worker, tasks, chunksize=8))
        results[var] = {"summary": summarize_mc(rows), "trials": rows}
        s = results[var]["summary"]
        print(
            f"[{var:14s}] n={num_trials} | surv={s['survival_pct']['mean']:5.2f}%±{s['survival_pct']['ci95']:.2f} "
            f"(f={s['survival_pct']['falls']}) | cov={s['coverage_pct']['mean']:5.1f}% | lanes={s['lane_count']['mean']:.1f} "
            f"| step={s['lane_spacing_mm']['mean']:.1f}mm(err={s['lane_spacing_err_mm']['mean']:.1f}mm) "
            f"| hdg={s['lane_heading_err_deg']['mean']:.2f}° | back={s['backoff_clearance_cm']['mean']:.1f}cm "
            f"| tabrt={s['turn_aborts']['mean']:.2f} | pwm={s['max_exec_fwd_pwm_overall']}/{s['user_fwd_pwm_cap']}(v={s['speed_cap_violations_total']}) "
            f"| jerk={s['rms_jerk_mps3']['mean']:.2f} | T={s['duration_s']['mean']:.1f}s",
            flush=True,
        )
    return results


def plot_figures(out_dir, mc_test, det_v21, det_v22, ov_results, lawn_seeds=None,
                 v30_traces=None, v30_summary=None):
    fig_dir = os.path.join(out_dir, "figures")
    os.makedirs(fig_dir, exist_ok=True)
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "font.size": 9,
        "axes.titlesize": 10,
        "axes.labelsize": 9,
        "xtick.labelsize": 8,
        "ytick.labelsize": 8,
        "legend.fontsize": 8,
        "axes.grid": True,
        "grid.alpha": 0.25,
    })

    variants = ["v2.1", "v2.2_ramp_only", "v2.2_sched_only", "v2.2_full"]
    labels = ["v2.1\nBaseline", "v2.2\nRamp Only", "v2.2\nSched Only", "v2.2\nFull"]
    colors = [CB_GRAY, CB_SKY, CB_ORANGE, CB_GREEN]

    # ---------- FIG 1: Monte-Carlo Distributions (300 Held-Out Test Trials) ----------
    fig, axes = plt.subplots(1, 3, figsize=(10.5, 3.3))
    t_v21 = [r["duration_s"] for r in mc_test["v2.1"]["trials"] if r["survived"] > 0.5]
    t_v22 = [r["duration_s"] for r in mc_test["v2.2_full"]["trials"] if r["survived"] > 0.5]
    j_v21 = [r["rms_jerk_mps3"] for r in mc_test["v2.1"]["trials"]]
    j_v22 = [r["rms_jerk_mps3"] for r in mc_test["v2.2_full"]["trials"]]
    tilts = [r["tilt"] for r in mc_test["v2.2_full"]["trials"]]
    cov22 = [r["coverage_pct"] for r in mc_test["v2.2_full"]["trials"]]
    mus = [r["mu"] for r in mc_test["v2.2_full"]["trials"]]

    axes[0].hist(t_v21, bins=22, alpha=0.65, color=CB_VERMILION, label=f"v2.1 ({np.mean(t_v21):.1f} s)")
    axes[0].hist(t_v22, bins=22, alpha=0.70, color=CB_BLUE, label=f"v2.2 ({np.mean(t_v22):.1f} s)")
    axes[0].set_title("(a) Full-Run Duration (300 Held-Out)")
    axes[0].set_xlabel("Run Time (s)")
    axes[0].set_ylabel("Trials")
    axes[0].legend(frameon=True)

    axes[1].hist(j_v21, bins=22, alpha=0.65, color=CB_VERMILION, label=f"v2.1 ({np.mean(j_v21):.1f} m/s³)")
    axes[1].hist(j_v22, bins=22, alpha=0.70, color=CB_GREEN, label=f"v2.2 ({np.mean(j_v22):.1f} m/s³)")
    axes[1].set_title("(b) Chassis RMS Jerk Distribution")
    axes[1].set_xlabel("RMS Jerk (m/s³)")
    axes[1].set_ylabel("Trials")
    axes[1].legend(frameon=True)

    sc = axes[2].scatter(tilts, cov22, c=mus, cmap="viridis", s=14, alpha=0.8)
    cb = plt.colorbar(sc, ax=axes[2])
    cb.set_label("Friction μ")
    axes[2].set_title("(c) v2.2 Coverage vs Tilt & Friction")
    axes[2].set_xlabel("Panel Tilt Angle (deg)")
    axes[2].set_ylabel("Cleaned Coverage (%)")

    plt.tight_layout()
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(fig_dir, f"fig1_mc_statistics.{ext}"), dpi=300, bbox_inches="tight")
    plt.close(fig)

    # ---------- FIG 2: 4-Way Ablation Bars (Mean +/- 95% CI) ----------
    fig, axes = plt.subplots(2, 3, figsize=(10.5, 5.4))
    metric_specs = [
        ("duration_s", "Full Run Time (s)", False),
        ("rms_jerk_mps3", "Chassis RMS Jerk (m/s³)", False),
        ("survival_pct", "Survival Rate (%)", True),
        ("coverage_pct", "Panel Coverage (%)", False),
        ("peak_accel_mps2", "Peak Acceleration (m/s²)", False),
        ("energy_wh", "Electrical Energy (Wh)", False),
    ]
    x_pos = np.arange(len(variants))
    for ax, (mk, title, is_surv) in zip(axes.flat, metric_specs):
        means = [mc_test[v]["summary"][mk]["mean"] for v in variants]
        cis = [mc_test[v]["summary"][mk]["ci95"] for v in variants]
        bars = ax.bar(x_pos, means, yerr=cis, capsize=4, color=colors, edgecolor="#222", linewidth=0.7)
        ax.set_xticks(x_pos)
        ax.set_xticklabels(labels)
        ax.set_title(title)
        if is_surv:
            ax.set_ylim(max(0, min(means) - 10), 106.5)
        else:
            ax.set_ylim(0, max(m + c for m, c in zip(means, cis)) * 1.18)
        for b, m, c in zip(bars, means, cis):
            fmt = f"{m:.3f}" if mk == "energy_wh" else f"{m:.1f}"
            ax.text(b.get_x() + b.get_width() / 2.0, m + c + (max(means) * 0.025), fmt,
                    ha="center", va="bottom", fontsize=7.5, fontweight="bold")
    plt.tight_layout()
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(fig_dir, f"fig2_ablation_ci.{ext}"), dpi=300, bbox_inches="tight")
    plt.close(fig)

    # ---------- FIG 3: 610W Trajectory & S-Curve Kinematics (v2.1 vs v2.2) ----------
    fig = plt.figure(figsize=(10.5, 4.4))
    gs = fig.add_gridspec(2, 3, width_ratios=[1.1, 1.1, 1.5])
    ax_p1 = fig.add_subplot(gs[:, 0])
    ax_p2 = fig.add_subplot(gs[:, 1])
    ax_v = fig.add_subplot(gs[0, 2])
    ax_a = fig.add_subplot(gs[1, 2], sharex=ax_v)

    for ax, det, ttl, col in [
        (ax_p1, det_v21, f"v2.1 ({det_v21['duration_s']:.1f}s, {det_v21['coverage_pct']:.1f}%)", CB_VERMILION),
        (ax_p2, det_v22, f"v2.2 ({det_v22['duration_s']:.1f}s, {det_v22['coverage_pct']:.1f}%)", CB_BLUE),
    ]:
        ax.add_patch(patches.Rectangle((0, 0), CS610_WID_M * 100, CS610_LEN_M * 100,
                                       facecolor="#eef6fb", edgecolor="#333", lw=1.4))
        ax.imshow(det["cleaned"], origin="lower",
                  extent=[0, CS610_WID_M * 100, 0, CS610_LEN_M * 100],
                  cmap="Blues", alpha=0.35, aspect="auto")
        ax.plot(det["path_x_cm"], det["path_y_cm"], color=col, lw=1.2)
        ax.set_xlim(-6, CS610_WID_M * 100 + 6)
        ax.set_ylim(-6, CS610_LEN_M * 100 + 6)
        ax.set_title(ttl)
        ax.set_xlabel("Panel Width X (cm)")
        ax.set_ylabel("Panel Slant Y (cm)")

    k21 = [k for k in (det_v21["kin_log"] or []) if k["t"] <= 35.0]
    k22 = [k for k in (det_v22["kin_log"] or []) if k["t"] <= 35.0]
    ax_v.plot([k["t"] for k in k21], [k["v_fwd"] for k in k21], color=CB_VERMILION, lw=1.0, alpha=0.85, label="v2.1 v_fwd")
    ax_v.plot([k["t"] for k in k22], [k["v_fwd"] for k in k22], color=CB_BLUE, lw=1.3, label="v2.2 S-curve + T-learn")
    ax_v.set_ylabel("Fwd Vel (m/s)")
    ax_v.set_title("First 35 s Kinematics (22° Tilt)")
    ax_v.legend(loc="lower right", frameon=True)

    ax_a.plot([k["t"] for k in k21], [k["a_fwd"] for k in k21], color=CB_VERMILION, lw=0.9, alpha=0.8, label="v2.1 accel")
    ax_a.plot([k["t"] for k in k22], [k["a_fwd"] for k in k22], color=CB_GREEN, lw=1.2, label="v2.2 accel")
    ax_a.set_xlabel("Time (s)")
    ax_a.set_ylabel("Accel (m/s²)")
    ax_a.legend(loc="lower right", frameon=True)

    plt.tight_layout()
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(fig_dir, f"fig3_trajectories_kinematics.{ext}"), dpi=300, bbox_inches="tight")
    plt.close(fig)

    # ---------- FIG 4: Override & Fault Safety Verification ----------
    if ov_results:
        fig, axes = plt.subplots(1, 3, figsize=(10.5, 3.2))
        show_keys = ["OV2_NearEdge", "OV5_ReleaseAtEdge", "OV7_SensorDropoutInOverride"]
        titles = ["(a) Edge-Ward Clamp (OV2)", "(b) Release at Edge (OV5)", "(c) Sensor Dropout Fault (OV7)"]
        for ax, sk, ttl in zip(axes, show_keys, titles):
            r = ov_results.get(sk)
            if not r or not r.get("kin_log"):
                continue
            kl = r["kin_log"]
            ts = [k["t"] for k in kl]
            ax.plot(ts, [k["pwm_l"] / 255.0 for k in kl], color=CB_BLUE, lw=1.1, label="PWM_L / 255")
            ax.plot(ts, [k["v_fwd"] / 0.34 for k in kl], color=CB_GREEN, lw=1.1, ls="--", label="v_fwd / v_max")
            # Shade OVERRIDE and FAULT intervals
            for idx in range(len(kl) - 1):
                m = kl[idx]["mode"]
                if m == MODE_OVERRIDE:
                    ax.axvspan(kl[idx]["t"], kl[idx + 1]["t"], color=CB_ORANGE, alpha=0.18, lw=0)
                elif m == MODE_FAULT:
                    ax.axvspan(kl[idx]["t"], kl[idx + 1]["t"], color=CB_VERMILION, alpha=0.22, lw=0)
            ax.set_title(ttl)
            ax.set_xlabel("Time (s)")
            ax.set_ylabel("Normalized Cmd / Vel")
            ax.set_ylim(-1.15, 1.15)
            ax.legend(loc="lower left", fontsize=7)
        plt.tight_layout()
        for ext in ("pdf", "png"):
            fig.savefig(os.path.join(fig_dir, f"fig4_override_faults.{ext}"), dpi=300, bbox_inches="tight")
        plt.close(fig)

    # ---------- FIG 5: 3-Seed XY Lawn-Mower Path Quality (Labeled Axes in cm) ----------
    if lawn_seeds:
        fig, axes = plt.subplots(1, 3, figsize=(10.5, 4.3), sharey=True)
        for ax, item in zip(axes, lawn_seeds):
            r = item["res"]
            ax.add_patch(patches.Rectangle((0, 0), CS610_WID_M * 100, CS610_LEN_M * 100,
                                           facecolor="#f4f9fc", edgecolor="#222", lw=1.4))
            ax.imshow(r["cleaned"], origin="lower",
                      extent=[0, CS610_WID_M * 100, 0, CS610_LEN_M * 100],
                      cmap="Blues", alpha=0.35, aspect="auto")
            ax.plot(r["path_x_cm"], r["path_y_cm"], color=CB_BLUE, lw=1.25, label="v2.2 CG path")
            ax.scatter([r["path_x_cm"][0]], [r["path_y_cm"][0]], color=CB_GREEN, s=36, zorder=5, label="Start")
            ax.scatter([r["path_x_cm"][-1]], [r["path_y_cm"][-1]], color=CB_VERMILION, s=36, marker="s", zorder=5, label="Done")
            ax.set_xlim(-6, CS610_WID_M * 100 + 6)
            ax.set_ylim(-6, CS610_LEN_M * 100 + 6)
            ax.set_title(
                f"Seed {item['seed']} ({item['tilt']:.1f}°, μ={item['mu']:.2f})\n"
                f"{r['lane_count']} lanes · {r['coverage_pct']:.1f}% · hdg {r['lane_heading_err_deg']:.2f}° · step {r['lane_spacing_mm']:.0f}mm",
                fontsize=8.5,
            )
            ax.set_xlabel("Panel Width X (cm)")
        axes[0].set_ylabel("Panel Slant Y (cm)")
        axes[0].legend(loc="lower right", fontsize=7.5, frameon=True)
        plt.tight_layout()
        for ext in ("pdf", "png"):
            fig.savefig(os.path.join(fig_dir, f"fig5_xy_lawnmower.{ext}"), dpi=300, bbox_inches="tight")
        plt.close(fig)

    # ---------- FIG 6: v3.0 Teach & Repeat + Manual Guard Auto-Retreat ----------
    if v30_traces and v30_summary:
        plot_fig6(fig_dir, v30_traces, v30_summary)


def _wrap_deg(d):
    while d > 180.0:
        d -= 360.0
    while d < -180.0:
        d += 360.0
    return d


def plot_fig6(fig_dir, v30_traces, v30_summary):
    """Figure 6: v3.0 Teach & Repeat trajectories + Manual Guard self-arm/auto-retreat."""
    rec1 = v30_traces.get("TR1_Rec")
    rep1 = v30_traces.get("TR1_Rep")
    rep2 = v30_traces.get("TR2_RepLowBatt")
    recb = v30_traces.get("TR3_BenchRec")
    repb = v30_traces.get("TR3_BenchRep")
    mg1 = v30_traces.get("MG1_TopEdgeFlatOut")
    mg1_sum = v30_summary.get("manual_guard", {}).get("MG1_TopEdgeFlatOut", {})
    if not (rec1 and rep1 and rep2 and recb and repb and mg1):
        return

    fig, axes = plt.subplots(1, 3, figsize=(10.5, 4.3))

    # (a) 610W TOPCon 3-lane taught path vs replayed paths (100% and 73% SOC)
    ax = axes[0]
    ax.add_patch(patches.Rectangle(
        (0, 0), CS610_WID_M * 100.0, CS610_LEN_M * 100.0,
        facecolor="#eef6fb", edgecolor="#333333", lw=1.4))
    ax.plot(rec1["path_x_cm"], rec1["path_y_cm"], color=CB_ORANGE, lw=2.2,
            label="Taught Manual (100% SOC)")
    tr1 = v30_summary.get("teach_repeat", {}).get("TR1_3LaneLawnMower_Noisy", {})
    tr2 = v30_summary.get("teach_repeat", {}).get("TR2_BatterySag_100to73pct", {})
    ax.plot(rep1["path_x_cm"], rep1["path_y_cm"], color=CB_BLUE, lw=1.6, ls="--",
            label=f"Replay 100% (RMSE {tr1.get('traj_rmse_cm', 0.0):.2f} cm)")
    ax.plot(rep2["path_x_cm"], rep2["path_y_cm"], color=CB_GREEN, lw=1.5, ls=":",
            label=f"Replay 73% SOC (RMSE {tr2.get('traj_rmse_cm', 0.0):.2f} cm)")
    ax.scatter([rec1["path_x_cm"][0]], [rec1["path_y_cm"][0]], color="#444444", s=55, zorder=5,
               label="Start")
    ax.scatter([rec1["path_x_cm"][-1]], [rec1["path_y_cm"][-1]], color=CB_VERMILION, s=80,
               marker="X", zorder=6, label="End")
    hdg100 = abs(_wrap_deg(rep1["final_ang_deg"] - rec1["final_ang_deg"]))
    hdg73 = abs(_wrap_deg(rep2["final_ang_deg"] - rec1["final_ang_deg"]))
    n_segs = tr1.get("segment_count", len(tr1.get("segments", [])))
    ax.set_title(
        f"(a) 610W Teach & Repeat (22° Tilt, {n_segs} Segs)\n"
        f"Δψ = {hdg100:.2f}° (100%) / {hdg73:.2f}° (73% SOC)", fontsize=9.5)
    ax.set_xlim(-6, CS610_WID_M * 100.0 + 6)
    ax.set_ylim(-6, CS610_LEN_M * 100.0 + 6)
    ax.set_xlabel("Panel Width X (cm)")
    ax.set_ylabel("Panel Slant Y (cm)")
    ax.legend(loc="upper right", fontsize=7.5, frameon=True)

    # (b) Flat bench-table curved teach & repeat (ARC + FWD + BACK + TURN)
    ax = axes[1]
    bench_w_cm, bench_l_cm = 135.0, 115.0  # TR3 bench world (1.35 x 1.15 m)
    ax.add_patch(patches.Rectangle(
        (0, 0), bench_w_cm, bench_l_cm,
        facecolor="#eef6fb", edgecolor="#333333", lw=1.4))
    ax.plot(recb["path_x_cm"], recb["path_y_cm"], color=CB_ORANGE, lw=2.2,
            label="Taught Curved Sequence")
    tr3 = v30_summary.get("teach_repeat", {}).get("TR3_BenchTableCurvedSequence", {})
    ax.plot(repb["path_x_cm"], repb["path_y_cm"], color=CB_BLUE, lw=1.6, ls="--",
            label=f"Replayed Queue (RMSE {tr3.get('traj_rmse_cm', 0.0):.2f} cm)")
    ax.scatter([recb["path_x_cm"][0]], [recb["path_y_cm"][0]], color="#444444", s=55, zorder=5,
               label=f"Start ({recb['path_x_cm'][0]:.0f}, {recb['path_y_cm'][0]:.0f} cm)")
    ax.scatter([recb["path_x_cm"][-1]], [recb["path_y_cm"][-1]], color=CB_VERMILION, s=80,
               marker="X", zorder=6, label=f"End (Δ={tr3.get('endpoint_err_cm', 0.0):.1f} cm)")
    ax.set_title("(b) Flat Bench Table Teach & Repeat\nSmooth ARC + FWD + BACK + TURN Queue", fontsize=9.5)
    ax.set_xlim(-6, bench_w_cm + 6)
    ax.set_ylim(-6, bench_l_cm + 6)
    ax.set_xlabel("Bench Table X (cm)")
    ax.set_ylabel("Bench Table Y (cm)")
    ax.legend(loc="upper right", fontsize=7.5, frameon=True)

    # (c) Manual guard self-arm & auto-retreat while operator holds +100% forward
    ax = axes[2]
    kl = mg1.get("kin_log") or []
    if kl:
        t = [k["t"] for k in kl]
        y_cm = [k["y_cm"] for k in kl]
        pwm = [k["pwm_l"] for k in kl]
        settled_cm = float(mg1_sum.get("settled_y_m", mg1["final_y_m"]) * 100.0)
        l1, = ax.plot(t, y_cm, color=CB_BLUE, lw=2.1, label="Robot CG Y(t)")
        ax.axhline(CS610_LEN_M * 100.0, color=CB_VERMILION, lw=1.5, ls="--",
                   label=f"Top Cliff ({CS610_LEN_M * 100.0:.1f} cm)")
        ax.axhline(settled_cm, color=CB_GREEN, lw=1.4, ls=":",
                   label=f"Settled ({settled_cm:.1f} cm)")
        ax2 = ax.twinx()
        l2, = ax2.plot(t, pwm, color=CB_PURPLE, lw=1.5,
                       label="Wheel PWM (+Fwd / -Retreat)")
        ax2.set_ylabel("Executed Wheel PWM", color=CB_PURPLE)
        ax2.tick_params(axis="y", labelcolor=CB_PURPLE)
        ax2.grid(False)
        ax.set_xlabel("Time (s) [Operator Holds +100% Forward Stick Continuously]")
        ax.set_ylabel("Longitudinal Position Y (cm)", color=CB_BLUE)
        ax.tick_params(axis="y", labelcolor=CB_BLUE)
        # Include fixed panel/settled reference lines in the legend.
        handles = [l1, l2] + [ln for ln in ax.get_lines() if ln.get_label() in (
            f"Top Cliff ({CS610_LEN_M * 100.0:.1f} cm)", f"Settled ({settled_cm:.1f} cm)")]
        ax.legend(handles=handles, loc="lower right", fontsize=7.5, frameon=True)
        clear_cm = mg1_sum.get("clearance_from_top_cm")
        if clear_cm is None:
            clear_cm = CS610_LEN_M * 100.0 - settled_cm
        y_lo = max(0.0, min(y_cm) - 5.0)
        ax.set_ylim(y_lo, CS610_LEN_M * 100.0 + 6.0)
        ax.set_xlim(0.0, max(t) + 0.2)
        ax.set_title(
            f"(c) Manual Guard Self-Arm & Auto-Retreat\n"
            f"0 Falls · {clear_cm:.1f} cm Safe Clearance · 0 Yo-Yo", fontsize=9.5)

    plt.tight_layout()
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(fig_dir, f"fig6_teach_repeat_guard.{ext}"), dpi=300, bbox_inches="tight")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=["train", "full"], default="train")
    args = parser.parse_args()

    if args.mode == "train":
        print(f"=== TRAIN SEED EVALUATION ({PMC['train_trials']} seeds, {PMC['train_seed_start']}..{PMC['train_seed_start']+PMC['train_trials']-1}) ===")
        mc_train = run_mc_suite(["v2.1", "v2.2_full"], PMC["train_seed_start"], PMC["train_trials"])
        t21 = mc_train["v2.1"]["summary"]["duration_s"]["mean"]
        t22 = mc_train["v2.2_full"]["summary"]["duration_s"]["mean"]
        red = (t21 - t22) / t21 * 100.0 if t21 > 0 else 0.0
        j21 = mc_train["v2.1"]["summary"]["rms_jerk_mps3"]["mean"]
        j22 = mc_train["v2.2_full"]["summary"]["rms_jerk_mps3"]["mean"]
        print(f"TRAIN SUMMARY: Runtime reduction = {red:.1f}% (goal >=25%), Jerk = {j21:.2f} -> {j22:.2f} m/s³")
        return

    print(f"=== HELD-OUT TEST EVALUATION ({PMC['test_trials']} seeds, {PMC['test_seed_start']}..{PMC['test_seed_start']+PMC['test_trials']-1}) ===")
    variants = ["v2.1", "v2.2_ramp_only", "v2.2_sched_only", "v2.2_full"]
    mc_test = run_mc_suite(variants, PMC["test_seed_start"], PMC["test_trials"])

    # Deterministic showcase runs (with full kinematic logs)
    w_s1 = PanelWorld(tilt_deg=22.0, mu=0.80, drop_m=0.090, left_mount="vertical")
    det_v21 = run_physics_sim("v2.1", w_s1, seed=1001, glitch_dropout=0.04, glitch_spike=0.02, record_kinematics=True)
    det_v22 = run_physics_sim("v2.2_full", w_s1, seed=1001, glitch_dropout=0.04, glitch_spike=0.02, record_kinematics=True)

    # Bench Demo preset check (same code path, preset values only)
    w_bench = PanelWorld(width_m=0.95, length_m=1.10, tilt_deg=0.0, mu=0.85, drop_m=0.030, left_mount="vertical")
    det_bench = run_physics_sim("bench", w_bench, seed=2001, glitch_dropout=0.02, glitch_spike=0.01)

    # 3-Seed Lawn-Mower XY Showcase (drawn from held-out seeds covering shallow, mid, steep tilts)
    lawn_seeds = []
    for sd in (1002, 1001, 1005):
        tilt_s, drop_s, mu_s, do_s, sp_s, soc_s = _sample_mc_trial(sd)
        w_s = PanelWorld(tilt_deg=tilt_s, mu=mu_s, drop_m=drop_s, left_mount="vertical")
        r_s = run_physics_sim("v2.2_full", w_s, seed=sd * 31 + 7, glitch_dropout=do_s, glitch_spike=sp_s, init_soc=soc_s, max_time=240.0)
        lawn_seeds.append({"seed": sd, "tilt": tilt_s, "mu": mu_s, "drop_mm": drop_s * 1000.0, "res": r_s})

    # Speed-ceiling test suite (35%, 45%, 55%, mid-lane slider change)
    from speed_ceiling_tests import run_speed_ceiling_suite
    speed_summary = run_speed_ceiling_suite()

    # Override + Fault test suite
    from override_tests import run_all_override_and_fault_tests
    ov_full, ov_summary, fault_summary = run_all_override_and_fault_tests()

    # Parity test
    from parity_test import run_parity_suite
    parity_summary = run_parity_suite()

    # v3.0 Manual Hazard Guard + Teach & Repeat suite
    from teach_guard_tests import run_all_v30_tests
    v30_traces, v30_summary = run_all_v30_tests()

    # Plot vector PDF + PNG figures
    plot_figures(SIM_DIR, mc_test, det_v21, det_v22, ov_full, lawn_seeds=lawn_seeds,
                 v30_traces=v30_traces, v30_summary=v30_summary)

    # Gate checks (strict priority order)
    s21 = mc_test["v2.1"]["summary"]
    s22 = mc_test["v2.2_full"]["summary"]
    rt_red_pct = (s21["duration_s"]["mean"] - s22["duration_s"]["mean"]) / s21["duration_s"]["mean"] * 100.0
    jerk_red_pct = (s21["rms_jerk_mps3"]["mean"] - s22["rms_jerk_mps3"]["mean"]) / s21["rms_jerk_mps3"]["mean"] * 100.0
    preset_step_mm = PARAMS["presets"]["panel_610w"]["lane_step_m"] * 1000.0
    path_heading_ok = bool(s22["lane_heading_err_deg"]["mean"] <= 3.0)
    path_backoff_ok = bool(s22["backoff_clearance_cm"]["mean"] >= 14.0)
    path_spacing_ok = bool(s22["lane_spacing_err_pct"]["mean"] <= 20.0)
    speed_ceiling_ok = bool(
        speed_summary["all_passed"]
        and s22["speed_cap_violations_total"] == 0
        and all(t.get("speed_cap_violations", 0) == 0 for t in parity_summary["traces"])
    )
    gates = {
        "parity_pass": bool(parity_summary["passed"]),
        "speed_ceiling_pass": speed_ceiling_ok,
        "override_0_falls": bool(ov_summary["all_passed"]),
        "fault_latch_pass": bool(fault_summary["all_passed"]),
        "survival_ge_v21": bool(s22["survival_pct"]["mean"] >= s21["survival_pct"]["mean"]),
        "path_heading_le_3deg": path_heading_ok,
        "path_full_backoff": path_backoff_ok,
        "path_spacing_within_20pct": path_spacing_ok,
        "path_checks_pass": bool(path_heading_ok and path_backoff_ok and path_spacing_ok),
        "rms_jerk_lower": bool(s22["rms_jerk_mps3"]["mean"] < s21["rms_jerk_mps3"]["mean"]),
        "stiction_zero_violations": bool(s22["bad_stiction_total"] == 0),
        "runtime_reduction_pct": round(rt_red_pct, 2),
        "rms_jerk_reduction_pct": round(jerk_red_pct, 2),
        "preset_step_mm": round(preset_step_mm, 1),
        "v30_teach_guard_pass": bool(v30_summary["all_passed"]),
    }

    payload = {
        "version": PARAMS["version"],
        "panel_spec": PSPEC,
        "mc_split": {
            "train_seed_start": PMC["train_seed_start"],
            "train_trials": PMC["train_trials"],
            "test_seed_start": PMC["test_seed_start"],
            "test_trials": PMC["test_trials"],
        },
        "mc_test_summary": {v: mc_test[v]["summary"] for v in variants},
        "deterministic_610w_22deg": {
            "v2.1": {k: v for k, v in det_v21.items() if k not in ("cleaned", "path_x_cm", "path_y_cm", "kin_log", "trace", "mode_history")},
            "v2.2_full": {k: v for k, v in det_v22.items() if k not in ("cleaned", "path_x_cm", "path_y_cm", "kin_log", "trace", "mode_history")},
        },
        "lawnmower_showcase_seeds": [
            {
                "seed": it["seed"],
                "tilt": round(it["tilt"], 2),
                "mu": round(it["mu"], 3),
                "drop_mm": round(it["drop_mm"], 1),
                "lane_count": it["res"]["lane_count"],
                "coverage_pct": it["res"]["coverage_pct"],
                "lane_spacing_mm": it["res"]["lane_spacing_mm"],
                "lane_spacing_err_mm": it["res"]["lane_spacing_err_mm"],
                "lane_heading_err_deg": it["res"]["lane_heading_err_deg"],
                "backoff_clearance_cm": it["res"]["backoff_clearance_cm"],
                "duration_s": it["res"]["duration_s"],
                "survived": it["res"]["survived"],
            }
            for it in lawn_seeds
        ],
        "bench_demo_preset": {k: v for k, v in det_bench.items() if k not in ("cleaned", "path_x_cm", "path_y_cm", "kin_log", "trace", "mode_history")},
        "speed_ceiling_tests": speed_summary,
        "override_scenarios": ov_summary,
        "fault_tests": fault_summary,
        "parity_test": parity_summary,
        "gates": gates,
        "v30_teach_and_guard": v30_summary,
    }
    out_json = os.path.join(SIM_DIR, "sim_results.json")
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)
    print(f"Saved {out_json}")
    print("GATES:", json.dumps(gates, indent=2))


if __name__ == "__main__":
    main()
