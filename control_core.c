/*
 * SolarCleaner v3.0 — Arduino-Free Control Core (Implementation)
 * Portable C99 module shared directly between ESP32-S3 firmware and Python 500 Hz twin.
 * Includes:
 *   - 20 ms critically damped jerk-limited S-curve ramp & strict [0, 90..255] stiction map
 *   - Always-on safety supervisor (0 ms pre-brake, multi-ping confirm, physics v_max cap)
 *   - Hard user speed ceiling & lawn-mower Boustrophedon autopilot
 *   - Self-arming Manual-Mode Active Hazard Guard with automatic safe retreat
 *   - Drift-corrected Teach & Repeat (Record & Replay) segment queue
 */

#include "control_core.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define SC_PI_F 3.14159265358979323846f

static inline float sc_clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline int32_t sc_clampi(int32_t v, int32_t lo, int32_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

SC_API int32_t sc_median3(int32_t a, int32_t b, int32_t c) {
    int32_t t;
    if (a > b) { t = a; a = b; b = t; }
    if (b > c) { t = b; b = c; c = t; }
    if (a > b) { t = a; a = b; b = t; }
    return b;
}

SC_API int32_t sc_pct_to_wheel(int32_t pct) {
    if (pct <= 0) return 0;
    if (pct > 100) pct = 100;
    return SC_MOTOR_WHEEL_MIN + ((pct - 1) * (SC_MOTOR_MAX_PWM - SC_MOTOR_WHEEL_MIN)) / 99;
}

/* Direct PWM% ceiling: pct% of MAX_PWM (255), clamped up to WHEEL_MIN=90 with warning flag */
SC_API int32_t sc_pct_to_pwm_v22(int32_t pct, uint8_t* floor_warn) {
    if (pct <= 0) {
        if (floor_warn) *floor_warn = 0;
        return 0;
    }
    if (pct > 100) pct = 100;
    int32_t raw = (int32_t)lroundf((float)pct * (float)SC_MOTOR_MAX_PWM / 100.0f);
    if (raw < SC_MOTOR_WHEEL_MIN) {
        if (floor_warn) *floor_warn = 1;
        return SC_MOTOR_WHEEL_MIN;
    }
    if (floor_warn) *floor_warn = 0;
    return sc_clampi(raw, SC_MOTOR_WHEEL_MIN, SC_MOTOR_MAX_PWM);
}

static inline int32_t sc_auto_pwm(const ScCore* st, int32_t pct, uint8_t* warn) {
    if (st->cfg.legacy_v21_mode) {
        if (warn) *warn = 0;
        return sc_pct_to_wheel(pct);
    }
    return sc_pct_to_pwm_v22(pct, warn);
}

static inline float sc_estimate_vsag(const ScInput* in) {
    if (in->vbat_mv > 6000) {
        float denom = (float)(SC_MOTOR_BATTERY_FULL_MV - 6720);
        if (denom < 100.0f) denom = 1680.0f;
        float frac = ((float)in->vbat_mv - 6720.0f) / denom;
        return sc_clampf(SC_MOTOR_BATTERY_SAG_MIN_SCALE + (1.0f - SC_MOTOR_BATTERY_SAG_MIN_SCALE) * frac,
                         SC_MOTOR_BATTERY_SAG_MIN_SCALE, 1.0f);
    }
    return 0.90f; /* nominal pack when VBAT ADC is unwired */
}

static inline float sc_estimate_omega_dps(const ScCore* st) {
    if (st->cfg.tilt_deg < 3.0f) {
        return SC_SCHEDULER_TURN_OMEGA_FULL_DPS * 0.895f; /* flat glass full lateral scrub */
    }
    float th = st->cfg.tilt_deg * (SC_PI_F / 180.0f);
    float mu = (st->cfg.mu_est > 0.35f) ? st->cfg.mu_est : 0.75f;
    float r = tanf(th) / mu;
    float disc = 1.0f - SC_SCHEDULER_TURN_COULOMB_K * r * r;
    if (disc < 0.38f) disc = 0.38f;
    return SC_SCHEDULER_TURN_OMEGA_FULL_DPS * sqrtf(disc);
}

SC_API int32_t sc_pct_to_roller(int32_t pct) {
    if (pct <= 0) return 0;
    if (pct > 100) pct = 100;
    return SC_MOTOR_ROLLER_MIN + ((pct - 1) * (SC_MOTOR_ROLLER_MAX - SC_MOTOR_ROLLER_MIN)) / 99;
}

/* Guaranteed 0 or [WHEEL_MIN..MAX_PWM] (with sign), NEVER 1..89 */
SC_API int32_t sc_stiction_map(float u) {
    float au = fabsf(u);
    if (au < SC_MOTOR_STICTION_ZERO_EPS) return 0;
    if (au > (float)SC_MOTOR_MAX_PWM) au = (float)SC_MOTOR_MAX_PWM;
    float frac = (au - SC_MOTOR_STICTION_ZERO_EPS) /
                 ((float)SC_MOTOR_MAX_PWM - SC_MOTOR_STICTION_ZERO_EPS);
    int32_t mag = (int32_t)lroundf((float)SC_MOTOR_WHEEL_MIN +
                  frac * (float)(SC_MOTOR_MAX_PWM - SC_MOTOR_WHEEL_MIN));
    mag = sc_clampi(mag, SC_MOTOR_WHEEL_MIN, SC_MOTOR_MAX_PWM);
    return (u >= 0.0f) ? mag : -mag;
}

/* Inverse mapping: desired hardware PWM -> continuous S-curve command u */
static float sc_pwm_to_u(int32_t pwm) {
    int32_t ap = (pwm < 0) ? -pwm : pwm;
    if (ap < SC_MOTOR_WHEEL_MIN) return 0.0f;
    if (ap > SC_MOTOR_MAX_PWM) ap = SC_MOTOR_MAX_PWM;
    float frac = (float)(ap - SC_MOTOR_WHEEL_MIN) /
                 (float)(SC_MOTOR_MAX_PWM - SC_MOTOR_WHEEL_MIN);
    float mag = SC_MOTOR_STICTION_ZERO_EPS +
                frac * ((float)SC_MOTOR_MAX_PWM - SC_MOTOR_STICTION_ZERO_EPS);
    return (pwm >= 0) ? mag : -mag;
}

/* Safe-speed cap: v_max = sqrt(2 * a_brake(tilt, mu) * (d_front - margin - v * latency)) */
SC_API float sc_compute_vmax(float tilt_deg, float mu_est, uint8_t uphill,
                             float d_front_m, float v_est_mps) {
    float th = tilt_deg * (SC_PI_F / 180.0f);
    float a_brake = SC_SAFETY_GRAVITY_MPS2 *
                    (mu_est * cosf(th) + (uphill ? sinf(th) : -sinf(th)));
    if (a_brake < 0.25f) a_brake = 0.25f;
    float v_pos = (v_est_mps > 0.0f) ? v_est_mps : 0.0f;
    float d_eff = d_front_m - SC_SAFETY_STOP_MARGIN_M - v_pos * SC_SAFETY_SENSOR_LATENCY_S;
    if (d_eff <= 0.0f) return 0.0f;
    return sqrtf(2.0f * a_brake * d_eff);
}

/* Critically damped jerk-limited 2nd-order S-curve profiler (20 ms tick) */
static void sc_ramp_axis(float* u, float* a, float target, float dt, float a_max, float j_max) {
    if (dt <= 0.0f) return;
    /* Breakaway across stiction zero-band cleanly from rest to prevent slope free-fall */
    if (fabsf(*u) < SC_MOTOR_STICTION_ZERO_EPS && fabsf(target) >= SC_MOTOR_STICTION_ZERO_EPS) {
        *u = (target > 0.0f) ? SC_MOTOR_STICTION_ZERO_EPS : -SC_MOTOR_STICTION_ZERO_EPS;
        *a = 0.0f;
    }
    float e = target - *u;
    if (fabsf(e) <= 0.5f && fabsf(*a) <= j_max * dt) {
        *u = target;
        *a = 0.0f;
        return;
    }
    float a_des = sqrtf(2.0f * j_max * fabsf(e));
    if (a_des > a_max) a_des = a_max;
    if (e < 0.0f) a_des = -a_des;

    float da = a_des - *a;
    float max_da = j_max * dt;
    da = sc_clampf(da, -max_da, max_da);
    float a_next = sc_clampf(*a + da, -a_max, a_max);
    float u_next = *u + 0.5f * (*a + a_next) * dt;

    /* Strictly prevent overshoot past constant target in either direction */
    if ((e >= 0.0f && u_next >= target) || (e <= 0.0f && u_next <= target)) {
        u_next = target;
        a_next = 0.0f;
    }
    if ((e > 0.0f && u_next < *u) || (e < 0.0f && u_next > *u)) {
        if (fabsf(e) <= 2.0f) {
            u_next = target;
            a_next = 0.0f;
        }
    }
    *u = sc_clampf(u_next, -(float)SC_MOTOR_MAX_PWM, (float)SC_MOTOR_MAX_PWM);
    *a = a_next;
}

static void sc_reset_ramp(ScCore* st) {
    st->u_l = 0.0f; st->a_l = 0.0f;
    st->u_r = 0.0f; st->a_r = 0.0f;
    st->u_pre_l = 0.0f; st->u_pre_r = 0.0f;
    st->in_pre_brake = 0;
    st->v_est_mps = 0.0f;
}

static void sc_reset_hazards(ScCore* st, uint32_t front_cnt, uint32_t left_cnt) {
    st->edge_hits = 0;
    st->obs_hits = 0;
    st->last_f_seen = front_cnt;
    st->urgent_front_confirm = 0;
    st->front_hazard_pre = 0;
    st->front_hazard_conf = 0;
    st->front_hazard_is_obs = 0;
    st->left_edge_streak = 0;
    st->last_l_seen = left_cnt;
    st->left_cliff_abort = 0;
}

static void sc_freeze_auto(ScCore* st, uint32_t now_ms) {
    st->has_frozen_auto = 1;
    st->has_frozen_replay = 0;
    st->frozen_phase = st->phase;
    st->frozen_next_phase = st->next_phase;
    st->frozen_elapsed_ms = (now_ms >= st->phase_start_ms) ? (now_ms - st->phase_start_ms) : 0;
    st->frozen_lane = st->current_lane;
    st->frozen_cycles_left = st->cycles_left;
    st->frozen_turn_right = st->turn_right;
    st->frozen_up_ms = st->learned_up_ms;
    st->frozen_dn_ms = st->learned_dn_ms;
    st->frozen_lane_equiv_ms = st->lane_dist_equiv_ms;
    st->frozen_lane_active_ms = st->lane_active_ms;
    st->frozen_roller_on = st->roller_on;
}

static void sc_freeze_replay(ScCore* st, uint32_t now_ms) {
    st->has_frozen_replay = 1;
    st->has_frozen_auto = 0;
    st->frozen_rep_idx = st->replay_idx;
    st->frozen_rep_sub = st->rep_sub;
    st->frozen_rep_dist_m = st->rep_dist_m;
    st->frozen_rep_turn_deg = st->rep_turn_deg;
    st->frozen_rep_el_ms = (now_ms >= st->rep_phase_start_ms) ? (now_ms - st->rep_phase_start_ms) : 0;
    st->frozen_roller_on = st->roller_on;
}

static void sc_restore_auto(ScCore* st, uint32_t now_ms, uint8_t force_back) {
    st->current_lane = st->frozen_lane;
    st->cycles_left = st->frozen_cycles_left;
    st->turn_right = st->frozen_turn_right;
    st->learned_up_ms = st->frozen_up_ms;
    st->learned_dn_ms = st->frozen_dn_ms;
    st->learned_lane_ms = st->turn_right ? st->learned_up_ms : st->learned_dn_ms;
    st->roller_on = st->cal_valid ? st->frozen_roller_on : 0;

    if (force_back) {
        st->phase = SC_PHASE_BACK;
        st->next_phase = SC_PHASE_TURN1;
        st->phase_start_ms = now_ms;
        st->abort_after_back = (st->cycles_left <= 1) ? 1 : 0;
        st->back_for_edge_retry = 0;
        st->back_prog_m = 0.0f;
        st->back_clear_pings = 0;
        st->lane_dist_equiv_ms = 0.0f;
        st->lane_active_ms = 0;
    } else {
        st->phase = st->frozen_phase;
        st->next_phase = st->frozen_next_phase;
        st->phase_start_ms = (now_ms >= st->frozen_elapsed_ms) ? (now_ms - st->frozen_elapsed_ms) : now_ms;
        st->lane_dist_equiv_ms = st->frozen_lane_equiv_ms;
        st->lane_active_ms = st->frozen_lane_active_ms;
    }
    st->auto_active = 1;
    st->mode = SC_MODE_AUTO;
    st->has_frozen_auto = 0;
    st->post_override_safe_back = 1;
    st->resume_count++;
}

static void sc_restore_replay(ScCore* st, uint32_t now_ms, uint32_t front_cnt, uint8_t force_retreat) {
    st->replay_idx = st->frozen_rep_idx;
    st->rep_dist_m = st->frozen_rep_dist_m;
    st->rep_turn_deg = st->frozen_rep_turn_deg;
    st->roller_on = st->frozen_roller_on;
    if (force_retreat) {
        st->rep_sub = SC_REP_RETREAT;
        st->rep_phase_start_ms = now_ms;
        st->rep_retreat_abort_after = 0;
        st->rep_retreat_advance_next = 0;
        st->rep_retreat_last_f = front_cnt;
        st->rep_retreat_clear_pings = 0;
        st->rep_retreat_prog_m = 0.0f;
        st->rep_retreat_post_clear_m = 0.0f;
    } else {
        st->rep_sub = st->frozen_rep_sub;
        st->rep_phase_start_ms = now_ms; /* fresh timeout allowance after manual override */
        st->rep_settle_f_seen = front_cnt;
    }
    st->replay_active = 1;
    st->mode = SC_MODE_REPLAY;
    st->has_frozen_replay = 0;
    st->resume_count++;
}

static void sc_latch_fault(ScCore* st, ScFaultCode code, uint32_t now_ms) {
    if (st->mode == SC_MODE_FAULT && st->fault == code) {
        st->fault_cause_active = 1;
        return;
    }
    if (st->mode == SC_MODE_AUTO) {
        sc_freeze_auto(st, now_ms);
        st->fault_paused_auto = 1;
    } else if (st->mode == SC_MODE_REPLAY) {
        sc_freeze_replay(st, now_ms);
        st->fault_paused_replay = 1;
    } else if (st->mode == SC_MODE_OVERRIDE) {
        if (st->has_frozen_auto)   st->fault_paused_auto = 1;
        if (st->has_frozen_replay) st->fault_paused_replay = 1;
    }
    st->mode = SC_MODE_FAULT;
    st->fault = code;
    st->fault_cause_active = 1;
    st->roller_on = 0;
}

/* ---------------- v3.0 TEACH & REPEAT HELPERS ---------------- */
static void sc_teach_reset_open(ScCore* st) {
    st->rec_has_open = 0;
    st->rec_in_tail = 0;
    st->rec_arc_fwd_sign = 0;
    st->rec_arc_trn_sign = 0;
    memset(&st->rec_open, 0, sizeof(st->rec_open));
    st->rec_u_l_wsum = 0.0f;
    st->rec_u_r_wsum = 0.0f;
    st->rec_w_total = 0.0f;
    st->rec_net_dist_m = 0.0f;
    st->rec_net_turn_deg = 0.0f;
    st->rec_left_sum = 0;
    st->rec_left_cnt = 0;
}

static void sc_teach_commit_open(ScCore* st) {
    if (!st->rec_has_open) return;
    st->rec_open.target_dist_m = fabsf(st->rec_net_dist_m);
    st->rec_open.target_turn_deg = fabsf(st->rec_net_turn_deg);
    if (st->rec_w_total > 1e-4f) {
        st->rec_open.cmd_u_l = sc_clampf(st->rec_u_l_wsum / st->rec_w_total,
                                         -(float)SC_MOTOR_MAX_PWM, (float)SC_MOTOR_MAX_PWM);
        st->rec_open.cmd_u_r = sc_clampf(st->rec_u_r_wsum / st->rec_w_total,
                                         -(float)SC_MOTOR_MAX_PWM, (float)SC_MOTOR_MAX_PWM);
    }
    if (st->rec_open.kind == SC_SEG_FWD && st->rec_left_cnt >= 3) {
        int32_t avg_l = (st->rec_left_sum + st->rec_left_cnt / 2) / st->rec_left_cnt;
        st->rec_open.ref_left_cm = (uint8_t)sc_clampi(avg_l, 1, 250);
    } else {
        st->rec_open.ref_left_cm = 0;
    }

    uint8_t meaningful = 0;
    if (st->rec_open.end_on_hazard) {
        meaningful = 1;
    } else if (st->rec_open.dur_ms >= (uint32_t)SC_TEACH_MIN_SEG_MS) {
        if (st->rec_open.target_dist_m >= SC_TEACH_MIN_SEG_DIST_M ||
            st->rec_open.target_turn_deg >= SC_TEACH_MIN_SEG_TURN_DEG) {
            meaningful = 1;
        }
    }

    if (meaningful && st->teach_count < SC_TEACH_MAX_SEGMENTS) {
        st->teach_segs[st->teach_count++] = st->rec_open;
    }
    sc_teach_reset_open(st);
}

static void sc_teach_open_seg(ScCore* st, ScSegKind kind, uint8_t roller_on,
                              int8_t arc_fwd_sign, int8_t arc_trn_sign, uint32_t left_cnt) {
    sc_teach_reset_open(st);
    st->rec_has_open = 1;
    st->rec_in_tail = 0;
    st->rec_arc_fwd_sign = arc_fwd_sign;
    st->rec_arc_trn_sign = arc_trn_sign;
    st->rec_open.kind = (uint8_t)kind;
    st->rec_open.roller_on = roller_on ? 1 : 0;
    st->rec_last_l_seen = left_cnt;
}

static ScSegKind sc_classify_maneuver(float fwd, float trn, int8_t* arc_f_sign, int8_t* arc_t_sign) {
    float af = fabsf(fwd);
    float at = fabsf(trn);
    float eps = SC_MOTOR_STICTION_ZERO_EPS;
    *arc_f_sign = (fwd >= 0.0f) ? 1 : -1;
    *arc_t_sign = (trn >= 0.0f) ? 1 : -1;
    if (af < eps && at < eps) return SC_SEG_IDLE;
    if (af < eps && at >= eps) {
        return (trn > 0.0f) ? SC_SEG_TURN_R : SC_SEG_TURN_L;
    }
    if (at <= SC_TEACH_ARC_RATIO_THRESH * af) {
        return (fwd > 0.0f) ? SC_SEG_FWD : SC_SEG_BACK;
    }
    return SC_SEG_ARC;
}

static void sc_teach_record_tick(ScCore* st, const ScInput* in,
                                 int32_t prev_pwm_l, int32_t prev_pwm_r,
                                 int32_t cur_pwm_l, int32_t cur_pwm_r,
                                 float u_tgt_l, float u_tgt_r,
                                 float raw_fwd, float raw_trn,
                                 uint32_t dt_ms, float dt) {
    if (!st->teach_recording || st->mode != SC_MODE_MANUAL || dt_ms == 0) return;

    float v_sag = sc_estimate_vsag(in);
    float omega_dps = sc_estimate_omega_dps(st);

    /* Determine current active command kind (ignoring single-ping front_hazard_pre glitches!) */
    int8_t af_s = 0, at_s = 0;
    ScSegKind cmd_kind = SC_SEG_IDLE;
    if (st->manual_retreat_active) {
        if ((in->now_ms >= st->manual_retreat_start_ms) &&
            (in->now_ms - st->manual_retreat_start_ms) >= 120) {
            cmd_kind = SC_SEG_BACK;
        } else {
            cmd_kind = SC_SEG_IDLE;
        }
    } else if (st->front_hazard_pre && !st->front_hazard_conf && st->rec_has_open) {
        /* Single-ping unconfirmed pre-brake glitch: keep open segment alive without splitting! */
        cmd_kind = (ScSegKind)st->rec_open.kind;
        af_s = st->rec_arc_fwd_sign;
        at_s = st->rec_arc_trn_sign;
    } else if (st->manual_block_fwd && raw_fwd > 0.0f && fabsf(raw_trn) < SC_MOTOR_STICTION_ZERO_EPS) {
        cmd_kind = SC_SEG_IDLE;
    } else {
        float eff_fwd = (st->manual_block_fwd && raw_fwd > 0.0f) ? 0.0f : raw_fwd;
        cmd_kind = sc_classify_maneuver(eff_fwd, raw_trn, &af_s, &at_s);
    }

    /* Integrate ZOH executed displacement/yaw over elapsed dt */
    float net_pwm = 0.5f * (float)(prev_pwm_l + prev_pwm_r);
    float diff_pwm = 0.5f * (float)(prev_pwm_l - prev_pwm_r);
    float d_net_m = (net_pwm / (float)SC_MOTOR_MAX_PWM) * SC_MOTOR_V_FRESH_PWM_MPS * v_sag * dt;
    float d_yaw_deg = (diff_pwm / (float)SC_MOTOR_MAX_PWM) * omega_dps * v_sag * dt;

    if (st->rec_has_open) {
        uint8_t same_seg = 0;
        if (cmd_kind == (ScSegKind)st->rec_open.kind) {
            if (cmd_kind != SC_SEG_ARC ||
                (af_s == st->rec_arc_fwd_sign && at_s == st->rec_arc_trn_sign)) {
                same_seg = 1;
            }
        }
        if (cmd_kind == SC_SEG_IDLE) {
            /* Capture decelerating S-curve stop tail until wheels reach rest */
            st->rec_in_tail = 1;
            st->rec_net_dist_m += d_net_m;
            st->rec_net_turn_deg += d_yaw_deg;
            st->rec_open.dur_ms += dt_ms;
            if (cur_pwm_l == 0 && cur_pwm_r == 0 && prev_pwm_l == 0 && prev_pwm_r == 0) {
                sc_teach_commit_open(st);
            }
            return;
        }
        if (!same_seg) {
            /* Attribute elapsed dt to finishing segment before opening new maneuver */
            st->rec_net_dist_m += d_net_m;
            st->rec_net_turn_deg += d_yaw_deg;
            st->rec_open.dur_ms += dt_ms;
            sc_teach_commit_open(st);
            sc_teach_open_seg(st, cmd_kind, st->roller_on, af_s, at_s, in->left_read_count);
        } else {
            st->rec_in_tail = 0;
            st->rec_net_dist_m += d_net_m;
            st->rec_net_turn_deg += d_yaw_deg;
            st->rec_open.dur_ms += dt_ms;
            if (st->roller_on) st->rec_open.roller_on = 1;
        }
    } else {
        if (cmd_kind == SC_SEG_IDLE) return;
        sc_teach_open_seg(st, cmd_kind, st->roller_on, af_s, at_s, in->left_read_count);
        st->rec_net_dist_m += d_net_m;
        st->rec_net_turn_deg += d_yaw_deg;
        st->rec_open.dur_ms += dt_ms;
    }

    /* Accumulate cubic-weighted target (u_tgt_l, u_tgt_r) so cruise plateau dominates over manual stop feathering */
    if (st->rec_has_open && !st->rec_in_tail && !(st->front_hazard_pre && !st->front_hazard_conf)) {
        float umag = fmaxf(fabsf(u_tgt_l), fabsf(u_tgt_r));
        if (umag >= SC_MOTOR_STICTION_ZERO_EPS) {
            float w = dt * umag * umag * umag;
            st->rec_u_l_wsum += u_tgt_l * w;
            st->rec_u_r_wsum += u_tgt_r * w;
            st->rec_w_total += w;
        }
        /* Sample glitch-free left distance reference along straight FWD segments */
        if (st->rec_open.kind == SC_SEG_FWD && in->left_read_count != st->rec_last_l_seen) {
            st->rec_last_l_seen = in->left_read_count;
            if (in->raw_l >= 2 && in->raw_l < 45 && in->dist_l >= 2 && in->dist_l < 45 &&
                abs(in->raw_l - in->dist_l) <= 2) {
                st->rec_left_sum += in->dist_l;
                st->rec_left_cnt++;
            }
        }
    }
}

SC_API void sc_core_teach_clear(ScCore* st) {
    st->teach_recording = 0;
    st->teach_count = 0;
    st->replay_active = 0;
    st->replay_hazard_paused = 0;
    st->replay_idx = 0;
    sc_teach_reset_open(st);
    memset(st->teach_segs, 0, sizeof(st->teach_segs));
    if (st->mode == SC_MODE_REPLAY) {
        st->mode = SC_MODE_MANUAL;
    }
}

SC_API uint8_t sc_core_teach_start_record(ScCore* st, uint32_t now_ms) {
    if (st->mode == SC_MODE_FAULT) return 0;
    if (st->mode == SC_MODE_AUTO || st->mode == SC_MODE_REPLAY || st->mode == SC_MODE_OVERRIDE) {
        sc_core_stop(st, now_ms);
    }
    sc_core_teach_clear(st);
    st->teach_recording = 1;
    st->mission_done = 0;
    return 1;
}

SC_API int32_t sc_core_teach_stop_record(ScCore* st, uint32_t now_ms) {
    (void)now_ms;
    if (st->teach_recording) {
        sc_teach_commit_open(st);
        st->teach_recording = 0;
    }
    return st->teach_count;
}

SC_API int32_t sc_core_teach_count(const ScCore* st) {
    return st->teach_count;
}

SC_API uint8_t sc_core_teach_get_seg(const ScCore* st, int32_t idx, ScTeachSeg* seg_out) {
    if (idx < 0 || idx >= st->teach_count || !seg_out) return 0;
    *seg_out = st->teach_segs[idx];
    return 1;
}

SC_API uint8_t sc_core_teach_load_segs(ScCore* st, const ScTeachSeg* segs, int32_t count) {
    if (!segs || count <= 0 || count > SC_TEACH_MAX_SEGMENTS) return 0;
    sc_core_teach_clear(st);
    memcpy(st->teach_segs, segs, (size_t)count * sizeof(ScTeachSeg));
    st->teach_count = count;
    return 1;
}

SC_API uint8_t sc_core_teach_start_replay(ScCore* st, uint32_t now_ms,
                                          uint32_t front_cnt, uint32_t left_cnt,
                                          uint8_t loop) {
    if (st->teach_recording) {
        sc_core_teach_stop_record(st, now_ms);
    }
    if (st->teach_count <= 0 || st->mode == SC_MODE_FAULT) return 0;

    st->auto_active = 0;
    st->has_frozen_auto = 0;
    st->has_frozen_replay = 0;
    st->fault_paused_auto = 0;
    st->fault_paused_replay = 0;
    st->manual_retreat_active = 0;
    st->manual_block_fwd = 0;
    st->mission_done = 0;
    st->replay_active = 1;
    st->replay_loop = loop ? 1 : 0;
    st->replay_hazard_paused = 0;
    st->replay_idx = 0;
    st->rep_dist_m = 0.0f;
    st->rep_turn_deg = 0.0f;
    st->rep_phase_start_ms = now_ms;
    st->rep_settle_f_seen = front_cnt;
    st->last_f_rx_ms = now_ms;
    st->last_tick_ms = now_ms;
    st->consec_999_f = 0;
    st->consec_stuck_close_f = 0;
    st->edge_guard_fail_cnt = 0;
    st->mode = SC_MODE_REPLAY;
    st->replay_runs++;

    sc_reset_hazards(st, front_cnt, left_cnt);
    sc_reset_ramp(st);

    if (st->edge_armed) {
        st->rep_sub = SC_REP_SETTLE;
        st->roller_on = st->teach_segs[0].roller_on;
    } else {
        /* Run fast motionless calibration once before replay if not yet armed */
        st->rep_sub = SC_REP_CAL;
        st->roller_on = 0;
        st->cal_sum = 0; st->cal_count = 0; st->cal_min = 9999; st->cal_max = 0;
        st->cal_last_f_seen = front_cnt;
        st->cal_warmup_f = SC_SAFETY_CAL_WARMUP_PINGS;
        st->cal_l_sum = 0; st->cal_l_count = 0; st->cal_l_min = 9999; st->cal_l_max = 0;
        st->cal_last_l_seen = left_cnt;
        st->cal_warmup_l = SC_SAFETY_CAL_WARMUP_PINGS;
    }
    return 1;
}

static uint8_t sc_seg_needs_corner_settle(ScSegKind prev_k, ScSegKind next_k) {
    if (prev_k == next_k && (prev_k == SC_SEG_FWD || prev_k == SC_SEG_ARC)) return 0;
    if ((prev_k == SC_SEG_FWD && next_k == SC_SEG_ARC) ||
        (prev_k == SC_SEG_ARC && next_k == SC_SEG_FWD)) {
        return 0; /* smooth mid-lane steering curve without stopping */
    }
    return 1;
}

static void sc_replay_advance(ScCore* st, uint32_t now_ms, uint32_t front_cnt) {
    ScSegKind prev_k = (ScSegKind)st->teach_segs[st->replay_idx].kind;
    st->replay_idx++;
    st->rep_dist_m = 0.0f;
    st->rep_turn_deg = 0.0f;
    if (st->replay_idx >= st->teach_count) {
        if (st->replay_loop) {
            st->replay_idx = 0;
            st->rep_sub = SC_REP_SETTLE;
            st->rep_phase_start_ms = now_ms;
            st->rep_settle_f_seen = front_cnt;
            st->roller_on = st->teach_segs[0].roller_on;
        } else {
            st->replay_active = 0;
            st->rep_sub = SC_REP_DONE;
            st->roller_on = 0;
            st->mission_done = 1;
            st->mode = SC_MODE_MANUAL;
        }
        return;
    }
    ScSegKind next_k = (ScSegKind)st->teach_segs[st->replay_idx].kind;
    st->roller_on = st->teach_segs[st->replay_idx].roller_on;
    st->rep_phase_start_ms = now_ms;
    st->rep_settle_f_seen = front_cnt;
    if (sc_seg_needs_corner_settle(prev_k, next_k)) {
        st->rep_sub = SC_REP_SETTLE;
    } else {
        st->rep_sub = SC_REP_RUN;
    }
}

/* ---------------- LIFECYCLE & DIAGNOSTICS ---------------- */
SC_API uint32_t sc_core_sizeof(void) {
    return (uint32_t)sizeof(ScCore);
}

SC_API void sc_core_get_diag(const ScCore* st, ScDiag* d) {
    memset(d, 0, sizeof(*d));
    d->mode = (int32_t)st->mode;
    d->phase = (int32_t)st->phase;
    d->fault = (int32_t)st->fault;
    d->fault_cause_active = st->fault_cause_active;
    d->cal_valid = st->cal_valid;
    d->edge_armed = st->edge_armed;
    d->left_surface_mode = st->left_surface_mode;
    d->has_frozen_auto = st->has_frozen_auto;
    d->turn_right = st->turn_right;
    d->ov_sub = (uint8_t)st->ov_sub;
    d->mission_done = st->mission_done;
    d->speed_floor_warn = st->speed_floor_warn;
    d->current_lane = st->current_lane;
    d->cycles_left = st->cycles_left;
    d->panel_baseline = st->panel_baseline;
    d->edge_threshold = st->edge_threshold;
    d->obstacle_threshold = st->obstacle_threshold;
    d->left_baseline = st->left_baseline;
    d->left_edge_threshold = st->left_edge_threshold;
    d->learned_up_ms = st->learned_up_ms;
    d->learned_dn_ms = st->learned_dn_ms;
    d->learned_lane_ms = st->learned_lane_ms;
    d->edge_stops = st->edge_stops;
    d->obs_stops = st->obs_stops;
    d->override_count = st->override_count;
    d->resume_count = st->resume_count;
    d->turn_aborts = st->turn_aborts;
    d->frozen_lane = st->frozen_lane;
    d->frozen_phase = (int32_t)st->frozen_phase;
    d->manual_self_armed = st->manual_self_armed;
    d->manual_retreat_active = st->manual_retreat_active;
    d->manual_block_fwd = st->manual_block_fwd;
    d->teach_recording = st->teach_recording;
    d->replay_active = st->replay_active;
    d->replay_loop = st->replay_loop;
    d->replay_sub = (uint8_t)st->rep_sub;
    d->replay_hazard_paused = st->replay_hazard_paused;
    d->teach_count = st->teach_count;
    d->replay_idx = st->replay_idx;
    d->manual_retreats = st->manual_retreats;
    d->replay_runs = st->replay_runs;
}

SC_API void sc_config_preset_610w(ScConfig* cfg) {
    memset(cfg, 0, sizeof(*cfg));
    cfg->max_fwd_ms  = SC_PRESETS_PANEL_610W_MAX_FWD_MS;
    cfg->back_ms     = SC_PRESETS_PANEL_610W_BACK_MS;
    cfg->turn90_ms   = SC_PRESETS_PANEL_610W_TURN90_MS;
    cfg->shift_ms    = SC_PRESETS_PANEL_610W_SHIFT_MS;
    cfg->lane_step_m = SC_PRESETS_PANEL_610W_LANE_STEP_M;
    cfg->speed_pct   = SC_PRESETS_PANEL_610W_SPEED_PCT;
    cfg->turn_pct    = SC_PRESETS_PANEL_610W_TURN_PCT;
    cfg->total_lanes = SC_PRESETS_PANEL_610W_TOTAL_LANES;
    cfg->drive_pct   = SC_PRESETS_PANEL_610W_SPEED_PCT;
    cfg->roller_pct  = 80;
    cfg->tilt_deg    = SC_SAFETY_NOMINAL_TILT_DEG;
    cfg->mu_est      = SC_SAFETY_MU_EST;
    cfg->enable_scurve = 1;
    cfg->enable_fast_sched = 1;
    cfg->legacy_v21_mode = 0;
}

SC_API void sc_config_preset_bench(ScConfig* cfg) {
    sc_config_preset_610w(cfg);
    cfg->max_fwd_ms  = SC_PRESETS_BENCH_DEMO_MAX_FWD_MS;
    cfg->back_ms     = SC_PRESETS_BENCH_DEMO_BACK_MS;
    cfg->turn90_ms   = SC_PRESETS_BENCH_DEMO_TURN90_MS;
    cfg->shift_ms    = SC_PRESETS_BENCH_DEMO_SHIFT_MS;
    cfg->lane_step_m = SC_PRESETS_BENCH_DEMO_LANE_STEP_M;
    cfg->speed_pct   = SC_PRESETS_BENCH_DEMO_SPEED_PCT;
    cfg->turn_pct    = SC_PRESETS_BENCH_DEMO_TURN_PCT;
    cfg->total_lanes = SC_PRESETS_BENCH_DEMO_TOTAL_LANES;
    cfg->drive_pct   = SC_PRESETS_BENCH_DEMO_SPEED_PCT;
}

SC_API void sc_config_preset_v21(ScConfig* cfg) {
    sc_config_preset_610w(cfg);
    cfg->max_fwd_ms  = SC_PRESETS_V21_BASELINE_MAX_FWD_MS;
    cfg->back_ms     = SC_PRESETS_V21_BASELINE_BACK_MS;
    cfg->turn90_ms   = SC_PRESETS_V21_BASELINE_TURN90_MS;
    cfg->shift_ms    = SC_PRESETS_V21_BASELINE_SHIFT_MS;
    cfg->lane_step_m = SC_PRESETS_V21_BASELINE_LANE_STEP_M;
    cfg->speed_pct   = SC_PRESETS_V21_BASELINE_SPEED_PCT;
    cfg->turn_pct    = SC_PRESETS_V21_BASELINE_TURN_PCT;
    cfg->total_lanes = SC_PRESETS_V21_BASELINE_TOTAL_LANES;
    cfg->drive_pct   = 80;
    cfg->enable_scurve = 0;
    cfg->enable_fast_sched = 0;
    cfg->legacy_v21_mode = 1;
}

SC_API void sc_core_init(ScCore* st, const ScConfig* cfg) {
    memset(st, 0, sizeof(*st));
    if (cfg) st->cfg = *cfg;
    else     sc_config_preset_610w(&st->cfg);
    st->mode = SC_MODE_MANUAL;
    st->fault = SC_FAULT_NONE;
    st->phase = SC_PHASE_DONE;
    st->next_phase = SC_PHASE_DONE;
    st->rep_sub = SC_REP_DONE;
    st->edge_threshold = 12;
    st->obstacle_threshold = 3;
    st->left_edge_threshold = 10;
    st->left_obstacle_threshold = 3;
    st->cal_min = 9999;
    st->cal_l_min = 9999;
}

SC_API void sc_core_invalidate_cal(ScCore* st) {
    st->cal_valid = 0;
    st->edge_armed = 0;
    st->manual_self_armed = 0;
    st->manual_left_armed = 0;
    st->man_f_n = 0;
    st->man_l_n = 0;
    st->learned_up_ms = 0;
    st->learned_dn_ms = 0;
    st->learned_lane_ms = 0;
}

SC_API void sc_core_set_speed_pct(ScCore* st, int32_t speed_pct) {
    int32_t prev = st->cfg.speed_pct;
    st->cfg.speed_pct = sc_clampi(speed_pct, 10, 100);
    if (st->cfg.speed_pct < prev) {
        st->slider_decel_ms = 320;
    }
    uint8_t warn = 0;
    (void)sc_auto_pwm(st, st->cfg.speed_pct, &warn);
    st->speed_floor_warn = warn;
}

SC_API void sc_core_set_turn_pct(ScCore* st, int32_t turn_pct) {
    st->cfg.turn_pct = sc_clampi(turn_pct, 30, 100);
}

SC_API void sc_core_start_auto(ScCore* st, uint32_t now_ms, uint32_t front_cnt, uint32_t left_cnt) {
    if (st->teach_recording) {
        sc_core_teach_stop_record(st, now_ms);
    }
    st->replay_active = 0;
    st->replay_hazard_paused = 0;
    st->has_frozen_replay = 0;
    st->fault_paused_replay = 0;
    st->manual_retreat_active = 0;
    st->manual_block_fwd = 0;

    st->mode = SC_MODE_AUTO;
    st->fault = SC_FAULT_NONE;
    st->fault_cause_active = 0;
    st->fault_paused_auto = 0;
    st->auto_active = 1;
    st->mission_done = 0;
    st->has_frozen_auto = 0;
    st->cycles_left = st->cfg.total_lanes;
    st->current_lane = 1;
    st->turn_right = 1;
    st->abort_after_back = 0;
    st->back_for_edge_retry = 0;
    st->turn_edge_retries = 0;
    st->turn_aborts = 0;
    st->saved_turn_prog_deg = 0.0f;
    st->retry_return_phase = SC_PHASE_TURN1;
    st->back_prog_m = 0.0f;
    st->back_clear_pings = 0;
    st->back_last_f_seen = front_cnt;
    st->shift_prog_m = 0.0f;
    st->lane_dist_equiv_ms = 0.0f;
    st->lane_active_ms = 0;
    st->stall_ms = 0;
    st->consec_999_f = 0;
    st->consec_stuck_close_f = 0;
    st->edge_guard_fail_cnt = 0;
    st->last_f_rx_ms = now_ms;
    st->last_tick_ms = now_ms;
    uint8_t warn = 0;
    (void)sc_auto_pwm(st, st->cfg.speed_pct, &warn);
    st->speed_floor_warn = warn;
    sc_reset_hazards(st, front_cnt, left_cnt);
    sc_reset_ramp(st);

    /* Calibrate once (when fast_sched enabled and previous motionless calibration is valid) */
    if (!st->cfg.legacy_v21_mode && st->cfg.enable_fast_sched && st->cal_valid) {
        st->edge_armed = 1;
        st->roller_on = 1;
        st->phase = SC_PHASE_FWD;
        st->phase_start_ms = now_ms;
        st->learned_lane_ms = st->learned_up_ms;
        return;
    }

    /* Fresh motionless braked calibration */
    st->cal_valid = 0;
    st->manual_self_armed = 0;
    st->manual_left_armed = 0;
    st->edge_armed = 0;
    st->roller_on = 0;
    st->panel_baseline = 0;
    st->phase = SC_PHASE_CAL;
    st->phase_start_ms = now_ms;

    st->cal_sum = 0; st->cal_count = 0; st->cal_min = 9999; st->cal_max = 0;
    st->cal_last_f_seen = front_cnt;
    st->cal_warmup_f = SC_SAFETY_CAL_WARMUP_PINGS;

    st->cal_l_sum = 0; st->cal_l_count = 0; st->cal_l_min = 9999; st->cal_l_max = 0;
    st->cal_last_l_seen = left_cnt;
    st->cal_warmup_l = SC_SAFETY_CAL_WARMUP_PINGS;
}

SC_API void sc_core_stop(ScCore* st, uint32_t now_ms) {
    if (st->teach_recording) {
        sc_core_teach_stop_record(st, now_ms);
    }
    st->auto_active = 0;
    st->replay_active = 0;
    st->replay_hazard_paused = 0;
    st->mission_done = 0;
    st->has_frozen_auto = 0;
    st->has_frozen_replay = 0;
    st->fault_paused_auto = 0;
    st->fault_paused_replay = 0;
    st->manual_retreat_active = 0;
    st->manual_block_fwd = 0;
    st->fault = SC_FAULT_NONE;
    st->fault_cause_active = 0;
    st->mode = SC_MODE_MANUAL;
    st->phase = SC_PHASE_DONE;
    st->next_phase = SC_PHASE_DONE;
    st->rep_sub = SC_REP_DONE;
    st->roller_on = 0;
    st->urgent_front_confirm = 0;
    st->front_hazard_pre = 0;
    st->front_hazard_conf = 0;
    st->edge_hits = 0;
    st->obs_hits = 0;
    st->left_edge_streak = 0;
    st->left_cliff_abort = 0;
    st->consec_999_f = 0;
    st->consec_stuck_close_f = 0;
    st->edge_guard_fail_cnt = 0;
    st->last_tick_ms = now_ms;
    sc_reset_ramp(st);
}

SC_API uint8_t sc_core_resume(ScCore* st, uint32_t now_ms, uint32_t front_cnt, uint32_t left_cnt) {
    if (st->mode == SC_MODE_FAULT) {
        if (st->fault_cause_active) return 0; /* refuse resume while fault cause persists */
        ScFaultCode prev_fault = st->fault;
        st->fault = SC_FAULT_NONE;
        st->consec_999_f = 0;
        st->consec_stuck_close_f = 0;
        st->edge_guard_fail_cnt = 0;
        st->stall_ms = 0;
        st->last_f_rx_ms = now_ms;
        sc_reset_hazards(st, front_cnt, left_cnt);
        sc_reset_ramp(st);

        if (prev_fault == SC_FAULT_CAL_INVALID) {
            if (st->fault_paused_replay && st->teach_count > 0) {
                st->fault_paused_replay = 0;
                return sc_core_teach_start_replay(st, now_ms, front_cnt, left_cnt, st->replay_loop);
            }
            sc_core_start_auto(st, now_ms, front_cnt, left_cnt);
            return 1;
        }
        if (st->fault_paused_auto && st->has_frozen_auto) {
            st->fault_paused_auto = 0;
            uint8_t at_edge = (st->front_hazard_pre || st->front_hazard_conf) ? 1 : 0;
            sc_restore_auto(st, now_ms, at_edge);
            return 1;
        }
        if (st->fault_paused_replay && st->has_frozen_replay) {
            st->fault_paused_replay = 0;
            uint8_t at_edge = (st->front_hazard_pre || st->front_hazard_conf) ? 1 : 0;
            sc_restore_replay(st, now_ms, front_cnt, at_edge);
            return 1;
        }
        st->mode = SC_MODE_MANUAL;
        return 1;
    }

    if (st->mode == SC_MODE_OVERRIDE && (st->has_frozen_auto || st->has_frozen_replay)) {
        st->ov_sub = SC_OV_RECHECK;
        st->ov_state_ms = now_ms;
        st->ov_recheck_f_seen = front_cnt;
        return 1;
    }

    if (st->mode == SC_MODE_MANUAL && !st->auto_active && !st->replay_active) {
        sc_core_start_auto(st, now_ms, front_cnt, left_cnt);
        return 1;
    }
    return 0;
}

/* Always-on Safety Supervisor: runs every tick in ALL modes */
static void sc_safety_supervisor(ScCore* st, const ScInput* in) {
    uint32_t now = in->now_ms;
    uint8_t in_cal = ((st->mode == SC_MODE_AUTO && st->phase == SC_PHASE_CAL) ||
                      (st->mode == SC_MODE_REPLAY && st->rep_sub == SC_REP_CAL)) ? 1 : 0;

    /* 1. Front sensor update + live manual self-arming + dropout / stuck-close tracking */
    if (in->front_read_count != st->last_f_seen) {
        st->last_f_seen = in->front_read_count;
        st->last_f_rx_ms = now;

        if (in->raw_f == 999) st->consec_999_f++;
        else                  st->consec_999_f = 0;

        if (in->raw_f <= 1) st->consec_stuck_close_f++;
        else                st->consec_stuck_close_f = 0;

        /* Automatic live surface self-arming in Manual Mode (no A_CAL required!) */
        if (!st->edge_armed && !st->cfg.legacy_v21_mode && !in_cal) {
            int32_t req_f = sc_clampi(SC_MANUAL_GUARD_ARM_FRONT_PINGS, 3, 8);
            if (in->raw_f >= SC_SAFETY_CAL_MIN_BASELINE_CM &&
                in->raw_f <= SC_MANUAL_GUARD_ARM_MAX_DIST_CM) {
                st->man_f_buf[st->man_f_idx % req_f] = in->raw_f;
                st->man_f_idx++;
                if (st->man_f_n < req_f) st->man_f_n++;
                if (st->man_f_n >= req_f) {
                    int32_t mn = 9999, mx = 0, sm = 0;
                    for (int32_t i = 0; i < req_f; i++) {
                        int32_t v = st->man_f_buf[i];
                        if (v < mn) mn = v;
                        if (v > mx) mx = v;
                        sm += v;
                    }
                    int32_t spread_f = mx - mn;
                    if (spread_f <= SC_MANUAL_GUARD_ARM_MAX_SPREAD_CM) {
                        st->panel_baseline = (sm + req_f / 2) / req_f;
                        int32_t edge_m = sc_clampi(spread_f + 2,
                                                   SC_SAFETY_EDGE_MARGIN_MIN_CM,
                                                   SC_SAFETY_EDGE_MARGIN_MAX_CM);
                        st->edge_threshold = st->panel_baseline + edge_m;
                        int32_t obs_m = (spread_f + 2 > 2) ? (spread_f + 2) : 2;
                        st->obstacle_threshold = st->panel_baseline - obs_m;
                        if (st->obstacle_threshold < 1) st->obstacle_threshold = 1;
                        if (st->obstacle_threshold >= st->panel_baseline - 1) {
                            st->obstacle_threshold = (st->panel_baseline - 2 >= 1)
                                ? (st->panel_baseline - 2) : 1;
                        }
                        if (!st->manual_left_armed) {
                            st->left_surface_mode = 0;
                            st->left_obstacle_threshold = SC_SAFETY_LEFT_WALL_CM;
                        }
                        st->edge_armed = 1;
                        st->manual_self_armed = 1;
                        st->edge_hits = 0;
                        st->obs_hits = 0;
                    }
                }
            } else {
                st->man_f_n = 0;
                st->man_f_idx = 0;
            }
        }

        if (st->edge_armed) {
            int32_t edge_req = (in->raw_f == 999) ? SC_SAFETY_EDGE_CONFIRM_999 : SC_SAFETY_EDGE_CONFIRM_SOLID;
            int32_t obs_req  = (in->raw_f <= 2)   ? SC_SAFETY_OBS_CONFIRM_CLOSE : SC_SAFETY_OBS_CONFIRM_SOLID;
            uint8_t edge_now = (in->raw_f == 999) || (in->raw_f >= st->edge_threshold);
            uint8_t obs_now  = (in->raw_f <= st->obstacle_threshold);

            st->edge_hits = edge_now ? (st->edge_hits + 1) : 0;
            st->obs_hits  = obs_now  ? (st->obs_hits  + 1) : 0;

            if (st->edge_hits >= edge_req || st->obs_hits >= obs_req) {
                st->front_hazard_conf = 1;
                st->front_hazard_pre = 0;
                st->front_hazard_is_obs = (st->obs_hits >= obs_req) ? 1 : 0;
                st->urgent_front_confirm = 0;
            } else if (st->edge_hits > 0 || st->obs_hits > 0) {
                st->front_hazard_pre = 1;
                st->front_hazard_conf = 0;
                st->urgent_front_confirm = 1;
            } else {
                st->front_hazard_pre = 0;
                st->front_hazard_conf = 0;
                st->urgent_front_confirm = 0;
            }
        } else {
            /* Before surface arming, guard direct obstacle contact (<= 2 cm) */
            uint8_t obs_now = (in->raw_f <= 2);
            st->obs_hits = obs_now ? (st->obs_hits + 1) : 0;
            st->front_hazard_pre = (st->obs_hits > 0 && st->obs_hits < SC_SAFETY_OBS_CONFIRM_CLOSE) ? 1 : 0;
            st->front_hazard_conf = (st->obs_hits >= SC_SAFETY_OBS_CONFIRM_CLOSE) ? 1 : 0;
            st->front_hazard_is_obs = st->front_hazard_conf;
        }
    } else if (st->front_hazard_pre) {
        st->urgent_front_confirm = 1;
    }

    /* 2. Left sensor outrigger / wall-guard tracking + live left surface self-arming */
    if (in->left_read_count != st->last_l_seen) {
        st->last_l_seen = in->left_read_count;
        if (!st->cal_valid && !st->manual_left_armed && !st->cfg.legacy_v21_mode && !in_cal) {
            int32_t req_l = sc_clampi(SC_MANUAL_GUARD_ARM_LEFT_PINGS, 3, 8);
            if (in->dist_l >= 2 && in->dist_l <= SC_MANUAL_GUARD_ARM_MAX_DIST_CM) {
                st->man_l_buf[st->man_l_idx % req_l] = in->dist_l;
                st->man_l_idx++;
                if (st->man_l_n < req_l) st->man_l_n++;
                if (st->man_l_n >= req_l) {
                    int32_t mn = 9999, mx = 0, sm = 0;
                    for (int32_t i = 0; i < req_l; i++) {
                        int32_t v = st->man_l_buf[i];
                        if (v < mn) mn = v;
                        if (v > mx) mx = v;
                        sm += v;
                    }
                    int32_t spread_l = mx - mn;
                    if (spread_l <= SC_MANUAL_GUARD_ARM_MAX_SPREAD_CM) {
                        st->left_surface_mode = 1;
                        st->left_baseline = (sm + req_l / 2) / req_l;
                        st->left_edge_threshold = st->left_baseline +
                            sc_clampi(spread_l + 2, SC_SAFETY_EDGE_MARGIN_MIN_CM, SC_SAFETY_EDGE_MARGIN_MAX_CM);
                        st->left_obstacle_threshold = (st->left_baseline - 2 >= 1) ? (st->left_baseline - 2) : 1;
                        st->manual_left_armed = 1;
                    }
                }
            } else {
                st->man_l_n = 0;
                st->man_l_idx = 0;
            }
        }

        if (st->edge_armed && st->left_surface_mode) {
            uint8_t l_edge = (in->dist_l == 999) || (in->dist_l >= st->left_edge_threshold);
            st->left_edge_streak = l_edge ? (st->left_edge_streak + 1) : 0;
            if (st->left_edge_streak >= SC_SAFETY_LEFT_CLIFF_STREAK) {
                st->left_cliff_abort = 1;
            }
        } else {
            st->left_edge_streak = 0;
            st->left_cliff_abort = 0;
        }
    }

    /* 3. Fault detection (skip extra faults only if legacy_v21_mode == 1) */
    if (st->cfg.legacy_v21_mode) return;

    /* If robot is picked up idle in pure uncalibrated manual mode, cleanly disarm so it re-arms on panel */
    if (st->mode == SC_MODE_MANUAL && !st->cal_valid && st->manual_self_armed &&
        !st->manual_retreat_active && st->last_pwm_l == 0 && st->last_pwm_r == 0 &&
        st->consec_999_f > SC_FAULTS_SENSOR_DROPOUT_MAX_PINGS) {
        st->edge_armed = 0;
        st->manual_self_armed = 0;
        st->manual_left_armed = 0;
        st->man_f_n = 0;
        st->man_l_n = 0;
        st->consec_999_f = 0;
    }

    uint8_t cause_dropout = 0;
    if (st->mode != SC_MODE_MANUAL || st->cal_valid) {
        if (!in_cal) {
            if (st->consec_999_f > SC_FAULTS_SENSOR_DROPOUT_MAX_PINGS) {
                cause_dropout = 1;
            }
            if (st->last_f_rx_ms > 0 && now > st->last_f_rx_ms &&
                (now - st->last_f_rx_ms) > SC_FAULTS_SENSOR_STALE_MS &&
                (st->mode == SC_MODE_AUTO || st->mode == SC_MODE_OVERRIDE || st->mode == SC_MODE_REPLAY)) {
                cause_dropout = 1;
            }
        }
    }

    uint8_t actively_backing = ((st->mode == SC_MODE_AUTO && st->phase == SC_PHASE_BACK) ||
                                (st->mode == SC_MODE_REPLAY && st->rep_sub == SC_REP_RETREAT) ||
                                st->manual_retreat_active) ? 1 : 0;
    uint8_t cause_edge_guard = 0;
    if (st->edge_armed && st->consec_stuck_close_f >= SC_FAULTS_EDGE_GUARD_MAX_FAIL && !in_cal &&
        !actively_backing && st->mode != SC_MODE_MANUAL) {
        cause_edge_guard = 1;
    }
    if (st->edge_guard_fail_cnt >= SC_FAULTS_EDGE_GUARD_MAX_FAIL) {
        cause_edge_guard = 1;
    }

    uint8_t cause_undervolt = (in->vbat_mv > 0 && in->vbat_mv < SC_FAULTS_VBAT_MIN_MV) ? 1 : 0;

    uint8_t cause_rhold = 0;
    if (in->rhold_expect && in->rhold_active &&
        now > in->rhold_last_ms &&
        (now - in->rhold_last_ms) > SC_TIMING_RHOLD_TIMEOUT_MS) {
        cause_rhold = 1;
    }

    /* Update existing latched fault cause status */
    if (st->mode == SC_MODE_FAULT) {
        switch (st->fault) {
            case SC_FAULT_SENSOR_DROPOUT:
                st->fault_cause_active = (in->raw_f == 999 || cause_dropout) ? 1 : 0;
                break;
            case SC_FAULT_EDGE_GUARD:
                st->fault_cause_active = (in->raw_f <= 1 || st->left_cliff_abort) ? 1 : 0;
                break;
            case SC_FAULT_CAL_INVALID:
                st->fault_cause_active = 0;
                break;
            case SC_FAULT_UNDERVOLT:
                st->fault_cause_active = (in->vbat_mv > 0 && in->vbat_mv < (SC_FAULTS_VBAT_MIN_MV + 200)) ? 1 : 0;
                break;
            case SC_FAULT_RHOLD_LOSS:
                st->fault_cause_active = cause_rhold;
                break;
            case SC_FAULT_SLIP_PROGRESS:
                st->fault_cause_active = 0;
                break;
            default:
                st->fault_cause_active = 0;
                break;
        }
        return;
    }

    /* Latch new faults in priority order */
    if (cause_undervolt)  { sc_latch_fault(st, SC_FAULT_UNDERVOLT, now);      return; }
    if (cause_dropout)    { sc_latch_fault(st, SC_FAULT_SENSOR_DROPOUT, now); return; }
    if (cause_edge_guard) { sc_latch_fault(st, SC_FAULT_EDGE_GUARD, now);     return; }
    if (cause_rhold)      { sc_latch_fault(st, SC_FAULT_RHOLD_LOSS, now);     return; }
}

/* Compute left steering bias + low-gain clamped deadband drift trim */
static float sc_compute_left_trim(ScCore* st, const ScInput* in, float base_u, float dt) {
    (void)dt;
    if (st->cfg.legacy_v21_mode) {
        if (st->left_surface_mode) {
            uint8_t l_obs = (in->dist_l <= st->left_obstacle_threshold) ? 1 : 0;
            if (st->left_edge_streak >= SC_SAFETY_LEFT_BIAS_STREAK || l_obs) {
                return base_u * 0.25f;
            }
            return 0.0f;
        }
        uint8_t l_wall = (in->dist_l < 999 && in->dist_l <= SC_SAFETY_LEFT_WALL_CM) ? 1 : 0;
        return l_wall ? (base_u * 0.20f) : 0.0f;
    }
    st->left_trim_int = 0.0f;
    float wmin_u = sc_pwm_to_u(SC_MOTOR_WHEEL_MIN);
    if (base_u <= wmin_u + 4.0f) {
        return 0.0f;
    }
    if (st->left_surface_mode) {
        uint8_t l_obs = (in->dist_l <= st->left_obstacle_threshold) ? 1 : 0;
        if (st->left_edge_streak >= 4 || l_obs) {
            return sc_clampf(base_u * 0.10f, 0.0f, 10.0f);
        }
        return 0.0f;
    }
    uint8_t l_wall = (in->dist_l < 999 && in->dist_l <= SC_SAFETY_LEFT_WALL_CM) ? 1 : 0;
    return l_wall ? sc_clampf(base_u * 0.12f, 0.0f, 12.0f) : 0.0f;
}

static void sc_update_lane_learning(ScCore* st) {
    if (st->cfg.legacy_v21_mode || !st->cfg.enable_fast_sched) return;
    if (st->lane_dist_equiv_ms < (float)SC_SCHEDULER_MIN_LEARNED_MS) return;

    uint32_t meas = (uint32_t)lroundf(st->lane_dist_equiv_ms);
    if (meas > st->cfg.max_fwd_ms) meas = st->cfg.max_fwd_ms;

    uint32_t* slot = st->turn_right ? &st->learned_up_ms : &st->learned_dn_ms;
    if (*slot == 0) {
        *slot = meas;
        if (st->turn_right && st->learned_dn_ms == 0) {
            st->learned_dn_ms = (uint32_t)lroundf((float)meas * 0.78f);
        }
    } else {
        float alpha = SC_SCHEDULER_EMA_ALPHA;
        *slot = (uint32_t)lroundf((1.0f - alpha) * (float)(*slot) + alpha * (float)meas);
    }
    st->learned_lane_ms = *slot;
}

static void sc_enter_settle(ScCore* st, ScAutoPhase after_phase, uint32_t now_ms, uint32_t front_cnt) {
    st->phase = SC_PHASE_SETTLE;
    st->next_phase = after_phase;
    st->phase_start_ms = now_ms;
    st->settle_f_seen = front_cnt;
    st->turn_prog_deg = 0.0f;
    st->shift_prog_m = 0.0f;
}

static void sc_enter_back(ScCore* st, uint32_t now_ms, uint32_t front_cnt, uint8_t abort_after, uint8_t is_retry) {
    st->phase = SC_PHASE_BACK;
    st->phase_start_ms = now_ms;
    st->abort_after_back = abort_after;
    st->back_for_edge_retry = is_retry;
    st->back_prog_m = 0.0f;
    st->back_clear_pings = 0;
    st->back_last_f_seen = front_cnt;
}

static void sc_finish_done(ScCore* st) {
    st->roller_on = 0;
    st->auto_active = 0;
    st->mission_done = 1;
    st->phase = SC_PHASE_DONE;
    st->next_phase = SC_PHASE_DONE;
    st->mode = SC_MODE_MANUAL;
}

/* Apply steering bias without EVER pushing either wheel above hard ceiling cap_u */
static void sc_apply_capped_bias(float base_u, float bias, float cap_u, float* out_l, float* out_r) {
    float b = sc_clampf(base_u, 0.0f, cap_u);
    float wmin_u = sc_pwm_to_u(SC_MOTOR_WHEEL_MIN);
    if (bias >= 0.0f) {
        float headroom = cap_u - b;
        float add_l = (bias * 0.5f < headroom) ? (bias * 0.5f) : headroom;
        float sub_r = bias - add_l;
        *out_l = sc_clampf(b + add_l, 0.0f, cap_u);
        *out_r = sc_clampf(b - sub_r, (b > SC_MOTOR_STICTION_ZERO_EPS) ? wmin_u : 0.0f, cap_u);
    } else {
        float ab = -bias;
        float headroom = cap_u - b;
        float add_r = (ab * 0.5f < headroom) ? (ab * 0.5f) : headroom;
        float sub_l = ab - add_r;
        *out_r = sc_clampf(b + add_r, 0.0f, cap_u);
        *out_l = sc_clampf(b - sub_l, (b > SC_MOTOR_STICTION_ZERO_EPS) ? wmin_u : 0.0f, cap_u);
    }
}

/* Shared motionless calibration engine (returns 1 when complete, 0 while collecting, -1 on fault) */
static int8_t sc_step_cal_samples(ScCore* st, const ScInput* in, uint32_t elapsed_ms) {
    if (in->front_read_count != st->cal_last_f_seen) {
        st->cal_last_f_seen = in->front_read_count;
        if (st->cal_warmup_f > 0) {
            st->cal_warmup_f--;
        } else if (in->dist_f >= 1 && in->dist_f <= 120) {
            st->cal_sum += in->dist_f;
            st->cal_count++;
            if (in->dist_f < st->cal_min) st->cal_min = in->dist_f;
            if (in->dist_f > st->cal_max) st->cal_max = in->dist_f;
        }
    }

    if (in->left_read_count != st->cal_last_l_seen) {
        st->cal_last_l_seen = in->left_read_count;
        if (st->cal_warmup_l > 0) {
            st->cal_warmup_l--;
        } else if (in->dist_l >= 2 && in->dist_l <= 35) {
            st->cal_l_sum += in->dist_l;
            st->cal_l_count++;
            if (in->dist_l < st->cal_l_min) st->cal_l_min = in->dist_l;
            if (in->dist_l > st->cal_l_max) st->cal_l_max = in->dist_l;
        }
    }

    uint8_t fast_ready = (!st->cfg.legacy_v21_mode && st->cfg.enable_fast_sched &&
                          elapsed_ms >= SC_TIMING_CAL_MIN_MS &&
                          st->cal_count >= SC_SAFETY_CAL_MIN_FRONT_PINGS &&
                          st->cal_l_count >= SC_SAFETY_CAL_MIN_LEFT_PINGS) ? 1 : 0;
    if (!fast_ready && elapsed_ms < SC_TIMING_CAL_MAX_MS) return 0;

    int32_t spread_f = (st->cal_count > 0) ? (st->cal_max - st->cal_min) : 999;
    if (st->cal_count < SC_SAFETY_CAL_MIN_FRONT_PINGS || spread_f > SC_SAFETY_CAL_MAX_SPREAD_CM) {
        if (st->cfg.legacy_v21_mode) {
            st->roller_on = 0; st->auto_active = 0; st->phase = SC_PHASE_DONE; st->mode = SC_MODE_MANUAL;
        } else {
            sc_latch_fault(st, SC_FAULT_CAL_INVALID, in->now_ms);
        }
        return -1;
    }

    st->panel_baseline = (st->cal_sum + st->cal_count / 2) / st->cal_count;
    if (st->panel_baseline < SC_SAFETY_CAL_MIN_BASELINE_CM) {
        if (st->cfg.legacy_v21_mode) {
            st->roller_on = 0; st->auto_active = 0; st->phase = SC_PHASE_DONE; st->mode = SC_MODE_MANUAL;
        } else {
            sc_latch_fault(st, SC_FAULT_CAL_INVALID, in->now_ms);
        }
        return -1;
    }

    int32_t edge_margin = sc_clampi(spread_f + 2, SC_SAFETY_EDGE_MARGIN_MIN_CM, SC_SAFETY_EDGE_MARGIN_MAX_CM);
    st->edge_threshold = st->panel_baseline + edge_margin;
    int32_t obs_m = (spread_f + 2 > 2) ? (spread_f + 2) : 2;
    st->obstacle_threshold = st->panel_baseline - obs_m;
    if (st->obstacle_threshold < 1) st->obstacle_threshold = 1;
    if (st->obstacle_threshold >= st->panel_baseline - 1) {
        st->obstacle_threshold = (st->panel_baseline - 2 >= 1) ? (st->panel_baseline - 2) : 1;
    }

    int32_t spread_l = (st->cal_l_count > 0) ? (st->cal_l_max - st->cal_l_min) : 999;
    if (st->cal_l_count >= SC_SAFETY_CAL_MIN_LEFT_PINGS && spread_l <= SC_SAFETY_CAL_MAX_SPREAD_CM) {
        st->left_surface_mode = 1;
        st->left_baseline = (st->cal_l_sum + st->cal_l_count / 2) / st->cal_l_count;
        st->left_edge_threshold = st->left_baseline +
                                  sc_clampi(spread_l + 2, SC_SAFETY_EDGE_MARGIN_MIN_CM, SC_SAFETY_EDGE_MARGIN_MAX_CM);
        st->left_obstacle_threshold = (st->left_baseline - 2 >= 1) ? (st->left_baseline - 2) : 1;
    } else {
        st->left_surface_mode = 0;
        st->left_baseline = 0;
        st->left_edge_threshold = 999;
        st->left_obstacle_threshold = SC_SAFETY_LEFT_WALL_CM;
    }

    st->cal_valid = 1;
    st->manual_self_armed = 0;
    st->manual_left_armed = 0;
    st->edge_armed = 1;
    sc_reset_hazards(st, in->front_read_count, in->left_read_count);
    return 1;
}

static void sc_run_cal(ScCore* st, const ScInput* in, uint32_t elapsed_ms) {
    if (sc_step_cal_samples(st, in, elapsed_ms) == 1) {
        st->roller_on = 1;
        st->phase = SC_PHASE_FWD;
        st->phase_start_ms = in->now_ms;
        st->lane_dist_equiv_ms = 0.0f;
        st->lane_active_ms = 0;
    }
}

SC_API void sc_core_step(ScCore* st, const ScInput* in, ScOutput* out) {
    uint32_t now = in->now_ms;
    uint32_t dt_ms = (now >= st->last_tick_ms) ? (now - st->last_tick_ms) : 0;
    if (dt_ms > 50) dt_ms = 50;
    float dt = (float)dt_ms * 0.001f;
    st->last_tick_ms = now;
    if (st->slider_decel_ms > dt_ms) st->slider_decel_ms -= dt_ms;
    else                             st->slider_decel_ms = 0;

    int32_t prev_pwm_l = st->last_pwm_l;
    int32_t prev_pwm_r = st->last_pwm_r;

    /* STEP 1: Safety Supervisor runs ALWAYS in ALL modes */
    sc_safety_supervisor(st, in);

    /* Joystick activity detection */
    uint8_t joy_alive = (in->joy_fresh && now >= in->last_joy_ms &&
                         (now - in->last_joy_ms) <= SC_TIMING_JOY_TIMEOUT_MS) ? 1 : 0;
    int32_t jx = joy_alive ? sc_clampi(in->joy_x, -100, 100) : 0;
    int32_t jy = joy_alive ? sc_clampi(in->joy_y, -100, 100) : 0;
    uint8_t joy_nonzero = (abs(jx) >= SC_SAFETY_JOY_DEADBAND || abs(jy) >= SC_SAFETY_JOY_DEADBAND) ? 1 : 0;

    /* STEP 2: Pause-and-Override entry when joystick pressed during AUTO or REPLAY */
    if (!st->cfg.legacy_v21_mode && joy_nonzero) {
        if (st->mode == SC_MODE_AUTO) {
            sc_freeze_auto(st, now);
            st->mode = SC_MODE_OVERRIDE;
            st->ov_sub = SC_OV_ACTIVE;
            st->ov_state_ms = now;
            st->override_count++;
        } else if (st->mode == SC_MODE_REPLAY) {
            sc_freeze_replay(st, now);
            st->mode = SC_MODE_OVERRIDE;
            st->ov_sub = SC_OV_ACTIVE;
            st->ov_state_ms = now;
            st->override_count++;
        }
    }

    /* STEP 3: Single Arbiter computes desired target (u_tgt_l, u_tgt_r) or hazard_brake */
    float u_tgt_l = 0.0f, u_tgt_r = 0.0f;
    float raw_man_fwd = 0.0f, raw_man_trn = 0.0f;
    float a_max = SC_SCURVE_A_MAX_DRIVE_PWM_S;
    float j_max = SC_SCURVE_J_MAX_DRIVE_PWM_S2;
    uint8_t hazard_brake = 0;
    uint8_t hold_brake = 0;
    uint8_t use_linear_bypass = 0;
    int32_t active_pwm_cap = SC_MOTOR_MAX_PWM;

    uint8_t spd_warn = 0;
    int32_t user_fwd_cap_pwm = sc_auto_pwm(st, st->cfg.speed_pct, &spd_warn);
    int32_t user_turn_cap_pwm = sc_auto_pwm(st, st->cfg.turn_pct, NULL);
    st->speed_floor_warn = spd_warn;
    float user_fwd_cap_u = sc_pwm_to_u(user_fwd_cap_pwm);
    float user_turn_cap_u = sc_pwm_to_u(user_turn_cap_pwm);

    /* Compute v_max safe-speed cap */
    uint8_t uphill_dir = st->turn_right;
    float d_front_m = SC_SAFETY_FRONT_LEAD_M;
    if (st->mode == SC_MODE_AUTO && st->phase == SC_PHASE_FWD) {
        uint32_t t_learned = uphill_dir ? st->learned_up_ms : st->learned_dn_ms;
        if (!st->cfg.legacy_v21_mode && st->cfg.enable_fast_sched && t_learned > 0) {
            float v_cr = ((float)user_fwd_cap_pwm / (float)SC_MOTOR_MAX_PWM) * SC_MOTOR_V_FULL_PWM_MPS;
            float rem_ms = (float)t_learned - st->lane_dist_equiv_ms;
            if (rem_ms < 0.0f) rem_ms = 0.0f;
            d_front_m = (rem_ms * 0.001f) * v_cr + SC_SAFETY_FRONT_LEAD_M;
        }
    }
    if (st->edge_armed) {
        if (st->front_hazard_pre || st->front_hazard_conf) {
            d_front_m = 0.0f;
        } else if (in->raw_f < st->panel_baseline && in->raw_f > 0) {
            float d_obs = (float)(in->raw_f - st->obstacle_threshold) * 0.018f + 0.035f;
            if (d_obs < 0.0f) d_obs = 0.0f;
            if (d_obs < d_front_m) d_front_m = d_obs;
        }
    }
    float v_max_mps = sc_compute_vmax(st->cfg.tilt_deg, st->cfg.mu_est, uphill_dir, d_front_m, st->v_est_mps);
    float u_vmax = (v_max_mps / SC_MOTOR_V_FULL_PWM_MPS) * (float)SC_MOTOR_MAX_PWM;
    if (u_vmax > (float)SC_MOTOR_MAX_PWM) u_vmax = (float)SC_MOTOR_MAX_PWM;

    /* Mode dispatch */
    if (st->mode == SC_MODE_FAULT) {
        st->roller_on = 0;
        if (st->front_hazard_pre || st->front_hazard_conf || st->left_cliff_abort) {
            hazard_brake = 1;
        } else {
            u_tgt_l = 0.0f; u_tgt_r = 0.0f;
            a_max = SC_SCURVE_A_MAX_STOP_PWM_S;
            j_max = SC_SCURVE_J_MAX_STOP_PWM_S2;
            if (fabsf(st->u_l) < SC_MOTOR_STICTION_ZERO_EPS &&
                fabsf(st->u_r) < SC_MOTOR_STICTION_ZERO_EPS) {
                hold_brake = 1;
            }
        }
    } else if (st->mode == SC_MODE_OVERRIDE) {
        /* Track longitudinal manual excursion during Replay override so taught corners stay aligned! */
        if (st->has_frozen_replay && dt > 0.0f &&
            st->frozen_rep_idx >= 0 && st->frozen_rep_idx < st->teach_count) {
            uint8_t fk = st->teach_segs[st->frozen_rep_idx].kind;
            if (fk == SC_SEG_FWD || fk == SC_SEG_BACK) {
                float v_sag_ov = sc_estimate_vsag(in);
                float net_ov_pwm = 0.5f * (float)(prev_pwm_l + prev_pwm_r);
                float d_ov_m = (net_ov_pwm / (float)SC_MOTOR_MAX_PWM) * SC_MOTOR_V_FRESH_PWM_MPS * v_sag_ov * dt;
                float signed_prog = (fk == SC_SEG_FWD) ? d_ov_m : -d_ov_m;
                float lim_m = st->teach_segs[st->frozen_rep_idx].target_dist_m;
                st->frozen_rep_dist_m = sc_clampf(st->frozen_rep_dist_m + signed_prog, -lim_m, lim_m);
            }
        }
        if (joy_nonzero) {
            st->ov_sub = SC_OV_ACTIVE;
            st->ov_state_ms = now;
        }

        if (st->ov_sub == SC_OV_ACTIVE) {
            if (!joy_nonzero) {
                st->ov_sub = SC_OV_HOLD;
                st->ov_state_ms = now;
                u_tgt_l = 0.0f; u_tgt_r = 0.0f;
                a_max = SC_SCURVE_A_MAX_STOP_PWM_S;
                j_max = SC_SCURVE_J_MAX_STOP_PWM_S2;
            } else {
                int32_t top_pwm = sc_pct_to_wheel(st->cfg.drive_pct);
                float top_u = sc_pwm_to_u(top_pwm);
                float fwd = ((float)jy / 100.0f) * top_u;
                float trn = ((float)jx / 100.0f) * top_u;

                if (fwd > u_vmax) fwd = u_vmax;

                uint8_t front_edge_now = (st->front_hazard_pre || st->front_hazard_conf ||
                                          (st->edge_armed && (in->raw_f == 999 ||
                                                              in->raw_f >= st->edge_threshold ||
                                                              in->raw_f <= st->obstacle_threshold))) ? 1 : 0;
                if (front_edge_now && fwd > 0.0f) {
                    fwd = 0.0f;
                    if (fabsf(trn) < SC_MOTOR_STICTION_ZERO_EPS) {
                        hazard_brake = 1;
                    }
                }
                if (st->left_surface_mode && (st->left_edge_streak >= SC_SAFETY_LEFT_BIAS_STREAK || st->left_cliff_abort)) {
                    if (trn < 0.0f) trn = 0.0f;
                    if (st->left_cliff_abort && fwd > 0.0f) fwd = 0.0f;
                }

                u_tgt_l = sc_clampf(fwd + trn, -(float)SC_MOTOR_MAX_PWM, (float)SC_MOTOR_MAX_PWM);
                u_tgt_r = sc_clampf(fwd - trn, -(float)SC_MOTOR_MAX_PWM, (float)SC_MOTOR_MAX_PWM);
                if (front_edge_now && (st->u_l + st->u_r) > 2.0f * SC_MOTOR_STICTION_ZERO_EPS && (u_tgt_l + u_tgt_r) <= 0.0f) {
                    hazard_brake = 1;
                }
            }
        } else if (st->ov_sub == SC_OV_HOLD) {
            u_tgt_l = 0.0f; u_tgt_r = 0.0f;
            a_max = SC_SCURVE_A_MAX_STOP_PWM_S;
            j_max = SC_SCURVE_J_MAX_STOP_PWM_S2;
            uint8_t stopped = (fabsf(st->u_l) < SC_MOTOR_STICTION_ZERO_EPS &&
                               fabsf(st->u_r) < SC_MOTOR_STICTION_ZERO_EPS) ? 1 : 0;
            if (stopped) {
                hold_brake = 1;
                if ((now - st->ov_state_ms) >= SC_TIMING_OVERRIDE_HOLD_MS) {
                    st->ov_sub = SC_OV_RECHECK;
                    st->ov_state_ms = now;
                    st->ov_recheck_f_seen = in->front_read_count;
                    st->urgent_front_confirm = 1;
                }
            } else {
                st->ov_state_ms = now;
                if (st->front_hazard_pre || st->front_hazard_conf) {
                    hazard_brake = 1;
                }
            }
        } else { /* SC_OV_RECHECK */
            hold_brake = 1;
            uint8_t settled = ((now - st->ov_state_ms) >= SC_TIMING_OVERRIDE_SETTLE_MS) ? 1 : 0;
            uint8_t got_ping = (in->front_read_count != st->ov_recheck_f_seen) ? 1 : 0;
            if (settled && got_ping) {
                uint8_t front_bad = (st->front_hazard_pre || st->front_hazard_conf ||
                                     (st->edge_armed && (in->raw_f == 999 ||
                                                         in->raw_f >= st->edge_threshold ||
                                                         in->raw_f <= st->obstacle_threshold))) ? 1 : 0;
                sc_reset_hazards(st, in->front_read_count, in->left_read_count);
                sc_reset_ramp(st);
                if (st->has_frozen_auto) {
                    sc_restore_auto(st, now, front_bad);
                } else if (st->has_frozen_replay) {
                    sc_restore_replay(st, now, in->front_read_count, front_bad);
                } else {
                    st->mode = SC_MODE_MANUAL;
                }
            }
        }
    } else if (st->mode == SC_MODE_AUTO) {
        uint32_t el_ms = (now >= st->phase_start_ms) ? (now - st->phase_start_ms) : 0;
        int32_t cruise_pwm = user_fwd_cap_pwm;
        int32_t turn_pwm = user_turn_cap_pwm;
        float cruise_u = user_fwd_cap_u;
        float turn_u = user_turn_cap_u;
        float v_sag = sc_estimate_vsag(in);
        active_pwm_cap = (st->phase == SC_PHASE_TURN1 || st->phase == SC_PHASE_TURN2)
                         ? user_turn_cap_pwm : user_fwd_cap_pwm;

        switch (st->phase) {
            case SC_PHASE_CAL:
                hold_brake = 1;
                sc_run_cal(st, in, el_ms);
                break;

            case SC_PHASE_SETTLE: {
                uint32_t settle_dur = st->cfg.legacy_v21_mode ? SC_TIMING_V21_SETTLE_MS : SC_TIMING_SETTLE_MS;
                if (st->cfg.legacy_v21_mode || !st->cfg.enable_scurve) {
                    hold_brake = 1;
                } else {
                    u_tgt_l = 0.0f; u_tgt_r = 0.0f;
                    a_max = SC_SCURVE_A_MAX_STOP_PWM_S;
                    j_max = SC_SCURVE_J_MAX_STOP_PWM_S2;
                    if (fabsf(st->u_l) < SC_MOTOR_STICTION_ZERO_EPS &&
                        fabsf(st->u_r) < SC_MOTOR_STICTION_ZERO_EPS) {
                        hold_brake = 1;
                    }
                }
                /* Mandatory front hazard (edge OR obstacle) re-check before TURN1, TURN2, SHIFT */
                uint8_t need_recheck = (!st->cfg.legacy_v21_mode &&
                                        (st->next_phase == SC_PHASE_TURN1 ||
                                         st->next_phase == SC_PHASE_TURN2 ||
                                         st->next_phase == SC_PHASE_SHIFT)) ? 1 : 0;
                uint8_t real_recheck_haz = (need_recheck && st->front_hazard_conf &&
                                            (st->front_hazard_is_obs || in->raw_f < 999 || st->consec_999_f >= 4)) ? 1 : 0;
                if (real_recheck_haz) {
                    hazard_brake = 1;
                    if (st->front_hazard_is_obs) st->obs_stops++;
                    st->turn_aborts++;
                    st->turn_edge_retries++;
                    st->retry_return_phase = st->next_phase;
                    st->saved_turn_prog_deg = 0.0f;
                    sc_reset_hazards(st, in->front_read_count, in->left_read_count);
                    if (st->next_phase == SC_PHASE_SHIFT) {
                        sc_enter_back(st, now, in->front_read_count, 1, 1);
                    } else if (st->turn_edge_retries > SC_SCHEDULER_MAX_TURN_EDGE_RETRIES) {
                        sc_latch_fault(st, SC_FAULT_EDGE_GUARD, now);
                    } else {
                        sc_enter_back(st, now, in->front_read_count, 0, 1);
                    }
                    break;
                }
                if (need_recheck && st->front_hazard_pre) {
                    hold_brake = 1;
                    break;
                }
                uint8_t ping_ok = (!need_recheck || in->front_read_count != st->settle_f_seen || el_ms >= settle_dur + 110) ? 1 : 0;
                if (el_ms >= settle_dur && ping_ok) {
                    sc_reset_hazards(st, in->front_read_count, in->left_read_count);
                    st->phase = st->next_phase;
                    st->phase_start_ms = now;
                    st->turn_prog_deg = (st->phase == SC_PHASE_TURN1 || st->phase == SC_PHASE_TURN2)
                                        ? st->saved_turn_prog_deg : 0.0f;
                    st->saved_turn_prog_deg = 0.0f;
                    st->shift_prog_m = 0.0f;
                    if (st->phase == SC_PHASE_BACK) {
                        st->back_prog_m = 0.0f;
                        st->back_clear_pings = 0;
                        st->back_last_f_seen = in->front_read_count;
                    } else if (st->phase == SC_PHASE_FWD) {
                        st->turn_edge_retries = 0;
                        st->retry_return_phase = SC_PHASE_TURN1;
                        st->lane_dist_equiv_ms = 0.0f;
                        st->lane_active_ms = 0;
                        st->stall_ms = 0;
                        st->learned_lane_ms = st->turn_right ? st->learned_up_ms : st->learned_dn_ms;
                    }
                }
                break;
            }

            case SC_PHASE_FWD: {
                if (st->front_hazard_conf) {
                    hazard_brake = 1;
                    if (st->front_hazard_is_obs) {
                        st->obs_stops++;
                    } else {
                        st->edge_stops++;
                        sc_update_lane_learning(st);
                    }
                    sc_reset_hazards(st, in->front_read_count, in->left_read_count);
                    uint8_t is_last = (st->cycles_left <= 1) ? 1 : 0;
                    if (st->cfg.legacy_v21_mode) {
                        sc_enter_back(st, now, in->front_read_count, is_last, 0);
                    } else {
                        st->abort_after_back = is_last;
                        st->back_for_edge_retry = 0;
                        st->back_prog_m = 0.0f;
                        st->back_clear_pings = 0;
                        st->back_last_f_seen = in->front_read_count;
                        sc_enter_settle(st, SC_PHASE_BACK, now, in->front_read_count);
                    }
                    break;
                }
                if (st->front_hazard_pre) {
                    hazard_brake = 1;
                    break;
                }
                if (st->left_cliff_abort) {
                    hazard_brake = 1;
                    st->edge_guard_fail_cnt++;
                    sc_reset_hazards(st, in->front_read_count, in->left_read_count);
                    uint8_t is_last = (st->cycles_left <= 1) ? 1 : 0;
                    if (st->cfg.legacy_v21_mode) {
                        sc_enter_back(st, now, in->front_read_count, is_last, 0);
                    } else {
                        st->abort_after_back = is_last;
                        st->back_for_edge_retry = 0;
                        sc_enter_settle(st, SC_PHASE_BACK, now, in->front_read_count);
                    }
                    break;
                }

                float sched_u = cruise_u;
                uint32_t t_dir = st->turn_right ? st->learned_up_ms : st->learned_dn_ms;
                st->learned_lane_ms = t_dir;

                if (!st->cfg.legacy_v21_mode && st->cfg.enable_fast_sched) {
                    int32_t l1_pct = (SC_SCHEDULER_LANE1_SPEED_PCT < st->cfg.speed_pct)
                                     ? SC_SCHEDULER_LANE1_SPEED_PCT : st->cfg.speed_pct;
                    int32_t cr_pct = (SC_SCHEDULER_CRUISE_SPEED_PCT < st->cfg.speed_pct)
                                     ? SC_SCHEDULER_CRUISE_SPEED_PCT : st->cfg.speed_pct;
                    int32_t cp_pct = (SC_SCHEDULER_CREEP_SPEED_PCT < st->cfg.speed_pct)
                                     ? SC_SCHEDULER_CREEP_SPEED_PCT : st->cfg.speed_pct;
                    float lane1_u = sc_pwm_to_u(sc_auto_pwm(st, l1_pct, NULL));
                    float fast_cr_u = sc_pwm_to_u(sc_auto_pwm(st, cr_pct, NULL));
                    float creep_u = sc_pwm_to_u(sc_auto_pwm(st, cp_pct, NULL));
                    if (t_dir == 0) {
                        sched_u = lane1_u;
                    } else {
                        float slow_t = (float)t_dir * SC_SCHEDULER_SLOWDOWN_FRAC;
                        sched_u = (st->lane_dist_equiv_ms < slow_t) ? fast_cr_u : creep_u;
                    }
                }

                if (!st->cfg.legacy_v21_mode) {
                    if (sched_u > cruise_u) sched_u = cruise_u;
                    if (sched_u > u_vmax)   sched_u = u_vmax;
                    int32_t min_cp_pct = (SC_SCHEDULER_CREEP_SPEED_PCT < st->cfg.speed_pct)
                                         ? SC_SCHEDULER_CREEP_SPEED_PCT : st->cfg.speed_pct;
                    float u_min_creep = sc_pwm_to_u(sc_auto_pwm(st, min_cp_pct, NULL));
                    if (sched_u < u_min_creep && d_front_m > SC_SAFETY_STOP_MARGIN_M) {
                        sched_u = u_min_creep;
                    }
                    if (sched_u > cruise_u) sched_u = cruise_u;
                }

                float exec_pwm = 0.5f * (float)(abs(st->last_pwm_l) + abs(st->last_pwm_r));
                float spd_ratio = (cruise_pwm > 0) ? (exec_pwm / (float)cruise_pwm) : 1.0f;
                st->lane_dist_equiv_ms += (float)dt_ms * spd_ratio;
                st->lane_active_ms += dt_ms;

                if (!st->cfg.legacy_v21_mode) {
                    if (in->measured_v_mps > -0.001f && in->measured_v_mps < 0.015f &&
                        st->u_l > 80.0f && st->u_r > 80.0f && el_ms > 500 &&
                        (in->measured_v_mps > 0.0f)) {
                        st->stall_ms += dt_ms;
                    } else {
                        st->stall_ms = 0;
                    }
                    uint32_t slip_min = SC_FAULTS_SLIP_MIN_MS;
                    if (st->cfg.speed_pct < 55 && st->cfg.speed_pct > 0) {
                        slip_min = (uint32_t)lroundf((float)slip_min * (55.0f / (float)st->cfg.speed_pct));
                    }
                    if (t_dir > 0 && st->lane_active_ms > slip_min &&
                        (float)st->lane_active_ms > (float)t_dir * SC_FAULTS_SLIP_STALL_MULT) {
                        sc_latch_fault(st, SC_FAULT_SLIP_PROGRESS, now);
                        break;
                    }
                }

                float bias = sc_compute_left_trim(st, in, sched_u, dt);
                if (st->cfg.legacy_v21_mode) {
                    use_linear_bypass = 1;
                    float lin_u = sched_u;
                    if (el_ms < SC_TIMING_V21_RAMP_MS) {
                        float wmin_u = sc_pwm_to_u(SC_MOTOR_WHEEL_MIN);
                        lin_u = wmin_u + (sched_u - wmin_u) * ((float)el_ms / (float)SC_TIMING_V21_RAMP_MS);
                    }
                    u_tgt_l = sc_clampf(lin_u + bias, -(float)SC_MOTOR_MAX_PWM, (float)SC_MOTOR_MAX_PWM);
                    u_tgt_r = sc_clampf(lin_u - bias, -(float)SC_MOTOR_MAX_PWM, (float)SC_MOTOR_MAX_PWM);
                } else if (!st->cfg.enable_scurve) {
                    use_linear_bypass = 1;
                    float lin_u = sched_u;
                    if (el_ms < SC_TIMING_V21_RAMP_MS) {
                        float wmin_u = sc_pwm_to_u(SC_MOTOR_WHEEL_MIN);
                        lin_u = wmin_u + (sched_u - wmin_u) * ((float)el_ms / (float)SC_TIMING_V21_RAMP_MS);
                    }
                    sc_apply_capped_bias(lin_u, bias, cruise_u, &u_tgt_l, &u_tgt_r);
                } else {
                    sc_apply_capped_bias(sched_u, bias, cruise_u, &u_tgt_l, &u_tgt_r);
                }

                uint32_t eff_max_fwd = st->cfg.max_fwd_ms;
                if (!st->cfg.legacy_v21_mode && st->cfg.speed_pct < 55 && st->cfg.speed_pct > 0) {
                    eff_max_fwd = (uint32_t)lroundf((float)eff_max_fwd * (55.0f / (float)st->cfg.speed_pct));
                }
                if (el_ms >= eff_max_fwd) {
                    sc_reset_hazards(st, in->front_read_count, in->left_read_count);
                    if (st->cycles_left <= 1) {
                        hold_brake = 1;
                        sc_finish_done(st);
                    } else {
                        hold_brake = 1;
                        sc_enter_settle(st, SC_PHASE_TURN1, now, in->front_read_count);
                    }
                }
                break;
            }

            case SC_PHASE_BACK: {
                if (st->cfg.legacy_v21_mode) {
                    uint8_t v21_up = (!st->abort_after_back && !st->turn_right) ? 1 : 0;
                    uint32_t back_target = v21_up ? (st->cfg.back_ms * 3) : st->cfg.back_ms;
                    float back_u = v21_up ? sc_pwm_to_u(sc_pct_to_wheel(70)) : cruise_u;
                    if (el_ms >= back_target) {
                        st->post_override_safe_back = 0;
                        if (st->abort_after_back || st->cycles_left <= 1) {
                            hold_brake = 1;
                            sc_finish_done(st);
                        } else {
                            sc_enter_settle(st, SC_PHASE_TURN1, now, in->front_read_count);
                        }
                        break;
                    }
                    u_tgt_l = -back_u;
                    u_tgt_r = -back_u;
                    use_linear_bypass = 1;
                    break;
                }

                uint8_t uphill_back = (!st->turn_right || st->post_override_safe_back) ? 1 : 0;
                int32_t back_pct = uphill_back ? SC_SCHEDULER_UPHILL_BACK_PCT : SC_SCHEDULER_DOWNHILL_BACK_PCT;
                if (back_pct > st->cfg.speed_pct) back_pct = st->cfg.speed_pct;
                float back_u = sc_pwm_to_u(sc_auto_pwm(st, back_pct, NULL));

                float exec_pwm = 0.5f * (float)(abs(st->last_pwm_l) + abs(st->last_pwm_r));
                float slope_f = uphill_back ? 0.78f : 1.04f;
                st->back_prog_m += (exec_pwm / (float)SC_MOTOR_MAX_PWM) * SC_MOTOR_V_FRESH_PWM_MPS * v_sag * slope_f * dt;

                if (in->front_read_count != st->back_last_f_seen) {
                    st->back_last_f_seen = in->front_read_count;
                    uint8_t on_glass = (in->raw_f < 999 &&
                                        in->raw_f < st->edge_threshold &&
                                        in->raw_f > st->obstacle_threshold) ? 1 : 0;
                    uint8_t near_base = (in->dist_f < 999 &&
                                         abs(in->dist_f - st->panel_baseline) <= 2) ? 1 : 0;
                    if (on_glass && near_base) st->back_clear_pings++;
                    else                       st->back_clear_pings = 0;
                }

                float min_dist_m = uphill_back ? SC_SCHEDULER_BACK_MIN_DIST_UP_M : SC_SCHEDULER_BACK_MIN_DIST_DOWN_M;
                uint32_t min_ms = uphill_back
                    ? (uint32_t)lroundf((float)st->cfg.back_ms * SC_SCHEDULER_UPHILL_BACK_MULT)
                    : st->cfg.back_ms;
                if (st->back_for_edge_retry) {
                    min_dist_m = 0.110f;
                    min_ms = (st->cfg.back_ms * 65) / 100;
                }
                uint32_t max_ms = uphill_back ? SC_SCHEDULER_BACK_MAX_MS_UP : SC_SCHEDULER_BACK_MAX_MS_DOWN;
                if (st->cfg.speed_pct < 55 && st->cfg.speed_pct > 0) {
                    max_ms = (uint32_t)lroundf((float)max_ms * (55.0f / (float)st->cfg.speed_pct));
                }

                uint8_t dist_ok  = (st->back_prog_m >= min_dist_m) ? 1 : 0;
                uint8_t time_ok  = (el_ms >= min_ms) ? 1 : 0;
                uint8_t glass_ok = (!st->edge_armed || st->back_clear_pings >= SC_SCHEDULER_BACK_CLEAR_PINGS_REQ) ? 1 : 0;
                uint8_t back_done = st->cfg.enable_fast_sched
                    ? ((dist_ok && time_ok && glass_ok) ? 1 : 0)
                    : ((time_ok && glass_ok) ? 1 : 0);

                if (back_done) {
                    uint8_t was_retry = st->back_for_edge_retry;
                    ScAutoPhase ret_ph = was_retry ? st->retry_return_phase : SC_PHASE_TURN1;
                    st->post_override_safe_back = 0;
                    st->back_for_edge_retry = 0;
                    if (st->abort_after_back || st->cycles_left <= 1) {
                        hold_brake = 1;
                        sc_finish_done(st);
                    } else {
                        sc_enter_settle(st, ret_ph, now, in->front_read_count);
                    }
                    break;
                }
                if (el_ms >= max_ms) {
                    if (glass_ok) {
                        uint8_t was_retry = st->back_for_edge_retry;
                        ScAutoPhase ret_ph = was_retry ? st->retry_return_phase : SC_PHASE_TURN1;
                        st->post_override_safe_back = 0;
                        st->back_for_edge_retry = 0;
                        if (st->abort_after_back || st->cycles_left <= 1) {
                            hold_brake = 1;
                            sc_finish_done(st);
                        } else {
                            sc_enter_settle(st, ret_ph, now, in->front_read_count);
                        }
                    } else {
                        hazard_brake = 1;
                        sc_latch_fault(st, SC_FAULT_EDGE_GUARD, now);
                    }
                    break;
                }

                a_max = SC_SCURVE_A_MAX_DRIVE_PWM_S;
                j_max = SC_SCURVE_J_MAX_DRIVE_PWM_S2;
                if (st->cfg.enable_scurve && glass_ok &&
                    st->back_prog_m >= (min_dist_m - 0.018f) && (el_ms + 110 >= min_ms)) {
                    u_tgt_l = 0.0f;
                    u_tgt_r = 0.0f;
                    a_max = SC_SCURVE_A_MAX_STOP_PWM_S;
                    j_max = SC_SCURVE_J_MAX_STOP_PWM_S2;
                } else {
                    u_tgt_l = -back_u;
                    u_tgt_r = -back_u;
                }
                if (!st->cfg.enable_scurve) use_linear_bypass = 1;
                break;
            }

            case SC_PHASE_TURN1: {
                uint8_t real_turn_haz = (st->front_hazard_conf &&
                                         (st->front_hazard_is_obs || in->raw_f < 999 || st->consec_999_f >= 4)) ? 1 : 0;
                if (!st->cfg.legacy_v21_mode && real_turn_haz) {
                    hazard_brake = 1;
                    if (st->front_hazard_is_obs) st->obs_stops++;
                    st->turn_aborts++;
                    st->turn_edge_retries++;
                    st->saved_turn_prog_deg = st->turn_prog_deg;
                    st->retry_return_phase = SC_PHASE_TURN1;
                    sc_reset_hazards(st, in->front_read_count, in->left_read_count);
                    if (st->turn_edge_retries > SC_SCHEDULER_MAX_TURN_EDGE_RETRIES) {
                        sc_latch_fault(st, SC_FAULT_EDGE_GUARD, now);
                    } else {
                        sc_enter_back(st, now, in->front_read_count, 0, 1);
                    }
                    break;
                }
                if (!st->cfg.legacy_v21_mode && st->front_hazard_pre) {
                    hazard_brake = 1;
                    break;
                }
                a_max = SC_SCURVE_A_MAX_TURN_PWM_S;
                j_max = SC_SCURVE_J_MAX_TURN_PWM_S2;

                float diff_pwm = (float)(st->last_pwm_l - st->last_pwm_r);
                float signed_diff = st->turn_right ? diff_pwm : -diff_pwm;
                float norm_diff = sc_clampf(signed_diff / (2.0f * (float)SC_MOTOR_MAX_PWM), 0.0f, 1.0f);
                float omega_full_dps = sc_estimate_omega_dps(st);
                float trim_deg = (!st->cfg.legacy_v21_mode && st->left_surface_mode && st->left_edge_streak >= 3) ? -2.0f : 0.0f;
                float target_deg = sc_clampf(90.0f + trim_deg, 86.0f, 92.0f);
                st->turn_prog_deg += norm_diff * omega_full_dps * v_sag * dt;

                float spd_scale = (turn_pwm > 0) ? ((float)sc_pct_to_pwm_v22(SC_PRESETS_PANEL_610W_TURN_PCT, NULL) / (float)turn_pwm) : 1.0f;
                float slope_scale = SC_SCHEDULER_TURN_OMEGA_FULL_DPS / omega_full_dps;
                uint32_t ff_dur = (uint32_t)lroundf((float)st->cfg.turn90_ms * spd_scale * slope_scale * sc_clampf(0.90f / v_sag, 0.85f, 1.40f));
                uint8_t turn_done = 0;
                uint8_t turn_stopped = (fabsf(st->u_l) < SC_MOTOR_STICTION_ZERO_EPS &&
                                        fabsf(st->u_r) < SC_MOTOR_STICTION_ZERO_EPS) ? 1 : 0;
                uint8_t in_decel = (!st->cfg.legacy_v21_mode && st->cfg.enable_scurve &&
                                    st->turn_prog_deg >= (target_deg - SC_SCHEDULER_TURN_DECEL_DEG)) ? 1 : 0;
                if (st->cfg.legacy_v21_mode || !st->cfg.enable_fast_sched) {
                    turn_done = (el_ms >= st->cfg.turn90_ms) ? 1 : 0;
                } else {
                    uint32_t min_t = (ff_dur * 55) / 100;
                    uint32_t max_t = (ff_dur * 155) / 100;
                    if ((el_ms >= min_t && ((st->turn_prog_deg >= target_deg) || (in_decel && turn_stopped))) ||
                        el_ms >= max_t) {
                        turn_done = 1;
                    }
                }
                if (turn_done) {
                    hold_brake = 1;
                    sc_enter_settle(st, SC_PHASE_SHIFT, now, in->front_read_count);
                    break;
                }
                float tu = turn_u;
                if (in_decel) {
                    u_tgt_l = 0.0f;
                    u_tgt_r = 0.0f;
                    a_max = SC_SCURVE_A_MAX_STOP_PWM_S;
                    j_max = SC_SCURVE_J_MAX_STOP_PWM_S2;
                } else {
                    u_tgt_l = st->turn_right ? tu : -tu;
                    u_tgt_r = st->turn_right ? -tu : tu;
                }
                if (!st->cfg.enable_scurve) use_linear_bypass = 1;
                break;
            }

            case SC_PHASE_SHIFT: {
                if (st->front_hazard_conf) {
                    hazard_brake = 1;
                    if (st->front_hazard_is_obs) st->obs_stops++;
                    sc_reset_hazards(st, in->front_read_count, in->left_read_count);
                    if (st->cfg.legacy_v21_mode) {
                        sc_enter_back(st, now, in->front_read_count, 1, 1);
                    } else {
                        st->abort_after_back = 1;
                        st->back_for_edge_retry = 1;
                        sc_enter_settle(st, SC_PHASE_BACK, now, in->front_read_count);
                    }
                    break;
                }
                if (st->front_hazard_pre) {
                    hazard_brake = 1;
                    break;
                }
                if (st->left_cliff_abort) {
                    hazard_brake = 1;
                    sc_reset_hazards(st, in->front_read_count, in->left_read_count);
                    st->abort_after_back = 1;
                    st->back_for_edge_retry = 1;
                    sc_enter_settle(st, SC_PHASE_BACK, now, in->front_read_count);
                    break;
                }

                float exec_pwm = 0.5f * (float)(abs(st->last_pwm_l) + abs(st->last_pwm_r));
                st->shift_prog_m += (exec_pwm / (float)SC_MOTOR_MAX_PWM) * SC_MOTOR_V_FRESH_PWM_MPS * v_sag * SC_SCHEDULER_SHIFT_EFF_SCALE * dt;
                float target_step_m = (st->cfg.lane_step_m > 0.02f) ? st->cfg.lane_step_m : SC_PRESETS_PANEL_610W_LANE_STEP_M;
                float spd_ratio_sh = (cruise_pwm > 0) ? ((float)sc_pct_to_pwm_v22(SC_PRESETS_PANEL_610W_SPEED_PCT, NULL) / (float)cruise_pwm) : 1.0f;
                uint32_t ff_shift = (uint32_t)lroundf((float)st->cfg.shift_ms * spd_ratio_sh * sc_clampf(0.90f / v_sag, 0.85f, 1.40f));

                uint8_t shift_done = 0;
                if (st->cfg.legacy_v21_mode || !st->cfg.enable_fast_sched) {
                    shift_done = (el_ms >= st->cfg.shift_ms) ? 1 : 0;
                } else {
                    uint32_t min_sh = (ff_shift * 55) / 100;
                    uint32_t max_sh = (ff_shift * 185) / 100;
                    if ((el_ms >= min_sh && st->shift_prog_m >= target_step_m) || el_ms >= max_sh) {
                        shift_done = 1;
                    }
                }
                if (shift_done) {
                    sc_enter_settle(st, SC_PHASE_TURN2, now, in->front_read_count);
                    break;
                }

                float su = cruise_u;
                if (!st->cfg.legacy_v21_mode && st->cfg.enable_scurve &&
                    st->shift_prog_m >= (target_step_m - 0.015f)) {
                    su = 0.0f;
                    a_max = SC_SCURVE_A_MAX_STOP_PWM_S;
                    j_max = SC_SCURVE_J_MAX_STOP_PWM_S2;
                }
                if (!st->cfg.legacy_v21_mode && su > u_vmax) su = u_vmax;
                float bias = sc_compute_left_trim(st, in, su, dt);

                if (st->cfg.legacy_v21_mode) {
                    use_linear_bypass = 1;
                    float lin_u = su;
                    if (el_ms < SC_TIMING_V21_RAMP_MS) {
                        float wmin_u = sc_pwm_to_u(SC_MOTOR_WHEEL_MIN);
                        lin_u = wmin_u + (cruise_u - wmin_u) * ((float)el_ms / (float)SC_TIMING_V21_RAMP_MS);
                    }
                    u_tgt_l = sc_clampf(lin_u + bias, -(float)SC_MOTOR_MAX_PWM, (float)SC_MOTOR_MAX_PWM);
                    u_tgt_r = sc_clampf(lin_u - bias, -(float)SC_MOTOR_MAX_PWM, (float)SC_MOTOR_MAX_PWM);
                } else if (!st->cfg.enable_scurve) {
                    use_linear_bypass = 1;
                    float lin_u = su;
                    if (el_ms < SC_TIMING_V21_RAMP_MS) {
                        float wmin_u = sc_pwm_to_u(SC_MOTOR_WHEEL_MIN);
                        lin_u = wmin_u + (su - wmin_u) * ((float)el_ms / (float)SC_TIMING_V21_RAMP_MS);
                    }
                    sc_apply_capped_bias(lin_u, bias, cruise_u, &u_tgt_l, &u_tgt_r);
                } else {
                    sc_apply_capped_bias(su, bias, cruise_u, &u_tgt_l, &u_tgt_r);
                }
                break;
            }

            case SC_PHASE_TURN2: {
                uint8_t real_turn_haz = (st->front_hazard_conf &&
                                         (st->front_hazard_is_obs || in->raw_f < 999 || st->consec_999_f >= 4)) ? 1 : 0;
                if (!st->cfg.legacy_v21_mode && real_turn_haz) {
                    hazard_brake = 1;
                    if (st->front_hazard_is_obs) st->obs_stops++;
                    st->turn_aborts++;
                    st->turn_edge_retries++;
                    st->saved_turn_prog_deg = st->turn_prog_deg;
                    st->retry_return_phase = SC_PHASE_TURN2;
                    sc_reset_hazards(st, in->front_read_count, in->left_read_count);
                    if (st->turn_edge_retries > SC_SCHEDULER_MAX_TURN_EDGE_RETRIES) {
                        sc_enter_back(st, now, in->front_read_count, 1, 1);
                    } else {
                        sc_enter_back(st, now, in->front_read_count, 0, 1);
                    }
                    break;
                }
                if (!st->cfg.legacy_v21_mode && st->front_hazard_pre) {
                    hazard_brake = 1;
                    break;
                }
                a_max = SC_SCURVE_A_MAX_TURN_PWM_S;
                j_max = SC_SCURVE_J_MAX_TURN_PWM_S2;

                float diff_pwm = (float)(st->last_pwm_l - st->last_pwm_r);
                float signed_diff = st->turn_right ? diff_pwm : -diff_pwm;
                float norm_diff = sc_clampf(signed_diff / (2.0f * (float)SC_MOTOR_MAX_PWM), 0.0f, 1.0f);
                float omega_full_dps = sc_estimate_omega_dps(st);
                float target_deg = 90.0f;
                st->turn_prog_deg += norm_diff * omega_full_dps * v_sag * dt;

                float spd_scale = (turn_pwm > 0) ? ((float)sc_pct_to_pwm_v22(SC_PRESETS_PANEL_610W_TURN_PCT, NULL) / (float)turn_pwm) : 1.0f;
                float slope_scale = SC_SCHEDULER_TURN_OMEGA_FULL_DPS / omega_full_dps;
                uint32_t ff_dur = (uint32_t)lroundf((float)st->cfg.turn90_ms * spd_scale * slope_scale * sc_clampf(0.90f / v_sag, 0.85f, 1.40f));
                uint8_t turn_done = 0;
                uint8_t turn_stopped = (fabsf(st->u_l) < SC_MOTOR_STICTION_ZERO_EPS &&
                                        fabsf(st->u_r) < SC_MOTOR_STICTION_ZERO_EPS) ? 1 : 0;
                uint8_t in_decel = (!st->cfg.legacy_v21_mode && st->cfg.enable_scurve &&
                                    st->turn_prog_deg >= (target_deg - SC_SCHEDULER_TURN_DECEL_DEG)) ? 1 : 0;
                if (st->cfg.legacy_v21_mode || !st->cfg.enable_fast_sched) {
                    turn_done = (el_ms >= st->cfg.turn90_ms) ? 1 : 0;
                } else {
                    uint32_t min_t = (ff_dur * 55) / 100;
                    uint32_t max_t = (ff_dur * 155) / 100;
                    if ((el_ms >= min_t && ((st->turn_prog_deg >= target_deg) || (in_decel && turn_stopped))) ||
                        el_ms >= max_t) {
                        turn_done = 1;
                    }
                }
                if (turn_done) {
                    st->turn_right = !st->turn_right;
                    st->cycles_left--;
                    st->current_lane++;
                    hold_brake = 1;
                    if (st->cycles_left <= 0) {
                        sc_finish_done(st);
                    } else {
                        sc_enter_settle(st, SC_PHASE_FWD, now, in->front_read_count);
                    }
                    break;
                }
                float tu = turn_u;
                if (in_decel) {
                    u_tgt_l = 0.0f;
                    u_tgt_r = 0.0f;
                    a_max = SC_SCURVE_A_MAX_STOP_PWM_S;
                    j_max = SC_SCURVE_J_MAX_STOP_PWM_S2;
                } else {
                    u_tgt_l = st->turn_right ? tu : -tu;
                    u_tgt_r = st->turn_right ? -tu : tu;
                }
                if (!st->cfg.enable_scurve) use_linear_bypass = 1;
                break;
            }

            case SC_PHASE_DONE:
            default:
                hold_brake = 1;
                u_tgt_l = 0.0f; u_tgt_r = 0.0f;
                break;
        }
    } else if (st->mode == SC_MODE_REPLAY) {
        /* ---------------- v3.0 TEACH & REPEAT REPLAY ENGINE ---------------- */
        uint32_t el_ms = (now >= st->rep_phase_start_ms) ? (now - st->rep_phase_start_ms) : 0;
        float v_sag = sc_estimate_vsag(in);
        float omega_dps = sc_estimate_omega_dps(st);
        float wmin_u = sc_pwm_to_u(SC_MOTOR_WHEEL_MIN);

        if (st->replay_idx < 0 || st->replay_idx >= st->teach_count) {
            st->replay_active = 0;
            st->rep_sub = SC_REP_DONE;
            st->roller_on = 0;
            st->mission_done = 1;
            st->mode = SC_MODE_MANUAL;
            hold_brake = 1;
        } else if (st->rep_sub == SC_REP_CAL) {
            hold_brake = 1;
            if (sc_step_cal_samples(st, in, el_ms) == 1) {
                st->rep_sub = SC_REP_SETTLE;
                st->rep_phase_start_ms = now;
                st->rep_settle_f_seen = in->front_read_count;
                st->roller_on = st->teach_segs[st->replay_idx].roller_on;
            }
        } else if (st->rep_sub == SC_REP_SETTLE) {
            u_tgt_l = 0.0f; u_tgt_r = 0.0f;
            a_max = SC_SCURVE_A_MAX_STOP_PWM_S;
            j_max = SC_SCURVE_J_MAX_STOP_PWM_S2;
            if (fabsf(st->u_l) < SC_MOTOR_STICTION_ZERO_EPS &&
                fabsf(st->u_r) < SC_MOTOR_STICTION_ZERO_EPS) {
                hold_brake = 1;
            }
            const ScTeachSeg* seg = &st->teach_segs[st->replay_idx];
            uint8_t needs_front_clear = (seg->kind != SC_SEG_BACK) ? 1 : 0;
            if (needs_front_clear && st->front_hazard_conf) {
                hazard_brake = 1;
                if (st->front_hazard_is_obs) st->obs_stops++;
                else                         st->edge_stops++;
                sc_reset_hazards(st, in->front_read_count, in->left_read_count);
                st->rep_sub = SC_REP_RETREAT;
                st->rep_phase_start_ms = now;
                st->rep_retreat_abort_after = 0;
                st->rep_retreat_advance_next = 0;
                st->rep_retreat_last_f = in->front_read_count;
                st->rep_retreat_clear_pings = 0;
                st->rep_retreat_prog_m = 0.0f;
                st->rep_retreat_post_clear_m = 0.0f;
            } else if (needs_front_clear && st->front_hazard_pre) {
                hold_brake = 1;
            } else {
                uint8_t ping_ok = (!needs_front_clear || in->front_read_count != st->rep_settle_f_seen ||
                                   el_ms >= SC_TIMING_SETTLE_MS + 110) ? 1 : 0;
                if (el_ms >= SC_TIMING_SETTLE_MS && ping_ok) {
                    sc_reset_hazards(st, in->front_read_count, in->left_read_count);
                    st->rep_sub = SC_REP_RUN;
                    st->rep_phase_start_ms = now;
                    st->roller_on = seg->roller_on;
                }
            }
        } else if (st->rep_sub == SC_REP_RETREAT) {
            /* Safe reverse out of unexpected obstacle or edge during Replay */
            if (el_ms < 120) {
                hold_brake = 1;
            } else {
                float ret_u = sc_pwm_to_u(sc_auto_pwm(st, SC_MANUAL_GUARD_RETREAT_SPEED_PCT, NULL));
                float exec_rev = 0.5f * (float)(abs(prev_pwm_l) + abs(prev_pwm_r));
                float d_step = (exec_rev / (float)SC_MOTOR_MAX_PWM) * SC_MOTOR_V_FRESH_PWM_MPS * v_sag * dt;
                if (prev_pwm_l < 0 || prev_pwm_r < 0) st->rep_retreat_prog_m += d_step;

                if (in->front_read_count != st->rep_retreat_last_f) {
                    st->rep_retreat_last_f = in->front_read_count;
                    uint8_t f_ok = (!st->edge_armed)
                        ? (in->raw_f > 3 && in->raw_f < 999)
                        : (in->raw_f < 999 && in->raw_f < st->edge_threshold && in->raw_f > st->obstacle_threshold);
                    if (f_ok) st->rep_retreat_clear_pings++;
                    else      st->rep_retreat_clear_pings = 0;
                }
                if (st->rep_retreat_clear_pings > 0 && (prev_pwm_l < 0 || prev_pwm_r < 0)) {
                    st->rep_retreat_post_clear_m += d_step;
                } else if (st->rep_retreat_clear_pings == 0) {
                    st->rep_retreat_post_clear_m = 0.0f;
                }

                uint8_t done_ret = (st->rep_retreat_prog_m >= SC_TEACH_REPLAY_RETREAT_DIST_M &&
                                    st->rep_retreat_post_clear_m >= SC_MANUAL_GUARD_RETREAT_POST_CLEAR_M &&
                                    st->rep_retreat_clear_pings >= SC_MANUAL_GUARD_CLEAR_PINGS_REQ &&
                                    el_ms >= SC_MANUAL_GUARD_RETREAT_MIN_MS) ? 1 : 0;
                if (done_ret || el_ms >= SC_MANUAL_GUARD_RETREAT_MAX_MS) {
                    hold_brake = 1;
                    sc_reset_hazards(st, in->front_read_count, in->left_read_count);
                    if (st->rep_retreat_abort_after || st->rep_retreat_clear_pings < SC_MANUAL_GUARD_CLEAR_PINGS_REQ) {
                        st->replay_active = 0;
                        st->replay_hazard_paused = 1;
                        st->rep_sub = SC_REP_DONE;
                        st->roller_on = 0;
                        st->mode = SC_MODE_MANUAL;
                    } else if (st->rep_retreat_advance_next) {
                        sc_replay_advance(st, now, in->front_read_count);
                    } else {
                        st->rep_sub = SC_REP_SETTLE;
                        st->rep_phase_start_ms = now;
                        st->rep_settle_f_seen = in->front_read_count;
                    }
                } else if (st->rep_retreat_clear_pings >= SC_MANUAL_GUARD_CLEAR_PINGS_REQ &&
                           st->rep_retreat_prog_m >= (SC_TEACH_REPLAY_RETREAT_DIST_M - 0.018f)) {
                    u_tgt_l = 0.0f; u_tgt_r = 0.0f;
                    a_max = SC_SCURVE_A_MAX_STOP_PWM_S;
                    j_max = SC_SCURVE_J_MAX_STOP_PWM_S2;
                } else {
                    u_tgt_l = -ret_u; u_tgt_r = -ret_u;
                }
            }
        } else { /* SC_REP_RUN */
            const ScTeachSeg* seg = &st->teach_segs[st->replay_idx];
            st->roller_on = seg->roller_on;

            /* Integrate executed sag-compensated ZOH progress */
            float net_pwm = 0.5f * (float)(prev_pwm_l + prev_pwm_r);
            float diff_pwm = 0.5f * (float)(prev_pwm_l - prev_pwm_r);
            st->rep_dist_m += (fabsf(net_pwm) / (float)SC_MOTOR_MAX_PWM) * SC_MOTOR_V_FRESH_PWM_MPS * v_sag * dt;
            st->rep_turn_deg += (fabsf(diff_pwm) / (float)SC_MOTOR_MAX_PWM) * omega_dps * v_sag * dt;

            /* Safety supervisor check for forward / turn / arc segments */
            if (seg->kind != SC_SEG_BACK) {
                uint8_t real_rep_haz = (st->left_cliff_abort ||
                    (st->front_hazard_conf && (st->front_hazard_is_obs || in->raw_f < 999 || st->consec_999_f >= 4))) ? 1 : 0;
                if (real_rep_haz) {
                    hazard_brake = 1;
                    if (st->front_hazard_is_obs) st->obs_stops++;
                    else                         st->edge_stops++;

                    uint8_t expected_edge = (!st->front_hazard_is_obs &&
                                             seg->end_on_hazard &&
                                             (seg->target_dist_m < 0.30f ||
                                              st->rep_dist_m >= seg->target_dist_m * SC_TEACH_REPLAY_EDGE_ANCHOR_FRAC)) ? 1 : 0;
                    sc_reset_hazards(st, in->front_read_count, in->left_read_count);
                    if (expected_edge) {
                        uint8_t next_is_back = ((st->replay_idx + 1) < st->teach_count &&
                                                st->teach_segs[st->replay_idx + 1].kind == SC_SEG_BACK) ? 1 : 0;
                        if (next_is_back) {
                            sc_replay_advance(st, now, in->front_read_count);
                        } else {
                            st->rep_sub = SC_REP_RETREAT;
                            st->rep_phase_start_ms = now;
                            st->rep_retreat_abort_after = 0;
                            st->rep_retreat_advance_next = 1;
                            st->rep_retreat_last_f = in->front_read_count;
                            st->rep_retreat_clear_pings = 0;
                            st->rep_retreat_prog_m = 0.0f;
                            st->rep_retreat_post_clear_m = 0.0f;
                        }
                    } else {
                        /* Unexpected obstacle or early cliff: reverse safely out of danger zone & pause */
                        st->rep_sub = SC_REP_RETREAT;
                        st->rep_phase_start_ms = now;
                        st->rep_retreat_abort_after = 1;
                        st->rep_retreat_advance_next = 0;
                        st->rep_retreat_last_f = in->front_read_count;
                        st->rep_retreat_clear_pings = 0;
                        st->rep_retreat_prog_m = 0.0f;
                        st->rep_retreat_post_clear_m = 0.0f;
                    }
                } else if (st->front_hazard_pre || st->front_hazard_conf) {
                    hazard_brake = 1;
                }
            }

            if (!hazard_brake && st->rep_sub == SC_REP_RUN) {
                uint8_t rep_stopped = (fabsf(st->u_l) < SC_MOTOR_STICTION_ZERO_EPS &&
                                       fabsf(st->u_r) < SC_MOTOR_STICTION_ZERO_EPS) ? 1 : 0;
                float overrun_mult = (seg->kind == SC_SEG_FWD && seg->end_on_hazard)
                    ? SC_TEACH_REPLAY_EDGE_OVERRUN_FRAC : 1.0f;
                uint32_t max_seg_ms = (uint32_t)lroundf((float)(seg->dur_ms + 900) * overrun_mult *
                                                        sc_clampf(1.20f / v_sag, 1.15f, 2.10f));

                if (seg->kind == SC_SEG_TURN_R || seg->kind == SC_SEG_TURN_L) {
                    a_max = SC_SCURVE_A_MAX_TURN_PWM_S;
                    j_max = SC_SCURVE_J_MAX_TURN_PWM_S2;
                    float tu = 0.5f * (fabsf(seg->cmd_u_l) + fabsf(seg->cmd_u_r));
                    if (tu < wmin_u + 2.0f) tu = user_turn_cap_u;
                    float decel_deg = sc_clampf(SC_SCHEDULER_TURN_DECEL_DEG * (tu / 160.0f), 4.0f, 11.0f);
                    float rem_deg = seg->target_turn_deg - st->rep_turn_deg;
                    uint8_t next_smooth = ((st->replay_idx + 1) < st->teach_count &&
                        !sc_seg_needs_corner_settle((ScSegKind)seg->kind,
                            (ScSegKind)st->teach_segs[st->replay_idx + 1].kind)) ? 1 : 0;
                    uint8_t in_decel = (!next_smooth && el_ms >= 120 && rem_deg <= decel_deg) ? 1 : 0;

                    if (rem_deg <= 0.0f || (in_decel && rep_stopped) || el_ms >= max_seg_ms) {
                        hold_brake = 1;
                        sc_replay_advance(st, now, in->front_read_count);
                    } else if (in_decel) {
                        u_tgt_l = 0.0f;
                        u_tgt_r = 0.0f;
                        a_max = SC_SCURVE_A_MAX_STOP_PWM_S;
                        j_max = SC_SCURVE_J_MAX_STOP_PWM_S2;
                    } else {
                        u_tgt_l = (seg->kind == SC_SEG_TURN_R) ? tu : -tu;
                        u_tgt_r = (seg->kind == SC_SEG_TURN_R) ? -tu : tu;
                    }
                } else {
                    /* SC_SEG_FWD, SC_SEG_BACK, or SC_SEG_ARC */
                    float goal_m = seg->target_dist_m;
                    if (seg->kind == SC_SEG_FWD && seg->end_on_hazard) {
                        goal_m = seg->target_dist_m * SC_TEACH_REPLAY_EDGE_OVERRUN_FRAC;
                    }
                    float rem_m = goal_m - st->rep_dist_m;
                    uint8_t next_smooth = ((st->replay_idx + 1) < st->teach_count &&
                        !sc_seg_needs_corner_settle((ScSegKind)seg->kind,
                            (ScSegKind)st->teach_segs[st->replay_idx + 1].kind)) ? 1 : 0;
                    uint8_t in_decel = (!next_smooth && !seg->end_on_hazard &&
                                        el_ms >= 120 && rem_m <= 0.018f) ? 1 : 0;
                    uint8_t arc_turn_done = (seg->kind == SC_SEG_ARC && goal_m < 0.02f &&
                                             st->rep_turn_deg >= seg->target_turn_deg) ? 1 : 0;

                    if (rem_m <= 0.0f || (in_decel && rep_stopped) || arc_turn_done || el_ms >= max_seg_ms) {
                        if (!next_smooth) hold_brake = 1;
                        sc_replay_advance(st, now, in->front_read_count);
                    } else if (in_decel) {
                        u_tgt_l = 0.0f;
                        u_tgt_r = 0.0f;
                        a_max = SC_SCURVE_A_MAX_STOP_PWM_S;
                        j_max = SC_SCURVE_J_MAX_STOP_PWM_S2;
                    } else {
                        if (seg->kind == SC_SEG_BACK) {
                            float bu = 0.5f * (fabsf(seg->cmd_u_l) + fabsf(seg->cmd_u_r));
                            if (bu < wmin_u + 2.0f) bu = user_fwd_cap_u;
                            u_tgt_l = -bu;
                            u_tgt_r = -bu;
                        } else if (seg->kind == SC_SEG_FWD) {
                            float fu = 0.5f * (fabsf(seg->cmd_u_l) + fabsf(seg->cmd_u_r));
                            if (fu < wmin_u + 2.0f) fu = user_fwd_cap_u;
                            if (seg->end_on_hazard &&
                                st->rep_dist_m >= seg->target_dist_m * SC_TEACH_REPLAY_SLOWDOWN_FRAC) {
                                float creep_u = sc_pwm_to_u(sc_auto_pwm(st, SC_SCHEDULER_CREEP_SPEED_PCT, NULL));
                                if (fu > creep_u) fu = creep_u;
                            }
                            if (fu > u_vmax) fu = u_vmax;

                            float bias = sc_compute_left_trim(st, in, fu, dt);
                            if (bias == 0.0f && seg->ref_left_cm > 0 && !st->left_surface_mode &&
                                in->dist_l >= 2 && in->dist_l < 45 && fu > wmin_u + 6.0f) {
                                int32_t err_cm = (int32_t)seg->ref_left_cm - in->dist_l;
                                if (abs(err_cm) > SC_SAFETY_DRIFT_DEADBAND_CM) {
                                    bias = sc_clampf((float)err_cm * SC_TEACH_REPLAY_LEFT_KP_PWM_CM,
                                                     -SC_TEACH_REPLAY_LEFT_MAX_TRIM_PWM,
                                                     SC_TEACH_REPLAY_LEFT_MAX_TRIM_PWM);
                                }
                            }
                            u_tgt_l = sc_clampf(fu + 0.5f * bias, wmin_u, (float)SC_MOTOR_MAX_PWM);
                            u_tgt_r = sc_clampf(fu - 0.5f * bias, wmin_u, (float)SC_MOTOR_MAX_PWM);
                        } else { /* SC_SEG_ARC */
                            float ul = seg->cmd_u_l;
                            float ur = seg->cmd_u_r;
                            if (ul + ur > 2.0f * u_vmax && (ul + ur) > 1.0f) {
                                float sc = (2.0f * u_vmax) / (ul + ur);
                                ul *= sc;
                                ur *= sc;
                            }
                            u_tgt_l = sc_clampf(ul, -(float)SC_MOTOR_MAX_PWM, (float)SC_MOTOR_MAX_PWM);
                            u_tgt_r = sc_clampf(ur, -(float)SC_MOTOR_MAX_PWM, (float)SC_MOTOR_MAX_PWM);
                        }
                    }
                }
            }
        }
    } else {
        /* ---------------- SC_MODE_MANUAL + v3.0 ACTIVE HAZARD GUARD & AUTO-RETREAT ---------------- */
        int32_t top_pwm = sc_pct_to_wheel(st->cfg.drive_pct);
        float top_u = sc_pwm_to_u(top_pwm);
        float fwd = joy_nonzero ? (((float)jy / 100.0f) * top_u) : 0.0f;
        float trn = joy_nonzero ? (((float)jx / 100.0f) * top_u) : 0.0f;
        raw_man_fwd = fwd;
        raw_man_trn = trn;

        if (st->cfg.legacy_v21_mode) {
            if (joy_nonzero) {
                if ((st->front_hazard_pre || st->front_hazard_conf) && fwd > 0.0f) {
                    fwd = 0.0f;
                    if (fabsf(trn) < SC_MOTOR_STICTION_ZERO_EPS) hazard_brake = 1;
                }
                u_tgt_l = sc_clampf(fwd + trn, -(float)SC_MOTOR_MAX_PWM, (float)SC_MOTOR_MAX_PWM);
                u_tgt_r = sc_clampf(fwd - trn, -(float)SC_MOTOR_MAX_PWM, (float)SC_MOTOR_MAX_PWM);
            } else {
                u_tgt_l = 0.0f; u_tgt_r = 0.0f;
                a_max = SC_SCURVE_A_MAX_STOP_PWM_S;
                j_max = SC_SCURVE_J_MAX_STOP_PWM_S2;
            }
        } else {
            uint8_t front_clear_now = (!st->front_hazard_pre && !st->front_hazard_conf &&
                                       (!st->edge_armed || (in->raw_f < 999 &&
                                                            in->raw_f < st->edge_threshold &&
                                                            in->raw_f > st->obstacle_threshold))) ? 1 : 0;
            uint8_t left_clear_now = (!st->left_cliff_abort &&
                                      (!st->left_surface_mode || (in->dist_l < 999 &&
                                                                  in->dist_l < st->left_edge_threshold))) ? 1 : 0;

            if (front_clear_now && left_clear_now) {
                st->manual_retreat_cooldown = 0;
            }

            /* Clear danger-zone forward latch once operator releases forward stick (or reverses/turns) on clear glass */
            if (st->manual_block_fwd && !st->manual_retreat_active) {
                if (jy < SC_SAFETY_JOY_DEADBAND && front_clear_now && left_clear_now) {
                    st->manual_block_fwd = 0;
                }
            }

            /* Confirmed edge, obstacle, or left cliff -> trigger automatic safe retreat out of danger zone! */
            uint8_t hazard_confirmed = (st->front_hazard_conf || (st->left_surface_mode && st->left_cliff_abort)) ? 1 : 0;
            uint8_t driving_into_haz = (jy > -35) ? 1 : 0;
            if (!st->manual_retreat_active && !st->manual_retreat_cooldown &&
                hazard_confirmed && driving_into_haz) {
                hazard_brake = 1;
                if (st->front_hazard_is_obs) st->obs_stops++;
                else                         st->edge_stops++;
                st->manual_retreats++;

                /* If recording a forward/turn/arc segment, close & anchor it before recording the retreat */
                if (st->teach_recording && st->rec_has_open && st->rec_open.kind != SC_SEG_BACK) {
                    st->rec_open.end_on_hazard = 1;
                    sc_teach_commit_open(st);
                }

                st->manual_retreat_active = 1;
                st->manual_retreat_from_left = (st->left_surface_mode && st->left_cliff_abort) ? 1 : 0;
                st->manual_retreat_start_ms = now;
                st->manual_retreat_last_f = in->front_read_count;
                st->manual_retreat_clear_pings = 0;
                st->manual_retreat_prog_m = 0.0f;
                st->manual_retreat_post_clear_m = 0.0f;
                st->manual_block_fwd = 1;
                sc_reset_hazards(st, in->front_read_count, in->left_read_count);
            }

            if (st->manual_retreat_active) {
                uint32_t ret_el_ms = (now >= st->manual_retreat_start_ms) ? (now - st->manual_retreat_start_ms) : 0;
                if (ret_el_ms < 120) {
                    hold_brake = 1;
                } else {
                    float v_sag = sc_estimate_vsag(in);
                    float ret_u = sc_pwm_to_u(sc_auto_pwm(st, SC_MANUAL_GUARD_RETREAT_SPEED_PCT, NULL));
                    if (fwd < -ret_u) ret_u = -fwd; /* operator may pull even faster reverse */

                    float exec_rev = 0.5f * (float)(abs(prev_pwm_l) + abs(prev_pwm_r));
                    float d_step = (exec_rev / (float)SC_MOTOR_MAX_PWM) * SC_MOTOR_V_FRESH_PWM_MPS * v_sag * dt;
                    if (prev_pwm_l < 0 || prev_pwm_r < 0) {
                        st->manual_retreat_prog_m += d_step;
                    }

                    if (in->front_read_count != st->manual_retreat_last_f) {
                        st->manual_retreat_last_f = in->front_read_count;
                        uint8_t f_ok = (!st->edge_armed)
                            ? (in->raw_f > 3 && in->raw_f < 999)
                            : (in->raw_f < 999 && in->raw_f < st->edge_threshold && in->raw_f > st->obstacle_threshold);
                        uint8_t l_ok = (!st->manual_retreat_from_left || !st->left_surface_mode ||
                                        (in->dist_l < 999 && in->dist_l < st->left_edge_threshold));
                        if (f_ok && l_ok) st->manual_retreat_clear_pings++;
                        else              st->manual_retreat_clear_pings = 0;
                    }
                    if (st->manual_retreat_clear_pings > 0 && (prev_pwm_l < 0 || prev_pwm_r < 0)) {
                        st->manual_retreat_post_clear_m += d_step;
                    } else if (st->manual_retreat_clear_pings == 0) {
                        st->manual_retreat_post_clear_m = 0.0f;
                    }

                    uint8_t done_ret = (st->manual_retreat_prog_m >= SC_MANUAL_GUARD_RETREAT_MIN_DIST_M &&
                                        st->manual_retreat_post_clear_m >= SC_MANUAL_GUARD_RETREAT_POST_CLEAR_M &&
                                        st->manual_retreat_clear_pings >= SC_MANUAL_GUARD_CLEAR_PINGS_REQ &&
                                        ret_el_ms >= SC_MANUAL_GUARD_RETREAT_MIN_MS) ? 1 : 0;
                    if (done_ret || ret_el_ms >= SC_MANUAL_GUARD_RETREAT_MAX_MS) {
                        st->manual_retreat_active = 0;
                        st->manual_retreat_cooldown = (st->manual_retreat_clear_pings < SC_MANUAL_GUARD_CLEAR_PINGS_REQ) ? 1 : 0;
                        st->manual_block_fwd = (jy >= SC_SAFETY_JOY_DEADBAND || st->manual_retreat_cooldown) ? 1 : 0;
                        sc_reset_hazards(st, in->front_read_count, in->left_read_count);
                        u_tgt_l = 0.0f; u_tgt_r = 0.0f;
                        a_max = SC_SCURVE_A_MAX_STOP_PWM_S;
                        j_max = SC_SCURVE_J_MAX_STOP_PWM_S2;
                    } else if (st->manual_retreat_clear_pings >= SC_MANUAL_GUARD_CLEAR_PINGS_REQ &&
                               st->manual_retreat_prog_m >= (SC_MANUAL_GUARD_RETREAT_MIN_DIST_M - 0.015f) &&
                               st->manual_retreat_post_clear_m >= (SC_MANUAL_GUARD_RETREAT_POST_CLEAR_M - 0.015f)) {
                        u_tgt_l = 0.0f; u_tgt_r = 0.0f;
                        a_max = SC_SCURVE_A_MAX_STOP_PWM_S;
                        j_max = SC_SCURVE_J_MAX_STOP_PWM_S2;
                    } else if (st->manual_retreat_from_left) {
                        /* Angle gently right while reversing so left outrigger clears left edge */
                        u_tgt_l = -ret_u * 0.80f;
                        u_tgt_r = -ret_u;
                    } else {
                        u_tgt_l = -ret_u;
                        u_tgt_r = -ret_u;
                    }
                }
            } else if (joy_nonzero) {
                if (fwd > u_vmax) fwd = u_vmax;

                /* Danger-zone guard: block forward on pre-brake, confirmed hazard, or latched post-retreat hold */
                if ((st->front_hazard_pre || st->front_hazard_conf || st->manual_block_fwd) && fwd > 0.0f) {
                    fwd = 0.0f;
                    if (fabsf(trn) < SC_MOTOR_STICTION_ZERO_EPS &&
                        (st->front_hazard_pre || st->front_hazard_conf ||
                         (st->u_l + st->u_r) > 2.0f * SC_MOTOR_STICTION_ZERO_EPS)) {
                        hazard_brake = 1;
                    }
                }
                /* Left surface/wall guard in manual mode: block turning left into cliff or wall */
                if (st->left_surface_mode && (st->left_edge_streak >= SC_SAFETY_LEFT_BIAS_STREAK || st->left_cliff_abort)) {
                    if (trn < 0.0f) trn = 0.0f;
                    if (st->left_cliff_abort && fwd > 0.0f) fwd = 0.0f;
                } else if (!st->left_surface_mode && in->dist_l < 999 && in->dist_l <= SC_SAFETY_LEFT_WALL_CM) {
                    if (trn < 0.0f) trn = 0.0f;
                }

                if (fabsf(fwd) < SC_MOTOR_STICTION_ZERO_EPS && fabsf(trn) < SC_MOTOR_STICTION_ZERO_EPS) {
                    u_tgt_l = 0.0f; u_tgt_r = 0.0f;
                    a_max = SC_SCURVE_A_MAX_STOP_PWM_S;
                    j_max = SC_SCURVE_J_MAX_STOP_PWM_S2;
                } else {
                    u_tgt_l = sc_clampf(fwd + trn, -(float)SC_MOTOR_MAX_PWM, (float)SC_MOTOR_MAX_PWM);
                    u_tgt_r = sc_clampf(fwd - trn, -(float)SC_MOTOR_MAX_PWM, (float)SC_MOTOR_MAX_PWM);
                }
            } else {
                u_tgt_l = 0.0f;
                u_tgt_r = 0.0f;
                a_max = SC_SCURVE_A_MAX_STOP_PWM_S;
                j_max = SC_SCURVE_J_MAX_STOP_PWM_S2;
            }
        }
    }

    /* STEP 4: Motor Output Stage — S-Curve Ramp + Stiction Map (ONLY hazard_brake bypasses) */
    int32_t out_l = 0, out_r = 0;
    uint8_t brk_l = 0, brk_r = 0;

    if (hazard_brake) {
        if (st->front_hazard_pre && !st->front_hazard_conf && !st->cfg.legacy_v21_mode) {
            if (!st->in_pre_brake) {
                st->u_pre_l = st->u_l;
                st->u_pre_r = st->u_r;
                st->in_pre_brake = 1;
            }
            st->u_l = st->u_pre_l * 0.22f; st->a_l = 0.0f;
            st->u_r = st->u_pre_r * 0.22f; st->a_r = 0.0f;
        } else {
            sc_reset_ramp(st);
        }
        out_l = 0; out_r = 0;
        brk_l = 1; brk_r = 1;
    } else if (hold_brake) {
        sc_reset_ramp(st);
        out_l = 0; out_r = 0;
        brk_l = 1; brk_r = 1;
    } else {
        st->in_pre_brake = 0;
        if (use_linear_bypass || !st->cfg.enable_scurve) {
            st->u_l = u_tgt_l; st->a_l = 0.0f;
            st->u_r = u_tgt_r; st->a_r = 0.0f;
        } else {
            sc_ramp_axis(&st->u_l, &st->a_l, u_tgt_l, dt, a_max, j_max);
            sc_ramp_axis(&st->u_r, &st->a_r, u_tgt_r, dt, a_max, j_max);
        }
        out_l = sc_stiction_map(st->u_l);
        out_r = sc_stiction_map(st->u_r);
        /* Enforce absolute hard speed ceiling on every AUTO tick (except smooth downward slider ramp) */
        if (!st->cfg.legacy_v21_mode && st->mode == SC_MODE_AUTO && st->slider_decel_ms == 0 && active_pwm_cap > 0) {
            out_l = sc_clampi(out_l, -active_pwm_cap, active_pwm_cap);
            out_r = sc_clampi(out_r, -active_pwm_cap, active_pwm_cap);
        }
        /* Never free-coast on tilted glass when a wheel is commanded to 0 PWM */
        brk_l = (!st->cfg.legacy_v21_mode && out_l == 0) ? 1 : 0;
        brk_r = (!st->cfg.legacy_v21_mode && out_r == 0) ? 1 : 0;
    }

    /* STEP 5: Teach & Repeat Recorder (captures executed ZOH waveform + glitch-filtered context) */
    sc_teach_record_tick(st, in, prev_pwm_l, prev_pwm_r, out_l, out_r,
                         u_tgt_l, u_tgt_r, raw_man_fwd, raw_man_trn, dt_ms, dt);

    /* Estimate forward speed for next tick's v_max latency compensation */
    float avg_pwm = 0.5f * (float)(out_l + out_r);
    float v_cmd_est = (avg_pwm / (float)SC_MOTOR_MAX_PWM) * SC_MOTOR_V_FULL_PWM_MPS;
    st->v_est_mps += (v_cmd_est - st->v_est_mps) * sc_clampf(dt / SC_MOTOR_MOTOR_LAG_S, 0.0f, 1.0f);

    st->last_pwm_l = out_l;
    st->last_pwm_r = out_r;
    st->last_brake_l = brk_l;
    st->last_brake_r = brk_r;

    if (out) {
        out->pwm_l = out_l;
        out->pwm_r = out_r;
        out->brake_l = brk_l;
        out->brake_r = brk_r;
        out->roller_on = st->roller_on;
        out->urgent_front_confirm = st->urgent_front_confirm;
        out->speed_floor_warn = st->speed_floor_warn;
        out->pad0 = 0;
        out->active_pwm_cap = active_pwm_cap;
        out->v_max_mps = v_max_mps;
        out->u_l = st->u_l;
        out->u_r = st->u_r;
        out->mode = (int32_t)st->mode;
        out->phase = (int32_t)st->phase;
        out->fault = (int32_t)st->fault;
    }
}

SC_API const char* sc_mode_name(int32_t mode) {
    switch ((ScMode)mode) {
        case SC_MODE_AUTO:     return "AUTO";
        case SC_MODE_OVERRIDE: return "OVERRIDE";
        case SC_MODE_FAULT:    return "FAULT";
        case SC_MODE_REPLAY:   return "REPLAY";
        case SC_MODE_MANUAL:
        default:               return "MANUAL";
    }
}

SC_API const char* sc_seg_kind_name(int32_t kind) {
    switch ((ScSegKind)kind) {
        case SC_SEG_FWD:    return "FWD";
        case SC_SEG_BACK:   return "BACK";
        case SC_SEG_TURN_R: return "TURN_R";
        case SC_SEG_TURN_L: return "TURN_L";
        case SC_SEG_ARC:    return "ARC";
        case SC_SEG_IDLE:
        default:            return "IDLE";
    }
}

SC_API const char* sc_phase_name(const ScCore* st) {
    if (st->mode == SC_MODE_FAULT) return sc_fault_name((int32_t)st->fault);
    if (st->mode == SC_MODE_OVERRIDE) {
        if (st->ov_sub == SC_OV_HOLD)    return "OV_HOLD";
        if (st->ov_sub == SC_OV_RECHECK) return "OV_CHECK";
        return "OVERRIDE";
    }
    if (st->mode == SC_MODE_REPLAY) {
        if (st->rep_sub == SC_REP_CAL)     return "CAL";
        if (st->rep_sub == SC_REP_SETTLE)  return "SETTLE";
        if (st->rep_sub == SC_REP_RETREAT) return "RETREAT";
        if (st->replay_idx >= 0 && st->replay_idx < st->teach_count) {
            return sc_seg_kind_name((int32_t)st->teach_segs[st->replay_idx].kind);
        }
        return "REPLAY";
    }
    if (st->mode == SC_MODE_MANUAL) {
        if (st->manual_retreat_active) return "RETREAT";
        if (st->teach_recording)       return "REC";
        if (st->replay_hazard_paused)  return "SAFE_STOP";
    }
    if (!st->auto_active) return st->mission_done ? "DONE" : "IDLE";
    switch (st->phase) {
        case SC_PHASE_CAL:    return "CAL";
        case SC_PHASE_FWD:    return (st->front_hazard_pre || st->front_hazard_conf) ? "CHECK" : "LANE";
        case SC_PHASE_BACK:   return "BACK";
        case SC_PHASE_SETTLE: return "SETTLE";
        case SC_PHASE_TURN1:
        case SC_PHASE_TURN2:  return "TURN";
        case SC_PHASE_SHIFT:  return (st->front_hazard_pre || st->front_hazard_conf) ? "CHECK" : "SHIFT";
        default:              return "IDLE";
    }
}

SC_API const char* sc_fault_name(int32_t fault) {
    switch ((ScFaultCode)fault) {
        case SC_FAULT_SENSOR_DROPOUT: return "SENSOR_DROPOUT";
        case SC_FAULT_EDGE_GUARD:     return "EDGE_GUARD_FAIL";
        case SC_FAULT_CAL_INVALID:    return "CAL_INVALID";
        case SC_FAULT_UNDERVOLT:      return "BATTERY_UNDERVOLT";
        case SC_FAULT_RHOLD_LOSS:     return "RHOLD_KEEPALIVE_LOSS";
        case SC_FAULT_SLIP_PROGRESS:  return "SLIP_PROGRESS_ANOMALY";
        case SC_FAULT_NONE:
        default:                      return "NONE";
    }
}
