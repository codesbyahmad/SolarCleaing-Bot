#pragma once
/*
 * SolarCleaner v3.0 — Arduino-Free Control Core (Header)
 * Shared 1:1 between ESP32-S3 firmware (SolarCleaner.ino) and 500 Hz Python digital twin.
 * All numeric constants originate from params.json via auto-generated config.h.
 */

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

#ifdef _WIN32
  #ifdef SC_BUILD_DLL
    #define SC_API __declspec(dllexport)
  #else
    #define SC_API
  #endif
#else
  #define SC_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SC_MODE_MANUAL   = 0,
    SC_MODE_AUTO     = 1,
    SC_MODE_OVERRIDE = 2,
    SC_MODE_FAULT    = 3,
    SC_MODE_REPLAY   = 4
} ScMode;

typedef enum {
    SC_PHASE_CAL    = 0,
    SC_PHASE_FWD    = 1,
    SC_PHASE_BACK   = 2,
    SC_PHASE_SETTLE = 3,
    SC_PHASE_TURN1  = 4,
    SC_PHASE_SHIFT  = 5,
    SC_PHASE_TURN2  = 6,
    SC_PHASE_DONE   = 7
} ScAutoPhase;

typedef enum {
    SC_OV_ACTIVE   = 0,
    SC_OV_HOLD     = 1,
    SC_OV_RECHECK  = 2
} ScOverrideSub;

typedef enum {
    SC_REP_CAL     = 0,
    SC_REP_SETTLE  = 1,
    SC_REP_RUN     = 2,
    SC_REP_RETREAT = 3,
    SC_REP_DONE    = 4
} ScReplaySub;

typedef enum {
    SC_SEG_IDLE   = 0,
    SC_SEG_FWD    = 1,
    SC_SEG_BACK   = 2,
    SC_SEG_TURN_R = 3,
    SC_SEG_TURN_L = 4,
    SC_SEG_ARC    = 5
} ScSegKind;

typedef enum {
    SC_FAULT_NONE           = 0,
    SC_FAULT_SENSOR_DROPOUT = 1,
    SC_FAULT_EDGE_GUARD     = 2,
    SC_FAULT_CAL_INVALID    = 3,
    SC_FAULT_UNDERVOLT      = 4,
    SC_FAULT_RHOLD_LOSS     = 5,
    SC_FAULT_SLIP_PROGRESS  = 6
} ScFaultCode;

typedef struct {
    uint8_t  kind;            /* ScSegKind */
    uint8_t  roller_on;       /* 0 or 1 */
    uint8_t  end_on_hazard;   /* 1 if forward/arc segment ended at confirmed hazard */
    uint8_t  ref_left_cm;     /* 0 if unset, else clean median left reference (cm) */
    uint32_t dur_ms;          /* active recorded duration (ms) */
    float    cmd_u_l;         /* weighted nominal continuous left motor command (-255..255) */
    float    cmd_u_r;         /* weighted nominal continuous right motor command (-255..255) */
    float    target_dist_m;   /* sag-normalized integrated linear distance magnitude (m) */
    float    target_turn_deg; /* sag-normalized integrated yaw magnitude (deg) */
} ScTeachSeg;

typedef struct {
    uint32_t max_fwd_ms;
    uint32_t back_ms;
    uint32_t turn90_ms;
    uint32_t shift_ms;
    float    lane_step_m;
    int32_t  speed_pct;
    int32_t  turn_pct;
    int32_t  total_lanes;
    int32_t  drive_pct;
    int32_t  roller_pct;
    float    tilt_deg;
    float    mu_est;
    uint8_t  enable_scurve;      /* 1 = 20 ms jerk-limited S-curve, 0 = linear ramp */
    uint8_t  enable_fast_sched;  /* 1 = lane learning + cal-once + closed-loop progress, 0 = v2.1 schedule */
    uint8_t  legacy_v21_mode;    /* 1 = exact v2.1 control logic */
} ScConfig;

typedef struct {
    uint32_t now_ms;
    int32_t  raw_f;
    int32_t  dist_f;
    uint32_t front_read_count;
    int32_t  raw_l;
    int32_t  dist_l;
    uint32_t left_read_count;
    int32_t  joy_x;              /* -100..100 */
    int32_t  joy_y;              /* -100..100 */
    uint32_t last_joy_ms;
    uint8_t  joy_fresh;          /* 1 if joystick actively commanded since last stop */
    int32_t  vbat_mv;            /* 0 if ADC unwired, else millivolts */
    uint8_t  rhold_active;       /* 1 if /rhold was active */
    uint32_t rhold_last_ms;      /* timestamp of last /rhold keepalive */
    uint8_t  rhold_expect;       /* 1 if client armed /rhold keep-alive monitor */
    float    measured_v_mps;     /* optional velocity feedback (0 if open-loop on MCU) */
} ScInput;

typedef struct {
    int32_t  pwm_l;              /* ALWAYS 0 or [-255..-90] or [90..255] */
    int32_t  pwm_r;              /* ALWAYS 0 or [-255..-90] or [90..255] */
    uint8_t  brake_l;
    uint8_t  brake_r;
    uint8_t  roller_on;
    uint8_t  urgent_front_confirm;
    uint8_t  speed_floor_warn;
    uint8_t  pad0;
    int32_t  active_pwm_cap;     /* Hard PWM ceiling active on this tick */
    float    v_max_mps;
    float    u_l;
    float    u_r;
    int32_t  mode;               /* ScMode */
    int32_t  phase;              /* ScAutoPhase */
    int32_t  fault;              /* ScFaultCode */
} ScOutput;

typedef struct {
    ScConfig cfg;
    ScMode   mode;
    ScFaultCode fault;
    uint8_t  fault_cause_active;
    uint8_t  fault_paused_auto;
    uint8_t  fault_paused_replay;

    /* Autopilot state */
    ScAutoPhase phase;
    ScAutoPhase next_phase;
    uint32_t phase_start_ms;
    uint32_t last_tick_ms;
    uint8_t  turn_right;
    int32_t  cycles_left;
    int32_t  current_lane;
    uint8_t  edge_armed;
    uint8_t  abort_after_back;
    uint8_t  roller_on;
    uint8_t  auto_active;
    uint8_t  mission_done;
    uint8_t  speed_floor_warn;
    uint8_t  back_for_edge_retry;

    /* Calibration (calibrate once) */
    uint8_t  cal_valid;
    int32_t  panel_baseline;
    int32_t  edge_threshold;
    int32_t  obstacle_threshold;
    uint8_t  left_surface_mode;
    int32_t  left_baseline;
    int32_t  left_edge_threshold;
    int32_t  left_obstacle_threshold;

    int32_t  cal_sum;
    int32_t  cal_count;
    int32_t  cal_min;
    int32_t  cal_max;
    uint32_t cal_last_f_seen;
    int32_t  cal_warmup_f;

    int32_t  cal_l_sum;
    int32_t  cal_l_count;
    int32_t  cal_l_min;
    int32_t  cal_l_max;
    uint32_t cal_last_l_seen;
    int32_t  cal_warmup_l;

    /* v3.0 Manual-Mode Self-Arming & Auto-Retreat state */
    uint8_t  manual_self_armed;
    uint8_t  manual_left_armed;
    int32_t  man_f_buf[8];
    int32_t  man_f_n;
    int32_t  man_f_idx;
    int32_t  man_l_buf[8];
    int32_t  man_l_n;
    int32_t  man_l_idx;
    uint8_t  manual_retreat_active;
    uint8_t  manual_retreat_from_left;
    uint8_t  manual_retreat_cooldown;
    uint8_t  manual_block_fwd;
    uint32_t manual_retreat_start_ms;
    uint32_t manual_retreat_last_f;
    int32_t  manual_retreat_clear_pings;
    float    manual_retreat_prog_m;
    float    manual_retreat_post_clear_m;

    /* Safety supervisor (always on in all modes) */
    int32_t  edge_hits;
    int32_t  obs_hits;
    uint32_t last_f_seen;
    uint32_t last_f_rx_ms;
    int32_t  consec_999_f;
    int32_t  consec_stuck_close_f;
    uint8_t  urgent_front_confirm;
    uint8_t  front_hazard_pre;
    uint8_t  front_hazard_conf;
    uint8_t  front_hazard_is_obs;

    int32_t  left_edge_streak;
    uint32_t last_l_seen;
    uint8_t  left_cliff_abort;
    int32_t  edge_guard_fail_cnt;

    /* Lane-time learning & closed-loop turn/heading progress */
    uint32_t learned_up_ms;      /* cruise-equivalent uphill lane time */
    uint32_t learned_dn_ms;      /* cruise-equivalent downhill lane time */
    uint32_t learned_lane_ms;    /* active direction's learned T */
    float    lane_dist_equiv_ms; /* cruise-equivalent elapsed time in current lane */
    uint32_t lane_active_ms;     /* moving time in current lane */
    uint32_t stall_ms;
    float    turn_prog_deg;      /* closed-loop integrated turn progress (deg) */
    float    turn_trim_deg;      /* clamped heading feedback trim (deg) */
    float    left_trim_int;      /* low-gain clamped left-outrigger integral trim */
    uint32_t settle_f_seen;      /* front_read_count snapshot for mandatory edge re-check */
    float    back_prog_m;        /* executed reverse distance in A_BACK (m) */
    int32_t  back_clear_pings;   /* consecutive clean baseline front pings during A_BACK */
    uint32_t back_last_f_seen;   /* front_read_count snapshot during A_BACK */
    float    shift_prog_m;       /* executed lateral step distance in A_SHIFT (m) */
    int32_t  turn_edge_retries;  /* consecutive pre-turn edge re-check retries */
    uint32_t turn_aborts;        /* diagnostic count of turn aborts / edge retries */
    float    saved_turn_prog_deg;/* preserved turn progress across an edge-retry backoff */
    ScAutoPhase retry_return_phase;
    uint32_t slider_decel_ms;    /* smooth S-curve decel window after live downward slider drop */

    /* Jerk-limited S-curve profiler state (continuous -255..255) */
    float    u_l;
    float    a_l;
    float    u_r;
    float    a_r;
    float    u_pre_l;
    float    u_pre_r;
    uint8_t  in_pre_brake;
    float    v_est_mps;

    /* Pause-and-override frozen state */
    ScOverrideSub ov_sub;
    uint32_t ov_state_ms;
    uint32_t ov_recheck_f_seen;
    uint8_t  has_frozen_auto;
    uint8_t  has_frozen_replay;
    ScAutoPhase frozen_phase;
    ScAutoPhase frozen_next_phase;
    uint32_t frozen_elapsed_ms;
    int32_t  frozen_lane;
    int32_t  frozen_cycles_left;
    uint8_t  frozen_turn_right;
    uint32_t frozen_up_ms;
    uint32_t frozen_dn_ms;
    float    frozen_lane_equiv_ms;
    uint32_t frozen_lane_active_ms;
    uint8_t  frozen_roller_on;
    uint8_t  post_override_safe_back;

    /* Frozen replay state across override/fault */
    int32_t  frozen_rep_idx;
    ScReplaySub frozen_rep_sub;
    float    frozen_rep_dist_m;
    float    frozen_rep_turn_deg;
    uint32_t frozen_rep_el_ms;

    /* v3.0 Teach & Repeat (Record & Replay) Queue */
    ScTeachSeg teach_segs[SC_TEACH_MAX_SEGMENTS];
    int32_t  teach_count;
    uint8_t  teach_recording;
    uint8_t  rec_has_open;
    uint8_t  rec_in_tail;
    int8_t   rec_arc_fwd_sign;
    int8_t   rec_arc_trn_sign;
    ScTeachSeg rec_open;
    float    rec_u_l_wsum;
    float    rec_u_r_wsum;
    float    rec_w_total;
    float    rec_net_dist_m;
    float    rec_net_turn_deg;
    int32_t  rec_left_sum;
    int32_t  rec_left_cnt;
    uint32_t rec_last_l_seen;

    uint8_t  replay_active;
    uint8_t  replay_loop;
    uint8_t  replay_hazard_paused;
    ScReplaySub rep_sub;
    int32_t  replay_idx;
    uint32_t rep_phase_start_ms;
    uint32_t rep_settle_f_seen;
    float    rep_dist_m;
    float    rep_turn_deg;
    uint8_t  rep_retreat_abort_after;
    uint8_t  rep_retreat_advance_next;
    uint32_t rep_retreat_last_f;
    int32_t  rep_retreat_clear_pings;
    float    rep_retreat_prog_m;
    float    rep_retreat_post_clear_m;

    /* Diagnostics / counters */
    uint32_t edge_stops;
    uint32_t obs_stops;
    uint32_t resume_count;
    uint32_t override_count;
    uint32_t manual_retreats;
    uint32_t replay_runs;
    int32_t  last_pwm_l;
    int32_t  last_pwm_r;
    uint8_t  last_brake_l;
    uint8_t  last_brake_r;
} ScCore;

typedef struct {
    int32_t  mode;
    int32_t  phase;
    int32_t  fault;
    uint8_t  fault_cause_active;
    uint8_t  cal_valid;
    uint8_t  edge_armed;
    uint8_t  left_surface_mode;
    uint8_t  has_frozen_auto;
    uint8_t  turn_right;
    uint8_t  ov_sub;
    uint8_t  mission_done;
    uint8_t  speed_floor_warn;
    int32_t  current_lane;
    int32_t  cycles_left;
    int32_t  panel_baseline;
    int32_t  edge_threshold;
    int32_t  obstacle_threshold;
    int32_t  left_baseline;
    int32_t  left_edge_threshold;
    uint32_t learned_up_ms;
    uint32_t learned_dn_ms;
    uint32_t learned_lane_ms;
    uint32_t edge_stops;
    uint32_t obs_stops;
    uint32_t override_count;
    uint32_t resume_count;
    uint32_t turn_aborts;
    int32_t  frozen_lane;
    int32_t  frozen_phase;
    /* v3.0 Manual Hazard Guard & Teach/Repeat diagnostics */
    uint8_t  manual_self_armed;
    uint8_t  manual_retreat_active;
    uint8_t  manual_block_fwd;
    uint8_t  teach_recording;
    uint8_t  replay_active;
    uint8_t  replay_loop;
    uint8_t  replay_sub;
    uint8_t  replay_hazard_paused;
    int32_t  teach_count;
    int32_t  replay_idx;
    uint32_t manual_retreats;
    uint32_t replay_runs;
} ScDiag;

/* Lifecycle & config */
SC_API uint32_t sc_core_sizeof(void);
SC_API void sc_core_get_diag(const ScCore* st, ScDiag* diag);
SC_API void sc_config_preset_610w(ScConfig* cfg);
SC_API void sc_config_preset_bench(ScConfig* cfg);
SC_API void sc_config_preset_v21(ScConfig* cfg);
SC_API void sc_core_init(ScCore* st, const ScConfig* cfg);

/* Commands */
SC_API void sc_core_start_auto(ScCore* st, uint32_t now_ms, uint32_t front_cnt, uint32_t left_cnt);
SC_API void sc_core_stop(ScCore* st, uint32_t now_ms);
SC_API uint8_t sc_core_resume(ScCore* st, uint32_t now_ms, uint32_t front_cnt, uint32_t left_cnt);
SC_API void sc_core_invalidate_cal(ScCore* st);
SC_API void sc_core_set_speed_pct(ScCore* st, int32_t speed_pct);
SC_API void sc_core_set_turn_pct(ScCore* st, int32_t turn_pct);

/* v3.0 Teach & Repeat (Record & Replay) API */
SC_API void    sc_core_teach_clear(ScCore* st);
SC_API uint8_t sc_core_teach_start_record(ScCore* st, uint32_t now_ms);
SC_API int32_t sc_core_teach_stop_record(ScCore* st, uint32_t now_ms);
SC_API uint8_t sc_core_teach_start_replay(ScCore* st, uint32_t now_ms,
                                          uint32_t front_cnt, uint32_t left_cnt,
                                          uint8_t loop);
SC_API int32_t sc_core_teach_count(const ScCore* st);
SC_API uint8_t sc_core_teach_get_seg(const ScCore* st, int32_t idx, ScTeachSeg* seg_out);
SC_API uint8_t sc_core_teach_load_segs(ScCore* st, const ScTeachSeg* segs, int32_t count);

/* Main 20 ms control tick */
SC_API void sc_core_step(ScCore* st, const ScInput* in, ScOutput* out);

/* Pure math utilities exposed for firmware & parity tests */
SC_API int32_t sc_median3(int32_t a, int32_t b, int32_t c);
SC_API int32_t sc_stiction_map(float u);
SC_API int32_t sc_pct_to_wheel(int32_t pct);
SC_API int32_t sc_pct_to_pwm_v22(int32_t pct, uint8_t* floor_warn);
SC_API int32_t sc_pct_to_roller(int32_t pct);
SC_API float   sc_compute_vmax(float tilt_deg, float mu_est, uint8_t uphill,
                               float d_front_m, float v_est_mps);

/* Human-readable strings */
SC_API const char* sc_mode_name(int32_t mode);
SC_API const char* sc_phase_name(const ScCore* st);
SC_API const char* sc_fault_name(int32_t fault);
SC_API const char* sc_seg_kind_name(int32_t kind);

#ifdef __cplusplus
}
#endif
