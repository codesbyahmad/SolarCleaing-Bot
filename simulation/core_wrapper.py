"""
Cross-platform ctypes wrapper for SolarCleaner v3.0 Arduino-free C99 control_core.
Supports Windows (.dll), Linux (.so), and macOS (.dylib), automatically rebuilding
the shared library if missing or older than control_core.c / control_core.h / config.h.
"""
import ctypes
import os
import shutil
import subprocess
import sys

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(SIM_DIR)

if os.name == "nt":
    LIB_NAME = "control_core.dll"
elif sys.platform == "darwin":
    LIB_NAME = "libcontrol_core.dylib"
else:
    LIB_NAME = "libcontrol_core.so"

DLL_PATH = os.path.join(SIM_DIR, LIB_NAME)


def ensure_shared_lib() -> str:
    c_src = os.path.join(ROOT_DIR, "control_core.c")
    h_src = os.path.join(ROOT_DIR, "control_core.h")
    cfg_h = os.path.join(ROOT_DIR, "config.h")
    need_build = not os.path.exists(DLL_PATH)
    if not need_build:
        lib_mtime = os.path.getmtime(DLL_PATH)
        for dep in (c_src, h_src, cfg_h):
            if os.path.exists(dep) and os.path.getmtime(dep) > lib_mtime:
                need_build = True
                break
    if not need_build:
        return DLL_PATH

    if os.name == "nt":
        cmd = [
            sys.executable, "-m", "ziglang", "cc",
            "-std=c99", "-shared", "-O2", "-Wall", "-Wextra",
            "-DSC_BUILD_DLL", f"-I{ROOT_DIR}", c_src, "-o", DLL_PATH,
        ]
    else:
        cc = shutil.which("gcc") or shutil.which("clang") or shutil.which("cc")
        if cc:
            cmd = [
                cc, "-std=c99", "-shared", "-fPIC", "-O2", "-Wall", "-Wextra",
                f"-I{ROOT_DIR}", c_src, "-lm", "-o", DLL_PATH,
            ]
        else:
            cmd = [
                sys.executable, "-m", "ziglang", "cc",
                "-std=c99", "-shared", "-fPIC", "-O2", "-Wall", "-Wextra",
                f"-I{ROOT_DIR}", c_src, "-lm", "-o", DLL_PATH,
            ]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(f"Failed to compile {LIB_NAME}:\n{res.stderr}")
    for ext in (".pdb", ".lib", ".exp"):
        aux = os.path.splitext(DLL_PATH)[0] + ext
        if os.path.exists(aux):
            try:
                os.remove(aux)
            except OSError:
                pass
    return DLL_PATH


class ScTeachSeg(ctypes.Structure):
    _fields_ = [
        ("kind", ctypes.c_uint8),
        ("roller_on", ctypes.c_uint8),
        ("end_on_hazard", ctypes.c_uint8),
        ("ref_left_cm", ctypes.c_uint8),
        ("dur_ms", ctypes.c_uint32),
        ("cmd_u_l", ctypes.c_float),
        ("cmd_u_r", ctypes.c_float),
        ("target_dist_m", ctypes.c_float),
        ("target_turn_deg", ctypes.c_float),
    ]


class ScConfig(ctypes.Structure):
    _fields_ = [
        ("max_fwd_ms", ctypes.c_uint32),
        ("back_ms", ctypes.c_uint32),
        ("turn90_ms", ctypes.c_uint32),
        ("shift_ms", ctypes.c_uint32),
        ("lane_step_m", ctypes.c_float),
        ("speed_pct", ctypes.c_int32),
        ("turn_pct", ctypes.c_int32),
        ("total_lanes", ctypes.c_int32),
        ("drive_pct", ctypes.c_int32),
        ("roller_pct", ctypes.c_int32),
        ("tilt_deg", ctypes.c_float),
        ("mu_est", ctypes.c_float),
        ("enable_scurve", ctypes.c_uint8),
        ("enable_fast_sched", ctypes.c_uint8),
        ("legacy_v21_mode", ctypes.c_uint8),
    ]


class ScInput(ctypes.Structure):
    _fields_ = [
        ("now_ms", ctypes.c_uint32),
        ("raw_f", ctypes.c_int32),
        ("dist_f", ctypes.c_int32),
        ("front_read_count", ctypes.c_uint32),
        ("raw_l", ctypes.c_int32),
        ("dist_l", ctypes.c_int32),
        ("left_read_count", ctypes.c_uint32),
        ("joy_x", ctypes.c_int32),
        ("joy_y", ctypes.c_int32),
        ("last_joy_ms", ctypes.c_uint32),
        ("joy_fresh", ctypes.c_uint8),
        ("vbat_mv", ctypes.c_int32),
        ("rhold_active", ctypes.c_uint8),
        ("rhold_last_ms", ctypes.c_uint32),
        ("rhold_expect", ctypes.c_uint8),
        ("measured_v_mps", ctypes.c_float),
    ]


class ScOutput(ctypes.Structure):
    _fields_ = [
        ("pwm_l", ctypes.c_int32),
        ("pwm_r", ctypes.c_int32),
        ("brake_l", ctypes.c_uint8),
        ("brake_r", ctypes.c_uint8),
        ("roller_on", ctypes.c_uint8),
        ("urgent_front_confirm", ctypes.c_uint8),
        ("speed_floor_warn", ctypes.c_uint8),
        ("pad0", ctypes.c_uint8),
        ("active_pwm_cap", ctypes.c_int32),
        ("v_max_mps", ctypes.c_float),
        ("u_l", ctypes.c_float),
        ("u_r", ctypes.c_float),
        ("mode", ctypes.c_int32),
        ("phase", ctypes.c_int32),
        ("fault", ctypes.c_int32),
    ]


class ScDiag(ctypes.Structure):
    _fields_ = [
        ("mode", ctypes.c_int32),
        ("phase", ctypes.c_int32),
        ("fault", ctypes.c_int32),
        ("fault_cause_active", ctypes.c_uint8),
        ("cal_valid", ctypes.c_uint8),
        ("edge_armed", ctypes.c_uint8),
        ("left_surface_mode", ctypes.c_uint8),
        ("has_frozen_auto", ctypes.c_uint8),
        ("turn_right", ctypes.c_uint8),
        ("ov_sub", ctypes.c_uint8),
        ("mission_done", ctypes.c_uint8),
        ("speed_floor_warn", ctypes.c_uint8),
        ("current_lane", ctypes.c_int32),
        ("cycles_left", ctypes.c_int32),
        ("panel_baseline", ctypes.c_int32),
        ("edge_threshold", ctypes.c_int32),
        ("obstacle_threshold", ctypes.c_int32),
        ("left_baseline", ctypes.c_int32),
        ("left_edge_threshold", ctypes.c_int32),
        ("learned_up_ms", ctypes.c_uint32),
        ("learned_dn_ms", ctypes.c_uint32),
        ("learned_lane_ms", ctypes.c_uint32),
        ("edge_stops", ctypes.c_uint32),
        ("obs_stops", ctypes.c_uint32),
        ("override_count", ctypes.c_uint32),
        ("resume_count", ctypes.c_uint32),
        ("turn_aborts", ctypes.c_uint32),
        ("frozen_lane", ctypes.c_int32),
        ("frozen_phase", ctypes.c_int32),
        ("manual_self_armed", ctypes.c_uint8),
        ("manual_retreat_active", ctypes.c_uint8),
        ("manual_block_fwd", ctypes.c_uint8),
        ("teach_recording", ctypes.c_uint8),
        ("replay_active", ctypes.c_uint8),
        ("replay_loop", ctypes.c_uint8),
        ("replay_sub", ctypes.c_uint8),
        ("replay_hazard_paused", ctypes.c_uint8),
        ("teach_count", ctypes.c_int32),
        ("replay_idx", ctypes.c_int32),
        ("manual_retreats", ctypes.c_uint32),
        ("replay_runs", ctypes.c_uint32),
    ]


MODE_MANUAL = 0
MODE_AUTO = 1
MODE_OVERRIDE = 2
MODE_FAULT = 3
MODE_REPLAY = 4

PHASE_CAL = 0
PHASE_FWD = 1
PHASE_BACK = 2
PHASE_SETTLE = 3
PHASE_TURN1 = 4
PHASE_SHIFT = 5
PHASE_TURN2 = 6
PHASE_DONE = 7

SEG_IDLE = 0
SEG_FWD = 1
SEG_BACK = 2
SEG_TURN_R = 3
SEG_TURN_L = 4
SEG_ARC = 5

FAULT_NONE = 0
FAULT_SENSOR_DROPOUT = 1
FAULT_EDGE_GUARD = 2
FAULT_CAL_INVALID = 3
FAULT_UNDERVOLT = 4
FAULT_RHOLD_LOSS = 5
FAULT_SLIP_PROGRESS = 6


def _load_dll():
    path = ensure_shared_lib()
    lib = ctypes.CDLL(path)
    lib.sc_core_sizeof.argtypes = []
    lib.sc_core_sizeof.restype = ctypes.c_uint32

    lib.sc_config_preset_610w.argtypes = [ctypes.POINTER(ScConfig)]
    lib.sc_config_preset_bench.argtypes = [ctypes.POINTER(ScConfig)]
    lib.sc_config_preset_v21.argtypes = [ctypes.POINTER(ScConfig)]

    lib.sc_core_init.argtypes = [ctypes.c_void_p, ctypes.POINTER(ScConfig)]
    lib.sc_core_start_auto.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32]
    lib.sc_core_stop.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    lib.sc_core_resume.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32]
    lib.sc_core_resume.restype = ctypes.c_uint8
    lib.sc_core_invalidate_cal.argtypes = [ctypes.c_void_p]
    lib.sc_core_set_speed_pct.argtypes = [ctypes.c_void_p, ctypes.c_int32]
    lib.sc_core_set_turn_pct.argtypes = [ctypes.c_void_p, ctypes.c_int32]

    lib.sc_core_teach_clear.argtypes = [ctypes.c_void_p]
    lib.sc_core_teach_start_record.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    lib.sc_core_teach_start_record.restype = ctypes.c_uint8
    lib.sc_core_teach_stop_record.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    lib.sc_core_teach_stop_record.restype = ctypes.c_int32
    lib.sc_core_teach_start_replay.argtypes = [
        ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint8
    ]
    lib.sc_core_teach_start_replay.restype = ctypes.c_uint8
    lib.sc_core_teach_count.argtypes = [ctypes.c_void_p]
    lib.sc_core_teach_count.restype = ctypes.c_int32
    lib.sc_core_teach_get_seg.argtypes = [ctypes.c_void_p, ctypes.c_int32, ctypes.POINTER(ScTeachSeg)]
    lib.sc_core_teach_get_seg.restype = ctypes.c_uint8
    lib.sc_core_teach_load_segs.argtypes = [ctypes.c_void_p, ctypes.POINTER(ScTeachSeg), ctypes.c_int32]
    lib.sc_core_teach_load_segs.restype = ctypes.c_uint8

    lib.sc_core_step.argtypes = [ctypes.c_void_p, ctypes.POINTER(ScInput), ctypes.POINTER(ScOutput)]
    lib.sc_core_get_diag.argtypes = [ctypes.c_void_p, ctypes.POINTER(ScDiag)]

    lib.sc_median3.argtypes = [ctypes.c_int32, ctypes.c_int32, ctypes.c_int32]
    lib.sc_median3.restype = ctypes.c_int32
    lib.sc_stiction_map.argtypes = [ctypes.c_float]
    lib.sc_stiction_map.restype = ctypes.c_int32
    lib.sc_pct_to_wheel.argtypes = [ctypes.c_int32]
    lib.sc_pct_to_wheel.restype = ctypes.c_int32
    lib.sc_pct_to_pwm_v22.argtypes = [ctypes.c_int32, ctypes.POINTER(ctypes.c_uint8)]
    lib.sc_pct_to_pwm_v22.restype = ctypes.c_int32
    lib.sc_pct_to_roller.argtypes = [ctypes.c_int32]
    lib.sc_pct_to_roller.restype = ctypes.c_int32
    lib.sc_compute_vmax.argtypes = [ctypes.c_float, ctypes.c_float, ctypes.c_uint8, ctypes.c_float, ctypes.c_float]
    lib.sc_compute_vmax.restype = ctypes.c_float

    lib.sc_mode_name.argtypes = [ctypes.c_int32]
    lib.sc_mode_name.restype = ctypes.c_char_p
    lib.sc_seg_kind_name.argtypes = [ctypes.c_int32]
    lib.sc_seg_kind_name.restype = ctypes.c_char_p
    return lib


LIB = _load_dll()
CORE_SIZE = LIB.sc_core_sizeof()


class ControlCoreInstance:
    def __init__(self, cfg: ScConfig):
        self.buf = ctypes.create_string_buffer(CORE_SIZE)
        self.ptr = ctypes.cast(self.buf, ctypes.c_void_p)
        self.cfg = cfg
        LIB.sc_core_init(self.ptr, ctypes.byref(cfg))
        self.out = ScOutput()
        self.diag = ScDiag()

    def start_auto(self, now_ms: int, f_cnt: int, l_cnt: int):
        LIB.sc_core_start_auto(self.ptr, now_ms, f_cnt, l_cnt)

    def stop(self, now_ms: int):
        LIB.sc_core_stop(self.ptr, now_ms)

    def resume(self, now_ms: int, f_cnt: int, l_cnt: int) -> bool:
        return bool(LIB.sc_core_resume(self.ptr, now_ms, f_cnt, l_cnt))

    def set_speed_pct(self, speed_pct: int):
        LIB.sc_core_set_speed_pct(self.ptr, int(speed_pct))
        self.cfg.speed_pct = int(speed_pct)

    def set_turn_pct(self, turn_pct: int):
        LIB.sc_core_set_turn_pct(self.ptr, int(turn_pct))
        self.cfg.turn_pct = int(turn_pct)

    def teach_clear(self):
        LIB.sc_core_teach_clear(self.ptr)

    def teach_start_record(self, now_ms: int) -> bool:
        return bool(LIB.sc_core_teach_start_record(self.ptr, int(now_ms)))

    def teach_stop_record(self, now_ms: int) -> int:
        return int(LIB.sc_core_teach_stop_record(self.ptr, int(now_ms)))

    def teach_start_replay(self, now_ms: int, f_cnt: int, l_cnt: int, loop: bool = False) -> bool:
        return bool(LIB.sc_core_teach_start_replay(
            self.ptr, int(now_ms), int(f_cnt), int(l_cnt), 1 if loop else 0
        ))

    def teach_count(self) -> int:
        return int(LIB.sc_core_teach_count(self.ptr))

    def teach_get_segments(self):
        n = self.teach_count()
        segs = []
        for i in range(n):
            s = ScTeachSeg()
            if LIB.sc_core_teach_get_seg(self.ptr, i, ctypes.byref(s)):
                segs.append(s)
        return segs

    def teach_load_segments(self, segs) -> bool:
        n = len(segs)
        if n <= 0:
            return False
        arr_t = ScTeachSeg * n
        arr = arr_t(*segs)
        return bool(LIB.sc_core_teach_load_segs(self.ptr, arr, n))

    def step(self, inp: ScInput) -> ScOutput:
        LIB.sc_core_step(self.ptr, ctypes.byref(inp), ctypes.byref(self.out))
        return self.out

    def get_diag(self) -> ScDiag:
        LIB.sc_core_get_diag(self.ptr, ctypes.byref(self.diag))
        return self.diag


def make_config(variant: str = "v2.2_full", tilt_deg: float = 22.0, mu_est: float = 0.75,
                speed_pct: int = None, turn_pct: int = None) -> ScConfig:
    cfg = ScConfig()
    if variant == "v2.1":
        LIB.sc_config_preset_v21(ctypes.byref(cfg))
    elif variant == "v2.2_ramp_only":
        LIB.sc_config_preset_610w(ctypes.byref(cfg))
        cfg.enable_scurve = 1
        cfg.enable_fast_sched = 0
        cfg.legacy_v21_mode = 0
    elif variant == "v2.2_sched_only":
        LIB.sc_config_preset_610w(ctypes.byref(cfg))
        cfg.enable_scurve = 0
        cfg.enable_fast_sched = 1
        cfg.legacy_v21_mode = 0
    elif variant == "bench":
        LIB.sc_config_preset_bench(ctypes.byref(cfg))
    else:  # v2.2_full / v3.0_full
        LIB.sc_config_preset_610w(ctypes.byref(cfg))
    if speed_pct is not None:
        cfg.speed_pct = int(speed_pct)
    if turn_pct is not None:
        cfg.turn_pct = int(turn_pct)
    cfg.tilt_deg = float(tilt_deg)
    cfg.mu_est = float(mu_est)
    return cfg
