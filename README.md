# SolarCleaner v3.0 — Precision Autopilot, Teach & Repeat, and Active Manual Guard

ESP32-S3 4WD skid-steer solar panel cleaning robot (8×8 in / 203.2×203.2 mm prototype) targeting Canadian Solar TOPBiHiKu6 610W N-Type TOPCon modules (2382×1134×30 mm, 33.6 kg) and custom bench/table solar rigs.

All numeric parameters live in a single source of truth (`params.json`, 189 constants), and a single Arduino-free C99 control module (`control_core.h` / `control_core.c`) runs identically on the ESP32-S3 MCU and inside the 500 Hz 4-wheel Coulomb Python digital twin across Windows (`.dll`) and Linux/macOS (`.so` / `.dylib`).

---

## Key Capabilities in v3.0

1. **Teach & Repeat (Record & Replay Queue with Drift Correction & NVS Flash Persistence)**:
   - Record any manual driving session over a real solar panel or test table into a compact segment queue (`FWD`, `BACK`, `TURN_R`, `TURN_L`, `ARC`) up to 128 segments (`3 KB`), immune to single-ping ultrasonic dropout/spike glitches.
   - Replay reproduces the exact taught sequence from start to end using sag-normalized Zero-Order Hold progress integration (`1.08 cm` 3-lane trajectory RMSE, `0.31°` heading error, and `2.28 cm` RMSE even under `100% → 73%` battery voltage sag!), 150 ms braked corner settles, longitudinal physical edge re-anchoring, and NVS Flash persistence across power cycles.
2. **Self-Arming Manual-Mode Active Hazard Guard & Auto-Retreat**:
   - Even without running `START AUTO` (`A_CAL`), manual mode automatically self-arms its surface baseline after 5 consistent front glass pings (`3..30 cm`, spread `<= 4 cm`) and 4 left outrigger pings.
   - Driving manually toward any cliff edge, obstacle, or left outrigger drop immediately triggers 0 ms pre-brake + multi-ping confirmation + **automatic reverse retreat** out of the danger zone (`~19–26 cm` clearance), latching forward danger-ward motion (zero yo-yo oscillation) while allowing reverse and turning away.
   - Active across **all** modes (`MANUAL`, `AUTO`, `REPLAY`, and `OVERRIDE`): unexpected obstacles or edges during Replay or Auto turns also trigger immediate brake and safe reverse retreat.
3. **Hard User Speed Ceiling, 20 ms Jerk-Limited S-Curve & Lawn-Mower Autopilot**:
   - `autoSpeedPct` strictly caps all autonomous forward/shift/back PWM (`0` violations across 35%, 45%, 55%, live slider, 300 Monte-Carlo trials, and parity replay); strict stiction map (`0` or `[90..255]`, automatic short-brake at `0`); `-26.5%` lower chassis RMS jerk than v2.1.

---

## Repository Structure

```text
SolarCleaner/
├── SolarCleaner.ino          # ESP32-S3 sketch (11 original HTTP endpoints + /teach + NVS Flash)
├── control_core.h            # Arduino-free C99 control core API (v3.0)
├── control_core.c            # S-curve, speed ceiling, lawn-mower FSM, manual auto-retreat, teach/repeat
├── params.json               # Single source of truth for all 189 numeric constants
├── config.h                  # Auto-generated from params.json (do not edit directly)
├── gen_config.py             # Generates config.h, simulation/sim_params.py, simulation/sim_params.js
├── page.h                    # Embedded Wi-Fi remote UI v3.0 (Teach & Repeat HUD, Manual Guard, Tune Auto)
├── README.md                 # Build, flash, simulation, test & real-robot calibration guide
├── cleanup_manifest.txt      # Audit log of cleaned temporary/cache files
├── simulation/
│   ├── benchmark_sim.py      # 500 Hz 4-wheel Coulomb twin + 300-trial Monte-Carlo + figure generator
│   ├── core_wrapper.py       # Cross-platform ctypes bridge (.dll / .so / .dylib auto-builder)
│   ├── control_core.dll      # Compiled C99 control core for Windows Python twin
│   ├── sim_params.py         # Auto-generated from params.json
│   ├── sim_params.js         # Auto-generated from params.json
│   ├── index.html            # Interactive browser digital twin v3.0 (Teach & Repeat ghost path + Guard)
│   ├── sim_results.json      # Held-out 300-trial MC, ablation, speed, override, parity & v3.0 results
│   ├── compile_info.json     # Verified ESP32-S3 Flash & RAM usage
│   └── figures/              # Vector PDF + 300 DPI PNG benchmark, lawn-mower & teach/repeat charts
├── tests/
│   ├── teach_guard_tests.py  # v3.0 suite: 5 Manual Guard/Auto-Retreat + 5 Teach & Repeat physics tests
│   ├── parity_test.py        # 5-trace standalone C++ firmware parity harness (<1% gate, 0.0000% err)
│   ├── fw_parity_harness.cpp # Standalone C++ harness linking control_core.c + config.h
│   ├── fw_parity_harness.exe # Compiled parity executable
│   ├── override_tests.py     # 7 joystick Pause-and-Override scenarios + 6 latched fault unit tests
│   └── speed_ceiling_tests.py# Hard speed-ceiling checks at 35%, 45%, 55% + mid-lane live slider change
├── docs/
│   ├── SolarCleaner_Engineering_Report.tex  # IEEE two-column LaTeX source (v3.0)
│   ├── SolarCleaner_Engineering_Report.pdf  # Compiled engineering report (v3.0)
│   └── SolarCleaner_Presentation.pptx       # 13-slide executive engineering deck (v3.0)
└── v2.1_backup/              # Untouched archive of original v2.1 files
```

---

## 1. Build & Flash Firmware (ESP32-S3)

### Regenerate `config.h` after any `params.json` edit
```powershell
python gen_config.py
```

### Compile with Arduino CLI (`esp32:esp32:esp32s3`)
```powershell
& "C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" compile `
  --fqbn esp32:esp32:esp32s3 "C:\Users\Dell\Documents\SolarCleaner"
```

### Flash to ESP32-S3
```powershell
& "C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" upload `
  -p COMx --fqbn esp32:esp32:esp32s3 "C:\Users\Dell\Documents\SolarCleaner"
```

Connect to Wi-Fi AP **`SolarBot`** (password **`12345678`**) and browse to **`http://192.168.4.1`**.

### Preserved GPIO Pin Map & HTTP Endpoints
- **Drive H-Bridge**: `ENA=21, IN1=5, IN2=6, IN3=7, IN4=15, ENB=16`
- **Front 140 mm Roller**: `IN1=17 (PWM), IN2=18 (DIR)`
- **Ultrasonic HC-SR04**: Front `TRIG=10, ECHO=11` (pitched 12° down); Left `TRIG=38, ECHO=47` (vertical downward outrigger — auto-detects `SURFACE_GUARD` vs `WALL_GUARD`)
- **Preserved 11 v2.1 Endpoints**: `/`, `/drive`, `/speed`, `/roller`, `/rhold`, `/auto`, `/autocfg`, `/stop`, `/test`, `/ultra`, `/status`
- **New v3.0 Teach & Repeat Endpoint**:
  - `/teach?cmd=rec_start` — begin recording manual driving segments
  - `/teach?cmd=rec_stop` — finalize recording and persist segment queue to ESP32-S3 NVS Flash
  - `/teach?cmd=play&loop=0|1` — replay taught queue from start to end (with active safety guard & override support)
  - `/teach?cmd=clear` — clear queue from RAM and NVS Flash
  - `/teach` — inspect JSON queue metadata and segment list

---

## 2. Run Simulation & Verification Suites

`simulation/core_wrapper.py` automatically compiles `control_core.c` into `control_core.dll` (Windows) or `libcontrol_core.so` / `.dylib` (Linux/macOS) whenever source files change.

```powershell
# 1. v3.0 Manual Hazard Guard (MG1..MG5) & Teach-and-Repeat (TR1..TR5) suite
python -B tests/teach_guard_tests.py

# 2. Hard speed-ceiling & live slider tests (35%, 45%, 55%, 55->35->45 mid-lane)
python -B tests/speed_ceiling_tests.py

# 3. 7 Pause-and-Override scenarios (0 falls) + 6 latched fault unit tests
python -B tests/override_tests.py

# 4. 5-trace Firmware-to-simulation parity replay (0.0000% mismatch)
python -B tests/parity_test.py

# 5. Full 300-trial held-out Monte-Carlo + ablation + v3.0 suite + Fig. 1-6
python -B simulation/benchmark_sim.py --mode full
```

### Interactive Browser Digital Twin (`simulation/index.html`)
Open `simulation/index.html` in any browser:
- Switch to **Manual + Guard / Teach (WASD)** (or press **T** to start recording), drive across the 610W TOPCon or Compact Bench table (try driving flat-out at any edge or clicked obstacle to watch the automatic safe reverse retreat!), press **T** (`■ END REC`) to save, and press **P** (`▶ REPLAY`) to watch the robot retrace the dashed amber reference path!

---

## 3. Preset Values (`params.json`)

| Parameter | `610W TOPCON` (Default) | `BENCH DEMO` | `v2.1 Baseline` |
| :--- | :---: | :---: | :---: |
| `total_lanes` | `9` | `4` | `9` |
| `lane_step_m` | `0.126 m` (126 mm, ~10% overlap) | `0.110 m` (110 mm) | `0.126 m` |
| `speed_pct` (hard ceiling) | `55%` (140 PWM) | `45%` (115 PWM) | `55%` (180 PWM legacy map) |
| `turn_pct` (turn ceiling) | `72%` (184 PWM) | `68%` (173 PWM) | `76%` |
| `max_fwd_ms` (safety cap) | `22,000 ms` | `8,500 ms` | `16,000 ms` |
| `back_ms` (downhill / ×1.65 uphill) | `820 ms` (min 16.5 / 32.0 cm) | `720 ms` | `480 ms` |
| `turn90_ms` (feed-forward nominal) | `830 ms` | `860 ms` | `670 ms` |
| `shift_ms` (feed-forward nominal) | `800 ms` | `720 ms` | `660 ms` |
| `manual_guard.retreat_min_dist_m` | `0.085 m` (+ `3.8 cm` post-clear) | `0.085 m` | N/A |
| `teach.max_segments` | `128` (NVS persisted) | `128` | N/A |

---

## 4. Real-Robot Calibration & Teach-and-Repeat Workflow

1. **Speed & Manual Guard Check**: Place the robot on your panel or test table. Within ~0.5 s (`5` front pings), `/status` and the `SC Remote v3.0` HUD show **`GUARD ARMED`**. Drive gently toward an edge to verify automatic pre-brake and reverse retreat (`~20–26 cm` clearance).
2. **Teach & Repeat Recording**: Place the robot at your chosen starting corner, toggle the roller (`A` / `R`), tap **`● REC PATH`** (`T`), and drive your desired cleaning pattern across the panel/table. Leading/trailing idle pauses and single-ping sensor glitches are filtered automatically. Tap **`■ END REC`** (`T`) to save the sequence to ESP32-S3 NVS Flash.
3. **Replay Execution**: Return the robot to the starting corner and tap **`▶ REPLAY`** (`P`) (optionally enable `↻` Loop). During replay, nudging the thumbstick enters safe **Pause-and-Override** and resumes automatically after release, while any unexpected obstacle or cliff triggers immediate 0 ms braking and safe reverse retreat.
4. **Autopilot Lawn-Mower Tuning**: Adjust `AUTO SPD` (`35%–55%`), `90° TURN` (`turn90_ms`), `LANE SHIFT` (`shift_ms`), and `back_ms` in `TUNE AUTO` for unattended 9-lane Boustrophedon sweeps.
