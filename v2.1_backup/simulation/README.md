# SolarCleaner ESP32-S3 — Digital Twin & Physics Simulation Suite

This folder contains two standalone simulation tools for testing, demonstrating, and verifying the **SolarCleaner Autopilot (v1.0 Legacy vs v2.0 Precision)**:

## 1. Interactive Browser Digital Twin (`index.html`)
Open **`index.html`** directly in any modern web browser (Chrome, Edge, Firefox) — no web server or hardware required.

### Features
- **3 Operating Modes**:
  - **v2.0 Precision Autopilot (Fixed)**: Motionless braked dual-sensor calibration, 45 ms anti-crosstalk + Median-3 filtering, 0 ms Pre-Brake edge/obstacle verification, active H-bridge short-braking, and full 4-lane Boustrophedon (S-pattern) sweeping.
  - **v1.0 Legacy Autopilot (Buggy)**: Reproduces the original bugs (`distL == 999` open-air right-veer circling, 1.2 s short forward timer, rigid 12 cm edge floor missing low-profile roof drops, unfiltered single-ping false obstacle aborts, and free-coast sliding on tilted glass).
  - **Manual Drive**: Drive with **`WASD`** or **Arrow Keys**, toggle the cleaning brush with **`R`**, and emergency-brake with **`Space`**.
- **Interactive Fault & Environment Controls**:
  - Adjust **Panel Tilt Angle** (`0°–35°`), **Roof Drop Height** (`5–30 cm`), **Sensor Mount Height** (`3–11 cm`), **Acoustic Noise Rate** (`0%–18%`), and **Left Sensor Mounting** (`Horizontal` vs `Angled Down`).
  - **Click anywhere on the solar panel** to add or remove physical obstacles (junction boxes / debris).

## 2. 200-Trial Monte-Carlo Physics Benchmark (`benchmark_sim.py`)
Runs 200 paired kinematic trials across varying roof drops (`6–22 cm`) and acoustic noise levels (`4%–10%`), outputting quantitative metrics (`sim_results.json`) and high-DPI engineering charts:
- `chart_trajectories.png` — Side-by-side spatial trajectory and dust-removal heatmaps
- `chart_kpis.png` — Coverage %, Edge Survival %, Stopping Overshoot (cm), and False Noise Abort benchmarks
- `chart_ultrasonic.png` — Ultrasonic signal conditioning & 45 ms Pre-Brake verification plot

```powershell
python benchmark_sim.py
```
