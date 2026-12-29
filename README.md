# Drone Embedded (Aeroloop Gazebo & Flight Desk)

Gazebo Classic simulation, Betaflight SITL tooling, real-flight-controller (MSP) monitoring/control UI, and wearable OpenBCI Cyton EMG testing modules built on top of `Aeroloop/aeroloop_gazebo`.

## Repository Structure

```text
.
├── Embedded/              # Jetson-side EMG gesture service, Cyton utilities & FC monitor docs
├── Launch/
│   └── UI/                # Aeroloop Flight Desk (SITL + real-FC monitor/control UI)
│       ├── emg/           # Read-only EMG test tools (Cyton Direct USB & UDP)
│       ├── EMG_RAW_WORKING/ # Standalone working backup for 4-channel raw EMG + SVM test
│       └── flow/          # Optical flow + ToF SITL bridge, benchmark & validation tests
├── models/                # Gazebo aircraft, component & test-floor SDF models
├── plugins/               # Custom Gazebo Classic C++ plugins (Betaflight, Flow, Camera)
├── worlds/                # Gazebo Classic world files (demo, altitude, optical flow)
└── start_gazebo.sh        # Helper script to launch Gazebo Classic with the Iris demo world
```

## Folder Overview

| Path | Description |
| --- | --- |
| **`Embedded/`** | Documentation and Jetson-side scripts for OpenBCI Cyton EMG streaming and real-FC bench/flight monitoring over SSH + UART (`README.md`, `README_FC_MONITOR.md`, `README_GESTURE.md`, `gesture_server.py`, `gesture_ui.py`, `cyton_settings.py`, `emg_core.py`, `run_*.sh`, tests). |
| **`Launch/UI/`** | Unified Tkinter ground interface (**Aeroloop Flight Desk**) and MSP transport layer (`app.py`, `fc_monitor.py`, `fc_bench.py`, `transport.py`, `landing.py`, `launch_sitl.py`, `run*.sh`, unit tests `test_*.py`). Supports Gazebo SITL (`Angle`, `Altitude`, `Position`) and real-FC `RX_MSP` control with sticky throttle, smooth `TAKEOFF` ramp, `Space`/emergency disarm, and Betaflight failsafe handoff. |
| **`Launch/UI/emg/`** | Read-only 4-channel forearm EMG test suite supporting both **Cyton Direct USB (`pyserial`, no OpenBCI GUI required)** and **OpenBCI GUI UDP** fallback. Includes Mode 1 (`monitor.py`: RMS envelope + nearest-centroid) and Mode 2 (`raw_test.py`: 20-feature RBF-SVM with live recalibration). |
| **`Launch/UI/EMG_RAW_WORKING/`** | Self-contained backup copy of the 4-channel raw EMG + SVM live calibration UI (`emg/raw_test.py`, `emg/analyze_recordings.py`, `run.sh`, `README.md`, `SHA256.json`). Raw training recording in `data/` is excluded via `.gitignore`. |
| **`Launch/UI/flow/`** | Optical flow + ToF bridge and SITL validation utilities (`bridge.py`, `build_sitl.sh`, `benchmark.py`, `test_flow.py`, `VALIDATION.md`, `validation-summary.json`). |
| **`models/`** | Gazebo SDF aircraft and component models, including `betaloop_iris_with_standoffs*`, `betaloop_iris_altitude_demo`, `betaloop_iris_flow*`, `flow_test_floor`, `quadcopter*`, `battery_tattu_1300`, `camera_runcam_micro_swift`, `motor_emax_rs2306`, and `betaloop_gimbal_2d`. |
| **`plugins/`** | Gazebo Classic C++ plugins and CMake build configuration: `BetaflightPlugin.cc/.hh` (Betaflight SITL bridge), `FlowSensorPlugin.cc` (simulated optical flow sensor), and `DroneOrbitCameraPlugin.cc` (orbit camera). Build artifacts are ignored. |
| **`worlds/`** | Gazebo simulation worlds: `betaloop_iris_arducopter_demo.world`, `betaloop_iris_arducopter_demo_gasstation.world`, `betaloop_iris_altitude.world`, `betaloop_iris_flow.world`, and `fixed.world`. |
| **`start_gazebo.sh`** | Entry script to launch Gazebo Classic with the configured model/plugin paths and default demo world. |

## Quick Start

```bash
# 1. Launch Gazebo SITL + Flight Desk
./Launch/UI/run.sh          # Default
./Launch/UI/run_altitude.sh # Altitude-hold demo
./Launch/UI/run_flow.sh     # Optical flow demo

# 2. Real-FC monitor / bench control (see Embedded/README_FC_MONITOR.md)
/usr/bin/python3 Launch/UI/fc_monitor.py --takeoff-throttle 1500 --takeoff-duration 1.2

# 3. Read-only EMG testing (no drone commands sent)
./Launch/UI/run_emg.sh      # Mode 1: Envelope + nearest-centroid
./Launch/UI/run_emg_raw.sh  # Mode 2: Raw 4-ch + RBF-SVM

# 4. Run unit tests
/usr/bin/python3 -m unittest discover -s Launch/UI -v
```

## Notes

- Local runtime outputs, Blackbox logs (`Launch/UI/Log/`), raw EMG recordings (`Launch/UI/EMG_RAW_WORKING/data/`), build directories (`**/build/`), `.vscode/`, and exported reports (`*.docx`) are intentionally ignored by `.gitignore`.
- Baseline Gazebo aircraft models originate from [Gazebo Models](https://bitbucket.org/osrf/gazebo_models/src) and `Aeroloop/aeroloop_gazebo`.
