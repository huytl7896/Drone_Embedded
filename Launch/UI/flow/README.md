# Optical flow + ToF simulation (experimental)

This profile replaces virtual GPS position feedback with image-derived optical flow and a ray-based rangefinder. It exercises the installed Betaflight estimator and position/altitude controllers through the MT sensor MSP interface. It is a software integration test, not a validated model of a particular MTF-02 or F405 board.

## Start

Close the previous Flight Desk and Gazebo before switching profiles. The old GPS SITL must also be stopped **after disarming**; both profiles use the same motor and MSP ports.

```bash
cd ~/aeroloop_gazebo_classic
./Launch/UI/run_flow.sh
```

Click **Betaflight SITL**, **Gazebo**, then **CONNECT SITL**. The SITL button also starts the image bridge. Wait for live ToF data, center the sticks, and ARM. Push the left stick up to take off. Optical flow becomes usable after clearing the near field and seeing enough ground features; until then horizontal commands stay centered and altitude control operates alone. The MTF near-field limit is 8 cm; this firmware's estimator requires at least 10 cm for flow fusion.

Use short initial climbs to about 0.8–1.2 m. Hold the right stick to move; release it to brake. Stay below the 2.5 m ToF limit. Space activates **Emergency Stop** (immediate MSP DISARM with an ARM lock); reset the stop explicitly before arming again. On sensor loss, horizontal commands center and the UI reports **ALT HOLD ONLY**; the aircraft can drift. ToF loss leaves the barometer as the altitude source. Recovery re-enables position hold at the current estimated position.

The GPS baseline remains available through `./Launch/UI/run_gps.sh`, after stopping the flow simulator. The two profiles have separate EEPROM directories (`.state/` and `.state-flow/`).

To start the components manually:

```bash
AEROLOOP_FLOW=1 /usr/bin/python3 Launch/UI/launch_sitl.py
# Another terminal:
./start_gazebo.sh betaloop_iris_flow.world
# Another terminal:
/usr/bin/python3 Launch/UI/flow/bridge.py
# Another terminal:
./Launch/UI/run_flow.sh
```

The flow SITL binary is built once from `/home/huy/betaflight`; rebuild explicitly after firmware source changes:

```bash
./Launch/UI/flow/build_sitl.sh
# Or: BETAFLIGHT_SOURCE=/path/to/betaflight ./Launch/UI/flow/build_sitl.sh
```

Dependencies: Gazebo Classic development libraries, CMake, the existing SITL toolchain, Python Tkinter, NumPy, OpenCV. The system Python on this workstation already has these.

## Selecting Altitude or Position

`run.sh` / `run_altitude.sh` and `run_flow.sh` now use this same sensor-equipped profile. The first two default to Altitude; the latter defaults to Position. Choose either mode while disarmed on the same UI. Altitude retains flow/ToF sensors but uses direct tilt control instead of XY hold; loss of flow does not prevent Altitude arming or tilt commands. No restart is needed between mode selections. The old standalone barometer-only profile is no longer selected by the launch shortcuts.

## Sensor and control path

1. Gazebo renders a downward 160 × 160 camera with a 42° horizontal field of view at nominal 50 Hz. The camera sits 28 cm forward and 3 cm below the Iris link origin to avoid seeing the center body. A dedicated textured floor provides trackable features.
2. A separate downward ray reports slant range, 0.02–2.5 m, with 1 cm Gaussian noise. It is a single ray, not a physical infrared ToF simulation.
3. `FlowSensorPlugin` sends grayscale images and range over loopback UDP 9070. Its payload contains **no world position or velocity**.
4. OpenCV tracks features between images, checks forward/backward consistency, and fits an affine transform to reject outliers and distinguish image rotation from translation. Pixel displacement is converted to integrated angular motion using the camera focal length. Integer quantization residuals carry between frames. Duplicate Gazebo renders are discarded.
5. The bridge emits MSP v2 MT range (0x1F01) and flow (0x1F02) packets through simulated UART2/TCP 5762. UART1/TCP 5761 remains dedicated to pilot RC and telemetry. The MT driver divides integrated motion by 200 and the measured sample interval. X follows this firmware's **craft-left** convention in its ENU projection and roll compensation; Y is forward. Mounting orientation on real hardware must be verified separately.
6. The profile enables both `RANGEFINDER` and `OPTICALFLOW`, selects MTF02/MT, `OPTICALFLOW_ONLY`, `RANGEFINDER_PREFER`, and disables GPS. The Gazebo FDM bridge also sends invalid geographic coordinates and zeros horizontal velocity, preventing virtual GPS synthesis. Virtual IMU, compass and barometer remain simulated sensors.
7. Betaflight performs gyro compensation, flow/range fusion and native position control. Limits are 1 m/s horizontal and 0.5 m/s vertical. Below valid flow height or during sensor loss, the companion UI centers horizontal commands and requests altitude hold alone.

The bridge uses 55 ms transport delay, giving about 65 ms sample-centroid age with a 20 ms image interval. **65 ms comes from the installed MT driver's MTF01 timing assumption; it is not a measured MTF-02 calibration.**

`MSP_SONAR_ALTITUDE` confirms the FC has processed range data before the UI permits takeoff. Flow readiness also requires fresh images, fresh range, quality above threshold and a live UART. A mode flag alone is not reported as confirmed position hold when those inputs are missing. The speed card shows image flow quality because the existing firmware has no dedicated fused-velocity MSP message.

## Repeatable validation

Disconnect the UI's MSP connection, keep the flow world and bridge running, and start with the drone disarmed on the floor:

```bash
/usr/bin/python3 -m unittest discover -s Launch/UI/flow -p 'test_*.py' -v
/usr/bin/python3 Launch/UI/flow/benchmark.py
```

The second command **flies the simulated drone**, then descends and disarms in `finally`. It records FC telemetry and separate Gazebo truth in `.state-flow/benchmark.json`. Truth is read only by the evaluator. Results are in `.state-flow/benchmark-summary.json`; the checks include no GPS fix, hover drift, altitude span, response to a horizontal command, settled braking, and recovery after 1.5-second flow/ToF/texture outages. Inspect these measurements as well as the pass flag. Tests are on a flat textured floor without wind; they do not certify broader flight conditions.

Faults can also be injected through `.state-flow/faults.json` while running:

```json
{"drop_flow": true}
```

Supported keys: `drop_flow`, `drop_range`, `blank_image`, `image_noise_std` (0–80 grayscale counts). Write `{}` to clear. Faults take effect within about 0.1 s. The benchmark clears faults when finished. Optional bridge arguments `--debug-image` and `--csv /tmp/sensor.csv` save a camera preview and per-frame measurements.

## Remaining sim-to-real work

The image tracker is an approximation, not MicoAir's embedded algorithm. Resolution, latency, quality scoring and noise need measurements from the actual MTF-02. The ray does not model infrared reflectance, sunlight, glass, sensor cone geometry or sloped/stepped terrain reliably. Image noise is a synthetic stress test, not a calibrated low-light model.

The Iris mass/inertia, motor thrust, ESC delay, IMU noise and mounting offsets are not matched to the intended real airframe. The ideal virtual compass/barometer also make this simulation easier than hardware. No F405 timing, UART electrical behavior, hardware-in-the-loop test, firmware flashing or real flight was performed. A successful benchmark establishes the **no-GPS software path on this simulated Iris**, not readiness to deploy to a real drone. Do not copy this simulation EEPROM, mixer or hover calibration onto the F405.
