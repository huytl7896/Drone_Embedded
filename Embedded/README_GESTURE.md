# Jetson → laptop: three-gesture EMG test

No OpenBCI GUI or X11 needed. Only one process may use the dongle.

## Verified hardware settings (2026-11-06)

- CH1–CH4: ON, input **Normal**.
- **Bias Include: OFF** (BIAS_SENSP = 0x00, BIAS_SENSN = 0x00; verified by readback).
- **SRB2: OFF**.
- CH5–CH8: OFF.
- Gain/SRB1: preserved from board settings (gain was x24 in the verified session).
- Recalibrate all three gestures after changing hardware settings.

These are also the defaults applied by `run_server.sh` each time it opens Cyton.

## 1. On laptop: open SSH tunnel, start Jetson service

```bash
ssh -L 18765:127.0.0.1:18765 h115labrehab@100.123.93.32
cd ~/Embedded
./run_server.sh
```

Leave this terminal open. Service waits for the UI before opening the dongle.

## 2. On laptop: open another terminal

```bash
cd ~/aeroloop_gazebo_classic
./Embedded/run_ui.sh
```

Jetson configures CH1–CH4 ON, Bias Include OFF, SRB2 OFF; CH5–CH8 OFF. Input type is Normal; existing gain/SRB1 settings are preserved and ADS registers are read back. Processing and SVM run on Jetson; only telemetry and calibration button commands cross the SSH tunnel. Listener binds only to localhost.

## 3. Calibration

Click CALIBRATE RELAXED, EXTENDED, CLOSED one at a time. Each capture is 2 s preparation + 8 s hold. Wait until capture completes. All three are required before predictions start. Keep the forearm fixed, then test fresh gestures in a different order. Calibration is not independent validation. Recalibrate after electrode/gain changes.

CSV raw CH1–CH4, calibration features and register readback are saved under `~/Embedded/sessions/<time>/` on Jetson. Calibration is not loaded automatically in a new session.

Closing the UI stops acquisition and releases serial. Restart the server and UI to reconnect. Ctrl+C on the SSH server also stops it. If SSH fails, Jetson stops acquisition when its client socket disconnects.

Nominal 250 Hz; causal 20–110 Hz bandpass plus 45–55/95–105 Hz exclusion; 256 ms feature windows, 2 s filter warmup, 250 ms prediction stability. Missing samples reset filter state and abort an active calibration capture. No confidence rejection guarantee. Flight output disabled.
