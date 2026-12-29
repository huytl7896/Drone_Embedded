# EMG Test — Run Commands

## 1. Local standalone run (no Jetson)

Plug the Cyton USB dongle into the laptop. Open the OpenBCI GUI, connect to the Cyton, and enable **Start Data Stream**.

In the **Networking** widget, select **UDP / TimeSeriesRaw / 127.0.0.1 / 12346**, then click **Start Networking**. In the System Control Panel, set BrainFlow Streamer to **File** to avoid mixing binary packets into the stream.

Open a terminal on the laptop:

```bash
cd ~/aeroloop_gazebo_classic/Launch/UI/EMG_RAW_WORKING
./run.sh
```

The UI window is titled **Aeroloop · Raw EMG gesture test**. If it is not listening yet, click **START LISTENING**. Calibrate in order **RELAXED → EXTENDED → CLOSED**, each capture takes **2 s preparation + 8 s hold**. Wait for each capture to finish before starting the next, then test gestures again in a different order.

This standalone copy stores both code and the raw training recording in `Launch/UI/EMG_RAW_WORKING/`. No Jetson or SSH is required. This script does not auto-configure the Cyton: in OpenBCI Hardware Settings, set **CH1–CH4 ON / Normal, Bias Include OFF, SRB2 OFF; CH5–CH8 OFF**, keeping gain/SRB1 consistent with the recorded session. Calibration must be repeated whenever restarting or changing sensor placement/configuration.

## 2. Dongle on Jetson, UI on laptop

Do not leave OpenBCI GUI using the dongle on the Jetson. In the first terminal on the laptop:

```bash
ssh -L 18765:127.0.0.1:18765 h115labrehab@100.123.93.32
cd ~/Embedded
./run_server.sh
```

Keep this terminal open. In a second terminal on the laptop:

```bash
cd ~/aeroloop_gazebo_classic
./Embedded/run_ui.sh
```

The UI window is titled **Aeroloop · Jetson EMG · Three gestures**. Wait for **LIVE**, then calibrate the three gestures as in Section 1. The Jetson reads the dongle, filters, and classifies; the laptop only displays telemetry and sends calibration actions.

The service automatically sets **CH1–CH4 ON / Normal, Bias Include OFF, SRB2 OFF; CH5–CH8 OFF**. Gain/SRB1 remain as configured on the board. Both Bias registers were verified as `0x00` during the 2026-11-06 session.

Raw CSV, calibration, and configuration files are saved to `~/Embedded/sessions/<time>/` on the Jetson. Closing the UI stops the service and releases the dongle; restart both the service and UI to run again. Details: [README_GESTURE.md](README_GESTURE.md).

## 3. Jetson dongle capture test only (no UI or classification)

Run inside an SSH terminal on the Jetson after stopping the service and OpenBCI GUI:

```bash
cd ~/Embedded
./run_test.sh --port /dev/ttyUSB0 --seconds 10
```

Raw CSV and report files are saved under `~/Embedded/recordings/`. This command only verifies sample acquisition and does not apply the channel settings from Section 2.

## Disk usage

Measured on 2026-11-06: `Embedded` on the laptop is about **100 KB**; `~/Embedded` on the Jetson is about **241 MB**. The laptop figure excludes the standalone `Launch/UI/EMG_RAW_WORKING` folder and its training data. CSV files continue to grow while recording.

```bash
# Laptop
du -sh ~/aeroloop_gazebo_classic/Embedded
du -sh ~/aeroloop_gazebo_classic/Launch/UI/EMG_RAW_WORKING
# Jetson
du -sh ~/Embedded
```

Both UIs are read-only EMG test tools and send no drone commands. Live calibration is not an independent accuracy benchmark.
