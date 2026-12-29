# EMG Raw — working backup (2026-11-06)

## Run

```bash
cd ~/aeroloop_gazebo_classic/Launch/UI/EMG_RAW_WORKING
./run.sh
```

Needs Python 3 with Tkinter, NumPy, SciPy, pandas, scikit-learn and Matplotlib (already available on this machine).

## OpenBCI GUI

- Cyton → Serial (from Dongle) → 8 channels → Start Session.
- System Control Panel: BrainFlow Streamer = **File**, to avoid mixing binary packets into the UI port.
- Networking widget: **UDP / TimeSeriesRaw / 127.0.0.1 / 12346**.
- Start Data Stream, then Start Networking. UI starts listening automatically; status must show LIVE and windows must increase.

## Calibrate and test

1. CALIBRATE RELAXED: relax the hand.
2. CALIBRATE EXTENDED: extend/spread fingers.
3. CALIBRATE CLOSED: close the fist.

Each capture: 2 s preparation + 8 s hold. Wait until it completes before the next button. After LIVE CALIBRATION ACTIVE, test new gestures in a different order.

Calibration stays in memory only: repeat after restarting or changing electrode placement/gain. Close the window to stop. No drone commands are sent.

## Saved files

- `emg/raw_test.py`: working four-channel UI and live calibration.
- `emg/analyze_recordings.py`: required loading/features helper.
- `data/OpenBCI-RAW-2026-11-06_13-26-30.txt`: copied raw training recording, markers 1 RELAXED / 2 EXTENDED / 3 CLOSED.
- `SHA256.json`: saved-file checksums.

This copy runs independently of the original Recordings directory and the main UI scripts. Keep this entire folder as the backup. Raw recording contains personal biosignal data.
