# EMG-only test — OpenBCI GUI UDP

This is a separate **read-only** test window. It does not import the flight controller, connect to MSP, ARM, or send movement commands. No IMU or Gazebo is needed.

```bash
cd ~/aeroloop_gazebo_classic
./Launch/UI/run_emg.sh
```

Flight Desk also has an **EMG TEST** button that opens the same window.

## Stream from the real board

1. Connect your OpenBCI board using **OpenBCI GUI** and start its live data stream. This tool does not claim the serial/Bluetooth board connection, so it can coexist with the GUI.
2. Open the **EMG** widget in OpenBCI GUI and check its activation output. Configure its channel thresholds/normalization for your electrodes first; keep these settings fixed during a test session.
3. Open the GUI's **Networking** widget. Choose **UDP**, data type **EMG**, IP **127.0.0.1**, port **12345**, and start networking. Do not select EMGJoystick or TimeSeries for this receiver.
4. In EMG Test, use the same port and click **START LISTENING**. It should show LIVE and one activation trace per channel.

This is the official GUI's normalized EMG-envelope stream, not raw ADC/waveform data. Packet format:

```json
{"type":"emg","data":[0.12,0.34,0.02,0.06]}
```

Values must be finite numbers from 0 to 1. Wrong packet types, malformed JSON, and invalid values are rejected. Binding is local-only; remote-machine streaming is not enabled. If the port is occupied, choose another port in both windows.

## Calibrate and test

- Click **CAPTURE NEUTRAL**, relax the hand, then hold the pose: 2 seconds preparation and 3 seconds capture.
- Repeat for **CLOSED FIST** and **EXTENDED FINGERS**. Keep the arm in a consistent position while learning finger gestures.
- After all three captures, perform the poses again in a different order to check generalization. Calibration samples are not an independent accuracy test.
- The prototype compares multi-channel normalized activation patterns with calibrated centroids. It rejects overlapping calibration, distant/ambiguous patterns, and requires approximately 250 ms stability before reporting an active gesture. A 200 ms smoothing window adds latency.
- On missing/stale data (over 500 ms), transitions, or uncertain classification, the output returns to **NEUTRAL**. Flight output is disabled: the test window neither sends movement nor actively overrides commands from other controllers.

There is no pretrained closed-fist/open-hand recognition. EMG envelopes may not distinguish these poses from relaxation with a given electrode layout, especially using a single informative channel. If calibration overlaps, adjust the acquisition setup or choose distinguishable gestures and collect new samples. Labels on this prototype are not proof of a reliable classifier. Recalibrate after changes to electrodes, arm position, OpenBCI GUI settings or channel count. Disconnecting/resetting clears calibration; it is not loaded silently from an earlier session.

**RECORD CSV** is optional and stores only received normalized envelopes, host arrival time and the current calibration label in `Launch/UI/.logs/`. It does not save raw EMG, board timestamps or independent true gesture labels. Stop recording explicitly or close the window to close the file.

## Validation and next step

Automated tests cover official packet parsing, invalid input, incomplete/overlapping calibration, gesture transitions, stale input, outliers and channel changes:

```bash
/usr/bin/python3 -m unittest discover -s Launch/UI -p 'test_emg.py' -v
```

A synthetic UDP/UI test checks reception, three-pose calibration, held gesture recognition and stale-input neutral behavior while prohibiting TCP socket creation. Hardware recognition accuracy has **not** been measured. Once live OpenBCI data works, record separate training and test trials before connecting gesture mode selection to the drone UI. Adding an IMU and flight commands is a later step.

Official references:

- [OpenBCI GUI widget guide — EMG and Networking](https://docs.openbci.com/Software/OpenBCISoftware/GUIWidgets/)
- [OpenBCI GUI stream implementation — sendEMGData](https://github.com/OpenBCI/OpenBCI_GUI/blob/master/OpenBCI_GUI/NetworkStreamOut.pde)

## Four-channel raw SVM test (2026-11-06)

Run `./Launch/UI/run_emg_raw.sh` for a separate live, read-only classifier window. Default training file is the 13:26:30 recording of November 6; override using `--training /path/to/recording.txt`. Labels are fixed to marker 1 RELAXED, 2 EXTENDED, 3 CLOSED. It trains on CH1–CH4 and assumes Cyton at 250 Hz and the same electrode/gain/interface settings as training.

In OpenBCI GUI Networking choose **UDP → TimeSeriesRaw**, IP **127.0.0.1**, port **12346**, then start networking and click START LISTENING in this window. Do not use the normalized EMG stream or TimeSeriesFilt. Official raw packets have type `timeSeriesRaw` and channel-major data with eight channel arrays. Only the first four channels are used.

The model uses existing time-domain features, 20–110 Hz causal bandpass and broad 45–55/95–105 Hz stops, train-only scaling during offline evaluation, and SVM. The live model fits all labeled training windows. Nonoverlapping windows are 256 ms; live output has a 250 ms stability gate and a two-second initial filter warmup. After a gap of 500 ms or invalid packet, state resets and the display returns to WAITING. UDP packet loss inside a continuous stream is not detectable from these packets; this is a desktop prototype, not a reliable transport or flight interface. No confidence-based rejection is claimed. Try new randomized gestures and independently record ground truth before interpreting a live result as accuracy.

The existing `run_emg.sh` envelope-calibration monitor is unchanged. Neither test sends flight commands.

Live raw test also offers CALIBRATE RELAXED / EXTENDED / CLOSED. Each capture has 2 s preparation and 8 s hold (first 0.3 s after preparation excluded). After all three captures, SVM is refitted on this session's collected features; calibration stays in memory only. Incomplete calibration suppresses predictions. Missing data aborts the current capture. This does not measure held-out accuracy or guarantee rejection of artifacts; test fresh gestures separately.
