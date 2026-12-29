# Flight Desk Monitor via Jetson

Flight Desk runs on the laptop. Jetson communicates with the flight controller (FC) over UART and streams telemetry through an SSH tunnel over Tailscale. Bench control also sends stick inputs from the laptop to Jetson.

**[Open the command page with Copy buttons](README_FC_MONITOR.html)** in a browser.

## Hardware setup

| Jetson Orin Nano Super, physical pin | Betaflight FC |
| --- | --- |
| Pin 6 (GND) | GND |
| Pin 8 (TX) | RX3 |
| Pin 10 (RX) | TX3 |

- Power the FC separately. The verified Jetson serial device is `/dev/ttyTHS1`.
- In Betaflight Configurator, open **Ports**, enable **MSP** on **UART3** at **115200**, and set **Peripherals** on that row to **Disabled** if UART3 is dedicated to Jetson. Click **Save and Reboot**.
- The Jetson user needs UART access, provided by the `dialout` group on this setup. Install Python 3 and Tkinter on both machines (`python3-tk` on Ubuntu).
- Close any existing **FC bench** or Monitor session before starting. Only one process can own the UART.

## Run the bench controls

Remove the propellers. Calibrate the accelerometer with the FC level. In **Modes**, keep **ARM** on **AUX1**, assign **ANGLE** to **AUX2** or another free AUX channel, and click **Save**. If reusing AUX2, remove the overlapping HORIZON range. Monitor enables ARM after the FC confirms ANGLE.

Open both terminals on the laptop.

### Terminal 1 — SSH tunnel and Jetson service

This command copies the required files from the laptop repo into a temporary Jetson directory. Enter the SSH password at the terminal prompt. Leave the terminal open.

```bash
cd ~/aeroloop_gazebo_classic
tar -C Launch/UI -czf - fc_monitor.py fc_bench.py app.py transport.py landing.py |
  ssh -o ExitOnForwardFailure=yes \
      -L 127.0.0.1:18766:127.0.0.1:18766 \
      h115labrehab@100.123.93.32 '
    set -eu
    workdir=$(mktemp -d)
    trap '\''rm -rf "$workdir"'\'' EXIT
    tar -xzf - -C "$workdir"
    /usr/bin/python3 -u "$workdir/fc_monitor.py" --serve --control --uart /dev/ttyTHS1
  '
```

### Terminal 2 — Laptop UI

Wait for `Monitor listening on 18766` in Terminal 1, then run:

```bash
cd ~/aeroloop_gazebo_classic
/usr/bin/python3 Launch/UI/fc_monitor.py
```

Terminal 1 should report that MSP RX is enabled for the bench session. In the UI, check that **RC INPUT** shows **MSP RX** and **FLIGHT MODE** shows **ANGLE**.

- The service uses MSP RX for bench control. If the FC starts in Serial RX, the service switches it temporarily and restores Serial RX at shutdown. The physical receiver cannot control the FC during this session.
- Center both sticks and wait for **Ready to arm**. Click **ARM**. Click **DISARM** or press **Space** to disarm.
- The left side has separate **Throttle** (`↑↓`, **sticky** like a real RC throttle stick — stays where you leave it; drag down to `1000`, or press **Space** / **DISARM** to reset to `1000`) and **Yaw** (`←→`, spring-return to `1500`) sliders. Armed throttle defaults to `2000` (override explicitly on both Terminal 1 and Terminal 2 with `--throttle-limit N`, `1000–2000`).
- The right stick controls roll and pitch. **FC RC** displays received channel values, and **Motor output** displays all four motor outputs plus the spread (`Δ`) when spinning. The battery label warns below `10.5 V` (`WARN`) and `9.9 V` (`LOW!`) for 3S packs.
- Jetson requests disarm if laptop commands become stale. In a separate low-throttle bench test, the FC disarmed about **1.53 seconds** after all RC packets stopped.
- End the session by clicking **DISARM**, then close the UI. If the session started in Serial RX, verify `Original Serial RX restored and verified` in Terminal 1. If it started in MSP RX, select Serial RX in Betaflight Configurator before using the physical receiver.

## Telemetry only

Omit `--control` from the Jetson command in Terminal 1. Use the same command in Terminal 2. The UI displays telemetry and disables control commands.

## Flight modes

**Angle** self-levels with manual throttle and is the mode used for bench control. **Position Hold** remains disabled in Monitor. The FC has been checked on Betaflight 2026.6.2. Position Hold requires compatible firmware and valid horizontal position and height data, such as optical flow paired with rangefinder data. The **FLIGHT MODE** card shows the actual mode reported by the FC.

## Code locations

The five Python files below live in `Launch/UI/` on the laptop. Terminal 1 copies them to Jetson for the current session. After editing, close the UI and restart **Terminal 1**, then **Terminal 2**, so both sides run the updated code.

| File | What to look for |
| --- | --- |
| [fc_monitor.py](../Launch/UI/fc_monitor.py) | Monitor entry point, Jetson server, telemetry and bench control. `MONITOR_BENCH_THROTTLE_LIMIT` sets the default armed throttle cap, currently `2000`. `BenchReceiver.accept()` applies the cap before sending RC. |
| [fc_bench.py](../Launch/UI/fc_bench.py) | Shared interface and serial helpers. `BenchDesk.yaw_input()` maps the left stick to yaw and a throttle request of `1000–2000`. `SerialMSP` opens the serial device at `115200`. |
| [transport.py](../Launch/UI/transport.py) | `frame()` builds MSP packets. `mode_ranges()` decodes FC AUX ranges, and `channels_for()` maps roll, pitch, yaw, throttle and mode requests to RC outputs. |
| [app.py](../Launch/UI/app.py) | Shared joystick widget (`Pad`) and interface styling. |
| [landing.py](../Launch/UI/landing.py) | Dependency imported by the shared transport module. Monitor bench control does not invoke automatic landing. |

### Flight mode and disarm logic

- **UI selection:** `MonitorDesk` builds the **Angle / Position Hold** selector. Position Hold is currently disabled.
- **FC mode:** `BenchReceiver.channels()` requests ANGLE by default. `channels_for()` uses the configured range reported by the FC. `BenchReceiver.update_status()` checks the actual ANGLE mode before allowing ARM and requests DISARM if ANGLE is lost while armed.
- **Stale input:** `BenchReceiver.tick()` checks input age. At `800 ms`, it clears the ARM request and sends a frame with ARM off and throttle `1000`. If UART itself is lost, Betaflight's receiver failsafe handles disarming on the FC.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| `Waiting for telemetry from Jetson` | Check Terminal 1 and run `tailscale ping 100.123.93.32`. Restart the tunnel if it has closed. |
| `Resource temporarily unavailable` | Close the session that owns `/dev/ttyTHS1`. |
| `Expected Serial RX or MSP RX` | Check the selected receiver in Betaflight Configurator. The bench service supports Serial RX or MSP RX. |
| `Jetson is read-only` | Restart Terminal 1 with `--serve --control`, wait for `Monitor listening`, then start Terminal 2. |
| ARM is disabled | Check the message under the controls, center both sticks, and verify that telemetry is live, **RC INPUT** shows **MSP RX**, and **FLIGHT MODE** shows **ANGLE**. |
| The UI was closed | Restart Terminal 1 before reopening Terminal 2. The service accepts one connection per session. |
