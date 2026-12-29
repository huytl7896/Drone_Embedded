# Aeroloop Flight Desk

Desktop ground control for local **Betaflight SITL + Gazebo Classic**, with position-controlled, self-centering virtual sticks. Uses Python 3 and Tkinter; no web bridge is required.

The default launch uses one **no-GPS optical flow + ToF profile** for both Altitude and Position. See [the sensor simulation guide](flow/README.md) for details; the original GPS baseline is documented separately below.

## EMG-only testing (no IMU)

Run `./Launch/UI/run_emg.sh` or click **EMG TEST**. This read-only window receives normalized EMG activation envelopes from the OpenBCI GUI Networking widget over UDP. It plots channels, calibrates three gesture labels and optionally records local CSV. It sends no flight commands. See [the EMG test guide](emg/README.md) for the OpenBCI setup and prototype-classifier limits.

## Shared Altitude / Position configuration

```bash
cd ~/aeroloop_gazebo_classic
./Launch/UI/run.sh
```

`run.sh` and `run_altitude.sh` open the shared sensor-equipped setup with **Altitude** selected. `run_flow.sh` opens the **same firmware, EEPROM (`.state-flow/`), Gazebo world and sensor bridge** with **Position** selected. Optical flow and ToF remain enabled in both modes. Changing the mode on the UI does not restart or reconfigure SITL/Gazebo.

Click **Betaflight SITL**, **Gazebo**, then **CONNECT SITL**. Choose Altitude or Position while disarmed:

- **Altitude:** left stick commands climb/descent and holds altitude at center. Right stick commands tilt and returns to level at center; horizontal drift can continue. Arming requires the altitude sensor, not flow readiness. Flow loss does not suppress the pilot's tilt commands in this mode.
- **Position:** also uses flow + ToF to brake and hold XY position. Arming requires live flow transport and FC-processed ToF. Flow quality cannot be required at rest below the sensor's near-field limit, so takeoff initially uses altitude hold until flow becomes usable. If flow is missing, Position is blocked or falls back to altitude hold with horizontal commands centered; it does not provide XY hold without measurements.

DISARM, select the other mode, then ARM again; no application restart is needed. Both modes retain the same height-source configuration (`RANGEFINDER_PREFER`, barometer fallback). The mode changes the horizontal controller, not which sensors are powered. A real aircraft still needs working height measurements; simulator configuration is not hardware qualification.

If the old barometer-only `.state-altitude` simulator is still running from a previous version, stop it once after disarming and start this shared setup. That legacy isolated state is preserved on disk but is no longer used by the normal launch shortcuts.

Validation: 25 UI/transport tests, including mode-dependent ARM gates and independent ALT/POS AUX routing. The live shared-profile test injects flow loss while Altitude is active, then disarms and arms Position on the same SITL process.

## Land, Disarm and Emergency Stop

These are separate UI actions:

| Action | Behavior |
| --- | --- |
| **LAND** | Centers horizontal/yaw commands and commands a gentle descent using altitude hold. With Position selected, XY hold remains requested while flow is usable. It does **not** automatically DISARM. |
| **HOLD** or moving a stick | Cancels automated landing and returns control to the pilot. |
| **DISARM** | Stops motors after touchdown has been estimated, or cancels an ARM request / disarms before takeoff. The normal button is blocked during flight. |
| **EMERGENCY STOP / Space** | Sends immediate DISARM without waiting for landing and latches an ARM lock. Motor thrust stops; an airborne drone falls. |
| **RESET EMERGENCY STOP** | Clears the UI stop latch only after the FC reports disarmed. It does not ARM or restart the motors. Press ARM separately. |

Landing completion is an **estimate from sensors**, not a Gazebo ground-truth contact signal: fresh FC-processed ToF between 2–8 cm, level attitude, and stable ToF/altitude over approximately one second. After confirmation the altitude/position loops disengage and throttle goes to armed idle. The UI reports **TOUCHDOWN ESTIMATED**; motors still spin at idle until you click DISARM. Stable ToF near the floor can also unlock normal Disarm after a manual descent. The thresholds assume the current simulated sensor mounting; they need validation before use on another airframe or terrain.

Without fresh ToF, the assistant cannot confirm touchdown: it continues descending using the available height source, and after 60 seconds requests altitude hold with a timeout message. Use HOLD to cancel and take over manually; do not treat a timeout as proof of landing. No automatic DISARM is performed by LAND.

Emergency Stop is implemented using the same Betaflight MSP DISARM command as the transport's existing shutdown failsafe. It is **not a separate firmware motor-kill mode or an independent hardware cutoff** and cannot guarantee delivery if the UI, FC or MSP connection is stuck. The latch persists across reconnects within the UI session. Space press/release and auto-repeat cannot clear it; only the explicit reset button does. Disconnecting/closing the UI still requests DISARM through the existing transport cleanup, not LAND.

Validated in Gazebo: Land cancellation, descent to the floor while remaining armed at idle (motor outputs 1055), explicit Disarm to outputs 1000, an airborne Emergency Stop, blocked rearm while latched, and reset without automatic rearm. Separate GUI checks cover Space with the stop button focused, repeat/release behavior and explicit reset. These checks do not qualify real hardware emergency-stop behavior.

## Original GPS profile

```bash
cd ~/aeroloop_gazebo_classic
./Launch/UI/run_gps.sh
```

1. Click **Betaflight SITL**, then **Gazebo**. On first launch, the SITL launcher creates a dedicated profile in `.state/` using the installed Betaflight binary.
2. Disconnect Betaflight Web and any other MSP client, then click **CONNECT SITL**.
3. Wait for **GAZEBO LINK: READY** and GPS fix. Center both sticks and click **ARM MOTORS**.
4. Push the left stick upward to climb. **Release it to hold altitude.**
5. Push the right stick to move. **Release it to brake and hold position.**
6. Hold the left stick down to descend. Once landed, click **DISARM**. **SPACE** activates the emergency-stop DISARM latch; it is not a landing command.

## Controls

| Control | Horizontal | Vertical | Release behavior |
| --- | --- | --- | --- |
| Left stick | Yaw left / right | Climb / descend | Center both axes; hold altitude and heading |
| Right stick | Move left / right | Move forward / backward | Center; brake and hold position |
| Vertical speed slider | — | Climb / descend | Return to HOLD |
| DOWN / UP buttons | — | Hold to descend / climb | Return to HOLD |
| HOLD button | Center all stick commands | | Brake and hold |

| Keyboard | Action |
| --- | --- |
| W / S | Climb / descend |
| A / D | Yaw left / right |
| Arrow keys | Move horizontally |
| SPACE | Immediate disarm |

Stick center commands zero requested velocity, rather than zero motor power. Braking takes some distance and time. The native Betaflight **POS HOLD + ALTHOLD** controllers perform the holding; a QGC-style stick layout alone does not do this. The app displays **POS HOLD** only after the flight controller reports both modes active.

**MOVE SPEED** selects right-stick authority: Precision (±200 µs), Normal (±350 µs), or Fast (±500 µs, the default). Fast uses the full RC range and the profile's maximum horizontal speed of 2 m/s. Arrow keys use 70% stick deflection. Every speed level keeps the same release-to-brake behavior.

Gazebo starts with a third-person camera following the drone's translation while preserving your chosen viewing angle and distance. **Drag the middle mouse button** (or Shift + left drag) to orbit; **scroll the wheel** to zoom. Zoom and orbit remain in effect while the drone moves. Click **Follow drone** to reset to the close starting view. The rendering-only `DroneOrbitCameraPlugin` supplies this behavior in both worlds and never affects sensor cameras or flight physics.

Keep a stick deflected or a direction key pressed to fly continuously; releasing it requests braking and position hold. Mouse and keyboard inputs for the two sticks are independent, so a climb key does not cancel a mouse-held horizontal command. X11 keyboard auto-repeat is filtered to avoid intermittent neutral commands. Pilot stick requests use a 160 ms first-order filter to soften abrupt changes; holding a command still reaches the same speed, and DISARM bypasses this filter. **GROUND SPEED** displays measured horizontal GPS speed, which remains visible even when the following camera makes the drone appear stationary.

The position profile uses ARM on AUX1, ANGLE on AUX2, ALTHOLD on AUX3, and POS HOLD on AUX4. Holding modes are enabled after arming. The profile selects the custom mixer matching the Iris model's motor order, virtual GPS, a barometric altitude source, and conservative movement limits. The app maps centered vertical stick input onto the profile's hover-throttle reference. Start SITL with the UI button (or `python3 Launch/UI/launch_sitl.py`) to load this profile, rather than starting a different EEPROM configuration manually.

The Gazebo plugin converts local coordinates into geographic GPS coordinates for this machine's `ENABLE_GAZEBO_BRIDGE` SITL and supplies ENU velocity and matching inertial frames. This profile is specific to the current local Betaflight build and Iris model. Legacy FDM behavior remains available by disabling `geographicGps` in the model SDF.

ARM is unavailable without the Gazebo motor plugin or GPS fix. Closing/disconnecting sends DISARM before closing the socket; if the link has already failed, SITL uses its configured failsafe. A stalled UI heartbeat resets the requested ARM and throttle. Closing the UI leaves Gazebo and SITL running. Process logs are saved under `.logs/`.

If the drone flips, disarm and restart the simulation. If an old UI or SITL is still running after an update, close it and relaunch using the buttons above. Install `python3-tk` if Tkinter is missing.

```bash
python3 -m unittest discover -s Launch/UI -p 'test_*.py'
```
