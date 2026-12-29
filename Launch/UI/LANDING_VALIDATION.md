# Landing and emergency-stop validation — 2026-11-05

33 UI/transport/landing tests and 6 flow tests passed. A live Gazebo run exercised the shared optical-flow/ToF profile:

| Step | Observed result |
| --- | --- |
| Land while hovering | DESCENDING, ARM retained |
| Cancel Land | IDLE assistant, pilot control restored, still armed |
| Land again | LANDED after stable near-ground ToF; outputs 1055 and still armed |
| Independent pose check | Model Z −0.000753 m on the floor; pose used only for evaluation |
| Disarm after Land | Armed false; all motor outputs 1000 |
| Emergency Stop during second flight | Armed false; all motor outputs 1000 |
| Attempt ARM while stop latched | Remained disarmed |
| Explicit stop reset | Latch cleared; remained disarmed |

The actual UI test focuses the stop button and generates Space press/release and repeated presses. The stop remains latched until the explicit reset button is invoked, and reset does not arm. The test initially found delayed ARM-button state feedback; the UI now disables ARM immediately on Stop and refreshes controls on telemetry.

Landing is sensor-estimated and specific to this simulated mounting, flat floor, and working ToF. Emergency Stop uses MSP DISARM, not an independent hardware kill circuit. Closing or disconnecting the UI retains the previous DISARM failsafe behavior. Full flight telemetry is saved locally in `.state-flow/landing-validation.json`.
