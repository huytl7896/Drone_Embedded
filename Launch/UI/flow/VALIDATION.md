# No-GPS simulation validation — 2026-11-04

The final flight benchmark passed all 12 checks. Six optical-flow tests and 20 existing UI/transport tests passed. All three Gazebo plugins built successfully; the flow-enabled SITL ELF was built in the workspace without changing the original Betaflight source tree.

| Measurement | Result | Scope |
| --- | ---: | --- |
| Hover horizontal excursion | 0.0024 m | Last 4 seconds of HOVER |
| Settled brake horizontal excursion | 0.0239 m | Last 4 seconds of BRAKE |
| Hover altitude span | 0.0516 m | Last 4 seconds of HOVER |
| Forward-command displacement | 0.974 m | 3-second RC 1850 pitch command |
| Lateral-command displacement | 0.874 m | 2-second RC 1850 roll command; includes transition motion |
| GPS fix | Absent throughout | GPS disabled in firmware and FDM coordinates invalid |
| Flow / ToF / texture outages | Detected and recovered | Separate 1.5-second injections |
| Image-noise stress | Position hold active at end | Gaussian stddev 20 grayscale counts |

These figures use independent Gazebo model poses. No truth XY pose or velocity is used by the flight controller. Samples are approximately once per second through `gz model`; these are coarse excursion checks, not precision metrology or peak acceleration measurements. Full time histories remain in `.state-flow/benchmark.json` on this workstation. A compact captured result is in [validation-summary.json](validation-summary.json).

A separate disarmed known-displacement test produced about 20 integrated counts per 0.10 m displacement at about 1.04 m range, consistent with the driver's scale of 200 counts/radian. That test also established the image-axis mapping; this firmware projects its MT X channel toward craft left despite naming it rightward in a comment.

Earlier tests exposed missing sensor feature flags, the X-axis convention, and duplicate camera render callbacks. The final profile enables both sensor scheduler features and the bridge rejects duplicate/near-duplicate timestamps. The last benchmark used the updated feature profile and duplicate filtering. The UI additionally requires FC-processed ToF data and shows flow quality rather than GPS-derived speed.

The hover statistics describe a settled interval. Takeoff/hold transition still shows vertical settling and height loss before the altitude loop converges; this is not an absolute-altitude accuracy claim. No wind, terrain steps, dim lighting, real MTF-02 timing, F405 hardware, actual airframe calibration or hardware-in-the-loop validation was covered. This is a working software sensor/control path for further sim-to-real experiments, not a real-flight qualification.

Run instructions and remaining model limitations: [README.md](README.md).
