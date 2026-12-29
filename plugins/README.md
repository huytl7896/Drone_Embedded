mkdir build
cd build
cmake ..
make

Motor packets are read without blocking the physics thread; the newest complete packet wins. If the sender stops, motor effort and velocity PID state are reset after `max(0.1, 0.05 * connectionTimeoutMaxCount)` seconds of wall time (0.25 s with the demo setting). Sensor state continues to be sent so SITL can reconnect.
