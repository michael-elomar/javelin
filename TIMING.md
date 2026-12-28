# Running Javelin

The default run uses real time until SIGINT or SIGTERM. Each run replaces
`~/log.bin`. Use a separate HOME and separate FIFO paths for parallel runs.

```sh
javelin --duration 10
javelin --mode free --duration 10
javelin --mode lockstep --imu /tmp/imu0 --actuator /tmp/actuator0
```

All modes integrate at 1 kHz and sample the default IMU every fifth tick.
Duration is in simulated seconds, rounded up to a whole tick. In C++,
`World::spin(ts)` takes an absolute simulation end time, so repeated calls can
advance a run in stages. `World::step()` advances one tick without polling I/O.

- **realtime** uses a monotonic clock. A late wakeup runs up to eight steps
  before polling Neutron again. Backlog carries forward. A newly received
  wrench may affect catch-up steps because commands have no timestamps.
- **free** runs as fast as physics and logging permit. Use a duration limit
  because the default model generates about 907 kB per simulated second.
- **lockstep** requires one IMU and actuator FIFO pair. The initial wrench is
  zero. Read one 32-byte IMU packet and send one 24-byte wrench to advance
  to the next sample. The simulator waits indefinitely for a valid command
  unless interrupted. A bounded run exits at its final tick without waiting
  for another reply. Use one controller with no unsolicited commands.
  The protocol has no sequence IDs, so a queued command counts as a reply.

Both FIFOs use native-endian float32 values. IMU packets contain simulation
seconds, acceleration XYZ, angular velocity XYZ and temperature. Wrenches
contain body-frame force XYZ and torque XYZ. In real-time and free-running
modes the latest command persists, and a full IMU pipe drops samples.

Each model logs the state at the start of the step, starting at zero
microseconds. The IMU samples the state at the end of the step, starting at
0.005 seconds. The binary log layout is unchanged. The background writer
flushes batches around 64 KiB or 50 ms and drains on shutdown. If pending
data reaches 1 MiB, simulation waits for the writer.

RTF is simulated time divided by elapsed wall time over the run, excluding
the final log flush. Maximum step time includes sensor and telemetry work.
Real-time mode also reports maximum start lateness and counts steps that
started at least one full period late. These measurements do not guarantee
hard real-time execution.
