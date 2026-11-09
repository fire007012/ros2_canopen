# Standalone timed CSP trajectories

`target` is an instantaneous setpoint interface. CSP forwards the last setpoint;
it does not reconstruct motion from irregular client RPCs. Repeating a position
and then jumping to the next one produces a hold/catch-up sequence at the drive.
Use a time-parameterized trajectory for planned motion.

Rebuild `canopen_interfaces`, the driver, and dependent hardware/controller
packages together. Do not mix driver-header versions in binary overlays.

For standalone tests, explicitly enable the optional `~/position_trajectory`
service (`canopen_interfaces/srv/COPositionTrajectory`) in the device's bus YAML:

```yaml
managed_by_ros2_control: false
enable_position_trajectory: true
trajectory_max_velocity: 1.0       # rad/s, peak of each planned segment
trajectory_max_acceleration: 1.5   # rad/s^2, peak of each planned segment
```

The caller must explicitly initialize and select CSP (8), with healthy feedback
and a stationary motor. An empty request queries the current command-session
epoch without moving. Submit that epoch with matching `positions` (radians) and
`times_from_start` (seconds). A round trip has three knots: current position at
0, destination at T, and current position at 2T. The first position must match
feedback within 0.01 rad. The server accepts 2..128 knots, strictly increasing
times (segments at least 0.1 s), and a maximum total duration of 30 s.

Every segment is a quintic rest-to-rest move, `s(u)=10u^3-15u^4+6u^5`. Peak
velocity is `1.875*abs(delta)/T`, and peak acceleration is
`(10/sqrt(3))*abs(delta)/T^2`. The server rejects violations of configured limits,
nonfinite values, unrepresentable device positions and stale session epochs.
Device/physical travel limits must still be configured correctly.

The motor writer samples the complete plan with a steady clock immediately
before its existing write. Client scheduling and service latency do not set the
per-point cadence. There are no automatic mode changes, enables, or resumptions.
While a plan is active, replacement plans and scalar `target` commands are
rejected. `halt`/`disable`, session changes, feedback loss, and deactivation retire
the plan. A writer gap greater than 100 ms or a reversed clock cancels the plan
and requests halt through the existing exception path. Completion holds the
last position; the caller explicitly stops/disables as required.

Acceptance means the server owns that finite plan: it continues if the submitting
client stops sending, and may run for the accepted duration if the client exits.
This is not a streaming-command deadman switch. OS scheduling, SYNC timing,
physical vibration, and servo tuning remain separate validation concerns. This
implementation uses the existing driver writer cadence, not a hard real-time or
SYNC-locked executor. Do not use low-rate ROS polling to claim motor-loop timing
or high-frequency vibration accuracy.

For this workspace's attended bare-motor check, load the built ROS environment,
start the correctly scaled single-axis master, then run:

```sh
python3 tools/test_canopen_csp.py --device ph17_motor --degrees 90 --duration 3 --output /tmp/csp-result.json
```

The helper defaults to driver execution. Its `--execution stream` option retains
the previous absolute-deadline streaming diagnostic for comparisons.

The endpoint defaults off and rejects `managed_by_ros2_control: true`. For the
vehicle, retain the existing JointTrajectoryController path: it generates
per-cycle targets in controller_manager and applies the project's group/session
checks. Do not enable a second trajectory owner in the driver. Standalone PH17
results do not certify vehicle timing, PH14 motion, or servo-loop stability.
