# Lite3 leg odometry adapter

Used by the legacy RTAB-Map configuration. The current stereo entry point uses
the EKF for its motion guess. See the [RTAB-Map module](../rtabmap_robot/README.md).

## Contents

- [Inputs and outputs](#inputs-and-outputs)
- [Run and recover](#run-and-recover)

## Inputs and outputs

This node turns the validated `/lite3/leg_odom2` pose into the motion-guess TF
used by RTAB-Map:

```text
vo -> leg_odom -> base_link
```

It preserves the source timestamp, requires `/lite3/gateway/time_valid`, uses
Best Effort sensor QoS for the gateway odometry, and rejects stale, future,
non-monotonic, malformed or discontinuous samples. A discontinuity latches a
fault so a source reset cannot silently corrupt a running map.

The validated odometry topic is `/lite3/leg_odom_validated`. Its covariance is
still the source covariance and must not be used as a fused external odometry
input until it has been calibrated. RTAB-Map currently uses the TF only as a
visual registration guess.

## Run and recover

After investigating a latched fault, restart the mapping session and clear it:

```bash
ros2 service call /leg_odom_adapter/clear_fault std_srvs/srv/Trigger '{}'
```

Standalone launch:

```bash
ros2 launch lite3_leg_odom_adapter leg_odom_adapter.launch.py
```
