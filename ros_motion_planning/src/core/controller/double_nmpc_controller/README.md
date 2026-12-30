# Double NMPC local controller

`double_nmpc_controller/DoubleNMPCController` is a new `move_base` local-planner plugin.
It leaves the existing APF controller and the physical wheelbase compensation unchanged.

The controller has two nonlinear rollout layers:

- A low-rate planner layer refreshes a long look-ahead reference every `0.48 s`.
- A high-rate tracking layer searches safe velocity/angular-rate rollouts every `0.16 s`.

Tracking position error, heading error, and tracking-layer correction form an EWMA risk.
The risk changes only the obstacle-clearance margin. In `double_nmpc_high_speed.yaml`,
`dynamic_speed_and_margin` enables heading-based speed scaling and risk-based padding.
Set only `constraint_tightening_m` (d) to change the terminal size. Initialization
computes alpha = d / 2.6142036 from the rounded MATLAB V5 matrix and publishes it
once on the latched `~/terminal_alpha` topic. Online padding never changes alpha.
The ROS footprint padding starts at d, with no separate MATLAB fixedSafe offset.
Dynamic mode allows up to 0.04 m extra padding. With dynamics disabled, padding
stays at d and the heading speed multiplier stays at 1. Curvature, braking, wheel
limits and collision checks remain active. Reload YAML and restart move_base
after edits. This scale alone does not enforce terminal membership.

The plugin publishes `~/tracking_risk`, `~/tracking_margin`,
`~/dynamic_safe_margin`, and `~/predicted_min_clearance`. Tracking margin is
`1 - tracking_risk`, using the final rate-limited and clamped risk in [0, 1].
The dynamic safety boundary is the applied footprint padding in meters and is
published on `~/dynamic_safe_margin`. The `~/predicted_min_clearance` topic reports
the minimum obstacle clearance along the current short-layer predicted rollout.
The `~/footprint_clearance` topic reports the minimum Euclidean gap from the
unpadded robot footprint at its current pose to occupied cells in the local
costmap. It reports zero on contact and NaN when no occupied cell is available.

To test it, change the local planner in a dedicated launch file—not the existing debug
entrypoint—and load the supplied parameters:

```xml
<param name="base_local_planner" value="double_nmpc_controller/DoubleNMPCController"/>
<rosparam command="load"
          file="$(find double_nmpc_controller)/config/double_nmpc_high_speed.yaml"
          ns="DoubleNMPCController"/>
```

The supplied configuration starts at `0.40 m/s`, but it must first be validated with the
robot lifted and then in an open, obstacle-free area. Do not change the calibrated
`serial_bridge.py` (`0.45 m`) or `encoder_odom.py` (`0.8 m`) wheelbase values.
