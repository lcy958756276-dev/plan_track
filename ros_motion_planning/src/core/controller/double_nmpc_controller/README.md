# Double NMPC local controller

`double_nmpc_controller/DoubleNMPCController` is a new `move_base` local-planner plugin.
It leaves the existing APF controller and the physical wheelbase compensation unchanged.

### Three-step tracking

The long planner refreshes every 0.10 s by default. It checks six 0.48 s
motion stages and a three-stage brake tail. Before handoff, if the requested
jump cannot be tracked, the planner tries a rate-limited reference and repeats
the long-plan collision and brake checks. Look for `[TMPC_HANDOFF]` in the log.

The tracker runs at the command frequency (20 Hz by default). It optimizes
three pairs of linear and angular commands with a bounded coordinate search
over 3 x 0.16 s. Only the first pair is issued. Its rate limits use the actual
command period. The other two pairs use the prediction interval. The terminal
reference is sampled at the plan age plus 0.48 s. Both nominal trajectories
use the V5 midpoint model with linear and angular time constants 0.70 s and
0.62 s. These constants come from the MATLAB nominal model and require
hardware validation. The long planner retains its kinematic safety rollout.

The solver minimizes tracking cost subject to the terminal condition
`eta = e' P e / alpha^2 <= 1` with the MATLAB acceptance tolerance of 0.008.
It checks the predicted sequence against the costmap and retains the original
held-first-command collision check. An unsuccessful solve returns false with
a zero twist and requests a fresh plan. The separate goal-capture mode within
`terminal_approach_distance` retains its own safety checks. A finite search
can miss a feasible sequence. Acceptance describes the nominal prediction,
without a guarantee of actual vehicle convergence.

- `[TMPC_ACCEPT]` reports the selected sequence and eta periodically.
- `[NMPC_TERMINAL_EXIT]` marks the start of a terminal rejection episode.
- `[TMPC_REJECT]` reports an unsuccessful solve or missing valid reference.

### Feedback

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
after edits.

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
