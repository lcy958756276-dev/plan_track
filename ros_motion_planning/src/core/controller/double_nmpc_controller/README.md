# Double NMPC local controller

`double_nmpc_controller/DoubleNMPCController` is a new `move_base` local-planner plugin.
It leaves the existing APF controller and the physical wheelbase compensation unchanged.

### Building and checking the two NLP solvers

On the Ubuntu ROS target, install the NLopt C library and rebuild from the
`ros_motion_planning` catkin workspace after sourcing ROS.

```bash
sudo apt-get install libnlopt-dev
catkin_make --force-cmake --pkg double_nmpc_controller
source devel/setup.bash
```

Both layers use NLopt COBYLA. Check `[NMPC_SOLVER]` at startup. The default
long problem has 12 variables and the short problem has 6. The per-call
limits are 100 evaluations and 12 ms for planning or 5 ms for tracking.
A cycle can include retries and costmap checks. These limits do not guarantee
a 50 ms cycle. Measure timing on the target. Status 5 and 6 indicate evaluation
and time limits respectively. Only a checked feasible iterate may be used
after either limit or roundoff termination. Hard solver errors reject the plan.

The planner refreshes every 0.10 s. It optimizes six independent pairs of
linear and angular commands, with a duration of 0.48 s each. Inputs are
projected onto the drive limits. A three-stage braking tail starts from the
last optimized command. The collision constraint checks both the kinematic
and nominal lag trajectories. A conservative retry solves the entire horizon
again. See `[NMPC_LONG_SPEED]` for status and `[RMPC_STAGE]` at debug level
for each motion input.

The tracker runs at the command frequency (20 Hz by default). It optimizes
three pairs of linear and angular commands with a terminal inequality
over 3 x 0.16 s. Only the first pair is issued. Its rate limits use the actual
command period. The other two pairs use the prediction interval. The terminal
reference is sampled at the plan age plus 0.48 s. Both nominal trajectories
use the V5 midpoint model with linear and angular time constants 0.70 s and
0.62 s. These constants come from the MATLAB nominal model and require
hardware validation. The long planner retains its kinematic safety rollout.

The cost penalizes first-command deviation from the reachable nominal input.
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
