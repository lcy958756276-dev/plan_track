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

Both layers use NLopt COBYLA. Check `[NMPC_SOLVER]` at startup. Status 5
and 6 indicate evaluation and time limits. A checked feasible iterate may
still be accepted after either limit or roundoff termination.

### Pipeline timing

The schedule follows [Fig. 6 and Eq. (20b)](https://arxiv.org/html/2406.11506v2).
All times below are relative to activation of a new path.

- At 0 s RMPC starts a plan for 0.64 s. It must deliver by 0.48 s.
- At 0.48 s TMPC starts a solution for 0.64 s. RMPC concurrently starts
  the plan for 1.12 s. Startup holds zero until the first tracking result.
- At 0.64 s the first tracking command becomes due. Every 0.16 s TMPC
  predicts from odometry under the held command to the next scheduled
  activation and optimizes three inputs over 0.48 s. The reference ages
  at activation cycle through 0, 0.16 and 0.32 s.
- RMPC repeats every 0.48 s. Six motion stages and three certified braking
  stages span 4.32 s. After startup the previous second motion stage is
  fixed as the new first stage, leaving five free control pairs.

The 20 Hz move_base callback applies due results on the first available
tick (normally 0�C50 ms late), with no cumulative schedule drift. Workers
use map snapshots. The callback checks the sequence against live odometry
and the live map on each publication. A missed deadline, rejected solve or
unsafe output returns false with zero twist and resets the pipeline. A new
path drains old jobs before replacing path data. Check `[NMPC_PIPELINE]`
for dispatch lag, solve times, plan IDs, and tracking status.

RMPC allows 350 evaluations or 180 ms per attempt. TMPC allows 250 or
40 ms. Each may retry once within its respective deadline. These limits
reserve time for worker scheduling and validation. Verify timing on hardware.

The terminal reference is sampled at plan age plus 0.48 s. Both nominal trajectories
use the V5 midpoint model with linear and angular time constants 0.70 s and
0.62 s. These constants come from the MATLAB nominal model and require
hardware validation. RMPC checks motion and braking with this same model.
Safety samples are propagated from each stage boundary using the same
integration grid as the optimizer.

The cost penalizes first-command deviation from the reachable nominal input.
The solver minimizes tracking cost subject to the terminal condition
`eta = e' P e / alpha^2 <= 1` with the MATLAB acceptance tolerance of 0.008.
TMPC checks all three distinct inputs against the costmap and rechecks the
sequence from live odometry before publication. An unsuccessful solve returns false with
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
`dynamic_speed_and_margin` enables heading-based speed scaling and risk-based clearance.
Set only `constraint_tightening_m` (d) to change the terminal size. Initialization
computes alpha = d / 2.6142036 from the rounded MATLAB V5 matrix and publishes it
once on the latched `~/terminal_alpha` topic. Online clearance changes never changes alpha.
The minimum Euclidean gap is `constraint_tightening_m + fixed_safe_m`
(0.10 + 0.02 = 0.12 m in the supplied configuration). Only the first term
sets the terminal size. Dynamic mode permits up to 0.04 m extra clearance.
With dynamics disabled the heading speed multiplier stays at 1.
Curvature, braking, wheel
limits and collision checks remain active. Reload YAML and restart move_base
after edits.

The plugin publishes `~/tracking_risk`, `~/tracking_margin`,
`~/dynamic_safe_margin`, and `~/predicted_min_clearance`. Tracking margin is
`1 - tracking_risk`, using the final rate-limited and clamped risk in [0, 1].
The dynamic safety boundary is the required body clearance in meters and is
published on `~/dynamic_safe_margin`. The `~/predicted_min_clearance` topic reports
the minimum obstacle clearance along the current short-layer predicted rollout.
The `~/footprint_clearance` topic reports the minimum Euclidean gap from the
0.60 m by 0.30 m oriented body to lethal or unknown cell squares and
the local map boundary. Contact gives zero. The 5 m rolling map uses
0.02 m cells. Inflation costs below 254 do not enter the gap calculation.
The display filters do not affect hard collision checks.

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
