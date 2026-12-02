# lightnav_controller

`controller_node` (lifecycle) turns the accepted path, `/lightnav/pose`, `/lightnav/obstacle_status` and `/lightnav/local_grid` into `/lightnav/cmd_vel_raw` (`VelocityCommand`) and `/lightnav/follow_status` at 20 Hz while active.

- Follow layer (pure pursuit, priority 2), avoid layer (candidate arcs, priority 1) and `arbitrate` are pure C++ in `lightnav_controller_core`.
- Avoid layer: 15 arcs (`arc_candidate_count`) at `v_avoid`, rejected on an occupied cell or when any sample along the arc is farther than `max_path_deviation_m` from the path (`arc_length_m` defaults to 2.0), lowest score wins. While the stop zone is occupied or `ObstacleStatus` is stale it holds still (`BLOCKED` / `OBSTACLE_STALE`); with no feasible arc it also waits (`BLOCKED`), then reports `STUCK` / `is_stuck` after `stuck_timeout_s`.
- Grid older than `grid_timeout_s` (or never received) means the avoid layer does not assert; safety_gate stops the robot because `ObstacleStatus` goes stale at the same time.
- Near the path end the layer slows with `k_end` and hands over to the follow layer (`AT_PATH_END`) unless the end point is occupied (then BLOCKED, STUCK).
- Grid contract (frame `grid_frame`, unrotated finite origin, otherwise treated as missing): `nav_msgs/OccupancyGrid` in the frame named by the `grid_frame` parameter (default `base_link`), occupied when `data >= 50`; cells outside the grid count as free. A grid with any other `frame_id` is treated as missing, so the avoid layer never acts. `grid_frame` must be the same as `base_frame` of `obstacle_monitor`, which stamps the grid: `docker/config/robot.yaml` sets both to `base_footprint` (the TF comes from the description container), and `lightnav_bringup/test/test_robot_config_frames.py` fails when they differ. Configuration fails when `grid_frame` is empty.

Measured (macOS arm64, default build type, gtest `CycleWithFifteenArcsOnEightyByEightyGridIsFast`): one avoid cycle with 15 arcs on an 80x80 grid takes about 0.014 ms (budget 2 ms; CI threshold 10 ms). Follow + arbitrate on a 200 m path takes about 0.0003 ms.

`max_path_deviation_m` has no usable default: each course YAML must specify a finite,
positive value. Configuration fails when it is missing, non-finite, or non-positive.
For example, in a course YAML:

```yaml
controller_node:
  ros__parameters:
    arc_length_m: 2.0
    max_path_deviation_m: 2.5
```

Choose the deviation limit for the course width and specify it in the course YAML.
A small deviation limit (1.5 m in the test) causes a safe stop / `STUCK` for an
obstacle in the path center. No difference between 1.0 m and 2.0 m arc lengths
has been confirmed in this test scenario.
The closed-loop tests use a 0.5 m radius obstacle with 0.5 m inflation, a 2.0 m arc,
and a 2.5 m deviation limit; a centered obstacle with a 1.5 m limit must stop safely.

Runtime parameters are applied between control cycles without resetting the held path or avoidance state. Changes are not saved to YAML and are lost on restart. Configure now rejects configurations violating `v_min <= v_slow <= v_max` or `avoid_trigger_m < avoid_release_m`.

| Class | Parameters |
|---|---|
| Tuning (both directions) | `lookahead_m`, `search_window_m`, `v_max`, `v_slow`, `w_max`, `w_rotate`, `v_avoid`, `k_end`, `goal_tolerance_m`, `rotate_in_place_heading_threshold_rad`, `w_path`, `w_heading`, `w_smooth`, `arc_candidate_count`, `stuck_timeout_s` |
| Safety (at most startup value) | `v_min`, `max_path_deviation_m`, `pose_timeout_s`, `obstacle_status_timeout_s`, `grid_timeout_s`, `arc_step_m`, `rejoin_distance_m` |
| Safety (at least startup value) | `avoid_trigger_m`, `avoid_release_m`, `arc_length_m`, `avoid_release_hold_s` |
| Read-only after construction | `grid_frame`, `control_hz`, `arc_markers_rate_hz`, `clear_memory_on_stuck`, `clear_memory_min_interval_s`, `clear_memory_service`, `clear_memory_hold_s`, `arc_second_segment_enabled`, `arc_second_segment_length_m`, `use_sim_time` |

All numeric values must be finite and positive; `arc_candidate_count` must be a positive integer. Safety values require a finite startup baseline and may return to that baseline. Set related parameters in an order that preserves the constraints: the `set_parameters` service validates each value separately.

In-place rotation starts when heading error exceeds `rotate_in_place_heading_threshold_rad` (default 1.2 rad), and ends below 80% of that threshold. After `stuck_timeout_s` in BLOCKED, STUCK persists for `stuck_rotate_after_s` (default 2.0 s) before rotation; each cycle re-evaluates arcs. Direction alternates between recovery episodes. `w_rotate` bounds angular speed; the safety gate and drive enable remain authoritative. `FollowStatus` reports the selected layer, STUCK state and commanded linear and angular speeds.

The user decision in Issue #1 (2026-11-09) permits rotation without checking the footprint, obstacles or stop zone and without an angle or attempt limit. People or objects beside or behind the robot can be struck; a person must be ready to use emergency stop. Stale pose or obstacle status still stops the controller.
The existing safety gate still stops all commands when its forward stop zone is occupied. Its acceleration limits can leave a temporary forward output while transitioning from driving to an in-place rotation command.

Avoidance takes priority over heading alignment, including during STUCK rotation. If the stop zone is occupied, the unchanged safety gate stops even an in-place rotation; recovery can therefore remain blocked until the zone clears. A change to that gate requires user confirmation.

### Clearing the obstacle memory on STUCK

User decision 2026-11-30 (Issue #79): when the controller reports STUCK it calls `~/clear_memory` (`std_srvs/Trigger`) of `obstacle_monitor`, so cells that only the memory still holds (for example after an in-place rotation shifted them) stop blocking the path. obstacle_monitor then reports `obstacle_memory_reset` (input stale) for `memory_reset_report_s` (default 2 s): the safety gate and the controller stop (`OBSTACLE_STALE`) and decide again on fresh frames.

| Parameter | Default | Meaning |
|---|---|---|
| `clear_memory_on_stuck` | `true` | Call the service when STUCK. `false` disables the call |
| `clear_memory_min_interval_s` | 30.0 | Minimum time between two calls (s, steady clock). Finite and positive |
| `clear_memory_service` | `/obstacle_monitor/clear_memory` | Service name. Must not be empty |
| `clear_memory_hold_s` | 3.0 | How long the avoid layer keeps its waiting start after a call (s). Longer than obstacle_monitor `memory_reset_report_s` (2.0) plus the time the grid needs to come back. Finite and positive |

- At most one call per STUCK episode (an unbroken run of STUCK cycles) and at least `clear_memory_min_interval_s` between calls. A new episode inside the interval waits and calls once the interval has passed, if it is still STUCK. The stale report after a clear ends the episode, so a robot that is STUCK again after it calls again at most every `clear_memory_min_interval_s`.
- If the service is not available, a warning is logged (throttled) and the call is retried on later cycles of the same episode.
- Each call is logged as a warning (`STUCK: requesting obstacle memory clear`), and the response as info (success) or warning (failure). `FollowStatus` has no field for it (adding one changes the message contract of Issue #1).
- The clear does not delay STUCK or its rotation (user decision 2026-11-30). The stale report stops the robot (`OBSTACLE_STALE`) and the grid is missing for a while, which normally restarts the wait of the avoid layer. After a call the avoid layer keeps the waiting start for `clear_memory_hold_s`: if the path is still blocked when the inputs return, the wait resumes from the original start with the same rotation direction. With the defaults: BLOCKED at 0 s, STUCK and the call at 10 s, stale until about 12 s, rotation at about 12 s as without the call. If `memory_reset_report_s` is longer than `stuck_rotate_after_s`, the rotation starts when the stale report ends (the safety gate stops every command while ObstacleStatus is stale). If the clear freed the path, the robot moves on and a later block is a new wait. `is_stuck` is false during the stale report.
- Risk: the clear also forgets real obstacles that only the memory holds, such as a low object within the LiDAR minimum range in front of the robot. After the stale period the robot can drive towards it. Set `clear_memory_on_stuck: false` where that is not acceptable.

### Two-segment candidates (off by default)

In a cluttered room every single-curvature arc of length `arc_length_m` (0.8 m on the X13) can hit something, so the layer reports `BLOCKED` and then `STUCK`. With `arc_second_segment_enabled: true` (default `false`, read-only after construction, so the behavior stays the same as before unless it is set in the course YAML) the layer also builds, for every curved single arc, two compound candidates:

- first segment: the same curvature for `arc_length_m - arc_second_segment_length_m`;
- second segment of `arc_second_segment_length_m` (default 0.4 m, must satisfy `0 < length < arc_length_m`, otherwise configure fails): straight, or the opposite curvature.

The total length stays `arc_length_m`. A prefix of a single arc is blocked whenever the whole arc is, so a compound candidate that kept the full first arc could never pass where the single arc cannot; splitting the budget is what makes new space reachable. Occupancy and the `max_path_deviation_m` check use the same rule on every sample of every candidate. The score uses `w_path`, `w_heading` and `w_smooth` at the end point and end heading of the compound candidate (the `w_smooth` term uses the first curvature).

Selection: the best feasible single arc still wins. Compound candidates are used only when no single arc is feasible (lowest score among them). The command is always the first-segment curvature at `v_avoid` (no reverse driving); the next cycle re-evaluates from the new pose, so the second segment is never executed as a plan. The safety gate and stop zone behavior do not change. This is a collision-avoidance change; the user decision on 2026-12-02 ("C is fine") is recorded in the PR.

Cost: with 15 single arcs the layer evaluates up to 15 + 2 x 14 = 43 candidates. Each candidate takes `arc_length_m / arc_step_m` samples (8 at 0.8 m / 0.1 m; 20 at 2.0 m), and a sample costs one grid lookup plus a path distance over the bounded window. That is about 2.9 times the single-arc cost, i.e. a few tens of microseconds on the order measured above (budget 2 ms at 20 Hz = 50 ms per cycle). The gtest `CycleWithSecondSegmentsOnEightyByEightyGridIsFast` measured about 0.037 ms per evaluation of all 43 candidates (0.8 m arcs, 80x80 grid, macOS arm64; CI threshold 10 ms), far below the 50 ms control period.

### Avoidance arc visualization

`/lightnav/controller/arc_candidates` publishes `visualization_msgs/MarkerArray` in `grid_frame` (on the robot, `base_footprint`). Green lines are feasible candidates, red lines are rejected candidates, and the marker namespace identifies the rejection reason (two-segment candidates, when enabled, are drawn as lines with the suffix `_two_segment` on the namespace, for example `feasible_two_segment`). The selected candidate is thicker; text shows the avoid state. Markers are cleared when avoidance is idle. Publishing requires a subscriber and is capped by the read-only `arc_markers_rate_hz` parameter (default 2.0 Hz; 0 disables it).

When the stop zone is occupied or obstacle information is stale, candidates are not evaluated, so only the state text appears without arcs.
