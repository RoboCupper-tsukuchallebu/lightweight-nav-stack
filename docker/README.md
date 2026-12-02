# docker

Docker image, compose and parameters of the nav-stack on the robot PC. The build and the test of the image are in CLAUDE.md ("Docker").

## Fast DDS shared memory

All ROS containers across the robot's Compose projects use `ipc: host`, `pid: host`, and the same uid and gid
(`TSUKUCHALLE_UID` / `TSUKUCHALLE_GID`, 1000 on the robot). With different IPC namespaces, discovery can succeed while
data silently fails to arrive. Sharing PID and uid is also part of the operating configuration decided in
[drivers #33](https://github.com/RoboCupper-tsukuchallebu/tsukuchalle_drivers/issues/33); the PID mismatch itself was
not confirmed as the cause. The existing SHM and loopback UDP profile stays in use without Data Sharing.

Do not remove anything from `/dev/shm` while ROS is running. After stopping all ROS containers, use the cleanup script
being added to drivers in its separate PR: `ros2/tools/dds_shm_clean.sh` ([drivers #33](https://github.com/RoboCupper-tsukuchallebu/tsukuchalle_drivers/issues/33),
[PR #34](https://github.com/RoboCupper-tsukuchallebu/tsukuchalle_drivers/pull/34)); it is not yet in develop. The robot has
multiple Compose projects, so the script checks `docker ps`, image names and Compose project labels for running containers
before invoking `fastdds shm clean`. It conservatively refuses cleanup if any Compose container is running. Stop ROS
processes outside containers too, and do not start ROS during cleanup.

## Outdoors (user decision 2026-11-30)

`config/robot.yaml` is the setting used for the outdoor mapping and the waypoint runs on 2026-11-30 (X13).

- GNSS: `gps_topic: /gnss/merged`, which the `gnss_merge` service publishes from `config/gnss_merge_relay.py`: RTK
  (`/rtk/fix_all`, Float/Fix) while it arrives, the receiver's single point (`/fix_all`) when no Float/Fix came for 3 s.
  `docker compose up -d localization` starts it too (`depends_on`); alone: `docker compose up -d gnss_merge`
  (`restart: unless-stopped`; it publishes no `/cmd_vel`). Without it nothing publishes `/gnss/merged`: there is no
  GNSS, and mapping waits for an origin.
  Weights `gps_std_m_by_status: [15.0, 1.0, 0.3]` (single very weak), GNSS height ignored.
- Obstacle memory: `memory_frame: map`, `memory_max_age_s: 5`, `blind_radius_m: 0`, `memory_max_range_m: 0.1`.
  The last one turns the memory practically off: cells in the blind spot (about 1.1 m around the body) were never
  cleared and the robot spun in place (STUCK).
- `config/localization_outdoor_nognss.yaml` is the `localization_node` section of `robot.yaml` of 2026-11-30 without
  GNSS, for localizing on a map whose GNSS fit is poor:
  `LIGHTNAV_LOCALIZATION_PARAMS=/config/localization_outdoor_nognss.yaml docker compose up -d localization`, then
  `set_initial_pose` with x, y, **z** and yaw of the start pose on the map (with z 0 the yaw match found no inliers).
  It is not exactly `robot.yaml` minus GNSS: it has `gps_gate_mahalanobis: 10.0` (it also has
  `wheel_yaw_slip_threshold_rad: 0.05`, user decision 2026-12-02, which the X13 file of 2026-11-30 did not);
  `test_localization_outdoor_nognss_params.py` pins the differences.
  Change a value of `robot.yaml` in both files. `deploy.sh` compares only `config/robot.yaml` of the robot.

## Indoors, without GNSS (Issue #43 section 12)

`config/localization_indoor.yaml` is the params file of `localization_node` for a room: it listens to no GNSS topic, so
mapping starts at the vehicle pose and the map has no GNSS origin. The node code is the same as outdoors; the params file
is selected with an environment variable of compose.

1. Put `LIGHTNAV_LOCALIZATION_PARAMS=/config/localization_indoor.yaml` in `.env` next to `compose.yaml`. The `localization`
   service of compose reads it as `params_file:=${LIGHTNAV_LOCALIZATION_PARAMS:-/config/robot.yaml}`; without the variable it
   uses `robot.yaml` (outdoors). `compose.yaml` mounts `./config/localization_indoor.yaml` at `/config/localization_indoor.yaml`; `scripts/deploy.sh` puts `config/` on the robot PC.
2. Put the vehicle on the floor mark (a taped cross, the front of the vehicle marked) and start mapping. **Stay still until
   `state` leaves `INITIALIZING`** (3 s after activation). The mark is the origin of the map and the front of the vehicle at
   that moment is +x. Then **drive straight ahead** and drive the course with the pad. Call `save_map` before stopping.
3. Start localization with the same params file, put the vehicle on the mark in the same direction, and call
   `set_initial_pose` with (0, 0, 0) and yaw 0 (`covariance[35]` stays 0). Check that `state` becomes `TRACKING`.
4. Drive, come back to the mark and record the difference of `/lightnav/pose` from (0, 0, 0).

Loop closure is on indoors too (`loop_closure_enabled: true`, user decision 2026-12-02): `save_map` closes loops; the
`loop_closure_min_path_gap_m` is 10 m indoors (a room lap is about 25-30 m; the code default 50 m, kept in
`robot.yaml`, is never reached in a room); the other loop keys are the code defaults.

The details (why `gps_topic` is a topic nobody publishes, the `set_initial_pose` call) are in
`src/lightnav_localization/README.md`, section "室内（GNSS 無し）".
