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

The details (why `gps_topic` is a topic nobody publishes, the `set_initial_pose` call) are in
`src/lightnav_localization/README.md`, section "室内（GNSS 無し）".

## Registering waypoints with the pad (`gamepad-waypoints`, Issue #109)

The `gamepad-waypoints` service of compose runs `lightnav_mission gamepad_waypoints`: **RB (button 5) registers the current pose as a waypoint and LB
(button 4) undoes the last one.** It reads `/joy`, `/lightnav/localization/odom` and `/lightnav/localization/status`, publishes only a Path and `/diagnostics`, and
never touches `/cmd_vel` or a mission goal. It is a separate service so that restarting `nav` does not make a new file. Details of the node: `src/lightnav_mission/README.md`.

```
docker compose up -d gamepad-waypoints      # a new ./data/waypoints/gamepad_<UTC date and time>.yaml (0 points until the first RB)
docker compose logs -f gamepad-waypoints    # registered / undone / why not registered
docker compose stop gamepad-waypoints       # SIGINT. Each press is already saved, so nothing is lost
```

- It needs `/joy` (the drivers container) and `/lightnav/localization/odom` plus `/lightnav/localization/status` (the `localization` service), so start those first.
  It does **not** need `nav` (the pose adapter, safety gate): it reads the localization odometry directly, because the pose adapter drops `/lightnav/pose` once the position variance exceeds its limit (about 100 m of GNSS-less mapping).
  So a mapping run needs only `localization` (mode mapping) and the drivers; do not start `nav` just for this.
  It registers in `TRACKING`, `ODOM_ONLY` (also while mapping) and `GPS_ONLY`, never in `LOST`, `INPUT_STALE` or `INITIALIZING`; change this with the `allowed_states` parameter.
- Look at the result in the viewer's "status" tab (`/diagnostics`, `gamepad_waypoints: recorder`) or in the log: the pad does not vibrate, so outdoors you can press RB without noticing that it was rejected.
- Mapping, then waypoints: register while driving the mapping run, or run `trajectory_to_waypoints` on its `trajectory.csv`.
  **Points registered during mapping are online estimates, before the map is optimized (batch optimization, loop closure), so they drift from the saved map on a long run.** After `save_map`, pass them through
  `ros2 run lightnav_mission refine_waypoints <gamepad_...yaml> /data/map/trajectory.csv --output waypoints.yaml` (inside the container, e.g. `docker compose exec`). Points with a correction over `--max-correction-m` (2.0 m)
  get `flagged: large_correction` and points outside the trajectory get `flagged: no_trajectory` (exit code 2): check them on the map, delete or re-register them before use. Points registered in `TRACKING` are already in map coordinates.
  Each point also records `position_std_m`; a large value means the pose had drifted (no GNSS, no map match).
- **After a restart (the container fell, or it was restarted by mistake), go back to the previous file:** put `LIGHTNAV_GAMEPAD_RESUME_FILE=/data/waypoints/gamepad_<...>.yaml` in `.env` and
  `docker compose up -d gamepad-waypoints`; the points of that file are read and new ones are appended. Delete the line afterwards, or the next start appends to the same file.
  Without it a restart makes a new file; join two files by hand (the `waypoints:` lists, the earlier run first). `./data/waypoints/*.tmp` may remain after a kill and can be deleted.
- Do not start it twice (the same `/joy` registers in both). Two nodes make `/diagnostics` WARN (`other_nodes`).
- An override that replaces the DDS profile (e.g. `config/field/x13-20261130/compose.override.yaml`, which mounts `fastdds_udp_only.xml` on `nav` and `localization`) must mount the same file on
  `gamepad-waypoints`; otherwise the service uses the default profile and may not see the topics. That field record was not changed by this PR (it records the 2026-11-30 state).
- Undoing after `send_waypoints` does not change the running mission: it keeps the points it was sent.
- Before the first use on a robot, check the button numbers: `ros2 topic echo /joy` in any lightnav container (or the drivers container), press RB and LB, and see that `buttons[5]` and `buttons[4]` change.
  Other pads number buttons differently (the node refuses to start with 0, 6 or 7, which drivers uses).
