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

## Site tuning: `config/robot.local.yaml`

Values tuned on site go into `~/lightnav/config/robot.local.yaml` on the robot PC (`/config/robot.local.yaml` in the containers). They
are written from the viewer (tsukuchalle_viewer [#27](https://github.com/RoboCupper-tsukuchallebu/tsukuchalle_viewer/issues/27) /
[PR #28](https://github.com/RoboCupper-tsukuchallebu/tsukuchalle_viewer/pull/28); its service manager writes the file on the host),
not edited by hand and not changed through a PR. `docker/config/robot.yaml` stays the committed baseline.

- Same shape as `robot.yaml`: `<node name>:` / `ros__parameters:` / the parameters. The viewer writes only the parameters on its allow list.
- `nav` (`robot.launch.py`) and `localization` (`localization.launch.py`) read it **after** `robot.yaml`, so its values win. For
  `localization` it is read after whichever `params_file` is selected (`LIGHTNAV_LOCALIZATION_PARAMS` too), but `mode`, `map_file`
  and `map_yaml` of the launch arguments still win over it. Launch arguments: `robot_local_config` / `local_params_file`
  (default `/config/robot.local.yaml`).
- It is optional. No file, an empty file and a file with only comments start exactly as before. A file that is not valid YAML stops
  the launch with the path in the message (nothing is started with half of the values).
- Parameters are read at start: restart `nav` / `localization` after the viewer wrote it.
- `compose.yaml` mounts the whole `./config` directory read-only at `/config` (the containers never write it). A single-file mount
  would make Docker create a directory when the file does not exist yet, and would keep the old inode when the file is replaced.
- `scripts/deploy.sh` never sends, deletes or compares `robot.local.yaml`; at the end it prints how many parameter lines the file on
  the robot holds. `.gitignore` keeps it out of the repository.
- To make a site value the new baseline, put it into `docker/config/robot.yaml` through a PR and remove it from `robot.local.yaml`.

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
