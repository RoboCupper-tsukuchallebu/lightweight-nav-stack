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
[PR #28](https://github.com/RoboCupper-tsukuchallebu/tsukuchalle_viewer/pull/28); its service manager writes the file on the host, creating it
with the owner and mode of `robot.yaml` when it is missing, and keeps `robot.local.yaml.bak-*` copies next to it). `docker/config/robot.yaml`
stays the committed baseline, and a change of the baseline goes through a PR.

- Form (the one the viewer writes): `<node name>:` / `  ros__parameters:` / `    <name>: <value>`. Decimals carry a decimal point
  (`0.30`, not `0`): the nodes refuse an integer for a double parameter. Example:

  ```yaml
  controller_node:
    ros__parameters:
      v_max: 0.30
  obstacle_monitor:
    ros__parameters:
      stop_zone_x_m: 0.40
  ```

- **Only these nodes may appear: `obstacle_monitor`, `controller_node`, `lightnav_mission` (the viewer's allow list, for `nav`) and
  `localization_node` (for `localization`), the same list in both launches** (decision pending the user's confirmation): one file
  serves both launches, and a node ignores the sections of the others. `safety_gate_node` (its ceilings `v_max_ceiling` /
  `w_max_ceiling` stay in `robot.yaml`), `pose_adapter_node`, `planner_node`, wildcards such as `/**`, namespaced names and any other
  node stop the launch with the file and the node named.
  Each node needs a non-empty `ros__parameters` mapping; a value is a finite scalar or a non-empty array of one type. A **string** that
  rcl could read as a bool or a number (`y`, `n`, `yes`, `no`, `on`, `off`, `true`, `false`, anything `float()` or `int(..., 0)`
  reads: `inf`, `nan`, `Infinity`, `1e3`, `0x10`) is refused even when quoted: PyYAML and rcl disagree about such plain scalars.
  Write real bools as `true` / `false` and numbers as numbers. Anything else (broken YAML, not UTF-8, unreadable, wrong shape) also
  stops the launch with the file in the message: nothing is started with half of the values. `nav` not starting is the safe side.
- `nav` (`robot.launch.py`) and `localization` (`localization.launch.py`) read it **after** `robot.yaml`, so its values win. For
  `localization` it is read after whichever `params_file` is selected (`LIGHTNAV_LOCALIZATION_PARAMS` too: with
  `localization_indoor.yaml` selected, a `localization_node` value of this file still wins over the indoor file, e.g. `gps_topic`;
  the viewer's allow list has no `localization_node` today), but `mode`, `map_file` and `map_yaml` of the launch arguments win over it.
  Launch arguments: `robot_local_config` / `local_params_file` (default `/config/robot.local.yaml`).
- The launch reads the file **once**, checks it, and gives every node a copy of those bytes (a temporary file), so a write or a rename by
  the viewer while the nodes start cannot give different nodes different versions. At INFO it logs the sha256 and the
  `node.parameter` names of what it applied (`docker compose logs nav | grep sha256`).
- It is optional. No file, an empty file and a file with only comments (what the viewer creates first) start exactly as before.
- The file must be readable by the container's uid (`TSUKUCHALLE_UID`): same owner or mode as `robot.yaml`.
- Parameters are read at start: restart `nav` / `localization` after the viewer wrote it.
- `compose.yaml` mounts the whole `./config` directory read-only at `/config` (the containers never write it). A single-file mount
  would make Docker create a directory when the file does not exist yet, and would keep the old inode when the file is replaced.
- `scripts/deploy.sh` never sends, deletes or compares `robot.local.yaml`; at the end it prints how many parameter lines the file on
  the robot holds (indented `key:` lines, so nested keys count too; it does not check the YAML). `.gitignore` keeps it out of the repository.
- To make a site value the new baseline, put it into `docker/config/robot.yaml` through a PR and remove it from `robot.local.yaml`.

### Order of the merges, and until the viewer side is in

Merge lightweight-nav-stack [#126](https://github.com/RoboCupper-tsukuchallebu/lightweight-nav-stack/pull/126) (this reading side)
**before** tsukuchalle_viewer PR #28 (the writing side; from head `44ee7d7` it writes `robot.local.yaml`, never `robot.yaml`, and creates it
when it is missing, in the form and for the nodes above). Before #28 is in, there is no screen to write the file: it may be written by
hand on the robot PC in the form above (only the nodes above, decimals with a decimal point), then restart `nav`. A nav-stack
without this PR ignores the file, so the viewer's saved values have no effect there.

## Starting `nav`: the lifecycle nodes become active by themselves

`docker compose up -d nav` starts `robot.launch.py`, which starts the lifecycle nodes and `lifecycle_supervisor`. The
supervisor reads each node's state with `get_state` and sends `configure` and `activate` as needed (the order is the one of
`NAV_NODES`, `safety_gate_node` last), so a missed `transition_event` can no longer leave a node `inactive` (Issue #82; the
launch used to wait for that message). Details and parameters: `src/lightnav_bringup/README.md`.

After the start, in `docker compose logs nav`:

- OK: `lightnav_lifecycle_supervisor: all N nodes are active` (N is 6, or 5 with `LIGHTNAV_SAFETY_GATE=false`) and the
  supervisor process finishes cleanly (exit code 0).
- Failure: an `ERROR` line `<node>: not active after N attempts, last: <state>` and `nodes not active: ...`, and the
  supervisor dies with exit code 1. The other nodes keep running, and the launch is not stopped. Check the node with
  `docker compose exec nav bash -lc 'ros2 lifecycle get /<node>'`; finish it by hand with `ros2 lifecycle set /<node> configure`
  and `activate`, or restart `nav`.
- The supervisor runs once and does not watch: a node stopped afterwards (`ros2 lifecycle set /safety_gate_node deactivate`) stays
  `inactive` until someone activates it or `nav` restarts (the old launch activated it again).
- `safety_gate_node` is activated even when a node before it failed (it then sends Twist 0 because its inputs are stale), so
  do not read "the gate is active" as "the stack is up": look for the `all N nodes are active` line.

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
