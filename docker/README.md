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
