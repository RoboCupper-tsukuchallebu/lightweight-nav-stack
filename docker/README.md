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

## Outdoors (user decisions 2026-11-30, 2026-12-02, 2026-12-03)

`config/robot.yaml` holds the values that ran on the X13 robot from 2026-11-30 (outdoor mapping and waypoint runs) to
2026-12-03 (indoor tests of #105 / #110 / #118). The user decided on 2026-12-03 (PR #107) to take them as the default,
including the speed, stop zone and memory values below. The comments in the files say which decision a value came from.

- GNSS: `gps_topic: /gnss/merged`, which the `gnss_merge` service publishes from `config/gnss_merge_relay.py`: RTK
  (`/rtk/fix_all`, Float/Fix) while it arrives, the receiver's single point (`/fix_all`) when no Float/Fix came for 3 s.
  `docker compose up -d localization` starts it too (`depends_on`); alone: `docker compose up -d gnss_merge`
  (`restart: unless-stopped`; it publishes no `/cmd_vel`). Without it nothing publishes `/gnss/merged`: there is no
  GNSS, and mapping waits for an origin.
  Weights `gps_std_m_by_status: [15.0, 1.0, 0.3]` (single very weak), GNSS height ignored.
- Obstacle memory (`obstacle_monitor`): `memory_frame: map`, `memory_max_age_s: 5`, `blind_radius_m: 0`,
  `memory_max_range_m: 3.0`, `memory_unobserved_max_age_s: 10.0`. On 2026-11-30 `memory_max_range_m` was 0.1 (memory practically
  off: cells in the blind spot were never cleared and the robot spun in place, STUCK); with #105 (the cells of the blind spot
  expire after `memory_unobserved_max_age_s`) the X13 robot runs 3.0 since 2026-12-02.
- Speed and zones: `v_max: 0.6`, `w_max: 0.6`, `arc_length_m: 0.8` (`controller_node`); `stop_zone_x_m: 0.5`,
  `stop_zone_y_half_m: 0.25`, `inflation_radius_m: 0.2` (`obstacle_monitor`). `safety_gate_node` keeps `v_max_ceiling: 0.8` and
  `w_max_ceiling: 0.6` (unchanged; `test_robot_config_defaults.py` fails when `v_max` / `w_max` go above them). The side margin of the
  stop zone is about 0.10 m beside the body.
- `pose_adapter_node`: `max_position_variance_m2: 10000.0` (code default 4.0): the adapter no longer drops the pose while the map is
  built without GNSS (the default dropped every pose after about 30 m, and nav stopped with POSE_STALE).
- Indoors (`config/localization_indoor.yaml`): `wheel_yaw_slip_threshold_rad: 0.05`, `loop_closure_enabled: true`,
  `loop_closure_min_path_gap_m: 10.0` (user decision 2026-12-02).
- `config/localization_outdoor_nognss.yaml` is the `localization_node` section of `robot.yaml` without
  GNSS, for localizing on a map whose GNSS fit is poor:
  `LIGHTNAV_LOCALIZATION_PARAMS=/config/localization_outdoor_nognss.yaml docker compose up -d localization`, then
  `set_initial_pose` with x, y, **z** and yaw of the start pose on the map (with z 0 the yaw match found no inliers).
  It is not exactly `robot.yaml` minus GNSS: it has `gps_gate_mahalanobis: 10.0`;
  `test_localization_outdoor_nognss_params.py` pins the differences.
  Change a value of the `localization_node` section of `robot.yaml` in both files. `deploy.sh` compares only `config/robot.yaml` of the robot.
- The X13 `compose.override.yaml` (the `gnss_merge` service and the mount of `localization_outdoor_nognss.yaml`) is now in `compose.yaml`
  (the whole `config/` directory is mounted). What is left in an override is the DDS profile (`fastdds_udp_only.xml` from a
  directory of the robot's home): it differs per site, so it is not in the repository.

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

## Saved maps (Issue #134)

`localization` reads its map from `./data/map/` (the active map, `/data/map` in the container). Mapping never overwrites it
unless asked:

| Request (node `/localization_node`) | Mode | Where the map goes |
|---|---|---|
| `~/save_map` (`std_srvs/Trigger`), or stopping mapping (`docker compose stop localization`) | mapping | a new `./data/maps/map-YYYYMMDD-HHMM/` (`-2`, `-3`, ... within the same minute). The time is the container's local time (UTC unless `TZ` is set) |
| `~/save_map_with_options` (`lightnav_msgs/SaveMap`), `name: course_A`, `overwrite: false` | mapping | `./data/maps/course_A/`. A name that exists is refused. Names: letters, digits, `-`, `_`, up to 64 characters |
| `~/save_map_with_options`, `name: ''`, `overwrite: true` | mapping | `./data/map/`. The map is written into a hidden directory of `./data/maps/` first; when the save succeeded, the old `./data/map/` is renamed to `./data/maps/map-YYYYMMDD-HHMM-replaced/` and the new one takes its place |
| `~/use_map` (`lightnav_msgs/UseMap`), `name: course_A` | localization (active) | copies `./data/maps/course_A/` into `./data/map/` (the old one goes to `...-replaced` as above) and reloads it like `~/reload_map`: localize again afterwards (`set_initial_pose` or GNSS), do not call it while driving |

- `map.pcd`, `trajectory.csv`, `map.yaml` (and `keyframes.bin` when `map_save_keyframe_clouds: true`) always stay together in one directory.
- Nothing is deleted: `-replaced` directories pile up; delete the ones you do not need by hand.
- After a successful save the recording stops. A later `save_map_with_options` with a name or with `overwrite: true` copies that saved map
  (no second optimisation), so "save, then also make it the active map" works.
- A robot PC without `./data/map/` yet cannot start `localization` (it needs a map), so `use_map` is not reachable there: make the first
  map with `save_map_with_options` and `overwrite: true` in mapping, or copy a saved map to `./data/map/` by hand.
- Mapping: `docker compose exec localization bash -lc "ros2 service call /localization_node/save_map_with_options lightnav_msgs/srv/SaveMap \"{name: course_A, overwrite: false}\""`.
- `overwrite: true` that wrote the map but could not rename it into `./data/map/` (for example `EXDEV` when `./data/maps/` is on another
  file system) answers `success: false` with the hidden `./data/maps/.saving-.../` in `saved_directory`. That map counts as saved: the
  recording stops, a retry copies it, and stopping does not save again. Before the rename, the new map's files and directories are
  flushed (`fsync`), so a power cut right after it never leaves an empty `./data/map/map.pcd`.

### Deploying before the viewer follows (Issue #134 PR3)

**With this version, stopping mapping no longer updates `./data/map/`.** tsukuchalle_viewer (until its #134 PR3 is in) still says
"stopping overwrites the map in data/map" and calls `save_map` then stop: the map now goes to a new `./data/maps/map-.../` and
`localization` keeps reading the old `./data/map/`, with no error. Either deploy this together with (or after) the viewer side, or tell
the people in the field to make the new map the active one before driving in localization:
`docker compose exec localization bash -lc "ros2 service call /localization_node/save_map_with_options lightnav_msgs/srv/SaveMap \"{name: '', overwrite: true}\""`
in mapping before stopping (or `use_map` with the saved map's name in localization afterwards).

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
   The map is saved into a new `data/maps/map-YYYYMMDD-HHMM/` (see "Saved maps" below); make it the map localization reads
   before step 3 (`save_map_with_options` with `overwrite: true` instead of `save_map`, or `use_map` afterwards).
3. Start localization with the same params file, put the vehicle on the mark in the same direction, and call
   `set_initial_pose` with (0, 0, 0) and yaw 0 (`covariance[35]` stays 0). Check that `state` becomes `TRACKING`.
   `set_initial_pose` first runs the search around the placed pose (Issue #141, `initial_pose_search_enabled`, on by default):
   `state` stays `INITIALIZING` and no odom is published for about a second (the limit is `initial_pose_search_time_limit_s`, 8 s, a scan
   to wait for included). A pose placed right is not moved to another place: it starts from the placed pose refined by GICP (a few
   tenths of a meter at most); only a pose that does not match the map moves, to the place that fits best. For the acceptance run
   of this section, where the start must be exactly (0, 0, 0), pass `-p initial_pose_search_enabled:=false` (`--node-param` of
   `tools/bag_replay`; its `--initial-pose` already turns the search off). The result is in the `initial_pose_search_*` values of
   the `localization_node: state` diagnostics and in the log; `last_error` has it only when the search found nothing.
4. Drive, come back to the mark and record the difference of `/lightnav/pose` from (0, 0, 0).

Loop closure is on indoors too (`loop_closure_enabled: true`, user decision 2026-12-02): `save_map` closes loops; the
`loop_closure_min_path_gap_m` is 10 m indoors (a room lap is about 25-30 m; the code default 50 m, kept in
`robot.yaml`, is never reached in a room); the other loop keys are the code defaults.

The details (why `gps_topic` is a topic nobody publishes, the `set_initial_pose` call) are in
`src/lightnav_localization/README.md`, section "室内（GNSS 無し）".

## Where the image is built (`scripts/deploy.sh`)

`scripts/deploy.sh` builds `lightnav:<sha>` in one of three places, chosen with environment variables (never write a host name
or address into the repository). `LIGHTNAV_ROBOT_HOST` is always required.

| Place | How | Transfer |
|---|---|---|
| Build machine (the normal way) | `LIGHTNAV_BUILD_HOST=<ssh destination>` (`LIGHTNAV_BUILD_ON=host` is the default when it is set) | `docker save \| docker load` through this machine |
| The robot PC itself | `LIGHTNAV_BUILD_ON=robot` | none: cloned, checked out and built on the robot |
| This machine (an x86_64 Linux machine, **not a Mac**) | `LIGHTNAV_BUILD_ON=local` | `docker save \| docker load` from this machine |

Preview a choice: `LIGHTNAV_ROBOT_HOST=<ssh destination> LIGHTNAV_BUILD_ON=robot scripts/deploy.sh --dry-run [git-ref]` (or with
`LIGHTNAV_BUILD_HOST=...` instead of `LIGHTNAV_BUILD_ON`). The same variables as a real run are required. A dry run uses no
ssh and no docker, but it still runs `git fetch origin` (to show the commit a real run would deploy) and, like a real run,
stops when the working tree is not clean.

When the build machine does not answer, the script stops within `LIGHTNAV_SSH_CONNECT_TIMEOUT` seconds (default 10) and lists
the other places. It does **not** switch by itself: building on the robot is heavy, so a person chooses it. For the same
reason `LIGHTNAV_BUILD_HOST` equal to `LIGHTNAV_ROBOT_HOST` is refused (exit 2); say `LIGHTNAV_BUILD_ON=robot`.

### A build machine behind a jump host

`deploy.sh` has no option for an ssh `ProxyJump` (`-J`): it passes `LIGHTNAV_BUILD_HOST` and `LIGHTNAV_ROBOT_HOST` to `ssh` as
the destination and nothing else. Every connection it makes is a plain `ssh <destination>`, so `~/.ssh/config` on this machine
applies. For a build machine reachable only through a jump host (e.g. a VM behind its hypervisor host), define a `Host` alias
there and pass the alias. The names below are placeholders; keep the real ones in your own `~/.ssh/config`, never in this
repository.

```
# ~/.ssh/config on the machine that runs deploy.sh
Host lightnav-jump
    HostName <jump host>
    User <user on the jump host>
    BatchMode yes
    ConnectTimeout 10
Host lightnav-build
    HostName <address of the build machine, as the jump host sees it>
    User <user on the build machine>
    ProxyJump lightnav-jump
```

```
LIGHTNAV_BUILD_HOST=lightnav-build LIGHTNAV_ROBOT_HOST=<ssh destination> scripts/deploy.sh [git-ref]
```

- The `-o` options of the script (`BatchMode=yes`, `ConnectTimeout=${LIGHTNAV_SSH_CONNECT_TIMEOUT}`, `ServerAlive...`) apply to
  the build machine only, not to the jump host (`man ssh`, `-J`: options on the command line generally apply to the
  destination, not to the jump hosts). So the jump host has its own `Host` entry with `BatchMode yes` and `ConnectTimeout`:
  without them a jump host that does not answer is not given up after the script's time-out, and an unknown host key or a
  password prompt of the jump host waits for input.
- Both hops need key authentication, and both host keys must already be in `known_hosts` (connect once by hand).
- Check it first: `ssh -o BatchMode=yes -o ConnectTimeout=10 lightnav-build uname -m` must print `x86_64` without asking
  anything.
- The image goes build machine -> this machine -> robot (`docker save | docker load`), so the robot never needs to reach the
  build machine.
- The build machine clones the URL of `git remote get-url origin` of this machine. With an `https://` URL it needs no GitHub key;
  with `git@github.com:...` it needs its own key for GitHub.

### Building on the robot PC

```
LIGHTNAV_ROBOT_HOST=<ssh destination> LIGHTNAV_BUILD_ON=robot scripts/deploy.sh [git-ref]
```

- **Do not drive while it builds.** The build uses most of the CPU and memory of the robot PC (about 7 GB of memory).
  The script refuses to build while a `lightnav` Compose container is running on the robot; stop it first (CLAUDE.md,
  "Docker"). Other containers (drivers) keep running and compete with the build: the safest time is with the motors off
  and the vehicle not in use.
- Parallelism has two limits, and the compile jobs at once are at most their product:
  - `LIGHTNAV_BUILD_PARALLEL_WORKERS`: how many packages colcon builds at the same time (`--build-arg
    COLCON_PARALLEL_WORKERS=...`, which becomes `colcon build --parallel-workers`). Default `1` for a build on the robot
    (provisional, chosen for memory); colcon's own default is the number of CPUs.
  - `LIGHTNAV_BUILD_MAKEFLAGS`: the make jobs of one package (`--build-arg MAKEFLAGS=...`). Default `-j2` for a build on
    the robot (`-j2` passed on 2026-12-02).
  - `MAKEFLAGS` alone does not bound the total: each package colcon builds at the same time runs its own make, so with the
    colcon default the total is (packages at once) x 2, and there are five ament_cmake packages. If the build is killed for
    memory, keep `LIGHTNAV_BUILD_PARALLEL_WORKERS=1` and lower `LIGHTNAV_BUILD_MAKEFLAGS` to `-j1`. Set either to an empty
    string to drop that limit.
- The robot needs network access to GitHub (the script clones the repository there) and to the Docker Hub (the ROS base
  image), and at least 10 GiB free in its Docker storage (the check is stricter than the 3 GiB of the other places).
- Time: not measured on the robot. It is longer than on the build machine; expect to wait. The first build also pulls the
  base image and installs the apt packages; later builds reuse the cache in the robot's Docker.
- The clone used is `~/deploy/lightweight-nav-stack` on the robot (only this script uses it).

### Building on this machine

`LIGHTNAV_BUILD_ON=local` builds from the exported commit, not the working tree. It is refused on a Mac (`uname -s` is
`Darwin`, Intel or Apple silicon): CLAUDE.md says no `docker build` on the Mac. Use it when deploy.sh runs on an x86_64 Linux
machine. On a Linux machine that is not x86_64 it uses `docker buildx build --platform linux/amd64`, which is emulated and slow;
the script stops with a reason when `docker buildx inspect` shows no `linux/amd64` platform.

### Test of the script

`scripts/test_deploy.sh` runs `deploy.sh` with fake `ssh`, `docker` and `uname` commands (no machine is contacted, nothing
is built; `git fetch` goes to a local bare repository). Run `shellcheck scripts/deploy.sh scripts/test_deploy.sh` too.

## Registering waypoints with the pad (`gamepad-waypoints`, Issue #109)

The `gamepad-waypoints` service of compose runs `ros2 launch lightnav_mission gamepad_waypoints.launch.py output_directory:=/data/waypoints resume_file:=${LIGHTNAV_GAMEPAD_RESUME_FILE:-none}` (the launch arguments become the node's parameters; CI requires every service to use `ros2 launch`, and the launch hands SIGINT of `docker compose stop` to the node): **RB (button 5) registers the current pose as a waypoint and LB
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
  `ros2 run lightnav_mission refine_waypoints <gamepad_...yaml> /data/maps/<saved map>/trajectory.csv --output waypoints.yaml` (the directory `save_map` reported; `/data/map/trajectory.csv` once it is the active map) (inside the container, e.g. `docker compose exec`). Points with a correction over `--max-correction-m` (2.0 m)
  get `flagged: large_correction` and points outside the trajectory get `flagged: no_trajectory` (exit code 2): check them on the map, delete or re-register them before use. Points registered in `TRACKING` are already in map coordinates.
  Each point also records `position_std_m`; a large value means the pose had drifted (no GNSS, no map match).
- **After a restart (the container fell, or it was restarted by mistake), go back to the previous file:** put `LIGHTNAV_GAMEPAD_RESUME_FILE=/data/waypoints/gamepad_<...>.yaml` in `.env` and
  `docker compose up -d gamepad-waypoints`; the points of that file are read and new ones are appended. Delete the line afterwards, or the next start appends to the same file.
  (compose passes `resume_file:=${LIGHTNAV_GAMEPAD_RESUME_FILE:-none}`: unset, or `LIGHTNAV_GAMEPAD_RESUME_FILE=` left empty in `.env`, becomes `none` = a new file. It is not an empty `resume_file:=`, which `ros2 launch` refuses as a malformed launch argument.)
  Without it a restart makes a new file; join two files by hand (the `waypoints:` lists, the earlier run first). `./data/waypoints/*.tmp` may remain after a kill and can be deleted.
- Do not start it twice (the same `/joy` registers in both). Two nodes make `/diagnostics` WARN (`other_nodes`).
- An override that replaces the DDS profile (e.g. `config/field/x13-20261130/compose.override.yaml`, which mounts `fastdds_udp_only.xml` on `nav` and `localization`) must mount the same file on
  `gnss_merge` and `gamepad-waypoints`; otherwise the service uses the default profile and may not see the topics. That field record was not changed by this PR (it records the 2026-11-30 state).
- Undoing after `send_waypoints` does not change the running mission: it keeps the points it was sent.
- Before the first use on a robot, check the button numbers: `ros2 topic echo /joy` in any lightnav container (or the drivers container), press RB and LB, and see that `buttons[5]` and `buttons[4]` change.
  Other pads number buttons differently (the node refuses to start with 0, 6 or 7, which drivers uses).

## Pausing with Y and leaving a manual segment with X (`gamepad-mission-buttons`, Issue #108)

The `gamepad-mission-buttons` service of compose runs `ros2 launch lightnav_mission gamepad_mission_buttons.launch.py` (no launch arguments):
**Y (button 3) calls `/lightnav/mission/pause` and X (button 2) calls `/lightnav/mission/resume_manual`.** mission decides whether to accept;
the node publishes only `/diagnostics` and never touches `/cmd_vel` or a mission goal. Details: `src/lightnav_mission/README.md`.

```
docker compose up -d gamepad-mission-buttons
docker compose logs -f gamepad-mission-buttons    # accepted / refused (with the reason of mission) / unavailable
docker compose stop gamepad-mission-buttons       # SIGINT
```

- **X makes the robot drive by itself.** It is accepted only while mission is `MANUAL` (it stopped at a waypoint with `arrival_action: manual`):
  mission plans from the current pose to the next waypoint and the robot starts moving. Release the deadman (A) before pressing X; while A is held,
  teleop wins in twist_mux (priority 100 over nav 10) and nav takes over 0.5 s after A is released. X does not resume `PAUSED`: resume from the viewer.
- mission refuses X when localization is `LOST`, `INPUT_STALE`, `INITIALIZING` or not received, or the pose is stale; the reason is in the log and in `/diagnostics`.
- Y pauses `FOLLOWING`, `PLANNING`, `ALIGNING` and `WAITING`, whatever X is doing (Y and X together, or Y while X is held, call only pause). It is refused in `IDLE` and
  in `MANUAL` (the robot is already stopped there), except right after an accepted X that has not taken effect yet: then it cancels that X and the robot stays in the manual segment.
  X pressed while Y is held is not called.
- It needs `/joy` (the drivers container) and `nav` (the mission services). Before `nav` is up, `/diagnostics` is WARN (services not visible) and presses are reported as `unavailable`.
- Before the first use on a robot, check the button numbers with `ros2 topic echo /joy`: Y must change `buttons[3]` and X `buttons[2]`. The node refuses to start with 0, 4, 5, 6 or 7.
- An override that replaces the DDS profile must mount the same file on `gamepad-mission-buttons` too, or it may not see the mission services: Y and X are then only
  reported as `unavailable` (log and `/diagnostics`), and without `/joy` nothing is reported at all. `config/field/x13-20261130/compose.override.yaml` has this mount
  since 2026-12-03 (the X13 of 2026-11-30 did not); copy it to the X13 (`~/lightnav/compose.override.yaml`) before using the buttons there.
