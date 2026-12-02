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

## Where the image is built (`scripts/deploy.sh`)

`scripts/deploy.sh` builds `lightnav:<sha>` in one of three places, chosen with environment variables (never write a host name
or address into the repository). `LIGHTNAV_ROBOT_HOST` is always required.

| Place | How | Transfer |
|---|---|---|
| Build machine (the normal way) | `LIGHTNAV_BUILD_HOST=<ssh destination>` (`LIGHTNAV_BUILD_ON=host` is the default when it is set) | `docker save \| docker load` through this machine |
| The robot PC itself | `LIGHTNAV_BUILD_ON=robot` (or `LIGHTNAV_BUILD_HOST` equal to `LIGHTNAV_ROBOT_HOST`) | none: cloned, checked out and built on the robot |
| This machine | `LIGHTNAV_BUILD_ON=local` | `docker save \| docker load` from this machine |

Preview a choice without contacting anything: `scripts/deploy.sh --dry-run [git-ref]`.

When the build machine does not answer, the script stops within `LIGHTNAV_SSH_CONNECT_TIMEOUT` seconds (default 10) and lists
the other places. It does **not** switch by itself: building on the robot is heavy, so a person chooses it.

### Building on the robot PC

```
LIGHTNAV_ROBOT_HOST=<ssh destination> LIGHTNAV_BUILD_ON=robot scripts/deploy.sh [git-ref]
```

- **Do not drive while it builds.** The build uses most of the CPU and memory of the robot PC (about 7 GB of memory).
  The script refuses to build while a `lightnav` Compose container is running on the robot; stop it first (CLAUDE.md,
  "Docker"). Other containers (drivers) keep running and compete with the build: the safest time is with the motors off
  and the vehicle not in use.
- Parallelism: `LIGHTNAV_BUILD_MAKEFLAGS` (default `-j2` for a build on the robot; `-j2` is the value that passed on
  2026-12-02) is passed to the Dockerfile as `--build-arg MAKEFLAGS=...`. If the build is killed for memory, lower it to
  `-j1`. Set it to an empty string to use all cores.
- The robot needs network access to GitHub (the script clones the repository there) and to the Docker Hub (the ROS base
  image), and at least 10 GiB free in its Docker storage (the check is stricter than the 3 GiB of the other places).
- Time: not measured on the robot. It is longer than on the build machine; expect to wait. The first build also pulls the
  base image and installs the apt packages; later builds reuse the cache in the robot's Docker.
- The clone used is `~/deploy/lightweight-nav-stack` on the robot (only this script uses it).

### Building on this machine

`LIGHTNAV_BUILD_ON=local` builds from the exported commit, not the working tree. On a machine that is not x86_64 (an Apple
silicon Mac) it uses `docker buildx build --platform linux/amd64`, which is emulated and slow; the script stops with a
reason when `docker buildx inspect` shows no `linux/amd64` platform.

### Test of the script

`scripts/test_deploy.sh` runs `deploy.sh` with fake `ssh`, `docker` and `uname` commands (no machine is contacted, nothing
is built). Run `shellcheck scripts/deploy.sh scripts/test_deploy.sh` too.
