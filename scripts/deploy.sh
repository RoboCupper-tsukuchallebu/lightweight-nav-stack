#!/usr/bin/env bash
# Builds the lightnav image and installs it on the robot PC. Run from a clean checkout of this repository.
#
#   LIGHTNAV_BUILD_HOST=<ssh destination> LIGHTNAV_ROBOT_HOST=<ssh destination> scripts/deploy.sh [--dry-run] [git-ref]
#
# Where the image is built (LIGHTNAV_BUILD_ON; default "host" when LIGHTNAV_BUILD_HOST is set, otherwise it must be given):
#   host   the build machine LIGHTNAV_BUILD_HOST; the image goes build machine -> this machine -> robot (the build machine
#          cannot reach the robot directly). The normal way.
#   robot  the robot PC itself: cloned, checked out and built on the robot, no image transfer. HEAVY: do not drive while it
#          runs, see docker/README.md.
#   local  this machine, which must not be a Mac (CLAUDE.md: no docker build on the Mac; refused); linux/amd64 through
#          `docker buildx` when this machine is not x86_64 (slow when emulated).
# The place is never chosen automatically: when the build machine is unreachable the script stops and lists the other choices,
# and LIGHTNAV_BUILD_HOST equal to LIGHTNAV_ROBOT_HOST is refused (say LIGHTNAV_BUILD_ON=robot instead).
#
# git-ref defaults to origin/develop and must be pushed. The destinations are only read from the environment:
# no host name or address belongs in this repository. This script never starts a container on the robot.
# Other variables: LIGHTNAV_BUILD_MAKEFLAGS (make jobs per package, e.g. -j2; default -j2 for a build on the robot and unset
# otherwise, set it to an empty string to disable), LIGHTNAV_BUILD_PARALLEL_WORKERS (packages colcon builds at the same time;
# default 1 for a build on the robot and unset otherwise = colcon's default, the number of CPUs; empty disables). The compile
# jobs at once are at most workers x make jobs. LIGHTNAV_SSH_CONNECT_TIMEOUT (seconds, default 10),
# LIGHTNAV_DRY_RUN=1 (same as --dry-run: runs `git fetch origin` to resolve the commit a real run would deploy, needs a clean
# tree, and prints the plan; no ssh, no docker).
# config/robot.local.yaml on the robot (site tuning written by tsukuchalle_viewer, read after robot.yaml) is neither sent, nor
# deleted, nor compared: step 5 extracts only files of the repository, and the end of this script only reports how much it holds.
# docs/guide/ (the operation guide) is installed in the project directory of the robot too, replaced file by file like config/:
# a file removed from the repository stays on the robot, and nothing is backed up (the files are not edited on the robot).
set -euo pipefail

# The remote shell expands the tilde, so it stays in single quotes.
# shellcheck disable=SC2088
ROBOT_PROJECT_PATH='~/lightnav'
MINIMUM_FREE_GIB=3
MINIMUM_FREE_GIB_FOR_ROBOT_BUILD=10
EXPECTED_ARCHITECTURE=x86_64
DEFAULT_MAKE_FLAGS_FOR_ROBOT_BUILD='-j2'
DEFAULT_PARALLEL_WORKERS_FOR_ROBOT_BUILD=1
DEFAULT_SSH_CONNECT_TIMEOUT_SECONDS=10

usage() {
  cat >&2 <<EOF_USAGE
usage: LIGHTNAV_ROBOT_HOST=<ssh destination> [LIGHTNAV_BUILD_HOST=<ssh destination>] [LIGHTNAV_BUILD_ON=host|robot|local] $0 [--dry-run] [git-ref]
  git-ref: a pushed commit (default origin/develop)
  LIGHTNAV_BUILD_ON: where to build. host (needs LIGHTNAV_BUILD_HOST; the default when it is set), robot, or local (not on a Mac)
EOF_USAGE
}

is_dry_run=false
if [ "${LIGHTNAV_DRY_RUN:-}" = 1 ]; then
  is_dry_run=true
fi
positional_arguments=()
for argument in "$@"; do
  case "$argument" in
    --dry-run) is_dry_run=true ;;
    *) positional_arguments+=("$argument") ;;
  esac
done
if [ -z "${LIGHTNAV_ROBOT_HOST:-}" ] || [ "${#positional_arguments[@]}" -gt 1 ]; then
  usage
  exit 2
fi
git_ref="${positional_arguments[0]:-origin/develop}"

# Where to build. Nothing is chosen on the user's behalf: no LIGHTNAV_BUILD_HOST and no LIGHTNAV_BUILD_ON is an error.
build_on="${LIGHTNAV_BUILD_ON:-}"
if [ -z "$build_on" ]; then
  if [ -z "${LIGHTNAV_BUILD_HOST:-}" ]; then
    usage
    echo "deploy: choose where to build: LIGHTNAV_BUILD_HOST=<build machine>, LIGHTNAV_BUILD_ON=robot, or LIGHTNAV_BUILD_ON=local" >&2
    exit 2
  fi
  build_on=host
fi
case "$build_on" in
  host)
    if [ -z "${LIGHTNAV_BUILD_HOST:-}" ]; then
      usage
      echo "deploy: LIGHTNAV_BUILD_ON=host needs LIGHTNAV_BUILD_HOST" >&2
      exit 2
    fi
    if [ "$LIGHTNAV_BUILD_HOST" = "$LIGHTNAV_ROBOT_HOST" ]; then
      echo "deploy: LIGHTNAV_BUILD_HOST and LIGHTNAV_ROBOT_HOST are the same (${LIGHTNAV_ROBOT_HOST}). The place is not switched by" >&2
      echo "deploy: itself: to build on the robot PC, say LIGHTNAV_BUILD_ON=robot (heavy; see docker/README.md)." >&2
      exit 2
    fi
    ;;
  robot) ;;
  local)
    # CLAUDE.md: no docker build on the Mac. The rule is about the OS, so an Intel Mac is refused too.
    if [ "$(uname -s)" = Darwin ]; then
      echo "deploy: LIGHTNAV_BUILD_ON=local is not on a Mac (CLAUDE.md: no docker build on the Mac). Use the build machine" >&2
      echo "deploy: (LIGHTNAV_BUILD_HOST), LIGHTNAV_BUILD_ON=robot, or run deploy.sh on an x86_64 Linux machine with LIGHTNAV_BUILD_ON=local." >&2
      exit 2
    fi
    ;;
  *)
    usage
    echo "deploy: LIGHTNAV_BUILD_ON must be host, robot or local (got '${build_on}')" >&2
    exit 2
    ;;
esac

ssh_connect_timeout="${LIGHTNAV_SSH_CONNECT_TIMEOUT:-$DEFAULT_SSH_CONNECT_TIMEOUT_SECONDS}"
if ! [[ "$ssh_connect_timeout" =~ ^[0-9]+$ ]]; then
  echo "deploy: LIGHTNAV_SSH_CONNECT_TIMEOUT must be a number of seconds (got '${ssh_connect_timeout}')" >&2
  exit 2
fi
default_make_flags=''
default_parallel_workers=''
if [ "$build_on" = robot ]; then
  default_make_flags="$DEFAULT_MAKE_FLAGS_FOR_ROBOT_BUILD"
  default_parallel_workers="$DEFAULT_PARALLEL_WORKERS_FOR_ROBOT_BUILD"
fi
build_make_flags="${LIGHTNAV_BUILD_MAKEFLAGS-$default_make_flags}"
if ! [[ "$build_make_flags" =~ ^[-A-Za-z0-9_=]*$ ]]; then
  echo "deploy: LIGHTNAV_BUILD_MAKEFLAGS may only contain letters, digits, '-', '_' and '=' (got '${build_make_flags}')" >&2
  exit 2
fi
build_parallel_workers="${LIGHTNAV_BUILD_PARALLEL_WORKERS-$default_parallel_workers}"
if ! [[ "$build_parallel_workers" =~ ^([1-9][0-9]*)?$ ]]; then
  echo "deploy: LIGHTNAV_BUILD_PARALLEL_WORKERS must be a positive number or empty (got '${build_parallel_workers}')" >&2
  exit 2
fi

repository_root=$(git rev-parse --show-toplevel)
cd "$repository_root"
if [ -n "$(git status --porcelain)" ]; then
  echo "deploy: the working tree has uncommitted changes; commit or stash them first" >&2
  exit 1
fi
# Without this, a stale local origin/develop would deploy an old commit.
git fetch --quiet origin
commit_sha=$(git rev-parse --verify "${git_ref}^{commit}")
short_sha=$(git rev-parse --short=7 "$commit_sha")
repository_url=$(git remote get-url origin)
image_tag="lightnav:${short_sha}"

# Prints how many parameter lines config/robot.local.yaml on the robot holds ("none" without the file). Read-only, and it never
# stops the deploy: the image is already installed when this runs. ssh_robot is defined below, before this is called.
describe_site_parameters() {
  local parameter_count
  # A parameter line is an indented `key:` line other than `ros__parameters:` (the node names are not indented).
  if parameter_count=$(ssh_robot "if [ -f ${ROBOT_PROJECT_PATH}/config/robot.local.yaml ]; then awk '/^[ ]+[^ #-][^:]*:/ && \$1 != \"ros__parameters:\" {count++} END {print count+0}' ${ROBOT_PROJECT_PATH}/config/robot.local.yaml; else echo none; fi" 2>/dev/null); then
    if [ "$parameter_count" = "none" ]; then
      echo "config/robot.local.yaml: none (no site tuning)."
    else
      echo "config/robot.local.yaml: ${parameter_count} parameter lines of site tuning, read after robot.yaml (kept as it is; deploy never sends, deletes or compares it)."
    fi
  else
    echo "config/robot.local.yaml: could not be read (deploy is not affected)."
  fi
}

echo "deploy: ${git_ref} = ${short_sha}"

if [ "$is_dry_run" = true ]; then
  echo "deploy: dry run (only \`git fetch origin\` was run; no ssh, no docker). Plan:"
  echo "  image:       ${image_tag} (then latest)"
  echo "  build on:    ${build_on}"
  echo "  parallelism: MAKEFLAGS='${build_make_flags}', colcon parallel workers: ${build_parallel_workers:-colcon default (number of CPUs)}"
  case "$build_on" in
    host) echo "  transfer:    docker save | docker load, build machine -> this machine -> robot" ;;
    robot) echo "  transfer:    none (clone, checkout and build on the robot; do not drive while it runs)" ;;
    local) echo "  transfer:    docker save | docker load, this machine -> robot (buildx linux/amd64 if this machine is not x86_64)" ;;
  esac
  echo "  then:        compose.yaml / config / .env.example to the robot (stops on a robot.yaml difference), and docs/guide when ${short_sha} has it"
  exit 0
fi

ssh_options=(-o BatchMode=yes -o "ConnectTimeout=${ssh_connect_timeout}" -o ServerAliveInterval=15 -o ServerAliveCountMax=4)
# The commands are assembled on this side on purpose; the remote shell runs them (SC2029).
# shellcheck disable=SC2029
ssh_robot() { ssh "${ssh_options[@]}" "$LIGHTNAV_ROBOT_HOST" "$@"; }
# shellcheck disable=SC2029
ssh_build() {
  local build_destination=$LIGHTNAV_ROBOT_HOST
  if [ "$build_on" = host ]; then
    build_destination=$LIGHTNAV_BUILD_HOST
  fi
  ssh "${ssh_options[@]}" "$build_destination" "$@"
}

explain_unreachable_build_machine() {
  cat >&2 <<EOF_UNREACHABLE
deploy: cannot reach the build machine (ssh failed within ConnectTimeout=${ssh_connect_timeout}s). Nothing was built or changed.
deploy: the script does not switch by itself. Choose one and run it again:
deploy:   another build machine: set LIGHTNAV_BUILD_HOST to it
deploy:   the robot PC itself:    LIGHTNAV_BUILD_ON=robot (heavy; stop driving first; see docker/README.md)
deploy:   an x86_64 Linux machine: run deploy.sh there with LIGHTNAV_BUILD_ON=local (not on a Mac: CLAUDE.md)
deploy:   preview a choice:       add --dry-run
EOF_UNREACHABLE
}

# 1. Reachability first (short time-out), then the architectures and the room for the image.
# An unreachable machine exits with the status of ssh (255), apart from the 1 of the other refusals: CI checks this.
reachability_status=0
if [ "$build_on" = host ]; then
  ssh_build true || reachability_status=$?
  if [ "$reachability_status" -ne 0 ]; then
    explain_unreachable_build_machine
    exit "$reachability_status"
  fi
fi
ssh_robot true || reachability_status=$?
if [ "$reachability_status" -ne 0 ]; then
  echo "deploy: cannot reach the robot PC (ssh failed within ConnectTimeout=${ssh_connect_timeout}s). Nothing was changed." >&2
  exit "$reachability_status"
fi
robot_architecture=$(ssh_robot uname -m)
if [ "$robot_architecture" != "$EXPECTED_ARCHITECTURE" ]; then
  echo "deploy: expected ${EXPECTED_ARCHITECTURE} on the robot, got ${robot_architecture}" >&2
  exit 1
fi
local_uses_buildx=false
local_architecture=''
case "$build_on" in
  host)
    build_architecture=$(ssh_build uname -m)
    if [ "$build_architecture" != "$EXPECTED_ARCHITECTURE" ]; then
      echo "deploy: expected ${EXPECTED_ARCHITECTURE} on the build machine, got ${build_architecture}" >&2
      exit 1
    fi
    ;;
  local)
    if ! command -v docker > /dev/null; then
      echo "deploy: LIGHTNAV_BUILD_ON=local needs docker on this machine" >&2
      exit 1
    fi
    local_architecture=$(uname -m)
    if [ "$local_architecture" != "$EXPECTED_ARCHITECTURE" ]; then
      if ! docker buildx inspect 2> /dev/null | grep -q 'linux/amd64'; then
        echo "deploy: this machine is ${local_architecture} and its docker buildx cannot build linux/amd64 (no such platform in" >&2
        echo "deploy: 'docker buildx inspect'). Enable emulation (Docker Desktop, or binfmt/qemu on Linux), or build on the build machine or the robot." >&2
        exit 1
      fi
      local_uses_buildx=true
    fi
    ;;
  robot)
    running_containers=$(ssh_robot "docker ps --filter label=com.docker.compose.project=lightnav --format '{{.Names}}'")
    if [ -n "$running_containers" ]; then
      echo "deploy: lightnav containers are running on the robot (${running_containers//$'\n'/ }). A build there competes for CPU and memory" >&2
      echo "deploy: with them. Stop them first (docker compose stop nav in ${ROBOT_PROJECT_PATH}; deactivate the safety gate before, see CLAUDE.md), then run again." >&2
      exit 1
    fi
    ;;
esac
required_free_gib=$MINIMUM_FREE_GIB
if [ "$build_on" = robot ]; then
  required_free_gib=$MINIMUM_FREE_GIB_FOR_ROBOT_BUILD
fi
# The command substitution must run on the robot (SC2016).
# shellcheck disable=SC2016
free_gib=$(ssh_robot 'df --output=avail -BG "$(docker info --format "{{.DockerRootDir}}")" | tail -n 1 | tr -dc 0-9')
if [ "$free_gib" -lt "$required_free_gib" ]; then
  echo "deploy: the Docker storage of the robot has ${free_gib} GiB free; ${required_free_gib} GiB are needed" >&2
  exit 1
fi

# 2. Files for the robot. config/robot.yaml may have been tuned on site: show the difference and stop instead of overwriting.
staging_directory=$(mktemp -d)
trap 'rm -rf "$staging_directory"' EXIT
archive_paths=(docker/compose.yaml docker/config docker/.env.example)
# A git-ref from before docs/guide existed has no such directory: install it without the guide instead of failing.
has_guide=false
if git cat-file -e "${commit_sha}:docs/guide" 2> /dev/null; then
  has_guide=true
  archive_paths+=(docs/guide)
fi
git archive "$commit_sha" "${archive_paths[@]}" | tar -x -C "$staging_directory"
if ssh_robot "test -e ${ROBOT_PROJECT_PATH}/config/robot.yaml"; then
  ssh_robot "cat ${ROBOT_PROJECT_PATH}/config/robot.yaml" > "$staging_directory/robot.yaml.on-robot"
  if ! diff -u "$staging_directory/robot.yaml.on-robot" "$staging_directory/docker/config/robot.yaml"; then
    echo "deploy: config/robot.yaml on the robot differs from ${short_sha} (diff above: - robot, + repository)." >&2
    echo "deploy: put the value you want into docker/config/robot.yaml through a PR, or remove the file on the robot, then run again." >&2
    echo "deploy: values tuned on site belong in config/robot.local.yaml (written by tsukuchalle_viewer), which this script never touches." >&2
    exit 1
  fi
fi

# 3. Build. On a build machine or on the robot: in the clone that only this script uses (do not use it by hand: it is
# checked out detached). The parallelism is passed through the environment because an empty ssh argument would vanish.
build_on_remote_machine() {
  ssh_build env "LIGHTNAV_BUILD_MAKEFLAGS=${build_make_flags}" "LIGHTNAV_BUILD_PARALLEL_WORKERS=${build_parallel_workers}" \
    bash -s -- "$repository_url" "$commit_sha" "$image_tag" <<'REMOTE_SCRIPT'
set -euo pipefail
repository_url=$1
commit_sha=$2
image_tag=$3
clone_path=$HOME/deploy/lightweight-nav-stack
grep -E '^(MemAvailable|SwapFree):' /proc/meminfo || true
mkdir -p "$(dirname "$clone_path")"
[ -d "$clone_path/.git" ] || git clone "$repository_url" "$clone_path"
cd "$clone_path"
git fetch origin
if [ -n "$(git status --porcelain)" ]; then
  echo "deploy: ${clone_path} has uncommitted changes on the build machine; it is for this script only" >&2
  exit 1
fi
git checkout --detach "$commit_sha"
build_arguments=()
if [ -n "${LIGHTNAV_BUILD_MAKEFLAGS:-}" ]; then
  build_arguments+=(--build-arg "MAKEFLAGS=${LIGHTNAV_BUILD_MAKEFLAGS}")
fi
if [ -n "${LIGHTNAV_BUILD_PARALLEL_WORKERS:-}" ]; then
  build_arguments+=(--build-arg "COLCON_PARALLEL_WORKERS=${LIGHTNAV_BUILD_PARALLEL_WORKERS}")
fi
docker build -f docker/Dockerfile ${build_arguments[@]+"${build_arguments[@]}"} -t "$image_tag" .
REMOTE_SCRIPT
}

# Builds from the exported commit (not the working tree) on this machine.
build_on_this_machine() {
  local source_directory="$staging_directory/source"
  mkdir -p "$source_directory"
  git archive "$commit_sha" | tar -x -C "$source_directory"
  local build_arguments=()
  if [ -n "$build_make_flags" ]; then
    build_arguments+=(--build-arg "MAKEFLAGS=${build_make_flags}")
  fi
  if [ -n "$build_parallel_workers" ]; then
    build_arguments+=(--build-arg "COLCON_PARALLEL_WORKERS=${build_parallel_workers}")
  fi
  if [ "$local_uses_buildx" = true ]; then
    echo "deploy: building linux/amd64 with docker buildx on a ${local_architecture} machine; emulation can take a long time" >&2
    docker buildx build --platform linux/amd64 --load -f "$source_directory/docker/Dockerfile" ${build_arguments[@]+"${build_arguments[@]}"} -t "$image_tag" "$source_directory"
  else
    docker build -f "$source_directory/docker/Dockerfile" ${build_arguments[@]+"${build_arguments[@]}"} -t "$image_tag" "$source_directory"
  fi
}

# 4. Image into the robot's Docker. `latest` moves only after the build (and the load) succeeded.
case "$build_on" in
  host)
    build_on_remote_machine
    ssh_build "docker save ${image_tag} | gzip" | ssh_robot 'gunzip | docker load'
    ;;
  robot)
    build_on_remote_machine
    ;;
  local)
    build_on_this_machine
    docker save "$image_tag" | gzip | ssh_robot 'gunzip | docker load'
    ;;
esac
ssh_robot "docker tag ${image_tag} lightnav:latest"

# 5. compose.yaml, config/, .env.example, docs/guide/. .env is never overwritten; it is created from .env.example only when missing.
tar_arguments=(-C "$staging_directory/docker" compose.yaml config .env.example)
if [ "$has_guide" = true ]; then
  tar_arguments+=(-C "$staging_directory" docs/guide)
fi
tar -c "${tar_arguments[@]}" | ssh_robot "mkdir -p ${ROBOT_PROJECT_PATH}/data && tar -x -C ${ROBOT_PROJECT_PATH}"
if ssh_robot "test -e ${ROBOT_PROJECT_PATH}/.env"; then
  env_note=".env: kept as it is."
else
  ssh_robot "cp ${ROBOT_PROJECT_PATH}/.env.example ${ROBOT_PROJECT_PATH}/.env"
  env_note=".env: created from .env.example. CHECK TSUKUCHALLE_UID / TSUKUCHALLE_GID before starting (they must match the other containers)."
fi

site_note=$(describe_site_parameters)
if [ "$has_guide" = true ]; then
  guide_note="docs/guide: installed in ${ROBOT_PROJECT_PATH}/docs/guide."
else
  guide_note="docs/guide: ${short_sha} has no docs/guide, so none was installed."
fi

cat <<EOF_MESSAGE

deploy: ${image_tag} (and latest), built on ${build_on}, installed in ${ROBOT_PROJECT_PATH} on the robot. ${env_note}
${site_note}
${guide_note}
Nothing was started. On the robot, with a person's approval each time:
  cd ${ROBOT_PROJECT_PATH}
  docker compose up -d gnss_merge                   # publishes /gnss/merged (gps_topic of robot.yaml); no /cmd_vel. Also started by: up -d localization
  docker compose up -d nav                          # starts safety_gate_node (/cmd_vel); drive's motors stay off until the gamepad Start
  LIGHTNAV_SAFETY_GATE=false docker compose up -d nav   # teaching drive only (no /cmd_vel publisher from this stack)
Before Start: confirm mission is IDLE (ros2 action list / /lightnav/follow_status).
Stop: docker compose exec nav bash -lc 'ros2 lifecycle set /safety_gate_node deactivate' && docker compose stop nav
EOF_MESSAGE
