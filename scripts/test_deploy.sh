#!/usr/bin/env bash
# Tests scripts/deploy.sh with fake ssh / docker / uname commands put first on PATH. It contacts no machine and starts no
# container: the fakes only write the commands they receive to a log. Run: scripts/test_deploy.sh
set -euo pipefail

deploy_script="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/deploy.sh"
work_directory=$(mktemp -d)
trap 'rm -rf "$work_directory"' EXIT
fake_bin="$work_directory/bin"
command_log="$work_directory/commands.log"
output_file="$work_directory/output.txt"
mkdir -p "$fake_bin"

# The fakes. FAKE_UNREACHABLE: ssh destinations that time out. FAKE_RUNNING_CONTAINERS: what `docker ps` prints on the robot.
# FAKE_TAR_FILE: where the fake ssh saves the tar stream that deploy.sh sends to the robot (default: thrown away).
cat > "$fake_bin/ssh" <<'FAKE_SSH'
#!/usr/bin/env bash
echo "ssh $*" >> "$FAKE_LOG"
while [ "$1" = -o ]; do shift 2; done
destination=$1
shift
command_line="$*"
case " ${FAKE_UNREACHABLE:-} " in
  *" $destination "*) echo "ssh: connect to host ${destination}: Operation timed out" >&2; exit 255 ;;
esac
case "$command_line" in
  true) ;;
  "uname -m") echo "${FAKE_ROBOT_ARCHITECTURE:-x86_64}" ;;
  df*) echo 100 ;;
  "test -e"*) exit 1 ;;
  "docker ps"*) printf '%s' "${FAKE_RUNNING_CONTAINERS:-}" ;;
  "mkdir -p"*"tar -x"*) cat > "${FAKE_TAR_FILE:-/dev/null}" ;;
  env*"bash -s"*) cat >> "$FAKE_LOG" ;;
  *) cat > /dev/null ;;
esac
FAKE_SSH
cat > "$fake_bin/docker" <<'FAKE_DOCKER'
#!/usr/bin/env bash
echo "docker $*" >> "$FAKE_LOG"
if [ "$1 $2" = "buildx inspect" ]; then
  echo "Platforms: ${FAKE_LOCAL_PLATFORMS:-linux/amd64}"
fi
FAKE_DOCKER
cat > "$fake_bin/uname" <<'FAKE_UNAME'
#!/usr/bin/env bash
case "${1:-}" in
  -s) echo "${FAKE_LOCAL_OS:-Linux}" ;;
  *) echo "${FAKE_LOCAL_ARCHITECTURE:-x86_64}" ;;
esac
FAKE_UNAME
chmod +x "$fake_bin/ssh" "$fake_bin/docker" "$fake_bin/uname"

# A repository with the files deploy.sh archives, and a local bare "origin" (no network).
git init --quiet --bare "$work_directory/origin.git"
git init --quiet --initial-branch=develop "$work_directory/repository"
cd "$work_directory/repository"
mkdir -p docker/config
echo 'services: {}' > docker/compose.yaml
echo 'parameters: 1' > docker/config/robot.yaml
echo 'TSUKUCHALLE_UID=1000' > docker/.env.example
git add .
git -c user.name=test -c user.email=test@example.invalid commit --quiet -m 'initial'
git remote add origin "$work_directory/origin.git"
git push --quiet origin develop
git fetch --quiet origin

failure_count=0
fail() {
  echo "FAIL: $current_test: $1" >&2
  failure_count=$((failure_count + 1))
}

# run_deploy [VAR=value ...] -- [arguments]: runs deploy.sh with the fakes; sets status, and fills output_file and command_log.
status=0
run_deploy() {
  local environment=()
  while [ "$1" != -- ]; do
    environment+=("$1")
    shift
  done
  shift
  : > "$command_log"
  status=0
  env -u LIGHTNAV_BUILD_HOST -u LIGHTNAV_BUILD_ON -u LIGHTNAV_ROBOT_HOST -u LIGHTNAV_BUILD_MAKEFLAGS \
    -u LIGHTNAV_BUILD_PARALLEL_WORKERS -u LIGHTNAV_DRY_RUN \
    PATH="$fake_bin:$PATH" FAKE_LOG="$command_log" ${environment[@]+"${environment[@]}"} \
    "$deploy_script" "$@" > "$output_file" 2>&1 < /dev/null || status=$?
}
assert_status() { [ "$status" -eq "$1" ] || fail "exit status ${status}, expected $1 (output: $(tr '\n' ' ' < "$output_file"))"; }
assert_log_has() { grep -qF -- "$1" "$command_log" || fail "the commands do not contain: $1"; }
assert_log_lacks() { ! grep -qF -- "$1" "$command_log" || fail "the commands contain: $1"; }
assert_output_has() { grep -qF -- "$1" "$output_file" || fail "the output does not contain: $1"; }
assert_output_lacks() { ! grep -qF -- "$1" "$output_file" || fail "the output contains: $1"; }

current_test=requires_robot_host
run_deploy LIGHTNAV_BUILD_HOST=build-machine --
assert_status 2

current_test=requires_a_choice_of_build_place
run_deploy LIGHTNAV_ROBOT_HOST=robot --
assert_status 2
assert_output_has 'choose where to build'
assert_log_lacks 'ssh'

current_test=rejects_unknown_build_place
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_ON=cloud --
assert_status 2

current_test=rejects_unsafe_makeflags
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_ON=robot 'LIGHTNAV_BUILD_MAKEFLAGS=-j2;reboot' --
assert_status 2
assert_log_lacks 'ssh'

current_test=host_build_keeps_the_existing_flow
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_HOST=build-machine --
assert_status 0
assert_log_has 'ConnectTimeout=10'
assert_log_has 'ssh -o BatchMode=yes -o ConnectTimeout=10 -o ServerAliveInterval=15 -o ServerAliveCountMax=4 build-machine env LIGHTNAV_BUILD_MAKEFLAGS= LIGHTNAV_BUILD_PARALLEL_WORKERS= bash -s'
assert_log_has 'docker build -f docker/Dockerfile'
assert_log_has 'build-machine docker save lightnav:'
assert_log_has 'robot gunzip | docker load'
assert_log_has 'robot docker tag lightnav:'
assert_log_lacks 'MAKEFLAGS=-j'
assert_log_lacks 'PARALLEL_WORKERS=1'

current_test=unreachable_build_machine_stops_early_and_lists_choices
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_HOST=build-machine FAKE_UNREACHABLE=build-machine LIGHTNAV_SSH_CONNECT_TIMEOUT=3 --
assert_status 255
assert_output_has 'cannot reach the build machine'
assert_output_has 'LIGHTNAV_BUILD_ON=robot'
assert_output_has 'LIGHTNAV_BUILD_ON=local'
assert_output_has 'not on a Mac'
assert_log_has 'ConnectTimeout=3'
assert_log_lacks 'bash -s'
assert_log_lacks 'ssh -o BatchMode=yes -o ConnectTimeout=3 -o ServerAliveInterval=15 -o ServerAliveCountMax=4 robot'

current_test=robot_build_skips_save_and_load_and_limits_parallelism
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_ON=robot LIGHTNAV_BUILD_HOST=build-machine --
assert_status 0
assert_log_has 'robot env LIGHTNAV_BUILD_MAKEFLAGS=-j2 LIGHTNAV_BUILD_PARALLEL_WORKERS=1 bash -s'
# The remote script (logged by the fake ssh) passes the variable on; it expands on the build side (SC2016).
# shellcheck disable=SC2016
assert_log_has '--build-arg "COLCON_PARALLEL_WORKERS=${LIGHTNAV_BUILD_PARALLEL_WORKERS}"'
assert_log_lacks 'docker save'
assert_log_lacks 'docker load'
assert_log_lacks 'build-machine'
assert_log_has 'robot docker tag lightnav:'

current_test=same_host_for_build_and_robot_is_refused_without_an_explicit_choice
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_HOST=robot --
assert_status 2
assert_output_has 'LIGHTNAV_BUILD_ON=robot'
assert_log_lacks 'ssh'
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_HOST=robot LIGHTNAV_BUILD_ON=host --
assert_status 2
assert_log_lacks 'ssh'

current_test=robot_build_parallelism_can_be_changed_or_disabled
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_ON=robot LIGHTNAV_BUILD_MAKEFLAGS=-j1 --
assert_log_has 'LIGHTNAV_BUILD_MAKEFLAGS=-j1 LIGHTNAV_BUILD_PARALLEL_WORKERS=1 bash -s'
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_ON=robot LIGHTNAV_BUILD_MAKEFLAGS= LIGHTNAV_BUILD_PARALLEL_WORKERS= --
assert_log_has 'LIGHTNAV_BUILD_MAKEFLAGS= LIGHTNAV_BUILD_PARALLEL_WORKERS= bash -s'
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_ON=robot LIGHTNAV_BUILD_PARALLEL_WORKERS=2 --
assert_log_has 'LIGHTNAV_BUILD_MAKEFLAGS=-j2 LIGHTNAV_BUILD_PARALLEL_WORKERS=2 bash -s'

current_test=rejects_parallel_workers_that_are_not_a_positive_number
for invalid_workers in 0 two '1;reboot'; do
  run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_ON=robot "LIGHTNAV_BUILD_PARALLEL_WORKERS=${invalid_workers}" --
  assert_status 2
  assert_log_lacks 'ssh'
done

current_test=robot_build_refuses_while_lightnav_runs
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_ON=robot FAKE_RUNNING_CONTAINERS=lightnav-nav-1 --
assert_status 1
assert_output_has 'lightnav containers are running'
assert_log_lacks 'bash -s'

current_test=refuses_a_robot_that_is_not_x86_64
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_ON=robot FAKE_ROBOT_ARCHITECTURE=aarch64 --
assert_status 1
assert_log_lacks 'bash -s'

current_test=local_build_on_x86_64_uses_plain_docker_build
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_ON=local LIGHTNAV_BUILD_MAKEFLAGS=-j4 LIGHTNAV_BUILD_PARALLEL_WORKERS=2 --
assert_status 0
assert_log_has 'docker build -f '
assert_log_has '--build-arg MAKEFLAGS=-j4'
assert_log_has '--build-arg COLCON_PARALLEL_WORKERS=2'
assert_log_lacks 'buildx build'
assert_log_has 'docker save lightnav:'
assert_log_has 'robot gunzip | docker load'
assert_log_lacks 'bash -s'

current_test=local_build_on_a_mac_is_refused
# CLAUDE.md: no docker build on the Mac. Refused before any git fetch, ssh or docker, whatever the architecture.
for mac_architecture in arm64 x86_64; do
  run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_ON=local FAKE_LOCAL_OS=Darwin "FAKE_LOCAL_ARCHITECTURE=${mac_architecture}" --
  assert_status 2
  assert_output_has 'not on a Mac'
  [ ! -s "$command_log" ] || fail "ssh or docker was called on a Mac (${mac_architecture})"
done
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_ON=local FAKE_LOCAL_OS=Darwin -- --dry-run
assert_status 2

current_test=local_build_on_arm64_linux_uses_buildx_for_amd64
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_ON=local FAKE_LOCAL_ARCHITECTURE=arm64 --
assert_status 0
assert_log_has 'docker buildx build --platform linux/amd64 --load'

current_test=local_build_on_arm64_linux_stops_without_amd64_platform
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_ON=local FAKE_LOCAL_ARCHITECTURE=arm64 FAKE_LOCAL_PLATFORMS=linux/arm64 --
assert_status 1
assert_output_has 'cannot build linux/amd64'
assert_log_lacks 'buildx build'
assert_log_lacks 'docker load'

current_test=dry_run_uses_no_ssh_and_no_docker
# A dry run still runs `git fetch origin` (so that it shows the commit a real run would deploy) and still needs a clean tree.
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_ON=robot -- --dry-run
assert_status 0
assert_output_has 'dry run'
assert_output_has 'no ssh, no docker'
assert_output_lacks 'nothing is contacted'
assert_output_has 'build on:    robot'
assert_output_has 'colcon parallel workers: 1'
[ ! -s "$command_log" ] || fail 'the dry run called ssh or docker'
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_HOST=build-machine LIGHTNAV_DRY_RUN=1 --
assert_status 0
[ ! -s "$command_log" ] || fail 'the dry run (environment variable) called ssh or docker'

current_test=ref_without_the_guide_is_installed_without_it
tar_file="$work_directory/sent-without-guide.tar"
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_HOST=build-machine "FAKE_TAR_FILE=${tar_file}" --
assert_status 0
assert_output_has 'has no docs/guide, so none was installed'
tar -tf "$tar_file" | grep -qx 'compose.yaml' || fail 'compose.yaml is not in the files sent to the robot'
! tar -tf "$tar_file" | grep -q '^docs' || fail 'docs were sent although the commit has no docs/guide'

current_test=guide_is_installed_next_to_compose_and_config
mkdir -p docs/guide
echo '# guide' > docs/guide/lightnav-guide.md
echo 'not part of the guide' > docs/other.md
git add docs
git -c user.name=test -c user.email=test@example.invalid commit --quiet -m 'add the guide'
git push --quiet origin develop
tar_file="$work_directory/sent-with-guide.tar"
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_HOST=build-machine "FAKE_TAR_FILE=${tar_file}" --
assert_status 0
assert_output_has 'docs/guide: installed in ~/lightnav/docs/guide'
tar -tf "$tar_file" | grep -qx 'docs/guide/lightnav-guide.md' || fail 'the guide is not in the files sent to the robot'
tar -tf "$tar_file" | grep -qx 'compose.yaml' || fail 'compose.yaml is not in the files sent with the guide'
tar -tf "$tar_file" | grep -qx 'config/robot.yaml' || fail 'config/robot.yaml is not in the files sent with the guide'
! tar -tf "$tar_file" | grep -q 'docs/other.md' || fail 'a file outside docs/guide was sent'
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_ON=robot -- --dry-run
assert_status 0
assert_output_has 'and docs/guide when'

current_test=dirty_working_tree_stops
echo dirty > "$work_directory/repository/untracked.txt"
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_ON=robot --
assert_status 1
run_deploy LIGHTNAV_ROBOT_HOST=robot LIGHTNAV_BUILD_ON=robot -- --dry-run
assert_status 1
rm "$work_directory/repository/untracked.txt"

if [ "$failure_count" -gt 0 ]; then
  echo "${failure_count} check(s) failed" >&2
  exit 1
fi
echo "deploy.sh tests passed"
