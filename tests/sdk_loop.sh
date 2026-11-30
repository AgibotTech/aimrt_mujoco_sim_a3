#!/usr/bin/env bash
# Run the plant and controller in their own Linux IPC/network namespaces.
set -eo pipefail
case ${1:-} in
  --isolated)
    mount --make-rprivate /
    mount -t tmpfs tmpfs /dev/shm
    mount -t tmpfs tmpfs /tmp
    ip link set lo up
    shift ;;
  --ci-container)
    [[ -f /.dockerenv && ${GITHUB_ACTIONS:-false} == true ]] || exit 2
    shift ;;
  *) exec unshare -Urminpf --mount-proc "$0" --isolated "$@" ;;
esac
robot=${1:-a3}
mode=${2:-walk}
case "$robot" in
  a3) launcher=start_t3d0.sh ;;
  a3_ultra) launcher=start_t3d0_ultra.sh ;;
  *) echo "Expected a3 or a3_ultra" >&2; exit 2 ;;
esac
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=82
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
bin="$PWD/build/install/bin"
export LD_LIBRARY_PATH="$bin:$bin/../lib:${LD_LIBRARY_PATH:-}"
source "$bin/../share/mujoco_sim_msgs/local_setup.bash"
env --default-signal=TERM --default-signal=INT "$bin/$launcher" flat headless --wait-for-commands &
plant=$!
trap 'kill -TERM "$plant" 2>/dev/null || true; wait "$plant" || true' EXIT
package=${SONIC_A3_PACKAGE:-"$PWD/../sonic_for_a3/gear_sonic_deploy/dist/a3_deploy_x86_64"}
options=()
if [[ $robot == a3_ultra ]]; then
  options+=(--o10)
fi
/usr/bin/python3 tests/sdk_scenario.py "$package" "$mode" "${options[@]}"
