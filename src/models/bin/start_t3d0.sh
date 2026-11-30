#!/usr/bin/env bash
set -e
# Keep the background PID when setsid execs each child.
set +m
cd "$(dirname "${BASH_SOURCE[0]}")"
robot=a3
# Accept the model argument used by earlier launch commands.
case ${1:-} in a3|a3_ultra) robot=$1; shift ;; esac
scene=${1:-flat}
display=${2:-viewer}
if (( $# > 3 )); then echo "Too many launcher arguments" >&2; exit 2; fi
case "$scene" in flat|thin_obstacle) ;; *) echo "Expected flat or thin_obstacle" >&2; exit 2 ;; esac
case "$display" in viewer|studio|headless) ;; *) echo "Expected viewer, studio or headless" >&2; exit 2 ;; esac
config_edits=(-e "s@/flat.xml@/$scene.xml@")
if [[ $robot == a3_ultra && -n ${A3_HAND_HTTP_PORT:-} ]]; then
  port=$A3_HAND_HTTP_PORT
  if [[ ! $port =~ ^[1-9][0-9]{0,4}$ ]] || (( port > 65535 )); then
    echo "A3_HAND_HTTP_PORT must be an integer from 1 to 65535" >&2
    exit 2
  fi
  config_edits+=(-e "s/listen_port: 56422/listen_port: $port/")
fi
if [[ $display != viewer ]]; then config_edits+=(-e 's/^  headless: false$/  headless: true/'); fi
case ${3:-} in
  '') ;;
  --wait-for-commands) config_edits+=(-e 's/wait_for_commands: false/wait_for_commands: true/') ;;
  *) echo "Expected optional --wait-for-commands" >&2; exit 2 ;;
esac
export LD_LIBRARY_PATH="$PWD:$PWD/../lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
for package in ros2_plugin_proto aimrt_msgs joint_msgs mujoco_sim_msgs; do
  source "../share/$package/local_setup.bash"
done

runtime=$(mktemp -d)
config="$runtime/plant.yaml"
cleanup() {
  trap '' INT TERM
  if [[ -n $plant ]]; then kill -TERM "$plant" 2>/dev/null || true; wait "$plant" || true; fi
  if [[ -n $studio ]]; then kill -TERM "$studio" 2>/dev/null || true; wait "$studio" || true; fi
  if [[ -n $roudi ]]; then kill -TERM "$roudi" 2>/dev/null || true; wait "$roudi" || true; fi
  rm -f "$config" "$runtime/plant" "$runtime/viewer" "$runtime"/temp_cfg_file_for_*.yaml
  rmdir "$runtime"
}
plant=
studio=
roudi=
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
unset A3_STUDIO_SOCKET_DIR
if [[ $display == studio ]]; then
  python=${A3_STUDIO_PYTHON:-"$PWD/../../../.venv-studio/bin/python"}
  if [[ ! -x $python ]]; then
    echo "Install Studio with ./tools/install_sim.sh --studio or set A3_STUDIO_PYTHON." >&2
    exit 1
  fi
  export A3_STUDIO_SOCKET_DIR="$runtime"

fi
if ! pgrep -x iox-roudi >/dev/null; then
  # Only the launcher receives terminal Ctrl+C. RouDi must remain available
  # until AimRT has finished unregistering its iceoryx runtime.
  setsid ./iox-roudi &
  roudi=$!
  sleep 1
  kill -0 "$roudi"
fi
# AimRT otherwise writes both models' module configs to the same cfg/tmp file.
export A3_SIM_CONFIG_DIR="$runtime"
sed "${config_edits[@]}" -e '/^aimrt:$/a\  configurator: {temp_cfg_path: "${A3_SIM_CONFIG_DIR}"}' "cfg/${robot}_t3d0.yaml" >"$config"
setsid ./aimrt_main --cfg_file_path="$config" &
plant=$!
if [[ $display == studio ]]; then
  # Use the Studio wheel's Filament-enabled libmujoco, separate from the plant's native build.
  setsid env -u LD_LIBRARY_PATH -u PYTHONPATH "$python" -I ./studio_viewer.py "cfg/model/$robot/$scene.xml" "$runtime" &
  studio=$!
  wait -n "$studio" "$plant"
else
  wait "$plant"
  plant=
fi
