#!/usr/bin/env bash
# Only the PX4 Gazebo world/model launcher is sourced, never the SITL flight stack.
set -eo pipefail
cd -- "$(dirname -- "$(realpath -- "${BASH_SOURCE[0]}")")/../.."
case "${1:-}" in
    --check|/dev/*) ;;
    *) echo "usage: $0 --check | /dev/<serial-device>" >&2; exit 2 ;;
esac
[[ $# == 1 ]] || exit 2
device=$1
export PX4_SIM_MODEL=${PX4_SIM_MODEL:-gz_x500}
if [[ ! $PX4_SIM_MODEL =~ ^gz_[[:alnum:]_]+$ ]]; then
    echo "Invalid Gazebo model name" >&2; exit 2
fi
model=${PX4_SIM_MODEL#gz_}
if [[ $device != --check ]]; then
    device=$(realpath -e "$device")
    [[ $device =~ ^/dev/(tty[^/]+|pts/[0-9]+)$ && -c $device && -r $device && -w $device ]] ||
        { echo "Expected an accessible serial device" >&2; exit 2; }
fi
if [[ -r /opt/ros/jazzy/setup.bash ]]; then source /opt/ros/jazzy/setup.bash; fi
export GZ_DISTRO=harmonic
command -v gz >/dev/null
host="$PWD/Tools/kty/hitl"
out="$PWD/build/kty_hitl_host"
mkdir -p "$out"
# Generate from the same pinned PX4 dialect, without a global pip install.
mav="$PWD/src/modules/mavlink/mavlink"
tmp=$(mktemp -d "$out/gen.XXXXXX")
trap 'rm -f "$tmp/kty_mav.py"; rmdir "$tmp"' EXIT
PYTHONPATH="$mav" /usr/bin/python3 "$mav/pymavlink/tools/mavgen.py" --lang Python3 \
    --wire-protocol 2.0 --output "$tmp/kty_mav" "$mav/message_definitions/v1.0/common.xml" > "$out/generator.log"
mv "$tmp/kty_mav.py" "$out/"
rmdir "$tmp"
trap - EXIT
export PYTHONPATH="$out:${PYTHONPATH:-}"
export PX4_GZ_MODELS="$PWD/Tools/simulation/gz/models"
export PX4_GZ_WORLDS="$PWD/Tools/simulation/gz/worlds"
export GZ_SIM_RESOURCE_PATH="$PX4_GZ_MODELS:$PX4_GZ_WORLDS:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SERVER_CONFIG_PATH="$out/kty_server.config"
cmake -Dgz_server_config="$GZ_SIM_SERVER_CONFIG_PATH" -P src/modules/simulation/gz_bridge/kty_server.cmake
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/build/px4_sitl_kty/src/modules/simulation/gz_plugins:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
[[ -f $PX4_GZ_MODELS/$model/model.sdf && -f $PX4_GZ_WORLDS/default.sdf && -r $GZ_SIM_SERVER_CONFIG_PATH ]]
# The supported profiles have no camera. Omit only the optional video plugin in this
# launcher, without changing the stock server configuration or any SITL run.
cfg=$(mktemp "$out/server.XXXXXX")
sed '/filename="libGstCameraSystem.so"/d' "$GZ_SIM_SERVER_CONFIG_PATH" > "$cfg"
export GZ_SIM_SERVER_CONFIG_PATH="$out/$model-server.config"
mv "$cfg" "$GZ_SIM_SERVER_CONFIG_PATH"
# Validate the bridge adapter before launching a world or opening a port.
PYTHONPATH="$host:$PYTHONPATH" /usr/bin/python3 -c 'import bridge'
if [[ $device == --check ]]; then
    exec /usr/bin/python3 "$host/test_hitl.py"
fi
# Never attach to another session or load a user model, world or speed override.
export GZ_PARTITION="kty_hitl_${UID}_$$" GZ_IP=127.0.0.1
export PX4_GZ_WORLD=default px4_instance=0
unset PX4_GZ_STANDALONE PX4_GZ_MODEL_NAME PX4_GZ_MODEL_POSE PX4_SIM_SPEED_FACTOR
unset PX4_HOME_LAT PX4_HOME_LON PX4_HOME_ALT
export PX4_GZ_NO_FOLLOW=1
# Run the upstream rc in a clean cwd: it optionally sources a nearby gz_env.sh.
root=$PWD
cd "$out"
[[ ! -e ./gz_env.sh && ! -e ../gz_env.sh ]] || { echo "Unexpected gz_env.sh in build" >&2; exit 2; }
cleanup() {
    local pids
    pids=$(jobs -pr)
    if [[ -n "$pids" ]]; then
        kill -TERM $pids 2>/dev/null || :
        wait || :
    fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
# Native rc launches gz sim and inserts the selected model. Consume its exact world/model
# arguments here instead of starting the PX4 POSIX uORB module.
gz_bridge() {
    [[ "$*" == "start -w default -n ${PX4_SIM_MODEL#gz_}_0" ]] || exit 2
    /usr/bin/python3 -u "$host/bridge.py" "$device" "$3" "$5" &
    link_pid=$!
    rc=0
    wait -n || rc=$?
    exit "$rc"
}
# The native script uses an empty grep result to start a fresh world.
set +o pipefail
source "$root/ROMFS/px4fmu_common/init.d-posix/px4-rc.gzsim"
