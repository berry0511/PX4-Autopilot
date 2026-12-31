#!/usr/bin/env bash
# Run the stock PX4 Gazebo target on this computer, not a HIL connection.
set -eo pipefail
cd -- "$(dirname -- "$(realpath -- "${BASH_SOURCE[0]}")")/../.."
target=${1:-${PX4_SIM_MODEL:-gz_x500}}
if [[ $# -gt 1 || ! $target =~ ^gz_[[:alnum:]_]+$ ]]; then
    echo 'Usage: [HEADLESS=1] Tools/kty/gazebo.sh [gz_model[_world]]' >&2
    exit 2
fi
if [[ -r /opt/ros/jazzy/setup.bash ]]; then
    source /opt/ros/jazzy/setup.bash
fi
export GZ_DISTRO=harmonic
if [[ -n "${KTY_BUILD_ENV:-}" ]]; then
    export PATH="$KTY_BUILD_ENV/bin:$PATH"
elif [[ -r build/px4_sitl_kty/CMakeCache.txt ]]; then
    python_path=$(sed -n 's/^PYTHON_EXECUTABLE:FILEPATH=//p' build/px4_sitl_kty/CMakeCache.txt)
    if [[ -x "$python_path" ]]; then
        export PATH="$(dirname -- "$python_path"):$PATH"
    fi
fi
for tool in gz make cmake ninja; do
    command -v "$tool" >/dev/null || { echo "Missing tool: $tool" >&2; exit 1; }
done
exec make px4_sitl_kty "$target"
