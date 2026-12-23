#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
SERVER_PY="${WS_DIR}/src/brain/tools/goalkeeper_web/server.py"

ROS_DISTRO="${ROS_DISTRO:-jazzy}"
set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash"
if [[ -f "${WS_DIR}/install/setup.bash" ]]; then
  source "${WS_DIR}/install/setup.bash"
fi
set -u

export PATH="${HOME}/.local/bin:${PATH}"
exec uv run --no-project --python /usr/bin/python3 "${SERVER_PY}" "$@"
