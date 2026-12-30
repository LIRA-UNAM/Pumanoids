#!/usr/bin/env bash
# Check and install all dependencies required to build and run the
# Pumanoids RoboCup demo in simulation mode (--sim) alongside PumaSim.

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd)"
REPO_ROOT="$(cd -- "$WS_ROOT/.." && pwd)"
PARENT_DIR="$(cd -- "$REPO_ROOT/.." && pwd)"

CHECK_ONLY=0
RUN_BUILD=1
SKIP_RERUN=0
SKIP_PUMASIM=0
PARALLEL_WORKERS=""
REQUESTED_DISTRO=""
REQUESTED_PYTHON=""
PUMASIM_DIR="${PUMASIM_ROOT:-}"
ONNX_PREFIX="${ONNXRUNTIME_ROOT:-/opt/onnxruntime}"
RERUN_PREFIX="${RERUN_SDK_PREFIX:-$HOME/.local/rerun_sdk}"
ONNX_VERSION="1.23.2"
RERUN_VERSION="0.20.3"

usage() {
  cat <<'EOF'
Usage: ./scripts/install_sim.sh [options]

Options:
  --check                  Diagnose what is missing without installing, building, or editing files.
  --ros-distro <name>      ROS 2 distro to check/use (jazzy or humble). Defaults to $ROS_DISTRO or auto-detect.
  --python <path>          System Python interpreter matching the ROS distro (default: /usr/bin/python3).
  --pumasim-dir <path>     Path to the PumaSim checkout (default: $PUMASIM_ROOT or ../../PumaSim).
  --onnx-prefix <path>     Target install prefix for ONNX Runtime C++ (default: /opt/onnxruntime).
  --rerun-prefix <path>    Target install prefix for Rerun C++ SDK (default: ~/.local/rerun_sdk).
  --no-build               Install/prepare dependencies but skip ./scripts/build.sh --sim.
  --skip-rerun             Skip Rerun C++ SDK and Viewer checks/installation.
  --skip-pumasim           Skip PumaSim uv sync check/execution.
  --parallel-workers <N>   Forward --parallel-workers N to ./scripts/build.sh --sim.
  -h, --help               Show this help message.
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --check)
      CHECK_ONLY=1
      shift
      ;;
    --ros-distro)
      REQUESTED_DISTRO="${2:?Missing value for --ros-distro}"
      shift 2
      ;;
    --python)
      REQUESTED_PYTHON="${2:?Missing value for --python}"
      shift 2
      ;;
    --pumasim-dir)
      PUMASIM_DIR="${2:?Missing path for --pumasim-dir}"
      shift 2
      ;;
    --onnx-prefix)
      ONNX_PREFIX="${2:?Missing path for --onnx-prefix}"
      shift 2
      ;;
    --rerun-prefix)
      RERUN_PREFIX="${2:?Missing path for --rerun-prefix}"
      shift 2
      ;;
    --no-build)
      RUN_BUILD=0
      shift
      ;;
    --skip-rerun)
      SKIP_RERUN=1
      shift
      ;;
    --skip-pumasim)
      SKIP_PUMASIM=1
      shift
      ;;
    --parallel-workers)
      PARALLEL_WORKERS="${2:?Missing value for --parallel-workers}"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

export PATH="$HOME/.local/bin:$PATH"

if (( EUID == 0 )); then
  SUDO=()
else
  if ! command -v sudo >/dev/null 2>&1; then
    echo "sudo is required when not running as root." >&2
    exit 1
  fi
  SUDO=(sudo)
fi

INSTALLED_ITEMS=()
VERIFIED_ITEMS=()
MISSING_ITEMS=()
ACTION_HINTS=()

info() { printf '[install_sim] %s\n' "$1"; }
mark_ok() {
  printf '  [OK]       %s\n' "$1"
  VERIFIED_ITEMS+=("$1")
}
mark_installed() {
  printf '  [INSTALLED] %s\n' "$1"
  INSTALLED_ITEMS+=("$1")
  VERIFIED_ITEMS+=("$1")
}
mark_missing() {
  printf '  [MISSING]  %s\n' "$1"
  MISSING_ITEMS+=("$1")
  if [[ -n "${2:-}" ]]; then
    printf '             -> %s\n' "$2"
    ACTION_HINTS+=("$2")
  fi
}

# ---------------------------------------------------------------------------
# 1. Detect and validate ROS 2 distro and matching Python interpreter
# ---------------------------------------------------------------------------
info "1/8 Checking ROS 2 distribution and compatible Python"

detect_ros_distro() {
  local cand
  if [[ -n "$REQUESTED_DISTRO" ]]; then
    if [[ -f "/opt/ros/${REQUESTED_DISTRO}/setup.bash" ]]; then
      echo "$REQUESTED_DISTRO"
      return 0
    fi
    return 1
  fi
  for cand in "${ROS_DISTRO:-}" jazzy humble; do
    if [[ -n "$cand" ]] && [[ -f "/opt/ros/${cand}/setup.bash" ]]; then
      echo "$cand"
      return 0
    fi
  done
  return 1
}

ROS_DISTRO_NAME="$(detect_ros_distro || true)"
if [[ -z "$ROS_DISTRO_NAME" ]]; then
  if [[ -n "$REQUESTED_DISTRO" ]]; then
    mark_missing "ROS 2 '${REQUESTED_DISTRO}' not found at /opt/ros/${REQUESTED_DISTRO}/setup.bash" \
      "Install ros-${REQUESTED_DISTRO}-desktop (or pass the installed distro with --ros-distro)"
  else
    mark_missing "No supported ROS 2 installation found under /opt/ros/{jazzy,humble}/setup.bash" \
      "Install ROS 2 Jazzy (Ubuntu 24.04) or ROS 2 Humble (Ubuntu 22.04) before running install_sim.sh"
  fi
  exit 1
fi

case "$ROS_DISTRO_NAME" in
  jazzy)
    EXPECTED_PY_MM="3.12"
    ;;
  humble)
    EXPECTED_PY_MM="3.10"
    ;;
  *)
    mark_missing "Unsupported ROS 2 distro '${ROS_DISTRO_NAME}' (expected jazzy or humble)" \
      "Use --ros-distro jazzy (Python 3.12) or --ros-distro humble (Python 3.10)"
    exit 1
    ;;
esac

set +u
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
set -u

ROS_PYTHON="${REQUESTED_PYTHON:-/usr/bin/python3}"
if [[ ! -x "$ROS_PYTHON" ]]; then
  mark_missing "Python interpreter not executable: ${ROS_PYTHON}" \
    "sudo apt-get install -y python3"
  exit 1
fi

PYTHON_VERSION="$("$ROS_PYTHON" --version)"
ACTUAL_PY_MM="${PYTHON_VERSION#Python }"
ACTUAL_PY_MM="${ACTUAL_PY_MM%.*}"
if [[ "$ACTUAL_PY_MM" != "$EXPECTED_PY_MM" ]]; then
  mark_missing "ROS 2 ${ROS_DISTRO_NAME} requires Python ${EXPECTED_PY_MM}, but ${ROS_PYTHON} is ${ACTUAL_PY_MM}" \
    "Pass the system Python ${EXPECTED_PY_MM} matching ROS ${ROS_DISTRO_NAME} via --python"
  exit 1
fi

mark_ok "ROS 2 ${ROS_DISTRO_NAME} + ${ROS_PYTHON} (Python ${ACTUAL_PY_MM})"

# ---------------------------------------------------------------------------
# 2. Check dpkg/apt state and install system + ROS packages
# ---------------------------------------------------------------------------
info "2/8 Checking build tools, system libraries, and ROS dependencies"

if [[ -n "$(find /var/lib/dpkg/updates -mindepth 1 -print -quit 2>/dev/null || true)" ]] ||
   { [[ $EUID -eq 0 ]] && [[ -n "$(dpkg --audit 2>&1)" ]]; }; then
  if (( CHECK_ONLY )); then
    mark_missing "dpkg has interrupted or pending package configurations" "sudo dpkg --configure -a"
  else
    info "Repairing interrupted dpkg state (sudo dpkg --configure -a)..."
    "${SUDO[@]}" dpkg --configure -a
  fi
fi

APT_PACKAGES=(
  build-essential
  cmake
  curl
  git
  unzip
  python3-colcon-common-extensions
  python3-rosdep
  python3-yaml
  libopencv-dev
  libpcl-dev
  libeigen3-dev
  libyaml-cpp-dev
  "ros-${ROS_DISTRO_NAME}-ament-index-cpp"
  "ros-${ROS_DISTRO_NAME}-tf2-ros"
  "ros-${ROS_DISTRO_NAME}-tf2-geometry-msgs"
  "ros-${ROS_DISTRO_NAME}-image-transport"
)

UPSTREAM_BT="${PARENT_DIR}/BoosterSoccerSim/.upstream/robocup_demo/install_${ROS_DISTRO_NAME}_full/behaviortree_cpp/share/behaviortree_cpp/cmake"
if dpkg-query -W -f='${db:Status-Abbrev}' "ros-${ROS_DISTRO_NAME}-behaviortree-cpp" 2>/dev/null | grep -q '^ii '; then
  APT_PACKAGES+=("ros-${ROS_DISTRO_NAME}-behaviortree-cpp")
elif [[ -d "${behaviortree_cpp_DIR:-}" ]] || [[ -d "/opt/ros/${ROS_DISTRO_NAME}/share/behaviortree_cpp" ]]; then
  mark_ok "BehaviorTree.CPP v4 (existing ROS/CMake prefix)"
elif [[ -d "$UPSTREAM_BT" ]]; then
  mark_ok "BehaviorTree.CPP v4 (${UPSTREAM_BT})"
elif apt-cache show "ros-${ROS_DISTRO_NAME}-behaviortree-cpp" >/dev/null 2>&1; then
  APT_PACKAGES+=("ros-${ROS_DISTRO_NAME}-behaviortree-cpp")
else
  mark_missing "BehaviorTree.CPP v4 (ros-${ROS_DISTRO_NAME}-behaviortree-cpp) not found in apt" \
    "Install BehaviorTree.CPP 4.x and export behaviortree_cpp_DIR=<prefix>/share/behaviortree_cpp/cmake"
fi

MISSING_APT=()
for pkg in "${APT_PACKAGES[@]}"; do
  if ! dpkg-query -W -f='${db:Status-Abbrev}' "$pkg" 2>/dev/null | grep -q '^ii '; then
    MISSING_APT+=("$pkg")
  fi
done

if (( ${#MISSING_APT[@]} == 0 )); then
  mark_ok "Required apt and ROS packages (${#APT_PACKAGES[@]} checked)"
else
  if (( CHECK_ONLY )); then
    mark_missing "Missing apt packages: ${MISSING_APT[*]}" \
      "sudo apt-get update && sudo apt-get install -y ${MISSING_APT[*]}"
  else
    info "Installing missing apt packages: ${MISSING_APT[*]}"
    "${SUDO[@]}" apt-get update
    "${SUDO[@]}" env DEBIAN_FRONTEND=noninteractive apt-get install -y "${MISSING_APT[@]}"
    mark_installed "System and ROS apt packages (${MISSING_APT[*]})"
  fi
fi

# ---------------------------------------------------------------------------
# 3. rosdep
# ---------------------------------------------------------------------------
info "3/8 Checking rosdep"

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  if (( CHECK_ONLY )); then
    mark_missing "rosdep is not initialized (/etc/ros/rosdep/sources.list.d/20-default.list)" \
      "sudo rosdep init && rosdep update"
  else
    "${SUDO[@]}" rosdep init
  fi
fi

if (( ! CHECK_ONLY )); then
  if [[ ! -d "$HOME/.ros/rosdep/sources.cache" ]]; then
    rosdep update
  fi
  (
    cd "$WS_ROOT"
    rosdep install --from-paths src --ignore-src -r -y
  )
  mark_ok "rosdep dependencies satisfied for demorobocup_ws/src"
elif command -v rosdep >/dev/null 2>&1 && [[ -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  if [[ -d "$HOME/.ros/rosdep/sources.cache" ]]; then
    mark_ok "rosdep initialized and cached"
  else
    mark_missing "rosdep cache missing ($HOME/.ros/rosdep/sources.cache)" "rosdep update"
  fi
fi

# ---------------------------------------------------------------------------
# 4. uv
# ---------------------------------------------------------------------------
info "4/8 Checking uv"

if command -v uv >/dev/null 2>&1; then
  mark_ok "uv ($(uv --version))"
else
  if (( CHECK_ONLY )); then
    mark_missing "uv not found in PATH or ~/.local/bin" \
      "curl -LsSf https://astral.sh/uv/install.sh | sh && export PATH=\"\$HOME/.local/bin:\$PATH\""
  else
    info "Installing uv..."
    curl -LsSf https://astral.sh/uv/install.sh | sh
    export PATH="$HOME/.local/bin:$PATH"
    mark_installed "uv ($(uv --version))"
  fi
fi

# ---------------------------------------------------------------------------
# 5. ONNX Runtime C++ and bundled ONNX models
# ---------------------------------------------------------------------------
info "5/8 Checking ONNX Runtime C++ (${ONNX_VERSION}) and vision ONNX models"

find_onnxruntime() {
  local cand
  for cand in \
    "${ONNXRUNTIME_ROOT:-}" \
    "$ONNX_PREFIX" \
    "/opt/onnxruntime" \
    "/usr/local" \
    "/usr" \
    "${PARENT_DIR}/BoosterSoccerSim/.upstream/onnxruntime-linux-x64-${ONNX_VERSION}"; do
    [[ -n "$cand" ]] || continue
    if [[ -f "${cand}/include/onnxruntime_cxx_api.h" || -f "${cand}/include/onnxruntime/onnxruntime_cxx_api.h" || -f "${cand}/include/core/session/onnxruntime_cxx_api.h" ]] &&
       [[ -e "${cand}/lib/libonnxruntime.so" || -e "${cand}/lib/libonnxruntime.so.1" ]]; then
      echo "$cand"
      return 0
    fi
  done
  return 1
}

FOUND_ONNX="$(find_onnxruntime || true)"
if [[ -n "$FOUND_ONNX" ]]; then
  export ONNXRUNTIME_ROOT="$FOUND_ONNX"
  mark_ok "ONNX Runtime C++ (${FOUND_ONNX})"
else
  if (( CHECK_ONLY )); then
    mark_missing "ONNX Runtime C++ (${ONNX_VERSION}) not found" \
      "Run ./scripts/install_sim.sh (or set ONNXRUNTIME_ROOT to folder containing include/ and lib/)"
  else
    if [[ -e "$ONNX_PREFIX" ]] &&
       { [[ ! -d "$ONNX_PREFIX" ]] || [[ -n "$(find "$ONNX_PREFIX" -mindepth 1 -maxdepth 1 -print -quit)" ]]; }; then
      echo "ONNX Runtime install prefix is in use: $ONNX_PREFIX. Choose an empty directory with --onnx-prefix." >&2
      exit 1
    fi
    ARCH="$(uname -m)"
    case "$ARCH" in
      x86_64|amd64)
        ORT_GH_ARCH="x64"
        ORT_NUGET_RID="linux-x64"
        ;;
      aarch64|arm64)
        ORT_GH_ARCH="aarch64"
        ORT_NUGET_RID="linux-arm64"
        ;;
      *)
        echo "Unsupported CPU architecture for automatic ONNX Runtime download: ${ARCH}" >&2
        exit 1
        ;;
    esac

    TMP_ORT="$(mktemp -d)"
    LOCAL_ORT_TGZ="${PARENT_DIR}/BoosterSoccerSim/.upstream/robocup_demo/third_party/onnxruntime-linux-${ORT_GH_ARCH}-${ONNX_VERSION}.tgz"

    if [[ -f "$LOCAL_ORT_TGZ" ]] && gzip -tq "$LOCAL_ORT_TGZ" >/dev/null 2>&1; then
      info "Installing ONNX Runtime ${ONNX_VERSION} from local archive..."
      tar -xzf "$LOCAL_ORT_TGZ" -C "$TMP_ORT"
      "${SUDO[@]}" mkdir -p "$ONNX_PREFIX"
      "${SUDO[@]}" cp -a "${TMP_ORT}"/onnxruntime-linux-"${ORT_GH_ARCH}"-"${ONNX_VERSION}"/* "$ONNX_PREFIX/"
    else
      GH_URL="https://github.com/microsoft/onnxruntime/releases/download/v${ONNX_VERSION}/onnxruntime-linux-${ORT_GH_ARCH}-${ONNX_VERSION}.tgz"
      if curl -fsSL -o "${TMP_ORT}/ort.tgz" "$GH_URL" 2>/dev/null && gzip -tq "${TMP_ORT}/ort.tgz" >/dev/null 2>&1; then
        info "Installing ONNX Runtime ${ONNX_VERSION} from GitHub Releases..."
        tar -xzf "${TMP_ORT}/ort.tgz" -C "$TMP_ORT"
        "${SUDO[@]}" mkdir -p "$ONNX_PREFIX"
        "${SUDO[@]}" cp -a "${TMP_ORT}"/onnxruntime-linux-"${ORT_GH_ARCH}"-"${ONNX_VERSION}"/* "$ONNX_PREFIX/"
      else
        NUGET_URL="https://api.nuget.org/v3-flatcontainer/microsoft.ml.onnxruntime/${ONNX_VERSION}/microsoft.ml.onnxruntime.${ONNX_VERSION}.nupkg"
        info "Installing official Microsoft.ML.OnnxRuntime ${ONNX_VERSION} C++ package from NuGet..."
        curl -fsSL -o "${TMP_ORT}/ort.nupkg" "$NUGET_URL"
        unzip -q "${TMP_ORT}/ort.nupkg" "build/native/include/*" "runtimes/${ORT_NUGET_RID}/native/*" -d "${TMP_ORT}/unpack"
        "${SUDO[@]}" mkdir -p "${ONNX_PREFIX}/include" "${ONNX_PREFIX}/lib"
        "${SUDO[@]}" cp -a "${TMP_ORT}/unpack/build/native/include/." "${ONNX_PREFIX}/include/"
        "${SUDO[@]}" cp -a "${TMP_ORT}/unpack/runtimes/${ORT_NUGET_RID}/native/." "${ONNX_PREFIX}/lib/"
        if [[ -f "${ONNX_PREFIX}/lib/libonnxruntime.so" && ! -e "${ONNX_PREFIX}/lib/libonnxruntime.so.1" ]]; then
          "${SUDO[@]}" ln -sf libonnxruntime.so "${ONNX_PREFIX}/lib/libonnxruntime.so.1"
        fi
      fi
    fi

    rm -rf "$TMP_ORT"
    export ONNXRUNTIME_ROOT="$ONNX_PREFIX"
    mark_installed "ONNX Runtime C++ ${ONNX_VERSION} in ${ONNX_PREFIX}"
  fi
fi

# Verify both default ONNX simulation models used by vision/launch/launch.py
for model_rel in "src/vision/model/yolov8_det_sim.onnx" "src/vision/model/yolov8_seg_sim.onnx"; do
  model_path="${WS_ROOT}/${model_rel}"
  if [[ ! -f "$model_path" ]]; then
    mark_missing "Missing ONNX model: ${model_path}" \
      "Restore or pull ${model_rel} (e.g. git lfs pull)"
  elif head -c 64 "$model_path" 2>/dev/null | grep -aq '^version https://git-lfs.github.com/spec/v1'; then
    mark_missing "ONNX model is an unhydrated Git LFS pointer: ${model_path}" \
      "git -C \"${REPO_ROOT}\" lfs pull"
  elif [[ "$(wc -c < "$model_path")" -lt 100000 ]]; then
    mark_missing "ONNX model appears truncated/invalid: ${model_path}" \
      "Re-download or check ${model_rel}"
  else
    mark_ok "ONNX model $(basename "$model_rel") ($(du -h "$model_path" | cut -f1))"
  fi
done

# ---------------------------------------------------------------------------
# 6. Public Booster SDK headers
# ---------------------------------------------------------------------------
info "6/8 Checking public booster_robotics_sdk headers"

find_booster_headers() {
  local cand
  for cand in \
    "${BOOSTER_SDK_INCLUDE_DIR:-}" \
    "/usr/local/include" \
    "/usr/include" \
    "${PARENT_DIR}/booster_robotics_sdk/include" \
    "${PARENT_DIR}/BoosterSoccerSim/.upstream/booster_robotics_sdk/include"; do
    [[ -n "$cand" ]] || continue
    if [[ -f "${cand}/booster/robot/b1/b1_api_const.hpp" ]]; then
      echo "$cand"
      return 0
    fi
  done
  return 1
}

FOUND_BOOSTER_INC="$(find_booster_headers || true)"
if [[ -n "$FOUND_BOOSTER_INC" ]]; then
  export BOOSTER_SDK_INCLUDE_DIR="$FOUND_BOOSTER_INC"
  mark_ok "Public Booster SDK headers (${FOUND_BOOSTER_INC}/booster/robot/b1/b1_api_const.hpp)"
else
  if (( CHECK_ONLY )); then
    mark_missing "Missing public Booster SDK header booster/robot/b1/b1_api_const.hpp" \
      "Run ./scripts/install_sim.sh (or set BOOSTER_SDK_INCLUDE_DIR=/path/to/booster_robotics_sdk/include)"
  else
    TMP_SDK="$(mktemp -d)"
    info "Cloning public headers from BoosterRobotics/booster_robotics_sdk..."
    git clone --depth 1 https://github.com/BoosterRobotics/booster_robotics_sdk.git "$TMP_SDK/sdk"
    "${SUDO[@]}" mkdir -p /usr/local/include
    "${SUDO[@]}" cp -a "$TMP_SDK/sdk/include/booster" /usr/local/include/
    rm -rf "$TMP_SDK"
    export BOOSTER_SDK_INCLUDE_DIR="/usr/local/include"
    mark_installed "Public Booster SDK headers in /usr/local/include/booster"
  fi
fi

# ---------------------------------------------------------------------------
# 7. Rerun C++ SDK + Rerun Viewer (0.20.3)
# ---------------------------------------------------------------------------
info "7/8 Checking Rerun C++ SDK (${RERUN_VERSION}) and Rerun Viewer"

if (( ! SKIP_RERUN )); then
  find_rerun_sdk() {
    local cand ver_file
    for cand in \
      "${RERUN_SDK_PREFIX:-}" \
      "$RERUN_PREFIX" \
      "/opt/rerun_sdk" \
      "$HOME/.local/rerun_sdk" \
      "/usr/local"; do
      [[ -n "$cand" ]] || continue
      ver_file="${cand}/lib/cmake/rerun_sdk/rerun_sdkConfigVersion.cmake"
      if [[ -f "${cand}/lib/cmake/rerun_sdk/rerun_sdkConfig.cmake" ]] &&
         [[ -f "$ver_file" ]] &&
         grep -q "set(PACKAGE_VERSION \"${RERUN_VERSION}\")" "$ver_file"; then
        echo "$cand"
        return 0
      fi
    done
    return 1
  }

  FOUND_RERUN="$(find_rerun_sdk || true)"
  if [[ -n "$FOUND_RERUN" ]]; then
    export RERUN_SDK_PREFIX="$FOUND_RERUN"
    mark_ok "Rerun C++ SDK ${RERUN_VERSION} (${FOUND_RERUN})"
  else
    if (( CHECK_ONLY )); then
      mark_missing "Rerun C++ SDK ${RERUN_VERSION} not found" \
        "Run ./scripts/install_sim.sh (or bash ../beijing/scripts/install_rerun_cpp.sh)"
    else
      export RERUN_SDK_PREFIX="$RERUN_PREFIX"
      info "Installing Rerun C++ SDK ${RERUN_VERSION} into ${RERUN_SDK_PREFIX}..."
      bash "${REPO_ROOT}/beijing/scripts/install_rerun_cpp.sh"
      mark_installed "Rerun C++ SDK ${RERUN_VERSION} in ${RERUN_SDK_PREFIX}"
    fi
  fi

  if command -v uv >/dev/null 2>&1; then
    if (( CHECK_ONLY )); then
      RERUN_CLI_VER="$(uvx --offline --python "$ROS_PYTHON" --from "rerun-sdk==${RERUN_VERSION}" rerun --version 2>/dev/null | head -n1 || true)"
      if [[ "$RERUN_CLI_VER" == *"${RERUN_VERSION}"* ]]; then
        mark_ok "Rerun Viewer via uv (${RERUN_CLI_VER})"
      else
        mark_missing "Rerun Viewer ${RERUN_VERSION} not yet cached in uv" \
          "uvx --python ${ROS_PYTHON} --from rerun-sdk==${RERUN_VERSION} rerun --version"
      fi
    else
      RERUN_CLI_VER="$(uvx --python "$ROS_PYTHON" --from "rerun-sdk==${RERUN_VERSION}" rerun --version 2>/dev/null | head -n1 || true)"
      if [[ "$RERUN_CLI_VER" == *"${RERUN_VERSION}"* ]]; then
        mark_ok "Rerun Viewer via uv (${RERUN_CLI_VER})"
      else
        mark_missing "Failed to run Rerun Viewer ${RERUN_VERSION} via uvx" \
          "uvx --python ${ROS_PYTHON} --from rerun-sdk==${RERUN_VERSION} rerun --version"
      fi
    fi
  fi
else
  info "  [SKIPPED] Rerun check/install skipped (--skip-rerun)"
fi

# ---------------------------------------------------------------------------
# 8. PumaSim uv sync + build profile check + colcon build --sim + overlay check
# ---------------------------------------------------------------------------
info "8/8 Checking PumaSim, workspace build profile, and overlay"

if [[ -z "$PUMASIM_DIR" ]] && [[ -d "${PARENT_DIR}/PumaSim" ]]; then
  PUMASIM_DIR="${PARENT_DIR}/PumaSim"
fi

verify_pumasim_python() {
  [[ -x "${PUMASIM_DIR}/.venv/bin/python" ]] &&
    PYTHONDONTWRITEBYTECODE=1 uv run --project "$PUMASIM_DIR" --locked --no-sync \
      --python "$ROS_PYTHON" python -c 'import mujoco, rclpy' >/dev/null 2>&1
}

if (( ! SKIP_PUMASIM )); then
  if [[ -n "$PUMASIM_DIR" ]] && [[ -f "${PUMASIM_DIR}/pyproject.toml" ]]; then
    if verify_pumasim_python; then
      mark_ok "PumaSim .venv synced with Python ${ACTUAL_PY_MM} (mujoco + rclpy OK at ${PUMASIM_DIR})"
    else
      if (( CHECK_ONLY )); then
        mark_missing "PumaSim .venv not synced with ROS Python ${ACTUAL_PY_MM} (${PUMASIM_DIR})" \
          "cd \"${PUMASIM_DIR}\" && source /opt/ros/${ROS_DISTRO_NAME}/setup.bash && uv sync --locked --python ${ROS_PYTHON}"
      else
        info "Syncing PumaSim at ${PUMASIM_DIR} using ${ROS_PYTHON}..."
        (
          cd "$PUMASIM_DIR"
          uv sync --locked --python "$ROS_PYTHON"
        )
        if verify_pumasim_python; then
          mark_installed "PumaSim uv environment synced (${PUMASIM_DIR})"
        else
          mark_missing "PumaSim .venv still cannot import mujoco and rclpy" \
            "cd \"${PUMASIM_DIR}\" && source /opt/ros/${ROS_DISTRO_NAME}/setup.bash && uv sync --locked --python ${ROS_PYTHON}"
        fi
      fi
    fi
  else
    mark_missing "PumaSim directory not found" \
      "Clone PumaSim (branch full_ros2topic) and rerun with --pumasim-dir /path/to/PumaSim (or --skip-pumasim)"
  fi
else
  info "  [SKIPPED] PumaSim sync skipped (--skip-pumasim)"
fi

# Detect mismatched physical/non-sim CMake cache without deleting build/install/log automatically
PROFILE_MISMATCH=0
BRAIN_CACHE="${WS_ROOT}/build/brain/CMakeCache.txt"
VISION_CACHE="${WS_ROOT}/build/vision/CMakeCache.txt"
if [[ -f "$BRAIN_CACHE" ]]; then
  if grep -q '^PUMASIM_SIMULATION_PROFILE:BOOL=OFF$' "$BRAIN_CACHE" ||
     grep -q '^ENABLE_BOOSTER_INTERNAL_SDK:BOOL=ON$' "$BRAIN_CACHE" ||
     { (( ! SKIP_RERUN )) && grep -q '^ENABLE_RERUN:BOOL=OFF$' "$BRAIN_CACHE"; }; then
    PROFILE_MISMATCH=1
  fi
fi
if [[ -f "$VISION_CACHE" ]]; then
  if grep -q '^ENABLE_ONNX:BOOL=OFF$' "$VISION_CACHE" ||
     grep -q '^ENABLE_TENSORRT:BOOL=ON$' "$VISION_CACHE"; then
    PROFILE_MISMATCH=1
  fi
fi

if (( PROFILE_MISMATCH )); then
  mark_missing "Existing build/ matches a different build profile (e.g. hardware robot or Rerun disabled)" \
    "Start a fresh shell, source /opt/ros/${ROS_DISTRO_NAME}/setup.bash, and clean manually: cd \"${WS_ROOT}\" && rm -rf build install log"
  if (( ! CHECK_ONLY && RUN_BUILD )); then
    echo "Refusing to auto-clean workspace artifacts; clean manually and rerun ./scripts/install_sim.sh." >&2
    exit 1
  fi
fi

verify_overlay() {
  local ok_flag=1
  if [[ ! -f "${WS_ROOT}/install/setup.bash" ]]; then
    mark_missing "Workspace overlay not built yet (${WS_ROOT}/install/setup.bash)" \
      "cd \"${WS_ROOT}\" && ./scripts/build.sh --sim"
    return 1
  fi

  (
    set +u
    # shellcheck disable=SC1090
    source "/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
    # shellcheck disable=SC1091
    source "${WS_ROOT}/install/setup.bash"
    set -u

    for pkg in pumasim_booster_bridge brain vision game_controller; do
      ros2 pkg prefix "$pkg" >/dev/null 2>&1 || exit 10
    done
    for bin_path in \
      "$(ros2 pkg prefix pumasim_booster_bridge)/lib/pumasim_booster_bridge/booster_bridge" \
      "$(ros2 pkg prefix pumasim_booster_bridge)/lib/pumasim_booster_bridge/match_supervisor" \
      "$(ros2 pkg prefix brain)/lib/brain/brain_node" \
      "$(ros2 pkg prefix vision)/lib/vision/vision_node" \
      "$(ros2 pkg prefix game_controller)/lib/game_controller/game_controller_node"; do
      [[ -x "$bin_path" ]] || exit 11
    done
    if command -v uv >/dev/null 2>&1; then
      uv run --no-project --python "$ROS_PYTHON" python3 -c \
        "import rclpy, booster_interface.msg, booster_msgs.msg, game_controller_interface.msg, vision_interface.msg" >/dev/null 2>&1 || exit 12
    fi
  ) || ok_flag=0

  if (( ok_flag == 0 )); then
    mark_missing "Overlay verification failed (missing package, executable, or ROS/Booster Python bindings)" \
      "cd \"${WS_ROOT}\" && ./scripts/build.sh --sim"
    return 1
  fi
  mark_ok "Overlay loads cleanly (pumasim_booster_bridge, brain, vision, game_controller + uv ROS imports)"

  if [[ -f "$BRAIN_CACHE" ]] && (( ! SKIP_RERUN )); then
    if grep -q '^ENABLE_RERUN:BOOL=ON$' "$BRAIN_CACHE"; then
      mark_ok "brain compiled with ENABLE_RERUN=ON (Rerun SDK ${RERUN_VERSION})"
    else
      mark_missing "brain compiled with ENABLE_RERUN=OFF" \
        "Install Rerun C++ SDK ${RERUN_VERSION} and rebuild: rm -rf build/brain && ./scripts/build.sh --sim"
    fi
  fi
  if [[ -f "$VISION_CACHE" ]]; then
    if grep -q '^ENABLE_ONNX:BOOL=ON$' "$VISION_CACHE"; then
      mark_ok "vision compiled with ENABLE_ONNX=ON"
    else
      mark_missing "vision compiled without ENABLE_ONNX=ON" \
        "Clean build/vision and rebuild: rm -rf build/vision && ./scripts/build.sh --sim"
    fi
  fi
}

if (( CHECK_ONLY )); then
  verify_overlay || true
else
  if (( RUN_BUILD )); then
    if (( ${#MISSING_ITEMS[@]} > 0 )); then
      echo ""
      echo "[install_sim] Aborting build because prerequisites are still missing." >&2
      exit 1
    fi
    info "Building demorobocup_ws with ./scripts/build.sh --sim..."
    BUILD_ARGS=(--sim)
    if [[ -n "$PARALLEL_WORKERS" ]]; then
      BUILD_ARGS+=(--parallel-workers "$PARALLEL_WORKERS")
    fi
    "${SCRIPT_DIR}/build.sh" "${BUILD_ARGS[@]}"
    mark_installed "Workspace built via ./scripts/build.sh --sim"
  fi
  verify_overlay || true
fi

# ---------------------------------------------------------------------------
# Summary
# ---------------------------------------------------------------------------
echo ""
echo "==================== install_sim.sh summary ===================="
echo "Installed / updated (${#INSTALLED_ITEMS[@]}):"
if (( ${#INSTALLED_ITEMS[@]} == 0 )); then
  echo "  - (none; reused existing setup)"
else
  for item in "${INSTALLED_ITEMS[@]}"; do echo "  - $item"; done
fi
echo "Verified (${#VERIFIED_ITEMS[@]}):"
for item in "${VERIFIED_ITEMS[@]}"; do echo "  - $item"; done
echo "Missing / attention needed (${#MISSING_ITEMS[@]}):"
if (( ${#MISSING_ITEMS[@]} == 0 )); then
  echo "  - (none)"
else
  for item in "${MISSING_ITEMS[@]}"; do echo "  - $item"; done
  if (( ${#ACTION_HINTS[@]} > 0 )); then
    echo "Suggested commands:"
    for hint in "${ACTION_HINTS[@]}"; do echo "  $hint"; done
  fi
fi
echo "================================================================"

if (( ${#MISSING_ITEMS[@]} > 0 )); then
  exit 1
fi

echo ""
echo "Note: environment exports inside a script do not persist in your current shell."
echo "In each new terminal, source ROS 2 and the workspace overlay:"
echo "  source /opt/ros/${ROS_DISTRO_NAME}/setup.bash"
echo "  source ${WS_ROOT}/install/setup.bash"
echo "See ${WS_ROOT}/SIMULATION.md for full run, scenario, and Rerun commands."
