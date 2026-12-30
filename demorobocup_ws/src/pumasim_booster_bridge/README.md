# `pumasim_booster_bridge`

ROS 2 translation bridge in `Pumanoids/demorobocup_ws` connecting PumaSim's generic per-robot ROS 2 interfaces to the Booster RoboCup demo (`vision`, `brain`, `game_controller`).

See the [simulation guide](../../SIMULATION.md) for complete build and run
commands, scenario pairings, localization and Rerun.

## Responsibility Split

- **PumaSim (`restructuring_world`)** exposes only generic simulator interfaces:
  - `/clock` (`rosgraph_msgs/msg/Clock`)
  - `/<robot>/ground_truth/odom` (`nav_msgs/msg/Odometry`)
  - `/<robot>/odom` (`nav_msgs/msg/Odometry`)
  - `/<robot>/joint_states` (`sensor_msgs/msg/JointState`, including K1 passive ankle pitch/roll)
  - `/<robot>/imu/data` (`sensor_msgs/msg/Imu`)
  - `/<robot>/head_pose` (`geometry_msgs/msg/PoseStamped`, `<robot>/base_link` -> `<robot>/<head_body>`)
  - `/<robot>/camera/image_raw`, `/<robot>/camera/camera_info`, optional `/<robot>/camera/depth/image_raw`, `/tf`
  - Subscriptions: `/<robot>/cmd_vel` (`geometry_msgs/msg/Twist`), `/<robot>/joint_targets` (`sensor_msgs/msg/JointState`)
- **`pumasim_booster_bridge`** performs all Booster-specific protocol translation:
  - `/<robot>/ground_truth/localization` (`booster_interface/msg/Odometer`): field pose as `x, y, theta`, with heading wrapped in `(-pi, pi]`. Uses `/<robot>/ground_truth/team_odom` once the first team-frame sample arrives and uses `/<robot>/ground_truth/odom` before that. The global topic remains the fixed-world reference. This pose is separate from `odometer_state`.
  - `odometer_state` (`booster_interface/msg/Odometer`): zero-origin / resettable (`ResetOdometry 2031`) relative pose derived from `/<robot>/odom`.
  - `low_state` (`booster_interface/msg/LowState`): IMU RPY/gyro/acc from `/<robot>/imu/data` + T1 (23 serial) / K1 (22 parallel crank + 22 serial w/ passive ankle pitch/roll) motor arrays from `/<robot>/joint_states`.
  - `head_pose` (`geometry_msgs/msg/Pose`): relative head pose converted from `/<robot>/head_pose` (`PoseStamped`), with base height added to Z for the demo's ground-plane projection. The bridge reads absolute ground-truth height when available and otherwise uses the nominal standing height of the identified robot model. RPC frame transforms retain the original body-relative positions.
  - `fall_down_recovery_state` (`booster_interface/msg/RawBytesMsg`): `[state, is_recovery_available=0, current_planner_index]` inferred from IMU orientation.
  - `LocoApiTopicReq` / `LocoApiTopicResp` (`booster_msgs/msg/RpcReqMsg` / `RpcRespMsg`, correlated by `uuid`) and topic-service equivalent `booster_rpc_req` / `booster_rpc_resp` (`BoosterApiReqMsg` / `BoosterApiRespMsg`):
    - `2000 ChangeMode`, `2001 Move` -> `/<robot>/cmd_vel` (`409` conflict in Damping/Prepare)
    - `2004 RotateHead`, `2006 RotateHeadWithDirection` -> `/<robot>/joint_targets`
    - `2011 GetFrameTransform` (`base <-> head`), `2017 GetMode`, `2018 GetStatus`, `2022 GetRobotInfo`, `2031 ResetOdometry`
    - Explicit `501` (`kRpcStatusCodeServerRefused`) for unimplemented policies (`2005`, `2007`, `2008`, `2024`, `2025`, `2038`, `100011`, `100012`, `kCustom=3`, unknown IDs).

## `brain` Parameter Loading, Shared GameController, and TF Isolation

`launch/robocup_demo_robot.launch.py` fixes three multi-robot / launch issues:

1. **Node-name YAML key mismatch (`brain_node:` vs `brain_<robot>`)**: `pumasim_booster_bridge/launch_utils.py` (`load_node_parameters_from_yaml`) reads `brain/config/config.yaml` and `config/brain_{t1,k1}.yaml` explicitly into flat ROS parameter dictionaries so `launch_ros` binds them directly to `brain_<robot>` in strict order:
   `base YAML -> T1/K1 overlay -> per-robot launch arguments` (`game.team_id`, `game.player_id`, `game.player_role`, `vision.image_topic`, `vision.depth_image_topic`, `enable_com`, etc.).
2. **Shared GameController**: `/robocup/game_controller` (`game_controller_interface/msg/GameControlData`) is **not** remapped per robot, so a single GameController feeds every `brain_<robot>` instance simultaneously while each keeps its own `team_id`, `player_id`, and `player_role`.
3. **Private per-robot TF for `brain`**: Because `brain` broadcasts fixed frames `odom -> base_link`, multi-robot launches (`namespaced:=true`) remap `/tf`, `tf`, `/tf_static`, `tf_static` for that robot's demo nodes onto `/<robot>/booster/tf` and `/<robot>/booster/tf_static`. Global `/tf` stays reserved for PumaSim's namespaced `<robot>/base_link -> <robot>/camera_optical_frame`.

## Camera Remappings vs. RGB QoS Relay

- **`CameraInfo`**: Pumanoids `vision_node` uses `rclcpp::SensorDataQoS()` (`BEST_EFFORT`), matching PumaSim's `/<robot>/camera/camera_info` directly (`relay_camera_info:=false` default). Set `relay_camera_info:=true` only if launching an older `RELIABLE` `CameraInfo` consumer.
- **RGB (`image_raw`)**: `vision_node` (`image_transport::subscribe`) and `brain_node` default to `RELIABLE`, whereas PumaSim publishes `BEST_EFFORT` (`relay_rgb:=true` preserves exact `(sec, nanosec)` capture stamps). Pass `relay_rgb:=false` when consumers accept `BEST_EFFORT`.

## Setup and Combined Demo Guide

For full installation (`./scripts/install_sim.sh`), two-terminal startup with PumaSim, scenario pairing (`single_t1`, `single_k1`, 1v1, and 5v5), GameController progression, and Rerun recording/viewing, see [../../SIMULATION.md](../../SIMULATION.md).

## Bridge Launch Files & Package-Specific Checks

### Bridge-only and multi-robot isolation

Start `booster_bridge` alone to verify topic translation or benchmark multi-robot throughput without `vision` or `brain`:

```bash
# Single-robot root layout
ros2 launch pumasim_booster_bridge booster_bridge.launch.py \
  robots:=blue_1 robot_type:=t1 layout:=root relay_rgb:=true

# 10-robot single-process namespaced bridge (5v5 benchmark / fleet)
ros2 launch pumasim_booster_bridge booster_bridge.launch.py \
  robots:=blue_1,blue_2,blue_3,blue_4,blue_5,red_1,red_2,red_3,red_4,red_5 \
  layout:=namespaced single_process:=true relay_rgb:=true
```

To verify RPC translation in the reverse direction (when running `layout:=root` for `blue_1`), monitor `ros2 topic echo /LocoApiTopicResp` and send a head request (`api_id: 2004`). The bridge forwards it to `/blue_1/joint_targets` and relays measured pose on `/head_pose`:

```bash
ros2 topic pub --once /LocoApiTopicReq booster_msgs/msg/RpcReqMsg \
  '{uuid: head-smoke-1, header: "{\"api_id\":2004,\"expect_response\":true}", body: "{\"pitch\":0.15,\"yaw\":0.4}"}'
```

### Combined robot & match launch behavior

Use `scenario:=single_k1` or `scenario:=/absolute/path/to/match.yaml` to read the
same world as PumaSim. For a simulator `--world` override, set `world:=` to
the same name. The match launch applies the resolved field to every brain and
the supervisor. See the [scenario and field examples](../../SIMULATION.md#field-selection).

- `robocup_demo_robot.launch.py` (`enable_bridge`, `enable_vision`, `enable_brain`, `namespaced`, `use_mujoco_localization`) maps camera, odometry, Booster RPCs, and TF either at root (`namespaced:=false`) or under `/<robot>/booster` (`namespaced:=true`). When `robocup_demo_robot.launch.py` launches `brain_<robot>`, it sets `rerunLog.enable_file=false` and `rerunLog.enable_tcp=false` (use single-robot `./scripts/start.sh --sim` / `brain/launch/launch.py sim:=true` for Rerun).
- `robocup_demo_match.launch.py` launches 1 shared `game_controller_node`, 1 `booster_bridge` (`single_process:=true layout:=namespaced`), 1 `match_supervisor` reading `/robocup/game_controller` to update PumaSim `/<robot>/set_field_flip` and sideline `/<robot>/set_pose`, and N isolated `vision`/`brain` instances communicating over UDP `SO_REUSEPORT`.
- Individual component scripts also accept `--sim` (`scripts/start_vision.sh --sim`, `scripts/start_brain.sh --sim ...`, `scripts/start_game_controller.sh --sim`), and native launch files accept `sim:=true`. `game_controller` defaults `enable_ip_white_list` to `false` when `sim:=true` (overridable via `gc_whitelist:=true gc_whitelist_ips:=...`).
- Simulation build profile notes (`./scripts/build.sh --sim`):
  - Physical robot builds keep defaults (`ENABLE_TENSORRT=ON` in `vision`, `ENABLE_RERUN=ON` and `ENABLE_BOOSTER_INTERNAL_SDK=ON` in `brain`).
  - Simulation builds enable `ENABLE_ONNX=ON` in `vision` and `PUMASIM_SIMULATION_PROFILE=ON` in `brain` (disables private `booster_internal`; `RobotClient::walkMode()` returns `-1` with an explicit error log instead of stubbing private internal APIs).
  - ONNX v2 models bundled in `demorobocup_ws/src/vision/model/` (trained in `LIRA-UNAM/any_Vision`):
    - Simulation defaults (`480x480` Nano, best 1v1/2v2 CPU accuracy & consistency): `yolov8_det_sim.onnx` and `yolov8_seg_sim.onnx`.
    - Fast multi-robot CPU simulation (`480x480` Nano, ~2x higher FPS): `yolo26_det_sim.onnx` and `yolo26_seg_sim.onnx`.
    - Real-robot GPU/TensorRT tier (`640x640` Small): `yolo26_det_robot.onnx` (highest real-world detection F1 = `0.890`) + `yolov8_seg_robot.onnx` (highest real-world line mask IoU = `0.807`), alongside `yolov8_det_robot.onnx` and `yolo26_seg_robot.onnx`.
    - **Automatic YOLOv8 & YOLO26 ONNX support:** `vision`'s ONNX backend (`detection_impl.cpp`, `segmentation_impl.cpp`) auto-detects both standard YOLOv8 (`[1, 4+C, N]`, `[1, 4+C+32, N]`) and end-to-end NMS-free YOLO26 (`[1, N, 6]`, `[1, N, 38]`) outputs. Override via `detection_model_path:=model/<det>.onnx segmentation_model_path:=model/<seg>.onnx`.
- `brain` prints high-volume console status in its startup burst; keep process logs directed to a terminal or log file rather than an un-drained small pipe.

## Running Python Scripts & Tests with `uv`

`Pumanoids` / `pumasim_booster_bridge` does not define a separate `pyproject.toml` or `uv.lock`; ROS 2 package dependencies remain in `package.xml` and C++/ROS binaries build via `colcon` and `rosdep`. Run Python scripts and pytest suites with `uv run --no-project --python /usr/bin/python3` after sourcing ROS Jazzy and the workspace overlay:

```bash
cd /mnt/d/Repositorios/Pumanoids/demorobocup_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# Sanity check ROS + Booster Python imports under uv
uv run --no-project --python /usr/bin/python3 python3 -c \
  "import rclpy, booster_interface.msg, booster_msgs.msg; print('OK:', rclpy.__file__)"

# Unit + launch regression tests (note: pytest>=7,<8 matches Jazzy's launch_testing plugin)
uv run --no-project --python /usr/bin/python3 --with 'pytest>=7,<8' --with pyyaml pytest -q \
  src/pumasim_booster_bridge/test/test_booster_protocol.py \
  src/pumasim_booster_bridge/test/test_demo_launch_and_isolation.py

# Full ROS 2 + MuJoCo E2E suite (including closed-loop Pumanoids vision + brain)
PUMASIM_ROOT=/mnt/d/Repositorios/PumaSim \
PUMASIM_TEST_ROS2=1 MUJOCO_GL=egl PYOPENGL_PLATFORM=egl \
  uv run --no-project --python /usr/bin/python3 --with 'pytest>=7,<8' --with pyyaml pytest -q \
  src/pumasim_booster_bridge/test/test_booster_protocol.py \
  src/pumasim_booster_bridge/test/test_booster_ros2_e2e.py \
  src/pumasim_booster_bridge/test/test_demo_launch_and_isolation.py
```

## Measured `single_t1` Load Comparison (Jazzy, 15s steady-state window)

Measured sequentially against identical `PumaSim single_t1 --headless --ros2` (`640x480` calibrated RGB camera, `CPUExecutionProvider`):

| Configuration | Wall (s) | Sim (s) | RTF | Raw Img Rx (Hz) | Booster RGB Rx (Hz) | Det Pub (Hz) / Inf (ms) | Seg Pub (Hz) / Inf (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Bridge only (`single_t1`) | 15.0 | 15.004 | 1.000 | 29.80 | 29.87 | — | — |
| Full ONNX Vision + Brain (`single_t1`) | 15.0 | 15.010 | 1.001 | 18.93 | 19.00 | 11.13 Hz / 53.97 ms | 11.93 Hz / 71.65 ms |

## Historical 5v5 measurements (Jazzy, Windows GPU backend)

The tables below are the original reported figures. The raw artifacts are
unavailable for review and the reported Tx column contains values inconsistent
with the configured simulated FPS and RTF. Treat these as preliminary evidence
of possible overhead. Use fresh JSON reports for acceptance and label the
receiver stage when quoting rates or latency.

Run sequential comparisons with the
[PumaSim benchmark guide](https://github.com/LIRA-UNAM/PumaSim/blob/full_ros2topic/docs/multicamera-benchmark.md).
For a same-host run, start the external bridge through PumaSim's
`uv run --locked --no-sync python tools/ros2_local.py ros2 launch ...` in
the same ROS domain to match the benchmark's transport. Compare without the
bridge, with the bridge and `relay_rgb:=false`, and with `relay_rgb:=true`.
The standard receiver measures PumaSim's original RGB topics. Measuring relay
delivery needs subscriptions to the Booster outputs and separate results.

Commands run with `tools/benchmark_multicamera.py --require-ros --robots-per-team 5 --warmup 8 --seconds 180 --matched-sim-time` (10 robots, 10× 640×480 RGB cameras, `single_process:=true`, `relay_rgb:=true` with real compatibility subscribers receiving all 10 robots' outputs):

### Campaign A — Habitual benchmark command `[0.3, 0.0, 0.3]` (T1 near policy deadzone: `0.029–0.034 m` disp; K1 `0.127–0.139 m`)

| Case | Scenario | Wall (s) | RTF | Tx min (Hz) | Rx min (Hz) | Snapshot->Raw Rx p50/p95 (ms) | Raw->Relay Hop p50/p95 (ms) | State SHA256 (prefix) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| Baseline `dd70adb` | `t1_vs_t1` | 244.58 | 0.736 | 17.32 | 12.74 | 146.94 / 193.52 | — | `e2eb0b864456` |
| Generic `full_ros2topic` | `t1_vs_t1` | 262.04 | 0.687 | 16.46 | 11.30 | 166.86 / 224.88 | — | `e2eb0b864456` |
| Generic + 10r Bridge + Relay + Rx | `t1_vs_t1` | 382.10 | 0.471 | 17.41 | 8.19 | 220.24 / 291.07 | 19.57 / 32.33 | `e2eb0b864456` |
| Baseline `dd70adb` | `k1_vs_k1` | 184.11 | 0.978 | 12.45 | 12.16 | 134.38 / 175.51 | — | `d470daa02d58` |
| Generic `full_ros2topic` | `k1_vs_k1` | 225.06 | 0.800 | 13.97 | 11.16 | 161.18 / 215.82 | — | `d470daa02d58` |
| Generic + 10r Bridge + Relay + Rx | `k1_vs_k1` | 338.38 | 0.532 | 17.12 | 9.10 | 204.90 / 270.70 | 15.67 / 27.04 | `d470daa02d58` |

*Bridge process footprint (`campA`, both scenarios total): `801.98 s` CPU / `145.9 MB` RSS; compatibility receiver `766.16 s` CPU / `120.7 MB` RSS.*

### Campaign B — Effective walking command `[0.6, 0.0, 0.3]` (T1 `1.56–4.72 m` disp, mean `3.30 m`; K1 `1.01–4.82 m` disp, mean `2.70 m`)

| Case | Scenario | Wall (s) | RTF | Tx min (Hz) | Rx min (Hz) | Snapshot->Raw Rx p50/p95 (ms) | Raw->Relay Hop p50/p95 (ms) | State SHA256 (prefix) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| Baseline `dd70adb` | `t1_vs_t1` | 201.05 | 0.895 | 14.91 | 13.34 | 152.77 / 223.80 | — | `cd754e5ca479` |
| Generic `full_ros2topic` | `t1_vs_t1` | 242.15 | 0.743 | 16.13 | 11.98 | 156.39 / 206.78 | — | `cd754e5ca479` |
| Generic + 10r Bridge + Relay + Rx | `t1_vs_t1` | 292.69 | 0.615 | 15.98 | 9.82 | 196.48 / 256.13 | 32.81 / 51.16 | `cd754e5ca479` |
| Baseline `dd70adb` | `k1_vs_k1` | 245.30 | 0.734 | 16.32 | 11.97 | 148.09 / 188.50 | — | `e32cd36b55e1` |
| Generic `full_ros2topic` | `k1_vs_k1` | 280.10 | 0.643 | 18.11 | 11.63 | 167.89 / 224.68 | — | `e32cd36b55e1` |
| Generic + 10r Bridge + Relay + Rx | `k1_vs_k1` | 354.82 | 0.507 | 18.79 | 9.53 | 206.44 / 271.85 | 10.05 / 20.11 | `e32cd36b55e1` |

*Bridge process footprint (`campB`, both scenarios total): `730.07 s` CPU / `192.6 MB` RSS; compatibility receiver `663.05 s` CPU / `148.0 MB` RSS.*
