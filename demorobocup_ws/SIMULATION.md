# Run the RoboCup Demo with PumaSim

PumaSim simulates physics, walking policies, and calibrated robot cameras,
publishing generic ROS 2 topics. This workspace runs the Booster RoboCup demo
nodes alongside `pumasim_booster_bridge` in a second terminal.

For ROS 2 nodes, generated messages, and C++ dependencies (including ONNX
Runtime C++ and Rerun C++ SDK `0.20.3`), the simulation setup uses `rosdep`
and `colcon`. For PumaSim and Python tools (including the Rerun Viewer), use
`uv` with the system Python interpreter matching your ROS 2 distribution:
Python **3.12** on ROS 2 **Jazzy** (Ubuntu 24.04 / WSL) or Python **3.10** on
ROS 2 **Humble** (Ubuntu 22.04).

---

## 1. Install once

From `demorobocup_ws`, run the unified installer. It verifies ROS 2 and its
matching system Python, installs build tools, ROS dependencies, BehaviorTree.CPP,
public Booster SDK headers, ONNX Runtime C++ (`1.23.2`), and Rerun (`0.20.3`
C++ SDK and `uv` Viewer), checks both ONNX vision models, syncs PumaSim via
`uv sync --locked`, builds the workspace with `./scripts/build.sh --sim`, and
verifies that the overlay loads cleanly:

```bash
cd demorobocup_ws
./scripts/install_sim.sh
```

If your `PumaSim` checkout (branch `full_ros2topic`) is not in the parent
directory (`../../PumaSim`), pass its path explicitly:

```bash
./scripts/install_sim.sh --pumasim-dir /path/to/PumaSim
```

To diagnose what is installed vs. missing without modifying files, run:

```bash
./scripts/install_sim.sh --check --pumasim-dir /path/to/PumaSim
```

Useful installer options: `--ros-distro <jazzy|humble>`, `--python <path>`,
`--no-build`, `--skip-rerun`, `--skip-pumasim`, and `--parallel-workers <N>`.

> **Note (shell environment & physical robot profile):** `source` and `export`
> inside `install_sim.sh` do not persist in the terminal that invoked it—source
> ROS and the overlay in each new terminal (Sections 2–3).
>
> If `demorobocup_ws` was previously built for the **physical robot** (without
> `--sim`), start in a fresh shell and manually clean cached build artifacts
> before switching profiles:
>
> ```bash
> cd demorobocup_ws
> rm -rf build install log
> ```
>
> `install_sim.sh` never deletes `build/`, `install/`, or `log/` automatically,
> and the physical robot scripts (`./scripts/build.sh`, `./scripts/start.sh`,
> `./scripts/stop.sh` without `--sim`) remain unchanged.

---

## 2. Terminal 1, PumaSim

In the `PumaSim` repository (`full_ros2topic`), source ROS 2, set a shared
`ROS_DOMAIN_ID`, configure the DDS profile for same-host FastDDS shared memory,
and launch a scenario.

**With Viser (browser viewer):**

```bash
cd /path/to/PumaSim
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=121
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/ros2_ws/config/fastdds_local_shm.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"

uv run --locked --no-sync pumanoids-sim run --config single_t1 --visualizer viser --ros2
```

**Headless (recommended on servers or constrained hosts; cameras remain active):**

```bash
cd /path/to/PumaSim
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=121
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/ros2_ws/config/fastdds_local_shm.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"

uv run --locked --no-sync pumanoids-sim run --config single_t1 --headless --ros2
```

Omit both `--visualizer viser` and `--headless` to open the native MuJoCo
desktop window. On supported GPU/EGL hosts running `--headless`, you can also
prefix `MUJOCO_GL=egl PYOPENGL_PLATFORM=egl`. With Viser or native MuJoCo, add
`--camera-preview blue_1` (or `red_1` in two-team scenes) to preview RGB
locally. On ROS 2 Humble, replace `/opt/ros/jazzy/setup.bash` with
`/opt/ros/humble/setup.bash`.

---

## 3. Terminal 2, Pumanoids

In a second terminal inside `demorobocup_ws`, source the **same** ROS 2
distribution, source the workspace overlay, export the **same** `ROS_DOMAIN_ID`,
and export the **same** DDS profile before starting the demo:

```bash
cd /path/to/Pumanoids/demorobocup_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=121
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="/path/to/PumaSim/ros2_ws/config/fastdds_local_shm.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
```

Start Pumanoids with the same scenario as PumaSim. For example, for `single_t1`:

```bash
./scripts/start.sh --sim scenario:=single_t1 robot_name:=blue_1 robot_type:=t1 \
  team_id:=70 player_id:=1 role:=striker pos:=left number_of_players:=1
```

> `./scripts/start.sh --sim` also auto-discovers `../../PumaSim/ros2_ws/config/fastdds_local_shm.xml`
> when `FASTRTPS_DEFAULT_PROFILES_FILE` is unset, but exporting it explicitly in
> both terminals guarantees both processes use the exact same DDS transport
> even when repositories are in separate directories or when running `ros2 topic`
> checks manually.

---

## 4. Choose scenario and verify

### Scenario pairing table

Run the PumaSim `--config <scenario>` command in **Terminal 1** and the paired
Pumanoids `./scripts/start.sh --sim ...` command in **Terminal 2**:

| Scenario | PumaSim `--config` (Terminal 1) | Pumanoids command (Terminal 2) |
| --- | --- | --- |
| **T1 solo** | `single_t1` | `./scripts/start.sh --sim scenario:=single_t1 robot_name:=blue_1 robot_type:=t1 team_id:=70 player_id:=1 role:=striker pos:=left number_of_players:=1` |
| **K1 solo** | `single_k1` | `./scripts/start.sh --sim scenario:=single_k1 robot_name:=blue_1 robot_type:=k1 team_id:=70 player_id:=1 role:=striker pos:=left number_of_players:=1` |
| **T1 1v1** | `t1_vs_t1_1v1` | `./scripts/start.sh --sim scenario:=t1_vs_t1_1v1 'robots:=blue_1:70:1:striker:left,red_1:71:1:striker:left' robot_type:=t1 use_mujoco_localization:=true` |
| **K1 1v1** | `k1_vs_k1_1v1` | `./scripts/start.sh --sim scenario:=k1_vs_k1_1v1 'robots:=blue_1:70:1:striker:left,red_1:71:1:striker:left' robot_type:=k1 use_mujoco_localization:=true` |
| **T1 5v5** | `t1_vs_t1` or `match_5v5` | `./scripts/start.sh --sim scenario:=t1_vs_t1 'robots:=blue_1,blue_2,blue_3,blue_4,blue_5,red_1,red_2,red_3,red_4,red_5' robot_type:=t1 use_mujoco_localization:=true` |
| **K1 5v5** | `k1_vs_k1` | `./scripts/start.sh --sim scenario:=k1_vs_k1 'robots:=blue_1,blue_2,blue_3,blue_4,blue_5,red_1,red_2,red_3,red_4,red_5' robot_type:=k1 use_mujoco_localization:=true` |

### Field selection

Pass `scenario:=` with the same bundled name or absolute YAML path as
PumaSim `--config`. Set `PUMASIM_ROOT` for a checkout outside the default
sibling directory. The launch reads the YAML `world` and sets the same
`game.field_type` for all players and the same dimensions for the supervisor.
When using PumaSim `--world`, also pass `world:=` to the demo.

| PumaSim world | Brain field type | Length × width | Sideline Y |
| --- | --- | --- | --- |
| `robocup_kid_2026` | `kid_size` | 9 × 6 m | ±3.25 m |
| `robocup_msl_2026` | `adult_size` | 14 × 9 m | ±4.75 m |
| `robocup_large_2026` | `robo_league` | 22 × 14 m | ±7.25 m |

The K1 profile defaults to S and T1 defaults to M. With no scenario or world,
`field_type:=` selects a field directly. A conflicting field type raises a
launch error. A mixed roster defaults to M. For example, to use T1 on S,

```bash
# Terminal 1
uv run --locked --no-sync pumanoids-sim run --config single_t1 --world robocup_kid_2026 --ros2
# Terminal 2
./scripts/start.sh --sim scenario:=single_t1 world:=robocup_kid_2026 robot_type:=t1
```

The field presets follow the [2026 HSL rules](https://github.com/RoboCup-HumanoidSoccerLeague/HSL-Rules/blob/rules-2026-v1.1.1/rules/environment.tex#L70-L193).
The brain uses the outer boundaries for play and the painted centerlines for
localization. The default field for each model is a simulation choice.

CSV fields in `robots:=...` use `name:team_id:player_id:role:pos:robot_type`.
For bare names (`blue_1..5,red_1..5`), `blue_*` defaults to team `70` and
`red_*` to team `71`, player `1` defaults to `goal_keeper`, players `2..5`
default to `striker`, and `pos` alternates between `left` and `right`. You can
also pass a saved YAML roster with `./scripts/start.sh --sim roster:=/abs/path/to/roster.yaml`.

### Localization: `SelfLocate` vs. MuJoCo pose

- **`use_mujoco_localization:=false` (`SelfLocate`, default in single-robot):**
  `brain` runs its internal `SelfLocate` using vision detections and relative
  `odometer_state`. Use this mode to test the full perception + localization
  pipeline that runs on the physical robot.
- **`use_mujoco_localization:=true` (MuJoCo ground-truth pose):**
  `pumasim_booster_bridge` reads `/<robot>/ground_truth/localization` (preferring
  PumaSim's team-frame `/<robot>/ground_truth/team_odom` when available, so
  attack is always toward `+X`) and feeds exact XY and heading into `brain` as
  an `Odometer` message. Use this when testing strategy, multi-robot play, or
  comparing `SelfLocate` against ground truth.

### GameController (`INITIAL` -> `READY` -> `PLAY`)

`game_controller_node` listens for RoboCup GameController UDP packets on port
`3838` (configurable via `gc_port:=...`) and publishes `/robocup/game_controller`.
Each `brain` node sends return status packets (`RGrt` v4) to `gc_ip` on UDP
port `3939` and team messages on UDP port `10000 + team_id`.
All bundled PumaSim scenes spawn robots outside the touchlines in their own
half, facing the field:

1. **`INITIAL`**: Robots stand at their sideline spawn positions; walking is
   disabled (in match mode, `match_supervisor` places robots at kickoff/sideline
   poses).
2. **`READY`**: Robots walk onto the field toward their configured kickoff
   positions before `SET`.
3. **`SET`**: Robots should be stationary in legal positions.
4. **`PLAY`**: Autonomous gameplay is enabled (`brain` executes approach,
   ball-chasing, and match behavior).

Ensure your external GameController sends team IDs matching your roster (`70`
and `71` by default). Pass `--no-gc` if another process on the ROS domain is
already publishing `/robocup/game_controller`. In `1v1` (`NumberOfPlayers: 1`),
`brain`'s default `strategy.cooperation.enable_role_switch: true` elects the
single player as `goal_keeper` after `INITIAL`; `2v2`+ rosters assign player
`1` to `goal_keeper` and players `2+` to `striker`.

#### Download and connect the official HSL GameController app

`game_controller_node` supports protocol **v20 (`RGme`)**, compatible with the
[RoboCup HSL GameController](https://github.com/RoboCup-HumanoidSoccerLeague/GameController/releases):

```bash
mkdir -p ~/GameController && cd ~/GameController
curl -fsSL -o gc.tar.bz2 \
  https://github.com/RoboCup-HumanoidSoccerLeague/GameController/releases/download/v7.1.0-rc.1/GameController-7.1.0-rc.1-x86_64-unknown-linux-gnu.tar.bz2
tar -xjf gc.tar.bz2 && rm -f gc.tar.bz2
```

*(Optional)* Run `./install` inside the extracted folder to add `GameController`
to `~/.local/bin` and your desktop menu, or launch `bin/GameController` directly.

By default, the bundled `large_advanced` competition defines team `16` (`Pumas`,
blue/red) and team `70` (`B-Team`, red/blue), not team `71`. You can either:

- **Option A — Use existing IDs `16` vs `70`** (`blue_*` as team `16`, `red_*`
  as team `70` in your Pumanoids `robots:=...` roster), and run:

  ```bash
  ~/GameController/GameController-7.1.0-rc.1-x86_64-unknown-linux-gnu/bin/GameController \
    -c large_advanced --home-team 16 --away-team 70 -i lo -b
  ```

- **Option B — Create a custom config for the default `70` vs `71` roster**
  (keeping team `0` and at least two `fieldPlayerColors` / `goalkeeperColors`
  per team so colors do not conflict):

  ```bash
  cp -r ~/GameController/GameController-7.1.0-rc.1-x86_64-unknown-linux-gnu/share/GameController/config \
    ~/GameController/config_70_71
  ```

  In `~/GameController/config_70_71/teams.yaml`, set team `70`'s
  `fieldPlayerColors` to `[blue, white]` / `goalkeeperColors` to `[yellow, purple]`,
  add team `71` with `[red, black]` / `[green, orange]`, and add `- 71` to
  `~/GameController/config_70_71/large_advanced/teams.yaml`. Then launch:

  ```bash
  ~/GameController/GameController-7.1.0-rc.1-x86_64-unknown-linux-gnu/bin/GameController \
    --config-dir ~/GameController/config_70_71 -c large_advanced \
    --home-team 70 --away-team 71 -i lo -b
  ```

  *(On WSLg, if needed force software OpenGL with `LIBGL_ALWAYS_SOFTWARE=1`; for
  two separate machines, replace `-i lo` with your LAN interface such as `-i eth0`
  and pass `gc_ip:=<GC_HOST_IP>` to `./scripts/start.sh --sim`.)*

Click **Start** in the GameController launcher. Once PumaSim and Pumanoids are
running, verify that connected players switch from red `×` to green `✓` and the
`Messages` counter decrements, then step through **Ready** -> **Set** ->
**Playing**.

### Inspect topics (RGB, localization, detections, commands)

From a sourced Terminal 2 (same `ROS_DOMAIN_ID` and DDS profile):

```bash
# 1. Camera RGB (PumaSim raw topic and reliable Booster relay)
ros2 topic hz /blue_1/camera/image_raw
ros2 topic info /boostercamera/head/rgb --verbose          # single-robot mode
# Multi-robot namespaced topic: /blue_1/booster/boostercamera/head/rgb

# 2. Localization and ground truth
ros2 topic echo /blue_1/ground_truth/localization --once  # bridge ground-truth pose
ros2 topic echo /odometer_state --once                    # single-robot demo odometry
# Multi-robot namespaced topic: /blue_1/booster/odometer_state

# 3. Vision detections (from ONNX vision_node)
ros2 topic echo /booster_vision/detection --once          # single-robot mode
# Multi-robot namespaced topic: /blue_1/booster/booster_vision/detection

# 4. Walking velocity commands sent back to PumaSim
ros2 topic echo /blue_1/cmd_vel --once
```

You can also isolate single-robot components with `--no-vision`, `--no-brain`,
`--no-gc`, or `--no-bridge`, and inspect logs written by `start.sh --sim`
(`booster_bridge.log`, `vision.log`, `brain.log`, `game_controller.log`, or
`match.log`).

### Stop both processes

1. In **Terminal 2** (`demorobocup_ws`), stop all background Pumanoids simulation
   nodes cleanly:

   ```bash
   ./scripts/stop.sh --sim
   ```

   (If you launched a foreground `ros2 launch ...` command instead of
   `start.sh --sim`, stop it with `Ctrl+C`.)
2. In **Terminal 1** (`PumaSim`), press `Ctrl+C` to stop the simulator.

---

## 5. Use Rerun

### Check that Rerun is enabled

Confirm both the compiled C++ SDK (`0.20.3`) in `brain` and the `uv` Viewer CLI:

```bash
./scripts/install_sim.sh --check
grep -E '^(ENABLE_RERUN|RERUN_SDK_PREFIX)' build/brain/CMakeCache.txt
uvx --python /usr/bin/python3 --from rerun-sdk==0.20.3 rerun --version
```

You should see `ENABLE_RERUN:BOOL=ON` and `rerun-cli 0.20.3`.

### Supported launches by modality

| Launch | File recording (`.rrd`) | Live TCP viewer | Notes |
| --- | --- | --- | --- |
| `./scripts/start.sh --sim` (single robot) | Supported | Supported | Uses `brain/launch/launch.py sim:=true` and reads `config_local.yaml` |
| `ros2 launch brain launch.py sim:=true` | Supported | Supported | Reads `config_local.yaml` directly |
| `./scripts/start.sh --sim robots:=...` (`robocup_demo_match.launch.py`) | Disabled | Disabled | Explicitly overrides `rerunLog.enable_file=false` and `enable_tcp=false` per robot |
| `ros2 launch pumasim_booster_bridge robocup_demo_robot.launch.py` | Disabled | Disabled | Explicitly overrides `rerunLog.enable_file=false` and `enable_tcp=false` |

### Record a `.rrd` file and open it

Find the active local override file in the installed `brain` share directory:

```bash
brain_local_cfg="$(ros2 pkg prefix --share brain)/config/config_local.yaml"
printf '%s\n' "$brain_local_cfg"
```

Create or update that file with `enable_file: true` and a writable directory
(create the directory first with `mkdir -p`):

```yaml
brain_node:
  ros__parameters:
    rerunLog:
      enable_file: true
      enable_tcp: false
      log_dir: "/tmp/pumanoids-rerun"
      max_log_file_mins: 5.0
      img_interval: 1
```

Run PumaSim (Terminal 1) and the single-robot Pumanoids demo (Terminal 2), then
stop both processes when finished. Locate and open the generated `.rrd` file:

```bash
find /tmp/pumanoids-rerun -name '*.rrd'
uvx --python /usr/bin/python3 --from rerun-sdk==0.20.3 rerun /tmp/pumanoids-rerun/<recording>.rrd
```

On WSL or headless hosts, serve the Viewer in a browser instead of a native window:

```bash
uvx --python /usr/bin/python3 --from rerun-sdk==0.20.3 rerun --serve-web /tmp/pumanoids-rerun/<recording>.rrd
```

> Recording to `.rrd` and inspecting afterward avoids running the Viewer side by
> side with MuJoCo + ONNX on memory-constrained machines.

### View live

1. Start the Rerun Viewer (`0.20.3`) listening on port `9876` (add `--serve-web`
   on WSL/headless hosts, or run without flags for the native desktop window):

   ```bash
   uvx --python /usr/bin/python3 --from rerun-sdk==0.20.3 rerun --serve-web
   ```

2. In `$(ros2 pkg prefix --share brain)/config/config_local.yaml`, enable TCP
   streaming before launching the single-robot demo (increase `img_interval`,
   for example to `3` or `5`, if you want lower bandwidth and latency):

   ```yaml
   brain_node:
     ros__parameters:
       rerunLog:
         enable_file: false
         enable_tcp: true
         server_ip: "127.0.0.1:9876"
         img_interval: 3
   ```

3. Start PumaSim (Terminal 1) and `./scripts/start.sh --sim ...` (Terminal 2).
   In Rerun, check `field/robot`, `field/ball`, detected field lines, and camera
   image entities on the timeline.

### Timeline alignment and verification

All Rerun entities share the single `"time"` timeline on the node's ROS clock
(`RCL_ROS_TIME`, which is wall time when `use_sim_time=false` and `/clock` when
`use_sim_time=true`):

- **Images, depth, field lines, and detections** (`image/img`, `depth/*`,
  `field/det_lines`, `image/det_lines`, `image/detection_boxes`,
  `field/detection_points`) use the message header's original ROS/sim capture
  timestamp (`BrainLog::setTimeFromHeader` / `GameObject::logTimePoint`),
  preserving the real capture-to-receive latency on the `"time"` axis. If a
  header stamp is missing or invalid (`sec < 0` or `0.0`), `brain` explicitly
  falls back to the node's ROS clock so the timeline never stretches back to
  epoch `0.0`.
- **State and debug logs** (`field/robot`, `field/ball`, `debug/*`) use
  `BrainLog::setTimeNow()` (`get_clock()->now()`), matching `timestamp_sec` in
  `/brain/goalkeeper/status`.
- **Per-channel rate throttling** (`rerunLog.visual_hz: 20.0`,
  `rerunLog.timeseries_hz: 10.0`, `rerunLog.debug_hz: 5.0`) limits high-frequency
  callbacks (`BrainLog::shouldLog`) without altering timeline alignment or
  skipping event logs.
- **Internal timers, filters, and timeouts** use `Brain::monotonicNow()`
  (`RCL_STEADY_TIME` when `use_sim_time=false`, `/clock` when `use_sim_time=true`)
  together with `HeaderTimeSync` (`utils/header_time_sync.h`), so delayed
  detections keep their true age while local wall-clock jumps are detected
  independently without misaligning Rerun.

To verify timeline alignment inside a recorded `.rrd` file without opening a
GUI, inspect the `"time"` column across image and field entities and run the
clock unit tests:

```bash
uvx --python /usr/bin/python3 --from rerun-sdk==0.20.3 rerun rrd print -v /tmp/pumanoids-rerun/<recording>.rrd | grep -E 'entity_path: "/(image/img|image/detection_boxes|field/robot|field/ball)"' -A 8
ctest --test-dir build/brain --output-on-failure -R "test_kick_geometry|test_goalkeeper_policies|test_header_time_sync"
```

---

## 6. Upgraded Navigation, 5v5 Teamplay, Fall Recovery, and Perception Sync

This branch (`upgrade_demo_pumasim`) integrates key gameplay and robustness
upgrades alongside the modular T1/K1 goalkeeper v2:

- **RoboCup-legal passive stereo & RGB-first perception**:
  - `vision` keeps `use_depth: false` in `vision.yaml`, `vision_t1.yaml`, and
    `vision_k1.yaml` (ball, aerial monocular ball estimation, landmarks, robot
    footprint, and fallen classification all run on pure RGB).
  - On physical robots, `scripts/start_realsense.sh` disables the active IR
    emitter (`depth_module.emitter_enabled:=0`) so any optional short-range
    (`< 3 m`) obstacle depth grid in `brain` runs strictly in passive stereo
    mode, with confirm/clear frame hysteresis (`depth_confirm_frames`,
    `depth_clear_frames`) and deduplication against RGB robot tracks.
- **RGB robot obstacle avoidance & visibility-graph path planner**:
  - `vision_node` projects bottom-left/bottom-right ground footprints
    (`position_projection_left`, `position_projection_right`) and classifies
    `fallen` / `fallen_confidence` on `Opponent`/`Person` detections from RGB.
  - `brain` tracks multi-frame robot obstacles (`robot_obstacle_policy.h`),
    plans detours around upright and fallen robots with a 2D visibility graph
    (`robot_path_planner_policy.h`, `fallen_robot_avoidance_policy.h`), protects
    `RLVisionKick` against fallen robots, and supports structured JSONL
    avoidance logging (`obstacle_avoidance.log_enable`).
- **5v5 semantic formation, leader hysteresis, region ball search & freekick**:
  - `Brain::handleCooperation()` applies cost-margin/ratio/confirmation
    hysteresis (`strategy.cooperation.leader_*`) to prevent leader flapping and
    assigns deterministic `COVER_MID` / `SHADOW_SUPPORT` / `ANCHOR_COVER` /
    `WIDE_OUTLET` slots (`assist_strategy_policy.h`) with protected leader/kick
    lanes and lane-yield routing in `Assist::tick()`.
  - `RobotFindBall` walks distributed field/set-play waypoints
    (`ball_search_policy.h`) after `strategy.search.initial_spin_secs` without
    sightings (goalkeepers remain on-spot).
  - `freekick_policy.h` coordinates direct/indirect restart execution, pass
    target selection, timeouts, and `auto_visual_kick` gating.
  - **Open-play teammate passing (`open_play_pass_policy.h`) & HSL 2026 set plays (`freekick_policy.h`)**:
    - 4-layer anti-loop passing (`{SHOOT, PASS, DRIBBLE}` with Schmitt hysteresis, `650 ms` `shotBlocked` latch, `1300 ms` commitment dwell, angular alignment cost, stance-point occupancy check, and UDP V4 anti ping-pong `lastPasserId`/`passChainCount`), active receiver unmarking in `Assist`, and lateral evasive dribble fallback.
    - Full HSL 2026 set-play rules: 2-touch `THROW_IN` with direct-goal veto, legal `KICKOFF` restart, teammate-aware `CORNER_KICK`, and goalkeeper `GOAL_KICK`/outlet passing with autonomous degradation under communication loss.
    - Upgraded path planning (`robot_path_planner_policy.h`, `Brain::planRobotPath`, `Brain::calcAvoidDir`): camera + UDP dynamic teammate projection (`0.5 s`) with reciprocal priority, goalposts, own goal area exclusion for strikers, temporary ball obstacle, rule exclusion zones, field-boundary guards, goal projection, kinematic travel-time weights, `Chase` stance-point approach, `rampVelocity2D` acceleration smoothing, and obstacle-aware `updateCostToKick()`.
    - `auto_visual_kick` remains disabled (`enable_auto_visual_kick: false`, `strategy.open_play_pass.allow_visual_kick: false`) until the retrained ONNX vision model and `visual_kick` skill are validated.
- **Fall recovery localization protection (`fall_recovery_policy.h`)**:
  - IMU tilt pre-hold freezes field translation before motor fall recovery
    triggers, post-getup odometry settling waits for a quiet upright window
    (`recovery.post_getup_odom_settle_*`), and a post-recovery visual
    `heading_realign` window (`recovery.heading_realign_*`) corrects heading
    drift safely.
- **SLERP head-pose synchronization (`/head_pose_stamped`)**:
  - `pumasim_booster_bridge` publishes simulator-timestamped `PoseStamped` on
    `/head_pose_stamped` (remapped per robot in multi-robot launches) alongside
    legacy `/head_pose`.
  - `vision` `DataSyncer` performs quaternion SLERP interpolation within
    `head_pose.max_interpolation_gap_ms` (`40 ms`) with automatic fallback to
    raw `/head_pose` on legacy drivers.

### Reproducible validation commands

From `demorobocup_ws` (in WSL Ubuntu 24.04 with ROS 2 Jazzy, `install/setup.bash`,
and PumaSim's Fast DDS SHM profile sourced):

```bash
# C++ unit tests (brain: 12/12 excluding legacy Boost/ament linters, vision: 4/4)
ctest --test-dir build/brain -LE linter --output-on-failure
ctest --test-dir build/vision --output-on-failure \
  -R "utest_utils|utest_intrin|utest_data_syncer|utest_ball_pose_estimator"

# Live 8-scenario tactical/set-play/path-planning/goalkeeper-outlet validation
# against real PumaSim (restructuring_world) + 2 compiled brain_node instances + UDP V4
ROS_DOMAIN_ID=70 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
MUJOCO_GL=egl PYOPENGL_PLATFORM=egl PUMASIM_ROOT="/path/to/PumaSim" \
uv run --no-project --python /usr/bin/python3 scripts/validate_tactics_pumasim.py --robot-type k1

ROS_DOMAIN_ID=70 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
MUJOCO_GL=egl PYOPENGL_PLATFORM=egl PUMASIM_ROOT="/path/to/PumaSim" \
uv run --no-project --python /usr/bin/python3 scripts/validate_tactics_pumasim.py --robot-type t1

# Live ROS 2 integration tests for Priority 1 & 2 upgrades + open-play pass (6/6)
uv run --no-project --python /usr/bin/python3 scripts/validate_demo_upgrades.py

# Goalkeeper regression suites (T1 v2: 15/15, K1 v2: 15/15, T1 legacy: 9/9)
uv run --no-project --python /usr/bin/python3 scripts/validate_goalkeeper_scenarios.py --robot-type t1 --engine v2
uv run --no-project --python /usr/bin/python3 scripts/validate_goalkeeper_scenarios.py --robot-type k1 --engine v2
uv run --no-project --python /usr/bin/python3 scripts/validate_goalkeeper_scenarios.py --robot-type t1 --engine legacy

# Real PumaSim headless E2E (T1 & K1 with MuJoCo + bridge + ONNX vision SLERP + brain)
uv run --no-project --python /usr/bin/python3 scripts/validate_goalkeeper_pumasim.py --robot-type t1 --mujoco-loc true --duration 25
uv run --no-project --python /usr/bin/python3 scripts/validate_goalkeeper_pumasim.py --robot-type k1 --mujoco-loc true --duration 25
```

---

## Bridge tests and component details

Run the bridge unit and ROS 2 integration tests from `demorobocup_ws` (with ROS
and `install/setup.bash` sourced):

```bash
uv run --no-project --python /usr/bin/python3 --with 'pytest>=7,<8' --with pyyaml \
  pytest -q src/pumasim_booster_bridge/test/test_booster_protocol.py

PUMASIM_ROOT="/path/to/PumaSim" PUMASIM_TEST_ROS2=1 \
MUJOCO_GL=egl PYOPENGL_PLATFORM=egl \
uv run --no-project --python /usr/bin/python3 --with 'pytest>=7,<8' --with pyyaml \
  pytest -q -rs src/pumasim_booster_bridge/test
```

See [src/pumasim_booster_bridge/README.md](src/pumasim_booster_bridge/README.md)
for the bridge responsibility split, topic/RPC mappings, camera QoS relay
behavior, and load measurements. See [GOALKEEPER.md](GOALKEEPER.md) for the
modular T1/K1 goalkeeper architecture, live web telemetry/tuning panel
(`scripts/start_goalkeeper_web.sh`), parameter tuning guide, and reproducible
validation suites. See
[docs/TACTICS_PASS_AND_PATH_PLANNING.md](docs/TACTICS_PASS_AND_PATH_PLANNING.md)
for the HSL 2026 set-play, anti-loop passing, and upgraded path-planning guide,
and [docs/DEMO_STATUS.md](docs/DEMO_STATUS.md) for the current verified test
matrix and external blockers.
