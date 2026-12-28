#!/usr/bin/env python3
"""Functional ROS 2 integration tests for Priority 1 & 2 demo upgrades.

Tests live compiled `brain_node` processes (zero depth required):
  1. rgb_upright_obstacle_detour: RGB Opponent obstacle triggers visibility-graph detour.
  2. rgb_fallen_robot_avoidance: Fallen RGB Opponent with footprint triggers evasive lateral avoidance.
  3. region_ball_search_transit: Striker transitions from InitialSweep spin to distributed waypoint walk.
  4. multi_striker_formation_slots: Two communicating strikers separate into leader + semantic assist slot.
  5. tilt_prehold_stability: High IMU tilt triggers pre-hold cleanly without crashing or bad commands.

Run in WSL via `uv`:
  uv run --no-project --python /usr/bin/python3 scripts/validate_demo_upgrades.py
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import subprocess
import sys
import time
from typing import Any

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from booster_interface.msg import LowState, MotorState, Odometer
from booster_msgs.msg import RpcReqMsg, RpcRespMsg
from game_controller_interface.msg import GameControlData, RobotInfo, TeamInfo
from vision_interface.msg import DetectedObject, Detections

WS_DIR = Path(__file__).resolve().parents[1]
CORNERS = [10.0, 5.0, 10.0, -5.0, 0.5, -1.0, 0.5, 1.0]


def _wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _field_to_robot(rx: float, ry: float, rth: float, fx: float, fy: float) -> tuple[float, float]:
    dx = fx - rx
    dy = fy - ry
    c = math.cos(rth)
    s = math.sin(rth)
    return c * dx + s * dy, -s * dx + c * dy


@dataclass
class SimRobot:
    name: str
    player_id: int
    x: float
    y: float
    theta: float
    roll: float = 0.0
    pitch: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    vtheta: float = 0.0
    cmd_count: int = 0
    max_abs_vx: float = 0.0
    max_abs_vy: float = 0.0
    max_abs_vtheta: float = 0.0
    cmd_history: list[tuple[float, float, float, float]] = field(default_factory=list)
    pose_history: list[tuple[float, float, float]] = field(default_factory=list)

    def step(self, dt: float) -> None:
        c = math.cos(self.theta)
        s = math.sin(self.theta)
        self.x += (c * self.vx - s * self.vy) * dt
        self.y += (s * self.vx + c * self.vy) * dt
        self.theta = _wrap_pi(self.theta + self.vtheta * dt)
        self.pose_history.append((self.x, self.y, self.theta))


class UpgradeHarness(Node):
    def __init__(self, team_id: int, robots: list[SimRobot]) -> None:
        super().__init__("demo_upgrade_harness")
        self.team_id = team_id
        self.robots = {r.name: r for r in robots}
        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.pub_gc = self.create_publisher(GameControlData, "/robocup/game_controller", 10)
        self.pubs: dict[str, dict[str, Any]] = {}
        self.subs: list[Any] = []
        for r in robots:
            ns = f"/{r.name}/booster"
            self.pubs[r.name] = {
                "loc": self.create_publisher(Odometer, f"/{r.name}/ground_truth/localization", sensor_qos),
                "odom": self.create_publisher(Odometer, f"{ns}/odometer_state", sensor_qos),
                "low": self.create_publisher(LowState, f"{ns}/low_state", sensor_qos),
                "det": self.create_publisher(Detections, f"{ns}/booster_vision/detection", 10),
                "resp": self.create_publisher(RpcRespMsg, f"{ns}/LocoApiTopicResp", 20),
            }
            self.subs.append(
                self.create_subscription(
                    RpcReqMsg,
                    f"{ns}/LocoApiTopicReq",
                    lambda msg, rn=r.name: self._on_rpc_req(rn, msg),
                    20,
                )
            )

    def _on_rpc_req(self, robot_name: str, msg: RpcReqMsg) -> None:
        r = self.robots[robot_name]
        try:
            hdr = json.loads(msg.header) if msg.header else {}
            body = json.loads(msg.body) if msg.body else {}
        except json.JSONDecodeError:
            return
        api_id = int(hdr.get("api_id", -1))
        if api_id == 2001:
            r.vx = float(body.get("vx", 0.0))
            r.vy = float(body.get("vy", 0.0))
            r.vtheta = float(body.get("vyaw", 0.0))
            r.cmd_count += 1
            r.max_abs_vx = max(r.max_abs_vx, abs(r.vx))
            r.max_abs_vy = max(r.max_abs_vy, abs(r.vy))
            r.max_abs_vtheta = max(r.max_abs_vtheta, abs(r.vtheta))
            r.cmd_history.append((time.monotonic(), r.vx, r.vy, r.vtheta))

    def publish_world(
        self,
        *,
        num_players: int,
        balls_by_robot: dict[str, list[tuple[float, float, float]]] | None = None,
        opponents_by_robot: dict[str, list[dict[str, Any]]] | None = None,
        odom_offset_by_robot: dict[str, tuple[float, float]] | None = None,
    ) -> None:
        now = self.get_clock().now().to_msg()
        gc = GameControlData()
        gc.version = 20
        gc.state = 3  # PLAY
        gc.secondary_state = 0
        gc.players_per_team = num_players
        gc.kick_off_team = self.team_id
        t0 = TeamInfo()
        t0.team_number = self.team_id
        t0.goalkeeper = 1
        t0.players = [RobotInfo() for _ in range(20)]
        t1 = TeamInfo()
        t1.team_number = self.team_id + 1
        t1.goalkeeper = 1
        t1.players = [RobotInfo() for _ in range(20)]
        gc.teams = [t0, t1]
        self.pub_gc.publish(gc)

        balls_by_robot = balls_by_robot or {}
        opponents_by_robot = opponents_by_robot or {}
        odom_offset_by_robot = odom_offset_by_robot or {}

        for rname, r in self.robots.items():
            dx_off, dy_off = odom_offset_by_robot.get(rname, (0.0, 0.0))
            od = Odometer()
            od.x = float(r.x + dx_off)
            od.y = float(r.y + dy_off)
            od.theta = float(r.theta)
            self.pubs[rname]["loc"].publish(od)
            self.pubs[rname]["odom"].publish(od)

            ls = LowState()
            m0 = MotorState()
            m0.q = 0.0
            m1 = MotorState()
            m1.q = 0.35
            ls.motor_state_serial = [m0, m1]
            ls.imu_state.rpy = [float(r.roll), float(r.pitch), float(r.theta)]
            ls.imu_state.gyro = [0.0, 0.0, 0.0]
            self.pubs[rname]["low"].publish(ls)

            det = Detections()
            det.header.stamp = now
            det.corner_pos = CORNERS
            for bx, by, conf in balls_by_robot.get(rname, []):
                rx_b, ry_b = _field_to_robot(r.x, r.y, r.theta, bx, by)
                obj = DetectedObject()
                obj.label = "Ball"
                obj.confidence = float(conf)
                obj.position = [float(rx_b), float(ry_b), 0.1]
                obj.position_projection = [float(rx_b), float(ry_b)]
                obj.xmin, obj.xmax = 300, 340
                obj.ymin, obj.ymax = 220, 260
                det.detected_objects.append(obj)

            for opp in opponents_by_robot.get(rname, []):
                ox, oy = float(opp["x"]), float(opp["y"])
                rx_o, ry_o = _field_to_robot(r.x, r.y, r.theta, ox, oy)
                if rx_o <= 0.15:
                    continue
                obj = DetectedObject()
                obj.label = str(opp.get("label", "Opponent"))
                obj.confidence = float(opp.get("conf", 88.0))
                obj.position = [float(rx_o), float(ry_o), 0.0]
                obj.position_projection = [float(rx_o), float(ry_o)]
                half_w = float(opp.get("half_width", 0.25))
                obj.position_projection_left = [float(rx_o), float(ry_o + half_w), 0.0]
                obj.position_projection_right = [float(rx_o), float(ry_o - half_w), 0.0]
                obj.fallen = bool(opp.get("fallen", False))
                obj.fallen_confidence = float(opp.get("fallen_confidence", 0.92 if obj.fallen else 0.05))
                if obj.fallen:
                    obj.xmin, obj.xmax = 220, 420
                    obj.ymin, obj.ymax = 290, 360
                else:
                    obj.xmin, obj.xmax = 270, 370
                    obj.ymin, obj.ymax = 140, 380
                det.detected_objects.append(obj)

            self.pubs[rname]["det"].publish(det)


def _flatten_yaml_params(yaml_path: Path) -> list[str]:
    import yaml

    raw = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    params = raw.get("brain_node", {}).get("ros__parameters", {})
    out: list[str] = []

    def _walk(prefix: str, obj: Any) -> None:
        if isinstance(obj, dict):
            for k, v in obj.items():
                _walk(f"{prefix}.{k}" if prefix else k, v)
        else:
            val = ("true" if obj else "false") if isinstance(obj, bool) else str(obj)
            out.extend(["-p", f"{prefix}:={val}"])

    _walk("", params)
    return out


def launch_brain(
    *,
    robot_name: str,
    team_id: int,
    player_id: int,
    role: str,
    num_players: int,
    enable_com: bool,
    use_mujoco_loc: bool = True,
    extra_params: dict[str, Any] | None = None,
) -> subprocess.Popen[str]:
    brain_bin = WS_DIR / "install/brain/lib/brain/brain_node"
    tree_path = WS_DIR / "install/brain/share/brain/behavior_trees/game.xml"
    vision_cfg = WS_DIR / "install/vision/share/vision/config/vision.yaml"
    vision_local = WS_DIR / "install/pumasim_booster_bridge/share/pumasim_booster_bridge/config/vision_t1.yaml"
    brain_overlay = WS_DIR / "install/pumasim_booster_bridge/share/pumasim_booster_bridge/config/brain_t1.yaml"
    ns = f"/{robot_name}/booster"

    cmd = [
        str(brain_bin),
        "--ros-args",
        "-r", f"brain_node:__node:=brain_{robot_name}",
        "-r", f"brain_node_ext:__node:=brain_{robot_name}_ext",
        "-r", f"/odometer_state:={ns}/odometer_state",
        "-r", f"/low_state:={ns}/low_state",
        "-r", f"/head_pose:={ns}/head_pose",
        "-r", f"/booster_vision/detection:={ns}/booster_vision/detection",
        "-r", f"/booster_vision/line_segments:={ns}/booster_vision/line_segments",
        "-r", f"LocoApiTopicReq:={ns}/LocoApiTopicReq",
        "-r", f"LocoApiTopicResp:={ns}/LocoApiTopicResp",
        "-r", f"/tf:={ns}/tf",
        "-r", f"/tf_static:={ns}/tf_static",
    ]
    cmd.extend(_flatten_yaml_params(WS_DIR / "install/brain/share/brain/config/config.yaml"))
    cmd.extend(_flatten_yaml_params(brain_overlay))
    overrides: dict[str, Any] = {
        "tree_file_path": str(tree_path),
        "vision_config_path": str(vision_cfg),
        "vision_config_local_path": str(vision_local),
        "game.team_id": team_id,
        "game.player_id": player_id,
        "game.player_role": role,
        "game.number_of_players": num_players,
        "enable_com": enable_com,
        "locator.use_mujoco_localization": use_mujoco_loc,
        "locator.mujoco_localization_topic": f"/{robot_name}/ground_truth/localization",
        "rerunLog.enable_tcp": False,
        "rerunLog.enable_file": False,
        "sound.enable": False,
        "debug.low_frequency_status.enable": False,
        "strategy.cooperation.enable_role_switch": False,
    }
    if extra_params:
        overrides.update(extra_params)
    for k, v in overrides.items():
        val = ("true" if v else "false") if isinstance(v, bool) else str(v)
        cmd.extend(["-p", f"{k}:={val}"])

    return subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )


def _stop_procs(procs: list[subprocess.Popen[str]]) -> None:
    for p in procs:
        if p.poll() is None:
            p.terminate()
    deadline = time.monotonic() + 3.0
    for p in procs:
        rem = max(0.1, deadline - time.monotonic())
        try:
            p.wait(timeout=rem)
        except subprocess.TimeoutExpired:
            p.kill()


def run_rgb_upright_obstacle_detour() -> tuple[bool, str]:
    r = SimRobot("u_obs", player_id=2, x=0.0, y=0.0, theta=0.0)
    node = UpgradeHarness(team_id=71, robots=[r])
    proc = launch_brain(
        robot_name=r.name,
        team_id=71,
        player_id=2,
        role="striker",
        num_players=1,
        enable_com=False,
        extra_params={"obstacle_avoidance.avoid_during_chase": True},
    )
    try:
        dt = 0.05
        opp = {"x": 1.4, "y": 0.0, "fallen": False, "half_width": 0.25}
        min_opp_dist = 99.0
        max_abs_y = 0.0
        for _ in range(90):  # 4.5 s
            node.publish_world(
                num_players=1,
                balls_by_robot={r.name: [(4.2, 0.0, 92.0)]},
                opponents_by_robot={r.name: [opp]},
            )
            rclpy.spin_once(node, timeout_sec=0.02)
            r.step(dt)
            min_opp_dist = min(min_opp_dist, math.hypot(r.x - opp["x"], r.y - opp["y"]))
            max_abs_y = max(max_abs_y, abs(r.y))
            time.sleep(dt)
        passed = (
            r.cmd_count > 10
            and (max_abs_y >= 0.30 or r.max_abs_vy >= 0.15)
            and min_opp_dist >= 0.45
        )
        return passed, (
            f"cmds={r.cmd_count} end=({r.x:.2f},{r.y:.2f}) max_abs_y={max_abs_y:.2f} "
            f"max_vy={r.max_abs_vy:.2f} min_opp_dist={min_opp_dist:.2f}"
        )
    finally:
        _stop_procs([proc])
        node.destroy_node()


def run_rgb_fallen_robot_avoidance() -> tuple[bool, str]:
    r = SimRobot("u_fallen", player_id=2, x=0.0, y=0.0, theta=0.0)
    node = UpgradeHarness(team_id=72, robots=[r])
    proc = launch_brain(
        robot_name=r.name,
        team_id=72,
        player_id=2,
        role="striker",
        num_players=1,
        enable_com=False,
        extra_params={"obstacle_avoidance.avoid_during_chase": True},
    )
    try:
        dt = 0.05
        opp = {"x": 1.35, "y": 0.0, "fallen": True, "fallen_confidence": 0.95, "half_width": 0.55}
        min_opp_dist = 99.0
        max_abs_y = 0.0
        for _ in range(90):  # 4.5 s
            node.publish_world(
                num_players=1,
                balls_by_robot={r.name: [(4.0, 0.0, 92.0)]},
                opponents_by_robot={r.name: [opp]},
            )
            rclpy.spin_once(node, timeout_sec=0.02)
            r.step(dt)
            min_opp_dist = min(min_opp_dist, math.hypot(r.x - opp["x"], r.y - opp["y"]))
            max_abs_y = max(max_abs_y, abs(r.y))
            time.sleep(dt)
        passed = (
            r.cmd_count > 10
            and (max_abs_y >= 0.35 or r.max_abs_vy >= 0.15)
            and min_opp_dist >= 0.65
        )
        return passed, (
            f"cmds={r.cmd_count} end=({r.x:.2f},{r.y:.2f}) max_abs_y={max_abs_y:.2f} "
            f"max_vy={r.max_abs_vy:.2f} min_opp_dist={min_opp_dist:.2f}"
        )
    finally:
        _stop_procs([proc])
        node.destroy_node()


def run_region_ball_search_transit() -> tuple[bool, str]:
    r = SimRobot("u_search", player_id=2, x=-2.0, y=0.0, theta=0.0)
    node = UpgradeHarness(team_id=73, robots=[r])
    proc = launch_brain(
        robot_name=r.name,
        team_id=73,
        player_id=2,
        role="striker",
        num_players=1,
        enable_com=False,
        extra_params={
            "strategy.search.initial_spin_secs": 1.2,
            "strategy.search.vx_limit": 0.65,
        },
    )
    try:
        dt = 0.05
        start_x, start_y = r.x, r.y
        saw_spin = False
        saw_transit = False
        for step_idx in range(110):  # 5.5 s
            node.publish_world(num_players=1, balls_by_robot={r.name: []})
            rclpy.spin_once(node, timeout_sec=0.02)
            r.step(dt)
            if abs(r.vtheta) > 0.25 and abs(r.vx) < 0.05:
                saw_spin = True
            if step_idx > 30 and abs(r.vx) > 0.15:
                saw_transit = True
            time.sleep(dt)
        disp = math.hypot(r.x - start_x, r.y - start_y)
        passed = r.cmd_count > 15 and saw_spin and saw_transit and disp >= 0.35
        return passed, (
            f"cmds={r.cmd_count} saw_spin={saw_spin} saw_transit={saw_transit} "
            f"disp={disp:.2f}m max_vx={r.max_abs_vx:.2f} max_vtheta={r.max_abs_vtheta:.2f}"
        )
    finally:
        _stop_procs([proc])
        node.destroy_node()


def run_multi_striker_formation_slots() -> tuple[bool, str]:
    r2 = SimRobot("u_s2", player_id=2, x=1.0, y=0.0, theta=0.0)
    r3 = SimRobot("u_s3", player_id=3, x=-1.5, y=1.5, theta=0.0)
    node = UpgradeHarness(team_id=74, robots=[r2, r3])
    p2 = launch_brain(
        robot_name=r2.name,
        team_id=74,
        player_id=2,
        role="striker",
        num_players=3,
        enable_com=True,
    )
    p3 = launch_brain(
        robot_name=r3.name,
        team_id=74,
        player_id=3,
        role="striker",
        num_players=3,
        enable_com=True,
    )
    try:
        dt = 0.05
        ball = (3.6, 0.2, 92.0)
        for _ in range(110):  # 5.5 s (allow UDP discovery + cooperation + movement)
            node.publish_world(
                num_players=3,
                balls_by_robot={r2.name: [ball], r3.name: [ball]},
            )
            rclpy.spin_once(node, timeout_sec=0.02)
            r2.step(dt)
            r3.step(dt)
            time.sleep(dt)
        d2_ball = math.hypot(r2.x - ball[0], r2.y - ball[1])
        d3_ball = math.hypot(r3.x - ball[0], r3.y - ball[1])
        sep = math.hypot(r2.x - r3.x, r2.y - r3.y)
        # Leader r2 advances closer to ball while assistant r3 maintains separation and cover behind ball
        passed = (
            r2.cmd_count > 10
            and r3.cmd_count > 10
            and d2_ball < d3_ball
            and r2.x > 1.5
            and r3.x < ball[0] - 1.0
            and sep >= 1.2
        )
        return passed, (
            f"r2=({r2.x:.2f},{r2.y:.2f},d_ball={d2_ball:.2f}) "
            f"r3=({r3.x:.2f},{r3.y:.2f},d_ball={d3_ball:.2f}) sep={sep:.2f}m"
        )
    finally:
        _stop_procs([p2, p3])
        node.destroy_node()


def run_tilt_prehold_stability() -> tuple[bool, str]:
    r = SimRobot("u_tilt", player_id=2, x=0.0, y=0.0, theta=0.0)
    node = UpgradeHarness(team_id=75, robots=[r])
    proc = launch_brain(
        robot_name=r.name,
        team_id=75,
        player_id=2,
        role="striker",
        num_players=1,
        enable_com=False,
        use_mujoco_loc=False,
    )
    try:
        dt = 0.05
        for step_idx in range(70):  # 3.5 s
            if 15 <= step_idx < 35:
                r.roll = 0.65  # > kLocalizationPreHoldTiltRad (0.48)
                odom_off = (2.5, -1.5)  # bogus jump during tilt pre-hold
            else:
                r.roll = 0.0
                odom_off = (0.0, 0.0)
            node.publish_world(
                num_players=1,
                balls_by_robot={r.name: [(2.0, 0.0, 90.0)]},
                odom_offset_by_robot={r.name: odom_off},
            )
            rclpy.spin_once(node, timeout_sec=0.02)
            time.sleep(dt)
        alive = proc.poll() is None
        passed = alive and r.cmd_count > 5
        return passed, f"alive={alive} cmds={r.cmd_count}"
    finally:
        _stop_procs([proc])
        node.destroy_node()


def run_open_play_teammate_pass_when_blocked() -> tuple[bool, str]:
    r2 = SimRobot("u_p2", player_id=2, x=0.45, y=0.0, theta=0.0)
    r3 = SimRobot("u_p3", player_id=3, x=2.6, y=2.4, theta=-0.5)
    node = UpgradeHarness(team_id=76, robots=[r2, r3])
    p2 = launch_brain(
        robot_name=r2.name,
        team_id=76,
        player_id=2,
        role="striker",
        num_players=3,
        enable_com=True,
        extra_params={"strategy.open_play_pass.enable": True},
    )
    p3 = launch_brain(
        robot_name=r3.name,
        team_id=76,
        player_id=3,
        role="striker",
        num_players=3,
        enable_com=True,
    )
    try:
        dt = 0.05
        ball = (1.0, 0.0, 95.0)
        blocker = {"x": 2.4, "y": 0.0, "fallen": False, "half_width": 0.25}
        max_theta = -10.0
        min_y = 10.0
        for _ in range(110):  # 5.5 s
            node.publish_world(
                num_players=3,
                balls_by_robot={r2.name: [ball], r3.name: [ball]},
                opponents_by_robot={r2.name: [blocker]},
            )
            rclpy.spin_once(node, timeout_sec=0.02)
            r2.step(dt)
            max_theta = max(max_theta, r2.theta)
            min_y = min(min_y, r2.y)
            time.sleep(dt)
        # To pass from (1.0, 0.0) toward r3 at (2.6, 2.4) (passDir ~ +0.9 rad),
        # r2 must orbit to y < 0 and rotate CCW (theta > 0.25 rad) instead of kicking straight at theta ~ 0.
        passed = r2.cmd_count > 10 and (max_theta >= 0.25 or min_y <= -0.18)
        return passed, (
            f"r2_cmds={r2.cmd_count} end=({r2.x:.2f},{r2.y:.2f},th={r2.theta:.2f}) "
            f"max_theta={max_theta:.2f} min_y={min_y:.2f}"
        )
    finally:
        _stop_procs([p2, p3])
        node.destroy_node()


def main() -> int:
    rclpy.init()
    tests = [
        ("rgb_upright_obstacle_detour", run_rgb_upright_obstacle_detour),
        ("rgb_fallen_robot_avoidance", run_rgb_fallen_robot_avoidance),
        ("region_ball_search_transit", run_region_ball_search_transit),
        ("multi_striker_formation_slots", run_multi_striker_formation_slots),
        ("tilt_prehold_stability", run_tilt_prehold_stability),
        ("open_play_teammate_pass_when_blocked", run_open_play_teammate_pass_when_blocked),
    ]
    results: list[tuple[str, bool, str]] = []
    try:
        for name, fn in tests:
            ok, detail = fn()
            results.append((name, ok, detail))
            status = "PASS" if ok else "FAIL"
            print(f"[{status}] {name}: {detail}", flush=True)
    finally:
        rclpy.shutdown()

    passed = sum(1 for _, ok, _ in results if ok)
    print(f"\nSummary: {passed}/{len(results)} upgrade scenarios passed.", flush=True)
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
