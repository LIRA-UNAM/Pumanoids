#!/usr/bin/env python3
"""Reproducible Phase 5 functional validation suite for Pumanoids Goalkeeper (T1, K1, legacy).

Runs 15 checks for v2 (12 scenarios and 3 additional checks) or 9 for legacy
against compiled `brain_node` processes. Run in WSL via `uv`:
  uv run --no-project --python /usr/bin/python3 scripts/validate_goalkeeper_scenarios.py --robot-type t1
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import subprocess
import time
from typing import Any

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParametersAtomically
from std_msgs.msg import String
from booster_interface.msg import LowState, MotorState, Odometer
from booster_msgs.msg import RpcReqMsg, RpcRespMsg
from game_controller_interface.msg import GameControlData, RobotInfo, TeamInfo
from vision_interface.msg import DetectedObject, Detections
from pumasim_booster_bridge.launch_utils import load_node_parameters_from_yaml

WS_DIR = Path(__file__).resolve().parents[1]
CORNERS = [10.0, 5.0, 10.0, -5.0, 0.5, -1.0, 0.5, 1.0]
FIELD_LEN = 14.0
OWN_GOAL_X = -FIELD_LEN / 2.0  # M-Field, shared by the synthetic scenarios for both robot models.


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
    robot_type: str
    x: float
    y: float
    theta: float
    head_pitch: float = 0.35
    head_yaw: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    vtheta: float = 0.0
    max_abs_vx: float = 0.0
    max_abs_vy: float = 0.0
    min_vx: float = 0.0
    max_head_pitch: float = -10.0
    min_head_pitch: float = 10.0
    max_abs_head_yaw: float = 0.0
    cmd_count: int = 0
    rpc_501_sent: int = 0
    last_status: dict[str, Any] = field(default_factory=dict)
    decisions_seen: list[str] = field(default_factory=list)
    reasons_seen: list[str] = field(default_factory=list)
    min_cmd_vy: float = 0.0
    max_cmd_vy: float = 0.0

    def step(self, dt: float) -> None:
        c = math.cos(self.theta)
        s = math.sin(self.theta)
        self.x += (c * self.vx - s * self.vy) * dt
        self.y += (s * self.vx + c * self.vy) * dt
        self.theta = _wrap_pi(self.theta + self.vtheta * dt)


class ScenarioHarness(Node):
    def __init__(self, team_id: int, robots: list[SimRobot]) -> None:
        super().__init__("goalkeeper_scenario_harness")
        self.team_id = team_id
        self.robots = {r.name: r for r in robots}
        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        status_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            # The harness also processes RPC commands. Preserve intermediate
            # decisions while the executor is busy with other callbacks.
            depth=32,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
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
            self.subs.append(
                self.create_subscription(
                    String,
                    f"{ns}/brain/goalkeeper/status",
                    lambda msg, rn=r.name: self._on_status(rn, msg),
                    status_qos,
                )
            )
            self.subs.append(
                self.create_subscription(
                    String,
                    f"{ns}/brain/goalkeeper/decision",
                    lambda msg, rn=r.name: self._on_decision(rn, msg),
                    status_qos,
                )
            )

    def _on_decision(self, robot_name: str, msg: String) -> None:
        decisions = self.robots[robot_name].decisions_seen
        if msg.data and (not decisions or decisions[-1] != msg.data):
            decisions.append(msg.data)

    def _on_rpc_req(self, robot_name: str, msg: RpcReqMsg) -> None:
        r = self.robots[robot_name]
        try:
            hdr = json.loads(msg.header) if msg.header else {}
            body = json.loads(msg.body) if msg.body else {}
        except json.JSONDecodeError:
            return
        api_id = int(hdr.get("api_id", -1))
        if api_id == 2001:  # MOVE_API
            r.vx = float(body.get("vx", 0.0))
            r.vy = float(body.get("vy", 0.0))
            r.vtheta = float(body.get("vyaw", 0.0))
            r.cmd_count += 1
            r.max_abs_vx = max(r.max_abs_vx, abs(r.vx))
            r.max_abs_vy = max(r.max_abs_vy, abs(r.vy))
            r.min_vx = min(r.min_vx, r.vx)
            r.min_cmd_vy = min(r.min_cmd_vy, r.vy)
            r.max_cmd_vy = max(r.max_cmd_vy, r.vy)
        elif api_id == 2004:  # ROTATE_HEAD_API
            r.head_pitch = float(body.get("pitch", r.head_pitch))
            r.head_yaw = float(body.get("yaw", r.head_yaw))
            r.max_head_pitch = max(r.max_head_pitch, r.head_pitch)
            r.min_head_pitch = min(r.min_head_pitch, r.head_pitch)
            r.max_abs_head_yaw = max(r.max_abs_head_yaw, abs(r.head_yaw))
        elif api_id in (2038, 2008, 2025, 100011, 100012, 2024):
            # Mirror PumaSim bridge skill mailbox refusal (RPC 501)
            resp = RpcRespMsg()
            resp.uuid = msg.uuid
            resp.header = '{"status":501}'
            resp.body = ""
            self.pubs[robot_name]["resp"].publish(resp)
            r.rpc_501_sent += 1

    def _on_status(self, robot_name: str, msg: String) -> None:
        r = self.robots[robot_name]
        try:
            st = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        r.last_status = st
        dec = st.get("decision")
        if dec and (not r.decisions_seen or r.decisions_seen[-1] != dec):
            r.decisions_seen.append(dec)
        rsn = st.get("decision_reason")
        if rsn and (not r.reasons_seen or r.reasons_seen[-1] != rsn):
            r.reasons_seen.append(rsn)

    def publish_world(
        self,
        *,
        gc_state: int = 3,
        num_players: int = 1,
        balls_by_robot: dict[str, list[tuple[float, float, float]]] | None = None,
        field_flip: bool = False,
        det_delay_ms_by_robot: dict[str, float] | None = None,
        publish_det_by_robot: dict[str, bool] | None = None,
    ) -> None:
        now_time = self.get_clock().now()
        now = now_time.to_msg()
        gc = GameControlData()
        gc.version = 20
        gc.state = gc_state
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
        det_delay_ms_by_robot = det_delay_ms_by_robot or {}
        publish_det_by_robot = publish_det_by_robot or {}
        for rname, r in self.robots.items():
            # When field_flip=True (second half), world coords are rotated 180° into team frame
            # before publishing ground_truth/localization, matching PumaSim MatchSupervisorNode.
            tx, ty, tth = (-r.x, -r.y, _wrap_pi(r.theta + math.pi)) if field_flip else (r.x, r.y, r.theta)
            od = Odometer()
            od.x = float(tx)
            od.y = float(ty)
            od.theta = float(tth)
            self.pubs[rname]["loc"].publish(od)
            self.pubs[rname]["odom"].publish(od)

            ls = LowState()
            m0 = MotorState(); m0.q = float(r.head_yaw)
            m1 = MotorState(); m1.q = float(r.head_pitch)
            ls.motor_state_serial = [m0, m1]
            self.pubs[rname]["low"].publish(ls)

            if not publish_det_by_robot.get(rname, True):
                continue

            det = Detections()
            delay_ms = float(det_delay_ms_by_robot.get(rname, 0.0))
            if delay_ms != 0.0:
                det.header.stamp = (
                    now_time - Duration(nanoseconds=int(delay_ms * 1_000_000))
                ).to_msg()
            else:
                det.header.stamp = now
            det.corner_pos = CORNERS
            for bx, by, conf in balls_by_robot.get(rname, []):
                # bx, by are in world coords; apply same team flip before computing robot frame
                tbx, tby = (-bx, -by) if field_flip else (bx, by)
                rx_b, ry_b = _field_to_robot(tx, ty, tth, tbx, tby)
                obj = DetectedObject()
                obj.label = "Ball"
                obj.confidence = float(conf)
                obj.position = [float(rx_b), float(ry_b), 0.1]
                obj.position_projection = [float(rx_b), float(ry_b)]
                # Project physically consistent apparent bbox for CamTrackBall & monocular aerial check
                yaw_b = math.atan2(ry_b, max(0.05, rx_b))
                cx = max(20.0, min(620.0, 320.0 - (yaw_b / math.radians(62.0)) * 640.0))
                fx_sim, fy_sim, cam_z = (349.54, 467.29, 1.05) if r.robot_type == "t1" else (277.45, 252.98, 0.80)
                r_3d = math.hypot(rx_b, ry_b, max(0.2, cam_z - 0.11))
                half_w = max(5.0, min(110.0, 0.5 * (fx_sim * 0.22) / max(0.35, r_3d)))
                half_h = max(5.0, min(110.0, 0.5 * (fy_sim * 0.22) / max(0.35, r_3d)))
                obj.xmin = int(max(10.0, cx - half_w)); obj.xmax = int(min(630.0, cx + half_w))
                obj.ymin = int(max(10.0, 240.0 - half_h)); obj.ymax = int(min(470.0, 240.0 + half_h))
                det.detected_objects.append(obj)
            self.pubs[rname]["det"].publish(det)

    def set_params_live(self, node_name: str, params: dict[str, Any]) -> bool:
        cli = self.create_client(SetParametersAtomically, f"{node_name}/set_parameters_atomically")
        if not cli.wait_for_service(timeout_sec=2.0):
            return False
        plist = []
        for k, v in params.items():
            pv = ParameterValue()
            if isinstance(v, bool):
                pv.type = ParameterType.PARAMETER_BOOL; pv.bool_value = v
            elif isinstance(v, int):
                pv.type = ParameterType.PARAMETER_INTEGER; pv.integer_value = v
            elif isinstance(v, float):
                pv.type = ParameterType.PARAMETER_DOUBLE; pv.double_value = v
            else:
                pv.type = ParameterType.PARAMETER_STRING; pv.string_value = str(v)
            plist.append(Parameter(name=k, value=pv))
        fut = cli.call_async(SetParametersAtomically.Request(parameters=plist))
        end = time.monotonic() + 2.5
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
        return bool(fut.done() and fut.result() and fut.result().result.successful)


def _flatten_yaml_params(yaml_path: Path) -> list[str]:
    import yaml  # type: ignore

    raw = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    params = raw.get("brain_node", {}).get("ros__parameters", {})
    out: list[str] = []

    def _walk(prefix: str, obj: Any) -> None:
        if isinstance(obj, dict):
            for k, v in obj.items():
                _walk(f"{prefix}.{k}" if prefix else k, v)
        else:
            if isinstance(obj, bool):
                val = "true" if obj else "false"
            else:
                val = str(obj)
            out.extend(["-p", f"{prefix}:={val}"])

    _walk("", params)
    return out


def launch_brain_proc(
    *,
    robot_name: str,
    robot_type: str,
    team_id: int,
    player_id: int,
    role: str,
    num_players: int,
    engine: str,
    enable_com: bool = False,
    extra_params: dict[str, Any] | None = None,
) -> subprocess.Popen[str]:
    brain_bin = WS_DIR / "install/brain/lib/brain/brain_node"
    tree_path = WS_DIR / "install/brain/share/brain/behavior_trees/game.xml"
    vision_cfg = WS_DIR / "install/vision/share/vision/config/vision.yaml"
    vision_local = WS_DIR / f"install/pumasim_booster_bridge/share/pumasim_booster_bridge/config/vision_{robot_type}.yaml"
    brain_overlay = WS_DIR / f"install/pumasim_booster_bridge/share/pumasim_booster_bridge/config/brain_{robot_type}.yaml"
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
        "-r", f"/kick_ball:={ns}/kick_ball",
        "-r", f"/brain/goalkeeper/decision:={ns}/brain/goalkeeper/decision",
        "-r", f"/brain/goalkeeper/status:={ns}/brain/goalkeeper/status",
        "-r", f"/tf:={ns}/tf",
        "-r", f"/tf_static:={ns}/tf_static",
        *_flatten_yaml_params(brain_overlay),
        "-p", "use_sim_time:=false",
        "-p", f"tree_file_path:={tree_path}",
        "-p", f"vision_config_path:={vision_cfg}",
        "-p", f"vision_config_local_path:={vision_local}",
        "-p", "game.field_type:=adult_size",
        "-p", f"game.team_id:={team_id}",
        "-p", f"game.player_id:={player_id}",
        "-p", f"game.player_role:={role}",
        "-p", f"game.number_of_players:={num_players}",
        "-p", f"enable_com:={'true' if enable_com else 'false'}",
        "-p", "locator.use_mujoco_localization:=true",
        "-p", f"locator.mujoco_localization_topic:=/{robot_name}/ground_truth/localization",
        "-p", "rerunLog.enable_file:=false",
        "-p", "rerunLog.enable_tcp:=false",
        "-p", "sound.enable:=false",
        "-p", "strategy.cooperation.enable_role_switch:=false",
        "-p", f"goalkeeper.engine:={engine}",
        "-p", "goalkeeper.telemetry.rate_hz:=20.0",
    ]
    for k, v in (extra_params or {}).items():
        val = ("true" if v else "false") if isinstance(v, bool) else str(v)
        cmd.extend(["-p", f"{k}:={val}"])

    log_f = open(f"/tmp/gk_brain_{robot_name}.log", "w")
    return subprocess.Popen(cmd, stdout=log_f, stderr=subprocess.STDOUT, text=True)


def _stop_procs(procs: list[subprocess.Popen[str]]) -> None:
    for p in procs:
        if p.poll() is None:
            p.terminate()
            try:
                p.wait(timeout=3)
            except subprocess.TimeoutExpired:
                p.kill()


def _drain_spin(harness: ScenarioHarness, max_iters: int = 64) -> None:
    rclpy.spin_once(harness, timeout_sec=0.02)
    for _ in range(max_iters - 1):
        rclpy.spin_once(harness, timeout_sec=0.0)


def _wait_ready(harness: ScenarioHarness, robot_name: str, num_players: int = 1, timeout: float = 12.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        harness.publish_world(gc_state=3, num_players=num_players)
        _drain_spin(harness)
        st = harness.robots[robot_name].last_status
        if st and st.get("odom_calibrated") and st.get("game_state") == "PLAY":
            return True
        time.sleep(0.03)
    print(f"[_wait_ready TIMEOUT] {robot_name} last_status={harness.robots[robot_name].last_status}")
    return False


def _run_sim(
    harness: ScenarioHarness,
    duration_sec: float,
    step_fn,
    *,
    dt: float = 0.04,
    num_players: int = 1,
    field_flip: bool = False,
    det_delay_ms_by_robot: dict[str, float] | None = None,
    publish_det_by_robot: dict[str, bool] | None = None,
) -> None:
    t0 = time.monotonic()
    while (elapsed := time.monotonic() - t0) < duration_sec:
        balls = step_fn(elapsed)
        for r in harness.robots.values():
            r.step(dt)
        harness.publish_world(
            gc_state=3,
            num_players=num_players,
            balls_by_robot=balls,
            field_flip=field_flip,
            det_delay_ms_by_robot=det_delay_ms_by_robot,
            publish_det_by_robot=publish_det_by_robot,
        )
        # Keep processing status and RPC messages between observations.
        # Sleeping after a blocking spin added up to 20 ms to each 40 ms step.
        deadline = t0 + elapsed + dt
        while (remaining := deadline - time.monotonic()) > 0:
            rclpy.spin_once(harness, timeout_sec=remaining)
    _drain_spin(harness)


def _run_until(
    harness: ScenarioHarness,
    max_duration_sec: float,
    step_fn,
    predicate,
    *,
    dt: float = 0.04,
    num_players: int = 1,
    field_flip: bool = False,
    det_delay_ms_by_robot: dict[str, float] | None = None,
    publish_det_by_robot: dict[str, bool] | None = None,
) -> bool:
    t0 = time.monotonic()
    while (elapsed := time.monotonic() - t0) < max_duration_sec:
        balls = step_fn(elapsed)
        for r in harness.robots.values():
            r.step(dt)
        harness.publish_world(
            gc_state=3,
            num_players=num_players,
            balls_by_robot=balls,
            field_flip=field_flip,
            det_delay_ms_by_robot=det_delay_ms_by_robot,
            publish_det_by_robot=publish_det_by_robot,
        )
        deadline = t0 + elapsed + dt
        while (remaining := deadline - time.monotonic()) > 0:
            rclpy.spin_once(harness, timeout_sec=remaining)
        _drain_spin(harness)
        if predicate():
            return True
    return bool(predicate())


def _cooldown(harness: ScenarioHarness, sec: float = 1.25, num_players: int = 1) -> None:
    """Publish empty detections > history_msec + activation_hold_msec so predictor clears cleanly."""
    _run_sim(harness, sec, lambda _t: {}, num_players=num_players)


def run_suite(robot_type: str, engine: str, team_id: int) -> dict[str, Any]:
    results: dict[str, Any] = {
        "robot_type": robot_type,
        "engine": engine,
        "scenarios": {},
    }
    profile = load_node_parameters_from_yaml(
        WS_DIR / f"install/pumasim_booster_bridge/share/pumasim_booster_bridge/config/brain_{robot_type}.yaml"
    )
    block_x = OWN_GOAL_X + profile["goalkeeper.blocking.dist_to_goalline"]

    def record(name: str, passed: bool, metrics: dict[str, Any]) -> None:
        results["scenarios"][name] = {"passed": passed, "metrics": metrics}
        tag = "PASS" if passed else "FAIL"
        print(f"  [{tag}] {robot_type}/{engine} :: {name} -> {json.dumps(metrics)}")

    # === Single-robot scenarios (1..7, 10, skill_501, live_tuning) ===
    gk = SimRobot("blue_1", robot_type, block_x, 0.0, 0.0)
    harness = ScenarioHarness(team_id, [gk])
    proc = launch_brain_proc(
        robot_name="blue_1",
        robot_type=robot_type,
        team_id=team_id,
        player_id=1,
        role="goal_keeper",
        num_players=1,
        engine=engine,
        enable_com=False,
    )
    try:
        assert _wait_ready(harness, "blue_1", 1), "brain_node did not become ready"

        # 1. Static ball in front (mid-range bisector + close clearance)
        gk.x, gk.y, gk.theta = block_x, -0.5, 0.0
        gk.decisions_seen.clear(); gk.reasons_seen.clear()
        _run_sim(harness, 1.4, lambda t: {"blue_1": [(-3.0, 1.5, 92.0)]})
        mid_st = dict(gk.last_status)
        mid_y = gk.y
        # Now place ball close in front (within close_ball_range=0.65m)
        gk.x, gk.y, gk.theta = block_x, 0.0, 0.0
        gk.decisions_seen.clear()
        _run_sim(harness, 1.2, lambda t: {"blue_1": [(gk.x + 0.45, 0.0, 95.0)]})
        close_decs = list(gk.decisions_seen)
        if engine == "v2":
            ok1 = (mid_y > -0.25) and any(d in close_decs for d in ("kick", "adjust", "chase"))
        else:
            ok1 = gk.cmd_count > 0
        record("01_static_ball_front", ok1, {
            "bisector_y_after_left_ball": round(mid_y, 3),
            "mid_decision": mid_st.get("decision"),
            "close_decisions": close_decs,
            "cmd_count": gk.cmd_count,
        })

        # 2. Direct & diagonal shots from different distances
        _cooldown(harness)
        gk.x, gk.y, gk.theta = block_x, 0.0, 0.0
        gk.vx = gk.vy = gk.vtheta = 0.0
        gk.decisions_seen.clear()
        shot_max_x = gk.x
        def direct_shot(t: float):
            bx = -2.0 - 3.0 * t
            by = 0.05
            return {"blue_1": [(bx, by, 93.0)]} if bx > OWN_GOAL_X + 0.1 else {}
        _run_sim(harness, 1.1, direct_shot)
        direct_decs = list(gk.decisions_seen)
        direct_st = dict(gk.last_status)
        shot_max_x = gk.x

        # Diagonal shot from further distance toward y=+0.75
        _cooldown(harness)
        gk.x, gk.y, gk.theta = block_x, 0.0, 0.0
        gk.vx = gk.vy = gk.vtheta = 0.0
        gk.decisions_seen.clear(); gk.max_cmd_vy = 0.0
        def diag_shot(t: float):
            bx = -1.2 - 3.6 * t
            by = -0.3 + 0.72 * t
            return {"blue_1": [(bx, by, 93.0)]} if bx > OWN_GOAL_X + 0.1 else {}
        _run_sim(harness, 1.1, diag_shot)
        diag_decs = list(gk.decisions_seen)
        diag_st = dict(gk.last_status)
        ok2 = (
            ("block_shot" in direct_decs and "block_shot" in diag_decs and gk.max_cmd_vy > 0.15)
            if engine == "v2"
            else gk.cmd_count > 0
        )
        record("02_direct_and_diagonal_shots", ok2, {
            "direct_decisions": direct_decs,
            "direct_advance_dx": round(shot_max_x - block_x, 3),
            "diag_decisions": diag_decs,
            "diag_max_vy": round(gk.max_cmd_vy, 3),
            "diag_intercept_y": round(float(diag_st.get("intercept_y", 0.0)), 3),
            "dec_to_cmd_ms": round(float(diag_st.get("decision_to_command_msec", -1.0)), 1),
        })

        # 3. Shots toward BOTH posts (left +1.1m and right -1.1m)
        _cooldown(harness, 1.25)
        gk.x, gk.y, gk.theta = block_x, 0.0, 0.0
        gk.vx = gk.vy = gk.vtheta = 0.0
        gk.decisions_seen.clear(); gk.max_cmd_vy = 0.0
        _run_sim(harness, 1.0, lambda t: {"blue_1": [(-2.5 - 3.2 * t, 0.4 + 0.55 * t, 94.0)]} if -2.5 - 3.2 * t > OWN_GOAL_X + 0.1 else {})
        left_y = gk.y; left_vy = gk.max_cmd_vy; left_decs = list(gk.decisions_seen)

        _cooldown(harness, 1.25)
        gk.x, gk.y, gk.theta = block_x, 0.0, 0.0
        gk.vx = gk.vy = gk.vtheta = 0.0
        gk.decisions_seen.clear(); gk.min_cmd_vy = 0.0
        _run_sim(harness, 1.0, lambda t: {"blue_1": [(-2.5 - 3.2 * t, -0.4 - 0.55 * t, 94.0)]} if -2.5 - 3.2 * t > OWN_GOAL_X + 0.1 else {})
        right_y = gk.y; right_vy = gk.min_cmd_vy; right_decs = list(gk.decisions_seen)

        ok3 = (
            ("block_shot" in left_decs and "block_shot" in right_decs and left_y > 0.10 and right_y < -0.10 and left_vy > 0.2 and right_vy < -0.2)
            if engine == "v2"
            else (left_y > 0.0 and right_y < 0.0)
        )
        record("03_shots_both_posts", ok3, {
            "left_y": round(left_y, 3), "left_max_vy": round(left_vy, 3), "left_decs": left_decs,
            "right_y": round(right_y, 3), "right_min_vy": round(right_vy, 3), "right_decs": right_decs,
        })

        # 4. Ball stops short before reaching block line
        _cooldown(harness, 1.25)
        gk.x, gk.y, gk.theta = block_x, 0.0, 0.0
        gk.decisions_seen.clear()
        # Above the prediction speed threshold, but with insufficient range to reach goal.
        _run_sim(harness, 1.1, lambda t: {"blue_1": [(-1.0 - 1.2 * t, 0.0, 92.0)]})
        short_decs = list(gk.decisions_seen)
        short_reason = gk.last_status.get("prediction_reason")
        ok4 = ("block_shot" not in short_decs and short_reason == "stops_before_block_line") if engine == "v2" else True
        record("04_ball_stops_short", ok4, {
            "decisions": short_decs,
            "prediction_reason": short_reason,
            "speed_est": round(float(gk.last_status.get("speed", 0.0)), 3),
        })

        # 5. Ball passes behind goalkeeper
        gk.x, gk.y, gk.theta = block_x + 0.35, 0.0, 0.0
        gk.decisions_seen.clear()
        _run_sim(harness, 0.9, lambda t: {"blue_1": [(gk.x - 0.35, 0.15, 92.0)]})
        behind_decs = list(gk.decisions_seen)
        behind_st = dict(gk.last_status)
        ok5 = (
            ("recover" in behind_decs and "kick" not in behind_decs and "chase" not in behind_decs and abs(gk.theta) < 0.4)
            if engine == "v2"
            else True
        )
        record("05_ball_passes_behind", ok5, {
            "decisions": behind_decs,
            "perception_state": behind_st.get("perception_state"),
            "rejected_behind_count": behind_st.get("rejected_behind_ball_count"),
            "robot_theta": round(gk.theta, 3),
        })

        # 6. Temporary detection loss during incoming shot (hold window) + reacquire
        _cooldown(harness, 1.25)
        gk.x, gk.y, gk.theta = block_x, 0.0, 0.0
        gk.decisions_seen.clear()
        saw_block_during_loss = False
        saw_reacquired = False
        def loss_shot(t: float):
            nonlocal saw_block_during_loss, saw_reacquired
            bx = -1.8 - 2.6 * t
            by = 0.25 + 0.30 * t
            if 0.36 <= t <= 0.62:  # 260ms temporary detection loss
                if gk.last_status.get("decision") == "block_shot":
                    saw_block_during_loss = True
                return {}
            if t > 0.70 and gk.last_status.get("ball_detected"):
                saw_reacquired = True
            return {"blue_1": [(bx, by, 93.0)]} if bx > OWN_GOAL_X + 0.1 else {}
        _run_sim(harness, 1.15, loss_shot)
        ok6 = ("block_shot" in gk.decisions_seen and saw_block_during_loss and saw_reacquired) if engine == "v2" else True
        record("06_temporary_detection_loss", ok6, {
            "decisions": list(gk.decisions_seen),
            "block_maintained_during_loss": saw_block_during_loss,
            "reacquired_after_loss": saw_reacquired,
            "block_target_source": gk.last_status.get("block_target_source"),
        })

        # 7. False / discontinuous ball observations (teleport jump + outside field)
        _cooldown(harness, 1.25)
        gk.x, gk.y, gk.theta = block_x, 0.0, 0.0
        gk.decisions_seen.clear()
        jump_before = int(gk.last_status.get("rejected_local_jump_count", 0))
        out_before = int(gk.last_status.get("rejected_outside_field_count", 0))
        def noisy_ball(t: float):
            # Isolate the observation filters from the preceding shot and the
            # keeper's response. Both false detections must be in front.
            gk.x, gk.y, gk.theta = block_x, 0.0, 0.0
            if 0.30 <= t <= 0.54:
                return {"blue_1": [(0.0, 3.8, 99.0), (1.0, 5.8, 99.0)]}
            return {"blue_1": [(-4.0, 0.1, 88.0)]}
        _run_sim(harness, 0.9, noisy_ball)
        jump_delta = int(gk.last_status.get("rejected_local_jump_count", 0)) - jump_before
        out_delta = int(gk.last_status.get("rejected_outside_field_count", 0)) - out_before
        ok7 = (jump_delta > 0 and out_delta > 0 and "block_shot" not in gk.decisions_seen) if engine == "v2" else True
        record("07_false_discontinuous_obs", ok7, {
            "rejected_jump_delta": jump_delta,
            "rejected_outside_field_delta": out_delta,
            "decisions": list(gk.decisions_seen),
        })

        # 10. Side swap (second half: robot defending +X, rotated 180° by MatchSupervisorNode)
        _cooldown(harness, 1.25)
        gk.x, gk.y, gk.theta = -block_x, 0.0, math.pi  # world +X goal, facing -X
        gk.vx = gk.vy = gk.vtheta = 0.0
        _run_sim(harness, 0.3, lambda t: {}, field_flip=True)
        gk.decisions_seen.clear(); gk.max_cmd_vy = 0.0
        # World shot moving toward +X goal, toward the robot's left.
        _run_sim(
            harness,
            1.0,
            lambda t: {"blue_1": [(2.5 + 3.2 * t, -0.35 - 0.45 * t, 93.0)]},
            field_flip=True,
        )
        ok10 = ("block_shot" in gk.decisions_seen and gk.max_cmd_vy > 0.2) if engine == "v2" else True
        record("10_side_swap", ok10, {
            "decisions": list(gk.decisions_seen),
            "max_cmd_vy": round(gk.max_cmd_vy, 3),
            "intercept_y_team": round(float(gk.last_status.get("intercept_y", 0.0)), 3),
        })

        # 12. Stale / out-of-order detections & stream interruption (v2)
        if engine == "v2":
            _cooldown(harness, 1.25)
            gk.x, gk.y, gk.theta = block_x, 0.0, 0.0
            gk.vx = gk.vy = gk.vtheta = 0.0
            max_local_age = float(profile["goalkeeper.perception.local_ball_max_age_msec"])

            # Phase 1: Fresh valid detections -> direct vision & track_vision
            fresh_ok = _run_until(
                harness,
                1.5,
                lambda _t: {"blue_1": [(-4.0, 0.1, 95.0)]},
                lambda: (
                    gk.last_status.get("ball_location_known") is True
                    and gk.last_status.get("ball_detected") is True
                    and gk.last_status.get("raw_ball_currently_seen") is True
                    and gk.last_status.get("camera_mode") == "track_vision"
                    and gk.last_status.get("decision") != "find"
                    and 0.0 <= float(gk.last_status.get("local_ball_age_msec", 9999.0)) <= 250.0
                ),
            )
            st_fresh = dict(gk.last_status)

            # Phase 2: Isolated out-of-order / stale detection (1000 ms old at another pos)
            # while the valid observation is still inside its 600 ms window -> must NOT wipe it.
            harness.publish_world(
                gc_state=3,
                num_players=1,
                balls_by_robot={"blue_1": [(-1.0, 2.0, 95.0)]},
                det_delay_ms_by_robot={"blue_1": 1000.0},
            )
            _run_sim(
                harness,
                0.12,
                lambda _t: {},
                publish_det_by_robot={"blue_1": False},
            )
            st_isolated = dict(gk.last_status)
            iso_age = float(st_isolated.get("local_ball_age_msec", 9999.0))
            isolated_ok = (
                0.0 <= iso_age < max_local_age - 50.0
                and st_isolated.get("ball_location_known") is True
                and st_isolated.get("ball_detected") is True
                and st_isolated.get("raw_ball_currently_seen") is True
                and st_isolated.get("camera_mode") == "track_vision"
                and st_isolated.get("decision") != "find"
                and abs(float(st_isolated.get("ball_x", 0.0)) - (-4.0)) < 0.35
            )

            # Phase 3: Sustained stale-only detections (1000 ms old) past local_ball_max_age_msec
            # -> all direct visibility flags expire and camera switches to scan (no track_vision).
            stale_expired = _run_until(
                harness,
                2.5,
                lambda _t: {"blue_1": [(-4.0, 0.1, 95.0)]},
                lambda: (
                    float(gk.last_status.get("local_ball_age_msec", 0.0)) > max_local_age + 100.0
                    and float(gk.last_status.get("raw_ball_age_msec", 0.0)) > max_local_age + 100.0
                    and gk.last_status.get("ball_location_known") is False
                    and gk.last_status.get("ball_detected") is False
                    and gk.last_status.get("raw_ball_currently_seen") is False
                    and gk.last_status.get("decision") == "find"
                    and gk.last_status.get("camera_mode") == "scan"
                ),
                det_delay_ms_by_robot={"blue_1": 1000.0},
            )
            _run_sim(
                harness,
                0.24,
                lambda _t: {"blue_1": [(-4.0, 0.1, 95.0)]},
                det_delay_ms_by_robot={"blue_1": 1000.0},
            )
            st_stale = dict(gk.last_status)
            stale_ok = (
                stale_expired
                and float(st_stale.get("local_ball_age_msec", 0.0)) > max_local_age
                and float(st_stale.get("raw_ball_age_msec", 0.0)) > max_local_age
                and st_stale.get("ball_location_known") is False
                and st_stale.get("ball_detected") is False
                and st_stale.get("raw_ball_currently_seen") is False
                and st_stale.get("decision") == "find"
                and st_stale.get("camera_mode") == "scan"
                and st_stale.get("active_ball_source") == "none"
                and st_stale.get("perception_state") == "searching"
            )

            # Phase 4: Recovery on fresh detection -> direct visibility & track_vision restored.
            rec1_ok = _run_until(
                harness,
                2.0,
                lambda _t: {"blue_1": [(-4.0, 0.1, 95.0)]},
                lambda: (
                    gk.last_status.get("ball_location_known") is True
                    and gk.last_status.get("ball_detected") is True
                    and gk.last_status.get("raw_ball_currently_seen") is True
                    and gk.last_status.get("camera_mode") == "track_vision"
                    and gk.last_status.get("decision") != "find"
                    and 0.0 <= float(gk.last_status.get("local_ball_age_msec", 9999.0)) <= 300.0
                ),
            )
            st_rec1 = dict(gk.last_status)

            # Phase 5: Complete detection stream interruption -> expires coherently to find + scan.
            drop_expired = _run_until(
                harness,
                2.5,
                lambda _t: {},
                lambda: (
                    float(gk.last_status.get("local_ball_age_msec", 0.0)) > max_local_age + 100.0
                    and float(gk.last_status.get("raw_ball_age_msec", 0.0)) > max_local_age + 100.0
                    and gk.last_status.get("ball_location_known") is False
                    and gk.last_status.get("ball_detected") is False
                    and gk.last_status.get("raw_ball_currently_seen") is False
                    and gk.last_status.get("decision") == "find"
                    and gk.last_status.get("camera_mode") == "scan"
                ),
                publish_det_by_robot={"blue_1": False},
            )
            _run_sim(
                harness,
                0.24,
                lambda _t: {},
                publish_det_by_robot={"blue_1": False},
            )
            st_drop = dict(gk.last_status)
            drop_ok = (
                drop_expired
                and float(st_drop.get("local_ball_age_msec", 0.0)) > max_local_age
                and float(st_drop.get("raw_ball_age_msec", 0.0)) > max_local_age
                and st_drop.get("ball_location_known") is False
                and st_drop.get("ball_detected") is False
                and st_drop.get("raw_ball_currently_seen") is False
                and st_drop.get("decision") == "find"
                and st_drop.get("camera_mode") == "scan"
                and st_drop.get("active_ball_source") == "none"
            )

            # Phase 6: Recovery after stream interruption -> direct vision & track_vision restored.
            rec2_ok = _run_until(
                harness,
                2.0,
                lambda _t: {"blue_1": [(-4.0, 0.1, 95.0)]},
                lambda: (
                    gk.last_status.get("ball_location_known") is True
                    and gk.last_status.get("ball_detected") is True
                    and gk.last_status.get("raw_ball_currently_seen") is True
                    and gk.last_status.get("camera_mode") == "track_vision"
                    and gk.last_status.get("decision") != "find"
                    and 0.0 <= float(gk.last_status.get("local_ball_age_msec", 9999.0)) <= 300.0
                ),
            )
            st_rec2 = dict(gk.last_status)

            ok12 = fresh_ok and isolated_ok and stale_ok and rec1_ok and drop_ok and rec2_ok
            record("12_stale_and_out_of_order_detections", ok12, {
                "fresh": {
                    "ok": fresh_ok,
                    "age_ms": round(float(st_fresh.get("local_ball_age_msec", -1.0)), 1),
                    "decision": st_fresh.get("decision"),
                    "camera_mode": st_fresh.get("camera_mode"),
                },
                "isolated_stale": {
                    "ok": isolated_ok,
                    "age_ms": round(iso_age, 1),
                    "ball_x": round(float(st_isolated.get("ball_x", 0.0)), 2),
                    "ball_detected": st_isolated.get("ball_detected"),
                    "camera_mode": st_isolated.get("camera_mode"),
                },
                "stale_expired": {
                    "ok": stale_ok,
                    "age_ms": round(float(st_stale.get("local_ball_age_msec", -1.0)), 1),
                    "raw_age_ms": round(float(st_stale.get("raw_ball_age_msec", -1.0)), 1),
                    "known": st_stale.get("ball_location_known"),
                    "detected": st_stale.get("ball_detected"),
                    "raw_seen": st_stale.get("raw_ball_currently_seen"),
                    "decision": st_stale.get("decision"),
                    "camera_mode": st_stale.get("camera_mode"),
                },
                "recovery_after_stale": {
                    "ok": rec1_ok,
                    "age_ms": round(float(st_rec1.get("local_ball_age_msec", -1.0)), 1),
                    "decision": st_rec1.get("decision"),
                    "camera_mode": st_rec1.get("camera_mode"),
                },
                "stream_interruption": {
                    "ok": drop_ok,
                    "age_ms": round(float(st_drop.get("local_ball_age_msec", -1.0)), 1),
                    "known": st_drop.get("ball_location_known"),
                    "detected": st_drop.get("ball_detected"),
                    "raw_seen": st_drop.get("raw_ball_currently_seen"),
                    "decision": st_drop.get("decision"),
                    "camera_mode": st_drop.get("camera_mode"),
                },
                "recovery_after_drop": {
                    "ok": rec2_ok,
                    "age_ms": round(float(st_rec2.get("local_ball_age_msec", -1.0)), 1),
                    "decision": st_rec2.get("decision"),
                    "camera_mode": st_rec2.get("camera_mode"),
                },
            })

        # Bonus A: Skill 501 fallback (request visual kick -> bridge returns 501 -> fallback to default)
        if engine == "v2":
            gk.x, gk.y, gk.theta = block_x, 0.0, 0.0
            gk.vx = gk.vy = gk.vtheta = 0.0
            _cooldown(harness, 1.25)
            ok_set = harness.set_params_live("/brain_blue_1", {"goalkeeper.kick.type": "visual"})
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                _run_sim(harness, 0.25, lambda t: {"blue_1": [(gk.x + 0.42, 0.0, 95.0)]})
                if (not gk.last_status.get("skill_visual_kick_available", True)
                        and gk.last_status.get("kick_type") == "default"):
                    break
            st501 = dict(gk.last_status)
            ok_501 = ok_set and (not st501.get("skill_visual_kick_available", True)) and st501.get("kick_type") == "default"
            record("bonus_skill_501_fallback", ok_501, {
                "rpc_501_sent": gk.rpc_501_sent,
                "visual_kick_available": st501.get("skill_visual_kick_available"),
                "effective_kick_type": st501.get("kick_type"),
                "reason": st501.get("skill_visual_kick_reason"),
            })
            # Restore default kick type and test live tuning of blocking.dist_to_goalline
            ok_tune = harness.set_params_live(
                "/brain_blue_1",
                {"goalkeeper.kick.type": "default", "goalkeeper.blocking.dist_to_goalline": 0.65},
            )
            deadline = time.monotonic() + 2.0
            new_blx = float(gk.last_status.get("block_line_x", 0.0))
            while time.monotonic() < deadline and abs(new_blx - (OWN_GOAL_X + 0.65)) >= 0.02:
                _run_sim(harness, 0.2, lambda t: {"blue_1": [(-3.0, 0.0, 90.0)]})
                new_blx = float(gk.last_status.get("block_line_x", 0.0))
            ok_live = ok_tune and abs(new_blx - (OWN_GOAL_X + 0.65)) < 0.02
            record("bonus_live_tuning_no_recompile", ok_live, {
                "block_line_x": round(new_blx, 3),
                "expected": round(OWN_GOAL_X + 0.65, 3),
            })

        # Check head limits compliance for robot type
        yaw_cap = profile["robot.head_yaw_limit_left"] + 0.01
        pitch_cap = profile["robot.head_pitch_limit_down"] + 0.01
        pitch_min = profile["robot.head_pitch_limit_up"] - 0.01
        vx_cap = profile["robot.vx_limit"] + 0.01
        vx_min = profile["robot.vx_min"] - 0.01
        vy_cap = profile["robot.vy_limit"] + 0.01
        head_ok = (
            gk.cmd_count > 0 and gk.max_abs_head_yaw <= yaw_cap
            and gk.max_head_pitch <= pitch_cap and gk.min_head_pitch >= pitch_min
            and gk.max_abs_vx <= vx_cap and gk.min_vx >= vx_min
            and gk.max_abs_vy <= vy_cap
        )
        record("bonus_head_and_vel_limits", head_ok, {
            "max_abs_head_yaw": round(gk.max_abs_head_yaw, 3),
            "yaw_limit": yaw_cap,
            "max_head_pitch": round(gk.max_head_pitch, 3),
            "pitch_limit": pitch_cap,
            "max_abs_vx": round(gk.max_abs_vx, 3),
            "min_vx": round(gk.min_vx, 3),
            "max_abs_vy": round(gk.max_abs_vy, 3),
        })
    finally:
        _stop_procs([proc])
        harness.destroy_node()

    # === Multi-robot scenarios (8: comm loss & recovery, 9: goalie vs striker contest, 11: striker regression) ===
    if engine == "v2":
        # The goalkeeper reuses the same topic names in a new process.
        # Recreate the DDS participant to avoid retaining the old endpoints.
        rclpy.shutdown()
        rclpy.init()
        gk2 = SimRobot("blue_1", robot_type, block_x, 0.0, 0.0)
        st2 = SimRobot("blue_2", robot_type, -2.5, 0.3, 0.0)
        h2 = ScenarioHarness(team_id + 1, [gk2, st2])
        p_gk = launch_brain_proc(
            robot_name="blue_1", robot_type=robot_type, team_id=team_id + 1,
            player_id=1, role="goal_keeper", num_players=2, engine="v2", enable_com=True,
        )
        p_st = launch_brain_proc(
            robot_name="blue_2", robot_type=robot_type, team_id=team_id + 1,
            player_id=2, role="striker", num_players=2, engine="v2", enable_com=True,
        )
        try:
            assert _wait_ready(h2, "blue_1", 2), "goalkeeper did not become ready in the two-player test"
            assert _wait_ready(h2, "blue_2", 2), "striker did not become ready in the two-player test"

            # 9. Goalie & striker contesting ball + 11. Striker regression
            # Case A: Ball at (-2.0, 0.2) near striker -> striker leads & moves (cmd_count > 0), goalie retreats/holds
            st2.cmd_count = 0
            gk2.decisions_seen.clear()
            _run_sim(
                h2, 1.6,
                lambda t: {"blue_1": [(-2.0, 0.2, 90.0)], "blue_2": [(-2.0, 0.2, 92.0)]},
                num_players=2,
            )
            mid_lead = gk2.last_status.get("team_lead")
            mid_dec = gk2.last_status.get("decision")
            striker_cmds = st2.cmd_count
            striker_moved = math.hypot(st2.x - (-2.5), st2.y - 0.3)

            # Case B: Ball close to goalkeeper (-6.1, 0.0) -> goalie clears immediately despite striker nearby
            _cooldown(h2, 0.45, num_players=2)
            gk2.x, gk2.y, gk2.theta = block_x, 0.0, 0.0
            gk2.decisions_seen.clear()
            _run_sim(
                h2, 1.2,
                lambda t: {"blue_1": [(gk2.x + 0.45, 0.0, 95.0)], "blue_2": [(gk2.x + 0.45, 0.0, 88.0)]},
                num_players=2,
            )
            close_gk_decs = list(gk2.decisions_seen)
            ok9 = (mid_lead is False and mid_dec == "retreat" and any(d in close_gk_decs for d in ("kick", "adjust")))
            record("09_goalie_striker_contest", ok9, {
                "midfield_goalie_lead": mid_lead,
                "midfield_goalie_decision": mid_dec,
                "close_goalie_decisions": close_gk_decs,
            })
            ok11 = striker_cmds > 5 and striker_moved > 0.05
            record("11_striker_regression", ok11, {
                "striker_cmd_count": striker_cmds,
                "striker_displacement_m": round(striker_moved, 3),
                "striker_final_xy": (round(st2.x, 2), round(st2.y, 2)),
            })

            # 8. Comm loss & recovery
            # Step 1: Goalkeeper sees fresh ball, then receives only stale 1000 ms detections
            # while striker reports fresh ball -> keeper expires direct vision & orients to
            # teammate hint without claiming direct detection.
            _cooldown(h2, 1.25, num_players=2)
            gk2.x, gk2.y, gk2.theta = block_x, 0.0, 0.0
            st2.x, st2.y, st2.theta = -1.5, 0.5, 0.0
            _run_sim(
                h2,
                0.45,
                lambda t: {"blue_1": [(-3.5, 0.2, 92.0)], "blue_2": [(0.5, 1.0, 92.0)]},
                num_players=2,
            )
            _run_until(
                h2,
                2.0,
                lambda t: {"blue_1": [(-3.5, 0.2, 92.0)], "blue_2": [(0.5, 1.0, 92.0)]},
                lambda: (
                    bool(gk2.last_status.get("team_ball_reliable"))
                    and gk2.last_status.get("ball_location_known") is False
                    and gk2.last_status.get("ball_detected") is False
                    and gk2.last_status.get("raw_ball_currently_seen") is False
                    and gk2.last_status.get("camera_mode") == "track_team_hint"
                ),
                num_players=2,
                det_delay_ms_by_robot={"blue_1": 1000.0},
            )
            tm_seen = bool(gk2.last_status.get("team_ball_reliable"))
            tm_dec = gk2.last_status.get("decision")
            tm_cam_mode = gk2.last_status.get("camera_mode")
            tm_direct = bool(gk2.last_status.get("ball_detected"))
            tm_raw_seen = bool(gk2.last_status.get("raw_ball_currently_seen"))

            # Step 2: Kill striker -> wait 5.8s > COM_TIMEOUT=5s -> autonomous_no_comm=True & goalie still claims ball!
            _stop_procs([p_st])
            # Allow time for the last heartbeat, the 5 s timeout and telemetry.
            _run_sim(h2, 6.5, lambda t: {"blue_1": [(gk2.x + 1.5, 0.0, 92.0)]}, num_players=2)
            auto_no_comm = bool(gk2.last_status.get("autonomous_no_comm"))
            alive_after_loss = int(gk2.last_status.get("alive_teammate_count", -1))
            dec_during_loss = gk2.last_status.get("decision")

            # Step 3: Relaunch striker -> verify recovery (alive_teammate_count == 1, autonomous_no_comm == False)
            st2.last_status.clear()
            p_st = launch_brain_proc(
                robot_name="blue_2", robot_type=robot_type, team_id=team_id + 1,
                player_id=2, role="striker", num_players=2, engine="v2", enable_com=True,
            )
            assert _wait_ready(h2, "blue_2", 2, timeout=10.0), "restarted striker did not become ready"
            _run_sim(h2, 1.8, lambda t: {"blue_2": [(0.0, 0.5, 92.0)]}, num_players=2)
            recovered_alive = int(gk2.last_status.get("alive_teammate_count", 0))
            recovered_auto = bool(gk2.last_status.get("autonomous_no_comm"))
            ok8 = (
                tm_seen
                and tm_dec == "retreat"
                and tm_cam_mode == "track_team_hint"
                and not tm_direct
                and not tm_raw_seen
                and auto_no_comm
                and alive_after_loss == 0
                and dec_during_loss in ("chase", "adjust", "kick")
                and recovered_alive == 1
                and not recovered_auto
            )
            record("08_comm_loss_and_recovery", ok8, {
                "team_ball_hint_seen": tm_seen,
                "team_ball_decision": tm_dec,
                "team_ball_camera_mode": tm_cam_mode,
                "team_ball_direct_detected": tm_direct,
                "autonomous_after_loss": auto_no_comm,
                "alive_after_loss": alive_after_loss,
                "decision_during_loss": dec_during_loss,
                "recovered_alive": recovered_alive,
                "recovered_autonomous": recovered_auto,
            })
        finally:
            _stop_procs([p_gk, p_st])
            h2.destroy_node()

    return results


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot-type", default="t1", choices=["t1", "k1"])
    parser.add_argument("--engine", default="v2", choices=["v2", "legacy"])
    parser.add_argument("--team-id", type=int, default=72)
    parser.add_argument("--json-out", default="")
    args = parser.parse_args()

    rclpy.init()
    try:
        res = run_suite(args.robot_type, args.engine, args.team_id)
    finally:
        rclpy.shutdown()

    if args.json_out:
        Path(args.json_out).write_text(json.dumps(res, indent=2), encoding="utf-8")

    passed = sum(1 for v in res["scenarios"].values() if v["passed"])
    total = len(res["scenarios"])
    print(f"\nSUMMARY ({args.robot_type}/{args.engine}): {passed}/{total} scenarios PASSED")
    if passed != total:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
