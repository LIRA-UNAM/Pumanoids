#!/usr/bin/env python3
"""Reproducible live functional validation of HSL set plays, anti-loop open-play passing,
path planning, and goalkeeper outlet/comm-loss using real compiled `brain_node` processes
+ `PumaSim` (`restructuring_world`).

Supports both KidSize (`--robot-type k1`, `robocup_kid_2026`, 9x6 m) and
AdultSize (`--robot-type t1`, `robocup_msl_2026`, 14x9 m).

Scenarios (isolated clean MuJoCo episodes):
  - Ep A (Set plays + clear finish):
      S1_kickoff_legal_restart
      S2_clear_close_shot
      S3_throw_in_no_illegal_direct_goal
  - Ep B (Open-play pass + jitter + live anti ping-pong):
      S4_blocked_shot_pass_no_oscillation
      S6_anti_ping_pong_live
  - Ep C (Blocked shot + blocked pass lane):
      S5_blocked_shot_dribble_evade
  - Ep D (Field path planning bounds + obstacle-aware updateCostToKick):
      S7_path_planning_bounds_and_cost_lead
  - Ep E (Goalkeeper GOAL_KICK outlet pass vs real communication loss):
      S8_goalkeeper_outlet_vs_comm_loss

Run from WSL via `uv`:
  source /opt/ros/jazzy/setup.bash && source install/setup.bash
  ROS_DOMAIN_ID=77 MUJOCO_GL=egl uv run --no-project --python /usr/bin/python3 \
    scripts/validate_tactics_pumasim.py --robot-type k1
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import time
from typing import Any

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from booster_interface.msg import Odometer
from brain.msg import Kick
from game_controller_interface.msg import GameControlData, RobotInfo, TeamInfo
from geometry_msgs.msg import Twist
from rosgraph_msgs.msg import Clock
from vision_interface.msg import DetectedObject, Detections

WS_DIR = Path(__file__).resolve().parents[1]
PUMASIM_DIR = Path(os.environ.get("PUMASIM_ROOT", WS_DIR.parent.parent / "PumaSim"))

# Exact x86_64 C++ layout of TeamCommunicationMsg V4 (152 bytes)
_UDP_FMT = "=5i4?3d3d3d2d2i?3xi2d2i"
_UDP_SIZE = struct.calcsize(_UDP_FMT)
assert _UDP_SIZE == 152, f"Unexpected TeamCommunicationMsg size: {_UDP_SIZE}"


def _wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _field_to_robot(fx: float, fy: float, rx: float, ry: float, rth: float) -> tuple[float, float]:
    dx = fx - rx
    dy = fy - ry
    c = math.cos(rth)
    s = math.sin(rth)
    return (c * dx + s * dy, -s * dx + c * dy)


def _robot_to_field(lx: float, ly: float, rx: float, ry: float, rth: float) -> tuple[float, float]:
    c = math.cos(rth)
    s = math.sin(rth)
    return (rx + c * lx - s * ly, ry + s * lx + c * ly)


def _aims_into_goal(bx: float, by: float, kick_dir: float, half_len: float, half_goal: float) -> bool:
    dx = math.cos(kick_dir)
    dy = math.sin(kick_dir)
    if dx <= 1e-4 or bx >= half_len:
        return False
    t = (half_len - bx) / dx
    if t <= 0.0:
        return False
    y_at_goal = by + t * dy
    return abs(y_at_goal) <= (half_goal + 0.25)


def _field_profile(robot_type: str, world_override: str | None) -> dict[str, Any]:
    if robot_type == "t1":
        return {
            "robot_type": "t1",
            "controller": "t1_walk",
            "world": world_override or "robocup_msl_2026",
            "length": 14.0,
            "width": 9.0,
            "half_len": 7.0,
            "half_w": 4.5,
            "half_goal": 1.3,
        }
    return {
        "robot_type": "k1",
        "controller": "k1_walk",
        "world": world_override or "robocup_kid_2026",
        "length": 9.0,
        "width": 6.0,
        "half_len": 4.5,
        "half_w": 3.0,
        "half_goal": 0.9,
    }


def _write_pumasim_config(
    path: Path,
    profile: dict[str, Any],
    b1_xy: tuple[float, float],
    b2_xy: tuple[float, float],
) -> None:
    rtype = profile["robot_type"]
    ctrl = profile["controller"]
    cfg = f"""world: {profile['world']}

simulation:
  headless: true
  realtime: true

rendering:
  visualizer: mujoco
  visual_quality: low_poly
  render_fps: 20
  shadows: false
  reflections: false
  skybox: false
  robot_lights: false

robots:
  - name: blue_1
    type: {rtype}
    team: blue
    position: [{b1_xy[0]}, {b1_xy[1]}, 0.0]
    yaw: 0.0
    controller: {ctrl}
    command: [0.0, 0.0, 0.0]
    keyboard_control: false
    camera:
      enabled: false
  - name: blue_2
    type: {rtype}
    team: blue
    position: [{b2_xy[0]}, {b2_xy[1]}, 0.0]
    yaw: 0.0
    controller: {ctrl}
    command: [0.0, 0.0, 0.0]
    keyboard_control: false
    camera:
      enabled: false
"""
    path.write_text(cfg, encoding="utf-8")


class UdpTeamSniffer:
    """Non-blocking listener for real compiled TeamCommunicationMsg V4 UDP broadcasts."""

    def __init__(self, team_id: int) -> None:
        self.team_id = team_id
        self.port = 10000 + team_id
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if hasattr(socket, "SO_REUSEPORT"):
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        self.sock.bind(("0.0.0.0", self.port))
        self.sock.setblocking(False)
        self.packets: dict[int, list[dict[str, Any]]] = {}

    def poll(self) -> None:
        while True:
            try:
                data, _ = self.sock.recvfrom(512)
            except BlockingIOError:
                break
            if len(data) < _UDP_SIZE:
                continue
            vals = struct.unpack(_UDP_FMT, data[:_UDP_SIZE])
            if vals[0] != 31203 or vals[2] != self.team_id:
                continue
            pid = int(vals[3])
            pkt = {
                "player_id": pid,
                "role": int(vals[4]),
                "is_alive": bool(vals[5]),
                "is_lead": bool(vals[6]),
                "ball_detected": bool(vals[7]),
                "ball_known": bool(vals[8]),
                "cost": float(vals[11]),
                "pose": (float(vals[15]), float(vals[16]), float(vals[17])),
                "kick_dir": float(vals[18]),
                "pass_receiver_id": int(vals[23]),
                "pass_target": (float(vals[24]), float(vals[25])),
                "last_passer_id": int(vals[26]),
                "pass_chain_count": int(vals[27]),
            }
            self.packets.setdefault(pid, []).append(pkt)

    def clear(self) -> None:
        self.packets.clear()

    def close(self) -> None:
        try:
            self.sock.close()
        except Exception:
            pass


class TacticsHarness(Node):
    def __init__(self, team_id: int, b1_xy: tuple[float, float], b2_xy: tuple[float, float]) -> None:
        super().__init__("tactics_pumasim_harness")
        self.team_id = team_id
        self.clock_msg: Clock | None = None
        self.poses: dict[str, tuple[float, float, float]] = {
            "blue_1": (b1_xy[0], b1_xy[1], 0.0),
            "blue_2": (b2_xy[0], b2_xy[1], 0.0),
        }
        self.pose_history: dict[str, list[tuple[float, float, float]]] = {"blue_1": [], "blue_2": []}
        self.odom_seen = {"blue_1": 0, "blue_2": 0}
        self.kicks: dict[str, list[dict[str, Any]]] = {"blue_1": [], "blue_2": []}
        self.cmds: dict[str, list[tuple[float, float, float]]] = {"blue_1": [], "blue_2": []}

        clock_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(Clock, "/clock", self._on_clock, clock_qos)
        self.pub_gc = self.create_publisher(GameControlData, "/robocup/game_controller", 10)
        self.pub_det = {
            "blue_1": self.create_publisher(Detections, "/blue_1/booster/booster_vision/detection", 10),
            "blue_2": self.create_publisher(Detections, "/blue_2/booster/booster_vision/detection", 10),
        }
        self.create_subscription(Odometer, "/blue_1/ground_truth/localization", lambda m: self._on_odom("blue_1", m), 10)
        self.create_subscription(Odometer, "/blue_2/ground_truth/localization", lambda m: self._on_odom("blue_2", m), 10)
        self.create_subscription(Kick, "/blue_1/booster/kick_ball", lambda m: self._on_kick("blue_1", m), 10)
        self.create_subscription(Kick, "/blue_2/booster/kick_ball", lambda m: self._on_kick("blue_2", m), 10)
        self.create_subscription(Twist, "/blue_1/cmd_vel", lambda m: self._on_cmd("blue_1", m), 10)
        self.create_subscription(Twist, "/blue_2/cmd_vel", lambda m: self._on_cmd("blue_2", m), 10)

    def _on_clock(self, msg: Clock) -> None:
        self.clock_msg = msg

    def _on_odom(self, name: str, msg: Odometer) -> None:
        pose = (float(msg.x), float(msg.y), float(msg.theta))
        self.poses[name] = pose
        self.pose_history[name].append(pose)
        self.odom_seen[name] += 1

    def _on_kick(self, name: str, msg: Kick) -> None:
        rx, ry, _ = self.poses[name]
        self.kicks[name].append(
            {
                "x": float(msg.x),
                "y": float(msg.y),
                "dir_robot": float(msg.dir),
                "goal_x_robot": float(msg.goal_x),
                "goal_y_robot": float(msg.goal_y),
                "theta_field": float(msg.robot_theta_to_field),
                "kick_dir_field": _wrap_pi(float(msg.robot_theta_to_field) + float(msg.dir)),
                "goal_field": _robot_to_field(float(msg.goal_x), float(msg.goal_y), rx, ry, float(msg.robot_theta_to_field)),
                "power": float(msg.power),
            }
        )

    def _on_cmd(self, name: str, msg: Twist) -> None:
        self.cmds[name].append((float(msg.linear.x), float(msg.linear.y), float(msg.angular.z)))

    def clear_buffers(self) -> None:
        for k in self.kicks:
            self.kicks[k].clear()
        for k in self.cmds:
            self.cmds[k].clear()
        for k in self.pose_history:
            self.pose_history[k].clear()

    def _stamp(self):
        return self.clock_msg.clock if self.clock_msg is not None else self.get_clock().now().to_msg()

    def publish_gc(
        self,
        *,
        state: int = 3,
        secondary_state: int = 0,
        kick_off_team: int | None = None,
        stopped: bool = False,
        secondary_time: int = 0,
        packet_number: int = 1,
    ) -> None:
        gc = GameControlData()
        gc.version = 20
        gc.packet_number = packet_number % 256
        gc.players_per_team = 3
        gc.state = state
        gc.secondary_state = secondary_state
        gc.kick_off_team = self.team_id if kick_off_team is None else kick_off_team
        gc.stopped = stopped
        gc.secondary_time = secondary_time
        t0 = TeamInfo(); t0.team_number = self.team_id; t0.goalkeeper = 1; t0.players = [RobotInfo() for _ in range(20)]
        t1 = TeamInfo(); t1.team_number = self.team_id + 1; t1.goalkeeper = 1; t1.players = [RobotInfo() for _ in range(20)]
        gc.teams = [t0, t1]
        self.pub_gc.publish(gc)

    def publish_detections(self, *, ball_xy: tuple[float, float], opponents_xy: list[tuple[float, float]]) -> None:
        stamp = self._stamp()
        for name, (rx, ry, rth) in self.poses.items():
            det = Detections()
            det.header.stamp = stamp
            det.header.frame_id = "camera"
            objs: list[DetectedObject] = []

            bx_r, by_r = _field_to_robot(ball_xy[0], ball_xy[1], rx, ry, rth)
            bobj = DetectedObject()
            bobj.label = "Ball"
            bobj.confidence = 96.0
            bobj.xmin, bobj.xmax, bobj.ymin, bobj.ymax = 300, 340, 220, 260
            bobj.position = [float(bx_r), float(by_r), 0.0]
            bobj.position_projection = [float(bx_r), float(by_r), 0.0]
            objs.append(bobj)

            for ox, oy in opponents_xy:
                ox_r, oy_r = _field_to_robot(ox, oy, rx, ry, rth)
                oobj = DetectedObject()
                oobj.label = "Opponent"
                oobj.confidence = 92.0
                oobj.xmin, oobj.xmax, oobj.ymin, oobj.ymax = 260, 380, 100, 380
                oobj.position = [float(ox_r), float(oy_r), 0.0]
                oobj.position_projection = [float(ox_r), float(oy_r), 0.0]
                objs.append(oobj)

            det.detected_objects = objs
            self.pub_det[name].publish(det)


def _kill_group(proc: subprocess.Popen[Any] | None) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        proc.wait(timeout=5)
    except Exception:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except Exception:
            pass


def _run_episode(
    *,
    tag: str,
    profile: dict[str, Any],
    team_id: int,
    b1_xy: tuple[float, float],
    b2_xy: tuple[float, float],
    fn,
    b1_id: int = 2,
    b1_role: str = "striker",
    b2_id: int = 3,
    b2_role: str = "striker",
    init_ball_xy: tuple[float, float] | None = None,
) -> dict[str, Any]:
    cfg_path = Path(f"/tmp/pumasim_tactics_{profile['robot_type']}_{tag}.yaml")
    _write_pumasim_config(cfg_path, profile, b1_xy, b2_xy)
    sim_log = open(f"/tmp/pumasim_tactics_{profile['robot_type']}_{tag}_sim.log", "w")
    b1_log = open(f"/tmp/pumasim_tactics_{profile['robot_type']}_{tag}_b1.log", "w")
    b2_log = open(f"/tmp/pumasim_tactics_{profile['robot_type']}_{tag}_b2.log", "w")

    sim_cmd = [
        "uv", "run", "--locked", "--no-sync",
        "pumanoids-sim", "run", "--config", str(cfg_path), "--headless", "--ros2",
    ]

    def _robot_launch(name: str, player_id: int, role: str) -> list[str]:
        return [
            "ros2", "launch", "pumasim_booster_bridge", "robocup_demo_robot.launch.py",
            f"robot_name:={name}",
            f"scenario:={cfg_path}",
            f"robot_type:={profile['robot_type']}",
            "namespaced:=true",
            "enable_bridge:=true",
            "enable_vision:=false",
            "enable_brain:=true",
            "enable_com:=true",
            "use_mujoco_localization:=true",
            f"team_id:={team_id}",
            f"player_id:={player_id}",
            f"player_role:={role}",
            "number_of_players:=3",
        ]

    p_sim = p_b1 = p_b2 = None
    h = TacticsHarness(team_id, b1_xy, b2_xy)
    sniffer = UdpTeamSniffer(team_id)
    pkt = 1

    def step_for(
        duration_s: float,
        *,
        ball_fn,
        opponents_fn,
        state: int = 3,
        secondary_state: int = 0,
        stopped: bool = False,
        secondary_time: int = 0,
    ) -> None:
        nonlocal pkt
        t0 = time.monotonic()
        step_i = 0
        while time.monotonic() - t0 < duration_s:
            pkt += 1
            ball_xy = ball_fn(h.poses, step_i) if callable(ball_fn) else ball_fn
            opps = opponents_fn(h.poses, step_i) if callable(opponents_fn) else opponents_fn
            h.publish_gc(
                state=state,
                secondary_state=secondary_state,
                stopped=stopped,
                secondary_time=secondary_time,
                packet_number=pkt,
            )
            h.publish_detections(ball_xy=ball_xy, opponents_xy=opps)
            rclpy.spin_once(h, timeout_sec=0.04)
            sniffer.poll()
            time.sleep(0.04)
            step_i += 1

    def kill_blue2() -> None:
        nonlocal p_b2
        _kill_group(p_b2)
        p_b2 = None

    try:
        p_sim = subprocess.Popen(sim_cmd, cwd=str(PUMASIM_DIR), stdout=sim_log, stderr=subprocess.STDOUT, start_new_session=True)
        # Always wait until PumaSim is live and publishing /clock + ground_truth before launching brain_node
        t_sim = time.monotonic()
        while time.monotonic() - t_sim < 20.0:
            rclpy.spin_once(h, timeout_sec=0.05)
            if h.clock_msg is not None and h.odom_seen["blue_1"] > 0 and h.odom_seen["blue_2"] > 0:
                break
            time.sleep(0.05)

        p_b1 = subprocess.Popen(_robot_launch("blue_1", b1_id, b1_role), cwd=str(WS_DIR), stdout=b1_log, stderr=subprocess.STDOUT, start_new_session=True)
        p_b2 = subprocess.Popen(_robot_launch("blue_2", b2_id, b2_role), cwd=str(WS_DIR), stdout=b2_log, stderr=subprocess.STDOUT, start_new_session=True)

        t_wait = time.monotonic()
        wait_ball = init_ball_xy if init_ball_xy is not None else (b1_xy[0] + 0.5, b1_xy[1])
        while time.monotonic() - t_wait < 25.0:
            pkt += 1
            if h.clock_msg is not None:
                h.publish_gc(state=2, secondary_state=0, packet_number=pkt)
                h.publish_detections(ball_xy=wait_ball, opponents_xy=[])
            rclpy.spin_once(h, timeout_sec=0.05)
            sniffer.poll()
            b1_ready = bool(sniffer.packets.get(b1_id)) and sniffer.packets[b1_id][-1]["ball_known"]
            b2_ready = bool(sniffer.packets.get(b2_id)) and sniffer.packets[b2_id][-1]["ball_known"]
            if (
                h.clock_msg is not None
                and h.odom_seen["blue_1"] > 0
                and h.odom_seen["blue_2"] > 0
                and h.pub_gc.get_subscription_count() >= 2
                and h.pub_det["blue_1"].get_subscription_count() >= 1
                and h.pub_det["blue_2"].get_subscription_count() >= 1
                and b1_ready
                and b2_ready
            ):
                break
            time.sleep(0.05)
        time.sleep(0.4)

        return fn(h, sniffer, step_for, profile, kill_blue2)
    finally:
        _kill_group(p_b1)
        _kill_group(p_b2)
        _kill_group(p_sim)
        sniffer.close()
        sim_log.close()
        b1_log.close()
        b2_log.close()
        h.destroy_node()
        time.sleep(1.5)


def _episode_setplays_and_finish(h, _sniffer, step_for, p, _kill_b2) -> dict[str, Any]:
    res: dict[str, Any] = {}
    hl, hw, hg = p["half_len"], p["half_w"], p["half_goal"]

    # Warm-up in SET at kickoff spot
    step_for(2.5, ball_fn=(0.0, 0.0), opponents_fn=[], state=2, secondary_state=0)

    # S1: KICKOFF -> legal short pass to teammate instead of direct shot at opponent goal
    h.clear_buffers()
    step_for(2.2, ball_fn=(0.0, 0.0), opponents_fn=[], state=3, secondary_state=0)
    k_ko = h.kicks["blue_1"][-5:]
    if k_ko:
        last = k_ko[-1]
        gf = last["goal_field"]
        res["S1_kickoff_legal_restart"] = {
            "passed": abs(last["kick_dir_field"]) > 0.30,
            "samples": len(h.kicks["blue_1"]),
            "kick_dir_field": round(last["kick_dir_field"], 3),
            "goal_field": [round(gf[0], 2), round(gf[1], 2)],
        }
    else:
        res["S1_kickoff_legal_restart"] = {"passed": False, "samples": 0}

    # S2: Clear close shot (ball 1.6m from opponent goal, no opponents) -> MUST shoot at goal
    h.clear_buffers()
    close_ball_xy = (hl - 1.6, 0.0)
    step_for(3.0, ball_fn=close_ball_xy, opponents_fn=[], state=3, secondary_state=0)
    k_cl = h.kicks["blue_1"][-5:]
    if k_cl:
        last = k_cl[-1]
        gf = last["goal_field"]
        aims_goal = _aims_into_goal(close_ball_xy[0], close_ball_xy[1], last["kick_dir_field"], hl, hg)
        res["S2_clear_close_shot"] = {
            "passed": aims_goal and abs(gf[0] - hl) < 0.5 and abs(gf[1]) < 0.6,
            "samples": len(h.kicks["blue_1"]),
            "kick_dir_field": round(last["kick_dir_field"], 3),
            "goal_field": [round(gf[0], 2), round(gf[1], 2)],
            "aims_into_goal": aims_goal,
        }
    else:
        res["S2_clear_close_shot"] = {"passed": False, "samples": 0}

    # S3: THROW_IN near opponent corner -> MUST NEVER aim into opponent goal
    h.clear_buffers()
    ti_ball = (hl - 0.8, hw - 0.15)
    step_for(1.5, ball_fn=ti_ball, opponents_fn=[], state=3, secondary_state=9, stopped=True)
    h.clear_buffers()
    step_for(2.5, ball_fn=ti_ball, opponents_fn=[], state=3, secondary_state=9, stopped=False)
    k_ti = h.kicks["blue_1"][-5:]
    if k_ti:
        last = k_ti[-1]
        aims_goal = _aims_into_goal(ti_ball[0], ti_ball[1], last["kick_dir_field"], hl, hg)
        res["S3_throw_in_no_illegal_direct_goal"] = {
            "passed": (not aims_goal) and (last["kick_dir_field"] < -0.2),
            "samples": len(h.kicks["blue_1"]),
            "kick_dir_field": round(last["kick_dir_field"], 3),
            "aims_into_goal": aims_goal,
        }
    else:
        res["S3_throw_in_no_illegal_direct_goal"] = {"passed": False, "samples": 0}
    return res


def _episode_open_play_pass_and_antipingpong(h, sniffer, step_for, p, _kill_b2) -> dict[str, Any]:
    res: dict[str, Any] = {}
    hl = p["half_len"]
    ball_xy = (1.25 if hl < 5.0 else 2.25, 0.0)
    # Warm-up in SET at clean attacking triangle
    step_for(2.5, ball_fn=ball_xy, opponents_fn=[], state=2, secondary_state=0)

    # S4: Blocked shot + open teammate + opponent jitter across [0.58, 0.72] Schmitt band -> 0 flips
    h.clear_buffers()
    sniffer.clear()

    def s4_opps(_poses, i):
        bx, by = ball_xy
        gx, gy = hl, 0.0
        ux, uy = gx - bx, gy - by
        L = max(0.1, math.hypot(ux, uy))
        ux, uy = ux / L, uy / L
        nx, ny = -uy, ux
        lat = 0.05 if i < 12 else (0.58 if i % 2 == 0 else 0.72)
        return [(bx + 1.3 * ux + lat * nx, by + 1.3 * uy + lat * ny)]

    step_for(2.8, ball_fn=ball_xy, opponents_fn=s4_opps, state=3, secondary_state=0)
    k4 = h.kicks["blue_1"]
    if len(k4) >= 6:
        pass_flags = [m["goal_field"][1] > 0.6 for m in k4]
        pass_samples = [m for m, f in zip(k4, pass_flags) if f]
        first_idx = next((i for i, f in enumerate(pass_flags) if f), len(k4))
        # Count real Pass <-> Shoot oscillations (re-entries back into Pass after dropping it),
        # plus any sharp angular jumps among consecutive active pass samples.
        reentries = sum(
            1 for a, b in zip(pass_flags[first_idx:], pass_flags[first_idx + 1 :]) if (not a) and b
        )
        pass_dirs = [m["kick_dir_field"] for m in pass_samples]
        pass_dir_flips = sum(
            1 for a, b in zip(pass_dirs, pass_dirs[1:]) if abs(_wrap_pi(b - a)) > 0.35
        )
        oscillations = reentries + pass_dir_flips
        ref_pass = pass_samples[-1] if pass_samples else k4[-1]
        gf = ref_pass["goal_field"]
        res["S4_blocked_shot_pass_no_oscillation"] = {
            "passed": (len(pass_samples) >= 5 and gf[1] > 0.6 and oscillations == 0 and len(h.cmds["blue_2"]) > 0),
            "samples": len(k4),
            "pass_samples": len(pass_samples),
            "blue1_pose": [round(v, 2) for v in h.poses["blue_1"]],
            "blue2_pose": [round(v, 2) for v in h.poses["blue_2"]],
            "kick_dir_field": round(ref_pass["kick_dir_field"], 3),
            "goal_field": [round(gf[0], 2), round(gf[1], 2)],
            "oscillations_after_pass_lock": oscillations,
            "blue2_cmd_vel_count": len(h.cmds["blue_2"]),
        }
    else:
        res["S4_blocked_shot_pass_no_oscillation"] = {"passed": False, "samples": len(k4)}

    # S6: Live Anti Ping-Pong (immediately after S4, blue_2 (id=3) received UDP V4 pass from blue_1 (id=2)).
    # Move ball directly to blue_2 with a defender blocking blue_2's direct shot while blue_1 is behind blue_2.
    # blue_2 must NOT bounce the ball back to blue_1 (pass_receiver_id != 2) during the 3.5s cooldown!
    h.clear_buffers()
    sniffer.clear()
    b2x, b2y, _ = h.poses["blue_2"]
    b2_ball = (min(hl - 1.2, b2x + 0.35), b2y)
    # Blocker sits along ray from b2_ball to opponent goal (hl, 0)
    ux = hl - b2_ball[0]
    uy = 0.0 - b2_ball[1]
    ul = max(0.1, math.hypot(ux, uy))
    b2_blocker = (b2_ball[0] + 1.2 * ux / ul, b2_ball[1] + 1.2 * uy / ul)
    step_for(2.2, ball_fn=b2_ball, opponents_fn=[b2_blocker], state=3, secondary_state=0)
    b2_pkts = sniffer.packets.get(3, [])
    b2_recorded_passer = any(pk["last_passer_id"] == 2 for pk in b2_pkts)
    b2_bounced_to_passer = any(pk["pass_receiver_id"] == 2 for pk in b2_pkts)
    b2_kicks = h.kicks["blue_2"]
    # Also verify no kick aimed backward toward blue_1
    b1x, b1y, _ = h.poses["blue_1"]
    ang_to_b1 = math.atan2(b1y - b2_ball[1], b1x - b2_ball[0])
    kicked_back_to_b1 = any(abs(_wrap_pi(m["kick_dir_field"] - ang_to_b1)) < 0.35 for m in b2_kicks)
    res["S6_anti_ping_pong_live"] = {
        "passed": b2_recorded_passer and (not b2_bounced_to_passer) and (not kicked_back_to_b1),
        "blue2_udp_packets": len(b2_pkts),
        "blue2_recorded_last_passer_id_2": b2_recorded_passer,
        "blue2_bounced_to_passer": b2_bounced_to_passer,
        "blue2_kicks": len(b2_kicks),
        "kicked_back_to_blue1": kicked_back_to_b1,
        "blue1_pose": [round(b1x, 2), round(b1y, 2)],
        "blue2_pose": [round(b2x, 2), round(b2y, 2)],
        "b2_ball": [round(b2_ball[0], 2), round(b2_ball[1], 2)],
        "b2_last_kick_dir": round(b2_kicks[-1]["kick_dir_field"], 3) if b2_kicks else None,
        "b2_last_udp": {
            "pass_receiver_id": b2_pkts[-1]["pass_receiver_id"],
            "last_passer_id": b2_pkts[-1]["last_passer_id"],
            "pass_chain_count": b2_pkts[-1]["pass_chain_count"],
            "kick_dir": round(b2_pkts[-1]["kick_dir"], 3),
        } if b2_pkts else None,
    }
    return res


def _episode_dribble_evade(h, _sniffer, step_for, p, _kill_b2) -> dict[str, Any]:
    res: dict[str, Any] = {}
    hl = p["half_len"]
    ball_xy = (1.25 if hl < 5.0 else 2.25, 0.0)
    step_for(2.5, ball_fn=ball_xy, opponents_fn=[], state=2, secondary_state=0)

    # S5: Blocked shot + blocked pass lane -> lateral evasive dribble away from defender
    h.clear_buffers()

    def s5_opps(poses, _i):
        bx, by = ball_xy
        tx, ty, _ = poses["blue_2"]
        return [(bx + 1.2, by + 0.12), ((bx + tx) * 0.5, (by + ty) * 0.5)]

    step_for(3.0, ball_fn=ball_xy, opponents_fn=s5_opps, state=3, secondary_state=0)
    k5 = h.kicks["blue_1"][-5:]
    if k5:
        last = k5[-1]
        res["S5_blocked_shot_dribble_evade"] = {
            "passed": abs(last["kick_dir_field"]) > 0.25,
            "samples": len(h.kicks["blue_1"]),
            "kick_dir_field": round(last["kick_dir_field"], 3),
        }
    else:
        res["S5_blocked_shot_dribble_evade"] = {"passed": False, "samples": 0}
    return res


def _episode_path_planning_and_cost(h, sniffer, step_for, p, _kill_b2) -> dict[str, Any]:
    """S7: blue_1 near sideline with an opponent directly blocking its path to the ball,
    while blue_2 has an unobstructed approach of comparable Euclidean distance.
    Verifies: (1) blue_1 stays inside field bounds during evasion, (2) obstacle-aware
    updateCostToKick yields higher cost for blocked blue_1 and gives lead to blue_2.
    """
    res: dict[str, Any] = {}
    hl, hw = p["half_len"], p["half_w"]
    ball_xy = (2.6 if hl < 5.0 else 3.8, hw - 0.55)
    blocker_xy = (ball_xy[0] - 0.85, hw - 0.50)

    step_for(2.5, ball_fn=ball_xy, opponents_fn=[blocker_xy], state=2, secondary_state=0)
    h.clear_buffers()
    sniffer.clear()
    step_for(3.5, ball_fn=ball_xy, opponents_fn=[blocker_xy], state=3, secondary_state=0)

    b1_poses = h.pose_history["blue_1"]
    max_abs_x = max((abs(pt[0]) for pt in b1_poses), default=0.0)
    max_abs_y = max((abs(pt[1]) for pt in b1_poses), default=0.0)
    in_bounds = (max_abs_x <= hl + 0.05) and (max_abs_y <= hw + 0.05)

    p1 = sniffer.packets.get(2, [])
    p2 = sniffer.packets.get(3, [])
    b1_cost = sum(pk["cost"] for pk in p1[-5:]) / max(1, len(p1[-5:])) if p1 else 0.0
    b2_cost = sum(pk["cost"] for pk in p2[-5:]) / max(1, len(p2[-5:])) if p2 else 0.0
    b2_took_lead = any(pk["is_lead"] for pk in p2[-8:])

    res["S7_path_planning_bounds_and_cost_lead"] = {
        "passed": in_bounds and bool(p1) and bool(p2) and (b1_cost > b2_cost) and b2_took_lead,
        "blue1_in_field_bounds": in_bounds,
        "blue1_max_abs_xy": [round(max_abs_x, 2), round(max_abs_y, 2)],
        "field_half_xy": [hl, hw],
        "blue1_avg_cost": round(b1_cost, 2),
        "blue2_avg_cost": round(b2_cost, 2),
        "blue2_took_lead": b2_took_lead,
    }
    return res


def _episode_goalkeeper_outlet_vs_comm_loss(h, sniffer, step_for, p, kill_blue2) -> dict[str, Any]:
    """S8: Real goalkeeper (blue_1, id=1) + wide open striker (blue_2, id=2) in GOAL_KICK.
    Phase A (comm alive): goalkeeper chooses outlet pass toward wide open striker (+y wing).
    Phase B (comm lost): kill blue_2 and wait >2.0 s -> goalkeeper autonomously degrades
                         to radial forward clearance (kickDir near 0) without stalling.
    """
    res: dict[str, Any] = {}
    hl = p["half_len"]
    gk_ball_a = (-hl + 1.35, 0.0)

    # Warm-up in SET then enter our GOAL_KICK (secondary_state=8)
    step_for(2.5, ball_fn=gk_ball_a, opponents_fn=[], state=2, secondary_state=0)
    step_for(1.0, ball_fn=gk_ball_a, opponents_fn=[], state=3, secondary_state=8, stopped=True)
    sniffer.clear()
    step_for(2.2, ball_fn=gk_ball_a, opponents_fn=[], state=3, secondary_state=8, stopped=False)

    gk_pkts_with_comm = sniffer.packets.get(1, [])
    active_dirs_with_comm = [pk["kick_dir"] for pk in gk_pkts_with_comm if abs(pk["kick_dir"]) > 0.02]
    dir_with_comm = active_dirs_with_comm[-1] if active_dirs_with_comm else (
        gk_pkts_with_comm[-1]["kick_dir"] if gk_pkts_with_comm else 0.0
    )
    aimed_to_wing_striker = bool(active_dirs_with_comm) and (dir_with_comm > 0.25)

    # Phase B: Real communication loss -> kill striker process, keep ball 0.85m in front of GK,
    # let UDP timeout (>2.0s) so GK degrades autonomously to radial forward clearance.
    kill_blue2()
    gk_ball_b_fn = lambda poses, _i: (poses["blue_1"][0] + 0.85, poses["blue_1"][1])
    step_for(2.4, ball_fn=gk_ball_b_fn, opponents_fn=[], state=3, secondary_state=8, stopped=False)
    sniffer.clear()
    step_for(1.8, ball_fn=gk_ball_b_fn, opponents_fn=[], state=3, secondary_state=8, stopped=False)

    gk_pkts_no_comm = sniffer.packets.get(1, [])
    dir_no_comm = gk_pkts_no_comm[-1]["kick_dir"] if gk_pkts_no_comm else 9.9
    gk_x, gk_y, _ = h.poses["blue_1"]
    ball_b_x, ball_b_y = gk_x + 0.85, gk_y
    expected_radial = math.atan2(ball_b_y, max(0.15, ball_b_x - (-hl)))
    radial_err = abs(_wrap_pi(dir_no_comm - expected_radial))
    degraded_to_radial = bool(gk_pkts_no_comm) and (radial_err < 0.18)

    res["S8_goalkeeper_outlet_vs_comm_loss"] = {
        "passed": aimed_to_wing_striker and degraded_to_radial,
        "gk_kick_dir_with_comm": round(dir_with_comm, 3),
        "aimed_to_wing_striker": aimed_to_wing_striker,
        "gk_kick_dir_no_comm": round(dir_no_comm, 3),
        "expected_radial_no_comm": round(expected_radial, 3),
        "degraded_to_radial_clear": degraded_to_radial,
        "gk_packets_with_comm": len(gk_pkts_with_comm),
        "gk_packets_no_comm": len(gk_pkts_no_comm),
    }
    return res


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot-type", choices=["k1", "t1"], default="k1")
    parser.add_argument("--world", default=None)
    parser.add_argument("--team-id", type=int, default=70)
    parser.add_argument("--episodes", default="epA,epB,epC,epD,epE")
    parser.add_argument("--single-episode", default=None, help=argparse.SUPPRESS)
    args = parser.parse_args()

    profile = _field_profile(args.robot_type, args.world)
    hl, hw = profile["half_len"], profile["half_w"]
    is_adult = args.robot_type == "t1"
    all_episodes = ["epA", "epB", "epC", "epD", "epE"]

    # Orchestrator mode: run each episode in a clean child process with its own isolated
    # ROS_DOMAIN_ID and team_id so DDS liveliness leases and UDP sockets never leak across episodes.
    if args.single_episode is None:
        wanted = [e.strip() for e in args.episodes.split(",") if e.strip()]
        base_domain = int(os.environ.get("ROS_DOMAIN_ID", "77"))
        results: dict[str, Any] = {
            "_meta": {
                "robot_type": profile["robot_type"],
                "world": profile["world"],
                "field_m": [profile["length"], profile["width"]],
            }
        }
        for idx, ep in enumerate(wanted):
            env = os.environ.copy()
            env["ROS_DOMAIN_ID"] = str((base_domain + idx * 3) % 100)
            env.setdefault("ROS_LOCALHOST_ONLY", "1")
            ep_team = args.team_id + idx * 2
            if idx > 0:
                time.sleep(2.0)
            cmd = [
                sys.executable,
                str(Path(__file__).resolve()),
                "--robot-type", args.robot_type,
                "--team-id", str(ep_team),
                "--single-episode", ep,
            ]
            if args.world:
                cmd.extend(["--world", args.world])
            proc = subprocess.run(cmd, env=env, capture_output=True, text=True)
            out_lines = [ln for ln in proc.stdout.splitlines() if ln.strip()]
            parsed = None
            for i in range(len(out_lines)):
                if out_lines[i].lstrip().startswith("{"):
                    try:
                        parsed = json.loads("\n".join(out_lines[i:]))
                        break
                    except Exception:
                        pass
            if isinstance(parsed, dict):
                results.update(parsed)
            else:
                results[f"{ep}_error"] = {
                    "passed": False,
                    "returncode": proc.returncode,
                    "stderr_tail": proc.stderr[-400:],
                }
        print(json.dumps(results, indent=2))
        checks = {k: v for k, v in results.items() if not k.startswith("_")}
        if not checks or not all(bool(v.get("passed")) for v in checks.values()):
            raise SystemExit(1)
        return

    ep = args.single_episode
    rclpy.init()
    try:
        ep_results: dict[str, Any] = {}
        if ep == "epA":
            ep_results.update(
                _run_episode(
                    tag="epA",
                    profile=profile,
                    team_id=args.team_id,
                    b1_xy=(-0.45, 0.0),
                    b2_xy=(1.6 if not is_adult else 2.4, 2.0 if not is_adult else 2.6),
                    fn=_episode_setplays_and_finish,
                )
            )
        elif ep == "epB":
            ep_results.update(
                _run_episode(
                    tag="epB",
                    profile=profile,
                    team_id=args.team_id,
                    b1_xy=(0.8 if not is_adult else 1.8, 0.0),
                    b2_xy=(2.2 if not is_adult else 3.6, 2.0 if not is_adult else 2.5),
                    fn=_episode_open_play_pass_and_antipingpong,
                )
            )
        elif ep == "epC":
            ep_results.update(
                _run_episode(
                    tag="epC",
                    profile=profile,
                    team_id=args.team_id,
                    b1_xy=(0.8 if not is_adult else 1.8, 0.0),
                    b2_xy=(2.2 if not is_adult else 3.6, 2.0 if not is_adult else 2.5),
                    fn=_episode_dribble_evade,
                )
            )
        elif ep == "epD":
            ep_results.update(
                _run_episode(
                    tag="epD",
                    profile=profile,
                    team_id=args.team_id,
                    b1_xy=(1.0 if not is_adult else 2.2, hw - 0.55),
                    b2_xy=(1.8 if not is_adult else 3.0, hw - 1.9),
                    fn=_episode_path_planning_and_cost,
                    init_ball_xy=(2.6 if not is_adult else 3.8, hw - 0.55),
                )
            )
        elif ep == "epE":
            ep_results.update(
                _run_episode(
                    tag="epE",
                    profile=profile,
                    team_id=args.team_id,
                    b1_xy=(-hl + 0.50, 0.0),
                    b2_xy=(-hl + (3.2 if not is_adult else 4.5), 2.0 if not is_adult else 2.8),
                    fn=_episode_goalkeeper_outlet_vs_comm_loss,
                    b1_id=1,
                    b1_role="goal_keeper",
                    b2_id=2,
                    b2_role="striker",
                )
            )
        print(json.dumps(ep_results, indent=2))
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
