#!/usr/bin/env python3
"""End-to-end real PumaSim (MuJoCo headless) + bridge + ONNX vision + brain_node goalkeeper validator.

Validates T1 and K1 with MuJoCo ground-truth localization, and T1 with demo SelfLocate.
Run from WSL via `uv`:
  uv run --no-project --python /usr/bin/python3 scripts/validate_goalkeeper_pumasim.py --robot-type t1 --mujoco-loc true
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from typing import Any

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from game_controller_interface.msg import GameControlData, RobotInfo, TeamInfo
from vision_interface.msg import Detections
from pumasim_booster_bridge.launch_utils import resolve_sim_field

WS_DIR = Path(__file__).resolve().parents[1]
PUMASIM_DIR = Path(os.environ.get("PUMASIM_ROOT", WS_DIR.parent.parent / "PumaSim"))


def write_pumasim_config(
    path: Path, robot_type: str, spawn_xy: tuple[float, float], yaw: float, world: str
) -> None:
    ctrl = "t1_walk" if robot_type == "t1" else "k1_walk"
    cfg = f"""world: {world}

simulation:
  headless: true
  realtime: false

rendering:
  visualizer: mujoco
  visual_quality: low_poly
  render_fps: 30
  shadows: false
  reflections: false
  skybox: false
  robot_lights: false

robots:
  - name: blue_1
    type: {robot_type}
    team: blue
    position: [{spawn_xy[0]}, {spawn_xy[1]}, 0.0]
    yaw: {yaw}
    controller: {ctrl}
    command: [0.0, 0.0, 0.0]
    keyboard_control: false
    camera:
      enabled: true
      width: 640
      height: 480
      fps: 15
      depth: false
"""
    path.write_text(cfg, encoding="utf-8")


class PumaSimMonitor(Node):
    def __init__(self, team_id: int) -> None:
        super().__init__("pumasim_gk_monitor")
        self.team_id = team_id
        self.rgb_count = 0
        self.det_count = 0
        self.ball_det_count = 0
        self.cmd_count = 0
        self.head_cmd_count = 0
        self.max_abs_yaw = 0.0
        self.max_pitch = -10.0
        self.min_pitch = 10.0
        self.max_abs_vx = 0.0
        self.max_abs_vy = 0.0
        self.statuses: list[dict[str, Any]] = []
        self.skill_status: dict[str, Any] = {}

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        status_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub_gc = self.create_publisher(GameControlData, "/robocup/game_controller", 10)
        self.create_subscription(Image, "/blue_1/camera/image_raw", self._on_rgb, sensor_qos)
        self.create_subscription(Detections, "/booster_vision/detection", self._on_det, 10)
        self.create_subscription(Twist, "/blue_1/cmd_vel", self._on_cmd, 10)
        self.create_subscription(JointState, "/blue_1/joint_targets", self._on_joint, 10)
        self.create_subscription(String, "/blue_1/skill_status", self._on_skill, 10)
        self.create_subscription(String, "/brain/goalkeeper/status", self._on_status, status_qos)

    def _on_rgb(self, _msg: Image) -> None:
        self.rgb_count += 1

    def _on_det(self, msg: Detections) -> None:
        self.det_count += 1
        for obj in msg.detected_objects:
            if obj.label == "Ball":
                self.ball_det_count += 1

    def _on_cmd(self, msg: Twist) -> None:
        self.cmd_count += 1
        self.max_abs_vx = max(self.max_abs_vx, abs(msg.linear.x))
        self.max_abs_vy = max(self.max_abs_vy, abs(msg.linear.y))

    def _on_joint(self, msg: JointState) -> None:
        self.head_cmd_count += 1
        for name, pos in zip(msg.name, msg.position):
            low = name.lower()
            if "yaw" in low:
                self.max_abs_yaw = max(self.max_abs_yaw, abs(pos))
            elif "pitch" in low:
                self.max_pitch = max(self.max_pitch, pos)
                self.min_pitch = min(self.min_pitch, pos)

    def _on_skill(self, msg: String) -> None:
        try:
            self.skill_status = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _on_status(self, msg: String) -> None:
        try:
            self.statuses.append(json.loads(msg.data))
        except json.JSONDecodeError:
            pass

    def publish_gc(self, state: int = 3) -> None:
        gc = GameControlData()
        gc.version = 20
        gc.state = state
        gc.secondary_state = 0
        gc.players_per_team = 1
        gc.kick_off_team = self.team_id
        t0 = TeamInfo(); t0.team_number = self.team_id; t0.goalkeeper = 1; t0.players = [RobotInfo() for _ in range(20)]
        t1 = TeamInfo(); t1.team_number = self.team_id + 1; t1.goalkeeper = 1; t1.players = [RobotInfo() for _ in range(20)]
        gc.teams = [t0, t1]
        self.pub_gc.publish(gc)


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


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot-type", default="t1", choices=["t1", "k1"])
    parser.add_argument("--world", help="PumaSim world, defaults to S for K1 and M for T1")
    parser.add_argument("--mujoco-loc", default="true", choices=["true", "false"])
    parser.add_argument("--duration", type=float, default=18.0)
    parser.add_argument("--team-id", type=int, default=70)
    args = parser.parse_args()

    use_mj = args.mujoco_loc == "true"
    cfg_path = Path(f"/tmp/pumasim_gk_{args.robot_type}.yaml")
    world = args.world or ("robocup_kid_2026" if args.robot_type == "k1" else "robocup_msl_2026")
    field = resolve_sim_field(world=world)
    spawn = (-field.length / 2 + 0.5, 0.0) if use_mj else (-0.38 * field.length, field.width / 2 + 0.25)
    yaw = 0.0 if use_mj else -1.5708
    write_pumasim_config(cfg_path, args.robot_type, spawn, yaw, world)

    sim_log = open(f"/tmp/pumasim_gk_sim_{args.robot_type}.log", "w")
    stack_log = open(f"/tmp/pumasim_gk_stack_{args.robot_type}.log", "w")

    sim_cmd = [
        "uv", "run", "--locked", "--no-sync",
        "pumanoids-sim", "run", "--config", str(cfg_path), "--headless", "--ros2",
    ]
    stack_cmd = [
        "ros2", "launch", "pumasim_booster_bridge", "robocup_demo_robot.launch.py",
        "robot_name:=blue_1",
        f"scenario:={cfg_path}",
        f"robot_type:={args.robot_type}",
        "namespaced:=false",
        "enable_bridge:=true",
        "enable_vision:=true",
        "enable_brain:=true",
        "enable_com:=false",
        f"use_mujoco_localization:={args.mujoco_loc}",
        f"team_id:={args.team_id}",
        "player_id:=1",
        "player_role:=goal_keeper",
        "player_start_pos:=left",
        "number_of_players:=1",
    ]

    p_sim = None
    p_stack = None
    rclpy.init()
    mon = PumaSimMonitor(args.team_id)
    try:
        p_sim = subprocess.Popen(
            sim_cmd, cwd=str(PUMASIM_DIR), stdout=sim_log, stderr=subprocess.STDOUT, start_new_session=True
        )
        time.sleep(3.0)
        p_stack = subprocess.Popen(
            stack_cmd, cwd=str(WS_DIR), stdout=stack_log, stderr=subprocess.STDOUT, start_new_session=True
        )
        t0 = time.monotonic()
        while time.monotonic() - t0 < args.duration:
            # For SelfLocate, stay in INITIAL first 6s so SelfLocateEnterField calibrates, then PLAY
            elapsed = time.monotonic() - t0
            gc_state = 3 if (use_mj or elapsed > 7.0) else 0
            mon.publish_gc(gc_state)
            rclpy.spin_once(mon, timeout_sec=0.05)
            time.sleep(0.05)

        last_st = mon.statuses[-1] if mon.statuses else {}
        decisions = sorted({s.get("decision", "") for s in mon.statuses if s.get("decision")})
        cam_modes = sorted({s.get("camera_mode", "") for s in mon.statuses if s.get("camera_mode")})
        summary = {
            "robot_type": args.robot_type,
            "use_mujoco_localization": use_mj,
            "rgb_frames": mon.rgb_count,
            "vision_det_msgs": mon.det_count,
            "ball_detections": mon.ball_det_count,
            "cmd_vel_msgs": mon.cmd_count,
            "head_joint_msgs": mon.head_cmd_count,
            "max_abs_vx": round(mon.max_abs_vx, 3),
            "max_abs_vy": round(mon.max_abs_vy, 3),
            "max_abs_head_yaw": round(mon.max_abs_yaw, 3),
            "max_head_pitch": round(mon.max_pitch, 3) if mon.head_cmd_count else None,
            "telemetry_msgs": len(mon.statuses),
            "decisions_seen": decisions,
            "camera_modes_seen": cam_modes,
            "available_skills": mon.skill_status.get("available_skills"),
            "last_engine": last_st.get("engine"),
            "last_odom_calibrated": last_st.get("odom_calibrated"),
            "last_robot_xy": (round(last_st.get("robot_x", 0.0), 2), round(last_st.get("robot_y", 0.0), 2)) if last_st else None,
            "last_decision": last_st.get("decision"),
            "last_reason": last_st.get("decision_reason"),
            "skill_get_up_available": last_st.get("skill_get_up_available"),
        }
        print(json.dumps(summary, indent=2))
        ok = (
            mon.rgb_count > 0
            and mon.det_count > 0
            and len(mon.statuses) > 0
            and last_st.get("engine") == "v2"
            and mon.head_cmd_count > 0
            and (mon.max_abs_yaw <= (1.58 if args.robot_type == "t1" else 1.01))
        )
        if not ok:
            raise SystemExit(1)
    finally:
        _kill_group(p_stack)
        _kill_group(p_sim)
        sim_log.close()
        stack_log.close()
        mon.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
