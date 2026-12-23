#!/usr/bin/env python3
"""Live telemetry & runtime parameter tuning server for Pumanoids Goalkeeper (T1 & K1).

Runs with `uv run --no-project --python /usr/bin/python3 server.py` (with ROS 2 sourced),
or in offline/mock mode for unit testing without rclpy.
"""

from __future__ import annotations

import argparse
from collections import deque
from datetime import datetime
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import threading
import time
from typing import Any
from urllib.parse import parse_qs, urlparse

from schema import GROUPS, SCHEMA, preset_values, validate_updates


def _nested_set(target: dict[str, Any], dotted: str, value: Any) -> None:
    parts = dotted.split(".")
    cur = target
    for part in parts[:-1]:
        nxt = cur.get(part)
        if not isinstance(nxt, dict):
            nxt = {}
            cur[part] = nxt
        cur = nxt
    cur[parts[-1]] = value


def persist_params_to_yaml(yaml_path: Path, values: dict[str, Any]) -> None:
    import yaml  # type: ignore

    data: dict[str, Any] = {}
    if yaml_path.exists():
        loaded = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
        if isinstance(loaded, dict):
            data = loaded
    node_block = data.setdefault("brain_node", {})
    ros_params = node_block.setdefault("ros__parameters", {})
    for key, value in values.items():
        _nested_set(ros_params, key, value)
    tmp = yaml_path.with_suffix(yaml_path.suffix + ".tmp")
    tmp.write_text(yaml.safe_dump(data, sort_keys=False, allow_unicode=True), encoding="utf-8")
    os.replace(tmp, yaml_path)


class TelemetryStore:
    def __init__(self, log_dir: Path, maxlen: int = 2000) -> None:
        self._lock = threading.Lock()
        self._latest: dict[str, Any] | None = None
        self._latest_rx_monotonic = 0.0
        self._events: deque[dict[str, Any]] = deque(maxlen=maxlen)
        log_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.log_path = log_dir / f"goalkeeper_telemetry_{stamp}.jsonl"

    def record_status(self, payload: dict[str, Any]) -> None:
        event = {"kind": "status", "rx_wall_sec": time.time(), "data": payload}
        with self._lock:
            self._latest = payload
            self._latest_rx_monotonic = time.monotonic()
            self._events.append(event)
            with self.log_path.open("a", encoding="utf-8") as fh:
                fh.write(json.dumps(event, separators=(",", ":")) + "\n")

    def record_param_apply(self, values: dict[str, Any], persisted: bool) -> None:
        event = {
            "kind": "parameter_apply",
            "rx_wall_sec": time.time(),
            "values": values,
            "persisted": persisted,
        }
        with self._lock:
            self._events.append(event)
            with self.log_path.open("a", encoding="utf-8") as fh:
                fh.write(json.dumps(event, separators=(",", ":")) + "\n")

    def latest_status(self) -> dict[str, Any]:
        with self._lock:
            age = (
                time.monotonic() - self._latest_rx_monotonic
                if self._latest is not None
                else float("inf")
            )
            return {
                "connected": self._latest is not None and age <= 2.5,
                "stale_sec": round(age, 3) if self._latest is not None else None,
                "status": self._latest,
            }

    def recent_events(self, limit: int = 200) -> list[dict[str, Any]]:
        with self._lock:
            items = list(self._events)
            return items[-max(1, min(limit, 2000)) :]


class RosGoalkeeperBridge:
    """Connects HTTP panel to ROS 2 brain_node parameters and /brain/goalkeeper/status."""

    def __init__(
        self,
        node_name: str,
        status_topic: str,
        store: TelemetryStore,
        offline: bool = False,
        default_profile: str = "t1",
    ) -> None:
        self.target_node = node_name.rstrip("/")
        self.status_topic = status_topic
        self.store = store
        self.offline = offline
        self._offline_params = preset_values(default_profile)
        self._node = None
        self._spin_thread: threading.Thread | None = None
        self._stop_ev = threading.Event()
        self._get_client = None
        self._set_client = None
        self._ros_lock = threading.Lock()

        if not offline:
            self._start_ros()

    def _start_ros(self) -> None:
        import rclpy  # type: ignore
        from rclpy.node import Node  # type: ignore
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy  # type: ignore
        from rcl_interfaces.srv import GetParameters, SetParametersAtomically  # type: ignore
        from std_msgs.msg import String  # type: ignore

        if not rclpy.ok():
            rclpy.init(args=None)

        self._node = Node("goalkeeper_web_panel")
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._node.create_subscription(String, self.status_topic, self._on_status, qos)
        self._get_client = self._node.create_client(
            GetParameters, f"{self.target_node}/get_parameters"
        )
        self._set_client = self._node.create_client(
            SetParametersAtomically, f"{self.target_node}/set_parameters_atomically"
        )

        def _spin() -> None:
            while not self._stop_ev.is_set() and rclpy.ok():
                rclpy.spin_once(self._node, timeout_sec=0.05)

        self._spin_thread = threading.Thread(target=_spin, daemon=True)
        self._spin_thread.start()

    def _on_status(self, msg: Any) -> None:
        try:
            payload = json.loads(msg.data)
            if isinstance(payload, dict):
                self.store.record_status(payload)
        except json.JSONDecodeError:
            return

    def get_parameters(self) -> tuple[dict[str, Any], bool]:
        if self.offline or self._get_client is None:
            return dict(self._offline_params), False

        from rcl_interfaces.msg import ParameterType  # type: ignore
        from rcl_interfaces.srv import GetParameters  # type: ignore

        with self._ros_lock:
            if not self._get_client.wait_for_service(timeout_sec=1.0):
                return dict(self._offline_params), False
            keys = list(SCHEMA.keys())
            req = GetParameters.Request(names=keys)
            fut = self._get_client.call_async(req)
            deadline = time.monotonic() + 2.0
            while not fut.done() and time.monotonic() < deadline:
                time.sleep(0.02)
            if not fut.done() or fut.result() is None:
                return dict(self._offline_params), False

            out = dict(self._offline_params)
            for key, pval in zip(keys, fut.result().values):
                t = pval.type
                if t == ParameterType.PARAMETER_BOOL:
                    out[key] = pval.bool_value
                elif t == ParameterType.PARAMETER_INTEGER:
                    out[key] = int(pval.integer_value)
                elif t == ParameterType.PARAMETER_DOUBLE:
                    out[key] = float(pval.double_value)
                elif t == ParameterType.PARAMETER_STRING:
                    out[key] = str(pval.string_value)
            self._offline_params = dict(out)
            return out, True

    def set_parameters(self, values: dict[str, Any]) -> tuple[bool, str]:
        if self.offline or self._set_client is None:
            self._offline_params.update(values)
            return True, "offline_applied"

        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue  # type: ignore
        from rcl_interfaces.srv import SetParametersAtomically  # type: ignore

        params = []
        for key, val in values.items():
            ptype = SCHEMA[key]["type"]
            pv = ParameterValue()
            if ptype == "bool":
                pv.type = ParameterType.PARAMETER_BOOL
                pv.bool_value = bool(val)
            elif ptype == "int":
                pv.type = ParameterType.PARAMETER_INTEGER
                pv.integer_value = int(val)
            elif ptype == "float":
                pv.type = ParameterType.PARAMETER_DOUBLE
                pv.double_value = float(val)
            else:
                pv.type = ParameterType.PARAMETER_STRING
                pv.string_value = str(val)
            params.append(Parameter(name=key, value=pv))

        with self._ros_lock:
            if not self._set_client.wait_for_service(timeout_sec=1.5):
                return False, f"Servicio {self.target_node}/set_parameters_atomically no disponible"
            req = SetParametersAtomically.Request(parameters=params)
            fut = self._set_client.call_async(req)
            deadline = time.monotonic() + 2.5
            while not fut.done() and time.monotonic() < deadline:
                time.sleep(0.02)
            if not fut.done() or fut.result() is None:
                return False, "Timeout esperando set_parameters_atomically"
            res = fut.result().result
            if res.successful:
                self._offline_params.update(values)
                return True, "applied"
            return False, res.reason or "rejected"

    def close(self) -> None:
        self._stop_ev.set()
        if self._spin_thread is not None:
            self._spin_thread.join(timeout=1.0)
        if self._node is not None:
            self._node.destroy_node()


def build_server(
    host: str,
    port: int,
    bridge: RosGoalkeeperBridge,
    store: TelemetryStore,
    static_dir: Path,
    profile_yaml: Path | None = None,
) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return

        def _send_json(self, code: int, payload: Any) -> None:
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:  # noqa: N802
            parsed = urlparse(self.path)
            path = parsed.path

            if path == "/" or path == "/index.html":
                html_path = static_dir / "index.html"
                body = html_path.read_bytes()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if path == "/api/schema":
                self._send_json(
                    HTTPStatus.OK,
                    {
                        "groups": GROUPS,
                        "schema": SCHEMA,
                        "presets": {
                            "t1": preset_values("t1"),
                            "k1": preset_values("k1"),
                            "legacy": preset_values("legacy"),
                        },
                        "target_node": bridge.target_node,
                        "status_topic": bridge.status_topic,
                    },
                )
                return

            if path == "/api/config":
                vals, live = bridge.get_parameters()
                self._send_json(HTTPStatus.OK, {"live": live, "values": vals})
                return

            if path == "/api/status":
                self._send_json(HTTPStatus.OK, store.latest_status())
                return

            if path == "/api/telemetry":
                qs = parse_qs(parsed.query)
                limit = int(qs.get("limit", ["200"])[0])
                self._send_json(
                    HTTPStatus.OK,
                    {"log_path": str(store.log_path), "events": store.recent_events(limit)},
                )
                return

            if path == "/api/log/download":
                body = store.log_path.read_bytes() if store.log_path.exists() else b""
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/x-ndjson")
                self.send_header(
                    "Content-Disposition",
                    f'attachment; filename="{store.log_path.name}"',
                )
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            self._send_json(HTTPStatus.NOT_FOUND, {"error": "not_found"})

        def do_POST(self) -> None:  # noqa: N802
            parsed = urlparse(self.path)
            if parsed.path != "/api/apply":
                self._send_json(HTTPStatus.NOT_FOUND, {"error": "not_found"})
                return

            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length)
            try:
                body = json.loads(raw.decode("utf-8"))
            except json.JSONDecodeError:
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": "invalid_json"})
                return
            if not isinstance(body, dict):
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": "invalid_request"})
                return

            values = body.get("values")
            persist = bool(body.get("persist", False))
            if not isinstance(values, dict) or not values:
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": "values_required"})
                return

            current, _ = bridge.get_parameters()
            coerced, errors = validate_updates(values, current)
            if errors:
                self._send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "errors": errors})
                return

            ok, reason = bridge.set_parameters(coerced)
            if not ok:
                self._send_json(HTTPStatus.SERVICE_UNAVAILABLE, {"ok": False, "error": reason})
                return

            persisted = False
            if persist and profile_yaml is not None:
                persist_params_to_yaml(profile_yaml, coerced)
                persisted = True

            store.record_param_apply(coerced, persisted)
            self._send_json(
                HTTPStatus.OK,
                {"ok": True, "applied": coerced, "persisted": persisted, "reason": reason},
            )

    return ThreadingHTTPServer((host, port), Handler)


def main() -> None:
    parser = argparse.ArgumentParser(description="Pumanoids Goalkeeper Telemetry & Live Tuning Panel")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8088)
    parser.add_argument("--node", default="/brain_blue_1", help="Target ROS 2 brain node name")
    parser.add_argument("--status-topic", default="/brain/goalkeeper/status", help="Telemetry status topic")
    parser.add_argument("--profile-yaml", default="", help="Optional YAML file to persist tuned params")
    parser.add_argument("--log-dir", default="/tmp/pumanoids_goalkeeper_telemetry")
    parser.add_argument("--offline", action="store_true", help="Run without ROS 2 connection")
    parser.add_argument("--preset", default="t1", choices=["t1", "k1", "legacy"])
    args = parser.parse_args()

    store = TelemetryStore(Path(args.log_dir))
    bridge = RosGoalkeeperBridge(
        node_name=args.node,
        status_topic=args.status_topic,
        store=store,
        offline=args.offline,
        default_profile=args.preset,
    )
    static_dir = Path(__file__).resolve().parent / "static"
    profile_yaml = Path(args.profile_yaml) if args.profile_yaml else None
    httpd = build_server(args.host, args.port, bridge, store, static_dir, profile_yaml)
    print(f"[goalkeeper_web] Listening on http://{args.host}:{args.port} -> node={args.node} topic={args.status_topic}")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()
        bridge.close()


if __name__ == "__main__":
    main()
