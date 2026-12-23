"""Unit tests for Pumanoids goalkeeper web panel schema, validation, and HTTP API."""

from __future__ import annotations

import json
from pathlib import Path
import threading
import urllib.error
import urllib.request

from schema import SCHEMA, preset_values, validate_updates
from server import RosGoalkeeperBridge, TelemetryStore, build_server


def test_presets_pass_validation() -> None:
    for name in ("t1", "k1", "legacy"):
        vals = preset_values(name)
        assert set(vals.keys()) == set(SCHEMA.keys())
        coerced, errors = validate_updates(vals)
        assert not errors, f"Preset {name} failed validation: {errors}"
        assert coerced == vals


def test_cross_parameter_validation_catches_invariants() -> None:
    _, errs = validate_updates(
        {"goalkeeper.prediction.min_samples": 25, "goalkeeper.prediction.max_samples": 10}
    )
    assert any("min_samples" in e for e in errs)

    _, errs = validate_updates(
        {"goalkeeper.camera.search_pitch_high": 0.6, "goalkeeper.camera.search_pitch_low": 0.4}
    )
    assert any("pitch_limit_up" in e for e in errs)


def test_http_server_roundtrip_and_telemetry(tmp_path: Path) -> None:
    store = TelemetryStore(tmp_path / "logs")
    bridge = RosGoalkeeperBridge(
        node_name="/brain_blue_1",
        status_topic="/brain/goalkeeper/status",
        store=store,
        offline=True,
        default_profile="t1",
    )
    static_dir = Path(__file__).resolve().parent / "static"
    yaml_out = tmp_path / "tuned.yaml"
    httpd = build_server("127.0.0.1", 0, bridge, store, static_dir, yaml_out)
    port = httpd.server_address[1]
    th = threading.Thread(target=httpd.serve_forever, daemon=True)
    th.start()

    try:
        base = f"http://127.0.0.1:{port}"
        with urllib.request.urlopen(f"{base}/api/schema") as r:
            schema_resp = json.loads(r.read().decode("utf-8"))
        assert "goalkeeper.engine" in schema_resp["schema"]

        store.record_status({"decision": "block_shot", "decision_reason": "incoming_shot", "robot_x": -6.5})
        with urllib.request.urlopen(f"{base}/api/status") as r:
            st = json.loads(r.read().decode("utf-8"))
        assert st["connected"] is True
        assert st["status"]["decision"] == "block_shot"

        req = urllib.request.Request(
            f"{base}/api/apply",
            data=json.dumps({"values": {"goalkeeper.blocking.dist_to_goalline": 0.55}, "persist": True}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req) as r:
            applied = json.loads(r.read().decode("utf-8"))
        assert applied["ok"] is True
        assert applied["persisted"] is True
        assert yaml_out.exists()
        assert "dist_to_goalline: 0.55" in yaml_out.read_text(encoding="utf-8")
    finally:
        httpd.shutdown()
        httpd.server_close()
        bridge.close()
