"""Launch parameter loading and remapping helpers for Pumanoids RoboCup demo."""

from __future__ import annotations

import os
from collections.abc import Mapping
from pathlib import Path
from typing import Any, NamedTuple

import yaml


class SimulationField(NamedTuple):
    field_type: str
    length: float
    width: float


_FIELDS = {
    "robocup_kid_2026": SimulationField("kid_size", 9.0, 6.0),
    "robocup_msl_2026": SimulationField("adult_size", 14.0, 9.0),
    "robocup_large_2026": SimulationField("robo_league", 22.0, 14.0),
}


def _scenario_world(scenario: str) -> str:
    path = Path(scenario).expanduser()
    if not path.is_file() and len(path.parts) == 1:
        root = os.environ.get("PUMASIM_ROOT")
        if not root:
            for parent in Path(__file__).resolve().parents:
                candidate = parent / "PumaSim"
                if (candidate / "configs").is_dir():
                    root = str(candidate)
                    break
        if root:
            filename = path.name if path.suffix else path.name + ".yaml"
            path = Path(root) / "configs" / filename
    if not path.is_file():
        raise ValueError(
            f"Cannot find PumaSim scenario {scenario!r}. Set PUMASIM_ROOT or use a YAML path."
        )
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, Mapping) or not isinstance(data.get("world"), str) or not data["world"]:
        raise ValueError(f"Missing PumaSim world in {path}")
    return data["world"]


def resolve_sim_field(
    *, scenario: str = "", world: str = "", field_type: str = "", default: str = "adult_size"
) -> SimulationField:
    """Use the scenario's world unless the simulator was started with --world."""
    configured = _scenario_world(scenario) if scenario else ""
    selected = world or configured
    if selected:
        if selected not in _FIELDS:
            raise ValueError(
                f"Unknown PumaSim world {selected!r}. Expected one of {tuple(_FIELDS)}"
            )
        field = _FIELDS[selected]
        if field_type and field_type != field.field_type:
            raise ValueError(f"field_type {field_type!r} conflicts with {selected!r}")
        return field
    for field in _FIELDS.values():
        if field.field_type == (field_type or default):
            return field
    raise ValueError(f"Unknown game.field_type {field_type or default!r}")


def flatten_ros_parameters(
    mapping: Mapping[str, Any], prefix: str = ""
) -> dict[str, Any]:
    """Flatten nested ROS 2 YAML mappings into dotted parameter keys."""

    flattened: dict[str, Any] = {}
    for key, value in mapping.items():
        if not isinstance(key, str) or not key:
            raise ValueError(f"ROS parameter key must be a non-empty string, got {key!r}")
        dotted = f"{prefix}.{key}" if prefix else key
        if isinstance(value, Mapping):
            flattened.update(flatten_ros_parameters(value, dotted))
        else:
            flattened[dotted] = value
    return flattened


def load_node_parameters_from_yaml(
    yaml_path: str | Path,
    *,
    expected_node_key: str = "brain_node",
) -> dict[str, Any]:
    """Load ``ros__parameters`` from a node-keyed YAML file into a flat parameter dict.

    Passing flattened dicts to ``launch_ros.actions.Node(..., parameters=[...])``
    causes ``launch_ros`` to serialize them under the launched node's actual name
    and namespace (e.g. ``brain_blue_1``), preserving base -> overlay -> override
    precedence even when the YAML files use ``brain_node:``.
    """

    path = Path(yaml_path)
    raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(raw, Mapping):
        raise TypeError(f"Parameter YAML {path} must define a mapping at top level")

    section = raw.get(expected_node_key)
    if section is None and "/**" in raw:
        section = raw["/**"]
    if section is None:
        raise ValueError(
            f"Parameter YAML {path} is missing '{expected_node_key}.ros__parameters'"
        )
    if not isinstance(section, Mapping) or not isinstance(
        section.get("ros__parameters"), Mapping
    ):
        raise TypeError(
            f"Parameter YAML {path} must define '{expected_node_key}.ros__parameters' as a mapping"
        )
    return flatten_ros_parameters(section["ros__parameters"])


def simulation_velocity_limits(brain_overlay: str | Path) -> dict[str, float]:
    """Keep both simulation launch paths aligned with the robot's brain profile."""
    params = load_node_parameters_from_yaml(brain_overlay)
    vy = float(params["robot.vy_limit"])
    wz = float(params["robot.vtheta_limit"])
    return {
        "vx_min": float(params["robot.vx_min"]),
        "vx_max": float(params["robot.vx_limit"]),
        "vy_min": -vy,
        "vy_max": vy,
        "wz_min": -wz,
        "wz_max": wz,
    }
