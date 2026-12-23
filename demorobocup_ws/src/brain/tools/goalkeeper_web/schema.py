"""Parameter schema, presets (T1/K1/legacy), and cross-parameter validation for Pumanoids Goalkeeper."""

from __future__ import annotations

from typing import Any

GROUPS: list[dict[str, str]] = [
    {"id": "engine", "title": "Motor y Modo"},
    {"id": "positioning", "title": "Posicionamiento (Bisectriz y Ready)"},
    {"id": "prediction", "title": "Predictor de Trayectoria"},
    {"id": "intercept", "title": "Intercepción Adelantada"},
    {"id": "block", "title": "Bloqueo Lateral"},
    {"id": "perception", "title": "Percepción y Recuperación"},
    {"id": "camera", "title": "Cámara y Búsqueda"},
    {"id": "claim_chase", "title": "Reclamo, Persecución y Ajuste"},
    {"id": "kick", "title": "Despeje y Patada"},
    {"id": "team", "title": "Coordinación y Balón de Equipo"},
    {"id": "robot", "title": "Límites Físicos del Robot"},
]

# Each parameter specifies: group, type ('bool'|'int'|'float'|'str'), unit, t1, k1, min/max/choices, description.
SCHEMA: dict[str, dict[str, Any]] = {
    "goalkeeper.engine": {
        "group": "engine", "type": "str", "choices": ["v2", "legacy"], "unit": "-",
        "t1": "v2", "k1": "v2",
        "description": "Selector de motor: 'v2' (modular adaptado de T2) o 'legacy' (original Pumanoids).",
    },
    "goalkeeper.mode": {
        "group": "engine", "type": "str", "choices": ["attack", "guard"], "unit": "-",
        "t1": "attack", "k1": "attack",
        "description": "'attack' permite bloquear, reclamar y despejar; 'guard' solo posiciona y bloquea en línea.",
    },
    "goalkeeper.telemetry.enabled": {
        "group": "engine", "type": "bool", "unit": "bool", "t1": True, "k1": True,
        "description": "Habilita la publicación JSON en /brain/goalkeeper/status y /brain/goalkeeper/decision.",
    },
    "goalkeeper.telemetry.rate_hz": {
        "group": "engine", "type": "float", "min": 1.0, "max": 30.0, "step": 1.0, "unit": "Hz",
        "t1": 10.0, "k1": 10.0,
        "description": "Frecuencia de publicación de telemetría del portero.",
    },
    # Positioning
    "goalkeeper.blocking.dist_to_goalline": {
        "group": "positioning", "type": "float", "min": 0.30, "max": 1.20, "step": 0.05, "unit": "m",
        "t1": 0.50, "k1": 0.45,
        "description": "Distancia de la línea defensiva de bisectriz frente a la línea de gol propia.",
    },
    "goalkeeper.blocking.dist_tolerance": {
        "group": "positioning", "type": "float", "min": 0.03, "max": 0.50, "step": 0.01, "unit": "m",
        "t1": 0.12, "k1": 0.12,
        "description": "Tolerancia radial para detener el movimiento al alcanzar la pose de bisectriz.",
    },
    "goalkeeper.blocking.theta_tolerance": {
        "group": "positioning", "type": "float", "min": 0.05, "max": 0.80, "step": 0.05, "unit": "rad",
        "t1": 0.25, "k1": 0.25,
        "description": "Tolerancia angular al encarar el balón en posicionamiento defensivo.",
    },
    "goalkeeper.blocking.vx_limit": {
        "group": "positioning", "type": "float", "min": 0.10, "max": 1.50, "step": 0.05, "unit": "m/s",
        "t1": 0.80, "k1": 0.70,
        "description": "Límite de velocidad longitudinal en posicionamiento defensivo.",
    },
    "goalkeeper.blocking.vy_limit": {
        "group": "positioning", "type": "float", "min": 0.10, "max": 1.20, "step": 0.05, "unit": "m/s",
        "t1": 0.50, "k1": 0.45,
        "description": "Límite de velocidad lateral en posicionamiento defensivo.",
    },
    "goalkeeper.blocking.vtheta_limit": {
        "group": "positioning", "type": "float", "min": 0.10, "max": 1.80, "step": 0.05, "unit": "rad/s",
        "t1": 1.00, "k1": 0.95,
        "description": "Límite de velocidad angular en posicionamiento defensivo.",
    },
    "goalkeeper.blocking.position_gain": {
        "group": "positioning", "type": "float", "min": 0.30, "max": 3.50, "step": 0.05, "unit": "1/s",
        "t1": 1.65, "k1": 1.55,
        "description": "Ganancia proporcional de posición para GoToGoalBlockingPosition.",
    },
    "goalkeeper.blocking.orientation_gain": {
        "group": "positioning", "type": "float", "min": 0.30, "max": 4.00, "step": 0.10, "unit": "1/s",
        "t1": 2.00, "k1": 1.90,
        "description": "Ganancia proporcional de orientación hacia el balón.",
    },
    "goalkeeper.blocking.limit_to_goal_mouth": {
        "group": "positioning", "type": "bool", "unit": "bool", "t1": True, "k1": True,
        "description": "Restringe el desplazamiento lateral Y al ancho de portería + lateral_margin.",
    },
    "goalkeeper.blocking.lateral_margin": {
        "group": "positioning", "type": "float", "min": 0.0, "max": 1.0, "step": 0.05, "unit": "m",
        "t1": 0.20, "k1": 0.18,
        "description": "Margen lateral adicional fuera de los postes permitido al cubrir tiros.",
    },
    "goalkeeper.ready.dist_to_goalline": {
        "group": "positioning", "type": "float", "min": 0.30, "max": 1.20, "step": 0.05, "unit": "m",
        "t1": 0.55, "k1": 0.50,
        "description": "Distancia frente a la línea de gol para posición Ready.",
    },
    # Prediction
    "goalkeeper.prediction.enabled": {
        "group": "prediction", "type": "bool", "unit": "bool", "t1": True, "k1": True,
        "description": "Habilita el predictor de trayectoria lineal ponderado con fricción.",
    },
    "goalkeeper.prediction.require_localization": {
        "group": "prediction", "type": "bool", "unit": "bool", "t1": True, "k1": True,
        "description": "Exige odom_calibrated=true para emitir amenazas de tiro.",
    },
    "goalkeeper.prediction.history_msec": {
        "group": "prediction", "type": "float", "min": 200.0, "max": 2000.0, "step": 50.0, "unit": "ms",
        "t1": 600.0, "k1": 600.0,
        "description": "Ventana temporal de observaciones usadas por la regresión.",
    },
    "goalkeeper.prediction.min_samples": {
        "group": "prediction", "type": "int", "min": 2, "max": 20, "step": 1, "unit": "muestras",
        "t1": 3, "k1": 3,
        "description": "Número mínimo de detecciones válidas para ajustar trayectoria.",
    },
    "goalkeeper.prediction.max_samples": {
        "group": "prediction", "type": "int", "min": 3, "max": 80, "step": 1, "unit": "muestras",
        "t1": 20, "k1": 20,
        "description": "Número máximo de muestras retenidas en la cola del predictor.",
    },
    "goalkeeper.prediction.min_span_msec": {
        "group": "prediction", "type": "float", "min": 20.0, "max": 500.0, "step": 10.0, "unit": "ms",
        "t1": 60.0, "k1": 60.0,
        "description": "Lapso mínimo entre primera y última muestra para validar el ajuste.",
    },
    "goalkeeper.prediction.min_speed": {
        "group": "prediction", "type": "float", "min": 0.05, "max": 2.0, "step": 0.05, "unit": "m/s",
        "t1": 0.25, "k1": 0.25,
        "description": "Rapidez mínima estimada del balón para considerar movimiento.",
    },
    "goalkeeper.prediction.max_speed": {
        "group": "prediction", "type": "float", "min": 2.0, "max": 15.0, "step": 0.5, "unit": "m/s",
        "t1": 8.0, "k1": 8.0,
        "description": "Rapidez máxima plausible del balón (también acota filtro dinámico de salto).",
    },
    "goalkeeper.prediction.min_toward_goal_speed": {
        "group": "prediction", "type": "float", "min": 0.10, "max": 2.0, "step": 0.05, "unit": "m/s",
        "t1": 0.30, "k1": 0.30,
        "description": "Componente mínima de velocidad hacia nuestra portería (-vx).",
    },
    "goalkeeper.prediction.min_r_squared": {
        "group": "prediction", "type": "float", "min": 0.40, "max": 0.99, "step": 0.02, "unit": "R^2",
        "t1": 0.80, "k1": 0.80,
        "description": "R^2 mínimo en X para aceptar la trayectoria lineal.",
    },
    "goalkeeper.prediction.max_residual": {
        "group": "prediction", "type": "float", "min": 0.05, "max": 0.80, "step": 0.02, "unit": "m",
        "t1": 0.25, "k1": 0.25,
        "description": "Residuo RMS máximo permitido en la regresión ponderada.",
    },
    "goalkeeper.prediction.recency_weight": {
        "group": "prediction", "type": "float", "min": 1.0, "max": 6.0, "step": 0.25, "unit": "peso",
        "t1": 2.0, "k1": 2.0,
        "description": "Peso relativo de la muestra más reciente frente a la más antigua.",
    },
    "goalkeeper.prediction.deceleration": {
        "group": "prediction", "type": "float", "min": 0.0, "max": 2.0, "step": 0.05, "unit": "m/s^2",
        "t1": 0.40, "k1": 0.40,
        "description": "Desaceleración constante del balón por fricción sobre el césped.",
    },
    "goalkeeper.prediction.goal_margin": {
        "group": "prediction", "type": "float", "min": 0.0, "max": 0.80, "step": 0.05, "unit": "m",
        "t1": 0.15, "k1": 0.15,
        "description": "Margen extra fuera de los postes para disparar amenaza de tiro.",
    },
    "goalkeeper.prediction.min_time_to_block": {
        "group": "prediction", "type": "float", "min": 0.02, "max": 0.50, "step": 0.02, "unit": "s",
        "t1": 0.08, "k1": 0.08,
        "description": "Tiempo mínimo restante a línea de bloqueo para activar BlockShot.",
    },
    "goalkeeper.prediction.max_time_to_block": {
        "group": "prediction", "type": "float", "min": 0.50, "max": 6.00, "step": 0.10, "unit": "s",
        "t1": 3.00, "k1": 3.00,
        "description": "Horizonte temporal máximo para reaccionar ante un tiro.",
    },
    "goalkeeper.prediction.activation_hold_msec": {
        "group": "prediction", "type": "float", "min": 0.0, "max": 1200.0, "step": 50.0, "unit": "ms",
        "t1": 400.0, "k1": 400.0,
        "description": "Tiempo de retención (hold) de amenaza tras perder brevemente detección.",
    },
    "goalkeeper.prediction.freeze_target_during_hold": {
        "group": "prediction", "type": "bool", "unit": "bool", "t1": True, "k1": True,
        "description": "Congela el punto objetivo de bloqueo durante la ventana de hold.",
    },
    "goalkeeper.prediction.post_block_claim_msec": {
        "group": "prediction", "type": "float", "min": 0.0, "max": 5000.0, "step": 250.0, "unit": "ms",
        "t1": 2500.0, "k1": 2500.0,
        "description": "Ventana posterior a un bloqueo donde el portero mantiene prioridad para despejar.",
    },
    # Intercept
    "goalkeeper.prediction.intercept.enabled": {
        "group": "intercept", "type": "bool", "unit": "bool", "t1": True, "k1": True,
        "description": "Habilita intercepción adelantada frontal/diagonal.",
    },
    "goalkeeper.prediction.intercept.max_forward_distance": {
        "group": "intercept", "type": "float", "min": 0.0, "max": 2.5, "step": 0.05, "unit": "m",
        "t1": 0.90, "k1": 0.75,
        "description": "Avance máximo en X respecto a block_line para tiros diagonales.",
    },
    "goalkeeper.prediction.intercept.front_max_forward_distance": {
        "group": "intercept", "type": "float", "min": 0.0, "max": 3.0, "step": 0.05, "unit": "m",
        "t1": 1.40, "k1": 1.15,
        "description": "Avance máximo en X para tiros frontales centrados.",
    },
    "goalkeeper.prediction.intercept.front_min_forward_distance": {
        "group": "intercept", "type": "float", "min": 0.0, "max": 1.0, "step": 0.05, "unit": "m",
        "t1": 0.35, "k1": 0.30,
        "description": "Avance mínimo en tiros frontales si el cálculo conservador no encuentra punto.",
    },
    "goalkeeper.prediction.intercept.safety_time_sec": {
        "group": "intercept", "type": "float", "min": 0.0, "max": 0.50, "step": 0.02, "unit": "s",
        "t1": 0.12, "k1": 0.14,
        "description": "Margen de seguridad temporal exigido para llegar antes que el balón.",
    },
    # Block control
    "goalkeeper.prediction.block.vx_limit": {
        "group": "block", "type": "float", "min": 0.10, "max": 1.20, "step": 0.05, "unit": "m/s",
        "t1": 0.70, "k1": 0.65,
        "description": "Velocidad longitudinal máxima en GoalkeeperBlockShot sobre línea.",
    },
    "goalkeeper.prediction.block.vy_limit": {
        "group": "block", "type": "float", "min": 0.10, "max": 1.20, "step": 0.05, "unit": "m/s",
        "t1": 0.50, "k1": 0.45,
        "description": "Velocidad lateral máxima durante bloqueo de tiro.",
    },
    "goalkeeper.prediction.block.position_gain": {
        "group": "block", "type": "float", "min": 0.50, "max": 3.50, "step": 0.05, "unit": "1/s",
        "t1": 1.90, "k1": 1.85,
        "description": "Ganancia proporcional hacia el punto de intercepción.",
    },
    "goalkeeper.prediction.block.urgent_time_sec": {
        "group": "block", "type": "float", "min": 0.0, "max": 2.0, "step": 0.05, "unit": "s",
        "t1": 0.60, "k1": 0.60,
        "description": "Umbral de tiempo restante para activar saturación lateral urgente (0 desactiva).",
    },
    "goalkeeper.prediction.block.urgent_vy_limit": {
        "group": "block", "type": "float", "min": 0.10, "max": 1.20, "step": 0.05, "unit": "m/s",
        "t1": 0.50, "k1": 0.45,
        "description": "Velocidad lateral en modo urgente.",
    },
    # Perception
    "goalkeeper.perception.front_ball_filter_enabled": {
        "group": "perception", "type": "bool", "unit": "bool", "t1": True, "k1": True,
        "description": "Rechaza detecciones detrás del cuerpo (x < -0.05 m) y activa capa de recuperación.",
    },
    "goalkeeper.perception.reject_behind_own_goal": {
        "group": "perception", "type": "bool", "unit": "bool", "t1": True, "k1": True,
        "description": "Rechaza detecciones de balón detrás de la propia línea de gol.",
    },
    "goalkeeper.perception.local_ball_max_age_msec": {
        "group": "perception", "type": "float", "min": 150.0, "max": 2000.0, "step": 50.0, "unit": "ms",
        "t1": 600.0, "k1": 600.0,
        "description": "Edad máxima de memoria local de balón antes de expirar ball_location_known.",
    },
    "goalkeeper.perception.close_ball_range": {
        "group": "perception", "type": "float", "min": 0.25, "max": 1.50, "step": 0.05, "unit": "m",
        "t1": 0.70, "k1": 0.65,
        "description": "Radio de control cercano para despeje inmediato o hold por oclusión.",
    },
    "goalkeeper.perception.behind_ball_recovery_range": {
        "group": "perception", "type": "float", "min": 0.30, "max": 2.50, "step": 0.10, "unit": "m",
        "t1": 1.20, "k1": 1.10,
        "description": "Distancia máxima a la que un balón trasero dispara estado Recover.",
    },
    # Camera
    "goalkeeper.camera.front_only_enabled": {
        "group": "camera", "type": "bool", "unit": "bool", "t1": True, "k1": True,
        "description": "Restringe seguimiento y búsqueda al sector frontal del portero.",
    },
    "goalkeeper.camera.search_yaw_limit": {
        "group": "camera", "type": "float", "min": 0.20, "max": 1.45, "step": 0.05, "unit": "rad",
        "t1": 1.15, "k1": 0.90,
        "description": "Amplitud máxima de yaw en barrido serpentino de búsqueda.",
    },
    "goalkeeper.camera.tracking_yaw_limit": {
        "group": "camera", "type": "float", "min": 0.20, "max": 1.45, "step": 0.05, "unit": "rad",
        "t1": 1.25, "k1": 0.95,
        "description": "Límite máximo de yaw al seguir el balón.",
    },
    "goalkeeper.camera.pitch_limit_up": {
        "group": "camera", "type": "float", "min": -0.20, "max": 0.40, "step": 0.05, "unit": "rad",
        "t1": 0.0, "k1": 0.0,
        "description": "Límite superior (menor ángulo) de pitch de cabeza.",
    },
    "goalkeeper.camera.search_pitch_high": {
        "group": "camera", "type": "float", "min": -0.20, "max": 0.60, "step": 0.05, "unit": "rad",
        "t1": 0.05, "k1": 0.05,
        "description": "Nivel alto de pitch del barrido serpentino (horizonte).",
    },
    "goalkeeper.camera.search_pitch_middle": {
        "group": "camera", "type": "float", "min": 0.0, "max": 0.90, "step": 0.05, "unit": "rad",
        "t1": 0.42, "k1": 0.38,
        "description": "Nivel medio de pitch del barrido serpentino.",
    },
    "goalkeeper.camera.search_pitch_low": {
        "group": "camera", "type": "float", "min": 0.20, "max": 1.15, "step": 0.05, "unit": "rad",
        "t1": 0.95, "k1": 0.80,
        "description": "Nivel bajo de pitch del barrido serpentino (pies del portero).",
    },
    "goalkeeper.camera.search_cycle_msec": {
        "group": "camera", "type": "float", "min": 1000.0, "max": 8000.0, "step": 200.0, "unit": "ms",
        "t1": 3200.0, "k1": 3000.0,
        "description": "Duración de un ciclo completo de búsqueda de 9 puntos.",
    },
    # Claim / Chase / Adjust
    "goalkeeper.claim.max_ball_range": {
        "group": "claim_chase", "type": "float", "min": 0.50, "max": 5.0, "step": 0.10, "unit": "m",
        "t1": 2.60, "k1": 2.20,
        "description": "Distancia máxima a la que el portero puede reclamar y salir a despejar.",
    },
    "goalkeeper.claim.require_team_lead": {
        "group": "claim_chase", "type": "bool", "unit": "bool", "t1": True, "k1": True,
        "description": "Exige ser líder de coste del equipo para salir (se ignora en modo autónomo sin comms).",
    },
    "goalkeeper.chase.threshold": {
        "group": "claim_chase", "type": "float", "min": 0.30, "max": 2.50, "step": 0.05, "unit": "m",
        "t1": 1.10, "k1": 0.95,
        "description": "Distancia sobre la que GoalieDecide elige Chase en lugar de Adjust/Kick.",
    },
    "goalkeeper.chase.defensive_clamp_enabled": {
        "group": "claim_chase", "type": "bool", "unit": "bool", "t1": True, "k1": True,
        "description": "Acota el objetivo de Chase dentro de la profundidad defensiva configurada.",
    },
    "goalkeeper.chase.max_depth_from_goalline": {
        "group": "claim_chase", "type": "float", "min": 0.60, "max": 4.00, "step": 0.10, "unit": "m",
        "t1": 2.80, "k1": 2.40,
        "description": "Profundidad máxima desde la línea de gol permitida en Chase.",
    },
    # Kick
    "goalkeeper.kick.type": {
        "group": "kick", "type": "str", "choices": ["default", "visual"], "unit": "-",
        "t1": "default", "k1": "default",
        "description": "'default' (crab-walk via cmd_vel) o 'visual' (RLVisionKick con fallback automático ante RPC 501).",
    },
    "goalkeeper.kick.alignment_tolerance": {
        "group": "kick", "type": "float", "min": 0.15, "max": 1.57, "step": 0.05, "unit": "rad",
        "t1": 0.70, "k1": 0.70,
        "description": "Error angular máximo respecto a dirección de despeje para pasar de Adjust a Kick.",
    },
    "goalkeeper.kick.default.speed_limit": {
        "group": "kick", "type": "float", "min": 0.20, "max": 1.20, "step": 0.05, "unit": "m/s",
        "t1": 0.90, "k1": 0.80,
        "description": "Velocidad del despeje caminando (Kick default).",
    },
    # Team
    "goalkeeper.team_ball.use_location_known": {
        "group": "team", "type": "bool", "unit": "bool", "t1": True, "k1": True,
        "description": "Permite usar memoria reciente de balón de compañeros si cumple edad máxima.",
    },
    "goalkeeper.team_ball.max_observation_age_msec": {
        "group": "team", "type": "float", "min": 100.0, "max": 2000.0, "step": 50.0, "unit": "ms",
        "t1": 500.0, "k1": 500.0,
        "description": "Edad máxima aceptable de la observación de balón de un compañero.",
    },
    "strategy.tm_ball_confidence_threshold": {
        "group": "team", "type": "float", "min": 0.0, "max": 100.0, "step": 5.0, "unit": "%",
        "t1": 65.0, "k1": 65.0,
        "description": "Confianza mínima exigida al balón reportado por un compañero.",
    },
    # Robot physical bounds
    "robot.vx_limit": {
        "group": "robot", "type": "float", "min": 0.20, "max": 1.80, "step": 0.05, "unit": "m/s",
        "t1": 1.00, "k1": 0.85,
        "description": "Límite máximo hacia adelante (+vx) del robot.",
    },
    "robot.vx_min": {
        "group": "robot", "type": "float", "min": -1.50, "max": -0.10, "step": 0.05, "unit": "m/s",
        "t1": -0.50, "k1": -0.45,
        "description": "Límite máximo en reversa (-vx) del robot.",
    },
    "robot.vy_limit": {
        "group": "robot", "type": "float", "min": 0.15, "max": 1.20, "step": 0.05, "unit": "m/s",
        "t1": 0.50, "k1": 0.45,
        "description": "Límite máximo lateral (±vy) del robot.",
    },
    "robot.vtheta_limit": {
        "group": "robot", "type": "float", "min": 0.20, "max": 1.80, "step": 0.05, "unit": "rad/s",
        "t1": 1.00, "k1": 1.00,
        "description": "Límite máximo de giro (±vtheta) del robot.",
    },
}


def preset_values(profile: str) -> dict[str, Any]:
    if profile == "legacy":
        vals = {k: spec["t1"] for k, spec in SCHEMA.items()}
        vals["goalkeeper.engine"] = "legacy"
        return vals
    key = "k1" if profile.lower() == "k1" else "t1"
    return {k: spec[key] for k, spec in SCHEMA.items()}


def validate_updates(values: dict[str, Any], current: dict[str, Any] | None = None) -> tuple[dict[str, Any], list[str]]:
    """Validate parameter types, bounds, choices, and cross-parameter inequalities."""
    errors: list[str] = []
    coerced: dict[str, Any] = {}
    merged = dict(current or preset_values("t1"))

    for key, raw in values.items():
        if key not in SCHEMA:
            errors.append(f"Parámetro desconocido: {key}")
            continue
        spec = SCHEMA[key]
        ptype = spec["type"]
        try:
            if ptype == "bool":
                if isinstance(raw, bool):
                    val = raw
                elif isinstance(raw, str) and raw.lower() in {"true", "false"}:
                    val = raw.lower() == "true"
                else:
                    raise ValueError("bool esperado")
            elif ptype == "int":
                val = int(raw)
            elif ptype == "float":
                val = float(raw)
            else:
                val = str(raw)
        except (TypeError, ValueError):
            errors.append(f"{key}: tipo inválido ({raw!r})")
            continue

        if "choices" in spec and val not in spec["choices"]:
            errors.append(f"{key}: valor {val!r} fuera de opciones {spec['choices']}")
            continue
        if "min" in spec and val < spec["min"]:
            errors.append(f"{key}: {val} < mínimo {spec['min']}")
            continue
        if "max" in spec and val > spec["max"]:
            errors.append(f"{key}: {val} > máximo {spec['max']}")
            continue

        coerced[key] = val
        merged[key] = val

    # Cross-parameter invariants
    if merged["goalkeeper.prediction.min_samples"] > merged["goalkeeper.prediction.max_samples"]:
        errors.append("prediction.min_samples debe ser <= prediction.max_samples")
    if merged["goalkeeper.prediction.min_span_msec"] > merged["goalkeeper.prediction.history_msec"]:
        errors.append("prediction.min_span_msec debe ser <= prediction.history_msec")
    if merged["goalkeeper.prediction.min_speed"] >= merged["goalkeeper.prediction.max_speed"]:
        errors.append("prediction.min_speed debe ser < prediction.max_speed")
    if merged["goalkeeper.prediction.min_time_to_block"] >= merged["goalkeeper.prediction.max_time_to_block"]:
        errors.append("prediction.min_time_to_block debe ser < prediction.max_time_to_block")
    if not (
        merged["goalkeeper.camera.pitch_limit_up"]
        <= merged["goalkeeper.camera.search_pitch_high"]
        <= merged["goalkeeper.camera.search_pitch_middle"]
        <= merged["goalkeeper.camera.search_pitch_low"]
    ):
        errors.append("pitch_limit_up <= search_pitch_high <= search_pitch_middle <= search_pitch_low")

    return coerced, errors
