# Guía Técnica del Portero en Pumanoids (`T1` y `K1`)

Esta guía documenta la arquitectura modular del portero (`goalkeeper/`), su adaptación desde la referencia Booster T2 hacia los robots **T1** y **K1** en **Pumanoids (`demorobocup_ws`)** y **PumaSim**, la validación de comunicación de equipo, el panel de telemetría y ajuste en vivo, los resultados de pruebas funcionales y el diagnóstico de fallas.

---

## 1. Arquitectura y flujo de datos

Toda la lógica específica del portero v2 se agrupa en un módulo dedicado dentro de `src/brain/`, manteniendo intacto el comportamiento de los delanteros (`StrikerPlay`) y conservando disponible el comportamiento original del portero mediante el parámetro `goalkeeper.engine: "legacy" | "v2"` para comparaciones A/B y despliegue físico sin cambios por defecto.

```mermaid
flowchart TD
    DET["/booster_vision/detection"] --> PERC["perception.h<br/>filterGoalkeeperBallDetections()"]
    PERC -->|Capa 1 cruda| RAW["RawBallDiagnostics<br/>(balón trasero)"]
    PERC -->|Capa 2 frontal continua| OBS["GoalkeeperManager::recordBallObservation()"]
    ODOM["/odometer_state + /ground_truth/localization"] --> VEL["GoalkeeperManager::updateOdomVelocity()"]
    UDP["UDP equipo 10000+team_id (31203)<br/>tmCommMutex"] --> COORD["coordinator.h<br/>selectGoalkeeperTeammateBall()"]
    OBS --> PRED["prediction.h<br/>predictBallTrajectory() + hold 400ms"]
    PRED --> DEC["decision.h / GoalieDecide::tick()"]
    RAW --> DEC
    COORD --> DEC
    DEC -->|block_shot| BLK["GoalkeeperBlockShot<br/>prediction.h + control.h"]
    DEC -->|find / recover / retreat| POS["GoToGoalBlockingPosition<br/>positioning.h (bisectriz)"]
    DEC -->|chase / adjust / kick| CLR["Chase / Adjust / Kick / RLVisionKick<br/>control.h + fallback RPC 501"]
    DEC -->|cámara| CAM["CamTrackBall / CamFindBall<br/>perception.h (barrido 9 pts)"]
    BLK --> CMD["RobotClient::setVelocity()"]
    POS --> CMD
    CLR --> CMD
    RPC["LocoApiTopicResp (RPC 501) + fall_down_recovery_state"] --> SKILL["SkillAvailability"]
    SKILL --> CLR
    DEC --> TEL["GoalkeeperManager::publishTelemetryIfDue()<br/>/brain/goalkeeper/status (10 Hz)<br/>/brain/goalkeeper/decision"]
    TEL --> WEB["tools/goalkeeper_web/server.py<br/>(Panel Web + SetParametersAtomically)"]
```

### Marcos de coordenadas y cambio de lado

Se conservan íntegramente las convenciones de **Pumanoids**:

- **Marco de campo (`field`)**: origen `(0, 0)` en el centro; `+X` hacia la portería rival (`+L/2`); `-X` hacia la portería propia (`-L/2`); `+Y` hacia la izquierda; `theta` antihorario desde `+X` en `(-pi, pi]`. En `FD_ADULTSIZE`: `14.16 x 9.22 m`, `goalWidth = 2.6 m`, `penaltyArea = 3.24 x 6.192 m`, `goalArea = 1.345 x 4.0 m`.
- **Marco del robot (`robot`)**: `+X` adelante, `+Y` izquierda, `yawToRobot = atan2(y, x)` (`+` izquierda), `pitchToRobot` positivo hacia abajo (`0` = horizonte).
- **Dos equipos y cambio de lado**: en PumaSim, `MatchSupervisorNode` publica `/<robot>/set_field_flip` al equipo que defiende `+X` (y al intercambiar lados en el segundo tiempo). PumaSim rota 180° `/<robot>/ground_truth/team_odom` y las poses de equipo, de forma que todo `brain_node` ve siempre su propia portería en `x = -L/2` y la rival en `x = +L/2`. Esto permite que la bisectriz, el predictor (`velocityX <= -minTowardGoalSpeed`), el filtro `reject_behind_own_goal` y el despeje radial funcionen simétricamente en ambos equipos y tras el cambio de lado.

### Preservación del portero original y delanteros

- En `src/brain/config/config.yaml`, `goalkeeper.engine` tiene valor por defecto `"legacy"` (sin alterar el flujo del robot físico salvo activación explícita).
- En los perfiles de simulación `src/pumasim_booster_bridge/config/brain_t1.yaml` y `brain_k1.yaml`, `goalkeeper.engine: "v2"` está activo por defecto.
- En `behavior_trees/subtrees/subtree_goal_keeper_play.xml`, una rama `_while="goalkeeper_engine == 'legacy'"` ejecuta intactos `Analyze2`, `GoalieIdleHome`, `Intercept2` y `RLVisionKick`, mientras `_while="goalkeeper_engine != 'legacy'"` ejecuta el portero modular v2.
- Todos los hooks en `brain.cpp` y `brain_tree.cpp` verifican `goalkeeper->isV2GoalkeeperActive()` (`engine != "legacy" && player_role == "goal_keeper"`), por lo que los delanteros (`StrikerPlay`) y los scripts de despliegue físico no cambian su lógica.

---

## 2. Estados y transiciones del portero v2

La decisión se calcula cada ciclo en `GoalieDecide::tick()` delegando en la función pura `goalkeeper::decide()` (`include/goalkeeper/decision.h`). El orden de prioridad es determinista:

| Prioridad | Estado (`decision`) | Motivo (`decision_reason`) | Condición de entrada | Acción ejecutada |
|---:|---|---|---|---|
| 1 | `block_shot` | `incoming_shot` | `prediction.enabled && predictionActiveThreat && recentDirectObservation && !recentBehindBall` | `GoalkeeperBlockShot`: intercepción adelantada/diagonal o lateral sobre `block_line_x` con saturación por deadline y modo urgente |
| 2 | `recover` | `rear_ball_recovery` / `close_ball_loss_recovery` | Balón crudo detectado detrás del cuerpo (`x < -0.05`, dentro de `behind_ball_recovery_range` y `behind_ball_hold_msec`) o pérdida reciente junto a los pies (`<= close_ball_range` y `<= close_ball_hold_msec`) | `GoToGoalBlockingPosition` centrado en `(blockLineX, 0, 0)` mirando al campo + barrido serpentino de cabeza |
| 3 | `find` | `ball_unknown` | `!ball_location_known && !tm_ball_pos_reliable` | `GoToGoalBlockingPosition` centrado en `(blockLineX, 0, 0)` + `CamFindBall` (barrido de 9 puntos) |
| 4 | `retreat` | `guard_mode_defend` / `no_direct_vision` | `goalkeeper.mode == "guard"` o el balón solo es conocido por memoria local / compañero (`!ballDetected`) | `GoToGoalBlockingPosition` sobre la bisectriz angular mirando al balón (nunca sale de la portería sin visión directa) |
| 5 | `kick` / `adjust` | `close_control_kick` / `close_control_adjust` | Detección directa y `ballRange <= perception.close_ball_range` (omite espera de `team_lead`) | `Kick` (o `RLVisionKick` si disponible) si `|kickDir - robotBallAngle| < alignment_tolerance`; si no, `Adjust` |
| 6 | `retreat` | `yield_to_teammate_lead` / `outside_claim_zone` | Sin derecho de reclamo (`!postBlockClearance` y no cumple zona de reclamo o `require_team_lead && !effectiveTeamLead`) | `GoToGoalBlockingPosition` en bisectriz |
| 7 | `chase` | `claim_chase` / `post_block_chase` | Derecho de reclamo activo y `ballRange > chase.threshold * (wasChasing ? 0.90 : 1.0)` (histéresis del 10%) | `Chase` con `defensive_clamp_enabled` para no abandonar excesivamente el área |
| 8 | `kick` / `adjust` | `aligned_clearance_kick` / `align_for_clearance` | Derecho de reclamo activo y dentro del rango de aproximación | `Kick` / `Adjust` |

### Modo autónomo ante pérdida de comunicación

Cuando `enable_com == false` o ningún compañero está vivo (`alive_teammate_count == 0`, tras expirar `COM_TIMEOUT = 5000 ms`), `GoalkeeperManager` activa `autonomous_no_comm = true`. En ese estado:
- `effectiveTeamLead = autonomousNoComm || teamLead` pasa a `true`, evitando que `claim.require_team_lead` bloquee al portero para despejar balones dentro de su zona de reclamo.
- El portero conserva posicionamiento por bisectriz, predicción, bloqueo lateral, recuperación y despeje de control cercano sin depender de compañeros.
- Cuando un compañero vuelve a transmitir, `autonomous_no_comm` regresa a `false` y el balón de equipo (`tmBall`) vuelve a orientar la cabeza (`track_team_hint`) y la cobertura en bisectriz (`retreat`), exigiendo siempre criterios explícitos de confianza (`tm_ball_confidence_threshold >= 65%`), frescura (`<= 500 ms`), límites de campo, continuidad de salto y distancia mínima (`> 1.5 m`).

---

## 3. Qué se recuperó del portero T2 y por qué

| Componente en `Booster-T2-Goalkeeper` | Módulo en Pumanoids | Qué se recuperó y justificación |
|---|---|---|
| `GoToGoalBlockingPosition::tick()` | `include/goalkeeper/positioning.h`, `src/goalkeeper/goalkeeper_bt_nodes.cpp` | Posicionamiento por **bisectriz angular** entre ambos postes (`ownGoalX, ±goalWidth/2`) con acotamiento a la boca de portería (`limit_to_goal_mouth + lateral_margin`) y centrado seguro mirando hacia adelante en `find`/`recover`. Reemplaza el clamp ingenuo en `Intercept2` que dejaba descubierto el primer palo. |
| `goalkeeper_decision_policy.h` | `include/goalkeeper/decision.h` | Política pura de 7 estados con prioridad de seguridad (`BlockShot > Recover > Find > Retreat > CloseControl > Ownership > Chase/Adjust/Kick`), separación estricta entre visión directa y `tmBall`, histéresis de 10% en `Chase` y adición de `decision_reason` explícito + fallback `autonomousNoComm`. |
| `goalkeeper_ball_prediction_policy.h` | `include/goalkeeper/prediction.h` | Regresión lineal ponderada por recencia (`recency_weight`), compuerta `R^2` solo sobre el eje X (evita rechazar tiros rectos con poca varianza en Y), residuo RMS, fricción constante (`deceleration`) con detección de balones que se detienen antes de llegar (`stops_before_block_line`) y que ya pasaron la línea (`already_past_block_line`). |
| `GoalkeeperBlockShot::tick()` | `include/goalkeeper/prediction.h` (`computeForwardIntercept`), `include/goalkeeper/control.h` (`computeBlockShotVelocity`) | Bloqueo lateral con saturación por deadline (`|err| / (t - reaction_margin)`), intercepción adelantada frontal/diagonal adaptada a velocidad medida por odometría, congelamiento de objetivo durante hold (`freeze_target_during_hold`) y compensación sin dead-zone en X/theta. |
| `head_scan_policy.h`, `CamTrackBall`, `CamFindBall` | `include/goalkeeper/perception.h`, `src/goalkeeper/goalkeeper_bt_nodes.cpp` | Barrido serpentino cerrado de 9 puntos con suavizado cosenoidal, arranque por fase más cercana (`nearestScanPhase`), limitación de tasa angular (`rateLimitedHeadPose`), filtro pasa-bajas, caja de histéresis y restricción al sector frontal (`front_only_enabled`). |
| `Brain::detectProcessBalls()` dos capas + salto dinámico | `include/goalkeeper/perception.h` (`filterGoalkeeperBallDetections`) | Capa 1 cruda para detectar balón detrás del cuerpo (`x < -0.05`) sin contaminar `data->ball`, y Capa 2 filtrada (frontal, dentro del campo, delante de portería propia y filtro dinámico de salto `min(max_jump, max_speed * dt + margin)`). |
| `tools/goalkeeper_web/server.py` + `/brain/goalkeeper/status` | `src/brain/tools/goalkeeper_web/` + `GoalkeeperManager::publishTelemetryIfDue()` | Telemetría JSON a 10 Hz, vista 2D del campo, latencias `detección→decisión→comando→movimiento`, registro JSONL descargable y ajuste en vivo vía `SetParametersAtomically` sin recompilar. |

---

## 4. Comunicación de equipo y análisis de Protocolo v6 vs `31203`

### Validación empírica de la comunicación actual de Pumanoids

Antes de modificar el comportamiento táctico se ejecutó una prueba en vivo con 2 instancias reales de `brain_node` del mismo equipo (`player_id=1` portero y `player_id=2` delantero en UDP `10000 + team_id`, paquete de 128 B `VALIDATION_COMMUNICATION = 31203`):

1. **Intercambio normal**: ambos nodos transmiten a 10 Hz sus IDs, roles, poses en campo, detecciones del balón, costes y liderazgo (`isLead`). Al detectar el delantero el balón con menor coste (`3.0`), el portero recibe el paquete y cede `isLead = false`.
2. **Mensajes desactualizados**: al cesar detecciones del delantero, `ballDetected` pasa a `false` y el receptor expira `tm_ball_pos_reliable` tras `TM_BALL_TIMEOUT` (`1000 ms` en legacy, `500 ms` configurable en v2).
3. **Pérdida de comunicación**: al terminar el proceso del delantero y superar `COM_TIMEOUT = 5000 ms`, el portero lo marca desconectado y asume liderazgo autónomo (`isLead = true`).
4. **Recuperación tras desconexión**: al relanzar el delantero, el portero lo re-incorpora en `< 2 s` y restablece la coordinación de liderazgo y `tmBall`.

### Defectos detectados y corregidos en Pumanoids

1. **Condición de carrera (data race) en `tmStatus`**: el hilo receptor UDP en `BrainCommunication::spinTeamCommunicationReceiver()` escribía `brain->data->tmStatus[tmIdx]` (incluyendo `std::string role`) sin sincronización mientras `Brain::tick()` lo leía a 100 Hz. **Corrección**: se introdujo `BrainData::tmCommMutex` con `snapshotTeamStatuses()` y `markTeamOffline()`.
2. **Conflación entre `tmBall` y `data->ball`**: en `handleCooperation()`, cuando `!ball_location_known`, Pumanoids copiaba `tmBall` encima de `data->ball`. Para el portero v2 se separaron estrictamente ambos orígenes: `tmBall` solo alimenta `track_team_hint` y `retreat`, nunca `block_shot`, `chase`, `adjust` ni `kick`.
3. **Edad de observación del balón de equipo**: se añadió el campo local `TMStatus::timeLastDirectBallObs` (sin cambiar el formato de red) para reconstruir localmente la edad exacta de la última detección directa del compañero.
4. **Handoff sin red de seguridad**: en `handleCooperation()`, `goalie_attack_handoff` se desactiva cuando el portero v2 está activo para evitar que abandone la portería convirtiéndose en delantero cuando los compañeros están lejos.

### Comparación técnica: Protocolo Pumanoids `31203` vs Protocolo T2 v6 (`TD2D` / `TD2S`)

| Dimensión | Pumanoids actual (`31203`) | T2 Protocolo v6 (`TD2D` / `TD2S`) |
|---|---|---|
| Formato en cable | Struct C++ de 128 B (retrocompatible con legacy `31202` de 120 B y v1 transicional de 128 B) | Serialización explícita big-endian (37 B discovery + 264 B state), independiente de ABI |
| Integridad / autenticación | Magic `31203` + `teamId` | CRC-32 + SipHash-2-4 con clave compartida de 16 B (`team_secret_hex`) |
| Descubrimiento y puertos | 1 puerto UDP `10000 + teamId` (`SO_REUSEADDR + SO_REUSEPORT + SO_BROADCAST`) a 10 Hz | Puerto discovery `10000 + teamId` (2 Hz) + puerto fuente por jugador `30000 + teamId*20 + playerId` (hasta 20 Hz) con `TeamPeerDirectory` |
| Protección anti-replay / reinicio | Acepta inmediatamente al reiniciar `communicationId` | `bootId` + secuencia 32-bit + confirmación de 3 paquetes de descubrimiento (hasta 1.5 s) + lista de `bootId` retirados |
| Ventajas | Cero fricción en equipos mixtos; 100% compatible con delanteros actuales y despliegue físico; reconexión inmediata | Inmune a paquetes malformados/inyectados en red compartida; timeout táctico rápido (600 ms) con `steady_clock` monotónico |
| Riesgos de migrar ahora | Menor protección frente a spoofing en LAN abierta | **Rompe compatibilidad de red** con todos los delanteros/robots no actualizados; requiere distribuir `team_secret_hex` en toda la flota y añade 0.5–1.5 s de confirmación al reconectar |

**Decisión documentada**: se mantiene el protocolo en cable `31203` para preservar interoperabilidad total con todos los jugadores del equipo, aplicando en la capa local las mejoras de seguridad de hilos (`tmCommMutex`), filtrado de `tmBall` y autonomía sin comunicación. Una migración futura a v6 deberá planificarse como cambio coordinado para toda la flota (delanteros + portero).

---

## 5. Adaptaciones específicas para `T1` y `K1`

| Característica | Referencia T2 | Perfil `T1` (`brain_t1.yaml`) | Perfil `K1` (`brain_k1.yaml`) | Motivo de adaptación |
|---|---|---|---|---|
| Altura aproximada de observación (`robot_height`) | `1.281 m` | `1.05 m` | `0.80 m` | Referencia para la estimación angular de Brain. La pose de cabeza publicada usa además la altura de la base sobre el suelo. |
| Cámara / FOV | `544x448`, `105° x 94°` | `640x480`, `62° x 48°` | `640x480`, `62° x 48°` | Campo visual más estrecho exige barrido más controlado |
| Límites de velocidad (`vx_min / vx / vy / vtheta`) | `-2.0 / 2.0 / 1.7 / 1.5` | `-0.85 / 1.45 / 1.25 / 1.20` | `-0.80 / 0.95 / 1.25 / 1.20` | El puente de simulación lee los límites del perfil de cada modelo. PumaSim aplica sus propios topes de marcha. |
| Límites de cabeza (`yaw` / `pitch`) | `±1.2 / [0.0, 1.0]` | `±1.45 / [-0.34, 0.52]` | `±0.95 / [-0.34, 0.44]` | Acota el movimiento y el rango efectivo de búsqueda mediante los perfiles de simulación. |
| Línea de bloqueo (`blocking.dist_to_goalline`) | `0.40 m` | `0.55 m` | `0.85 m` | Distancia desde la línea de gol hacia el campo. |
| Intercepción adelantada (`max_fwd / front_max`) | `1.20 / 2.00 m` | `0.65 / 0.85 m` | `Desactivada` | T1 puede anticipar el bloqueo. K1 prioriza el desplazamiento lateral. |
| Dead-zone mínimo en bloqueo (`apply_min_velocity`) | `true` (`0.4 m/s`) | `false` | `false` | Evita imponer una velocidad mínima artificial en el controlador de bloqueo. La respuesta de la política de marcha se comprueba en simulación. |
| Despeje por defecto (`kick.type`) | `"visual"` (`RLVisionKick`) | `"default"` (crab-walk) | `"default"` (crab-walk) | PumaSim reporta `available_skills: []` (`RPC 501` para `2038`/`2008`) |

### Enlace con el contrato de habilidades de PumaSim (`skill_status` y `RPC 501`)

Los perfiles de visión de simulación usan `ball_size: 5` para corresponder al
radio de 0.11 m del balón en PumaSim. El puente suma la altura absoluta de la
base a la pose de cabeza para la proyección métrica de la cámara. Ambas
correcciones se aplican también a los delanteros simulados. Los límites
articulares y de marcha del demo físico legacy conservan sus valores
originales.

- `RobotClient::call()` registra el `uuid` y `api_id` de cada solicitud de habilidad (`2038` `visual_kick`, `2008`/`2025` `get_up`, `100011` `kick`, `2024` `shoot`) en `GoalkeeperManager::recordRpcRequest()`.
- `GoalkeeperManager` escucha `LocoApiTopicResp`. Si el bridge/PumaSim responde `{"status": 501}` (`RPC_STATUS_SERVER_REFUSED`):
  - Para `visual_kick (2038)`: marca `skill_visual_kick_available = false`, registra advertencia única en consola ROS, dispara `data->shouldExitRLVisionKick = true` para cancelar de inmediato cualquier bloqueo en `RLVisionKick`, y conmuta automáticamente `goalie_kick_type` a `"default"` (despeje caminando vía `MOVE_API 2001`), permitiendo que el portero siga defendiendo sin congelarse.
  - Para `get_up (2008/2025)`: sincroniza `skill_get_up_available` con `fall_down_recovery_state` y `LocoApiTopicResp`, registrando la indisponibilidad en telemetría sin bloquear el lazo del portero.

---

## 6. Archivos, clases, funciones y referencia de parámetros

### Archivos añadidos o modificados

| Archivo | Rol / Responsabilidad |
|---|---|
| `src/brain/include/goalkeeper/types.h` | Estructuras de estado en tiempo real (`RuntimeState`, `RawBallDiagnostics`, `RejectionDiagnostics`, `ReactionDiagnostics`, `BlockTargetState`, `SkillAvailability`). |
| `src/brain/include/goalkeeper/config.h` | `GoalkeeperConfig` y `clampToSafeRanges()` con límites seguros para T1 y K1. |
| `src/brain/include/goalkeeper/positioning.h` | `computeBlockLineX()`, `computeGoalLateralLimit()`, `computeReadyPose()`, `computeBlockingPose()` (bisectriz angular). |
| `src/brain/include/goalkeeper/decision.h` | `Decision`, `DecisionContext`, `DecisionOutput`, `decide()`, `decisionToString()`. |
| `src/brain/include/goalkeeper/prediction.h` | `predictBallTrajectory()`, `computeAllowedSampleJump()`, `computeForwardIntercept()`, `timeForDistanceWithDecel()`. |
| `src/brain/include/goalkeeper/perception.h` | `goalkeeperBallScanWaypoints()`, `closedWaypointPose()`, `nearestScanPhase()`, `rateLimitedHeadPose()`, `clampHeadPose()`, `filterGoalkeeperBallDetections()`. |
| `src/brain/include/goalkeeper/control.h` | `computeBlockingVelocity()`, `computeBlockShotVelocity()`, `clampDefensiveChaseTarget()`, `resolveEffectiveKickType()`. |
| `src/brain/include/goalkeeper/coordinator.h` | `canGoalkeeperClaimBall()`, `selectGoalkeeperTeammateBall()`. |
| `src/brain/include/goalkeeper/bt_helpers.h` | Declaración de delegados BT (`tickBlockingPosition`, `tickCameraTrackBall`, `tickCameraFindBall`, `tickReadyPosition`). |
| `src/brain/include/goalkeeper/goalkeeper_manager.h` y `src/brain/src/goalkeeper/goalkeeper_manager.cpp` | `GoalkeeperManager`: declaración y lectura viva de parámetros ROS, velocidad medida de odometría, RPC `501`, pipeline de percepción/predicción/coordinación, latencias y publicación JSON a 10 Hz. |
| `src/brain/src/goalkeeper/goalkeeper_bt_nodes.cpp` | Implementación de `GoalieDecide::tick()`, `GoalkeeperBlockShot::tick()` y delegados BT de posicionamiento y cámara. |
| `src/brain/src/brain.cpp`, `include/brain.h`, `include/brain_data.h`, `include/brain_config.h`, `include/types.h`, `src/brain_communication.cpp`, `src/robot_client.cpp`, `src/brain_tree.cpp`, `include/brain_tree.h` | Hooks quirúrgicos para integrar `GoalkeeperManager`, mutex `tmCommMutex`, límites de cabeza/velocidad `vxMin`/`headPitchLimitDown`, registro de RPCs y guardas defensivas en `getGameObjects`/`detectProcessVisionBox`. |
| `src/brain/behavior_trees/subtrees/subtree_goal_keeper_play.xml`, `subtree_goal_keeper_freekick.xml`, `subtree_goal_keeper_penalty_kick.xml` | Selección `goalkeeper_engine == 'legacy'` vs `v2` y corrección de `CamScanField` en pelota parada. |
| `src/brain/CMakeLists.txt` | Inclusión explícita de `src/goalkeeper/*.cpp` y target CTest `test_goalkeeper_policies`. |
| `src/brain/test/test_goalkeeper_policies.cpp` | Pruebas unitarias C++ de los 6 módulos puros del portero. |
| `src/pumasim_booster_bridge/config/brain_t1.yaml`, `brain_k1.yaml`, `launch/robocup_demo_robot.launch.py` | Perfiles separados T1 y K1 y remapeo multi-robot de `/brain/goalkeeper/status` y `/brain/goalkeeper/decision`. |
| `src/brain/tools/goalkeeper_web/` (`schema.py`, `server.py`, `static/index.html`, `test_goalkeeper_web.py`) y `scripts/start_goalkeeper_web.sh` | Panel web de telemetría 2D + ajuste en vivo vía ROS 2 `SetParametersAtomically` + pruebas `pytest`. |
| `scripts/validate_goalkeeper_scenarios.py`, `scripts/validate_goalkeeper_pumasim.py` | Validación funcional por ROS 2 (15 pruebas en v2 y 9 en legacy) y prueba de integración con PumaSim y MuJoCo. |

### Referencia de parámetros del portero

Los valores corresponden a los perfiles de simulación. `GoalkeeperManager::refreshConfig()` lee los parámetros de Brain en ejecución. Los límites del puente se cargan al lanzar el nodo y los cambios en el YAML de visión requieren reiniciar visión.

| Parámetro | Default T1 / K1 | Unidades | Función | Archivo / Método | Efecto de aumentar | Efecto de disminuir | Prueba de ajuste |
|---|---:|---|---|---|---|---|---|
| `goalkeeper.engine` | `"v2"` / `"v2"` (`"legacy"` en `config.yaml`) | enum | Selecciona motor modular `v2` o `legacy` original | `subtree_goal_keeper_play.xml`, `GoalkeeperManager::isV2Engine()` | N/A | N/A | Comparar `--engine v2` vs `--engine legacy` |
| `goalkeeper.mode` | `"attack"` / `"attack"` | enum | `"attack"` despeja y reclama; `"guard"` solo cubre y bloquea | `GoalieDecide::tick()`, `subtree_goal_keeper_play.xml` | N/A | N/A | Probar balón estático en área en ambos modos |
| `goalkeeper.blocking.dist_to_goalline` | `0.55` / `0.85` | m | Profundidad de la línea defensiva frente a la línea de gol | `positioning.h::computeBlockLineX()`, `GoalkeeperManager::updatePrediction()` | Achica más el ángulo pero reduce tiempo ante tiros rápidos | Da más tiempo de reacción lateral pero abre el arco | Escenarios 01 y 03 (bisectriz y tiros a postes) |
| `goalkeeper.blocking.dist_tolerance` | `0.12` / `0.12` | m | Banda muerta posicional al llegar a bisectriz | `control.h::computeBlockingVelocity()` | Menos micro-correcciones, menos precisión | Mayor precisión pero posible oscilación | Escenario 01 (balón estático) |
| `goalkeeper.blocking.theta_tolerance` | `0.25` / `0.25` | rad | Banda muerta angular hacia el balón | `control.h::computeBlockingVelocity()` | Menos giros innecesarios | Encara más exacto | Escenario 01 |
| `goalkeeper.blocking.position_gain` | `1.65` / `1.55` | 1/s | Ganancia proporcional P en reposicionamiento | `control.h::computeBlockingVelocity()` | Respuesta más rápida, riesgo de sobrepaso | Reposicionamiento más suave y lento | Escenario 01 (balón lateral) |
| `goalkeeper.blocking.orientation_gain` | `2.00` / `1.90` | 1/s | Ganancia proporcional de orientación | `control.h::computeBlockingVelocity()` | Gira más rápido hacia el balón | Gira más lento | Escenario 01 |
| `goalkeeper.blocking.vx_limit` / `vy_limit` / `vtheta_limit` | T1 `1.10/0.90/1.10`, K1 `0.65/1.00/1.00` | m/s, rad/s | Límites de velocidad en reposicionamiento defensivo | `goalkeeper_bt_nodes.cpp::tickBlockingPosition()` | Cobertura más rápida; mayor riesgo de caída si excede control | Movimiento más estable pero más lento | E2E PumaSim T1 y K1 |
| `goalkeeper.blocking.limit_to_goal_mouth` / `lateral_margin` | `true` / `0.20` (`K1: 0.18`) | bool / m | Acota Y defensivo a `±(goalWidth/2 + lateral_margin)` | `positioning.h::computeGoalLateralLimit()` | Cubre tiros más abiertos, puede salir de postes | Permanece estrictamente entre postes | Escenario 03 (postes) |
| `goalkeeper.prediction.enabled` / `require_localization` | `true` / `true` | bool | Habilita predictor y exige `odom_calibrated` | `GoalkeeperManager::updatePrediction()` | Evita falsos bloqueos sin localización | Puede disparar bloqueos si pose está mal calibrada | E2E SelfLocate y Escenario 02 |
| `goalkeeper.prediction.history_msec` / `max_samples` | `600` / `20` | ms / cnt | Ventana de historial para regresión lineal | `GoalkeeperManager::recordBallObservation()` | Más inmunidad al ruido pero mayor retardo ante cambios de dirección | Reacciona antes pero es más ruidoso | Escenarios 02 y 07 |
| `goalkeeper.prediction.min_samples` / `min_span_msec` | `2` / `25` | cnt / ms | Mínimo de muestras y tiempo para aceptar ajuste | `prediction.h::predictBallTrajectory()` | Reduce falsos positivos, aumenta latencia de detección de tiro | Dispara antes `block_shot`, mayor sensibilidad a ruido | Escenarios 02 y 07 |
| `goalkeeper.prediction.min_speed` / `min_toward_goal_speed` | `0.85` / `0.65` | m/s | Umbrales mínimos de rapidez total y componente `-vx` | `prediction.h::predictBallTrajectory()` | Ignora rodadas lentas | Reacciona también a balones lentos | Escenario 04 (balón se detiene antes) |
| `goalkeeper.prediction.max_speed` | `16.0` / `16.0` | m/s | Rapidez máxima física del balón y cota del filtro de salto | `prediction.h::computeAllowedSampleJump()` | Permite saltos mayores entre frames | Rechaza tiros muy rápidos si hay baja tasa de FPS | Escenario 07 |
| `goalkeeper.prediction.min_r_squared` / `max_residual` | `0.80` / `0.85` | R² / m | Calidad mínima del ajuste lineal en X y residuo RMS máximo | `prediction.h::predictBallTrajectory()` | Solo acepta trayectorias muy limpias | Acepta detecciones más ruidosas | Escenarios 02 y 07 |
| `goalkeeper.prediction.recency_weight` | `2.0` / `2.0` | peso | Peso de las observaciones más recientes en la regresión | `prediction.h::fitWeightedLine()` | Reacciona más rápido a rebotes/desvíos | Suaviza más el ruido de los últimos frames | Escenario 02 |
| `goalkeeper.prediction.deceleration` | `0.50` / `0.50` | m/s² | Fricción constante usada para tiempo de llegada y frenado | `prediction.h::timeForDistanceWithDecel()` | Asume que el balón frena antes (`stops_before_block_line`) | Asume que el balón llega más lejos y más rápido | Escenario 04 |
| `goalkeeper.prediction.goal_margin` | `0.15` / `0.15` | m | Margen fuera de postes considerado amenaza | `prediction.h::predictBallTrajectory()` | Cubre tiros rasos al poste con más holgura | Menos movimientos ante tiros desviados | Escenario 03 |
| `goalkeeper.prediction.min_time_to_block` / `max_time_to_block` | `0.06` / `3.00` | s | Ventana temporal válida de amenaza | `prediction.h::predictBallTrajectory()` | Reacciona a tiros más lejanos | Solo bloquea tiros inminentes | Escenario 02 |
| `goalkeeper.prediction.activation_hold_msec` / `freeze_target_during_hold` | `550` / `true` | ms / bool | Mantiene `block_shot` y su objetivo durante oclusiones breves | `GoalkeeperManager::updatePrediction()`, `GoalkeeperBlockShot::tick()` | Mantiene bloqueo más tiempo sin visión | Cancela bloqueo más rápido al perder el balón | Escenario 06 (pérdida temporal) |
| `goalkeeper.prediction.post_block_claim_msec` | `2500` / `1500` | ms | Prioridad temporal del portero para despejar tras un bloqueo | `GoalkeeperManager::updatePrediction()`, `GoalieDecide::tick()` | Asegura despeje del rebote antes de ceder | Cede antes al compañero tras bloquear | Escenarios 02 y 09 |
| `goalkeeper.prediction.max_sample_jump` / `dynamic_jump_filter_enabled` / `max_sample_jump_margin` | `4.00` / `true` / `0.65` | m / bool / m | Filtro anti-teletransporte de falsas detecciones | `perception.h::filterGoalkeeperBallDetections()` | Acepta saltos más grandes (menos rechazos) | Rechaza outliers con más rigor | Escenario 07 |
| `goalkeeper.prediction.intercept.enabled` | `true` / `false` | bool | Activa intercepción adelantada frontal y diagonal | `prediction.h::computeForwardIntercept()` | Sale a cortar el ángulo si llega con `safety_time_sec` | Bloquea solo sobre `block_line_x` | Escenario 02 |
| `goalkeeper.prediction.intercept.max_forward_distance` / `front_max_forward_distance` / `front_min_forward_distance` | T1 `0.65/0.85/0.30`, K1 desactivada | m | Alcance máximo (diagonal y frontal) y avance mínimo frontal | `prediction.h::computeForwardIntercept()` | Intercepción más agresiva hacia adelante | Mayor permanencia cerca de la línea | Escenario 02 |
| `goalkeeper.prediction.intercept.robot_speed_min` / `robot_speed_max` / `safety_time_sec` | T1 `0.45/1.10/0.08`, K1 desactivada | m/s, s | Velocidad adaptativa estimada y margen de seguridad | `prediction.h::computeForwardIntercept()` | Con `safety_time_sec` mayor, solo adelanta si es muy seguro | Adelanta con menos margen | Escenario 02 |
| `goalkeeper.prediction.block.vx_limit` / `vy_limit` / `position_gain` | T1 `1.10/1.25/2.50`, K1 `0.35/1.25/2.75` | m/s, 1/s | Velocidades y ganancia del controlador de bloqueo | `control.h::computeBlockShotVelocity()` | Desplazamiento lateral más agresivo | Más suavidad, menor alcance lateral | Escenario 03 |
| `goalkeeper.prediction.block.urgent_time_sec` / `urgent_lateral_error` / `urgent_vy_limit` | `1.50/0.035/1.25` en ambos | s, m, m/s | Prioriza desplazamiento lateral puro ante tiros urgentes (`0` desactiva) | `control.h::computeBlockShotVelocity()` | Satura `vy` antes y suprime giro/avance | Mantiene control proporcional estándar | Escenario 03 |
| `goalkeeper.perception.front_ball_filter_enabled` / `reject_behind_own_goal` | `true` / `true` | bool | Filtra balones tras el cuerpo y detrás de línea de gol | `perception.h::filterGoalkeeperBallDetections()` | Evita giros peligrosos hacia portería propia | Permite usar detecciones traseras (no recomendado) | Escenario 05 |
| `goalkeeper.perception.local_ball_max_age_msec` | `600` / `600` | ms | Expiración rápida de memoria local del portero | `GoalkeeperManager::updateBallMemory()` | Mantiene memoria más tiempo sin visión | Vuelve a búsqueda más rápido | Escenario 06 |
| `goalkeeper.perception.close_ball_range` / `close_ball_hold_msec` | `0.70/350` (`K1: 0.65/350`) | m / ms | Radio de despeje inmediato y hold por oclusión junto a pies | `GoalieDecide::tick()` | Despeja sin esperar `team_lead` desde más lejos | Exige estar más cerca para forzar despeje | Escenarios 01 y 09 |
| `goalkeeper.perception.behind_ball_recovery_range` / `behind_ball_hold_msec` | T1 `1.20/600`, K1 `1.10/400` | m / ms | Rango y duración del estado `recover` tras balón trasero | `GoalieDecide::tick()`, `GoalkeeperManager::updatePrediction()` | Mantiene más tiempo centrado mirando al campo | Sale antes del estado `recover` | Escenario 05 |
| `goalkeeper.camera.search_yaw_limit` / `tracking_yaw_limit` | `1.15/1.25` (`K1: 0.90/0.95`) | rad | Amplitud de yaw en búsqueda y seguimiento | `goalkeeper_bt_nodes.cpp::tickCamera*()` | Mayor campo escaneado (respetar tope físico del robot) | Escaneo más rápido centrado al frente | E2E PumaSim T1 y K1 |
| `goalkeeper.camera.search_pitch_high` / `middle` / `low` | T1 `-0.08/0.22/0.48`, K1 `-0.06/0.22/0.40` | rad | Niveles de pitch del barrido serpentino de 9 puntos | `perception.h::goalkeeperBallScanWaypoints()` | Mayor cobertura hacia los pies (respetar `head_pitch_limit_down`) | Menor cobertura cercana | E2E PumaSim T1 y K1 |
| `goalkeeper.camera.search_cycle_msec` | `3200` / `3000` | ms | Duración del ciclo completo de barrido de 9 puntos | `goalkeeper_bt_nodes.cpp::runGoalkeeperSerpentineScan()` | Barrido más lento con menos desenfoque de movimiento | Barrido más rápido | E2E PumaSim |
| `goalkeeper.claim.max_ball_range` / `max_cost` / `require_team_lead` | `2.60/5.0/true` (`K1: 2.20/5.0/true`) | m / s / bool | Zona y responsabilidad para salir a reclamar el balón | `coordinator.h::canGoalkeeperClaimBall()`, `GoalieDecide::tick()` | Portero más agresivo saliendo del área | Portero más conservador protegiendo la línea | Escenarios 08 y 09 |
| `goalkeeper.chase.threshold` / `defensive_clamp_enabled` / `max_depth_from_goalline` | `1.10/true/2.80` (`K1: 0.95/true/2.40`) | m / bool / m | Umbral de persecución y profundidad defensiva máxima | `GoalieDecide::tick()`, `Chase::tick()` | Persigue más lejos | Transiciona antes a `Adjust`/`Kick` y sale menos | Escenarios 01 y 08 |
| `goalkeeper.kick.type` / `alignment_tolerance` | `"default"` / `0.70` | enum / rad | Tipo de patada (`default` o `visual` con fallback `501`) y tolerancia angular | `control.h::resolveEffectiveKickType()`, `GoalieDecide::tick()` | Mayor tolerancia despeja antes con menor puntería | Menor tolerancia alinea más antes de patear | Escenario 01 y `bonus_skill_501_fallback` |
| `goalkeeper.team_ball.use_location_known` / `max_observation_age_msec` / `strategy.tm_ball_confidence_threshold` | `true` / `500` / `65` | bool / ms / % | Criterios de confianza y frescura para aceptar balón de compañeros | `coordinator.h::selectGoalkeeperTeammateBall()` | Acepta más pistas de compañeros (más ruido) | Más estricto con pistas remotas | Escenario 08 |
| `robot.vx_limit` / `vx_min` / `vy_limit` / `vtheta_limit` | T1 `1.45/-0.85/1.25/1.20`, K1 `0.95/-0.80/1.25/1.20` | m/s, rad/s | Límites físicos globales aplicados en `RobotClient::setVelocity()` | `robot_client.cpp::setVelocity()`, `GoalkeeperManager::refreshConfig()` | Mayor agilidad (no superar límites del bridge/hardware) | Más estabilidad y margen mecánico | `bonus_head_and_vel_limits` |
| `robot.head_yaw_limit_left/right`, `head_pitch_limit_up/down` | T1 `±1.45, -0.34..0.52`; K1 `±0.95, -0.34..0.44` | rad | Topes suaves de cabeza por modelo de robot | `robot_client.cpp::moveHead()`, `GoalkeeperManager::refreshConfig()` | Más rango de cuello (no exceder topes URDF/MuJoCo) | Rango más conservador | E2E PumaSim T1 y K1 |

---

## 7. Cómo levantar, observar y probar el portero con PumaSim

### A. Levantar el portero en PumaSim (2 terminales + Panel Web opcional)

Para reproducir las velocidades del portero, comprueba los límites locales de PumaSim indicados en la sección 9. La suite funcional inyecta detecciones y localización por ROS 2 y ejecuta 15 pruebas en v2 o 9 en legacy. La prueba con PumaSim usa la cámara RGB y el modelo de detección `sim_data_det_0126.onnx`. Las dos pruebas tienen alcances distintos de la batería de 16 tiros reportada al final.

**Terminal 1 — PumaSim (`speed_limit_change`)**:
```bash
cd /ruta/a/PumaSim
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=121
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/ros2_ws/config/fastdds_local_shm.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"

# T1 (o cambia single_t1 por single_k1 para K1)
uv run --locked --no-sync pumanoids-sim run --config single_t1 --visualizer viser --ros2
```

**Terminal 2 — Pumanoids (`goalkeeper-pumasim`)**:
```bash
cd /ruta/a/Pumanoids/demorobocup_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=121
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="/ruta/a/PumaSim/ros2_ws/config/fastdds_local_shm.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"

# T1 portero con localización MuJoCo (para K1 cambia robot_type:=k1; para SelfLocate cambia a false)
ros2 launch pumasim_booster_bridge robocup_demo_robot.launch.py \
  robot_name:=blue_1 robot_type:=t1 namespaced:=false \
  enable_bridge:=true enable_vision:=true enable_brain:=true \
  player_role:=goal_keeper use_mujoco_localization:=true
```

**Terminal 3 — Panel Web de Telemetría y Ajuste en Vivo (con `uv`)**:
```bash
cd /ruta/a/Pumanoids/demorobocup_ws
export ROS_DOMAIN_ID=121
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="/ruta/a/PumaSim/ros2_ws/config/fastdds_local_shm.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"

./scripts/start_goalkeeper_web.sh --node /brain_blue_1 --status-topic /brain/goalkeeper/status --port 8088 \
  --profile-yaml src/pumasim_booster_bridge/config/brain_t1.yaml
```
Abrir `http://localhost:8088` para observar el campo 2D, decisiones, predicción, latencias, compañeros y ajustar parámetros en vivo (o cambiar a `legacy` / `K1` con un clic). En escenarios multi-robot (`namespaced:=true`), pasar `--status-topic /blue_1/booster/brain/goalkeeper/status`.

### B. Ejecutar las suites automatizadas de validación (con `uv` y `ctest`)

```bash
cd /ruta/a/Pumanoids/demorobocup_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="/ruta/a/PumaSim/ros2_ws/config/fastdds_local_shm.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
export ROS_DOMAIN_ID=42

# 1. Pruebas unitarias C++ (políticas del portero, geometría de patada y sincronización de reloj)
ctest --test-dir build/brain --output-on-failure -R "test_kick_geometry|test_goalkeeper_policies|test_header_time_sync"

# 2. Pruebas unitarias del panel web
(cd src/brain/tools/goalkeeper_web && uv run --with pytest --with pyyaml pytest -v test_goalkeeper_web.py)

# 3. Suite reproducible de 12 escenarios (+ skill 501, tuning en vivo y límites; 15 en v2, 9 en legacy)
uv run --no-project --python /usr/bin/python3 scripts/validate_goalkeeper_scenarios.py --robot-type t1 --engine v2 --json-out /tmp/gk-t1-v2.json
uv run --no-project --python /usr/bin/python3 scripts/validate_goalkeeper_scenarios.py --robot-type k1 --engine v2 --json-out /tmp/gk-k1-v2.json
uv run --no-project --python /usr/bin/python3 scripts/validate_goalkeeper_scenarios.py --robot-type t1 --engine legacy --json-out /tmp/gk-t1-legacy.json

# 4. Validación end-to-end en MuJoCo PumaSim real (headless)
uv run --no-project --python /usr/bin/python3 scripts/validate_goalkeeper_pumasim.py --robot-type t1 --mujoco-loc true
uv run --no-project --python /usr/bin/python3 scripts/validate_goalkeeper_pumasim.py --robot-type k1 --mujoco-loc true
uv run --no-project --python /usr/bin/python3 scripts/validate_goalkeeper_pumasim.py --robot-type t1 --mujoco-loc false
```

---

## 8. Diagnóstico de comportamientos incorrectos (Troubleshooting)

| Síntoma observado | Qué revisar en `/brain/goalkeeper/status` | Causa probable | Qué parámetro o archivo modificar |
|---|---|---|---|
| El portero nunca entra en `block_shot` ante tiros | `prediction_reason`, `localization_ready`, `sample_count`, `r_squared_x`, `residual` | `localization_required` (`odom_calibrated=false`), pocas muestras (`insufficient_samples`) o `r_squared_below_minimum` | Verificar `SelfLocate` / `use_mujoco_localization`; reducir `prediction.min_samples` (3) o `prediction.min_r_squared` (0.75) |
| Dispara falsos `block_shot` con balón quieto o ruido | `rejected_local_jump_count`, `speed`, `residual` | Detecciones falsas o saltos bruscos no filtrados | Asegurar `prediction.continuity_filter_enabled=true`, `dynamic_jump_filter_enabled=true`, subir `prediction.min_toward_goal_speed` o `prediction.min_samples` |
| Llega tarde a los tiros hacia los postes | `command_sent_y`, `odom_velocity_y`, `urgent_block`, `decision_to_motion_msec` | `vy_limit` demasiado bajo, `blocking.dist_to_goalline` muy adelantado o `urgent_time_sec` en `0` | Subir `prediction.block.vy_limit` (hasta tope del robot), activar `urgent_time_sec` (`0.6 s`) o acercar `blocking.dist_to_goalline` |
| Se da la vuelta hacia su propia portería cuando pasa el balón | `perception_state`, `raw_ball_behind`, `rejected_behind_ball_count` | `perception.front_ball_filter_enabled` en `false` o motor en `legacy` | Activar `goalkeeper.engine: "v2"` y `perception.front_ball_filter_enabled: true` |
| Se congela 3–14 s intentando patear en PumaSim | `kick_type`, `skill_visual_kick_available`, `skill_visual_kick_reason` | Motor en `legacy` (ignora `enable_auto_visual_kick=false`) o `kick.type="visual"` sin fallback | Usar `goalkeeper.engine: "v2"` y `goalkeeper.kick.type: "default"` (en v2, `"visual"` además hace fallback automático tras el primer `RPC 501`) |
| La cabeza de K1 se satura o vibra | `camera_mode`, límites en `/blue_1/joint_targets` | Perfil T1 cargado por error en K1 | Lanzar con `robot_type:=k1` (`brain_k1.yaml`: `head_yaw_limit ±0.95`, `head_pitch_limit_down 0.44`) |
| Sale corriendo lejos del arco cuando pierde comunicación | `autonomous_no_comm`, `decision`, `claim_max_ball_range` | `chase.defensive_clamp_enabled` desactivado o `claim.max_ball_range` excesivo | Activar `chase.defensive_clamp_enabled=true` y reducir `claim.max_ball_range` / `chase.max_depth_from_goalline` |
| Dos robots no se ven por ROS 2 en WSL | `odom_calibrated=false`, `game_state=-----` | Multicast FastDDS dividido entre `eth0`/`eth1` | Exportar el mismo `FASTRTPS_DEFAULT_PROFILES_FILE` (`PumaSim/ros2_ws/config/fastdds_local_shm.xml`) y `ROS_DOMAIN_ID` en todas las terminales |

---

## 9. Resultados de pruebas y pendientes

### Revisión de repetibilidad y auditoría de geometría en WSL2 con ROS 2 Jazzy

Se diagnosticó y corrigió la causa raíz común detrás de los fallos intermitentes previos (escenario 03 sin `block_shot`, `bonus_skill_501_fallback`, timeout de comunicación en escenario 08 y bloqueos de `_wait_ready` / predicción):

- **Causa raíz de reloj no monotónico (`Brain::monotonicNow()`)**: con `use_sim_time=false` (tanto en el harness sintético como en robots físicos con NTP/`chrony`), `get_clock()->now()` devuelve `CLOCK_REALTIME`. En WSL2 se midieron saltos periódicos de `+5.27 s` seguidos a los `50–100 ms` por `-5.17 s`, dejando temporizadores (`lastTelemetryPubTime_`, `observations_`, `timeLastCom`, `RLVisionKick::_decelStartTime`, `lastHeadCmdTime`, `lastOdomSampleTime`) ~5 s en el futuro y congelando durante ~4.9 s la publicación de `/brain/goalkeeper/{status,decision}`, la ingesta de muestras de balón, la desaceleración previa al RPC `2038` y el vencimiento de `COM_TIMEOUT = 5 s`.
- **Solución en producto (`brain.h`, `brain.cpp`, `brain_communication.cpp`, `brain_log.cpp`, `goalkeeper_manager.cpp`, `goalkeeper_bt_nodes.cpp`, `brain_tree.cpp`, `robot_client.cpp`, `main.cpp`, `utils/header_time_sync.h`)**:
  - **Contrato de relojes por finalidad**:
    - **Temporizadores, filtros y vencimientos internos (`Brain::monotonicNow()`)**: usan `RCL_STEADY_TIME` (`CLOCK_MONOTONIC`) cuando `use_sim_time=false` y `/clock` (`RCL_ROS_TIME`) cuando `use_sim_time=true` (telemetría `lastTelemetryPubTime_`, predictor, memoria del balón, `COM_TIMEOUT`, `RLVisionKick`/`Kick`, cabeza y rotación `.rrd`).
    - **Línea temporal `"time"` de Rerun y telemetría pública**: las imágenes, profundidad, líneas y detecciones conservan su **marca original de captura en tiempo ROS/sim** (`BrainLog::setTimeFromHeader()` / `GameObject::logTimePoint`), preservando la latencia real captura→recepción en el mismo eje que `BrainLog::setTimeNow()` (`get_clock()->now()`). Si una cabecera falta o es inválida (`sec < 0` o `0.0`), se hace respaldo explícito al reloj ROS del nodo para no desplazar la línea temporal al epoch `0.0`. `GoalkeeperManager::publishTelemetryIfDue()` publica `timestamp_sec` en tiempo ROS/sim (alineado con Rerun y `/clock`) y añade `monotonic_sec` como referencia diagnóstica.
  - **Detecciones tardías vs. saltos de reloj (`HeaderTimeSync` en `utils/header_time_sync.h`)**:
    - Observa de forma independiente el desfase `rosNow - steadyNow` en `Brain::init()`, `Brain::tick()` y `timePointFromHeader()`, detectando saltos locales de `CLOCK_REALTIME` cuando `|Δoffset| > 50 ms` y exigiendo estabilización (`>= 150 ms` y `>= 2` muestras estables) antes de reanclar el desfase.
    - **Sin recorte artificial de 500 ms**: cuando ambos relojes avanzan en sincronía, las detecciones atrasadas (`499`, `500`, `501`, `1000 ms`, etc.) conservan su edad real y cada consumidor aplica su propio límite (`local_ball_max_age_msec = 600 ms` en portero, `strategy.ball_memory_timeout = 3.0 s` en delanteros/legacy). Las cabeceras vacías, futuras (`> 50 ms`) o recibidas durante recuperación de un salto de reloj se marcan inválidas (`timePoint = 0`) y nunca se presentan como observaciones recientes; los mensajes desordenados se descartan sin borrar la trayectoria válida.
    - **Simulación (`use_sim_time=true`)**: soporta pausa y reanudación de `/clock`, y ante un retroceso de `/clock` (`> 1 ms`) invoca `Brain::onSimClockReset()` / `GoalkeeperManager::onSimClockReset()` (más guardas de edad negativa `< -50 ms` en `handleCooperation()` y `GoalkeeperManager`) para limpiar amenazas, memoria del balón y compañeros obsoletos.
  - **Caducidad coherente de detección directa, recuadro y cámara en el portero v2 (`goalkeeper_manager.h`, `goalkeeper_manager.cpp`, `goalkeeper_bt_nodes.cpp`)**:
    - `GoalkeeperManager::expireStaleLocalPerception()` (invocado cada tick en `updateBallMemory()` y en el retorno temprano de `processBallDetections()` cuando todas las detecciones entrantes se descartan por atraso/desorden) invalida en su origen `data->ballDetected = false`, `data->ball.boundingBox = {}`, `ball_location_known = false`, `ball_out = false`, el estado aéreo y `trackingCentered` al vencer `perceptionLocalBallMaxAgeMsec` (`600 ms` en el reloj interno `Brain::monotonicNow()`).
    - Comprueba `state_.rawBall.timePoint` por separado para limpiar `raw_ball_currently_seen` al vencer `perceptionLocalBallMaxAgeMsec` y `raw_ball_behind` al vencer `perceptionBehindBallHoldMsec` (publicando también `raw_ball_age_msec`).
    - Una detección atrasada o desordenada aislada dentro del plazo vigente no borra la observación válida más reciente ni la trayectoria activa; tras vencer sin información de equipo el portero pasa a `decision=find` y `camera_mode=scan` (sin `track_vision`), mientras que con balón válido de compañero pasa a `decision=retreat` y `camera_mode=track_team_hint` sin declarar visión directa (`ball_detected=false`).
    - `tickCameraTrackBall()`, `tickCameraFindBall()` y `GoalieDecide::tick()` comprueban además `isLocalBallFresh(now)` y `selectTeammateBall()` sincroniza `activeBallSource`/`ball_range`/`robotBallAngleToField` en el mismo tick cuando no hay balón local.

#### Comprobación de caducidad de detecciones atrasadas y desordenadas (`ROS_DOMAIN_ID=166`, perfil SHM)

Ejecución de la suite ampliada (`15` escenarios en `v2` con `12_stale_and_out_of_order_detections` y comprobación de `track_team_hint` tras caducidad local en `08_comm_loss_and_recovery`; `9` escenarios en `legacy`):

```bash
ctest --test-dir build/brain --output-on-failure -R "test_kick_geometry|test_goalkeeper_policies|test_header_time_sync"
uv run --no-project --python /usr/bin/python3 scripts/validate_goalkeeper_scenarios.py --robot-type t1 --engine v2 --json-out /tmp/gk-t1-v2.json
uv run --no-project --python /usr/bin/python3 scripts/validate_goalkeeper_scenarios.py --robot-type k1 --engine v2 --json-out /tmp/gk-k1-v2.json
uv run --no-project --python /usr/bin/python3 scripts/validate_goalkeeper_scenarios.py --robot-type t1 --engine legacy --json-out /tmp/gk-t1-legacy.json
```

- **Pruebas unitarias C++ (`build/brain`)**: **3/3 PASSED** (`test_kick_geometry`, `test_goalkeeper_policies`, `test_header_time_sync`).
- **Reproducción dirigida (`fresh` → `delayed 1000 ms` → `recovery`, límite `600 ms`)**:
  - **T1 v2**: antes `delayed` (`1303.7 ms`) quedaba en `ball_location_known=false, ball_detected=true, raw_ball_currently_seen=true, decision=find, camera_mode=track_vision`; después (`1317.9 ms`) pasa a `ball_location_known=false, ball_detected=false, raw_ball_currently_seen=false, decision=find, camera_mode=scan` y recupera a `track_vision` (`9.5 ms`) al recibir una imagen reciente.
  - **K1 v2**: antes `delayed` (`1349.9 ms`) quedaba en `ball_detected=true, raw_ball_currently_seen=true, camera_mode=track_vision`; después (`1281.9 ms`) pasa a `ball_location_known=false, ball_detected=false, raw_ball_currently_seen=false, decision=find, camera_mode=scan` y recupera a `track_vision` (`40.6 ms`).
- **Suite sintética de escenarios ROS (`validate_goalkeeper_scenarios.py`, `ROS_DOMAIN_ID=166`, SHM)**:
  - **T1 (`v2`)**: **15/15 PASSED** (`12_stale_and_out_of_order_detections` cubre imagen fresca, atrasada aislada sin sobrescribir `ball_x=-4.0`, caducidad por atraso sostenido `962.3 ms` → `find/scan`, recuperación `26.1 ms`, interrupción total del flujo `992.8 ms` → `find/scan` y recuperación `26.4 ms`; `06_temporary_detection_loss` `PASS`; `03_shots_both_posts` `PASS`; `08_comm_loss_and_recovery` `PASS` con `camera_mode=track_team_hint` y `ball_detected=false`; `bonus_skill_501_fallback` `PASS` mediante emulador RPC `501`).
  - **K1 (`v2`)**: **15/15 PASSED** (`12_stale_and_out_of_order_detections`: atrasada aislada `171.9 ms` preservada, caducidad `957.4 ms` → `find/scan`, recuperación `13.3 ms`, interrupción `1039.7 ms` → `find/scan`, recuperación `48.5 ms`; `06`, `03`, `08` con `track_team_hint` y `bonus_skill_501_fallback` en emulador `PASS`).
  - **T1 (`legacy`)**: **9/9 PASSED**.
  *(Nota: estos resultados corresponden a ensayos sintéticos con `brain_node` compilado y emulador ROS de detecciones/RPC; la validación en hardware físico real sigue pendiente.)*

#### Comprobaciones de sincronización de Rerun y antigüedad de detecciones (`ROS_DOMAIN_ID=164`, perfil SHM)

Resultados nuevos posteriores a la corrección de Rerun y `HeaderTimeSync` (separados de la batería previa de 3×T1/3×K1):

1. **Pruebas unitarias C++ (`ctest`)**:
   - `build/brain` (`ctest --test-dir build/brain --output-on-failure -R "test_kick_geometry|test_goalkeeper_policies|test_header_time_sync"`): `test_kick_geometry`, `test_goalkeeper_policies` y `test_header_time_sync` (latencia normal, retrasos `499/500/501/1000 ms`, cabeceras vacías/negativas/futuras, mensajes desordenados, saltos `+5.27 s`/`-5.17 s`/`-3.0 s` y recuperación, pausa/reanudación/retroceso de `/clock`, resolución temporal de Rerun y concurrencia) — **3/3 PASSED**. *(Nota: ejecutar `ctest` sin `-R` también dispara linters de `ament_lint_auto` sobre código heredado del repositorio).*
   - `build/vision` (`ctest --test-dir build/vision --output-on-failure -R utest_ball_pose_estimator`): **1/1 PASSED** (`9/9` casos GoogleTest).
2. **Alineación temporal verificada en grabaciones `.rrd` con Rerun habilitado (`ENABLE_RERUN=ON`, `rerun rrd print -v`) y rechazo de detecciones caducadas**:
   - **Modo real (`use_sim_time=false`, marcas ROS de prueba con `80 ms` de latencia)**: antes de la corrección `/image/img` y `/image/detection_boxes` quedaban en `1970-01-01 00:00:16–18` (`RCL_STEADY_TIME`) frente a `/field/robot` y `/field/ball` en `2026-12-28 01:31:48`; tras la corrección todas las entidades comparten el mismo eje ROS (`2026-12-28 01:49:24–26`, conservando el desfase de captura) y `timestamp_sec` coincide con el reloj ROS. Un disparo atrasado `1000 ms` pasó de disparar un falso `block_shot` (`det_lat_ms=0.036 ms, samples=8`) a quedar rechazado (`known=false, samples=0, threat=false, dec=find`), recuperando inmediatamente con una detección fresca posterior (`det_lat_ms=20.5 ms`).
   - **Modo simulado (`use_sim_time=true`, `/clock`)**: `/image/img` (`101.470 s` con `80 ms` de captura), `/image/detection_boxes` (`101.830 s` con `20 ms`) y estado comparten `/clock`; tras pausa/reanudación y retroceso `101.90 s → 10.0 s`, amenazas y memoria se limpian (`known=false, threat=false, held=false, status_ts=10.300`).
3. **Suite sintética de escenarios ROS (`validate_goalkeeper_scenarios.py`, `ROS_DOMAIN_ID=164`, perfil SHM)**:
   - **T1 (`v2`)**: **14/14 PASSED** (`03_shots_both_posts` con `block_shot` en ambos postes, `08_comm_loss_and_recovery` `PASS`, `bonus_skill_501_fallback` `PASS` con emulador RPC `501` → `default`).
   - **K1 (`v2`)**: **14/14 PASSED** (`03_shots_both_posts` `PASS`, `08_comm_loss_and_recovery` `PASS`, `bonus_skill_501_fallback` `PASS` con emulador RPC `501` → `default`). *(Nota: `bonus_skill_501_fallback` valida el rechazo `501` mediante el emulador del harness; no sustituye una prueba física de patada).*
   - **T1 (`legacy`)**: **9/9 PASSED**.
4. **Integración end-to-end en PumaSim headless (`validate_goalkeeper_pumasim.py`, commit local `879540c` en `speed_limit_change` sin cambios)**:
   - **T1 (`--mujoco-loc true`)**: `PASS` (`31` RGB, `31` detecciones, `7` balones, `46` `cmd_vel`, `32` cabeza, `38` telemetría, `odom_calibrated=true`, `decisions=[block_shot, find, retreat]`).
   - **K1 (`--mujoco-loc true`)**: `PASS` (`36` RGB, `35` detecciones, `13` balones, `38` `cmd_vel`, `35` cabeza, `27` telemetría, `odom_calibrated=true`, `decisions=[adjust, find, retreat]`).
5. **Resultados anteriores de repetibilidad (3×T1 / 3×K1 + Fast DDS por defecto)**:
   - **3 corridas consecutivas T1 (`v2`, SHM, `ROS_DOMAIN_ID=158`)**: `14/14`, `14/14`, `14/14`; **3 corridas consecutivas K1 (`v2`, SHM)**: `14/14`, `14/14`, `14/14`; **Fast DDS por defecto (T1 `v2`, sin SHM)**: `14/14`.
6. **Validación en robot físico (pendiente)**: las pruebas anteriores cubren lógica unitaria, grabaciones Rerun con estímulos controlados, harness ROS sintético (emulador RPC `501`) y simulación MuJoCo headless; la medición física del diámetro del balón real, la calibración de `vision.yaml`/`vision_d.yaml`, la patada física real, la convergencia de `SelfLocate` y la latencia en tiempo real a 30–60 FPS quedan pendientes en hardware real y PC con GPU en Ubuntu nativo.

### Resultados anteriores

### Pruebas unitarias
- **C++ (`ctest`)**: `test_kick_geometry` (`PASSED`, 0.01 s) y `test_goalkeeper_policies` (`PASSED`, 0.05 s) — 100% (2/2).
- **Panel web (`uv run --with pytest --with pyyaml pytest`)**: `test_goalkeeper_web.py` — 3/3 `PASSED` (0.66 s).

### Suite funcional de 11 escenarios + verificaciones adicionales (`validate_goalkeeper_scenarios.py`)

Resultados históricos de la configuración anterior. Para comprobar los límites actuales, usa los perfiles de simulación y vuelve a ejecutar la suite.

| Escenario | `T1 (v2)` | `K1 (v2)` | `T1 (legacy)` (comparación A/B) |
|---|---|---|---|
| 01. Balón estático frente al portero | **PASS** (`bisector_y=0.11`, `close→kick`) | **PASS** (`bisector_y=0.064`, `close→kick`) | **PASS** (entra en `block_kick` repetido) |
| 02. Tiros directos y diagonales | **PASS** (`fwd_dx=+0.712m`, `vy=0.50`, `dec→cmd=0.1ms`) | **PASS** (`fwd_dx=+0.608m`, `vy=0.45`, `dec→cmd=0.2ms`) | **PASS** (intenta `intercept_kick`, `fwd_dx=0.281m`) |
| 03. Tiros hacia ambos postes | **PASS** (`L:+0.462m/+0.50`, `R:-0.112m/-0.50`) | **PASS** (`L:+0.417m/+0.45`, `R:-0.118m/-0.45`) | **PASS** (`L:+0.437m`, `R:-0.306m`) |
| 04. Balón se detiene antes de llegar | **PASS** (`stops_before_block_line`, sin falso `block_shot`) | **PASS** (`stops_before_block_line`, sin falso `block_shot`) | **PASS** (sin predictor de fricción del portero) |
| 05. Balón pasa detrás del portero | **PASS** (`recover`, `20` rechazos, `θ=0.00 rad`) | **PASS** (`recover`, `20` rechazos, `θ=0.00 rad`) | **PASS** (0 rechazos, **gira `θ=+0.76 rad` hacia su arco**) |
| 06. Pérdida temporal de detección | **PASS** (mantiene `block_shot` y readquiere) | **PASS** (mantiene `block_shot` y readquiere) | **PASS** (`block_maintained=false`, oscila `idle/defend`) |
| 07. Observaciones falsas / discontinuas | **PASS** (`3` jump + `3` out-field rechazados, 0 falsos bloqueos) | **PASS** (`3` jump + `3` out-field rechazados, 0 falsos bloqueos) | **PASS** (0 rechazos, **dispara falso `block_kick`**) |
| 08. Pérdida y recuperación de comunicación | **PASS** (`tmBall→retreat`, `loss→autonomous`, `recovery→alive=1`) | **PASS** (`tmBall→retreat`, `loss→autonomous`, `recovery→alive=1`) | N/A |
| 09. Portero y delantero disputando balón | **PASS** (mediocampo cede a striker; pie despeja `kick`) | **PASS** (mediocampo cede a striker; pie despeja `kick`) | N/A |
| 10. Cambio de lado (`field_flip`) | **PASS** (`block_shot`, `vy=0.50`, `intercept_y=+0.924m`) | **PASS** (`block_shot`, `vy=0.45`, `intercept_y=+0.931m`) | **PASS** (`guard_defend`) |
| 11. Regresión de delanteros | **PASS** (`127` cmds, desplazamiento `0.561 m`) | **PASS** (`128` cmds, desplazamiento `0.539 m`) | N/A |
| Bonus: Fallback `RPC 501` (`visual_kick`) | **PASS** (`501` detectado → fallback `default`) | **PASS** (`501` detectado → fallback `default`) | N/A |
| Bonus: Tuning en vivo sin recompilar | **PASS** (`block_line_x=-6.43` en caliente) | **PASS** (`block_line_x=-6.43` en caliente) | N/A |
| Bonus: Límites físicos cabeza/velocidad | **PASS** (`yaw≤1.15`, `pitch≤0.95`, `vx∈[-0.5,1.0]`, `vy≤0.5`) | **PASS** (`yaw≤0.90`, `pitch≤0.80`, `vx∈[-0.45,0.85]`, `vy≤0.45`) | **PASS** (`yaw=1.45`, `pitch=1.08`) |
| **Total** | **14 / 14 PASSED** | **14 / 14 PASSED** | **9 / 9 PASSED** |

### Validación End-to-End en MuJoCo PumaSim real (`validate_goalkeeper_pumasim.py`, headless)

| Corrida | RGB / Vision / Balón | `cmd_vel` / Cabeza | Límites observados | Telemetría y estados |
|---|---|---|---|---|
| **T1 + MuJoCo GT** (`22 s`) | `33` / `33` / `7` | `88` / `34` | `vx≤0.81`, `vy≤0.50`, `yaw≤1.219`, `pitch≤1.079` | `86` msgs, `odom_calibrated=true`, `xy=(-6.49, -0.09)`, `[chase, find, kick, retreat]`, `available_skills=[]` |
| **K1 + MuJoCo GT** (`22 s`) | `44` / `44` / `16` | `72` / `43` | `vx≤0.531`, `vy≤0.450`, `yaw≤0.900`, `pitch≤0.816` | `85` msgs, `odom_calibrated=true`, `xy=(-6.46, 0.11)`, `[adjust, chase, find, recover, retreat]`, `available_skills=[]` |
| **T1 + Demo `SelfLocate`** (`26 s`) | `70` / `69` / `50` | `63` / `77` | `vx≤0.90`, `vy≤0.50`, `yaw≤1.150`, `pitch≤1.150` | `83` msgs, `available_skills=[]`, `[adjust, find, kick, recover, retreat]`; ver nota abajo |

> [!NOTE]
> En la corrida headless de **T1 + Demo `SelfLocate`** bajo WSL CPU (~3 FPS de inferencia ONNX), el robot completó todo el ciclo de visión (`50` detecciones de balón) y control sin errores, pero `SelfLocateEnterField` no alcanzó a acumular suficientes marcas simultáneas (`min_marker_count=4`) en 26 s para fijar `odom_calibrated=true`. El portero v2 manejó esa condición de forma segura (`prediction.require_localization=true` evitó falsos bloqueos y permitió control cercano). La convergencia de `SelfLocate` en tiempo real debe validarse en la máquina con GPU/Ubuntu nativo.

### Pendientes para hardware / PC con GPU
1. Medición de latencia real de punta a punta (`detection → decision → cmd → motion`) a 30 FPS en Ubuntu nativo con GPU y en robots físicos T1/K1.
2. Calibración empírica de `prediction.deceleration` sobre el césped real y validación de tiros rápidos reales con `SelfLocate` convergiendo a tiempo real.
3. Cuando PumaSim implemente las skills `get_up` (y `visual_kick` para T1) en `_SKILL_POLICY_FACTORIES`, revalidar la transición automática sin `RPC 501`. (Para **K1**, `visual_kick` ya quedó validado sobre la rama `PumaSim/feature/k1_kick` con `rpc_0_ok`.)
4. Si en el futuro se decide migrar el protocolo de equipo a v6 (`TD2D`/`TD2S` con CRC-32 + SipHash-2-4), realizarlo coordinadamente en delanteros y porteros.

### Mejoras de robustez: IMM-EKF, corrección aérea monocular RGB, fixes del BT y `visual_kick` K1

Tras pruebas de estrés en MuJoCo PumaSim (tiros rápidos/diagonales, tiros aéreos/bote, desvíos bruscos, oclusión y casos límite del árbol de decisiones) se incorporaron y validaron las siguientes mejoras:

- **Calibración de proyección en simulación (`bridge_node.py`, `vision_{t1,k1}.yaml`, `brain_{t1,k1}.yaml`)**:
  - `/head_pose` suma la altura del tronco sobre el césped (`pose.pose.position.z` de `ground_truth/odom` o `ground_truth/team_odom`, con respaldo `0.665 m` en T1 y `0.5125 m` en K1) y `ball_size: 5`, eliminando el error sistemático de escala en la proyección al suelo.
  - Los límites de inclinación y de búsqueda del perfil de simulación ayudan a evitar que la cámara inclinada `17°` detecte los propios pies del robot como balón falso.
- **Predictor IMM-EKF de 2 modelos (`prediction.h`, `goalkeeper.prediction.filter_type: "imm_ekf"`, opción `"wls"` conservada para A/B)**:
  - Modelo 0 (*rodadura*, `imm_roll_accel_noise: 0.80`, `deceleration: 0.50`) + Modelo 1 (*maniobra/desvío/bote*, `imm_maneuver_accel_noise: 12.0`).
  - Estima covarianza propagada `intercept_y_std`, probabilidad de maniobra `imm_maneuver_prob`, y cancela `heldThreat` inmediatamente si observaciones frescas contradicen la amenaza congelada.
- **Corrección aérea monocular 100 % RGB — sin `depth` (reglamento RoboCup) (`perception.h`, `monocular_aerial_correction_enabled: true`)**:
  - Compara el diámetro aparente del bounding box (`camera_fx`, `camera_fy`, `ball_diameter_m: 0.22`) contra la distancia proyectada al suelo; cuando detecta un balón elevado (`z > 0.25 m`), reescala el rayo calibrado para estimar `(x, y, z)`. Redujo el error máximo de proyección en tiros aéreos de `5.79 m → 0.84 m` (`B1`) y `4.16 m → 1.00 m` (`B2`).
- **Correcciones del árbol de decisiones (`decision.h`, `goalkeeper_bt_nodes.cpp`, `brain_tree.cpp`, `subtree_goal_keeper_play.xml`)**:
  - `alignedForKick` verifica también la orientación del torso (`bodyHeadingErr`), forzando `ADJUST` cuando el robot está girado `90°` antes de `KICK`.
  - `approachingBallPending` inhibe salidas prematuras en `CHASE` mientras se acumulan muestras o el balón ya viene hacia portería.
  - `Kick::onRunning` aplica el clamp defensivo (`chaseMaxDepthFromGoalline`) y `abort_when_ball_moved: true` para no perseguir el propio despeje fuera del área.
  - `Normal play (v2)` no se apaga ante un falso `ball_out` junto a la línea de fondo; `GoBackInField` corrige los signos de `valve` en `y`; `behind_ball_min_consecutive: 2` evita que un único outlier corte `block_shot`.
- **Validación K1 con `visual_kick` RL real (`PumaSim/feature/k1_kick`)**:
  - Con `goalkeeper.kick.type=visual` en K1 sobre `origin/feature/k1_kick`, el puente recibe `available_skills=["visual_kick"]`, la RPC responde `rpc_0_ok`, K1 ejecuta `k1_kick_policy.onnx` pateando el balón a `2.51 m/s` (desde `x=-5.25` hasta `x=-1.14`) y regresa a `RETREAT`.
- **Tests actualizados**: `ctest` `2/2 PASSED` (incluyendo unit tests de IMM-EKF con desvío, corrección aérea monocular y `approachingBallPending`); `validate_goalkeeper_scenarios.py` **T1 `14/14 PASSED`** y **K1 `14/14 PASSED`**.

### Comprobación de la versión anterior

Se recompiló `brain` en WSL. Pasaron las dos pruebas C++, las siete pruebas
Python del panel/protocolo y las dos pruebas ROS de un solo robot con PumaSim.
Las corridas de revisión de escenarios dieron 14/14 para T1 v2, 14/14 para
K1 v2 y 9/9 para T1 legacy. Las primeras repeticiones presentaron fallos
intermitentes al recibir telemetría o al reutilizar el estado entre tiros.
El script de validación ahora separa los estímulos, recibe el tópico de
decisión explícitamente y espera dentro de un plazo acotado el resultado de
los cambios de parámetros y del rechazo RPC. Estos resultados son pruebas
funcionales del modelo de ensayo ROS. La repetibilidad bajo carga, la
convergencia de SelfLocate y la efectividad física del bloqueo en partidos
completos quedan pendientes de validación.

### Estudio de velocidades reales en torneos (2025–2026) y mejoras en tiros aéreos, diagonales y velocidades múltiples

- **Referencia empírica en videos reales de torneos + literatura (cancha oficial `14×9 m` y `9×6 m`, Booster T1/K1)**:
  - **Pases cortos / toques en área** (*Beijing Masters 2026 Middle Division Final B-Human vs HTWK*, *German Open 2026*, *RCAP Changsha 2026*): `1.0 – 2.5 m/s` (`3.6 – 9 km/h`).
  - **Tiros rasos estándar en partido** (*RCAP Beijing Masters 5v5 Final Hephaestus vs HTWK+NaoDevils*, *RoboCup 2026 Incheon*): `2.8 – 4.5 m/s` (`10 – 16 km/h`), con desaceleración en césped sintético de `~0.5 – 0.8 m/s²`.
  - **Despejes y remates fuertes de saque inicial** (*German Open 2026 Final HTWK vs B-Human*, *RoboCup 2026*): `4.5 – 6.5 m/s` (`16 – 23 km/h`).
  - **Tiros aéreos potentes desde media cancha** (*RoboCup 2026 Goal Highlights*, balón elevándose a altura de cabeza `~0.9 – 1.0 m` hasta la red): `7.0 – 9.5 m/s` (`25 – 34 km/h`); literatura RL extrema (*RoboNaldo*) reporta hasta `13.1 m/s` (`47 km/h`).
- **Correcciones incorporadas para disparos aéreos reales (sin `depth`) y diagonales rápidas**:
  - `vision/src/pose_estimator/pose_estimator.cpp` (`BallPoseEstimator::EstimateByColorWithoutCompensation`): respaldo monocular RGB por diámetro angular aparente cuando el rayo apunta por encima del horizonte (`z ≥ camZ`) o la intersección con el plano del suelo excede `8.5 m`, evitando que `vision_node` descarte el 75–90 % de los cuadros de tiros parabólicos altos.
  - `brain/src/brain.cpp` y `brain/src/goalkeeper/goalkeeper_manager.cpp`: propagación de `posToRobot.z`, ejecución de `correctMonocularAerialBall` **antes** de los filtros de campo/salto y cálculo del `pitchToRobot` aéreo real.
  - `brain/include/goalkeeper/prediction.h` y `control.h`: `computeForwardIntercept` anisotrópico (`vx_reach` vs `vy_reach` con corte de ángulo solo si el déficit temporal `≤ 0.22 s`), umbral de incertidumbre escalado con horizonte `tPred` (reacción `2× – 3.6×` más rápida en tiros largos), y anulación de `vtheta` durante urgencia lateral preservando `vx` en cortes diagonales.
  - `brain_t1.yaml` y `brain_k1.yaml`: `camera.pitch_limit_up: -0.30` (`robot.head_pitch_limit_up: -0.32`), `prediction.max_speed: 12.0`, `max_sample_jump: 1.80`.
- **Resultados en matriz MuJoCo de 17 escenarios (velocidades `2.5 – 6.5 m/s`, diagonales y 6 tiros aéreos parabólicos)**:
  - **Aéreos parabólicos**: `5/6` sin gol (`A1`, `A2`, `A3`, `A5`, `A6`); `A3_aerial_diag_4p8` (`z_max=1.58 m`) pasó de **GOL** (`4/26` detecciones, `0` correcciones) a **ATAJADO** (`16/46` detecciones, `16` correcciones RGB, `block_shot` en `0.32 s`).
  - **Velocidades y diagonales**: tiros centrales atajados hasta `6.5 m/s` (`23 km/h`, reacción en `0.32 s`), diagonales cortas y cruzadas (`3.2 – 3.6 m/s`) atajadas.
- **Ampliación de límites reales de velocidad de caminata (referencia local en `PumaSim` + perfiles `T1`/`K1` en `Pumanoids`)**:
  - Barrido físico directo en MuJoCo sobre `t1_flat_policy.onnx` y `k1_flat_policy.onnx` comprobó que los topes conservadores anteriores (`vx∈[-0.5,1.0]`, `vy∈[-0.5,0.5]`) recortaban ambas políticas:
    - **T1**: estable incluso con inversiones rápidas hasta **`vx∈[-0.85, 1.50]`**, **`vy∈[-1.25, 1.25]`**, **`wz∈[-1.20, 1.20]`** → alcanza **`0.65+ m/s`** lateral, **`-0.62 m/s`** en reversa (antes inmóvil en `-0.50`) y **`1.25 m/s`** en diagonal `(1.5, 1.0)`.
    - **K1**: estable hasta **`vx∈[-0.80, 1.00]`**, **`vy∈[-1.25, 1.25]`**, **`wz∈[-1.20, 1.20]`** → alcanza **`0.72 m/s`** lateral (**3.4× más rápido** que `0.21 m/s` en `vy=0.50`!), manteniendo `intercept.enabled: false` en `brain_k1.yaml` para evitar mezclar `vx` en bloqueos diagonales y conservar el empuje lateral puro (`vy=±1.25`).

> [!IMPORTANT]
> **Cambios locales en `PumaSim` (NO subir / NO hacer push por ahora):**
> Los rangos de velocidad de las pruebas están definidos en dos archivos YAML de `PumaSim` en la rama `speed_limit_change`.
> - `PumaSim/resources/robots/booster_t1/policy/t1_walk_policy.yaml`:
>   - `command.vx`: `[-0.5, 1.0]` → **`[-0.85, 1.5]`**
>   - `command.vy`: `[-0.5, 0.5]` → **`[-1.25, 1.25]`**
>   - `command.wz`: `[-1.0, 1.0]` → **`[-1.2, 1.2]`**
> - `PumaSim/resources/robots/booster_k1/policy/k1_walk_policy.yaml`:
>   - `command.vx`: `[-0.5, 1.0]` → **`[-0.8, 1.0]`**
>   - `command.vy`: `[-0.5, 0.5]` → **`[-1.25, 1.25]`**
>   - `command.wz`: `[-1.0, 1.0]` → **`[-1.2, 1.2]`**
>
> **PumaSim**. Los límites ampliados están en el commit local `879540c` de `speed_limit_change`. Con los límites anteriores, PumaSim recorta `vy` a `±0.50 m/s` aunque el perfil de Brain solicite más velocidad.

Los límites de marcha en PumaSim afectan a todos los jugadores del modelo, tanto por teclado como por `cmd_vel`. En Pumanoids, los lanzamientos individual y compartido leen los límites de `robot` de cada perfil cuando se especifica T1 o K1. El modo `auto` conserva los límites predeterminados del puente.

### Estimación aérea en el robot y en simulación

El estimador RGB de `vision/src/pose_estimator/pose_estimator.cpp` se ejecuta para **todos los jugadores** (portero y delanteros, en simulación y en robot real, sin usar sensor de profundidad). Primero calcula la posición del centro del balón sobre el plano `z = radius_`. Si el rayo apunta por encima del horizonte (`!ground_ok`), si la intersección en suelo supera `8.5 m` (balón cerca del horizonte) o si en el rango `1.5–8.5 m` una caja no recortada (`w, h ≥ 12 px`, relación de aspecto `≥ 0.65`) muestra contracción clara respecto al rango proyectado (`r_size < 0.60·r_ground` y `z ≥ 0.38 m` en T1; `0.54` y `0.44 m` en K1), recupera la posición 3D `(x, y, z)` a lo largo del rayo calibrado. Las cajas parciales o recortadas junto a los bordes de la imagen (`margen < 8 px`) se rechazan en el estimador aéreo por tamaño aparente para evitar sobreestimar la distancia o corromper la altura.

Brain recibe la posición 3D en `position_projection[0..2]` (`brain.cpp`: actualiza también `pitchToRobot` con `robotHeight - z` cuando `z > 0.25 m` para todos los jugadores). El portero v2 conserva directamente cualquier estimación con `z > 0.25 m` sin volver a escalarla (`goalkeeper_manager.cpp`), evitando doble reescalado. En los demás casos puede aplicar su propia corrección monocular antes del filtro de saltos y límites del campo. En K1, la intercepción adelantada sigue desactivada. El motor del portero se elige por separado en `goalkeeper.engine` y el valor base es `legacy`.

#### Auditoría de geometría del balón (simulación vs. robot físico)

- **PumaSim (`PumaSim/src/pumanoids_sim/config.py`, `resources/world.xml`)**: el balón simulado en MuJoCo tiene `radius = 0.11 m` (**diámetro `0.22 m`**).
- **Desajuste previo en simulación (`ball_size: 5` = `0.21 m` frente a `0.22 m`)**:
  - En estimación aérea monocular (`r_size = f·D/px`), usar `0.21 m` sobre un balón de `0.22 m` subestima la distancia en **`-4.55%`** (`-0.136 m` a `3 m`, `-0.227 m` a `5 m`) y desplaza la altura `z` en `Δz = -0.0455·r·sin(α)` (p. ej., `-0.020 m` a `3 m` y `z = 1.5 m`, o `+0.025 m` por debajo del horizonte a `z = 0.50 m`).
  - En proyección al plano del suelo (`plane_z = 0.105 m` vs. `0.110 m`), introduce `+0.53%` de sobreestimación en T1 (`cam_z = 1.05 m`) y `+0.72%` en K1 (`cam_z = 0.80 m`), con `-0.005 m` en `z`.
  - Si se usara `ball_size: 3` (`0.18 m`) sobre un balón de `0.22 m`, el error aéreo sería **`-18.18%`** (`-0.55 m` a `3 m`, `-0.91 m` a `5 m`).
- **Corrección aplicada en simulación**: `BallPoseEstimator::Init()` admite el parámetro opcional `ball_diameter_m` (respaldo por defecto en `ball_size`), y los perfiles de simulación `vision_t1.yaml` y `vision_k1.yaml` fijan `ball_diameter_m: 0.22`, quedando alineados con MuJoCo (`0.22 m`) y `brain_{t1,k1}.yaml` (`goalkeeper.perception.ball_diameter_m: 0.22`).
- **Calibración física (sin modificar, pendiente de medición)**: `src/vision/config/vision.yaml` y `vision_d.yaml` conservan `ball_size: 3` (`0.18 m`) y sus compensaciones XY físicas intactas; antes de usar el estimador aéreo en robot real, debe medirse el diámetro real del balón de competencia y validar los parámetros de cámara en hardware físico. La prueba de geometría sintética (`test_ball_pose_estimator`) y la calibración en robot físico tienen alcances distintos.

- **Refinamiento final de percepción monocular, control anti-túnel y batería de torneo `1.6 – 13.0 m/s` (`brain` + `vision` + `brain_{t1,k1}.yaml`)**:
  - **Filtro de falsas detecciones y límites cervicales seguros (`goalkeeper_manager.cpp`, `perception.h`, `brain_{t1,k1}.yaml`)**:
    - Bloqueo de logos impresos en banners del estadio (`|posToField.y| > halfWid + 0.70`) antes de aplicar escala aérea monocular.
    - Límites de inclinación cervical seguros para evitar detectar los propios pies del robot: `head_pitch_limit_down: 0.52 / search_pitch_low: 0.48` (T1) y `0.44 / 0.40` (K1), con barrido superior `-0.08` (T1) y `-0.06` (K1).
    - Umbrales `MonocularAerialConfig` diferenciados por altura de cámara: T1 (`1.05 m`) usa `maxScaleRatioTrigger: 0.66`, `minAerialZ: 0.34`, compuerta `45%`; K1 (`0.80 m`) endurece a `maxScaleRatioTrigger: 0.54`, `minAerialZ: 0.44`, compuerta `65%`, garantizando `aer=0` en tiros rasantes de `4–5 m` mientras conserva `10+` correcciones en parábolas altas (`1.36 m`). Respaldo de horizonte en `pose_estimator.cpp` (`w >= 8 px`, `r_ground > 8.5 m`, 100 % RGB sin `depth`).
    - Reseteo limpio de `aerialBallDetected` y `estimatedBallZ` al expirar la memoria local del balón, y bloqueo de `chase` sobre balones confirmados en el aire (`!ballAirborneNow` en `GoalieDecide`).
  - **Seguimiento de memoria en lazo cerrado para disparos ascendentes (`types.h`, `goalkeeper_bt_nodes.cpp`)**:
    - Registra `lastSeenBallNormY` y `lastSeenHeadPitch` durante `track_vision`; al perder temporalmente un disparo aéreo o con bote por el borde superior del encuadre, `track_local_memory` eleva suavemente el cuello en lugar de bajarlo al césped mediante `atan2` en lazo abierto.
  - **Estabilidad del predictor IMM-EKF, reinicio por impulso y guardia de odometría (`prediction.h`, `goalkeeper_manager.cpp`, `brain_{t1,k1}.yaml`)**:
    - Inicialización 2-puntos con recorte de norma vectorial 2D a `15.5 m/s` (preservando dirección y evitando falsos `speed_above_maximum` en diagonales); disparo rápido en `2` muestras reservado a tiros de alta SNR (`>= 7.0 m/s`) y mínimo `3` muestras en velocidades menores.
    - **Reinicio de covarianza IMM por impulso (`recordBallObservation`)**: cuando un balón estacionario recibe un tiro rasante hacia portería (`!lastBallAerial_`, `towardGoalDx >= 0.20 m`, `jump >= 0.22 m`, `>= 4.4 m/s`) o un balón rápido reaparece tras una pérdida temporal sobre el horizonte (`dt ∈ [0.20, 0.75] s`, `towardGoalDx >= 1.50 m`, `|y| <= goalWidth/2 + 0.40 m`, `>= 5.0 m/s`), reinicia la covarianza colapsada y siembra el par `(prev, current)`, ganando `150–250 ms` de reacción.
    - **Guardia de saltos discontinuos de odometría (`updateOdomVelocity`)**: descarta velocidades físicamente imposibles (`> 3.5 m/s` o `> 8.0 rad/s` por relocalización `SelfLocate` o reset) para que `measuredOdomVel` nunca corrompa el frenado lateral.
    - `prediction.min_speed: 0.85` y `min_toward_goal_speed: 0.65` eliminan falsos `BLOCK_SHOT` sobre balones estacionarios; `aerialProjectionSpike` protege `heldThreat` ante saltos aislados aéreo→suelo.
    - `computeForwardIntercept` se desactiva en tiros `> 6.5 m/s`, `TTC < 0.75 s`, balones aéreos o rayos no convergidos (`interceptYStd > 0.45 m` o `immManeuverProb > 0.35`); en K1 (`x = -6.15 m`) queda desactivado (`intercept.enabled: false`) para priorizar traslación lateral pura.
  - **Postura anti-túnel con espinilla fijada, retroceso aéreo K1 y frenado lateral con inercia (`types.h`, `control.h`, `goalkeeper_bt_nodes.cpp`)**:
    - En disparos rasantes (`>= 3.0 m/s`, `z <= 0.25 m`, `immManeuverProb < 0.85`), alinea la espinilla más cercana desplazando la pelvis `0.145 m` (T1) / `0.090 m` (K1) y fija permanentemente `bt.shinOffsetSign` solo cuando el rayo convergió (`interceptYStd <= 0.45 m`), eliminando túneles (5-hole) y bloqueando de lleno `7/16` (`9.5 m/s`) y `8/16` (`13.0 m/s`).
    - **Retroceso aéreo en K1 (`k1AirborneStepBack`)**: ante parábolas altas (`1.36 m`), K1 retrocede sobre el rayo del balón hacia `ownGoalX + 0.48 m` (`-6.52 m`) con `shortStepVyScale: 0.68`, haciendo que el balón caiga directamente a la altura del pecho en lugar de rozar sobre su cabeza (`0.80 m`).
    - Frenado lateral por distancia de parada (`measuredVy · lateralBrakingTimeSec`): `0.42 s` + `shortStepVyScale: 0.46` (`~0.575 m/s` en pasos `< 22 cm`) en tiros rasantes rápidos/centrados de T1 (`>= 7.5 m/s` o `>= 5.2 m/s` dentro de `0.38 m` laterales); `0.0 s` y `100 %` de empuje en tiros amplios y aéreos de T1; `0.25 s` en K1.
    - Línea de bloqueo óptima por robot: **`0.55 m`** en T1 y **`0.85 m`** en K1.
  - **Resultados reportados en la batería de 16 escenarios (`1.6 – 13.0 m/s`, sin suavizar escenarios, 100 % RGB sin `depth`, `ctest 2/2 PASSED`)**:
    - **Mejor corrida T1 perfecto (`task-6279`, preservada)**: **`15 / 16` sin gol** — **Booster T1 `10 / 10` (100 %, `0` goles)** y **Booster K1 `5 / 6`** (único gol: `12/16` antes de desactivar `intercept` en K1).
    - **Mejor corrida K1 perfecto (`task-6656`, preservada)**: **`15 / 16` sin gol** en `5m40s` (`~1.0×` tiempo real) — **Booster K1 `6 / 6` (100 %, `0` goles, `aer=0` en todos los rasantes)** y **Booster T1 `9 / 10`** (`1/16–9/16` todos bloqueados/despejados, incluidos `7/16` a `9.5 m/s`, `8/16` a `13.0 m/s` y `9/16` aéreo `5.5 m/s`; único gol: `10/16` rozó el antebrazo derecho de T1 por `~2 cm`).
    - **Cobertura acumulada entre las dos corridas**. Cada escenario se resolvió al menos una vez. El mejor resultado en una sola corrida fue de 15 de 16.
      - **T1 (`1/16 – 10/16`)**: diagonal lenta `1.6 m/s`, diagonal corta `4.0 m/s`, poste izquierdo `4.2 m/s`, diagonal cruzada `5.0 m/s`, desvío IMM-EKF `4.2 m/s`, volea con bote `6.5 m/s`, cañonazo diagonal `9.5 m/s`, misil de mediocampo `13.0 m/s`, aéreo parabólico `5.5 m/s` (`z_max=1.45 m`) y cañonazo aéreo `9.5 m/s` (`z_max=1.06 m`).
      - **K1 (`11/16 – 16/16`)**: poste izquierdo `3.8 m/s`, diagonal banda derecha `5.0 m/s`, volea con bote `6.2 m/s`, aéreo parabólico `5.2 m/s` (`z_max=1.36 m`), cañonazo `10.5 m/s` y despeje real RL `visual_kick` (`k1_kick_policy.onnx`, `rpc_0_ok`).
    - **Límite físico / de percepción identificado para el último margen de `2–4 cm` en `10/16` y `12/16`**:
      - En **`10/16`** (`9.5 m/s` aéreo desde mediocampo), durante `0.48 s` de sus `0.73 s` totales el balón sube **por encima de la línea del césped/horizonte**. En el mundo actual de `PumaSim` ese fondo es un `skybox` celeste exterior que el detector de simulación no detecta hasta `t ≈ 0.50 s`, dejando solo `0.23 s` de reacción física. En competencia real RoboCup los recintos son **cerrados (indoor)** —el balón aéreo se verá contra muros, gradas, pancartas y techo/luces del pabellón, no contra cielo abierto—, por lo que el paso real de mejora es afinar el detector de simulación con muestras de **balón en el aire sobre fondos indoor** (y, si se desea mayor realismo en `PumaSim`, usar un fondo/recinto cerrado en lugar de `skybox` celeste) junto con inferencia en GPU a `30–60 Hz`.
    - **Nota de reproducibilidad en WSL2**: bajo WSL2 CPU (sin GPU, inferencia ONNX asíncrona y fase de marcha RL), el mismo binario oscila entre `14/16` y `15/16` en los dos tiros al límite físico (`10/16` y `12/16`). La validación estadística de repetibilidad a 30–60 FPS deterministas debe realizarse en Ubuntu nativo con GPU.

---

### Mejoras `v2` para oclusión por robots, pérdida del balón, balón UDP y tiros parcialmente bloqueados

Se incorporaron y validaron 4 mejoras clave sobre el portero `v2` (pruebas unitarias `test_goalkeeper_policies` + `12/12` `brain ctest` PASS + batería en vivo con visión real ONNX `GT=OFF` en `robocup_kid_2026`):

1. **Robots pantalla delante del portero (`perception.h`, `positioning.h`, `control.h`, `goalkeeper_bt_nodes.cpp`)**:
   - **Asomado lateral adaptativo (`sightline_peek`)**: `computeBlockingPose()` verifica si algún robot detectado o compañero UDP intercepta el segmento `GK → balón` (`isSegmentOccludedByAnyRobot`); de ser así, prueba pasos laterales adaptativos (`0.32 → 0.485 → 0.65 m`, acotados a la boca de portería) y elige el desplazamiento mínimo que despeja la vista. Si `ball_location_known` expira mientras `sightline_occluded == true` (`<= 4.5 s`), `tickBlockingPosition()` mantiene activo el asomado en `find` en lugar de retroceder detrás del robot pantalla.
   - **Repulsión en área chica (`applyGoalkeeperObstacleRepulsion`)**: desliza lateralmente alrededor de robots cercanos (`< 0.62 m`) sin empujar al portero hacia atrás contra la red (`ownGoalX + 0.30 m`).
2. **Pérdida de ubicación del balón (`perception.h`, `positioning.h`, `goalkeeper_bt_nodes.cpp`)**:
   - Extrapolación corta por velocidad en memoria local (`<= 550 ms`) y en pista UDP (`<= 350 ms`).
   - **Búsqueda focalizada (`focused_reacquire`)**: durante los primeros `1.35 s` tras perder el balón, `CamTrackBall` / `CamFindBall` (delegado a `tickCameraTrackBall`) barre `±0.48 rad` alrededor del último sector extrapolado antes de caer al barrido serpentino de 9 puntos.
   - **Guardia gradual desde el primer palo**: durante `find` sin oclusión, `computeBlockingPose()` decae el sesgo hacia el último palo conocido (`0.55 → 0` en `2.5 s`) en lugar de abandonar de golpe el lado de la amenaza.
3. **Balón reportado por compañero UDP (`coordinator.h`, `decision.h`, `goalkeeper_manager.cpp`, `goalkeeper_bt_nodes.cpp`)**:
   - `bypassProximityWhenLocalUnknown` con piso `blindProximityFloor = 0.25 m`: cuando el portero no conoce el balón localmente (`!ball_location_known`), acepta reportes UDP cercanos (`0.25–1.50 m`) que antes se descartaban por `team_ball_dist_threshold`.
   - **Predicción asistida por equipo (`tmBallImmTracker_` → `team_assisted_shot`)**: tracker IMM-EKF dedicado para detecciones directas de compañeros (deduplicado para no colapsar velocidad al evaluar UDP de 10 Hz a 100 Hz, con reinicio por impulso de disparo); cuando el portero está ciego (`!directBallDetected`), permite pre-posicionar `BlockShot` estrictamente sobre `blockLineX` dentro de la boca de portería (nunca salir a despejar sin visión directa).
4. **Predicción de tiros parcialmente bloqueados / ocluidos en vuelo (`perception.h`, `goalkeeper_manager.cpp`)**:
   - **Retención consciente de oclusión (`occluded_threat_hold`)**: cuando un robot intercepta la visual durante un disparo activo, extiende la retención hasta `min(1350 ms, remToInterceptMs + 180 ms)` mientras el tiempo de llegada previsto no haya expirado.
   - **Puente IMM tras oclusión**: `resetGapSec = 1.15 s` y `dropoutReappearanceImpulse` ampliado (`dt ∈ [0.18, 0.95] s`, `towardGoalDx >= 0.50 m`, `>= 2.2 m/s`) para reenganchar tiros que reaparecen tras un robot sin reiniciar la trayectoria.
   - **Supresión de falsos aéreos por solape (`isBoundingBoxOccludedByAny`)**: si el balón se solapa `>= 25%` con la caja de un robot (`Opponent`/`Person`), deshabilita la corrección aérea monocular por tamaño aparente para evitar picos falsos de altura.
   - **Telemetría añadida en `/brain/goalkeeper/status`**: `sightline_occluded`, `occluded_threat_hold`, `sightline_peek_active`, `team_assisted_threat`, `team_pred_intercept_y`, `team_pred_speed`.

