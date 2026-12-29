# Guía Táctica: Balón Parado (HSL 2026), Pases Anti-Bucles y Path Planning

Esta guía documenta la arquitectura, reglas de reglamento, políticas tácticas, parámetros y pruebas reproducibles implementadas en `Pumanoids` (`demorobocup_ws`, rama `upgrade_demo_pumasim`) en concordancia con `PumaSim` (`restructuring_world`).

---

## 1. Arquitectura y flujo de datos

```mermaid
flowchart TD
    GC["GameController (HSL 2026)<br/>PLAY / THROW_IN / KICKOFF / FREE_KICK / CORNER / GOAL_KICK"] --> FK["freekick_policy.h<br/>Clasificación directo vs 2 toques"]
    Percep["Percepción + UDP V4<br/>(Cámara + tmStatus + Balón + Campo)"] --> Obs["Brain::planRobotPath()<br/>Mapa Unificado de Obstáculos"]
    Obs --> Planner["robot_path_planner_policy.h<br/>Visibility Graph + FieldBounds + Kinematics + Goal Projection"]
    FK --> Calc["CalcKickDir::tick()"]
    Obs --> Pass["open_play_pass_policy.h<br/>{SHOOT, PASS(j), DRIBBLE(side)}<br/>4 capas anti-bucle"]
    Pass --> Calc
    Obs --> Assist["assist_strategy_policy.h<br/>Desmarque activo + bolsillo de recepción"]
    Planner -- "pathLength -> updateCostToKick()" --> Lead["Asignación de Liderazgo (tmImLead)"]
    Calc --> Exec["StrikerDecide / Adjust / Kick escalado / Goalkeeper"]
```

---

## 2. Reglamento RoboCup HSL 2026: Balón Parado (`freekick_policy.h`)

| Reanudación (`realGameSubState`) | ¿Gol directo permitido? | Política implementada | Archivo / Función |
|---|---|---|---|
| **`THROW_IN`** (saque lateral) | **NO** (Ley 15) | Clasificado como `Type::Indirect` (plan de 2 toques con `receiverId` + veto `avoidDirectGoal`). Si no hay compañero vivo, usa `chooseSafeThrowInFallbackTarget`: nunca apunta hacia el arco y cerca de línea de fondo rival (`x > L/2 - 2.0`) obliga `c.x <= ball.x`. | `freekick_policy.h` (`classifySetPlay`, `chooseIndirectPassTarget`, `chooseSafeThrowInFallbackTarget`), `brain.cpp` (`updateFreeKickPlan`), `brain_tree.cpp` (`CalcKickDir::tick`) |
| **`INDIRECT_FREEKICK`** | **NO** (Ley 13) | Plan de 2 toques (`Preparing → Released → FirstTouchKicking → AwaitingSecondTouch → SecondTouchKicking → Complete`) con veto `avoidDirectGoal`. | `freekick_policy.h`, `brain.cpp` (`updateFreeKickPlan`) |
| **`KICKOFF`** (saque inicial) | **NO** (Ley 8) | Mientras `isKickingOff` y el balón esté dentro del círculo central (`r + 0.15 m`), `chooseKickoffRestartTarget` ejecuta pase corto al compañero más libre o empuje controlado fuera del círculo lejos del rival. Además, `gameControlCallback` limpia `isFreekickKickingOff` al salir de `PLAY`. | `freekick_policy.h` (`chooseKickoffRestartTarget`), `brain_tree.cpp` (`CalcKickDir::tick`), `brain.cpp` (`gameControlCallback`) |
| **`CORNER_KICK`** | **SÍ** (Ley 17) | Reemplaza el tiro ciego a `(0,0)` por `chooseCornerKickTarget`: busca delantero desmarcado primero (señalizando recepción por UDP); si no hay, elige zona despejada en el área rival lejos de defensas. | `freekick_policy.h` (`chooseCornerKickTarget`), `brain_tree.cpp` |
| **`GOAL_KICK` / salida portero** | **SÍ** (Ley 16) | `chooseGoalKickPassTarget` busca delantero abierto hacia adelante (`laneClearance >= 0.75 m`, `receiverClearance >= 0.75 m`, preferencia por bandas). Sin comunicación o en emergencia (`postBlockClearance` / `closeBall`), degrada autónomamente al despeje radial. | `freekick_policy.h` (`chooseGoalKickPassTarget`), `goalkeeper_bt_nodes.cpp`, `brain_tree.cpp` |
| **`DIRECT_FREEKICK` / `PENALTY_KICK`** | **SÍ** | `Type::Direct`, `isDirectShoot = true`. | `brain.cpp` |

---

## 3. Pase en Juego Abierto y Anti-Bucles (`open_play_pass_policy.h`)

### A. Cuándo dispara en solitario vs cuándo pasa vs cuándo regatea
1. **Disparo en solitario (`Action::Shoot`):**
   - Zona de definición despejada (`ballDistToGoal <= directShotClearRange * fieldScale`, `fieldScale = clamp(L/14, 0.65, 1.25)`), sin tiro bloqueado, sin ángulo cerrado y sin presión inmediata → **siempre dispara** (`close_clear_shot`).
2. **Pase (`Action::Pass`):** dispara bajo 5 triggers (todos exigen corredor delantero libre `along > 0` iniciando `0.35 m` más allá del balón, receptor sin marca y *stance point* trasero despejado `stancePointClearance >= 0.80 * minStanceClearance`):
   - `shot_blocked_pass`: rival tapando el corredor de tiro (`±0.65 m` hasta `4.5 m`) **o** ocupando el *stance point* de disparo (`ball - 0.40 * u_shot`, `< 0.42 m`), y receptor con tiro libre.
   - `under_pressure_pass` / `defensive_outlet_pass`: rival a `< 0.90 m` del portador (habilitado también cuando `isDefensing()` si `forwardGain >= 0.8 m`).
   - `forward_support_pass`: compañero adelantado (`>= 0.4 m`) con mejor ángulo (`>= +0.12 rad`) y tiro libre.
   - `midfield_progression_pass`: en mitad propia o medio campo (`dist a gol >= min(5.0, 0.55*L)`), permite pase hacia adelante (`>= 1.0 m`) aunque haya defensa lejana en el cono de gol del receptor.
   - `narrow_angle_pass`: ángulo cerrado (`< 0.35 rad`) hacia receptor con mejor ángulo (`>+0.08 rad`).
   - **Potencia adaptativa:** `passSpeedForDistance(dist)` escala de `0.65 m/s` (pase corto `1.6 m`) a `1.15 m/s` (`>= 5.5 m`), aplicado en `Kick::onStart()`.
3. **Regate lateral evasivo (`Action::Dribble`):**
   - Cuando `shotBlocked == true` y **ningún compañero** tiene carril libre, en vez de chocar contra el defensa, `chooseEvadeDribbleDirection` elige el costado más libre (`±0.72 rad`) con histéresis de lado para abrir nueva línea de tiro o pase.

### B. Las 4 capas anti-bucle
1. **Histéresis geométrica (Schmitt trigger) + retención ante parpadeo visual:**
   - Entrar a `shotBlocked` en `0.65 m`, salir recién en `0.85 m` (`shot_block_exit_corridor_width`), con retención de `650 ms` (`lastShotBlockedAt`) para ignorar caídas de 2–4 frames en la detección del rival.
   - Carril de pase: `0.65 m` para entrar, `0.48 m` para sostener el receptor actual (`pass_lane_exit_clearance`).
2. **Compromiso temporal (*Action Commitment / Dwell Time*):**
   - Cerca del balón (`ballRange <= 0.85 m`), la intención `PASS(receiverId)` o `SHOOT` se sostiene durante `1300 ms` (`commit_duration_ms`, renovable si una evaluación limpia reafirma el pase), actualizando solo el ángulo fino. Aborto duro únicamente si el receptor cae/muere o un rival invade el carril `< 0.35 m`.
3. **Costo de re-alineación angular (`alignment_cost_weight`):**
   - Cerca del balón (`<= 1.2 m`), si el robot ya está alineado para disparar y un pase exige orbitar mucho más (`> 0.35 rad` extra), se penaliza el cambio de intención.
4. **Anti ping-pong (`lastPasserId` + `passChainCount` sobre UDP V4):**
   - [team_communication_msg.h](file:///D:/Repositorios/Pumanoids/demorobocup_ws/src/brain/include/team_communication_msg.h) añade `lastPasserId` y `passChainCount` al final del paquete (manteniendo decodificación retrocompatible con `120 B` legacy, `128 B` V2 y `144 B` V3).
   - Durante `3500 ms` tras recibir un pase, el receptor **rechaza devolver el balón** al mismo `lastPasserId`, salvo pared real hacia adelante (`forwardGain >= 1.5 m` y tiro libre). Con `passChainCount >= 2` sube el umbral de pase (`+0.55`).
   - Tras patear un pase, el pasador activa `postPassYieldUntil = 2.8 s` (`+6.0` al `tmMyCost`) para ceder liderazgo al receptor.

---

## 4. Desmarque Activo del Receptor (`assist_strategy_policy.h`)

- `assist_strategy_policy::calculateTargets(..., opponents)` llama a `unmarkSupportTarget` para los slots ofensivos `SHADOW_SUPPORT` y `WIDE_OUTLET`.
- Muestrea una rejilla local `±0.8 m` (paso `0.4 m`) dentro del campo respetando `minimumSlotSpacing` y maximiza:
  `1.4 * min(passLaneClearance, 2.5) + 1.0 * min(nearestOpp, 2.5) - 0.5 * shift`.
- En `Assist::tick()`, cuando un líder vivo señaliza `passReceiverId == selfId`, el receptor prioriza colocarse en el bolsillo `(passTargetX, passTargetY)` orientado hacia el balón.

---

## 5. Path Planning Mejorado (`robot_path_planner_policy.h` + `Brain::planRobotPath`)

1. **Mapa unificado de obstáculos** en `Brain::planRobotPath()` ([brain.cpp](file:///D:/Repositorios/Pumanoids/demorobocup_ws/src/brain/src/brain.cpp)):
   - Robots detectados por cámara (`data->getRobots()`, confirmados).
   - **Compañeros por UDP (`tmStatus`)** fuera del FOV (deduplicados `< 0.55 m`, edad `< 1.5 s`), con **estimación filtrada de velocidad en campo** (`brain_communication.cpp`), **proyección dinámica `0.5 s` hacia adelante** (`projectDynamicObstacle`, acotada a `0.65 m`) y **prioridad recíproca** (`teammateHasRightOfWay` / `isLead`, `+0.10 m` de holgura cuando cede el paso).
   - **Postes de ambas porterías** (`r = 0.22 m + selfRadius`) y **exclusión del área chica propia** (`buildOwnGoalAreaFieldObstacles`) para jugadores de campo cuando el balón no está dentro del área chica propia (evita estorbar al portero).
   - **Balón como obstáculo temporal** (`enable_ball_obstacle`, cuando el destino está a `> 0.35 m` del balón y `ballRange < 2.5 m`) para rodear el balón sin empujarlo hacia propia portería.
   - **Zonas de exclusión reglamentarias:** radio de balón parado rival (`0.75 m` Kid / `1.0 m` Adult) y círculo central en kickoff rival (`circleRadius + 0.15 m`).
2. **Límites del campo (`FieldBounds` + `Brain::calcAvoidDir`):** descarta vértices del visibility graph y escapes fuera de `[-L/2 + margin, L/2 - margin] × [-W/2 + margin, W/2 - margin]` (`margin = max(0.35, selfRadius + 0.10)`), y `Brain::calcAvoidDir` prioriza siempre el costado de evasión que permanece dentro de la cancha.
3. **Proyección de objetivo bloqueado (`projectBlockedGoal`):** si `goal` cae dentro de un obstáculo inflado, proyecta al punto libre más cercano en el perímetro en lugar de fallar con `hasPath = false`.
4. **Costo cinemático humanoide (`KinematicWeights`), *stance point* en `Chase` y rampa de aceleración:** pondera aristas por tiempo de recorrido estimado según `vxLimit` vs `vyLimit` + penalización por giro; `Chase::tick()` aproxima al *stance point* detrás del balón (`computeApproachStancePoint`) rodeando el balón cuando está desalineado; y `RobotClient::setVelocity()` aplica `rampVelocity2D` + límite angular (desactivado en paradas a cero y atajadas `block_shot` del portero).
5. **Acoplamiento con liderazgo (`updateCostToKick`):** usa `plan.pathLength` (acotado a `2.2×` la distancia recta, o `+1.5` si bloqueado) en lugar de distancia euclidiana recta.

---

## 6. Catálogo de parámetros nuevos / actualizados

| Parámetro (`config.yaml` / overlays) | Default | Unidades | Archivo / uso | Efecto de subir / bajar |
|---|---|---|---|---|
| `strategy.enable_auto_visual_kick` | `false` (`brain_k1/t1.yaml`) | bool | `StrikerDecide::tick()` | Mantener `false` hasta validar nuevo ONNX + control de distancia de `visual_kick`. |
| `strategy.open_play_pass.allow_visual_kick` | `false` | bool | `StrikerDecide::tick()` | `false` fuerza `Kick` escalado en pases aunque `enable_auto_visual_kick` esté activo. |
| `strategy.open_play_pass.shot_block_exit_corridor_width` | `0.85` | m | `open_play_pass_policy.h` | Subir = más difícil salir de `shotBlocked` (menos flips, más pases). |
| `strategy.open_play_pass.pass_lane_exit_clearance` | `0.48` | m | `open_play_pass_policy.h` | Bajar = retiene el receptor actual ante carriles más estrechos. |
| `strategy.open_play_pass.direct_shot_exit_range` | `3.8` | m | `open_play_pass_policy.h` | Subir = retiene `SHOOT` a mayor distancia del arco antes de cambiar a pase. |
| `strategy.open_play_pass.kicker_pressure_radius` | `0.90` | m | `open_play_pass_policy.h` | Subir = activa pases bajo presión/defensivos con rivales más lejanos. |
| `strategy.open_play_pass.midfield_progression_range` | `5.0` | m | `open_play_pass_policy.h` | Bajar = habilita pases de progresión más cerca del área rival. |
| `strategy.open_play_pass.alignment_cost_weight` | `0.35` | score/rad | `open_play_pass_policy.h` | Subir = protege más un tiro ya alineado frente a pases que requieren gran órbita. |
| `strategy.open_play_pass.commit_duration_ms` | `1300.0` | ms | `open_play_pass_policy.h` | Subir = bloquea más tiempo la intención en `Adjust` (menos oscilación, reacción más lenta). |
| `strategy.open_play_pass.commit_max_ball_range` | `0.85` | m | `open_play_pass_policy.h` | Radio alrededor del balón donde aplica el commitment temporal. |
| `strategy.open_play_pass.bounce_back_cooldown_ms` | `3500.0` | ms | `open_play_pass_policy.h` | Ventana anti ping-pong contra devolver el balón al `lastPasserId`. |
| `strategy.open_play_pass.wall_pass_min_forward_gain` | `1.5` | m | `open_play_pass_policy.h` | Avance mínimo del pasador original para permitir una pared legítima. |
| `strategy.open_play_pass.max_pass_chain_without_progress` | `2` | pases | `open_play_pass_policy.h` | Número de pases seguidos antes de subir el umbral (+0.55) para favorecer tiro/conducción. |
| `strategy.open_play_pass.enable_dribble_fallback` | `true` | bool | `open_play_pass_policy.h` | Habilita regate lateral evasivo cuando tiro y pases están bloqueados. |
| `obstacle_avoidance.enable_own_goal_area_exclusion` | `true` | bool | `Brain::planRobotPath()` | Excluye el área chica propia para jugadores de campo salvo balón dentro del área. |
| `obstacle_avoidance.teammate_projection_secs` | `0.50` | s | `Brain::planRobotPath()` | Horizonte de proyección dinámica de velocidad para compañeros recibidos por UDP. |
| `obstacle_avoidance.enable_velocity_ramp` | `true` | bool | `RobotClient::setVelocity()` | Activa suavizado `rampVelocity2D` para jugadores de campo (bypass en stop y `block_shot`). |
| `obstacle_avoidance.max_accel_x` / `max_accel_y` / `max_accel_theta` | `2.5` / `2.0` / `5.0` | m/s², rad/s² | `RobotClient::setVelocity()` | Límites de aceleración lineal/angular para evitar tropiezos en cambios bruscos de dirección. |

---

## 7. Cómo ejecutar las pruebas

```bash
source /opt/ros/jazzy/setup.bash
cd /mnt/d/Repositorios/Pumanoids/demorobocup_ws
source install/setup.bash

# 1. Pruebas unitarias C++ (12 suites)
ctest --test-dir build/brain -LE linter --output-on-failure

# 2. Pruebas unitarias del puente ROS 2
pytest -v src/pumasim_booster_bridge/test/

# 3. Regresión de portero v2 en PumaSim (restructuring_world)
ROS_DOMAIN_ID=76 MUJOCO_GL=egl uv run --no-project --python /usr/bin/python3 \
  scripts/validate_goalkeeper_pumasim.py --robot-type k1 --mujoco-loc true --duration 16
ROS_DOMAIN_ID=76 MUJOCO_GL=egl uv run --no-project --python /usr/bin/python3 \
  scripts/validate_goalkeeper_pumasim.py --robot-type t1 --mujoco-loc true --duration 16

# 4. Validación funcional de los 8 escenarios tácticos en vivo (S1-S8: 2 brain_node + UDP V4 + PumaSim)
ROS_DOMAIN_ID=70 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST MUJOCO_GL=egl PYOPENGL_PLATFORM=egl \
  uv run --no-project --python /usr/bin/python3 scripts/validate_tactics_pumasim.py --robot-type k1

ROS_DOMAIN_ID=70 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST MUJOCO_GL=egl PYOPENGL_PLATFORM=egl \
  uv run --no-project --python /usr/bin/python3 scripts/validate_tactics_pumasim.py --robot-type t1
```
