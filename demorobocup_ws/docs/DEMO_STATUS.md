# Estado Actual del Demo (`Pumanoids` + `PumaSim`)

- **Rama `Pumanoids`:** `upgrade_demo_pumasim` (Fases 1–6 tácticas + integración de modelos de visión v2 YOLOv8/YOLO26)
- **Rama `PumaSim` alineada:** `restructuring_world` (commit `0c37eed`, `85/85` pytest PASS)
- **Documentación detallada:** [TACTICS_PASS_AND_PATH_PLANNING.md](TACTICS_PASS_AND_PATH_PLANNING.md) · [SIMULATION.md](../SIMULATION.md) · [GOALKEEPER.md](../GOALKEEPER.md)

---

## 1. Resultados verificados (última ejecución real)

| Suite / Prueba | Resultado | Evidencia medida |
|---|---|---|
| `brain` C++ unit tests (`ctest -LE linter`) | **12/12 PASS** (`0.33 s`) | `test_kick_geometry` (incl. exclusión de arco en `THROW_IN`), `test_goalkeeper_policies` (incl. pase de salida vs pérdida de com), `test_header_time_sync`, `robot_obstacle_policy_test`, `robot_path_planner_policy_test` (incl. proyección `0.5 s` + área chica), `fallen_robot_avoidance_policy_test`, `assist_strategy_policy_test`, `ball_search_policy_test`, `freekick_policy_test`, `fall_recovery_policy_test`, `open_play_pass_policy_test` (incl. ocupación de *stance point*), `obstacle_avoidance_logger_test`. |
| `pumasim_booster_bridge` (`pytest`) | **9 passed, 8 skipped** (`0.69 s`) | Los 8 skipped son E2E opt-in (`PUMASIM_TEST_ROS2=1`). |
| `PumaSim` (`restructuring_world` `pytest`) | **85/85 PASS** (`11.45 s`) | `test_settings.py`, `test_field_paint.py`, `test_cli.py`. |
| Regresión Portero `v2` K1 (`robocup_kid_2026`, `mujoco_loc=true`) | **PASS** | `rgb=15`, `det=13`, `ball_det=8`, `cmd_vel=32`, `telemetry=76`, `engine=v2`, `available_skills=[]`. |
| Regresión Portero `v2` T1 (`robocup_msl_2026`, `mujoco_loc=true`) | **PASS** | `rgb=14`, `det=13`, `ball_det=6`, `cmd_vel=13`, `telemetry=69`, `engine=v2`, `available_skills=[]`. |
| Validación táctica en vivo **T1** (`validate_tactics_pumasim.py --robot-type t1`, `robocup_msl_2026` 14×9 m) | **8/8 PASS** (`exit 0`) | `S1 KICKOFF`: `0.816 rad` (`[2.37, 2.63]`) · `S2 tiro despejado`: `[6.95, -0.05]` (`aims_into_goal=true`) · `S3 THROW_IN`: `-1.790 rad` (`aims_into_goal=false`) · `S4 pase+jitter`: `7/11`, `[3.55, 2.57]`, **`0` oscilaciones** · `S5 regate`: `-0.725 rad` · `S6 anti ping-pong`: `last_passer_id=2`, `pass_receiver_id=0`, `0` rebotes · `S7 path+cost`: `max_abs_xy=[2.20, 3.95]` dentro de `[7.0, 4.5]`, costo `7.39 vs 2.47` (`blue_2` líder) · `S8 portero GOAL_KICK`: `0.618 rad` con com → `-0.224 rad` sin com (`esperado -0.222 rad`). |
| Validación táctica en vivo **K1** (`validate_tactics_pumasim.py --robot-type k1`, `robocup_kid_2026` 9×6 m) | **8/8 PASS** | `S1 KICKOFF`: `0.896 rad` (`[1.54, 2.03]`) · `S2 tiro despejado`: `[4.46, -0.03]` (`aims_into_goal=true`) · `S3 THROW_IN`: `-1.719 rad` (`aims_into_goal=false`) · `S4 pase+jitter`: `10/11`, `[2.15, 2.00]`, **`0` oscilaciones** · `S5 regate`: `-0.708 rad` · `S6 anti ping-pong`: `last_passer_id=2`, `pass_receiver_id=0`, `0` rebotes · `S7 path+cost`: `max_abs_xy=[0.97, 2.45]` dentro de `[4.5, 3.0]`, costo `6.90 vs 3.57` (`blue_2` líder) · `S8 portero GOAL_KICK`: `0.613 rad` con com → `-0.166 rad` sin com (`esperado -0.169 rad`). |
| `vision` C++ unit tests (`ctest`, excl. `utest_yolov8` GUI) | **5/5 PASS** (`17.4 s`) | `utest_utils`, `utest_intrin`, `utest_data_syncer`, `utest_ball_pose_estimator`, **`utest_onnx_end2end` (8/8 modelos YOLOv8 + YOLO26 det/seg sim/robot)**. |
| Visión ONNX v2 — Localización (`AdultSize` + `KidSize`, `mujoco_loc=false`) | **PASS** (12 corridas) | Todos los modelos v2 calibraron desde fuera de la cancha en **`0.07–0.82 s`** (legacy `sim_data_det_0126`: `cal=False`, `Opponent=0%`). Default **`yolov8_det_sim` + `yolov8_seg_sim`**: err `0.13–0.21 m` (`<1.1°`), `Ball 100%` (`0.10–0.13 m` err 3D), `Opponent 83–100%`, `Person FP 0.0%`. Multi-robot rápido **`yolo26_*_sim`**: `7.7–9.3 det FPS` (`0.107 m` en KidSize). Robot real (GPU): **`yolo26_det_robot`** (`F1=0.890` real) + **`yolov8_seg_robot`** (`Line IoU=0.807` real). |
| Escenario 7 — Pase vs tiro con visión real ONNX (2v1 K1, `mujoco_loc=false`) | **PASS** | Ambos K1 calibraron desde banda (`0.05–0.14 m` err). **1A (rival real en cámara bloqueando):** tras activar `SHADOW_SUPPORT` con 2 delanteros, `commit_duration_ms=4500 ms` y tolerancia de pase `0.22 rad`, `B1 (P2)` ejecutó pase diagonal hacia adelante superando a `R1 DEF` (**`712` paquetes UDP**, balón avanzó **`2.41 m`**) y cedió liderazgo a `B2 (P3)` (`b2_led_after_pass=true`), quien recibió en espacio libre. **1B (tiro despejado):** `0` pases innecesarios → **gol físico real** (`[+4.89, -0.85]`). |
| Escenario 7 — Path planning y evasión con visión real ONNX (1v2 K1, `mujoco_loc=false`) | **PASS** | `red_1` bloqueando en `x=0.33 m` y `red_2` en cobertura: `blue_1` rodeó por fuera sin colisión (**`min_dist_red1=0.62 m`**, **`min_dist_red2=1.49 m`**), superó al bloqueador (**`max_b1_x=3.42 m`**, `passed_blocker=true`), llegó al balón y lo pateó **`1.90 m`** con `SelfLocate` en `0.13–0.18 m`. |
| Escenario 7 — Portero `v2` con visión real ONNX (K1 `yolov8_det_sim`, `mujoco_loc=false`) | **PASS (3/3 atajadas)** | K1 calibró desde banda y llegó a su arco (`[-3.91,+0.02]`, **`loc_err=0.08 m`**); atajó **3/3 disparos**: centro `3.2 m/s` (`min_dist=0.13 m`, `block_shot→kick`), diagonal izquierda `3.4 m/s` (`min_dist=0.20 m`, `block_shot→kick`) y diagonal derecha `3.4 m/s` (`min_dist=0.16 m`, `0.86 m` lateral, `block_shot→kick`). |
| Escenario 7 — Partido autónomo 2v2 completo (4 K1 `yolo26_*_sim`, `mujoco_loc=false`) | **PASS** | 4/4 robots calibraron desde banda en `INITIAL` y entraron en `READY`; tras corregir `kickoffTacticalPhase` (`tmAliveStrikerCount >= 3`) y radios K1, ambos delanteros disputaron activamente desde el saque inicial (**`11.65 m`** recorrido del balón, **`166`** frames de contacto, contraataque rojo y ambos porteros en `retreat`/`block_shot`, `0` caídas `min_z >= 0.51 m`). |
| Linters heredados (`ament_lint_auto` en `brain`) | **5 FAIL (legacy)** | `flake8`, `lint_cmake`, `pep257`, `uncrustify` y `xmllint` sobre archivos originales de Booster (`demo.xml`, etc.). |

---

## 2. Qué quedó funcionando en el demo

- **Campos oficiales RoboCup HSL 2026 y FOV calibrado:** `FD_KIDSIZE` (`9×6 m`), `FD_ADULTSIZE` (`14×9 m`), `FD_ROBOLEAGUE` (`22×14 m`), `lineCenters()` en `Locator`, resolución automática de mundo por `scenario:=`/`world:=`, FOV K1 (`98.1°×87.0°`) y T1 (`84.9°×54.4°`), SLERP `/head_pose_stamped`.
- **Balón parado conforme a reglamento HSL 2026 (`freekick_policy.h`):**
  - `THROW_IN` en flujo `Type::Indirect` (2 toques) + veto geométrico `avoidDirectGoal` + prohibición estricta de apuntar hacia la línea de fondo rival (`c.x <= ball.x` cerca del área rival).
  - `KICKOFF` con pase corto al compañero o salida controlada fuera del círculo central; limpieza de `isFreekickKickingOff` al salir de `PLAY`.
  - `CORNER_KICK` dirigido a compañero desmarcado o zona despejada del área rival.
  - `GOAL_KICK` y salidas controladas del portero con opción de pase a delantero abierto (degradación autónoma al despeje radial sin comunicación o en emergencia).
- **Pase en juego abierto anti-bucles `{SHOOT, PASS, DRIBBLE}` (`open_play_pass_policy.h`):**
  - Histéresis Schmitt + retención de `shotBlocked` (`650 ms`), commitment de `1300 ms` en `Adjust`, costo de re-alineación angular, verificación de ocupación del *stance point* detrás del balón (`ball - 0.40 * u`), anti ping-pong (`lastPasserId` + `passChainCount` difundidos en UDP V4 retrocompatible `120 B / 128 B / 144 B / 152 B`), cesión post-pase (`2.8 s`), triggers de presión/defensa/progresión, potencia escalada por distancia y regate lateral evasivo cuando tiro y pases están bloqueados.
- **Desmarque activo en `Assist` (`assist_strategy_policy.h`):** `SHADOW_SUPPORT` y `WIDE_OUTLET` se desplazan localmente para abrir carriles de pase lejos de rivales, y priorizan el bolsillo de recepción cuando el líder señaliza `passReceiverId`.
- **Path Planning unificado (`robot_path_planner_policy.h` + `Brain::planRobotPath` + `Brain::calcAvoidDir`):**
  - Fusiona robots de cámara + compañeros UDP fuera de FOV con proyección dinámica de velocidad (`0.5 s`) y prioridad recíproca (`teammateHasRightOfWay`) + postes + exclusión de área chica propia para jugadores de campo + balón como obstáculo temporal + exclusiones reglamentarias (`FREE_KICK` rival y círculo central en `KICKOFF` rival).
  - Respeta límites del campo (`FieldBounds` con margen `max(0.35, selfRadius + 0.10)` y veto de banda en `Brain::calcAvoidDir`), proyecta objetivos dentro de obstáculos (`projectBlockedGoal`), pondera por costo cinemático humanoide (`KinematicWeights`), aproxima al *stance point* en `Chase::tick()`, suaviza aceleración con `rampVelocity2D` en `RobotClient::setVelocity()` (con bypass en stop y `block_shot` del portero), evita sobrescribir el lado bloqueado durante `escapingOverlap` ni cuantizar a `±0.30 m/s` en desvíos laterales, y alimenta `updateCostToKick()` con `pathLength`.
- **Saque inicial en formatos reducidos (`<3` delanteros, ej. 2v2 / 3v3):** `kickoffTacticalPhase` requiere `tmAliveStrikerCount >= 3` para dividir delanteros por mitades, evitando que el único delantero defensor entre en `kickoff_hold` y camine a campo rival dejando su mitad vacía.
- **Patada visual (`auto_visual_kick`):** desactivada (`enable_auto_visual_kick: false`, `strategy.open_play_pass.allow_visual_kick: false`) hasta validar el nuevo modelo de visión y el control de distancia de `visual_kick`.

---

## 3. Pendientes reales (bloqueadores externos)

1. **Despliegue de YOLO26 en TensorRT (robot físico Orin):** el backend ONNX (`detection_impl.cpp`, `segmentation_impl.cpp`) ya soporta YOLOv8 y YOLO26 automáticamente; en el robot físico con TensorRT (`trt/impl.cpp`) los modelos `yolov8_det_robot` + `yolov8_seg_robot` son compatibles de inmediato, y queda opcional añadir parser `[1, N, 6]` en `trt/impl.cpp` para `yolo26_det_robot`.
2. **Integrar skills de patada RL (`visual_kick`) y levantamiento (`getup`) en `PumaSim` (`restructuring_world`):** actualmente `available_skills: []` en `restructuring_world` (el puente devuelve `SERVER_REFUSED` honestamente y `brain` usa caminata/patada estándar).
