# Estado Actual del Demo (`Pumanoids` + `PumaSim`)

- **Rama `Pumanoids`:** `upgrade_demo_pumasim`
- **Rama `PumaSim` alineada:** `restructuring_world` (commit `0c37eed`)
- **Última verificación ejecutada:**
  - `brain` (`ctest -LE linter`): **12/12 PASS** (`test_kick_geometry`, `test_goalkeeper_policies`, `test_header_time_sync`, `robot_obstacle_policy_test`, `robot_path_planner_policy_test`, `fallen_robot_avoidance_policy_test`, `assist_strategy_policy_test`, `ball_search_policy_test`, `freekick_policy_test`, `fall_recovery_policy_test`, `open_play_pass_policy_test`, `obstacle_avoidance_logger_test`).
  - `pumasim_booster_bridge` (`pytest`): **9 passed, 8 skipped** (los 8 skipped son pruebas E2E opt-in de larga duración).
  - Nota transparente de linters heredados (`ament_lint_auto` en `brain`): 5 checks de estilo de archivos legacy de Booster (`flake8`, `lint_cmake`, `pep257`, `uncrustify`, `xmllint` sobre `demo.xml`) siguen fallando en el código base original.

---

## 1. Qué funciona actualmente

### A. Alineación de campos y lanzamiento con `PumaSim` (`restructuring_world`)
- **Campos oficiales RoboCup HSL 2026** en `src/brain/include/types.h`:
  - `FD_KIDSIZE`: `9.0 × 6.0 m`, portería `1.8 × 1.2 m`, área de meta `1.0 × 3.0 m`, área penal `2.0 × 4.0 m`, punto penal `1.5 m`, círculo central `r = 0.75 m`.
  - `FD_ADULTSIZE`: `14.0 × 9.0 m`, portería `2.6 × 1.8 m`, área de meta `1.0 × 4.0 m`, área penal `3.0 × 6.0 m`, punto penal `2.0 m`, círculo central `r = 1.5 m`.
  - `FD_ROBOLEAGUE`: `22.0 × 14.0 m`, portería `2.6 × 1.8 m`.
  - `FieldDimensions::lineCenters()` aplicado en `Locator::init()` (`src/brain/src/locator.cpp`) para corregir el desfase entre bordes exteriores de reglamento y ejes centrales de pintura observados por visión.
- **Resolución automática de mundo/campo** en `pumasim_booster_bridge/launch_utils.py`, `robocup_demo_robot.launch.py` y `robocup_demo_match.launch.py` a partir de `scenario:=` o `world:=` (`robocup_kid_2026` → `kid_size`, `robocup_msl_2026` → `adult_size`, `robocup_large_2026` → `robo_league`).
- **FOV calibrado** para K1 (`98.1° × 87.0°` en `brain_k1.yaml`) y T1 (`84.9° × 54.4°` en `brain_t1.yaml`), más sincronización SLERP con `/head_pose_stamped`.

### B. Módulos tácticos y de control activos
- **Portero `v2` modular (`src/brain/include/goalkeeper/`, `src/brain/src/goalkeeper/`):** posicionamiento por bisectriz, predicción de trayectoria, bloqueo lateral, búsqueda/recuperación, coordinación de equipo con degradación autónoma y telemetría web para T1 y K1.
- **Formación y asistencia 5v5 (`assist_strategy_policy.h`):** 4 slots dinámicos (`COVER_MID`, `SHADOW_SUPPORT`, `ANCHOR_COVER`, `WIDE_OUTLET`), espaciado mínimo, prioridad de paso y recepción activa cuando el líder señaliza un pase.
- **Planificador visual de obstáculos RGB (`robot_path_planner_policy.h`):** visibility graph (16 nodos/obstáculo), escape de solapamiento (72 rayos), proyección de footprint de robots de pie y caídos sin depth, y bloqueo de lado con histéresis (`previousSide`).
- **Pase en juego abierto (`open_play_pass_policy.h`) + coordinación UDP retrocompatible (`team_communication_msg.h`):**
  - Soporta paquetes legacy (`120 B`), V2 (`128 B`) y extendido con `passReceiverId`, `passTargetX`, `passTargetY`.
  - `Assist::tick()` mueve al receptor al bolsillo de recepción orientado hacia el balón.
  - `Brain::notifyOpenPlayPassKicked()` aplica cesión post-pase (`postPassYieldUntil = 2.8 s`, `+6.0` al `tmMyCost`) para transferir el liderazgo al receptor.
- **Tiros libres indirectos (`freekick_policy.h`), búsqueda (`ball_search_policy.h`), recuperación de caída (`fall_recovery_policy.h`), Rerun throttled, GameController y `MatchSupervisor`.**
- **Patada visual (`auto_visual_kick`):** desactivada por defecto en `brain_k1.yaml` y `brain_t1.yaml` (`enable_auto_visual_kick: false`) y protegida para pases (`strategy.open_play_pass.allow_visual_kick: false`) hasta validar el nuevo modelo de visión entrenado en `any_Vision` y el control de distancia de `visual_kick`.

---

## 2. Fallos conocidos, brechas y bloqueadores pendientes

### A. Bloqueador de visión ONNX (en entrenamiento en `LIRA-UNAM/any_Vision`)
1. **`sim_data_det_0126.onnx` no detecta robots:** las clases `Person` (2), `Opponent` (7) y `BRMarker` (8) devuelven `0.0000` en todos los frames de `PumaSim` (K1 y T1, `low_poly` y `full`).
   - *Efecto:* en modo visión real (`enable_vision:=true`), el planificador RGB y el evaluador de pases quedan ciegos a oponentes.
2. **Baja confianza en cruces `L/T/X` de `PumaSim`:** 60–74% de los cruces salen entre `30–49%` y son descartados por el umbral `50%` en `brain.cpp`.
   - *Efecto:* `SelfLocate` sin ground truth de MuJoCo falla hasta reemplazar el modelo ONNX.
3. **`sim_data_seg_0126.onnx` solo tiene 1 clase (`Line`):** falta integrar el modelo de 2 clases (`CircleLine` + `Line`).

### B. Brechas tácticas, reglamentarias y de path planning (plan en curso)
1. **Saques laterales (`THROW_IN`) — bug reglamentario:** `updateFreeKickPlan()` ignora `THROW_IN`; cerca del área rival cae a `default_shoot` y patea directo al arco (gol inválido según reglamento RoboCup HSL → saque de meta rival).
2. **Otros balones parados incompletos:** `KICKOFF` no obliga toque corto o salida del círculo central antes de rematar; `CORNER_KICK` patea fijo a `(0, 0)` sin mirar compañeros; `GOAL_KICK` / salida del portero solo despeja recto sin evaluar pase libre.
3. **Pase en juego abierto y riesgo de bucles:**
   - Desactivado en zona defensiva (`isDefensing()`), sin trigger de presión lateral cercana (`< 0.9 m`) y sin pase de progresión en medio campo si el receptor tiene defensa lejana en su cono de tiro.
   - Falta histéresis geométrica en filtros duros (`shotBlocked`, `laneClearance`), compromiso temporal (*dwell time*) durante `Adjust`, costo de re-alineación angular, protección anti ping-pong (`lastPasserId`) y tercera opción de regate lateral (`DRIBBLE`) cuando tiro y pases están bloqueados.
   - `Assist` no recibe la lista de oponentes para desmarcarse activamente.
   - Potencia fija en `Kick` para `cross` sin escalar por distancia de pase.
4. **Brechas en Path Planning (`robot_path_planner_policy.h` + `Brain::planRobotPath`):**
   - Solo usa robots detectados por cámara; no fusiona compañeros UDP fuera de FOV, ni trata el balón como obstáculo al rodearlo (riesgo de autogol), ni respeta postes, límites del campo o zonas de exclusión reglamentarias.
   - Si el objetivo cae dentro de un obstáculo devuelve `hasPath = false` en lugar de proyectar al perímetro libre.
   - Usa distancia euclidiana en vez de tiempo cinemático humanoide y no usa `pathLength` en `updateCostToKick()`.
5. **Habilidades de `PumaSim` (`restructuring_world`):** falta integrar en `restructuring_world` las skills de patada RL (`visual_kick`) y levantamiento (`getup`) de las ramas de habilidades; el puente responde `SERVER_REFUSED` honestamente mientras no estén publicadas.
