# PHASE2_PLAN.md — Faz 2 (Forklift Çatalı + Klasik Algılama + PID Docking) Swarm Planı

> Sahibi: coordinator.
> Amaç: D-003, D-005, D-009, D-010 ve D-013 kararlarına uygun olarak gerçek temas fiziğine sahip prizmatik forklift çatalı, ArUco'lu dinamik palet, klasik `cv2.aruco` + RGB-D algılama (`robot_perception`) ve deterministik PID docking + A→B taşıma görev düğümü (`robot_mission`) eklemek, doğrulamak ve `faz2` etiketiyle `main`'e kaydetmek.

## Hedef (Uçtan Uca A→B Palet Görevi)
`warehouse_phase2.sdf` dünyasında robot:
1. Nav2 ile alım ön-yanaşma noktasına (`(3.40, 0.00, 0.0)`) gider.
2. `robot_perception` (`pallet_detector_node`) palet ön yüzündeki `DICT_4X4_50` ID `0` ArUco etiketini + RGB-D derinliğini kullanarak `/perception/pallet_pose` (`base_footprint`) yayınlar (**hata ≤ 3 cm, ≤ 3°**).
3. `robot_mission` (`/cmd_vel/docking`, öncelik 50) PID ile hizalanır, çatalı `FORK_DOWN (0.005 m)` indirip palet ceplerine girer, `FORK_CARRY (0.100 m)` kaldırır (**devrilme yok, yük düşmez**), düz geri çıkar.
4. Yüklü paleti Nav2 ile bırakma bölgesine (`(0.50, 2.20, 1.57)`, ≥ 4.5 m) taşır, `FORK_DOWN` ile bırakır ve geri çekilip `DONE` durumuna geçer.

## Koordinat Sözleşmesi (`/perception/pallet_pose`, frame: `base_footprint`)
- Palet ön yüzü `x_local = -0.21 m`, ArUco (`0.10 × 0.10 m`, `DICT_4X4_50` ID `0`) merkezi `(x_local = -0.211, y_local = 0.0, z_local = 0.150)` dikey konumda ve `-x` yönüne (yaklaşan robota) bakar.
- Robot paletin tam karşısında, palete dik ve ortalanmış durduğunda (`base_footprint` palet ön yüzünden `d` metre geride):
  - `pallet_pose.pose.position.x = +d` (ileri mesafe, m)
  - `pallet_pose.pose.position.y = 0.0` (+y = palet robotun SOLUNDA, REP-103)
  - `yaw(pallet_pose.pose.orientation) = 0.0` (0 = robot palete tam dik; +yaw = palet CCW dönük)

## Yürütme Sırası (Tamamı High Katmanı, D-008 & D-010)
1. **Tur 1 (Paralel):**
   - `sim-urdf-p2` (`gemini-4-neon-high`, `DOMAIN 11`, `sim_urdf`) — `robot_description` (çatal/mast/karşı ağırlık) + `robot_gazebo` (`models/aruco_pallet`, `worlds/warehouse_phase2.sdf`).
   - `perception-p2` (`gemini-helium-high`, `DOMAIN 15`, `perception`) — `src/robot_perception/` (`pallet_detector_node`, `perception.yaml`, `perception.launch.py`).
2. **Tur 2 (Paralel):**
   - `control-viz-p2` (`gemini-helium-high`, `DOMAIN 12`, `control_viz`) — `ros2_control.xacro` (`fork_carriage_joint`), `controllers.yaml` (`fork_controller`), `control.launch.py`, `nav2_params.yaml` (çatal-uyumlu footprint), `maps/warehouse_phase2.{yaml,pgm}`, `nav.rviz` (debug image + pallet pose).
   - `mission-p2` (`gemini-helium-high`, `DOMAIN 16`, `mission`) — `src/robot_mission/` (`forklift_mission_node`: PID visual docking `/cmd_vel/docking` + `/fork_controller/commands` + Nav2 orkestrasyonu, `mission.yaml`, `mission.launch.py`).
3. **Tur 3:** `qa-bringup-p2` (`gemini-helium-high`, `DOMAIN 13`, `qa`) — `sim.launch.py` (`enable_perception`, `enable_mission`), `tests/phase2_forklift_test.sh` + regresyon (`smoke_test.sh`, `nav_smoke_test.sh`).
4. **Tur 4:** `visual-inspector-p2` (`gemini-4-neon-high`, `DOMAIN 14`, `visual`) — çatal-palet yakın temas, yüklü taşıma, bırakma ve RViz2 algılama görüntüsü (`REPORT.md -> RESULT: PASS`).
5. **Kapanış (Coordinator):** `AGENTS.md` & `README.md` güncelleme, `main`'e merge + push + **`faz2`** GitHub etiketi.
