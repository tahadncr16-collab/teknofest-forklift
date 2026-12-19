# TEKNOFEST Otonom Forklift Robotu

ROS 2 Jazzy · Gazebo Harmonic · RViz2 üzerinde, **klasik (AI'sız, deterministik)** ve modüler olarak geliştirilen tam otonom lojistik forklift robotu.
Yol haritası: Diff-drive şasi → EKF/SLAM/Nav2 → Forklift çatalı & klasik görsel hizalama → 2 eksenli lazer tareti → Tam otonom görev katmanı.

## Durum
- **Faz 0** ✅ Proje iskeleti, arayüz kontratı, ajan kuralları
- **Faz 1** ✅ Temel diff-drive şasi + LiDAR / IMU / RGB-D kamera + Gazebo + RViz2 + WASD teleop (`ros2-verify` & `visual-inspection` PASS)
- **Faz 1b** ✅ EKF (`robot_localization`) + SLAM (`slam_toolbox`) + 6 engelli slalom `test_arena` haritası + 20 m koridor + AMCL + akıcı `RegulatedPurePursuitController` (RPP) Nav2 (`TwistStamped`, izole `/cmd_vel/nav` → `twist_mux`), aktif `e_stop_guard` (`10.6 ms` fren), 500 Hz fizik + `lazy` RGB-D köprüsü (**RTF %100**), 5/5 stres testi (`≤ 2.4 cm / 0.042 rad`)
- **Faz 2** ✅ Çift yan raylı mast + prizmatik çatal (`fork_controller`) + `8 kg` karşı ağırlık + gerçek cepli `aruco_pallet` + `warehouse_phase2.sdf` + klasik `cv2.aruco`/RGB-D algılama (`robot_perception`, `9.1 mm / 0.60°`) + iki aşamalı PID visual docking & A→B görev makinesi (`robot_mission`, `4.8 m` yüklü taşıma, `0.0000 rad` devrilme, `4.2 cm` B pedi hassasiyeti)
- **Faz 3** ⏳ 2 eksenli lazer tareti + HSV/derinlik hedef takibi
- **Faz 4** ⬜ Tam otonom görev katmanı (`robot_mission`, Behavior Tree / durum makinesi)

## Ajan Kadrosu (bkz. `AGENTS.md`)
`coordinator` + `sim-urdf-engineer` (DOMAIN 11) + `control-viz-engineer` (DOMAIN 12) + `qa-bringup-engineer` (DOMAIN 13) + `visual-inspector` (DOMAIN 14) + `perception-engineer` (DOMAIN 15) + `mission-engineer` (DOMAIN 16).

## Belgeler
- [AGENTS.md](AGENTS.md): Geliştirme kuralları ve ajan sahiplikleri
- [docs/INTERFACES.md](docs/INTERFACES.md): TF ağacı, topic'ler, paketler (tek doğru kaynak, v0.3)
- [docs/DECISIONS.md](docs/DECISIONS.md): Mimari kararlar (D-001..D-013)
- [docs/PHASE1B_PLAN.md](docs/PHASE1B_PLAN.md): Faz 1b EKF/SLAM/Nav2 uygulama planı
- [docs/PHASE2_PLAN.md](docs/PHASE2_PLAN.md): Faz 2 Forklift + ArUco/RGB-D + PID Docking planı

## Çalıştırma
```bash
cd ~/.gemini/antigravity/scratch/teknofest_forklift_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash

# Faz 2 — Tam otonom A->B forklift deposu (Gazebo + RViz2 + EKF + Nav2 + Algılama + Görev)
ros2 launch robot_bringup sim.launch.py nav_mode:=nav world:=warehouse_phase2.sdf enable_perception:=true enable_mission:=true

# 2. Terminal — A->B palet alma-taşıma-bırakma görevini başlat / iptal et
ros2 service call /mission/start_pick_place std_srvs/srv/Trigger "{}"
ros2 service call /mission/cancel std_srvs/srv/Trigger "{}"

# Diğer dünyalar (harita otomatik eşleşir!)
ros2 launch robot_bringup sim.launch.py nav_mode:=nav                          # 6 engelli test_arena
ros2 launch robot_bringup sim.launch.py nav_mode:=nav world:=corridor_slalom.sdf  # 20 m 11 engelli koridor
ros2 launch robot_bringup sim.launch.py nav_mode:=slam                         # SLAM haritalama

# Manuel sürüş (teleop öncelik 100 > docking 50 > nav 10)
ros2 run robot_control wasd_teleop

# Doğrulama testleri (headless)
bash tests/smoke_test.sh
bash tests/nav_smoke_test.sh
bash tests/nav_stress_test.sh
bash tests/phase2_forklift_test.sh
bash tests/phase2_hardening_test.sh
```
