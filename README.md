# TEKNOFEST Otonom Forklift Robotu

ROS 2 Jazzy · Gazebo Harmonic · RViz2 üzerinde, **klasik (AI'sız, deterministik)** ve modüler olarak geliştirilen tam otonom lojistik forklift robotu.
Yol haritası: Diff-drive şasi → EKF/SLAM/Nav2 → Forklift çatalı & klasik görsel hizalama → 2 eksenli lazer tareti → Tam otonom görev katmanı.

## Durum
- **Faz 0** ✅ Proje iskeleti, arayüz kontratı, ajan kuralları
- **Faz 1** ✅ Temel diff-drive şasi + LiDAR / IMU / RGB-D kamera + Gazebo + RViz2 + WASD teleop (`ros2-verify` & `visual-inspection` PASS)
- **Faz 1b** ✅ EKF (`robot_localization`) + SLAM (`slam_toolbox`) + 6 engelli slalom `test_arena` haritası + AMCL + akıcı `RegulatedPurePursuitController` (RPP) Nav2 (`TwistStamped`, izole `/cmd_vel/nav` → `twist_mux`), aktif `e_stop_guard` (`10.6 ms` fren), 500 Hz fizik + `lazy` RGB-D köprüsü (**RTF %100**), `smoke_test.sh`, süre eşikli `nav_smoke_test.sh` ve görsel denetim PASS
- **Faz 2** ⏳ Forklift çatal mekanizması + klasik görsel algılama (`robot_perception`) + PID docking
- **Faz 3** ⬜ 2 eksenli lazer tareti + HSV/derinlik hedef takibi
- **Faz 4** ⬜ Tam otonom görev katmanı (`robot_mission`, Behavior Tree / durum makinesi)

## Ajan Kadrosu (bkz. `AGENTS.md`)
`coordinator` + `sim-urdf-engineer` (DOMAIN 11) + `control-viz-engineer` (DOMAIN 12) + `qa-bringup-engineer` (DOMAIN 13) + `visual-inspector` (DOMAIN 14) + *(Faz 2+)* `perception-engineer` (DOMAIN 15) + `mission-engineer` (DOMAIN 16).

## Belgeler
- [AGENTS.md](AGENTS.md): Geliştirme kuralları ve ajan sahiplikleri
- [docs/INTERFACES.md](docs/INTERFACES.md): TF ağacı, topic'ler, paketler (tek doğru kaynak)
- [docs/DECISIONS.md](docs/DECISIONS.md): Mimari kararlar
- [docs/PHASE1B_PLAN.md](docs/PHASE1B_PLAN.md): Faz 1b EKF/SLAM/Nav2 uygulama planı

## Çalıştırma
```bash
cd ~/.gemini/antigravity/scratch/teknofest_forklift_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash

# Varsayılan: Gazebo GUI + kontrol + EKF + RViz2 (sim.rviz)
ros2 launch robot_bringup sim.launch.py

# SLAM modu: EKF + slam_toolbox + RViz2 (nav.rviz)
ros2 launch robot_bringup sim.launch.py nav_mode:=slam

# Otonom navigasyon modu: EKF + map_server + AMCL + Nav2 + RViz2 (nav.rviz)
ros2 launch robot_bringup sim.launch.py nav_mode:=nav

# 2. Terminal — WASD / ok tuşlarıyla manuel sürüş (teleop öncelik 100 > nav 10)
ros2 run robot_control wasd_teleop

# Doğrulama testleri (headless)
bash tests/smoke_test.sh
bash tests/nav_smoke_test.sh
bash tests/nav_stress_test.sh   # 5/5 hedef (<=5 cm, <=0.08 rad), sürpriz engel, E-stop+teleop, AMCL <=10 cm
```
