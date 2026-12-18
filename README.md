# TEKNOFEST Otonom Forklift Robotu

ROS 2 Jazzy · Gazebo Harmonic · RViz2 üzerinde, **klasik (AI'sız, deterministik)** ve modüler olarak geliştirilen tam otonom lojistik forklift robotu.
Yol haritası: Diff-drive şasi → EKF/SLAM/Nav2 → Forklift çatalı & klasik görsel hizalama → 2 eksenli lazer tareti → Tam otonom görev katmanı.

## Durum
- **Faz 0** ✅ Proje iskeleti, arayüz kontratı, ajan kuralları
- **Faz 1** ✅ Temel diff-drive şasi + LiDAR / IMU / RGB-D kamera + Gazebo + RViz2 + WASD teleop (`ros2-verify` & `visual-inspection` PASS)
- **Faz 1b** ⏳ EKF (`robot_localization`) + SLAM (`slam_toolbox`) + Nav2
- **Faz 2** ⬜ Forklift çatal mekanizması + klasik görsel algılama (`robot_perception`) + PID docking
- **Faz 3** ⬜ 2 eksenli lazer tareti + HSV/derinlik hedef takibi
- **Faz 4** ⬜ Tam otonom görev katmanı (`robot_mission`, Behavior Tree / durum makinesi)

## Ajan Kadrosu (bkz. `AGENTS.md`)
`coordinator` + `sim-urdf-engineer` (DOMAIN 11) + `control-viz-engineer` (DOMAIN 12) + `qa-bringup-engineer` (DOMAIN 13) + `visual-inspector` (DOMAIN 14) + *(Faz 2+)* `perception-engineer` (DOMAIN 15) + `mission-engineer` (DOMAIN 16).

## Belgeler
- [AGENTS.md](AGENTS.md): Geliştirme kuralları ve ajan sahiplikleri
- [docs/INTERFACES.md](docs/INTERFACES.md): TF ağacı, topic'ler, paketler (tek doğru kaynak)
- [docs/DECISIONS.md](docs/DECISIONS.md): Mimari kararlar

## Çalıştırma
```bash
cd ~/.gemini/antigravity/scratch/teknofest_forklift_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash

# 1. Terminal — Gazebo GUI + RViz2
ros2 launch robot_bringup sim.launch.py

# 2. Terminal — WASD / ok tuşlarıyla sürüş
ros2 run robot_control wasd_teleop
```
