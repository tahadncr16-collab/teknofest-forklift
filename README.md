# TEKNOFEST Otonom Forklift Robotu

ROS 2 Jazzy · Gazebo Harmonic · RViz2 üzerinde, modüler olarak geliştirilen otonom lojistik forklift robotu.
Uzun vadede: A→B yük taşıma, 2 eksenli kameralı lazer taretiyle balon tespiti/patlatma, yarı-otonom görev katmanı.

## Durum
- **Faz 0** ✅ Proje iskeleti, arayüz kontratı, ajan kuralları
- **Faz 1** ⏳ Temel diff-drive şasi + LiDAR / IMU / RGB-D kamera + Gazebo + RViz2 + teleop

## Belgeler
- [AGENTS.md](AGENTS.md): Geliştirme kuralları ve ajan sahiplikleri
- [docs/INTERFACES.md](docs/INTERFACES.md): TF ağacı, topic'ler, paketler (tek doğru kaynak)
- [docs/DECISIONS.md](docs/DECISIONS.md): Mimari kararlar

## Çalıştırma (Faz 1 tamamlanınca)
```bash
cd teknofest_forklift_ws
colcon build --symlink-install && source install/setup.bash
ros2 launch robot_bringup sim.launch.py
```
