# robot_navigation

Faz 1 kapsamında RViz2 görselleştirme profilini ve başlatma dosyasını içerir. Faz 1b'de SLAM (`slam_toolbox`), EKF (`robot_localization`) ve Nav2 yapılandırmaları bu pakete eklenecektir.

- **Sahibi:** `control-viz-engineer`
- **Kontrat:** `docs/INTERFACES.md` §1, §3, §4

## İçerik
- `rviz/sim.rviz`: Fixed Frame `odom`; ekranlar: `Grid`, `RobotModel` (`/robot_description`, Transient Local), `TF`, `LaserScan` (`/scan`), `FrontCamera` (`/front_camera/image_raw`), `Odometry` (`/odom`).
- `launch/rviz.launch.py`: RViz2'yi `sim.rviz` ve `use_sim_time:=true` ile başlatır.

## Çalıştırma
```bash
ros2 launch robot_navigation rviz.launch.py
```

### Launch Argümanları
| Argüman | Varsayılan | Açıklama |
|---|---|---|
| `use_sim_time` | `true` | `/clock` simülasyon saatini kullan |
| `rviz_config` | `<pkg>/rviz/sim.rviz` | RViz2 profil dosya yolu |

## Dinlenen Topic'ler
| Topic | Tip | QoS |
|---|---|---|
| `/robot_description` | `std_msgs/String` | Reliable, Transient Local |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | RViz2 varsayılanı |
| `/scan` | `sensor_msgs/LaserScan` | Reliable, Volatile |
| `/front_camera/image_raw` | `sensor_msgs/Image` | Reliable, Volatile |
| `/odom` | `nav_msgs/Odometry` | Reliable, Volatile |
