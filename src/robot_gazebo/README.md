<!--
  Amaç: robot_gazebo paketinin kullanım, dünya ve köprü dokümantasyonu.
  Sahibi: sim-urdf-engineer
  Kontrat: AGENTS.md §3; docs/INTERFACES.md §1, §4, §6
-->
# robot_gazebo

TEKNOFEST otonom lojistik forklift robotunun Gazebo Harmonic simülasyon dünyası (`test_arena`), `ros_gz_bridge` sensör köprüsü ve başlatıcısı.

## Dosya Yapısı
- `worlds/test_arena.sdf` — `test_arena` adlı 8×8 m duvarlı, 6 sabit slalom/koridor engelli ve 500 Hz (`0.002 s`) fizik adımlı düz zemin dünyası (`ogre2` render motoru, Physics/UserCommands/SceneBroadcaster/Sensors/Imu/Contact eklentileri; bkz. D-011)
- `config/bridge.yaml` — `/clock` ve tüm Faz 1 sensör topic'lerinin GZ→ROS köprü tanımı (ağır RGB-D kanalları `lazy: true` ile yalnızca abone varken köprülenir; bkz. D-011)
- `launch/gazebo.launch.py` — `GZ_SIM_RESOURCE_PATH` ayarı + `gz sim` + `forklift_bot` spawn + `parameter_bridge`

## Çalıştırma
Bu launch dosyası `/robot_description` topic'inin yayında olmasını bekler (genellikle `robot_description/launch/rsp.launch.py` veya `robot_bringup/launch/sim.launch.py` ile birlikte çalışır).

```bash
# Terminal 1: robot_state_publisher
ros2 launch robot_description rsp.launch.py use_ros2_control:=false

# Terminal 2: Gazebo (GUI açık)
ros2 launch robot_gazebo gazebo.launch.py

# Veya headless (GUI kapalı) mod:
ros2 launch robot_gazebo gazebo.launch.py headless:=true
```

## Köprülenen Topic'ler (GZ → ROS)
| ROS 2 Topic | ROS 2 Tipi | Gazebo Topic | Lazy |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | `/clock` | `false` |
| `/scan` | `sensor_msgs/msg/LaserScan` | `/scan` | `false` |
| `/imu/data` | `sensor_msgs/msg/Imu` | `/imu/data` | `false` |
| `/front_camera/image_raw` | `sensor_msgs/msg/Image` | `/front_camera/image` | `true` |
| `/front_camera/depth/image_raw` | `sensor_msgs/msg/Image` | `/front_camera/depth_image` | `true` |
| `/front_camera/points` | `sensor_msgs/msg/PointCloud2` | `/front_camera/points` | `true` |
| `/front_camera/camera_info` | `sensor_msgs/msg/CameraInfo` | `/front_camera/camera_info` | `true` |

## Launch Parametreleri
- `world` (varsayılan: `worlds/test_arena.sdf`) — Yüklenecek SDF dünya dosyası yolu.
- `headless` (varsayılan: `false`) — `true` olduğunda `gz sim -r -s` (sunucu-yalnız) modunda çalışır.
