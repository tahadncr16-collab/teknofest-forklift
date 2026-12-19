<!--
  Amaç: robot_gazebo paketinin kullanım, dünya ve köprü dokümantasyonu.
  Sahibi: sim-urdf-engineer
  Kontrat: AGENTS.md §3; docs/INTERFACES.md §1, §4, §6
-->
# robot_gazebo

TEKNOFEST otonom lojistik forklift robotunun Gazebo Harmonic simülasyon dünyaları (`test_arena`, `corridor_slalom`, `warehouse_phase2`), dinamik ArUco palet modeli (`models/aruco_pallet`), `ros_gz_bridge` sensör köprüsü ve başlatıcısı.

## Dosya Yapısı
- `worlds/test_arena.sdf` — Varsayılan `test_arena` adlı 8×8 m duvarlı, 6 sabit slalom/koridor engelli ve 500 Hz (`0.002 s`) fizik adımlı düz zemin dünyası (`ogre2` render motoru, Physics/UserCommands/SceneBroadcaster/Sensors/Imu/Contact eklentileri; bkz. D-011)
- `worlds/corridor_slalom.sdf` — İkincil `corridor_slalom` adlı 20.0×5.0 m kapalı koridor (`x ∈ [-1.5, +18.5]`, `y ∈ [-2.5, +2.5]`), 11 kademeli slalom engeli, `(17.4, 0.0)` çarpışmasız yeşil bitiş hedef pedi/hattı ve 500 Hz (`0.002 s`) fizik adımlı uzun slalom parkuru (`docs/INTERFACES.md` §6)
- `worlds/warehouse_phase2.sdf` — Faz 2 `warehouse_phase2` adlı 10.0×8.0 m depo sahnesi (`x ∈ [-2.0, +8.0]`, `y ∈ [-4.0, +4.0]`), 2 statik depo raf bloğu `(3.0, ±2.3)`, A alım bölgesi `(4.80, 0.00)` dinamik `aruco_pallet_0` + sarı çerçeveli ped ve B bırakma bölgesi `(0.50, 2.20)` çarpışmasız yeşil hedef pedi (`docs/INTERFACES.md` §6, D-013)
- `models/aruco_pallet/` — Ölçekli dinamik Euro-palet (`<static>false</static>`, `2.0 kg`, `mu=1.0`, iki `14×7.5 cm` çatal cebi, üst yük kutusu, ön `-x` yüzünde `0.10×0.10 m` `DICT_4X4_50` ArUco ID `0` etiketi ve `materials/textures/aruco_0.png`)
- `config/bridge.yaml` — `/clock` ve tüm Faz 1 sensör topic'lerinin GZ→ROS köprü tanımı (ağır RGB-D kanalları `lazy: true` ile yalnızca abone varken köprülenir; bkz. D-011)
- `launch/gazebo.launch.py` — `GZ_SIM_RESOURCE_PATH` ayarı (`models/` dahil) + `gz sim` + `forklift_bot` spawn + `parameter_bridge`

## Çalıştırma
Bu launch dosyası `/robot_description` topic'inin yayında olmasını bekler (genellikle `robot_description/launch/rsp.launch.py` veya `robot_bringup/launch/sim.launch.py` ile birlikte çalışır).

```bash
# Terminal 1: robot_state_publisher
ros2 launch robot_description rsp.launch.py use_ros2_control:=false

# Terminal 2: Gazebo (varsayılan test_arena, GUI açık)
ros2 launch robot_gazebo gazebo.launch.py

# Headless (GUI kapalı) mod:
ros2 launch robot_gazebo gazebo.launch.py headless:=true

# Faz 2 depo ve dinamik ArUco palet sahnesi:
ros2 launch robot_gazebo gazebo.launch.py \
  world:=$(ros2 pkg prefix robot_gazebo)/share/robot_gazebo/worlds/warehouse_phase2.sdf

# Uzun 20 m x 5 m, 11 engelli slalom koridoru (robot_bringup üzerinden önerilir):
ros2 launch robot_bringup sim.launch.py world:=corridor_slalom.sdf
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
