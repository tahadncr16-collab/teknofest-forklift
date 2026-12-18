# INTERFACES.md — Arayüz Kontratı (v0.2, Faz 1 ✅ → Faz 1b/2+ hazır)

> Sahibi: coordinator. Ajanlar bu dosyayı **okur**, değiştirmez. Değişiklik talebi → coordinator.

## 1. Paketler
| Paket | Tür | Sahibi | İçerik |
|---|---|---|---|
| `robot_description` | ament_cmake | sim-urdf-engineer | Xacro modeli, mesh'ler, `rsp.launch.py` |
| `robot_gazebo` | ament_cmake | sim-urdf-engineer | Dünyalar, `ros_gz_bridge` YAML, `gazebo.launch.py` (dünya + spawn + bridge) |
| `robot_control` | ament_cmake | control-viz-engineer | `controllers.yaml`, `twist_mux.yaml`, `control.launch.py`, `wasd_teleop` |
| `robot_navigation` | ament_cmake | control-viz-engineer | Faz 1: RViz2 profili + `rviz.launch.py`. Faz 1b: EKF (`robot_localization`), SLAM (`slam_toolbox`), Nav2 |
| `robot_perception` | ament_python / cmake | perception-engineer | Faz 2+: Klasik görsel algılama (AprilTag/ArUco, OpenCV, RGB-D/PCL palet ve hedef poz tahmini) |
| `robot_mission` | ament_python / cmake | mission-engineer | Faz 2+/4: Behavior Tree / durum makinesi, PID görsel hizalama (`/cmd_vel/docking`), çatal & Nav2 orkestrasyonu |
| `robot_bringup` | ament_cmake | qa-bringup-engineer | `sim.launch.py` (her şeyi birleştirir), test script'leri (`tests/`) |

## 2. Robot geometrisi (Faz 1 başlangıç değerleri)
- Kinematik: **diferansiyel sürüş** — 2 tahrik tekeri + ön ve arka sürtünmesiz küresel sarhoş teker (caster).
- Gövde (`base_link` kutusu): 0.60 m (x) × 0.40 m (y) × 0.15 m (z), kütle 15 kg.
- Tahrik tekeri: yarıçap 0.08 m, genişlik 0.04 m, kütle 1.0 kg, teker arası (merkezden merkeze) 0.46 m, gövde merkezinin x=0 hizasında.
- Caster: yarıçap 0.04 m, x = ±0.22 m, sürtünme ≈ 0.
- `base_footprint` zemindedir; `base_link` onun üzerinde teker yarıçapı kadar yukarıdadır (ince ayar sim-urdf'e ait, ama tekerler zemine tam değmeli).

## 3. TF ağacı (REP-105)
```
odom                         (Faz 1: diff_drive_controller yayınlar; Faz 1b: EKF devralır)
└── base_footprint           (zemin izdüşümü)
    └── base_link            (gövde merkezi)
        ├── left_wheel_link      ← left_wheel_joint  (continuous, eksen y)
        ├── right_wheel_link     ← right_wheel_joint (continuous, eksen y)
        ├── front_caster_link    (fixed)
        ├── rear_caster_link     (fixed)
        ├── lidar_link           (fixed, gövde üstü ön-orta, z ≈ gövde üstü + 0.10 m)
        ├── imu_link             (fixed, gövde merkezi)
        ├── front_camera_link    (fixed, gövde ön yüzü, hafif aşağı bakar)
        │   └── front_camera_optical_link (fixed, REP-103 optik: z ileri, x sağ, y aşağı)
        ├── forklift_mount_link  (fixed, gövde ön yüzü alt-orta; Faz 2 çatal buraya bağlanır, Faz 1'de görselsiz)
        └── turret_mount_link    (fixed, gövde üstü arka-orta; Faz 3 taret buraya bağlanır, Faz 1'de görselsiz)
```
Joint isimleri sabittir: `left_wheel_joint`, `right_wheel_joint`. `ros2_control.xacro` bu isimleri kullanır.

## 4. Topic'ler
| Topic | Tip | Yayıncı | Frame / Not |
|---|---|---|---|
| `/clock` | rosgraph_msgs/Clock | ros_gz_bridge | GZ→ROS |
| `/robot_description` | std_msgs/String | robot_state_publisher | transient_local |
| `/joint_states` | sensor_msgs/JointState | joint_state_broadcaster | |
| `/tf`, `/tf_static` | tf2_msgs/TFMessage | rsp + diff_drive_controller | |
| `/scan` | sensor_msgs/LaserScan | ros_gz_bridge | `lidar_link`, 360°, 10 Hz, menzil 0.12–12 m |
| `/imu/data` | sensor_msgs/Imu | ros_gz_bridge | `imu_link`, 100 Hz |
| `/front_camera/image_raw` | sensor_msgs/Image | ros_gz_bridge | `front_camera_optical_link`, 640×480, 30 Hz (RGB-D sensörün renk kanalı) |
| `/front_camera/depth/image_raw` | sensor_msgs/Image | ros_gz_bridge | aynı frame, 32FC1 |
| `/front_camera/points` | sensor_msgs/PointCloud2 | ros_gz_bridge | aynı frame |
| `/front_camera/camera_info` | sensor_msgs/CameraInfo | ros_gz_bridge | |
| `/odom` | nav_msgs/Odometry | diff_drive_controller (remap) | `odom` → `base_footprint` |
| `/cmd_vel/teleop` | geometry_msgs/TwistStamped | teleop_twist_keyboard (`stamped:=true`) | twist_mux girişi, öncelik 100 |
| `/cmd_vel/docking` | geometry_msgs/TwistStamped | (Faz 2 görsel hizalama) | twist_mux girişi, öncelik 50 |
| `/cmd_vel/nav` | geometry_msgs/TwistStamped | (Faz 1b Nav2) | twist_mux girişi, öncelik 10 |
| `/e_stop` | std_msgs/Bool | operatör | twist_mux kilidi, öncelik 255 (true = dur) |
| `/cmd_vel` | geometry_msgs/TwistStamped | twist_mux çıkışı | → `/diff_drive_controller/cmd_vel` |

> Jazzy'de `diff_drive_controller` yalnızca `TwistStamped` kabul eder. twist_mux'un kurulu sürümü stamped çıkışı desteklemiyorsa control-viz-engineer bunu raporlar ve `twist_stamper` ara düğümü önerir (kontrat değişikliği coordinator onaylı).

## 5. Kontrol
- `controller_manager` güncelleme hızı: 100 Hz.
- Kontrolcüler: `joint_state_broadcaster`, `diff_drive_controller` (`base_frame_id: base_footprint`, `odom_frame_id: odom`, `enable_odom_tf: true` — Faz 1b'de EKF ile `false` olacak).
- Gazebo plugin'i: `gz_ros2_control/GazeboSimSystem` + `gz_ros2_control::GazeboSimROS2ControlPlugin`, parametre dosyası `$(find robot_control)/config/controllers.yaml`.
- Hız limitleri (başlangıç): lineer 0.5 m/s, açısal 1.5 rad/s.

## 6. Gazebo
- Varsayılan dünya: `robot_gazebo/worlds/test_arena.sdf`, **dünya adı `test_arena`** (görsel denetim `set_pose` servisini bu adla çağırır).
- İçerik: düz zemin, ~8×8 m duvarlı alan, 3–4 basit engel (kutu/silindir), güneş ışığı.
- Dünyada gerekli sistem plugin'leri: Physics, UserCommands, SceneBroadcaster, Sensors (`ogre2`), Imu, Contact (gerekirse).
- Spawn: `ros_gz_sim create -topic robot_description -name forklift_bot -z 0.0x`.
- Robot model adı: **`forklift_bot`**.

## 7. Paralel test izolasyonu
| Ajan | ROS_DOMAIN_ID | GZ_PARTITION |
|---|---|---|
| sim-urdf-engineer | 11 | sim_urdf |
| control-viz-engineer | 12 | control_viz |
| qa-bringup-engineer | 13 | qa |
| visual-inspector | 14 | visual |
| perception-engineer | 15 | perception |
| mission-engineer | 16 | mission |
| kullanıcı (manuel) | 0 (varsayılan) | — |

## 8. Ana çalıştırma komutu (hedef)
```bash
ros2 launch robot_bringup sim.launch.py            # Gazebo GUI + RViz2
ros2 launch robot_bringup sim.launch.py headless:=true rviz:=false
ros2 run robot_control wasd_teleop                 # WASD / ok tuşları (TwistStamped + use_sim_time)
# Alternatif (standart):
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p use_sim_time:=true -r cmd_vel:=/cmd_vel/teleop
```
