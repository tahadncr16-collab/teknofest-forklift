# INTERFACES.md — Arayüz Kontratı (v0.2, Faz 1 ✅ → Faz 1b EKF/SLAM/Nav2)

> Sahibi: coordinator. Ajanlar bu dosyayı **okur**, değiştirmez. Değişiklik talebi → coordinator.

## 1. Paketler
| Paket | Tür | Sahibi | İçerik |
|---|---|---|---|
| `robot_description` | ament_cmake | sim-urdf-engineer | Xacro modeli, mesh'ler, `rsp.launch.py` |
| `robot_gazebo` | ament_cmake | sim-urdf-engineer | Dünyalar, `ros_gz_bridge` YAML, `gazebo.launch.py` (dünya + spawn + bridge) |
| `robot_control` | ament_cmake | control-viz-engineer | `controllers.yaml`, `twist_mux.yaml`, `control.launch.py`, `wasd_teleop` |
| `robot_navigation` | ament_cmake | control-viz-engineer | RViz2 profilleri (`sim.rviz`, `nav.rviz`), EKF (`ekf.yaml`, `ekf.launch.py`), SLAM (`slam_toolbox.yaml`, `slam.launch.py`), Nav2 + AMCL (`nav2_params.yaml`, `nav.launch.py`), kayıtlı haritalar (`maps/test_arena.*`) |
| `robot_perception` | ament_python / cmake | perception-engineer | Faz 2+: Klasik görsel algılama (AprilTag/ArUco, OpenCV, RGB-D/PCL palet ve hedef poz tahmini) |
| `robot_mission` | ament_python / cmake | mission-engineer | Faz 2+/4: Behavior Tree / durum makinesi, PID görsel hizalama (`/cmd_vel/docking`), çatal & Nav2 orkestrasyonu |
| `robot_bringup` | ament_cmake | qa-bringup-engineer | `sim.launch.py` (`nav_mode:=none|slam|nav`), test script'leri (`tests/smoke_test.sh`, `tests/nav_smoke_test.sh`) |

## 2. Robot geometrisi (Faz 1 başlangıç değerleri)
- Kinematik: **diferansiyel sürüş** — 2 tahrik tekeri + ön ve arka sürtünmesiz küresel sarhoş teker (caster).
- Gövde (`base_link` kutusu): 0.60 m (x) × 0.40 m (y) × 0.15 m (z), kütle 15 kg.
- Tahrik tekeri: yarıçap 0.08 m, genişlik 0.04 m, kütle 1.0 kg, teker arası (merkezden merkeze) 0.46 m, gövde merkezinin x=0 hizasında (dış teker sınırı y = ±0.25 m).
- Caster: yarıçap 0.04 m, x = ±0.22 m, sürtünme ≈ 0.
- `base_footprint` zemindedir; `base_link` onun üzerinde teker yarıçapı kadar yukarıdadır (tekerler zemine tam değer).
- **Nav2 Footprint / Yarıçap (Faz 1b):**
  - Dış dikdörtgen ayak izi (tekerler dahil 0.60 m × 0.50 m): `[[0.30, 0.25], [0.30, -0.25], [-0.30, -0.25], [-0.30, 0.25]]`.
  - Çevrel yarıçap: `sqrt(0.30² + 0.25²) ≈ 0.391 m` (dairesel yaklaşım gerekiyorsa `robot_radius: 0.40`).
  - Güvenli inflation payı (D-011 ince ayarı): `inflation_radius: 0.50`, `cost_scaling_factor: 5.0` (koridor ortasını korurken dar geçitleri kapatmaz).

## 3. TF ağacı (REP-105)
```
map                              (Faz 1b: nav_mode=slam -> slam_toolbox, nav_mode=nav -> amcl yayınlar; nav_mode=none'da yok)
└── odom                         (Faz 1b: robot_localization EKF yayınlar; diff_drive_controller enable_odom_tf=false)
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

## 4. Topic'ler ve Action'lar
| Topic / Action | Tip | Yayıncı / Sunucu | Frame / Not |
|---|---|---|---|
| `/clock` | rosgraph_msgs/Clock | ros_gz_bridge | GZ→ROS |
| `/robot_description` | std_msgs/String | robot_state_publisher | transient_local |
| `/joint_states` | sensor_msgs/JointState | joint_state_broadcaster | |
| `/tf`, `/tf_static` | tf2_msgs/TFMessage | rsp + ekf_filter_node (+ amcl / slam_toolbox) | `diff_drive_controller` TF yayınlamaz |
| `/scan` | sensor_msgs/LaserScan | ros_gz_bridge | `lidar_link`, 360°, 10 Hz, menzil 0.12–12 m |
| `/imu/data` | sensor_msgs/Imu | ros_gz_bridge | `imu_link`, 100 Hz |
| `/front_camera/image_raw` | sensor_msgs/Image | ros_gz_bridge | `front_camera_optical_link`, 640×480, 30 Hz (RGB-D sensörün renk kanalı) |
| `/front_camera/depth/image_raw` | sensor_msgs/Image | ros_gz_bridge | aynı frame, 32FC1 |
| `/front_camera/points` | sensor_msgs/PointCloud2 | ros_gz_bridge | aynı frame |
| `/front_camera/camera_info` | sensor_msgs/CameraInfo | ros_gz_bridge | |
| `/odom` | nav_msgs/Odometry | diff_drive_controller (remap) | ham teker odometrisi (`odom` → `base_footprint`, `enable_odom_tf: false`) |
| `/odometry/filtered` | nav_msgs/Odometry | `ekf_filter_node` (`robot_localization`) | EKF füzyonlu odometri (`odom` → `base_footprint`, TF yayınlar) |
| `/map` | nav_msgs/OccupancyGrid | `slam_toolbox` (`slam`) veya `map_server` (`nav`) | `map`, transient_local |
| `/amcl_pose` | geometry_msgs/PoseWithCovarianceStamped | `amcl` (`nav`) | `map` |
| `/initialpose` | geometry_msgs/PoseWithCovarianceStamped | kullanıcı / test script | `amcl` başlangıç pozu |
| `/plan` | nav_msgs/Path | Nav2 `planner_server` | `map`, global rota |
| `/lookahead_collision_arc` | nav_msgs/Path | Nav2 `controller_server` (RPP) | `odom`/`map`, RPP bakış açısı / çarpışma yayı |
| `/global_costmap/costmap` | nav_msgs/OccupancyGrid | Nav2 `global_costmap` | `map` |
| `/local_costmap/costmap` | nav_msgs/OccupancyGrid | Nav2 `local_costmap` | `odom` |
| `/cmd_vel_nav_raw` | geometry_msgs/TwistStamped | Nav2 `controller_server` + `behavior_server` | Nav2 içi ara hız komutu (asla `/cmd_vel` olmaz) |
| `/cmd_vel_smoothed` | geometry_msgs/TwistStamped | Nav2 `velocity_smoother` | Nav2 içi yumuşatılmış hız komutu |
| `/cmd_vel/teleop` | geometry_msgs/TwistStamped | `wasd_teleop` / `teleop_twist_keyboard` | twist_mux girişi, öncelik 100 |
| `/cmd_vel/docking` | geometry_msgs/TwistStamped | (Faz 2 görsel hizalama) | twist_mux girişi, öncelik 50 |
| `/cmd_vel/nav` | geometry_msgs/TwistStamped | Nav2 `collision_monitor` (Nav2'nin tek nihai çıkışı) | twist_mux girişi, öncelik 10 |
| `/cmd_vel/e_stop` | geometry_msgs/TwistStamped | `e_stop_guard` (`robot_control`) | twist_mux girişi, öncelik 255 (yalnızca `/e_stop=true` iken 0 hız basar → sıfır gecikmeli fren) |
| `/e_stop` | std_msgs/Bool | operatör | twist_mux kilidi, öncelik 250 (true = tüm sürüş girişlerini kilitle) |
| `/cmd_vel` | geometry_msgs/TwistStamped | **yalnızca `twist_mux`** | → `/diff_drive_controller/cmd_vel` |
| `/navigate_to_pose` *(Action)* | nav2_msgs/action/NavigateToPose | Nav2 `bt_navigator` | Otonom hedefe sürüş |

> **Jazzy `TwistStamped` ve `/cmd_vel` izolasyon kuralı (zorunlu):**
> - Jazzy'de `diff_drive_controller` yalnızca `TwistStamped` kabul eder; `twist_mux` (`use_stamped: true`) `/cmd_vel` topic'inin **tek yayıncısıdır**.
> - Nav2 içinde hız yayınlayan tüm düğümlerde (`controller_server`, `velocity_smoother`, `collision_monitor`, `behavior_server`) `enable_stamped_cmd_vel: true` zorunludur.
> - Nav2 hız zinciri: `controller_server` / `behavior_server` → `/cmd_vel_nav_raw` → `velocity_smoother` → `/cmd_vel_smoothed` → `collision_monitor` → `/cmd_vel/nav` → `twist_mux` → `/cmd_vel` → `diff_drive_controller`.

## 5. Kontrol, EKF, SLAM ve Nav2
- `controller_manager` güncelleme hızı: 100 Hz.
- Kontrolcüler: `joint_state_broadcaster`, `diff_drive_controller` (`base_frame_id: base_footprint`, `odom_frame_id: odom`, **`enable_odom_tf: false`**).
- Gazebo plugin'i: `gz_ros2_control/GazeboSimSystem` + `gz_ros2_control::GazeboSimROS2ControlPlugin`, parametre dosyası `$(find robot_control)/config/controllers.yaml`.
- Hız limitleri (başlangıç): lineer 0.5 m/s, açısal 1.5 rad/s.
- **EKF (`robot_localization/ekf_node`, `robot_navigation/config/ekf.yaml`):**
  - `two_d_mode: true`, `publish_tf: true`, `frequency: 30.0`, `odom_frame: odom`, `base_link_frame: base_footprint`, `world_frame: odom`, `use_sim_time: true`.
  - Girişler: `odom0: /odom` (`odom0_relative: true`, `(x, y, yaw)` poz füzyonu — `diff_drive_controller 4.43.1` twist sıçramalarından etkilenmemek için), `imu0: /imu/data` (yalnızca açısal hız `vyaw`; Gazebo IMU `orientation_covariance` sıfır olduğundan `yaw` kapalı ve **ham lineer ivmeler `ax, ay` kesinlikle füzyona dahil edilmez** — drift önlemi).
  - Canlı `/odom` ve `/imu/data` kovaryansları doğrulanır; `controllers.yaml` (`pose_covariance_diagonal`, `twist_covariance_diagonal`) ve `ekf.yaml` ile dengelenir.
  - `sim.launch.py` içinde tüm `nav_mode` değerlerinde varsayılan olarak başlatılır (`nav_mode:=none` dahil).
- **SLAM (`slam_toolbox`, `robot_navigation/config/slam_toolbox.yaml`):**
  - Online async mod (`async_slam_toolbox_node`), `base_frame: base_footprint`, `odom_frame: odom`, `map_frame: map`, `scan_topic: /scan`.
  - Kayıtlı harita yolu: `robot_navigation/maps/test_arena.yaml` + `test_arena.pgm`.
- **Nav2 + AMCL (`robot_navigation/config/nav2_params.yaml`):**
  - `map_server` kayıtlı haritayı yayınlar; `amcl` (`/scan` + TF `odom -> base_footprint`) `map -> odom` TF'ini yayınlar.
  - `controller_server` (`RegulatedPurePursuitController`, D-011/D-012), `bt_navigator`, `velocity_smoother` odometri kaynağı olarak `/odometry/filtered` kullanır; `collision_monitor` `time_before_collision: 0.45 s`, `progress_checker` `movement_time_allowance: 8.0 s`, `goal_checker` `0.03 m / 0.04 rad` (`err_xy ≤ 0.05 m`, `err_yaw ≤ 0.08 rad`, AMCL vs GT `≤ 0.10 m`).
  - `robot_navigation` launch arayüzleri:
    - `ekf.launch.py` (`use_sim_time:=true`)
    - `slam.launch.py` (`use_sim_time:=true`)
    - `nav.launch.py` (`use_sim_time:=true`, `map:=<test_arena.yaml>`)
    - `rviz.launch.py` (`use_sim_time:=true`, `rviz_config:=<sim.rviz|nav.rviz>`)

## 6. Gazebo
- Varsayılan dünya: `robot_gazebo/worlds/test_arena.sdf`, **dünya adı `test_arena`** (görsel denetim `set_pose` servisini bu adla çağırır).
- İçerik (D-011 slalom/koridor düzeni): düz zemin, 8×8 m duvarlı alan (`x,y ∈ [-4.0, +4.0]`), fizik adımı `0.002 s` (500 Hz), güneş ışığı ve doğma noktası `(0, 0)` etrafı temiz kalacak şekilde **6 sabit engel**:
  1. `obstacle_box_1` (mavi slalom kutusu): `(1.55, 0.25)`, `0.60 × 0.55 × 0.75 m`, yaw `0.20`
  2. `obstacle_cylinder_1` (kırmızı silindir): `(2.20, -1.70)`, `r=0.30, h=0.80 m`
  3. `obstacle_aisle_1` (turkuaz/yeşil raf bariyeri): `(0.20, 2.15)`, `1.20 × 0.45 × 0.85 m`, yaw `0.0`
  4. `obstacle_box_2` (yeşil kutu): `(-2.00, 1.55)`, `0.70 × 0.55 × 0.70 m`, yaw `-0.25`
  5. `obstacle_cylinder_2` (sarı slalom silindiri): `(-1.35, -0.55)`, `r=0.28, h=0.90 m`
  6. `obstacle_box_3` (turuncu/gri köşe kutusu): `(-2.20, -2.35)`, `0.75 × 0.50 × 0.65 m`, yaw `0.35`
- **İkincil uzun koridor dünyası:** `robot_gazebo/worlds/corridor_slalom.sdf` (**dünya adı `corridor_slalom`**), haritası `robot_navigation/maps/corridor_slalom.{yaml,pgm}`:
  - Boyut: **20 m × 5.0 m** (`x ∈ [-1.5, +18.5]`, `y ∈ [-2.5, +2.5]`), fizik adımı `0.002 s` (500 Hz), doğma `(0, 0, 0)` temiz, bitiş alanı `(17.4, 0.0)`.
  - **11 kademeli slalom engeli** (her geçiş ≥ 1.35 m genişlikte, kesintisiz S-kavisli slalom):
    1. `corridor_box_1` (mavi): `(2.0, +0.85)`, `0.70 × 0.70 × 0.80 m`
    2. `corridor_cyl_1` (kırmızı): `(3.7, -0.95)`, `r=0.35, h=0.85 m`
    3. `corridor_box_2` (sarı): `(5.4, +0.15)`, `0.65 × 0.75 × 0.75 m`
    4. `corridor_aisle_1` (turkuaz): `(7.2, +1.35)`, `1.10 × 0.50 × 0.90 m`
    5. `corridor_cyl_2` (yeşil): `(7.4, -1.15)`, `r=0.32, h=0.85 m`
    6. `corridor_box_3` (turuncu): `(9.3, +0.45)`, `0.75 × 0.65 × 0.75 m`, yaw `0.25`
    7. `corridor_aisle_2` (lacivert): `(11.0, -1.05)`, `1.00 × 0.45 × 0.85 m`, yaw `-0.15`
    8. `corridor_cyl_3` (kırmızı): `(12.7, +1.10)`, `r=0.35, h=0.90 m`
    9. `corridor_box_4` (mavi): `(13.9, -0.35)`, `0.65 × 0.65 × 0.75 m`, yaw `-0.20`
    10. `corridor_box_5` (yeşil): `(15.5, +0.90)`, `0.75 × 0.55 × 0.70 m`, yaw `0.20`
    11. `corridor_cyl_4` (sarı): `(15.7, -1.35)`, `r=0.30, h=0.85 m`
- `ros_gz_bridge` (`config/bridge.yaml`): ağır RGB-D kamera/derinlik/nokta bulutu topic'leri `lazy: true` ile yalnızca abone varken köprülenir (D-011).
- Dünyada gerekli sistem plugin'leri: Physics, UserCommands, SceneBroadcaster, Sensors (`ogre2`), Imu, Contact.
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

## 8. Ana çalıştırma komutları (Faz 1b)
```bash
# Varsayılan: Gazebo + kontrol + EKF + RViz2 (sim.rviz)
ros2 launch robot_bringup sim.launch.py

# SLAM modu: EKF + slam_toolbox + RViz2 (nav.rviz, Fixed Frame: map)
ros2 launch robot_bringup sim.launch.py nav_mode:=slam

# Otonom navigasyon modu: EKF + map_server + AMCL + Nav2 + RViz2 (nav.rviz, Fixed Frame: map)
ros2 launch robot_bringup sim.launch.py nav_mode:=nav

# Uzun 20 m x 5 m, 11 engelli slalom koridoru (mevcut kod değiştirilmeden)
ros2 launch robot_bringup sim.launch.py nav_mode:=nav world:=corridor_slalom.sdf map:=$(ros2 pkg prefix robot_navigation)/share/robot_navigation/maps/corridor_slalom.yaml

# Headless otomasyon / test
ros2 launch robot_bringup sim.launch.py nav_mode:=nav headless:=true rviz:=false

# Manuel sürüş (teleop öncelik 100 > nav öncelik 10)
ros2 run robot_control wasd_teleop
```
