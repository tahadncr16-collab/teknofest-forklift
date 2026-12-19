<!--
  Amaç: robot_description paketinin kullanım, mimari ve arayüz dokümantasyonu.
  Sahibi: sim-urdf-engineer
  Kontrat: AGENTS.md §3; docs/INTERFACES.md §1, §2, §3, §4
-->
# robot_description

TEKNOFEST otonom lojistik forklift robotunun (Faz 1 diferansiyel sürüşlü temel şasi + Faz 2 arka karşı ağırlık, çift yan raylı mast ve prizmatik çatal mekanizması) modüler URDF/Xacro tanımı ve `robot_state_publisher` başlatıcısı.

## Dosya Yapısı
- `urdf/robot.urdf.xacro` — Ana birleştirme dosyası (`use_ros2_control` argümanlı)
- `urdf/properties.xacro` — Tüm geometrik ölçüler, kütleler, sürtünme, sensör ve Faz 2 forklift/karşı ağırlık sabitleri
- `urdf/inertial_macros.xacro` — Kutu, silindir ve küre için analitik atalet makroları
- `urdf/base.xacro` — `base_footprint` → `base_link` şasi tanımı
- `urdf/wheels.xacro` — `left_wheel_link`, `right_wheel_link` (`mu=1.2`), `front_caster_link`, `rear_caster_link` (`mu=0.001`)
- `urdf/sensors.xacro` — 2D LiDAR (`gpu_lidar`), IMU (`imu`) ve ön RGB-D kamera (`rgbd_camera`); Gazebo GUI render yükünü azaltmak için `<visualize>false</visualize>` (bkz. D-011)
- `urdf/mounts.xacro` — Faz 2 (`forklift_mount_link`) ve Faz 3 (`turret_mount_link`) görselsiz montaj çerçeveleri
- `urdf/forklift.xacro` — Faz 2 forklift mekanizması (D-013): `counterweight_link` (`8.0 kg @ x=-0.25`), çift yan raylı açık merkezli `fork_mast_link` (`z_world = 0.050..0.275 m < 0.300 m` LiDAR altı, %0 kamera örtmesi) ve `fork_carriage_link` ← `fork_carriage_joint` (`prismatic`, `0.00..0.18 m`, `150 N`, `0.15 m/s`, `mu=1.2`)
- `urdf/ros2_control.xacro` — *(Sahiplik: `control-viz-engineer`, bkz. D-004)*
- `launch/rsp.launch.py` — Xacro'yu derleyip `robot_state_publisher` düğümünü başlatır

## Çalıştırma
```bash
# Tam model (ros2_control dahil, varsayılan)
ros2 launch robot_description rsp.launch.py

# Bağımsız URDF/sensör testi (ros2_control.xacro olmadan)
ros2 launch robot_description rsp.launch.py use_ros2_control:=false
```

## Yayınlanan Topic'ler
| Topic | Tip | Açıklama |
|---|---|---|
| `/robot_description` | `std_msgs/String` (`transient_local`) | Derlenmiş URDF XML |
| `/tf_static` | `tf2_msgs/TFMessage` | Sabit link dönüşümleri |
| `/tf` | `tf2_msgs/TFMessage` | Hareketli eklem dönüşümleri (`/joint_states` geldikçe) |

## Launch Parametreleri
- `use_sim_time` (varsayılan: `true`) — Gazebo `/clock` saatinin kullanımı.
- `use_ros2_control` (varsayılan: `true`) — `ros2_control.xacro` dosyasının dahil edilip edilmeyeceği.
