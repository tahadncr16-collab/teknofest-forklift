<!--
  Amaç: robot_bringup paketi kullanım, parametre, mod ve arayüz dokümantasyonu (Faz 1b / D-011).
  Sahibi: qa-bringup-engineer
  Kontrat: docs/INTERFACES.md §1, §3, §4, §5, §6, §8; docs/DECISIONS.md D-011; AGENTS.md §3
-->
# robot_bringup

TEKNOFEST otonom forklift robotu (Faz 1b, D-011 performans ve slalom arena güncellemesi) için tüm simülasyon, EKF, SLAM, Nav2 (RPP) ve görselleştirme alt sistemlerini tek launch komutuyla birleştiren pakettir.

## Ne yapar?
`launch/sim.launch.py` aşağıdaki alt launch dosyalarını `nav_mode` seçimine göre birleştirir:
1. `robot_description/launch/rsp.launch.py` — Xacro URDF'yi yükler ve `robot_state_publisher` düğümünü başlatır (`use_sim_time:=true`).
2. `robot_gazebo/launch/gazebo.launch.py` — 6 engelli slalom/koridor düzenine sahip Gazebo Harmonic `test_arena` dünyasını (500 Hz fizik, `max_step_size: 0.002 s`) açar, `forklift_bot` modelini spawn eder ve `ros_gz_bridge` köprüsünü çalıştırır (ağır RGB-D topic'leri `lazy: true` ile yalnızca abone varken köprülenir).
3. `robot_control/launch/control.launch.py` — `joint_state_broadcaster` ve `diff_drive_controller` (`enable_odom_tf: false`, DART teker açıklığı kalibrasyonlu) kontrolcülerini sıralı başlatır ve `twist_mux` düğümünü ayağa kaldırır.
4. `robot_navigation/launch/ekf.launch.py` — **tüm modlarda (`none`, `slam`, `nav`) varsayılan olarak** başlatılır; `/odom` + `/imu/data` füzyonu ile `/odometry/filtered` ve `odom -> base_footprint` TF üretir.
5. `nav_mode` moduna göre ek katmanlar:
   - `none`: yalnızca EKF çalışır; `rviz:=true` ise `sim.rviz` açılır.
   - `slam`: `robot_navigation/launch/slam.launch.py` başlatılır; `rviz:=true` ise `nav.rviz` açılır.
   - `nav`: `robot_navigation/launch/nav.launch.py` (`map` argümanıyla, `RegulatedPurePursuitController` / RPP + `AMCL` + `collision_monitor`) başlatılır; `rviz:=true` ise `nav.rviz` açılır.
   - Geçersiz `nav_mode` değeri verildiğinde hiçbir düğüm başlatmadan anlamlı hata üretilir.

## Nasıl çalıştırılır?
```bash
# Varsayılan: Gazebo + kontrol + EKF + RViz2 (sim.rviz)
ros2 launch robot_bringup sim.launch.py

# SLAM modu: EKF + slam_toolbox + RViz2 (nav.rviz, Fixed Frame: map)
ros2 launch robot_bringup sim.launch.py nav_mode:=slam

# Otonom navigasyon modu: EKF + map_server + AMCL + Nav2 + RViz2 (nav.rviz)
ros2 launch robot_bringup sim.launch.py nav_mode:=nav

# Özel harita dosyası ile navigasyon
ros2 launch robot_bringup sim.launch.py nav_mode:=nav map:=/tam/yol/harita.yaml

# Headless otomasyon / test modu
ros2 launch robot_bringup sim.launch.py nav_mode:=nav headless:=true rviz:=false

# Farklı dünya dosyası ile (dosya adı veya tam yol)
ros2 launch robot_bringup sim.launch.py world:=test_arena.sdf

# Teleop (ayrı terminalde; öncelik 100 > nav öncelik 10)
ros2 run robot_control wasd_teleop
```

## Argümanlar
| Argüman | Varsayılan | Açıklama |
|---|---|---|
| `headless` | `false` | `true` ise Gazebo GUI olmadan sunucu (`-s`) modunda çalışır. |
| `rviz` | `true` | `true` ise `nav_mode` değerine uygun RViz2 profilini (`sim.rviz` / `nav.rviz`) başlatır. |
| `world` | `test_arena.sdf` | `robot_gazebo/worlds/` altındaki SDF dünya dosyası adı veya tam yol. |
| `nav_mode` | `none` | `none` (sadece EKF), `slam` (`slam_toolbox`), veya `nav` (`map_server` + `AMCL` + `Nav2`). |
| `map` | `robot_navigation/maps/test_arena.yaml` | `nav_mode:=nav` için `map_server` tarafından yüklenecek harita YAML dosyası. |

## Yayınlanan / dinlenen topic'ler
Bu paket doğrudan yeni bir düğüm başlatmaz; tüm topic'ler (`docs/INTERFACES.md` §4) alt paketler tarafından yayınlanır ve dinlenir:
- `/clock`, `/robot_description`, `/joint_states`, `/tf`, `/tf_static`
- `/scan`, `/imu/data`, `/front_camera/image_raw`, `/front_camera/depth/image_raw`, `/front_camera/points`, `/front_camera/camera_info`
- `/odom`, `/odometry/filtered`, `/map`, `/amcl_pose`, `/initialpose`, `/plan`, `/lookahead_collision_arc`
- `/global_costmap/costmap`, `/local_costmap/costmap`
- `/cmd_vel_nav_raw`, `/cmd_vel_smoothed`, `/cmd_vel/teleop`, `/cmd_vel/docking`, `/cmd_vel/nav`, `/cmd_vel/e_stop`, `/e_stop`, `/cmd_vel`

## Otomatik doğrulama
Test script'leri varsayılan olarak `ROS_DOMAIN_ID=13` ve `GZ_PARTITION=qa` izolasyonu ile çalışır ve yalnızca kendi `setsid` süreç grubunu kapatır:
```bash
# Faz 1 temel regresyon testi (build, URDF, 500 Hz fizik, lazy kamera 30 Hz, EKF, TF, hareket, e_stop)
ROS_DOMAIN_ID=13 GZ_PARTITION=qa bash tests/smoke_test.sh

# Faz 1b / D-011 Nav2 (RPP) süre eşikli slalom + haritasız sürpriz engel + /e_stop testi
ROS_DOMAIN_ID=13 GZ_PARTITION=qa bash tests/nav_smoke_test.sh

# Faz 1b hassasiyet ve stres testi (5 ardışık hedef AMCL/GT toleransı, haritasız kutu,
# seyirde 2 s /e_stop + 1.2 s teleop kesintisi ve ~5 Hz sürekli AMCL-GT sapma ölçümü)
ROS_DOMAIN_ID=13 GZ_PARTITION=qa bash tests/nav_stress_test.sh
```
