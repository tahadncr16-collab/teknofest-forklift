<!--
  Amaç: robot_bringup paketi kullanım, parametre, mod ve arayüz dokümantasyonu (Faz 1b / Faz 2).
  Sahibi: qa-bringup-engineer
  Kontrat: docs/INTERFACES.md §1, §3, §4, §5, §6, §8; docs/DECISIONS.md D-011, D-013; AGENTS.md §3
-->
# robot_bringup

TEKNOFEST otonom forklift robotu (Faz 1b + Faz 2: forklift çatalı, klasik ArUco algılama, PID docking ve A→B görev orkestrasyonu) için tüm simülasyon, EKF, SLAM, Nav2 (RPP), algılama, görev ve görselleştirme alt sistemlerini tek launch komutuyla birleştiren pakettir.

## Ne yapar?
`launch/sim.launch.py` aşağıdaki alt launch dosyalarını argüman seçimlerine göre birleştirir:
1. `robot_description/launch/rsp.launch.py` — Xacro URDF'yi yükler ve `robot_state_publisher` düğümünü başlatır (`use_sim_time:=true`).
2. `robot_gazebo/launch/gazebo.launch.py` — Seçilen Gazebo Harmonic dünyasını (`test_arena.sdf`, `corridor_slalom.sdf`, `warehouse_phase2.sdf`, 500 Hz fizik) açar, `forklift_bot` modelini spawn eder ve `ros_gz_bridge` köprüsünü çalıştırır (ağır RGB-D topic'leri `lazy: true` ile yalnızca abone varken köprülenir).
3. `robot_control/launch/control.launch.py` — `joint_state_broadcaster`, `diff_drive_controller` (`enable_odom_tf: false`) ve `fork_controller` kontrolcülerini sıralı başlatır ve `twist_mux` ile `e_stop_guard` düğümlerini ayağa kaldırır.
4. `robot_navigation/launch/ekf.launch.py` — **tüm modlarda (`none`, `slam`, `nav`) varsayılan olarak** başlatılır; `/odom` + `/imu/data` füzyonu ile `/odometry/filtered` ve `odom -> base_footprint` TF üretir.
5. `nav_mode` moduna göre ek katmanlar:
   - `none`: yalnızca EKF çalışır; `rviz:=true` ise `sim.rviz` açılır.
   - `slam`: `robot_navigation/launch/slam.launch.py` başlatılır; `rviz:=true` ise `nav.rviz` açılır.
   - `nav`: `robot_navigation/launch/nav.launch.py` başlatılır; `map` argümanı boş bırakılırsa `world` dosyasının gövde adıyla `robot_navigation/maps/<stem>.yaml` otomatik aranır, yoksa `test_arena.yaml`'a düşülür. `rviz:=true` ise `nav.rviz` açılır.
   - Geçersiz `nav_mode` değeri veya bulunamayan `world` SDF dosyası verildiğinde hiçbir düğüm başlatmadan anlamlı Türkçe hata üretilir (eksik dünyada mevcut `robot_gazebo/worlds/*.sdf` listesi gösterilir).
6. Opsiyonel Faz 2 katmanları:
   - `enable_perception:=true`: `robot_perception/launch/perception.launch.py` (`use_sim_time:=true`) başlatılır.
   - `enable_mission:=true`: `robot_mission/launch/mission.launch.py` (`use_sim_time:=true`, `auto_start:=<auto_start_mission>`, opsiyonel `mission_params_file` doluysa `params_file`) başlatılır.

## Nasıl çalıştırılır?
```bash
# Varsayılan: Gazebo + kontrol + EKF + RViz2 (sim.rviz)
ros2 launch robot_bringup sim.launch.py

# SLAM modu: EKF + slam_toolbox + RViz2 (nav.rviz, Fixed Frame: map)
ros2 launch robot_bringup sim.launch.py nav_mode:=slam

# Otonom navigasyon modu (harita world adından otomatik eşleşir)
ros2 launch robot_bringup sim.launch.py nav_mode:=nav
ros2 launch robot_bringup sim.launch.py nav_mode:=nav world:=corridor_slalom.sdf

# Faz 2 tam otonom depo forklift modu (warehouse_phase2.yaml otomatik yüklenir)
ros2 launch robot_bringup sim.launch.py nav_mode:=nav world:=warehouse_phase2.sdf enable_perception:=true enable_mission:=true

# Görevi servis beklemeden otomatik başlatmak için
ros2 launch robot_bringup sim.launch.py nav_mode:=nav world:=warehouse_phase2.sdf enable_perception:=true enable_mission:=true auto_start_mission:=true

# Özel harita dosyası ile navigasyon
ros2 launch robot_bringup sim.launch.py nav_mode:=nav map:=/tam/yol/harita.yaml

# Headless otomasyon / test modu
ros2 launch robot_bringup sim.launch.py nav_mode:=nav world:=warehouse_phase2.sdf enable_perception:=true enable_mission:=true headless:=true rviz:=false

# Teleop (ayrı terminalde; öncelik 100 > docking öncelik 50 > nav öncelik 10)
ros2 run robot_control wasd_teleop
```

## Argümanlar
| Argüman | Varsayılan | Açıklama |
|---|---|---|
| `headless` | `false` | `true` ise Gazebo GUI olmadan sunucu (`-s`) modunda çalışır. |
| `rviz` | `true` | `true` ise `nav_mode` değerine uygun RViz2 profilini (`sim.rviz` / `nav.rviz`) başlatır. |
| `world` | `test_arena.sdf` | `robot_gazebo/worlds/` altındaki SDF dünya dosyası adı veya tam yolu. |
| `nav_mode` | `none` | `none` (sadece EKF), `slam` (`slam_toolbox`), veya `nav` (`map_server` + `AMCL` + `Nav2`). |
| `map` | `''` (otomatik) | Boş ise `robot_navigation/maps/<world_stem>.yaml` aranır, yoksa `test_arena.yaml` kullanılır. |
| `enable_perception` | `false` | `true` ise `robot_perception` (`pallet_detector_node`) başlatılır. |
| `enable_mission` | `false` | `true` ise `robot_mission` (`forklift_mission_node`) başlatılır. |
| `auto_start_mission` | `false` | `enable_mission:=true` iken A→B görevini servis beklemeden otomatik başlatır. |
| `mission_params_file` | `''` (varsayılan YAML) | Dolu verilirse `mission.launch.py` düğümüne `params_file` olarak iletilir; boşsa `robot_mission/config/mission.yaml` kullanılır. |

## Yayınlanan / dinlenen topic'ler
Bu paket doğrudan yeni bir düğüm başlatmaz; tüm topic'ler (`docs/INTERFACES.md` §4) alt paketler tarafından yayınlanır ve dinlenir:
- `/clock`, `/robot_description`, `/joint_states`, `/tf`, `/tf_static`
- `/scan`, `/imu/data`, `/front_camera/image_raw`, `/front_camera/depth/image_raw`, `/front_camera/points`, `/front_camera/camera_info`
- `/odom`, `/odometry/filtered`, `/map`, `/amcl_pose`, `/initialpose`, `/plan`, `/lookahead_collision_arc`
- `/global_costmap/costmap`, `/local_costmap/costmap`
- `/cmd_vel_nav_raw`, `/cmd_vel_smoothed`, `/cmd_vel/teleop`, `/cmd_vel/docking`, `/cmd_vel/nav`, `/cmd_vel/e_stop`, `/e_stop`, `/cmd_vel`
- `/fork_controller/commands`
- `/perception/pallet_pose`, `/perception/pallet_detected`, `/perception/pallet_id`, `/perception/debug_image`
- `/mission/state`, `/mission/start_pick_place` (Trigger servisi), `/mission/cancel` (Trigger servisi)

## Otomatik doğrulama
Test script'leri varsayılan olarak `ROS_DOMAIN_ID=13` ve `GZ_PARTITION=qa` izolasyonu ile çalışır ve yalnızca kendi `setsid` süreç grubunu kapatır:
```bash
# Faz 1 temel regresyon testi (build, URDF, 500 Hz fizik, lazy kamera 30 Hz, EKF, TF, hareket, e_stop)
ROS_DOMAIN_ID=13 GZ_PARTITION=qa bash tests/smoke_test.sh

# Faz 1b / D-011 Nav2 (RPP) süre eşikli slalom + haritasız sürpriz engel + /e_stop testi
ROS_DOMAIN_ID=13 GZ_PARTITION=qa bash tests/nav_smoke_test.sh

# Faz 1b hassasiyet ve stres testi
ROS_DOMAIN_ID=13 GZ_PARTITION=qa bash tests/nav_stress_test.sh

# Faz 2 uçtan uca A→B otonom forklift testi (algılama doğruluk, gerçek kaldırma, devrilmeme, bırakma)
ROS_DOMAIN_ID=13 GZ_PARTITION=qa bash tests/phase2_forklift_test.sh
```
