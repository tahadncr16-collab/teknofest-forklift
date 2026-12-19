<!--
  Amaç: Çok açılı görsel denetim araçlarının kullanım ve arayüz belgesi (Faz 1 + Faz 1b D-011 RPP Slalom + Faz 2 Forklift A→B).
  Sahibi: visual-inspector
  Kontrat: docs/INTERFACES.md §4, §5, §6, §7; docs/DECISIONS.md (D-011, D-013); .agents/skills/visual-inspection/SKILL.md
-->
# Görsel Denetim Araçları (`tools/visual_inspection`)

Gazebo Harmonic + ROS 2 Jazzy simülasyonunun fiziksel, sensör, Faz 1b / D-011 6 engelli slalom arena otonom navigasyon ve Faz 2 otonom forklift (A→B palet alma, ArUco + RGB-D algılama, PID docking, yüklü taşıma ve yeşil B pedine bırakma) doğruluğunu kanıt PNG'leri ile denetler.

## Dosyalar
- `inspector_camera.sdf`: Statik, çarpışmasız, kütlesiz 1280×720 Ogre2 gözlem kamerası (`/inspector_camera/image`, 10 Hz).
- `capture.py`: Faz 1 temel doğrulaması + ortak kamera ve PID-izoleli RViz2 yakalama yardımcıları (`find_rviz_pid_in_pgid`, `capture_rviz_screenshot`). Gözlem kamerasını dünyaya ekler, `/world/test_arena/set_pose` ile 5 statik açıya (`iso`, `side`, `front`, `top`, `rear`) taşır, `/front_camera/image_raw` üzerinden `onboard.png` alır, `/cmd_vel/teleop` (`TwistStamped`) ile hareket testi yapıp `iso_after_move.png` ve `top_after_move.png` çeker.
- `capture_nav.py`: Faz 1b / D-011 6 engelli slalom arena + RPP doğrulaması — `test_arena.pgm` haritasını keskin `map_preview.png` olarak dışa aktarır, `/initialpose` ile AMCL başlangıç pozunu `(0, 0, 0)` set eder, başlangıç 5 açı + `onboard.png` çeker, `/navigate_to_pose` ile 2 slalom hedefine (`(0,0) -> (2.80, 0.00, yaw=0.0)` ön slalom ve `(2.80, 0.00) -> (-2.60, 0.00, yaw=3.14)` uzun slalom) sürüş sırasında (`/plan` + `/lookahead_collision_arc` aktifken `rviz_nav_path.png`) ve varışta (`rviz_nav.png`) yalnızca `--rviz-pid` / `--sim-pgid` ile eşleşen RViz2 (`nav.rviz`) penceresini, ardından hareket sonrası Gazebo görüntülerini (`iso_after_move.png`, `top_after_move.png`) yakalar.
- `capture_phase2.py`: Faz 2 otonom forklift (`warehouse_phase2`) görsel doğrulaması — `warehouse_phase2.pgm` → `map_preview.png` üretir, gözlem kamerasını `warehouse_phase2` dünyasına (`/world/warehouse_phase2/set_pose`) ekler, başlangıç statik açılarını (`iso_start.png`, `side_fork.png`) çeker, `/initialpose (0, 0, 0)` set edip `/mission/start_pick_place` servisini çağırır ve `/mission/state` + Gazebo GT (`/world/warehouse_phase2/dynamic_pose/info`) üzerinden kritik anları yakalar:
  - `ALIGN_AND_DOCK`: `/perception/debug_image` → `perception_debug.png` + Gazebo ön-yanaşma dış açı `dock_iso.png` + PID-izoleli `rviz_docking.png`
  - `LIFT_AND_BACKOUT` / `TRANSPORT` (palet çatalda havada): yakın yan/izometrik `carry_side.png`, `carry_iso.png` + `rviz_transport.png`
  - `DONE` (yeşil B pedine bırakma ve temiz geri çekilme): `drop_iso.png`, `drop_top.png`
  - `--auto-start` bayrağı verildiğinde `auto_start_mission:=true` ile tam otonom soğuk başlangıç (`/initialpose` veya servis çağrısı yapmadan) izlenir.
- `capture_phase2_1.py`: Faz 2.1 iki senaryolu görsel denetim yakalayıcı (PGID izolasyonlu):
  - `--scenario misaligned`: Kaçık palet (`set_pose`, varsayılan `+0.12 m, -15°`) üzerinde `misaligned_initial_iso.png`, `misaligned_realign_iso.png`, `misaligned_onboard.png`, `misaligned_aligned_front.png`, `misaligned_lifted_side.png` + `telemetry_misaligned.json`.
  - `--scenario loaded`: 5.0 kg test paleti + `fork_carry=0.130 m` override + haritasız sürpriz engel `(2.00, 0.90)` + 1.5 s `/e_stop` senaryosunda `loaded_lift_side.png`, `loaded_transport_obstacle_iso.png`, `loaded_transport_top.png`, `loaded_drop_iso.png` + `telemetry_loaded.json`.

## Kullanılan / Dinlenen Arayüzler
| Tür | Ad | Amaç |
|---|---|---|
| Gazebo Servisi | `/world/<world>/set_pose` | Gözlem kamerasını pozlara taşır (`test_arena` veya `warehouse_phase2`) |
| Gazebo Topic (Dinle) | `/world/warehouse_phase2/dynamic_pose/info` | `capture_phase2.py` için `forklift_bot` ve `aruco_pallet_0` gerçek (GT) poz ve eğim takibi |
| Gazebo → ROS Bridge | `/inspector_camera/image` (`sensor_msgs/Image`) | Gözlem kamerası kareleri (geçici bridge kendi PGID'sinde açılıp kapatılır) |
| ROS Topic (Dinle) | `/front_camera/image_raw` (`sensor_msgs/Image`) | Robotun kendi kamerası (`onboard.png`) |
| ROS Topic (Dinle) | `/perception/debug_image`, `/perception/pallet_pose`, `/perception/pallet_detected`, `/perception/pallet_id` | Faz 2 ArUco + RGB-D algılama debug karesi ve tespit durumu |
| ROS Topic (Dinle) | `/mission/state`, `/joint_states`, `/imu/data` | Faz 2 görev durum geçişleri, `fork_carriage_joint` yüksekliği ve IMU eğim telemetrisi |
| ROS Servis | `/mission/start_pick_place` (`std_srvs/Trigger`) | `capture_phase2.py` A→B otonom forklift görev başlatıcı |
| ROS Topic (Dinle) | `/odom`, `/odometry/filtered`, `/amcl_pose` | Robotun anlık konumu (göreli kamera pozları ve hareket kanıtı) |
| ROS Topic (Dinle) | `/scan` (`sensor_msgs/LaserScan`) | Slalom boyunca minimum engel mesafesi telemetrisi (`min_scan_m`) |
| ROS Topic (Dinle) | `/plan` (`nav_msgs/Path`) | Nav2 global rotası üretildiğinde sürüş anı RViz2 yakalama tetiği |
| ROS Topic (Dinle) | `/lookahead_collision_arc` (`nav_msgs/Path`) | RPP ileri bakış / çarpışma yayı aktiflik doğrulaması ve RViz2 yakalama zamanlaması |
| ROS Topic (Yayınla) | `/cmd_vel/teleop` (`geometry_msgs/TwistStamped`) | `capture.py` açık çevrim hareket testi |
| ROS Topic (Yayınla) | `/initialpose` (`geometry_msgs/PoseWithCovarianceStamped`) | `capture_nav.py` AMCL başlangıç pozu |
| ROS Action | `/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`) | `capture_nav.py` otonom slalom sürüşü |

## Çalıştırma (PGID ve PID İzolasyonlu)
İzolasyon kurallarına göre (`docs/INTERFACES.md` §7) `ROS_DOMAIN_ID=14` ve `GZ_PARTITION=visual` ortamında çalıştırılır. Kullanıcının açık olabilecek `ROS_DOMAIN_ID=0` simülasyonuna dokunmamak için `setsid` ile ayrı PGID açılır, RViz2 yakalama `--sim-pgid` (veya `--rviz-pid`) ile sınırlandırılır ve temizlik yalnızca `kill -TERM -$SIM_PGID` ile yapılır:

```bash
# Faz 2 Otonom Forklift (A→B Palet Alma-Taşıma-Bırakma) Görsel Denetim
setsid env ROS_DOMAIN_ID=14 GZ_PARTITION=visual DISPLAY=:1 \
  ros2 launch robot_bringup sim.launch.py \
  nav_mode:=nav world:=warehouse_phase2.sdf \
  enable_perception:=true enable_mission:=true \
  headless:=true rviz:=true &
SIM_PGID=$!

ROS_DOMAIN_ID=14 GZ_PARTITION=visual DISPLAY=:1 \
  python3 tools/visual_inspection/capture_phase2.py \
  --output-dir artifacts/visual/$(date +%Y%m%d_%H%M%S) \
  --world warehouse_phase2 \
  --map-pgm src/robot_navigation/maps/warehouse_phase2.pgm \
  --sim-pgid "$SIM_PGID"

# Yalnızca kendi başlattığın PGID'yi kapat (asla global pkill kullanma!)
kill -TERM -- -"$SIM_PGID"
```

```bash
# Faz 1b / D-011 6 Engelli Slalom + RPP Görsel Denetim
setsid env ROS_DOMAIN_ID=14 GZ_PARTITION=visual DISPLAY=:1 \
  ros2 launch robot_bringup sim.launch.py nav_mode:=nav headless:=true rviz:=true &
SIM_PGID=$!

ROS_DOMAIN_ID=14 GZ_PARTITION=visual DISPLAY=:1 \
  python3 tools/visual_inspection/capture_nav.py \
  --output-dir artifacts/visual/$(date +%Y%m%d_%H%M%S) \
  --world test_arena \
  --map-pgm src/robot_navigation/maps/test_arena.pgm \
  --sim-pgid "$SIM_PGID"

# Yalnızca kendi başlattığın PGID'yi kapat (asla global pkill kullanma!)
kill -TERM -"$SIM_PGID"
```

```bash
# Faz 1 Temel Görsel Denetim (teleop)
ROS_DOMAIN_ID=14 GZ_PARTITION=visual ros2 launch robot_bringup sim.launch.py headless:=true rviz:=true
ROS_DOMAIN_ID=14 GZ_PARTITION=visual python3 tools/visual_inspection/capture.py \
  --output-dir artifacts/visual/$(date +%Y%m%d_%H%M%S) --capture-rviz
```

## Çıktılar
Belirtilen `artifacts/visual/<tarih_saat>/` klasörüne aşağıdaki dosyalar yazılır:
- **Faz 2.1 (`capture_phase2_1.py`):** `misaligned_initial_iso.png`, `misaligned_realign_iso.png`, `misaligned_onboard.png`, `misaligned_aligned_front.png`, `misaligned_lifted_side.png`, `loaded_lift_side.png`, `loaded_transport_obstacle_iso.png`, `loaded_transport_top.png`, `loaded_drop_iso.png`, `telemetry_misaligned.json`, `telemetry_loaded.json`
- **Faz 2 (`capture_phase2.py`):** `map_preview.png`, `iso_start.png`, `side_fork.png`, `perception_debug.png`, `dock_iso.png`, `rviz_docking.png`, `carry_side.png`, `carry_iso.png`, `rviz_transport.png`, `drop_iso.png`, `drop_top.png`, `telemetry.json`
- **Faz 1 / 1b (`capture.py`, `capture_nav.py`):** `map_preview.png`, `iso.png`, `side.png`, `front.png`, `top.png`, `rear.png`, `onboard.png`, `rviz_nav_path.png`, `rviz_nav.png` / `rviz.png`, `iso_after_move.png`, `top_after_move.png`, `telemetry.json`
- Manuel inceleme sonrası: `REPORT.md`
