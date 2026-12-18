<!--
  Amaç: Çok açılı görsel denetim araçlarının kullanım ve arayüz belgesi (Faz 1 + Faz 1b Nav2).
  Sahibi: visual-inspector
  Kontrat: docs/INTERFACES.md §4, §5, §6, §7; docs/PHASE1B_PLAN.md (Kart 3); .agents/skills/visual-inspection/SKILL.md
-->
# Görsel Denetim Araçları (`tools/visual_inspection`)

Gazebo Harmonic + ROS 2 Jazzy simülasyonunun fiziksel, sensör ve Faz 1b otonom navigasyon (EKF + AMCL + Nav2 + RViz2) doğruluğunu kanıt PNG'leri ile denetler.

## Dosyalar
- `inspector_camera.sdf`: Statik, çarpışmasız, kütlesiz 1280×720 Ogre2 gözlem kamerası (`/inspector_camera/image`, 10 Hz).
- `capture.py`: Faz 1 temel doğrulaması — gözlem kamerasını dünyaya ekler, `/world/test_arena/set_pose` ile 5 statik açıya (`iso`, `side`, `front`, `top`, `rear`) taşır, `/front_camera/image_raw` üzerinden `onboard.png` alır, `/cmd_vel/teleop` (`TwistStamped`) ile hareket testi yapıp `iso_after_move.png` ve `top_after_move.png` çeker, isteğe bağlı `rviz.png` yakalar.
- `capture_nav.py`: Faz 1b Nav2 doğrulaması — `test_arena.pgm` haritasını keskin `map_preview.png` olarak dışa aktarır, `/initialpose` ile AMCL başlangıç pozunu `(0, 0, 0)` set eder, başlangıç 5 açı + `onboard.png` çeker, `/navigate_to_pose` ile 2 otonom hedefe (`(1.20, 0.00, 0.0)` ve `(0.50, 1.50, 1.57)`) sürüş sırasında (`rviz_nav_path.png`) ve varışta (`rviz_nav.png`) RViz2 (`nav.rviz`) ekran görüntüsü ile hareket sonrası Gazebo görüntülerini (`iso_after_move.png`, `top_after_move.png`) yakalar.

## Kullanılan / Dinlenen Arayüzler
| Tür | Ad | Amaç |
|---|---|---|
| Gazebo Servisi | `/world/test_arena/set_pose` | Gözlem kamerasını pozlara taşır |
| Gazebo → ROS Bridge | `/inspector_camera/image` (`sensor_msgs/Image`) | Gözlem kamerası kareleri (geçici bridge script içinde açılıp kapatılır) |
| ROS Topic (Dinle) | `/front_camera/image_raw` (`sensor_msgs/Image`) | Robotun kendi kamerası (`onboard.png`) |
| ROS Topic (Dinle) | `/odom`, `/odometry/filtered`, `/amcl_pose` | Robotun anlık konumu (göreli kamera pozları ve hareket kanıtı) |
| ROS Topic (Dinle) | `/plan` (`nav_msgs/Path`) | Nav2 global rotası üretildiğinde sürüş anı RViz2 yakalama tetiği |
| ROS Topic (Yayınla) | `/cmd_vel/teleop` (`geometry_msgs/TwistStamped`) | `capture.py` açık çevrim hareket testi |
| ROS Topic (Yayınla) | `/initialpose` (`geometry_msgs/PoseWithCovarianceStamped`) | `capture_nav.py` AMCL başlangıç pozu |
| ROS Action | `/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`) | `capture_nav.py` otonom hedefe sürüş |

## Çalıştırma
İzolasyon kurallarına göre (`docs/INTERFACES.md` §7) `ROS_DOMAIN_ID=14` ve `GZ_PARTITION=visual` ortamında çalıştırılır:

```bash
# Faz 1b Nav2 + RViz2 Görsel Denetim
# 1. Simülasyon + Nav2 + RViz2 (nav.rviz)
ROS_DOMAIN_ID=14 GZ_PARTITION=visual DISPLAY=:1 \
  ros2 launch robot_bringup sim.launch.py nav_mode:=nav headless:=true rviz:=true

# 2. Başka bir terminalde Faz 1b görüntü yakalama
ROS_DOMAIN_ID=14 GZ_PARTITION=visual DISPLAY=:1 \
  python3 tools/visual_inspection/capture_nav.py \
  --output-dir artifacts/visual/$(date +%Y%m%d_%H%M%S) \
  --world test_arena \
  --map-pgm src/robot_navigation/maps/test_arena.pgm
```

```bash
# Faz 1 Temel Görsel Denetim (teleop)
ROS_DOMAIN_ID=14 GZ_PARTITION=visual ros2 launch robot_bringup sim.launch.py headless:=true rviz:=true
ROS_DOMAIN_ID=14 GZ_PARTITION=visual python3 tools/visual_inspection/capture.py \
  --output-dir artifacts/visual/$(date +%Y%m%d_%H%M%S) --capture-rviz
```

## Çıktılar
Belirtilen `artifacts/visual/<tarih_saat>/` klasörüne aşağıdaki dosyalar yazılır:
- `map_preview.png` (`capture_nav.py`)
- `iso.png`, `side.png`, `front.png`, `top.png`, `rear.png`, `onboard.png`
- `rviz_nav_path.png`, `rviz_nav.png` (`capture_nav.py`) veya `rviz.png` (`capture.py --capture-rviz`)
- `iso_after_move.png`, `top_after_move.png`
- `telemetry.json` ve manuel inceleme sonrası `REPORT.md`
