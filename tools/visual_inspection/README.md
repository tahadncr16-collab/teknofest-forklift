<!--
  Amaç: Çok açılı görsel denetim araçlarının kullanım ve arayüz belgesi.
  Sahibi: visual-inspector
  Kontrat: docs/INTERFACES.md §4, §6, §7; .agents/skills/visual-inspection/SKILL.md
-->
# Görsel Denetim Araçları (`tools/visual_inspection`)

Gazebo Harmonic + ROS 2 Jazzy simülasyonunun fiziksel ve görsel doğruluğunu (teker-zemin teması, şasi dengesi, sensör yerleşimi, hareket tepkisi, RViz2 görünümü) kanıt PNG'leri ile denetler.

## Dosyalar
- `inspector_camera.sdf`: Statik, çarpışmasız, kütlesiz 1280×720 Ogre2 gözlem kamerası (`/inspector_camera/image`, 10 Hz).
- `capture.py`: Gözlem kamerasını dünyaya ekler, `/world/test_arena/set_pose` ile 5 statik açıya (`iso`, `side`, `front`, `top`, `rear`) taşır, `/front_camera/image_raw` üzerinden `onboard.png` alır, `/cmd_vel/teleop` (`TwistStamped`) ile hareket testi yapıp `iso_after_move.png` ve `top_after_move.png` çeker, isteğe bağlı olarak açık RViz2 penceresinden `rviz.png` yakalar.

## Kullanılan / Dinlenen Arayüzler
| Tür | Ad | Amaç |
|---|---|---|
| Gazebo Servisi | `/world/test_arena/set_pose` | Gözlem kamerasını pozlara taşır |
| Gazebo → ROS Bridge | `/inspector_camera/image` (`sensor_msgs/Image`) | Gözlem kamerası kareleri (geçici bridge script içinde açılıp kapatılır) |
| ROS Topic (Dinle) | `/front_camera/image_raw` (`sensor_msgs/Image`) | Robotun kendi kamerası (`onboard.png`) |
| ROS Topic (Dinle) | `/odom` (`nav_msgs/Odometry`) | Robotun anlık konumu (göreli kamera pozları ve hareket kanıtı) |
| ROS Topic (Yayınla) | `/cmd_vel/teleop` (`geometry_msgs/TwistStamped`) | 2 sn ileri (0.3 m/s) + 1 sn dönüş (0.8 rad/s) hareket testi |

## Çalıştırma
İzolasyon kurallarına göre (`docs/INTERFACES.md` §7) `ROS_DOMAIN_ID=14` ve `GZ_PARTITION=visual` ortamında çalıştırılır:

```bash
# 1. Simülasyon (+ isteğe bağlı RViz2)
ROS_DOMAIN_ID=14 GZ_PARTITION=visual ros2 launch robot_bringup sim.launch.py headless:=true rviz:=true

# 2. Başka bir terminalde görüntü yakalama
ROS_DOMAIN_ID=14 GZ_PARTITION=visual python3 tools/visual_inspection/capture.py \
  --output-dir artifacts/visual/$(date +%Y%m%d_%H%M%S) \
  --capture-rviz
```

## Çıktılar
Belirtilen `artifacts/visual/<tarih_saat>/` klasörüne aşağıdaki dosyalar yazılır:
- `iso.png`, `side.png`, `front.png`, `top.png`, `rear.png`
- `onboard.png`
- `iso_after_move.png`, `top_after_move.png`
- `rviz.png` (`--capture-rviz` ile)
- `telemetry.json` (başlangıç ve hareket sonrası `/odom` verisi ile yakalama durumu)
