# DECISIONS.md — Mimari Karar Kaydı

Her karar: tarih, karar, gerekçe, etkilediği yer. Sahibi: coordinator.

## D-001 (2026-12-18) Fazlı geliştirme
Faz 1 temel şasi + sensörler → Faz 1b SLAM/EKF/Nav2 → Faz 2 forklift → Faz 3 taret + balon → Faz 4 yarı-otonom görev katmanı.
Gerekçe: Önce ajan sisteminin işleyişini basit ve doğrulanabilir bir hedefte görmek.

## D-002 Diferansiyel sürüş + 2 caster
Gerekçe: Yerinde dönüş yük hizalamayı kolaylaştırır; Nav2 + `diff_drive_controller` Gazebo Harmonic'te en kararlı ikili; 4 teker skid-steer Gazebo'da sürtünme kaynaklı titreme üretir.

## D-003 Modüler montaj noktaları baştan
`forklift_mount_link` ve `turret_mount_link` Faz 1'de görselsiz olarak var. Gerekçe: Faz 2/3 eklentileri mevcut TF ağacını bozmadan bağlanır.

## D-004 `ros2_control.xacro` sahipliği control-viz-engineer'da
Gerekçe: Joint arayüzleri ve controller YAML'ı aynı elde olmalı; sim-urdf sadece include eder. Ajan çakışmasını önler.

## D-005 twist_mux öncelik zinciri
E-stop (255) > teleop (100) > docking (50) > nav (10). Yarı-otonom çalışmanın temelidir.

## D-006 Git yalnızca coordinator'da
Ajanlar commit atmaz; coordinator doğrulanmış işi Conventional Commits ile kaydeder (`feat(description): ...`).

## D-007 LiDAR yerleşimi (geçici)
Faz 1'de gövde üstü ön-orta. Faz 3'te taret LiDAR'ın arka sektörünü kapatabilir; o fazda yeniden değerlendirilecek (gerekirse LiDAR ön tampon seviyesine iner ve arka sektör maskelenir).

## D-008 Ajan modelleri
coordinator: Gemini Neon (High) — Faz 0'ı Claude Opus 5.5 kurdu, kota nedeniyle devredildi (bkz. `docs/PHASE1_PLAN.md`) · Tüm aktif işçi ajanlar performans ve mimari kalite için **High** katmanında çalıştırılır (2026-12-19, Faz 2+ tam 6 işçi kadrosu):
- `sim-urdf-engineer`: Gemini Neon (High) — URDF/Xacro ve Gazebo dünya/model fiziği
- `control-viz-engineer`: Gemini Helium (High) — `ros2_control`, `twist_mux`, EKF/SLAM/Nav2/RViz2
- `perception-engineer`: Gemini Helium (High) — klasik OpenCV/ArUco + RGB-D derinlik algılama (`src/robot_perception/`)
- `mission-engineer`: Gemini Neon (High) — PID visual docking, çatal ve görev durum makinesi (`src/robot_mission/`)
- `qa-bringup-engineer`: Gemini Helium (High) — birleşik launch (`robot_bringup`) ve otomatik QA/stres testleri (`tests/`)
- `visual-inspector`: Gemini Neon (High) — çok açılı Gazebo/RViz2 görsel denetimi (`tools/visual_inspection/`)

## D-009 (2026-12-18) AI'sız (klasik deterministik) tam otonom mimari
Tam otonom forklift sistemi varsayılan olarak derin öğrenme (AI) olmadan, klasik ve deterministik robotik algoritmalarla kurulur:
- Haritalama & Konumlandırma (Faz 1b): `robot_localization` (EKF: teker odom + IMU), `slam_toolbox`, `AMCL`.
- Navigasyon (Faz 1b): `Nav2` (costmap + global/local planner + recovery).
- Algılama (Faz 2–3): AprilTag/ArUco 6-DoF poz kestirimi, OpenCV + RGB-D derinlik/PCL geometri ve HSV renk segmentasyonu.
- Kontrol & Görev (Faz 2–4): `ros2_control` çatal/taret kontrolcüleri, PID görsel hizalama (`/cmd_vel/docking`), `BehaviorTree.CPP` veya `py_trees` durum makinesi.
Gerekçe: Yarışma ve depo ortamında daha düşük gecikme, öngörülebilir davranış, kolay hata ayıklama ve donanım bağımsızlığı. Derin öğrenme yalnızca klasik yöntemin yetmediği kanıtlanan işaretsiz/değişken nesne sınıflandırması gerekirse Coordinator onayıyla opsiyonel düğüm olarak eklenir.

## D-010 (2026-12-18) Ekip genişletmesi: `perception-engineer` ve `mission-engineer`
Faz 2 ve sonrası için iki yeni uzman ajan rolü tanımlandı:
- `perception-engineer` (`src/robot_perception/`, `ROS_DOMAIN_ID=15`, `GZ_PARTITION=perception`) — klasik görsel/derinlik algılama.
- `mission-engineer` (`src/robot_mission/`, `ROS_DOMAIN_ID=16`, `GZ_PARTITION=mission`) — görsel hizalama, görev ağacı ve sistem orkestrasyonu.
Gerekçe: Mevcut 4 işçinin kapsamını dağıtmadan tek sorumluluk ve sıfır dosya çakışması kuralını korumak. Faz 1b mevcut 5'li kadroyla (coordinator + 4 işçi) yürütülür; yeni roller Faz 2'de devreye alınır.

## D-011 (2026-12-19) Faz 1b Performans, Mimari ve Slalom Arena İyileştirmesi
Baş mühendis (coordinator) kod tabanı denetimi sonucunda şu deterministik performans ve navigasyon iyileştirmeleri kararlaştırıldı:
- **Gazebo / Köprü Performansı:** `ros_gz_bridge` içinde ağır kamera/derinlik/nokta bulutu topic'lerine (`lazy: true`) eklenir (abone yokken sıfır serileştirme maliyeti); `test_arena.sdf` fizik adımı `0.002 s` (500 Hz, 100 Hz kontrolcü/IMU'nun 5 katı) ile RTF ~%75 → ~%95+ hedeflenir; `sensors.xacro` gereksiz Gazebo içi `<visualize>false</visualize>` yapılır; teker/caster SDF sürtünme çevirisi doğrulanır.
- **Nav2 Kontrolcü Yükseltmesi:** Klasik DWB yerine diferansiyel sürüşte çok daha düşük CPU'lu, titreşimsiz ve dar koridor dostu deterministik `RegulatedPurePursuitController` (RPP) kullanılır; `collision_monitor` `time_before_collision: 0.45 s`, `progress_checker` `movement_time_allowance: 6.0 s`, `inflation_radius: 0.50 m` + `cost_scaling_factor: 5.0` ile gereksiz erken duraksama ve 12 sn'lik recovery kilidi giderilir.
- **Slalom `test_arena` Düzeni:** 4 köşe engeli yerine doğma noktası `(0,0)` temiz kalacak şekilde 6 kademeli engel (slalom + depo koridoru düzeni) yerleştirilir; robot her ana yönde gerçek, akıcı engelden kaçınma manevrası yapmak zorunda kalır.

## D-012 (2026-12-19) Faz 1b Stres Testi & Hassasiyet Kalibrasyonu (5/5)
Faz 2 öncesinde 5 kabul kriteri (`tests/nav_stress_test.sh`) için veri tabanlı kontrol & AMCL kalibrasyonu yapıldı:
- **Hedef hassasiyeti (`≤ 0.05 m`, `≤ 0.08 rad`):** `goal_checker` (`0.03 m / 0.04 rad`), RPP yaklaşma hızı (`min_approach_linear_velocity: 0.04`, `approach_velocity_scaling_dist: 0.55`), `rotate_to_heading_angular_vel: 0.35 rad/s` ve eşlenmiş `angular.z.max_deceleration: -5.0 rad/s²` (`controllers.yaml` + `velocity_smoother`) ile açısal aşım kesildi → 5/5 hedefte GT hata `1.7–2.4 cm` / `0.017–0.042 rad`.
- **AMCL doğruluğu (`≤ 0.10 m` tüm tur boyunca):** `alpha1..5: 0.04/0.06`, `update_min_d/a: 0.03`, `max_beams: 120`, `particles: 1000–3000`, `sigma_hit: 0.05`, `z_hit: 0.90` → 682 örnekte `/amcl_pose` vs GT `max = 0.064 m`, `ort = 0.016 m` (TF `ort = 0.0062 m`).
- **E-stop (2 s) + teleop kesintisi:** `progress_checker.movement_time_allowance: 8.0 s` ile `2 s /e_stop` + `1.2 s /cmd_vel/teleop` sonrası görev kilitlenmeden ve 0 recovery ile devam eder.

## D-013 (2026-12-19) Faz 2 Forklift Mekanizması, Gerçek Temas Fiziği ve Klasik ArUco/RGB-D Docking
Faz 2 otonom yük alma-taşıma-bırakma mimarisi (D-003, D-005, D-009, D-010 uyumlu):
- **Çift yan raylı (open-center) mast + alçak profil:** Mast rayları `y = ±0.165 m` kenarlarda, üst sınırı `z_world = 0.275 m` (`lidar_link` `z = 0.300 m` altında). Böylece 360° LiDAR kör noktası oluşmaz ve `front_camera_link` (`z = 0.155 m`) raylar arasındaki 30.5 cm pencereden engelsiz görür.
- **Karşı ağırlık ve gerçek temas fiziği:** Arka karşı ağırlık (`8.0 kg @ x = -0.25 m`) yüklü frenlemede öne devrilmeyi engeller; çatal-palet etkileşiminde yalnızca gerçek sürtünme (`mu = 1.2`) ve cep geometrisi kullanılır ("manyetik/yapıştırma" hilesi yasaktır). Yüklü palet taşırken (`CARRY = 0.10 m`) yük üstü `z ≈ 0.26 m < 0.30 m` kalarak LiDAR'ı kapatmaz.
- **Klasik ArUco + RGB-D füzyonu (`robot_perception`):** Kurulu `OpenCV 4.6` `cv2.aruco` (`DICT_4X4_50`) + `solvePnP` + `/front_camera/depth/image_raw` ROI medyan derinlik doğrulaması kullanılır (ek paket gerekmez, AI yok; ileride YOLO/AI düğümü aynı `/perception/pallet_pose` arayüzüne tak-çıkar bağlanabilir).
- **PID Visual Docking (`/cmd_vel/docking`, öncelik 50) & Görev Orkestrasyonu (`robot_mission`):** `NAV_TO_PREDOCK` → `ALIGN_AND_DOCK` → `LIFT_AND_BACKOUT` → `TRANSPORT` → `PLACE_AND_RETRACT` deterministik durum makinesi.
