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
coordinator: Gemini Neon (High) — Faz 0'ı Claude Opus 5.5 kurdu, kota nedeniyle devredildi (bkz. `docs/PHASE1_PLAN.md`) · sim-urdf: Gemini Neon · control-viz: Gemini Helium (High) · qa-bringup: Gemini Helium · visual-inspector: Gemini Neon.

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
