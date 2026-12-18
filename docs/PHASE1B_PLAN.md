# PHASE1B_PLAN.md — Faz 1b (EKF + SLAM + Nav2) Swarm Planı ve Görev Kartları

> Sahibi: coordinator.
> Amaç: D-009 (klasik deterministik mimari) ve D-010 (Faz 1b kadrosu) kararlarına uygun olarak EKF, SLAM, kayıtlı arena haritası ve Nav2+AMCL otonom navigasyon yığınını kurmak, doğrulamak ve `main`'e birleştirmek.

## Hedef
`ros2 launch robot_bringup sim.launch.py nav_mode:=nav` komutuyla Gazebo Harmonic'te açılan robotun:
1. EKF (`robot_localization`) ile `/odom` + `/imu/data` füzyonu yapıp `/odometry/filtered` ve `odom -> base_footprint` TF yayınlaması (`diff_drive_controller` `enable_odom_tf: false`),
2. `slam_toolbox` ile taranıp kaydedilmiş `test_arena` haritasını `map_server` ile yükleyip `AMCL` üzerinden `map -> odom` TF'ini üretmesi,
3. Nav2 (`NavigateToPose`) ile `/cmd_vel/nav` (`TwistStamped`, `twist_mux` öncelik 10) üzerinden çarpışmadan en az 2 farklı hedefe otonom ulaşması ve `/e_stop=true` geldiğinde anında durması,
4. `tests/smoke_test.sh`, `tests/nav_smoke_test.sh` ve `visual-inspection` kapılarının tümünden PASS alması.

## Yürütme Sırası
1. **Tur 1 — `control-viz-engineer`** (`gemini-helium-high`, `ROS_DOMAIN_ID=12`, `GZ_PARTITION=control_viz`, `workspace: inherit`)
2. **Tur 2 — `qa-bringup-engineer`** (`gemini-helium-medium`, `ROS_DOMAIN_ID=13`, `GZ_PARTITION=qa`, `workspace: inherit`)
3. **Tur 3 — `visual-inspector`** (`gemini-4-neon-medium`, `ROS_DOMAIN_ID=14`, `GZ_PARTITION=visual`, `workspace: inherit`)
4. **Kapanış — `coordinator`**: `README.md` / `AGENTS.md` güncellemesi, `feat/phase1b-ekf-slam-nav2` → `main` birleştirme, `git-workflow` ile commit + push.

*(Not: `sim-urdf-engineer` yalnızca URDF/sensör/dünya kaynaklı bir sorun çıkarsa sonradan eklenir.)*

## Ortak Kurallar (Tüm Ajanlar İçin)
- Önce `AGENTS.md`, `docs/INTERFACES.md`, `docs/DECISIONS.md` dosyalarını oku.
- Sadece kendi sahiplik klasörlerine yaz; başkasının dosyasını değiştirme.
- **Asla git commit veya push atma.**
- Kendi `ROS_DOMAIN_ID` ve `GZ_PARTITION` izolasyon değerlerini kullan; test bitince başlattığın tüm süreçleri kapat.
- Her yeni/düzenlenen dosyada Türkçe başlık yorumu (amaç, sahip, kontrat) ve "neden" açıklayan yorumlar, ilgili pakette güncel `README.md` zorunludur.
- Rapor formatı: **Yapılanlar / Değişen dosyalar / Doğrulama çıktısı (komut + sonuç) / Açık sorunlar.**

---

## Kart 1 — `control-viz-engineer` (`gemini-helium-high` · DOMAIN 12 · `control_viz` · `inherit`)
Sahip: `src/robot_control/`, `src/robot_navigation/`, `src/robot_description/urdf/ros2_control.xacro`.

1. **Teker odometrisi TF devri ve kovaryans kontrolü (`robot_control`):**
   - `src/robot_control/config/controllers.yaml` içinde `enable_odom_tf: false` yap.
   - Canlı simülasyonda `/odom` ve `/imu/data` mesaj kovaryanslarını incele; sıfır veya uyumsuz kovaryans varsa `controllers.yaml` (`pose_covariance_diagonal`, `twist_covariance_diagonal`) ve `ekf.yaml` içinde dengele.
2. **EKF (`robot_navigation`):**
   - `config/ekf.yaml` + `launch/ekf.launch.py`: `robot_localization` `ekf_node` (`ekf_filter_node`).
   - `two_d_mode: true`, `publish_tf: true`, `odom_frame: odom`, `base_link_frame: base_footprint`, `world_frame: odom`, `use_sim_time: true`.
   - Girişler: `odom0: /odom` (`vx, vyaw` — gerekirse `vy=0`), `imu0: /imu/data` (`vyaw` ve/veya `yaw`; **ham lineer ivmeler `ax, ay` kesinlikle `false`**).
   - Çıkışlar: `/odometry/filtered` ve `odom -> base_footprint` TF.
3. **SLAM + `test_arena` haritası (`robot_navigation`):**
   - `config/slam_toolbox.yaml` + `launch/slam.launch.py` (online async mod, `use_sim_time: true`, lifecycle aktivasyonu dahil).
   - `test_arena` dünyasını scriptli sürüş ile eksiksiz tara; `nav2_map_server` `map_saver_cli` ile `src/robot_navigation/maps/test_arena.yaml` ve `test_arena.pgm` olarak kaydet.
   - Haritada 8×8 m duvarların kapalı ve 4 engelin (`(2.2, 1.2)`, `(2.0, -1.5)`, `(-2.1, 1.8)`, `(-1.8, -2.0)`) net çıktığını PNG'ye çevirip veya pikselleri/görseli inceleyerek doğrula.
4. **Nav2 + AMCL (`robot_navigation`):**
   - `config/nav2_params.yaml` + `launch/nav.launch.py` (`use_sim_time`, `map` argümanları; varsayılan `maps/test_arena.yaml`).
   - `map_server` + `amcl` (`map -> odom` TF, `/scan`) + Nav2 bileşenleri (`controller_server`, `smoother_server`, `planner_server`, `behavior_server`, `bt_navigator`, `waypoint_follower`, `velocity_smoother`, `collision_monitor`, `lifecycle_manager_*`).
   - **Jazzy `TwistStamped` ve `/cmd_vel` izolasyonu zorunlu:**
     - `controller_server`, `velocity_smoother`, `collision_monitor`, `behavior_server` için `enable_stamped_cmd_vel: true`.
     - `/cmd_vel` topic'ine **yalnızca `twist_mux`** yayın yapmalı (`ros2 topic info /cmd_vel -v` ile kanıtla).
     - Nav2 ara hız topic'leri `/cmd_vel_nav_raw` ve `/cmd_vel_smoothed` olarak izole edilmeli; Nav2'nin tek nihai çıkışı `/cmd_vel/nav` olmalı (`twist_mux` öncelik 10).
   - Footprint: `[[0.30, 0.25], [0.30, -0.25], [-0.30, -0.25], [-0.30, 0.25]]`, `inflation_radius: 0.55`, `cost_scaling_factor: 3.0`.
   - Odometri konusu olarak `/odometry/filtered` kullan.
5. **RViz2 profili (`robot_navigation`):**
   - `rviz/nav.rviz` (Fixed Frame: `map`): Map (`/map`), Global Costmap, Local Costmap, Global Path (`/plan`), Local Path (`/local_plan`), AMCL (`/particle_cloud` / `/amcl_pose`), Odometry (`/odometry/filtered`), LaserScan (`/scan`), TF, RobotModel, FrontCamera (`/front_camera/image_raw`).
   - `CMakeLists.txt` (`config`, `maps`, `launch`, `rviz` install), `package.xml` (eksiksiz bağımlılıklar) ve `README.md` güncelle.
6. **Doğrulama:** `colcon build --symlink-install` (0 hata, 0 uyarı), EKF `/odometry/filtered` Hz + TF, `ros2 topic info /cmd_vel -v` (tek yayıncı `twist_mux`), Nav2 ile en az 1 örnek hedefe başarıyla gidiş testi.

---

## Kart 2 — `qa-bringup-engineer` (`gemini-helium-medium` · DOMAIN 13 · `qa` · `inherit`)
Sahip: `src/robot_bringup/`, `tests/`.

1. **Birleşik Bringup (`src/robot_bringup/launch/sim.launch.py`):**
   - `nav_mode` argümanı ekle (`none` [varsayılan], `slam`, `nav`) ve `map` argümanı (opsiyonel, `nav.launch.py`'ye iletilir).
   - `ekf.launch.py` her `nav_mode` değerinde (`none`, `slam`, `nav`) varsayılan olarak başlatılır.
   - `nav_mode:=slam` → `slam.launch.py` + RViz (`nav.rviz`).
   - `nav_mode:=nav` → `nav.launch.py` + RViz (`nav.rviz`).
   - `nav_mode:=none` → yalnızca sim + kontrol + EKF + RViz (`sim.rviz`).
   - `package.xml` ve `README.md` güncelle.
2. **Geriye dönük test (`tests/smoke_test.sh`):**
   - Mevcut `tests/smoke_test.sh` çalıştırılıp PASS doğrulanmalı (EKF artık `odom -> base_footprint` yayınladığı için kopma olmamalı; gerekirse `/odometry/filtered` kontrolü de eklenebilir veya mevcut tüm kontrollerin temiz geçtiği kanıtlanır).
3. **Faz 1b navigasyon doğrulama script'i (`tests/nav_smoke_test.sh`):**
   - `nav_mode:=nav headless:=true rviz:=false` ile headless açılış.
   - `map -> odom -> base_footprint` TF zinciri ve `/odometry/filtered` akış kontrolü.
   - `ros2 topic info /cmd_vel -v` ile `/cmd_vel` yayıncısının yalnızca `twist_mux` olduğunun doğrulanması.
   - `/initialpose` ile AMCL başlangıç pozunun `(0, 0, 0)` set edilmesi.
   - `NavigateToPose` action'ı ile en az 2 farklı hedefe (ör. `(1.2, 0.0, yaw=0)` ve `(0.5, 1.5, yaw=1.57)` — engellerden uzak, duvar içi güvenli koordinatlar) çarpışmadan otonom ulaşma.
   - Hareket halindeyken `/e_stop=true` yayınlayıp robotun hızının/konumunun anında durduğunun doğrulanması.
   - Kod yorum kuralı + README denetimi + temiz süreç kapanışı.

---

## Kart 3 — `visual-inspector` (`gemini-4-neon-medium` · DOMAIN 14 · `visual` · `inherit`)
Sahip: `tools/visual_inspection/`, `artifacts/`.

1. `sim.launch.py nav_mode:=nav` çalışırken (veya `capture.py` / Faz 1b genişletmesi ile):
   - AMCL başlangıç pozunu set et, Nav2 ile hedefe otonom hareket ettir; hareket sonrası Gazebo kamera görüntülerini (`iso_after_move.png`, `top_after_move.png` vb.) çek.
   - RViz2 (`nav.rviz`, Fixed Frame `map`, `DISPLAY=:1` X11) ekran görüntüsünü yakala (`rviz_nav.png`): harita (4 engel + kapalı duvarlar), Global/Local Costmap, planlanan rota (Global/Local Path), LiDAR (`/scan`) noktalarının harita duvarları ve engellerle örtüşmesi, RobotModel ve TF net görünmeli.
   - Ayrıca kayıtlı `src/robot_navigation/maps/test_arena.pgm` dosyasının PNG önizlemesini de üretip incele.
2. Her PNG'yi `read_file` ile bizzat açıp incele; `artifacts/visual/<tarih_saat>/REPORT.md` yaz (`RESULT: PASS` veya `FAIL`).
3. Başlattığın tüm süreçleri temizce kapat; en iyi 1–2 PNG'yi kendi artifact klasörüne de kaydedip Swarm Overview zaman çizelgesi için `Screenshot: <absolute path> | ...` formatıyla bildir.
