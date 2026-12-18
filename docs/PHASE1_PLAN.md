# PHASE1_PLAN.md — Faz 1 Swarm Planı ve Hazır Görev Kartları

> Coordinator (Gemini Neon High) bu dosyayı okuyup `/swarm` ile botları başlatır. Kartlar olduğu gibi brief olarak kullanılabilir.
> Repo: https://github.com/tahadncr16-collab/teknofest-forklift · Klasör: `~/.gemini/antigravity/scratch/teknofest_forklift_ws`

## Hedef
`ros2 launch robot_bringup sim.launch.py` ile Gazebo Harmonic'te açılan, klavyeyle sürülen, LiDAR/IMU/RGB-D kamerası çalışan diff-drive robot + RViz2 görünümü. Görsel denetim PASS.

## Sıra
1. **Tur 1 (paralel):** sim-urdf-engineer + control-viz-engineer. `workspace: share` (ayrı çalışma kopyası). Bitince coordinator kopyaları `main` çalışma alanına birleştirir.
2. **Tur 2:** qa-bringup-engineer (`robot_bringup` + ros2-verify). Hata → sahibine geri.
3. **Tur 3:** visual-inspector (visual-inspection skill). FAIL → sahibine geri.
4. **Kapanış:** coordinator `git-workflow` ile commit + push, kullanıcıya PNG'li özet.

## Ortak kurallar (her brief'e eklenir)
Önce `AGENTS.md`, `docs/INTERFACES.md`, `docs/DECISIONS.md` oku. Sadece sahip olduğun klasörlere yaz. Commit atma. Kendi ROS_DOMAIN_ID / GZ_PARTITION değerini kullan. Bitince rapor: Yapılanlar / Değişen dosyalar / Doğrulama çıktısı / Açık sorunlar.

---

## Kart 1 — sim-urdf-engineer (Gemini Neon Medium) · DOMAIN 11 · `share`
Sahip: `src/robot_description/` (ros2_control.xacro HARİÇ), `src/robot_gazebo/`.
1. `robot_description` (ament_cmake): `urdf/robot.urdf.xacro` (ana dosya) + modüller: `properties.xacro` (tüm ölçü/kütle), `inertial_macros.xacro`, `base.xacro`, `wheels.xacro`, `sensors.xacro` (lidar, imu, rgbd kamera + gz sensor etiketleri), `mounts.xacro` (forklift_mount_link, turret_mount_link görselsiz). `ros2_control.xacro`'yu `<xacro:include>` ile çağır (dosya control-viz'den gelir; yoksa geçici olarak include'u `xacro:if` ile korunan argümana bağla: `use_ros2_control:=true`).
2. Sensörler kontrat §4 değerleriyle; `gz_frame_id` kontrattaki frame'ler. Kamera RGB-D (`rgbd_camera`).
3. `launch/rsp.launch.py`: xacro → robot_state_publisher, `use_sim_time` argümanı.
4. `robot_gazebo`: `worlds/test_arena.sdf` (dünya adı `test_arena`, kontrat §6), `config/bridge.yaml` (§4 topic'leri + `/clock`), `launch/gazebo.launch.py` (argümanlar: `world`, `headless`; gz sim + spawn `forklift_bot` + parameter_bridge + `GZ_SIM_RESOURCE_PATH` ayarı).
5. Doğrulama: build, check_urdf, `use_ros2_control:=false` ile headless açılış, `/scan` `/imu/data` `/front_camera/*` Hz.
Kabul: tekerler zemine değiyor, robot titremiyor (z sabit), sensör Hz'leri kontratta.

## Kart 2 — control-viz-engineer (Gemini Helium High) · DOMAIN 12 · `share`
Sahip: `src/robot_control/`, `src/robot_navigation/`, `src/robot_description/urdf/ros2_control.xacro`.
1. `ros2_control.xacro`: `gz_ros2_control/GazeboSimSystem`, `left_wheel_joint` / `right_wheel_joint` velocity command, position+velocity state; `<gazebo>` içinde `GazeboSimROS2ControlPlugin`, parametre `$(find robot_control)/config/controllers.yaml`.
2. `robot_control/config/controllers.yaml`: 100 Hz, joint_state_broadcaster, diff_drive_controller (kontrat §5: teker yarıçapı 0.08, aralık 0.46, base_footprint, odom, limitler). `/odom` remap.
3. `config/twist_mux.yaml`: kontrat §4 girişleri + `/e_stop` kilidi; çıkış `/cmd_vel` → `/diff_drive_controller/cmd_vel` (TwistStamped; twist_mux 4.5.0 kurulu).
4. `launch/control.launch.py`: spawner'lar (jsb sonra diff_drive) + twist_mux.
5. `robot_navigation`: `rviz/sim.rviz` (RobotModel, TF, LaserScan, Image, Odometry; Fixed Frame `odom`), `launch/rviz.launch.py`.
6. Doğrulama: build; sim-urdf işi hazır değilse minimal test için xacro'yu kendi kopyanda dene. `ros2 control list_controllers` active, `/cmd_vel/teleop` ile hareket.

## Kart 3 — qa-bringup-engineer (Gemini Helium Medium) · DOMAIN 13
Sahip: `src/robot_bringup/`, `tests/`.
1. `launch/sim.launch.py`: rsp + gazebo + control + (rviz argümanlı). Argümanlar: `headless` (false), `rviz` (true), `world`.
2. `tests/smoke_test.sh`: ros2-verify adımlarını otomatik koşan, PASS/FAIL basan script (timeout'lu, sonunda temizlik).
3. Tam ros2-verify + kod yorum kontrolü; hataları dosya/satır/log ile sahibine bildir.

## Kart 4 — visual-inspector (Gemini Neon Medium) · DOMAIN 14
Sahip: `tools/visual_inspection/`, `artifacts/`.
1. `inspector_camera.sdf` + `capture.py` (5 poz + onboard + hareket sonrası + RViz2 scrot).
2. `.agents/skills/visual-inspection/SKILL.md` adımlarını uygula, her PNG'yi bizzat aç ve incele.
3. `REPORT.md` → `RESULT: PASS/FAIL`; FAIL maddeleri sahibine.
