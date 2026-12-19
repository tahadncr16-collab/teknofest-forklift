# robot_navigation

Faz 1b/2 kapsamında EKF (`robot_localization`), SLAM (`slam_toolbox`), Nav2 + AMCL otonom navigasyon yapılandırmalarını, kayıtlı arena/depo haritalarını (`test_arena`, `corridor_slalom`, `warehouse_phase2`) ve RViz2 görselleştirme profillerini içerir.

- **Sahibi:** `control-viz-engineer`
- **Kontrat:** `docs/INTERFACES.md` §1, §2, §3, §4, §5 · `docs/DECISIONS.md` D-005, D-009, D-011, D-013

## İçerik
- `config/ekf.yaml`: `ekf_filter_node` (`two_d_mode: true`, `frequency: 30.0`, `print_diagnostics: false`, `odom0: /odom` [`x, y, yaw`, `odom0_relative: true`], `imu0: /imu/data` [`vyaw`; ham lineer ivmeler ve sıfır kovaryanslı yönelim kapalı]).
- `config/slam_toolbox.yaml`: Online async haritalama (`base_footprint`, `odom`, `map`, `/scan`, 0.05 m çözünürlük).
- `config/nav2_params.yaml`: AMCL (`set_initial_pose: true`, `(0, 0, 0)`, `max_beams: 120`, `alpha1..5: 0.04/0.06`, `min/max_particles: 1000/3000`, `z_hit: 0.90`, `sigma_hit: 0.05`, `update_min_d/a: 0.03`) + Nav2 (`RegulatedPurePursuitController`, `NavfnPlanner` A*, `SimpleSmoother`, `velocity_smoother` `max_decel[2]: -5.0`, `collision_monitor` `0.45 s`). Tüm hız yayıncılarında `enable_stamped_cmd_vel: true`.
- `maps/test_arena.yaml`, `maps/test_arena.pgm`: `slam_toolbox` ile taranıp kaydedilmiş 6 engelli 8×8 m slalom arena haritası (`162×162`, `0.05 m/pix`, `origin: [-4.047, -4.055, 0]`).
- `maps/corridor_slalom.yaml`, `maps/corridor_slalom.pgm`: `slam_toolbox` ile taranıp kaydedilmiş 11 engelli 20×5 m uzun slalom koridor haritası (`401×103`, `0.05 m/pix`, `origin: [-1.554, -2.595, 0]`).
- `maps/warehouse_phase2.yaml`, `maps/warehouse_phase2.pgm`: `slam_toolbox` ile taranıp kaydedilmiş Faz 2 10×8 m depo haritası (`202×162`, `0.05 m/pix`, `origin: [-2.056, -4.068, 0]`, 2 raf bloğu net, `aruco_pallet_0` LiDAR altında olduğundan hayalet izi yok).
- `launch/ekf.launch.py`: `ekf_filter_node` başlatıcı (`use_sim_time:=true`).
- `launch/slam.launch.py`: `async_slam_toolbox_node` (otomatik lifecycle `configure -> activate`).
- `launch/nav.launch.py`: `map_server`, `amcl` ve Nav2 düğümleri + lifecycle manager'lar (`use_sim_time:=true`, `map:=<test_arena.yaml>`).
- `launch/rviz.launch.py`: RViz2 başlatıcı (`rviz_config:=<sim.rviz|nav.rviz>`).
- `rviz/sim.rviz`: Fixed Frame `odom` (temel simülasyon görünümü).
- `rviz/nav.rviz`: Fixed Frame `map` (Map, Global/Local Costmap, Global Path `/plan`, RPP Lookahead Arc `/lookahead_collision_arc`, AMCL, Odometry `/odometry/filtered`, LaserScan, TF, RobotModel, FrontCamera, Faz 2 `PerceptionDebugImage` `/perception/debug_image` ve `PalletPose` `/perception/pallet_pose`; `Navigation 2` paneli, `GoalTool` ve `SetGoal` `/goal_pose` araçları).

## `/cmd_vel` İzolasyon Zinciri (Jazzy `TwistStamped`)
`controller_server` / `behavior_server` → `/cmd_vel_nav_raw` → `velocity_smoother` → `/cmd_vel_smoothed` → `collision_monitor` → `/cmd_vel/nav` (`twist_mux` öncelik 10) → `/cmd_vel`.

`/cmd_vel` topic'inin tek yayıncısı `twist_mux`'tır.

## Çalıştırma
```bash
# EKF (her modda aktif)
ros2 launch robot_navigation ekf.launch.py use_sim_time:=true

# Online SLAM haritalama
ros2 launch robot_navigation slam.launch.py use_sim_time:=true

# Kaydedilmiş harita ile AMCL + Nav2
ros2 launch robot_navigation nav.launch.py use_sim_time:=true

# Uzun 20×5 m slalom koridoru haritası ile tam simülasyon + AMCL + Nav2
ros2 launch robot_bringup sim.launch.py nav_mode:=nav world:=corridor_slalom.sdf \
  map:=$(ros2 pkg prefix robot_navigation)/share/robot_navigation/maps/corridor_slalom.yaml

# Faz 2 depo sahnesi (10×8 m, 2 raf + aruco_pallet_0) ile tam simülasyon + AMCL + Nav2
ros2 launch robot_bringup sim.launch.py nav_mode:=nav world:=warehouse_phase2.sdf \
  map:=$(ros2 pkg prefix robot_navigation)/share/robot_navigation/maps/warehouse_phase2.yaml

# RViz2 (navigasyon profili)
ros2 launch robot_navigation rviz.launch.py rviz_config:=$(ros2 pkg prefix robot_navigation)/share/robot_navigation/rviz/nav.rviz
```

### Launch Argümanları
- `ekf.launch.py`: `use_sim_time` (`true`), `ekf_config` (`config/ekf.yaml`)
- `slam.launch.py`: `use_sim_time` (`true`), `slam_params_file` (`config/slam_toolbox.yaml`), `autostart` (`true`), `use_lifecycle_manager` (`false`)
- `nav.launch.py`: `use_sim_time` (`true`), `map` (`maps/test_arena.yaml`), `params_file` (`config/nav2_params.yaml`), `autostart` (`true`), `log_level` (`info`)
- `rviz.launch.py`: `use_sim_time` (`true`), `rviz_config` (`rviz/sim.rviz`)

## Başlıca Topic ve Action'lar
| Topic / Action | Tip | Yön | Not |
|---|---|---|---|
| `/odom` | `nav_msgs/Odometry` | Dinleme | EKF girişi (`x, y, yaw`, `odom0_relative: true`) |
| `/imu/data` | `sensor_msgs/Imu` | Dinleme | EKF girişi (`vyaw`; cov `4e-8`) |
| `/odometry/filtered` | `nav_msgs/Odometry` | Yayın / Dinleme | EKF çıkışı; Nav2 odometri kaynağı |
| `/scan` | `sensor_msgs/LaserScan` | Dinleme | SLAM, AMCL, costmap ve collision_monitor |
| `/map` | `nav_msgs/OccupancyGrid` | Yayın | `slam_toolbox` veya `map_server` |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | Yayın | AMCL konum tahmini |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | Dinleme | AMCL başlangıç pozu |
| `/plan`, `/lookahead_collision_arc`, `/received_global_plan` | `nav_msgs/Path` | Yayın | Global rota ve RPP ileri bakış / takip edilen plan |
| `/cmd_vel_nav_raw`, `/cmd_vel_smoothed` | `geometry_msgs/TwistStamped` | İç | Nav2 ara hız topic'leri |
| `/cmd_vel/nav` | `geometry_msgs/TwistStamped` | Yayın | `collision_monitor` çıkışı (`twist_mux` öncelik 10) |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Action Sunucu | `bt_navigator` |

## Teknik Notlar
- **IMU yönelim kovaryansı:** Canlı Gazebo Harmonic ölçümünde `/imu/data` mesajında `orientation_covariance` sıfır gelmektedir. Sıfır kovaryans EKF'te aşırı güven (`1e-9`) yaratabileceğinden `ekf.yaml` yalnızca fiziksel olarak tutarlı `angular_velocity` (`vyaw`, `4e-8 rad²/s²`) eksenini füzyona alır; ham lineer ivmeler (`ax, ay, az`) drift nedeniyle kapalıdır.
- **Teker odometrisi `twist.linear.x` sıçramaları:** Gazebo Harmonic + `diff_drive_controller 4.43.1` ile yapılan canlı testlerde `pose.x` Gazebo gerçeğiyle milimetrik uyuşurken (`0.848 m` vs `0.849 m`), `twist.linear.x` değeri `0.40 m/s` sürüşte `0.77–0.96 m/s` sıçramalar üretmektedir. Bu nedenle `ekf.yaml`, ham hız yerine `odom0_relative: true`, `odom0_differential: false` ile `(x, y, yaw)` pozunu doğrudan füzyonlar (~1 cm uyum).
- **Ayak izi ve inflation (D-011, Faz 2 güncel):** Çatal ve karşı ağırlık dahil dış dikdörtgen ayak izi (`0.98 × 0.50 m`): `footprint: [[0.66, 0.25], [0.66, -0.25], [-0.32, -0.25], [-0.32, 0.25]]`, `inflation_radius: 0.50`, `cost_scaling_factor: 5.0` (hem local 5×5 m 5 Hz hem global 2 Hz costmap). Canlı doğrulamada hem `warehouse_phase2.sdf` (`(3.40,0.00,0.00)` `10.40s`, `err_xy=0.017 m`; `(0.50,1.65,1.57)` `18.90s`, `err_xy=0.023 m`) hem geriye dönük 6 engelli `test_arena.sdf` (`(2.80,0.00,0.00)` `12.36s`, `err_xy=0.023 m`; `(-2.60,0.00,3.14)` `22.70s`, `err_xy=0.027 m`) ek ayar gerektirmeden `SUCCEEDED` geçti.
- **RPP ve hassasiyet kalibrasyonu (D-011, Faz 1b stres testi):** `RegulatedPurePursuitController` (`desired_linear_vel: 0.45`, `lookahead_dist: 0.55`, `min/max: 0.30/0.85`, `lookahead_time: 1.2`, `min_approach_linear_velocity: 0.04`, `approach_velocity_scaling_dist: 0.55`, `use_rotate_to_heading: true`, `rotate_to_heading_angular_vel: 0.35`, `allow_reversing: false`), `velocity_smoother` `max_decel: [-1.0, 0.0, -5.0]`, `collision_monitor` `FootprintApproach` `time_before_collision: 0.45 s`, `progress_checker` `0.25 m / 8.0 s` (2 s E-stop + teleop kesintisi uyumlu), `goal_checker` `0.03 m / 0.04 rad`.
- **AMCL hassasiyet kalibrasyonu:** `wheel_separation_multiplier: 0.923` + EKF `/imu/data` (`vyaw`) füzyonu ve 1 cm gürültülü LiDAR (`sensors.xacro`) için dar `alpha1..5` (`0.04/0.06`), `z_hit: 0.90`, `z_rand: 0.05`, `sigma_hit: 0.05`, `laser_likelihood_max_dist: 1.0`, `max_beams: 120`, `update_min_d/a: 0.03`, `transform_tolerance: 0.5` ayarlandı. Canlı 5-hedef + sürpriz engel + E-stop/teleop stres testinde (`n=702`, 5 Hz): `/amcl_pose` vs GT `max=0.0669 m / mean=0.0162 m`, TF `map -> base_footprint` vs GT `max=0.0248 m / mean=0.0066 m`, hedef hataları GT `xy=0.018–0.026 m`, `yaw=0.001–0.027 rad`.
- **RPP görselleştirme topic'leri:** RPP `/local_plan` yerine `/received_global_plan`, `/lookahead_collision_arc` ve `/lookahead_point` yayınlar (`rviz/nav.rviz` `/lookahead_collision_arc` dinler).
- **AMCL başlangıç pozu:** `planner_server`'ın `global_costmap` aktivasyonu `map -> odom` TF'ini beklediği için `amcl` içinde `set_initial_pose: true` (`0, 0, 0`) tanımlıdır; `/initialpose` ile her zaman güncellenebilir.
