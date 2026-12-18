<!--
  Amaç: robot_bringup paketi kullanım, parametre ve arayüz dokümantasyonu.
  Sahibi: qa-bringup-engineer
  Kontrat: docs/INTERFACES.md §1, §8; AGENTS.md §3
-->
# robot_bringup

TEKNOFEST otonom forklift robotu (Faz 1) için tüm simülasyon alt sistemlerini tek launch komutuyla birleştiren pakettir.

## Ne yapar?
`launch/sim.launch.py` aşağıdaki dört alt launch dosyasını sırayla dahil eder:
1. `robot_description/launch/rsp.launch.py` — Xacro URDF'yi yükler ve `robot_state_publisher` düğümünü başlatır (`use_sim_time:=true`).
2. `robot_gazebo/launch/gazebo.launch.py` — Gazebo Harmonic dünyasını açar, `forklift_bot` modelini spawn eder ve `ros_gz_bridge` köprüsünü çalıştırır.
3. `robot_control/launch/control.launch.py` — `joint_state_broadcaster` ve `diff_drive_controller` kontrolcülerini sıralı başlatır ve `twist_mux` düğümünü ayağa kaldırır.
4. `robot_navigation/launch/rviz.launch.py` — `rviz:=true` olduğunda Faz 1 RViz2 profilini başlatır.

## Nasıl çalıştırılır?
```bash
# Gazebo GUI + RViz2 (varsayılan)
ros2 launch robot_bringup sim.launch.py

# Headless QA / CI modu
ros2 launch robot_bringup sim.launch.py headless:=true rviz:=false

# Farklı dünya dosyası ile (dosya adı veya tam yol)
ros2 launch robot_bringup sim.launch.py world:=test_arena.sdf

# Teleop (ayrı terminalde)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r cmd_vel:=/cmd_vel/teleop
```

## Argümanlar
| Argüman | Varsayılan | Açıklama |
|---|---|---|
| `headless` | `false` | `true` ise Gazebo GUI olmadan sunucu (`-s`) modunda çalışır. |
| `rviz` | `true` | `true` ise RViz2 penceresini başlatır. |
| `world` | `test_arena.sdf` | `robot_gazebo/worlds/` altındaki SDF dünya dosyası adı veya tam yol. |

## Yayınlanan / dinlenen topic'ler
Bu paket doğrudan yeni bir düğüm başlatmaz; tüm topic'ler (`docs/INTERFACES.md` §4) alt paketler tarafından yayınlanır ve dinlenir:
- `/clock`, `/robot_description`, `/joint_states`, `/tf`, `/tf_static`
- `/scan`, `/imu/data`, `/front_camera/image_raw`, `/front_camera/depth/image_raw`, `/front_camera/points`, `/front_camera/camera_info`
- `/odom`, `/cmd_vel/teleop`, `/cmd_vel/docking`, `/cmd_vel/nav`, `/e_stop`, `/cmd_vel`

## Otomatik doğrulama
```bash
bash tests/smoke_test.sh
```
