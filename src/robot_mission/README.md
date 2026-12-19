# robot_mission

Klasik deterministik (AI'sız, D-009) **5 adımlı A→B palet taşıma durum makinesi** ve **iki aşamalı PID visual docking** paketi.

## Ne Yapar?
1. **`NAV_TO_PREDOCK`**: Çatalı `FORK_DOWN` (`0.005 m`) konumuna indirir ve Nav2 (`/navigate_to_pose`) ile paletin önündeki `predock_pose` (`[3.40, 0.00, 0.00]`) noktasına gider. Bu fazda `/cmd_vel/docking` yayınlanmaz.
2. **`ALIGN_AND_DOCK`**:
   - **Aşama A (Görsel PID @ `min(x, d_perp) > standoff_dist`)**: `/perception/pallet_pose` (`base_footprint`) üzerinden 2B rijit dönüşümle palet merkez eksenine Stanley cross-track yaklaşımı uygular (`front_camera` yatay görüş açısını koruyarak) ve `standoff_dist` (`0.78 m`) mesafesinde durur. Yanal sapma eşik üzerindeyse (`|lat_err| > 0.08 m` veya `|y| > align_y_tol`), odometri çerçevesinde palet merkez eksenine `realign_backup_dist` (`0.50 m`) geride oturan hedefe açılı geri çıkış + yönelim hizalaması yapar (`max_realign_attempts`).
   - **Aşama B (Kör Son Giriş)**: Etiket yakından kadrajdan çıkabileceği için `/odometry/filtered` `heading_hold` ile `clamp(measured_x - target_insert_pallet_x, 0.25, 0.55)` kadar düz girer.
3. **`LIFT_AND_BACKOUT`**: Çatalı `FORK_CARRY` (`0.100 m`) yüksekliğine kaldırır, `fork_settle_sec` (`0.5 s`) bekler ve `heading_hold` ile `backout_dist` (`0.65 m`) düz geri çıkar.
4. **`TRANSPORT`**: `/cmd_vel/docking` yayınını kesip Nav2 ile yüklü paleti `drop_pose` (`[0.50, 1.65, 1.5708]`) noktasına taşır.
5. **`PLACE_AND_RETRACT`**: Çatalı `FORK_DOWN` (`0.005 m`) konumuna indirir, `fork_settle_sec` bekler, `retract_dist` (`0.65 m`) düz geri çekilir ve `DONE` durumuna geçer.

Herhangi bir zaman aşımı, algılama kaybı, maksimum yeniden hizalama aşımı veya aşırı IMU eğiminde (`max_tilt_rad: 0.15 rad ≈ 8.6°`) sıfır hız komutu üretilip `FAILED` durumuna geçilir. Operatör `/e_stop=true` gönderdiğinde aktif docking fazlarında hareket ve zamanlayıcılar dondurularak sıfır hız üretilir; `/e_stop=false` olunca görev kaldığı yerden devam eder.

## Çalıştırma
```bash
ros2 launch robot_mission mission.launch.py
# Görevi başlatmak için:
ros2 service call /mission/start_pick_place std_srvs/srv/Trigger {}
# Aktif görevi güvenli iptal edip IDLE durumuna dönmek için:
ros2 service call /mission/cancel std_srvs/srv/Trigger {}
# Otomatik başlatma (odom, fork_pos, Nav2, bt_navigator ACTIVE ve varsayılan olarak /amcl_pose hazır olunca):
ros2 launch robot_mission mission.launch.py auto_start:=true
```

## Topic'ler, Servis ve Action
| Yön | Ad | Tip | Not |
|---|---|---|---|
| Yayın | `/cmd_vel/docking` | `geometry_msgs/TwistStamped` | `base_footprint`, `twist_mux` öncelik 50 (yalnızca docking/geri çıkışta aktif) |
| Yayın | `/fork_controller/commands` | `std_msgs/Float64MultiArray` | `[z]` (`0.00..0.18 m`) |
| Yayın | `/mission/state` | `std_msgs/String` | 2 Hz + durum geçişinde anında |
| Dinleme | `/perception/pallet_pose` | `geometry_msgs/PoseStamped` | `base_footprint` |
| Dinleme | `/perception/pallet_detected` | `std_msgs/Bool` | |
| Dinleme | `/odometry/filtered` | `nav_msgs/Odometry` | EKF odometri (`heading_hold` ve kör mesafe) |
| Dinleme | `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | `TRANSIENT_LOCAL` QoS; `auto_start` açılış yarışı önlemi |
| Dinleme | `/joint_states` | `sensor_msgs/JointState` | `fork_carriage_joint` |
| Dinleme | `/imu/data` | `sensor_msgs/Imu` | Güvenlik roll/pitch takibi (`max_tilt_rad: 0.15 rad`) |
| Dinleme | `/e_stop` | `std_msgs/Bool` | Aktifken docking zamanlayıcılarını dondurur ve 0 hız üretir |
| Servis | `/mission/start_pick_place` | `std_srvs/Trigger` | `IDLE`/`DONE`/`FAILED` durumundan başlatır |
| Servis | `/mission/cancel` | `std_srvs/Trigger` | Aktif Nav2 hedefini iptal eder, 0 hız basar ve `IDLE` durumuna döner |
| İstemci | `/bt_navigator/get_state` | `lifecycle_msgs/srv/GetState` | `auto_start` öncesi `bt_navigator` `ACTIVE` lifecycle doğrulaması |
| Action | `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Nav2 istemcisi |

## Parametreler
Tüm parametreler [`config/mission.yaml`](config/mission.yaml) içinde Türkçe gerekçeleriyle tanımlıdır (`require_amcl_for_auto_start`, `predock_pose`, `drop_pose`, `fork_*`, `standoff_dist`, `target_insert_pallet_x`, `align_*`, `kp_*`, `realign_backup_dist: 0.50`, `max_tilt_rad: 0.15`, hız/zaman aşımı limitleri).

## Doğrulama
```bash
colcon build --symlink-install --packages-select robot_mission
PYTHONPATH=src/robot_mission python3 -m pytest src/robot_mission/test/ -v
```
