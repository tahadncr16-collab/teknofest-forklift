# robot_control

Diferansiyel sürüş kontrolcü yapılandırmasını (`ros2_control`), hız komutu önceliklendirmesini (`twist_mux`) ve kontrol katmanı başlatma dosyasını içerir.

- **Sahibi:** `control-viz-engineer`
- **Kontrat:** `docs/INTERFACES.md` §3, §4, §5 · `docs/DECISIONS.md` D-004, D-005

## İçerik
- `config/controllers.yaml`: `controller_manager` (100 Hz), `joint_state_broadcaster` ve `diff_drive_controller` parametreleri.
- `config/twist_mux.yaml`: `TwistStamped` tabanlı hız giriş öncelikleri (`e_stop` > `teleop` > `docking` > `nav`).
- `launch/control.launch.py`: Önce `joint_state_broadcaster`, ardından `diff_drive_controller` (`~/odom → /odom` ve `~/cmd_vel → /cmd_vel` remap ile) ve `twist_mux` (`/cmd_vel_out → /cmd_vel`) başlatır.
- `scripts/wasd_teleop`: WASD ve ok tuşlarıyla `use_sim_time:=true` ve `TwistStamped` uyumlu terminal sürüş aracı (`ros2 run robot_control wasd_teleop`).

> İlgili donanım arayüzü `src/robot_description/urdf/ros2_control.xacro` dosyasındadır (`control-viz-engineer` sahipliğinde).

## Çalıştırma
Gazebo simülasyonu (`GazeboSimROS2ControlPlugin`) çalışırken:
```bash
ros2 launch robot_control control.launch.py
```

### Launch Argümanları
| Argüman | Varsayılan | Açıklama |
|---|---|---|
| `use_sim_time` | `true` | `/clock` simülasyon saatini kullan |
| `controllers_file` | `<pkg>/config/controllers.yaml` | Kontrolcü parametre dosyası |
| `twist_mux_file` | `<pkg>/config/twist_mux.yaml` | `twist_mux` yapılandırma dosyası |
| `cmd_vel_out` | `/cmd_vel` | `twist_mux` çıkış topic'i |
| `controller_manager_timeout` | `30` | `controller_manager` bekleme süresi (s) |

## Topic'ler
| Topic | Tip | Yön | Not |
|---|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | Yayın | `joint_state_broadcaster` |
| `/odom` | `nav_msgs/Odometry` | Yayın | `diff_drive_controller` (`~/odom` remap, `odom → base_footprint`, ham teker odometrisi) |
| `/tf` | `tf2_msgs/TFMessage` | Yayınlamaz | Faz 1b'de `enable_odom_tf: false`; `odom → base_footprint` TF'i EKF'ten gelir |
| `/cmd_vel/teleop` | `geometry_msgs/TwistStamped` | Dinleme | `twist_mux` öncelik 100 |
| `/cmd_vel/docking` | `geometry_msgs/TwistStamped` | Dinleme | `twist_mux` öncelik 50 |
| `/cmd_vel/nav` | `geometry_msgs/TwistStamped` | Dinleme | `twist_mux` öncelik 10 |
| `/e_stop` | `std_msgs/Bool` | Dinleme | `twist_mux` kilit, öncelik 255 (`true` = dur) |
| `/cmd_vel` | `geometry_msgs/TwistStamped` | Yayın / Dinleme | `twist_mux` çıkışı → `diff_drive_controller` (`~/cmd_vel` remap) |

## Hızlı Test
```bash
# Kontrolcü durumları
ros2 control list_controllers

# Teleop komutu (Jazzy'de TwistStamped zorunlu)
ros2 topic pub -r 10 -t 20 /cmd_vel/teleop geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: base_footprint}, twist: {linear: {x: 0.3}}}"

# Acil durdurma kilidi
ros2 topic pub --once /e_stop std_msgs/msg/Bool "{data: true}"
```

## Önemli Teknik Notlar
- **Jazzy `TwistStamped`:** `diff_drive_controller 4.43.1` yalnızca `TwistStamped` kabul eder (`use_stamped_vel` parametresi kaldırılmıştır). Kurulu `twist_mux 4.5.0` sürümü `use_stamped: true` ile doğrudan `TwistStamped` desteklediği için ek bir `twist_stamper` düğümüne gerek yoktur.
- **Teker hız limitleri:** `0.5 m/s` çizgisel ve `1.5 rad/s` açısal robot hızında en yüksek teker açısal hızı `(0.5 + 1.5 × 0.23) / 0.08 ≈ 10.56 rad/s` olduğundan `ros2_control.xacro` komutu `±15.0 rad/s` ile sınırlandırılmıştır.
