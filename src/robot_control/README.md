# robot_control

Diferansiyel sürüş kontrolcü yapılandırmasını (`ros2_control`), hız komutu önceliklendirmesini (`twist_mux`) ve kontrol katmanı başlatma dosyasını içerir.

- **Sahibi:** `control-viz-engineer`
- **Kontrat:** `docs/INTERFACES.md` §3, §4, §5 · `docs/DECISIONS.md` D-004, D-005

## İçerik
- `config/controllers.yaml`: `controller_manager` (100 Hz), `joint_state_broadcaster` ve `diff_drive_controller` parametreleri.
- `config/twist_mux.yaml`: `TwistStamped` tabanlı hız giriş öncelikleri (`e_stop_brake` 255 > `e_stop` kilidi 250 > `teleop` 100 > `docking` 50 > `nav` 10).
- `launch/control.launch.py`: Önce `joint_state_broadcaster`, ardından `diff_drive_controller` (`~/odom → /odom` ve `~/cmd_vel → /cmd_vel` remap ile), `twist_mux` (`/cmd_vel_out → /cmd_vel`) ve `e_stop_guard` başlatır.
- `scripts/e_stop_guard`: `/e_stop=true` olduğu sürece 20 Hz hızında `/cmd_vel/e_stop` topic'ine güncel sim-time damgalı sıfır `TwistStamped` yayınlayarak sıfır gecikmeli aktif frenleme sağlar.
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
| `/cmd_vel/e_stop` | `geometry_msgs/TwistStamped` | Yayın / Dinleme | `e_stop_guard` çıkışı → `twist_mux` öncelik 255 (aktif fren) |
| `/cmd_vel/teleop` | `geometry_msgs/TwistStamped` | Dinleme | `twist_mux` öncelik 100 |
| `/cmd_vel/docking` | `geometry_msgs/TwistStamped` | Dinleme | `twist_mux` öncelik 50 |
| `/cmd_vel/nav` | `geometry_msgs/TwistStamped` | Dinleme | `twist_mux` öncelik 10 |
| `/e_stop` | `std_msgs/Bool` | Dinleme | `twist_mux` kilit, öncelik 250 (`true` = tüm sürüş girişlerini kilitle) + `e_stop_guard` tetikleyici |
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
- **DART yerinde dönüş kalibrasyonu (D-011):** `wheel_width = 0.04 m` olan silindirik tahrik tekerlerinin Gazebo Harmonic DART temas hattı yerinde dönüşte iç kenara (~`0.424 m`) kaydığından nominal `wheel_separation: 0.46` korunarak `wheel_separation_multiplier: 0.923` uygulanır (`180°` dönüşte yaw hatası `%8.8 → %0.26`).
- **Aktif E-stop freni:** `twist_mux` lock aktifken `/cmd_vel`'e sıfır hız basmak yerine akışı keser. Bu nedenle `e_stop_guard`, `/e_stop=true` anında callback içinde ve devamında 20 Hz'de `/cmd_vel/e_stop` (öncelik 255 > kilit 250) yayınlar; `cmd_vel_timeout: 0.25 s` ve `max_deceleration: -2.0 m/s²` ile acil duruş mesafesi `~0.05 m` seviyesine indirilir.
- **Hassas hedef yönelim duruşu (Faz 1b kalibrasyon):** `angular.z.max_deceleration: -5.0 rad/s²` değeri `velocity_smoother.max_decel[2]` ile eşlenerek (`I_z ≈ 0.65 kg·m²`, `τ ≈ 3.25 N·m`, teker başı ~14 N << 73 N sürtünme sınırı) `rotate_to_heading` sonrası açısal aşım kesilir.
