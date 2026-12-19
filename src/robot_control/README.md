# robot_control

Diferansiyel sürüş ve Faz 2 prizmatik çatal kontrolcü yapılandırmasını (`ros2_control`), hız komutu önceliklendirmesini (`twist_mux`) ve kontrol katmanı başlatma dosyasını içerir.

- **Sahibi:** `control-viz-engineer`
- **Kontrat:** `docs/INTERFACES.md` §2, §3, §4, §5 · `docs/DECISIONS.md` D-004, D-005, D-013

## İçerik
- `config/controllers.yaml`: `controller_manager` (100 Hz), `joint_state_broadcaster`, `diff_drive_controller` ve `fork_controller` (`position_controllers/JointGroupPositionController`, eklem: `fork_carriage_joint`) parametreleri.
- `config/twist_mux.yaml`: `TwistStamped` tabanlı hız giriş öncelikleri (`e_stop_brake` 255 > `e_stop` kilidi 250 > `teleop` 100 > `docking` 50 > `nav` 10).
- `launch/control.launch.py`: Sıralı olarak `joint_state_broadcaster` → `diff_drive_controller` (`~/odom → /odom` ve `~/cmd_vel → /cmd_vel` remap ile) → `fork_controller` spawner'larını, `twist_mux` (`/cmd_vel_out → /cmd_vel`) ve `e_stop_guard` başlatır.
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
| `/fork_controller/commands` | `std_msgs/Float64MultiArray` | Dinleme | `fork_controller` hedef çatal yüksekliği `[z]` (`0.00..0.18 m`, başlangıç `0.005 m`) |

## Hızlı Test
```bash
# Kontrolcü durumları
ros2 control list_controllers

# Teleop komutu (Jazzy'de TwistStamped zorunlu)
ros2 topic pub -r 10 -t 20 /cmd_vel/teleop geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: base_footprint}, twist: {linear: {x: 0.3}}}"

# Acil durdurma kilidi
ros2 topic pub --once /e_stop std_msgs/msg/Bool "{data: true}"

# Çatal taşıma yüksekliğine kaldır (0.10 m) ve indir (0.005 m)
ros2 topic pub --once /fork_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.10]}"
ros2 topic pub --once /fork_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.005]}"
```

## Önemli Teknik Notlar
- **Jazzy `TwistStamped`:** `diff_drive_controller 4.43.1` yalnızca `TwistStamped` kabul eder (`use_stamped_vel` parametresi kaldırılmıştır). Kurulu `twist_mux 4.5.0` sürümü `use_stamped: true` ile doğrudan `TwistStamped` desteklediği için ek bir `twist_stamper` düğümüne gerek yoktur.
- **Teker hız limitleri:** `0.5 m/s` çizgisel ve `1.5 rad/s` açısal robot hızında en yüksek teker açısal hızı `(0.5 + 1.5 × 0.23) / 0.08 ≈ 10.56 rad/s` olduğundan `ros2_control.xacro` komutu `±15.0 rad/s` ile sınırlandırılmıştır.
- **DART yerinde dönüş kalibrasyonu (D-011, Faz 2 doğrulaması):** `wheel_width = 0.04 m` olan silindirik tahrik tekerlerinin Gazebo Harmonic DART temas hattı yerinde dönüşte iç kenara (~`0.424 m`) kaydığından nominal `wheel_separation: 0.46` korunarak `wheel_separation_multiplier: 0.923` uygulanır. Faz 2 `8.0 kg` karşı ağırlık + `1.5 kg` çatal (~`27.4 kg` toplam kütle) ile yapılan canlı `180°` dönüş ölçümünde: GT `3.1973 rad`, `/odom` `3.1920 rad` (**`-%0.165` hata**), `/odometry/filtered` `3.1920 rad` (`-%0.165`), IMU `3.1982 rad` (`+%0.029`) ölçüldüğünden `0.923` değeri değiştirilmeden korunmuştur.
- **Prizmatik çatal kontrolcüsü (Faz 2, D-013):** `fork_carriage_joint`, `ros2_control.xacro` içinde `position` komut arayüzü (`0.00..0.18 m`) ve `initial_value: 0.005 m` (`FORK_DOWN`) ile tanımlıdır. `fork_controller` (`position_controllers/JointGroupPositionController`) `diff_drive_controller` sonrasında sıralı başlatılır (`0.005 → 0.100 → 0.005 m` canlı doğrulandı).
- **Aktif E-stop freni:** `twist_mux` lock aktifken `/cmd_vel`'e sıfır hız basmak yerine akışı keser. Bu nedenle `e_stop_guard`, `/e_stop=true` anında callback içinde ve devamında 20 Hz'de `/cmd_vel/e_stop` (öncelik 255 > kilit 250) yayınlar; `cmd_vel_timeout: 0.25 s` ve `max_deceleration: -2.0 m/s²` ile acil duruş mesafesi `~0.05 m` seviyesine indirilir.
- **Hassas hedef yönelim duruşu (Faz 1b kalibrasyon):** `angular.z.max_deceleration: -5.0 rad/s²` değeri `velocity_smoother.max_decel[2]` ile eşlenerek (`I_z ≈ 0.65 kg·m²`, `τ ≈ 3.25 N·m`, teker başı ~14 N << 73 N sürtünme sınırı) `rotate_to_heading` sonrası açısal aşım kesilir.
