# robot_perception

Klasik, deterministik ve yapay zeka kullanmayan (**D-009**, **D-013**) ArUco + RGB-D palet algılama paketi.

- **Sahibi:** `perception-engineer`
- **Algoritma:** OpenCV 4.6 `cv2.aruco` (`DICT_4X4_50`) alt-piksel köşe tespiti + `cv2.solvePnP` (`SOLVEPNP_IPPE_SQUARE`) + `32FC1` derinlik ROI medyan füzyonu + `tf2_ros` düzlemsel normal izdüşümü + EMA yumuşatma.

## Çalıştırma

```bash
# Varsayılan parametrelerle (simülasyon saati açık)
ros2 launch robot_perception perception.launch.py

# Özel YAML dosyası veya gerçek zamanlı mod ile
ros2 launch robot_perception perception.launch.py use_sim_time:=false params_file:=/path/to/perception.yaml
```

## Topic'ler

| Yön | Topic | Tip | Açıklama |
|---|---|---|---|
| Giriş | `/front_camera/image_raw` | `sensor_msgs/Image` | Ön RGB-D kamera renk kanalı (`front_camera_optical_link`) |
| Giriş | `/front_camera/depth/image_raw` | `sensor_msgs/Image` | Derinlik görüntüsü (`32FC1` metre; `16UC1` mm destekli) |
| Giriş | `/front_camera/camera_info` | `sensor_msgs/CameraInfo` | Kamera iç kalibrasyon matrisi (`K`, `D`) |
| Giriş | `/mission/state` | `std_msgs/String` | Opsiyonel görev durumu; `active_mission_states` dışında hız `idle_process_rate_hz` seviyesine kısılır |
| Çıkış | `/perception/pallet_pose` | `geometry_msgs/PoseStamped` | `base_footprint` çerçevesinde palet ön-merkez pozu (yalnızca tespit varken) |
| Çıkış | `/perception/pallet_detected` | `std_msgs/Bool` | Her karede aktif tespit durumu (`true`/`false`) |
| Çıkış | `/perception/pallet_id` | `std_msgs/Int32` | Algılanan ArUco ID'si (tespit yoksa `-1`) |
| Çıkış | `/perception/debug_image` | `sensor_msgs/Image` | ArUco sınırları, 3B eksen ve `(ID, x, y, yaw)` HUD (`bgr8`, yalnızca abone varken) |

## Koordinat Sözleşmesi (`docs/PHASE2_PLAN.md`)

- Çerçeve: `base_footprint` (REP-103: `+x` ileri, `+y` sol, `+z` yukarı).
- Robot palete dik ve ortalı bakarken etiket normali `(-1, 0, 0)` yönündedir; bu nedenle `pallet_yaw = atan2(-n_y, -n_x)` değerinde:
  - dik hizada `yaw = 0.0 rad`,
  - palet CCW dönükken `yaw > 0.0 rad`.

## Başlıca Parametreler (`config/perception.yaml`)

| Parametre | Varsayılan | Açıklama |
|---|---|---|
| `use_sim_time` | `true` | `/clock` kullanımı |
| `aruco_dictionary` | `"DICT_4X4_50"` | ArUco sözlüğü |
| `marker_size` | `0.10` | Etiket fiziksel kenar uzunluğu [m] |
| `target_marker_id` | `-1` | `-1`: en yakın palet; `>= 0`: belirli ID filtresi |
| `target_frame` | `"base_footprint"` | Çıktı TF çerçevesi |
| `use_depth_fusion` | `true` | RGB-D derinlik ROI medyan ölçekleme aktif mi |
| `depth_roi_ratio` | `0.4` | Etiket merkez ROI oranı |
| `depth_max_diff` | `0.25` | PnP–derinlik arası kabul edilen maksimum fark [m] |
| `depth_min_range` / `depth_max_range` | `0.15` / `6.0` | Geçerli derinlik aralığı [m] |
| `depth_max_age_sec` | `0.5` | Derinlik karesinin maksimum zaman farkı [s] |
| `marker_to_pallet_front_offset` | `0.0` | Etiketten palet ön yüzüne `+X_palet` ofseti [m] (örn. `-0.029`) |
| `publish_debug_image` | `true` | `/perception/debug_image` yayınlansın mı |
| `pose_smoothing_alpha` | `0.4` | EMA yumuşatma katsayısı `(0.0, 1.0]` |
| `missed_frames_before_reset` | `3` | EMA durumunu sıfırlamadan önce gereken ardışık kayıp kare sayısı |
| `max_process_rate_hz` | `15.0` | Aktif durumlarda veya `/mission/state` yokken maksimum işleme hızı [Hz] |
| `idle_process_rate_hz` | `2.0` | Görev `active_mission_states` dışındayken boşta işleme hızı [Hz] |
| `mission_state_topic` | `"/mission/state"` | Görev durumu topic'i (boş bırakılırsa abonelik açılmaz) |
| `active_mission_states` | `["ALIGN_AND_DOCK"]` | Tam hızda (`max_process_rate_hz`) çalışılacak görev durumları |
| `cache_static_tf` | `true` | İlk başarılı `lookup_transform` sonrası statik `(R, t)` dönüşümünü önbellekle |

## Performans Özellikleri

- **Tembel derinlik çözme:** `_depth_cb` her karede `imgmsg_to_cv2` çalıştırmaz; yalnızca son mesajı saklar ve dönüşümü ArUco tespit edilip PnP aşamasına geçildiğinde bir kez yapar.
- **Duruma duyarlı hız kısma:** `/mission/state` aktif liste dışındayken işleme hızı `idle_process_rate_hz` (2 Hz) ile sınırlanır; mesaj hiç gelmediyse veya durum `ALIGN_AND_DOCK` ise `max_process_rate_hz` (15 Hz) kullanılır. Header zaman damgası (sıfırsa node saati) kullanılır ve geri sıçramaya dayanıklıdır.
- **Ön-hesaplanan `obj_pts` ve statik TF önbelleği:** 3B etiket köşeleri `__init__` içinde bir kez oluşturulur; `source_frame -> target_frame` sabit dönüşümü önbelleğe alınır.
- **EMA sıfırlama debouncing:** Geçici tek karelik kayıplarda filtre geçmişi korunur; yalnızca ardışık `missed_frames_before_reset` kayıp kareden sonra sıfırlanır.

## Birim Testleri

```bash
colcon build --symlink-install --packages-select robot_perception
pytest src/robot_perception/test/test_pallet_detector.py -v
```
