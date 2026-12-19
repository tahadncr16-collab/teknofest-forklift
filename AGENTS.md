# AGENTS.md — Proje Anayasası (Tüm ajanlar için bağlayıcı)

Proje: TEKNOFEST otonom lojistik forklift robotu (klasik/deterministik tam otonom mimari: diff-drive şasi → EKF/SLAM/Nav2 → forklift çatal & görsel hizalama → 2 eksenli lazer tareti → görev katmanı).
Ortam: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (gz-sim 8, `ros_gz_sim`), RViz2.
Aktif faz: **Faz 2 ✅ tamamlandı (Forklift çatalı + ArUco/RGB-D algılama + PID docking)** → sıradaki faz: **Faz 3 — 2 eksenli lazer tareti + HSV/derinlik hedef takibi** (bkz. `docs/DECISIONS.md`).

## 1. Tek doğru kaynak
- `docs/INTERFACES.md` → paket isimleri, TF ağacı, joint isimleri, topic/tip/QoS, Gazebo dünya adı, ROS_DOMAIN_ID dağılımı.
- `docs/DECISIONS.md` → alınmış mimari kararlar.
- Kontrat dışı bir topic, frame, joint veya paket adı **uydurulmaz**. Değişiklik gerekiyorsa kodu yazmadan önce Coordinator'a gerekçesiyle bildirilir; Coordinator kontratı günceller.

## 2. Sahiplik (kim neye yazabilir)
| Ajan | Aktif olduğu faz | Yazabileceği yerler |
|---|---|---|
| coordinator | Tümü | `AGENTS.md`, `docs/`, `.agents/`, `.gitignore`, `README.md`, git commit/push |
| sim-urdf-engineer | Faz 1+ | `src/robot_description/` (**`urdf/ros2_control.xacro` HARİÇ**), `src/robot_gazebo/` |
| control-viz-engineer | Faz 1+ | `src/robot_control/`, `src/robot_navigation/`, `src/robot_description/urdf/ros2_control.xacro` |
| perception-engineer | Faz 2+ | `src/robot_perception/` (klasik OpenCV, AprilTag/ArUco, RGB-D derinlik/PCL algılama) |
| mission-engineer | Faz 2+/4 | `src/robot_mission/` (Behavior Tree / durum makinesi, docking + çatal + Nav2 orkestrasyonu) |
| qa-bringup-engineer | Faz 1+ | `src/robot_bringup/`, `tests/` |
| visual-inspector | Faz 1+ | `tools/visual_inspection/`, `artifacts/` (git dışı) |

- Başkasının alanındaki bir hatayı **kendin düzeltme**; dosya + satır + hata logu + önerilen düzeltme ile sahibine/Coordinator'a bildir.
- Ajanlar **git commit / push yapmaz**. Git yalnızca Coordinator'dadır.

## 3. Kod açıklama kuralı (zorunlu)
- Her dosyanın başında başlık yorumu: **amaç, sahibi (ajan), bağlı olduğu kontrat maddeleri**.
- Yorumlar **Türkçe**, tanımlayıcılar (değişken, topic, frame) **İngilizce**.
- "Ne yaptığını" değil **"neden"** açıklayan yorumlar: fizik değerleri (kütle, sürtünme, atalet), sensör parametreleri, QoS seçimleri, sihirli sayılar mutlaka gerekçelendirilir.
- Her pakette `README.md`: ne yapar, nasıl çalıştırılır, yayınladığı/dinlediği topic'ler, parametreler.

## 4. ROS 2 / Gazebo teknik kurallar
- REP-103 (birimler SI, x ileri / y sol / z yukarı) ve REP-105 (`odom → base_footprint → base_link`) zorunlu.
- Simülasyondaki tüm düğümlerde `use_sim_time: true`; `/clock` köprülenir.
- Robot ölçüleri ve kütleler Xacro `property` olarak tek yerde tanımlanır, sayılar dağıtılmaz.
- Her `link` için gerçekçi `inertial` (kutu/silindir formülleri) — atalet hatası Gazebo'da titreme/devrilme yapar.
- Launch dosyaları Python (`*.launch.py`), parametreler YAML'da; launch içine sabit sayı gömülmez.
- Paket bağımlılıkları `package.xml`'de eksiksiz; `rosdep install --from-paths src -y --ignore-src` temiz geçmeli.
- Mesaj tipleri ve topic'ler `docs/INTERFACES.md` ile birebir aynı olmalı (özellikle `TwistStamped`).
- **Deterministik / AI'sız öncelik (D-009):** Haritalama, konumlandırma, navigasyon, algılama, hizalama ve görev mantığında klasik deterministik yöntemler (`slam_toolbox`, `AMCL`, `robot_localization`, `Nav2`, AprilTag/ArUco, OpenCV/PCL, PID, Behavior Tree) varsayılandır; derin öğrenme ancak klasik yöntemin yetmediği kanıtlanıp Coordinator onaylarsa eklenir.
- **Yük ve temas fiziği (Faz 2+):** Palet ve çatal etkileşiminde gerçekçi kütle, ağırlık merkezi ve sürtünme (`mu`, `mu2`, temas sertliği) kullanılır; "manyetik/yapıştırma" hilesi yapılmaz.

## 5. Paralel çalışma izolasyonu
- Her ajan kendi `ROS_DOMAIN_ID` ve `GZ_PARTITION` değeri ile simülasyon açar (tablo `docs/INTERFACES.md` §7). Başka ajanın simülasyonuna bağlanılmaz.
- Testler bitince açılan tüm süreçler kapatılır (`gz sim`, `ros2 launch`, `rviz2`). Arkada sahipsiz süreç bırakılmaz.

## 6. "Bitti" tanımı (Verification Gate)
Bir görev ancak şunlar sağlanınca bitmiş sayılır (detay: `.agents/skills/ros2-verify/SKILL.md`):
1. `colcon build --symlink-install` hatasız ve uyarısız (ilgili paketler).
2. `xacro` → `check_urdf` temiz.
3. Headless Gazebo'da robot doğuyor; kontrattaki topic'ler beklenen Hz'de akıyor; TF ağacı kopuk değil.
4. Kod açıklama kuralı (§3) sağlanmış, README güncel.
5. Görsel denetim (visual-inspector) PASS.
6. **Faz 1b+ görev seviyesi test (`tests/`):** Navigasyon hedef ulaşımı (Faz 1b), palet hizalama hatası + yüklü devrilme kontrolü (Faz 2), uçtan uca görev akışı (Faz 4) otomatik script ile PASS.

Rapor formatı: **Yapılanlar / Değişen dosyalar / Doğrulama çıktısı (komut + sonuç) / Açık sorunlar.** "Çalışıyor olmalı" denmez; çalıştırılıp kanıt gösterilir.

## 7. Coordinator Operasyon Kuralları
- **İşçi takibi ve takılma koruması:** Bir işçiyi başlattıktan sonra mutlaka `swarm status` ile durumunu doğrula; uzun süren veya sessiz kalan işçiler için zamanlayıcı (`schedule`) kurup takılmaları zamanında yakala.
- **Süreç temizliği izolasyonu:** Global `pkill` (`pkill -f "gz sim"` vb.) **KESİNLİKLE YASAKTIR**. Yalnızca `setsid` ile başlatılan kendi süreç grubunun PGID'si (`kill -TERM -- -<PGID>` / `kill -KILL -- -<PGID>`) temizlenir; kullanıcının `ROS_DOMAIN_ID=0` simülasyonu her koşulda korunur.
- **Git etiket (tag) değişmezliği:** `faz1`, `faz2` ve sonraki faz etiketleri **asla taşınmaz, silinmez veya üzerine yazılmaz**; bakım/ara sürümler yeni etiket alır (örn. `faz2.1`).
- **Kullanıcı komut sunumu:** Kullanıcıya birden fazla terminalde çalıştırılacak komutlar verilirken her terminal ayrı bir kod bloğunda sunulur.
- **ROS 2 Jazzy bilinen tuzaklar:**
  - `rclpy` düğümünde aynı satırda logger severity değiştirmek (örn. `set_level(...)` zincirleme/hatalı kullanım) düğümü çökertir.
  - Nav2 `bt_navigator` `INACTIVE` durumdayken action client `server_is_ready()` `true` döner; hedef göndermeden önce `/bt_navigator/get_state` servisiyle `ACTIVE [3]` durumu doğrulanmalıdır.
