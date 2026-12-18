# AGENTS.md — Proje Anayasası (Tüm ajanlar için bağlayıcı)

Proje: TEKNOFEST otonom lojistik forklift robotu (ileride: forklift + 2 eksenli lazer tareti + yarı-otonom görev katmanı).
Ortam: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (gz-sim 8, `ros_gz_sim`), RViz2.
Aktif faz: **Faz 1 — Temel otonom şasi prototipi** (bkz. `docs/DECISIONS.md`).

## 1. Tek doğru kaynak
- `docs/INTERFACES.md` → paket isimleri, TF ağacı, joint isimleri, topic/tip/QoS, Gazebo dünya adı, ROS_DOMAIN_ID dağılımı.
- `docs/DECISIONS.md` → alınmış mimari kararlar.
- Kontrat dışı bir topic, frame, joint veya paket adı **uydurulmaz**. Değişiklik gerekiyorsa kodu yazmadan önce Coordinator'a gerekçesiyle bildirilir; Coordinator kontratı günceller.

## 2. Sahiplik (kim neye yazabilir)
| Ajan | Yazabileceği yerler |
|---|---|
| coordinator | `AGENTS.md`, `docs/`, `.agents/`, `.gitignore`, git commit/push |
| sim-urdf-engineer | `src/robot_description/` (**`urdf/ros2_control.xacro` HARİÇ**), `src/robot_gazebo/` |
| control-viz-engineer | `src/robot_control/`, `src/robot_navigation/`, `src/robot_description/urdf/ros2_control.xacro` |
| qa-bringup-engineer | `src/robot_bringup/`, `tests/` |
| visual-inspector | `tools/visual_inspection/`, `artifacts/` (git dışı) |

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

Rapor formatı: **Yapılanlar / Değişen dosyalar / Doğrulama çıktısı (komut + sonuç) / Açık sorunlar.** "Çalışıyor olmalı" denmez; çalıştırılıp kanıt gösterilir.
