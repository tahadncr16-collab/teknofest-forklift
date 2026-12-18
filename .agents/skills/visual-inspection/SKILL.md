---
name: visual-inspection
description: Gazebo simülasyonunu çok açılı kamerayla fotoğraflayıp PNG'leri görsel olarak denetleme reçetesi. visual-inspector ajanı simülasyonun görsel doğruluğunu (teker teması, sensör yerleşimi, devrilme, RViz2 görünümü) kontrol ederken kullanır.
---

# visual-inspection — Çok Açılı Görsel Denetim

Sahibi: visual-inspector. Araçlar `tools/visual_inspection/` altında, çıktılar `artifacts/visual/<tarih_saat>/` altında.
İzolasyon: `ROS_DOMAIN_ID=14`, `GZ_PARTITION=visual`.

## Yöntem
1. **Gözlem kamerası** (`tools/visual_inspection/inspector_camera.sdf`): statik, çarpışmasız, kütlesiz, 1280×720 kamera sensörü içeren model. Simülasyon açıldıktan sonra `ros_gz_sim create` ile dünyaya eklenir. Görüntü `ros_gz_bridge` (veya `gz topic`) ile alınır, PNG'ye yazılır.
2. Kamera `gz service -s /world/test_arena/set_pose` ile sırayla aşağıdaki pozlara taşınır (robotun anlık konumuna göre göreli hesaplanır), her pozdan sonra 1 sn beklenip kare kaydedilir:
   | # | Ad | Konum (robota göre) | Amaç |
   |---|---|---|---|
   | 1 | `iso` | (+1.5, +1.5, +1.2), robota bakar | genel duruş |
   | 2 | `side` | (0, +1.8, 0.10), yatay | teker-zemin teması, yerden yükseklik |
   | 3 | `front` | (+1.8, 0, 0.35), robota bakar | kamera/şasi simetrisi |
   | 4 | `top` | (0, 0, +3.0), aşağı bakar | LiDAR yeri, simetri |
   | 5 | `rear` | (−1.8, 0, 0.5) | caster ve arka montaj noktası |
3. **Robotun kendi kamerası**: `/front_camera/image_raw` bir kare → `onboard.png`.
4. **Hareket testi**: 2 sn ileri (0.3 m/s) + 1 sn dönüş → `iso_after_move.png`, `top_after_move.png`.
5. **RViz2**: GUI ile aç (`DISPLAY=:1`, X11), robot modeli + TF + LaserScan görünür olsun; 8 sn bekle, `xdotool search --name RViz` ile pencereyi öne al, `scrot -u rviz.png` (veya pencere ID ile `import`).
   Not: Gazebo sunucusu headless çalışabilir (`gz sim -s -r --headless-rendering`); gözlem kamerası yine render eder (NVIDIA EGL).

## Denetim listesi (her PNG'yi `read_file` ile bizzat aç ve bak)
- [ ] Tekerlekler zemine değiyor (gömülme / boşluk yok) — `side.png`
- [ ] Robot düz duruyor, devrik/eğik değil — `iso.png`, `front.png`
- [ ] LiDAR gövde üstünde ön-ortada, gövdenin içine gömülü değil — `top.png`, `iso.png`
- [ ] Ön kamera ön yüzde, ileri bakıyor; `onboard.png` zemini ve önü gösteriyor, kendi şasisini kapatmıyor
- [ ] Caster'lar yerde — `side.png`, `rear.png`
- [ ] Hareket sonrası robot ileri gitmiş ve dönmüş, devrilmemiş — `*_after_move.png`
- [ ] RViz2: model doğru renk/biçimde, TF eksenleri yerinde, `/scan` noktaları duvarlarla örtüşüyor — `rviz.png`

## Rapor
`artifacts/visual/<zaman>/REPORT.md`: her madde PASS/FAIL, FAIL ise **hangi PNG, ne görülüyor, olası sebep, hangi dosyanın sahibi** (ör. "side.png: sol teker zemine ~2 cm gömülü → `robot_description` base_link z ofseti, sahibi sim-urdf-engineer"). Son satır: `RESULT: PASS` veya `RESULT: FAIL`.
Temizlik: başlattığın tüm süreçleri kapat.
