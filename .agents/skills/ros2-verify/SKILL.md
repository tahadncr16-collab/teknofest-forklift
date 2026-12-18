---
name: ros2-verify
description: Faz kapısı doğrulama reçetesi. colcon build, xacro/check_urdf, headless Gazebo, topic Hz ve TF ağacı kontrolü. Bir ROS 2 paketini "bitti" ilan etmeden önce veya QA yaparken kullan.
---

# ros2-verify — Doğrulama Reçetesi

Her adımda **komutu ve çıktının özetini** rapora yaz. Bir adım kırmızıysa dur, hata logunun ilgili kısmını sahibine ilet.

## 0. Ortam (kendi izolasyon değerlerinle — `docs/INTERFACES.md` §7)
```bash
cd ~/.gemini/antigravity/scratch/teknofest_forklift_ws
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=<senin_id> GZ_PARTITION=<senin_partition>
```

## 1. Bağımlılık + build
```bash
rosdep install --from-paths src --ignore-src -y -r   # sudo isterse atla, eksikleri raporla
colcon build --symlink-install --packages-up-to <paket>   2>&1 | tail -n 30
source install/setup.bash
```
Kabul: `Summary: N packages finished`, hata 0, CMake/setuptools uyarısı yok.

## 2. Model doğrulama
```bash
xacro src/robot_description/urdf/robot.urdf.xacro > /tmp/robot_$ROS_DOMAIN_ID.urdf
check_urdf /tmp/robot_$ROS_DOMAIN_ID.urdf
```
Kabul: kök `base_footprint`, kontrattaki tüm link/joint'ler mevcut.

## 3. Headless simülasyon (zaman aşımlı)
```bash
timeout 60 ros2 launch robot_bringup sim.launch.py headless:=true rviz:=false > /tmp/sim_$ROS_DOMAIN_ID.log 2>&1 &
sleep 20
ros2 control list_controllers          # ikisi de 'active' olmalı
ros2 topic list
for t in /scan /imu/data /odom /joint_states /front_camera/image_raw /clock; do
  echo "== $t"; timeout 6 ros2 topic hz $t 2>&1 | grep -m1 "average rate" || echo "NO DATA"
done
ros2 run tf2_ros tf2_echo odom base_footprint --ros-args -p use_sim_time:=true 2>&1 | head -n 8   # (veya timeout 5)
ros2 run tf2_tools view_frames  # frames_*.pdf üretir; kopukluk kontrolü
```
Henüz `robot_bringup` yoksa: kendi paketinin launch'ı ile aynı adımları uygula.

Kabul Hz değerleri (±%20): `/scan` 10, `/imu/data` 100, `/front_camera/image_raw` 30, `/odom` ≈ 50–100, `/joint_states` ≈ 50–100.

## 4. Hareket testi
```bash
ros2 topic pub -r 10 -t 20 /cmd_vel/teleop geometry_msgs/msg/TwistStamped "{header: {frame_id: base_footprint}, twist: {linear: {x: 0.3}}}"
ros2 topic echo --once /odom --field pose.pose.position
```
Kabul: x ≈ 0.3 m/s × süre (±%25), y ve z sapması küçük, robot devrilmedi (z ≈ 0).
`/e_stop` true yayınlanınca hareket durmalı.

## 5. Temizlik (zorunlu)
```bash
pkill -f "gz sim" ; pkill -f "ros2 launch" ; pkill -f rviz2 ; pkill -f parameter_bridge
```
Sadece kendi başlattığın süreçleri öldürdüğünden emin olmak için mümkünse PID ile kapat.

## 6. Kod açıklama kontrolü
Değişen her dosyada başlık yorumu (amaç / sahip / kontrat), gerekçeli yorumlar ve paket `README.md` var mı? Eksikse FAIL.

## 7. Faz 1b+ görev seviyesi doğrulama (kapsam dahilindeyse)
- **Faz 1b (EKF + SLAM + Nav2):**
  - `map → odom → base_footprint` TF zinciri kopuksuz (`diff_drive_controller` `enable_odom_tf: false`, `odom → base_footprint` EKF'ten gelir).
  - Nav2 `/cmd_vel/nav` üzerinden hedef noktaya (`NavigateToPose`) ulaşır; araya engel konduğunda yeniden planlama veya recovery çalışır; `/e_stop=true` Nav2 komutunu anında keser.
- **Faz 2 (Forklift + Klasik Algılama + Docking):**
  - `robot_perception` palet/tag pozunu beklenen hata bandında (konum ≤ 3 cm, açı ≤ 3°) yayınlar.
  - `/cmd_vel/docking` ile hizalama + çatal kaldırma + 2 m taşıma testinde yük düşmez ve robot devrilmez (`|roll|, |pitch|` küçük).
- **Faz 4 (Tam Otonom Görev):**
  - Uçtan uca A→B alma/taşıma/bırakma senaryosu tek komutla (`tests/mission_test.*`) zaman aşımı içinde PASS verir.
