#!/usr/bin/env bash
# Amaç: Faz 1 ros2-verify adımlarını (build, URDF, headless Gazebo, kontrolcüler, topic Hz,
#       TF ağacı, hareket + e_stop) otomatik koşup net PASS/FAIL üreten smoke test script'i.
# Sahibi: qa-bringup-engineer
# Kontrat: docs/INTERFACES.md §3, §4, §5, §7, §8; .agents/skills/ros2-verify/SKILL.md

set -u

# --- Yapılandırma ve izolasyon ---
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}"
export GZ_PARTITION="${GZ_PARTITION:-qa}"
SIM_LOG="/tmp/smoke_sim_${ROS_DOMAIN_ID}.log"
URDF_OUT="/tmp/smoke_robot_${ROS_DOMAIN_ID}.urdf"
TF_DIR="/tmp/smoke_tf_${ROS_DOMAIN_ID}"

SIM_PGID=""
FAIL_COUNT=0
PASS_COUNT=0

# --- Yardımcı fonksiyonlar ---
record_pass() {
  echo "[PASS] $1"
  PASS_COUNT=$((PASS_COUNT + 1))
}

record_fail() {
  echo "[FAIL] $1"
  FAIL_COUNT=$((FAIL_COUNT + 1))
}

cleanup() {
  # Yalnızca bu script'in başlattığı süreç grubunu kapat (başka ajanların simülasyonuna dokunma!)
  if [[ -n "${SIM_PGID}" ]]; then
    echo "--- Temizlik: simülasyon süreç grubu (PGID=${SIM_PGID}) kapatılıyor ---"
    kill -TERM -- "-${SIM_PGID}" 2>/dev/null || true
    sleep 2
    kill -KILL -- "-${SIM_PGID}" 2>/dev/null || true
    wait "${SIM_PGID}" 2>/dev/null || true
    SIM_PGID=""
  fi
}
trap cleanup EXIT INT TERM

cd "${WS_DIR}" || exit 1
set +u
source /opt/ros/jazzy/setup.bash
set -u

echo "============================================================"
echo "TEKNOFEST Forklift Faz 1 Smoke Test"
echo "WS: ${WS_DIR} | ROS_DOMAIN_ID=${ROS_DOMAIN_ID} | GZ_PARTITION=${GZ_PARTITION}"
echo "============================================================"

# 1. Build (colcon)
echo ""
echo "=== 1. colcon build --symlink-install ==="
BUILD_LOG="/tmp/smoke_build_${ROS_DOMAIN_ID}.log"
if colcon build --symlink-install > "${BUILD_LOG}" 2>&1; then
  if grep -qE "stderr:" "${BUILD_LOG}"; then
    echo "UYARI: Build stderr çıktısı tespit edildi:"
    grep -A 5 "stderr:" "${BUILD_LOG}" | head -n 30
    record_fail "colcon build uyarısız değil (${BUILD_LOG})"
  else
    tail -n 10 "${BUILD_LOG}"
    record_pass "colcon build (0 hata, 0 uyarı)"
  fi
else
  tail -n 30 "${BUILD_LOG}"
  record_fail "colcon build başarısız (${BUILD_LOG})"
fi

set +u
source "${WS_DIR}/install/setup.bash"
set -u

# 2. Xacro -> check_urdf
echo ""
echo "=== 2. xacro + check_urdf ==="
if xacro src/robot_description/urdf/robot.urdf.xacro > "${URDF_OUT}" 2>&1; then
  URDF_CHECK="$(check_urdf "${URDF_OUT}" 2>&1)"
  echo "${URDF_CHECK}" | head -n 25
  if echo "${URDF_CHECK}" | grep -q "root Link: base_footprint"; then
    record_pass "check_urdf (kök: base_footprint)"
  else
    record_fail "check_urdf kök link base_footprint değil"
  fi
else
  cat "${URDF_OUT}"
  record_fail "xacro dönüşümü başarısız"
fi

# 3. Headless simülasyon başlatma (kendi süreç grubu: setsid)
echo ""
echo "=== 3. Headless simülasyon başlatılıyor ==="
rm -rf "${TF_DIR}"
mkdir -p "${TF_DIR}"
setsid ros2 launch robot_bringup sim.launch.py headless:=true rviz:=false > "${SIM_LOG}" 2>&1 &
SIM_PGID=$!
echo "Simülasyon başlatıldı (PGID=${SIM_PGID}), 20 sn bekleniyor..."
sleep 20

if ! kill -0 "${SIM_PGID}" 2>/dev/null; then
  echo "HATA: Simülasyon erken kapandı. Log sonu:"
  tail -n 40 "${SIM_LOG}"
  record_fail "sim.launch.py erken sonlandı"
  exit 1
fi
record_pass "sim.launch.py ayakta (20 sn sonra)"

# 4. Kontrolcüler
echo ""
echo "=== 4. ros2 control list_controllers ==="
CTRL_OUT="$(timeout 10 ros2 control list_controllers 2>&1 || true)"
echo "${CTRL_OUT}"
if echo "${CTRL_OUT}" | grep -q "joint_state_broadcaster.*active" && \
   echo "${CTRL_OUT}" | grep -q "diff_drive_controller.*active"; then
  record_pass "joint_state_broadcaster ve diff_drive_controller active"
else
  record_fail "Kontrolcüler active değil"
fi

# 5. Topic Hz kontrolleri (±%20 tolerans; /clock duvar saati, sensörler AGENTS.md §4 gereği sim-time ile ölçülür)
echo ""
echo "=== 5. Topic Hz kontrolleri ==="
check_topic_hz() {
  local topic="$1"
  local min_hz="$2"
  local max_hz="$3"
  local time_flag="${4:--s}"
  local out
  # Gazebo RTF < 1.0 olduğunda duvar saati gerçek sensör hızını düşük gösterir;
  # bu nedenle sensör topic'leri -s (--use-sim-time), /clock ise --wall-time ile ölçülür.
  # İlk örnek pencere ısınmasında dalgalanabildiği için en güncel (son) average rate alınır.
  out="$(timeout 8 ros2 topic hz "${time_flag}" "${topic}" 2>&1 || true)"
  local rate
  rate="$(echo "${out}" | grep "average rate:" | tail -n 1 | awk '{print $3}' || true)"
  if [[ -z "${rate}" ]]; then
    echo "  ${topic}: VERİ YOK"
    record_fail "topic ${topic} veri üretmiyor"
    return
  fi
  echo "  ${topic}: ${rate} Hz (beklenen: ${min_hz}–${max_hz} Hz, mod: ${time_flag})"
  if python3 -c "import sys; r=float('${rate}'); sys.exit(0 if ${min_hz} <= r <= ${max_hz} else 1)"; then
    record_pass "topic ${topic} (${rate} Hz)"
  else
    record_fail "topic ${topic} hız sınır dışı (${rate} Hz, beklenen ${min_hz}–${max_hz})"
  fi
}

check_topic_hz "/clock" 1.0 10000.0 "--wall-time"
check_topic_hz "/scan" 8.0 12.0 "-s"
check_topic_hz "/imu/data" 80.0 120.0 "-s"
check_topic_hz "/front_camera/image_raw" 24.0 36.0 "-s"
check_topic_hz "/odom" 40.0 120.0 "-s"
check_topic_hz "/joint_states" 40.0 120.0 "-s"

# 6. TF ağacı kontrolü
echo ""
echo "=== 6. TF ağacı kontrolü ==="
TF_OUT="$(timeout 6 ros2 run tf2_ros tf2_echo odom base_footprint --ros-args -p use_sim_time:=true 2>&1 || true)"
if echo "${TF_OUT}" | grep -q "Translation:"; then
  echo "${TF_OUT}" | grep -m2 -A 2 "Translation:" | head -n 6
  record_pass "TF odom -> base_footprint erişilebilir"
else
  echo "${TF_OUT}" | head -n 10
  record_fail "TF odom -> base_footprint alınamadı"
fi

# view_frames ile tüm frame bağlantıları (timeout 10)
(cd "${TF_DIR}" && timeout 10 ros2 run tf2_tools view_frames --ros-args -p use_sim_time:=true > "${TF_DIR}/view_frames.log" 2>&1 || true)
EXPECTED_FRAMES=(
  odom base_footprint base_link
  counterweight_link
  left_wheel_link right_wheel_link
  front_caster_link rear_caster_link
  lidar_link imu_link
  front_camera_link front_camera_optical_link
  forklift_mount_link fork_mast_link fork_carriage_link
  turret_mount_link
)
TF_GV="$(find "${TF_DIR}" -name 'frames_*.gv' | head -n 1)"
if [[ -n "${TF_GV}" ]]; then
  MISSING=()
  for f in "${EXPECTED_FRAMES[@]}"; do
    if ! grep -q "\"${f}\"" "${TF_GV}"; then
      MISSING+=("${f}")
    fi
  done
  if [[ ${#MISSING[@]} -eq 0 ]]; then
    record_pass "TF ağacında tüm ${#EXPECTED_FRAMES[@]} kontrat frame'i mevcut"
  else
    record_fail "TF ağacında eksik frame'ler: ${MISSING[*]}"
  fi
else
  record_fail "view_frames çıktısı (.gv) üretilemedi"
fi

# 7. Hareket testi (/cmd_vel/teleop 0.3 m/s ileri, ~2 sn)
echo ""
echo "=== 7. Hareket testi ==="
get_odom_xyz() {
  timeout 6 ros2 topic echo --once /odom --field pose.pose.position 2>/dev/null \
    | python3 -c "
import sys, re
txt = sys.stdin.read()
vals = {}
for k in ('x','y','z'):
    m = re.search(rf'^{k}:\s*([-\deE.+]+)', txt, re.M)
    if m: vals[k] = float(m.group(1))
if len(vals)==3:
    print(f\"{vals['x']:.4f} {vals['y']:.4f} {vals['z']:.4f}\")
"
}

POS0="$(get_odom_xyz || true)"
echo "  Başlangıç odom (x y z): ${POS0:-YOK}"
timeout 6 ros2 topic pub -r 10 -t 20 /cmd_vel/teleop geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: base_footprint}, twist: {linear: {x: 0.3}}}" > /dev/null 2>&1 || true
sleep 1
POS1="$(get_odom_xyz || true)"
echo "  Hareket sonrası odom (x y z): ${POS1:-YOK}"

if [[ -n "${POS0}" && -n "${POS1}" ]]; then
  DX="$(python3 -c "print(f'{float(\"${POS1}\".split()[0]) - float(\"${POS0}\".split()[0]):.4f}')")"
  DY="$(python3 -c "print(f'{abs(float(\"${POS1}\".split()[1]) - float(\"${POS0}\".split()[1])):.4f}')")"
  Z1="$(python3 -c "print(f'{abs(float(\"${POS1}\".split()[2])):.4f}')")"
  echo "  dx=${DX} m, |dy|=${DY} m, |z|=${Z1} m"
  if python3 -c "import sys; sys.exit(0 if 0.25 <= float('${DX}') <= 0.90 and float('${DY}') <= 0.15 and float('${Z1}') <= 0.05 else 1)"; then
    record_pass "Hareket testi (dx=${DX} m, |dy|=${DY} m, |z|=${Z1} m)"
  else
    record_fail "Hareket testi sınır dışı (dx=${DX} m, |dy|=${DY} m, |z|=${Z1} m)"
  fi
else
  record_fail "Hareket testi için /odom okunamadı"
fi

# 8. E-stop kilidi testi
echo ""
echo "=== 8. /e_stop=true kilidi testi ==="
timeout 5 ros2 topic pub -r 10 -t 15 /e_stop std_msgs/msg/Bool "{data: true}" > /dev/null 2>&1 &
ESTOP_PUB_PID=$!
sleep 0.5
POS_E0="$(get_odom_xyz || true)"
timeout 5 ros2 topic pub -r 10 -t 15 /cmd_vel/teleop geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: base_footprint}, twist: {linear: {x: 0.3}}}" > /dev/null 2>&1 || true
wait "${ESTOP_PUB_PID}" 2>/dev/null || true
POS_E1="$(get_odom_xyz || true)"
echo "  E-stop öncesi: ${POS_E0:-YOK} | sonrası: ${POS_E1:-YOK}"
if [[ -n "${POS_E0}" && -n "${POS_E1}" ]]; then
  EDX="$(python3 -c "print(f'{abs(float(\"${POS_E1}\".split()[0]) - float(\"${POS_E0}\".split()[0])):.4f}')")"
  echo "  E-stop sırasında |dx|=${EDX} m"
  if python3 -c "import sys; sys.exit(0 if float('${EDX}') <= 0.05 else 1)"; then
    record_pass "/e_stop kilidi çalışıyor (|dx|=${EDX} m)"
  else
    record_fail "/e_stop kilidi çalışmıyor (|dx|=${EDX} m)"
  fi
else
  record_fail "/e_stop testi için /odom okunamadı"
fi

echo ""
echo "============================================================"
echo "SONUÇ: PASS=${PASS_COUNT}, FAIL=${FAIL_COUNT}"
echo "Log: ${SIM_LOG}"
echo "============================================================"

if [[ "${FAIL_COUNT}" -eq 0 ]]; then
  exit 0
else
  exit 1
fi
