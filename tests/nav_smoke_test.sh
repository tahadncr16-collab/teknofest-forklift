#!/usr/bin/env bash
# Amaç: Faz 1b / D-011 Nav2 (RPP) + AMCL + EKF + twist_mux uçtan uca QA ve benchmark script'i.
#       - Geçersiz nav_mode temiz hata + 0 yetim süreç kontrolü
#       - sim.launch.py nav_mode:=nav açılışı, 2x kontrolcü + 10/10 Nav2 lifecycle active
#       - /odometry/filtered Hz, map -> odom -> base_footprint TF zinciri
#       - /cmd_vel (twist_mux) ve /cmd_vel/nav (collision_monitor) tek yayıncı izolasyonu
#       - /initialpose (0, 0, 0) + süre eşikli 2x slalom hedefi (<20 s, <28 s)
#       - Haritasız dinamik sürpriz engel (dynamic_surprise_box) spawn + kaçınma (<25 s)
#       - Hareket halindeyken /e_stop=true aktif fren testi (stop_dist ≤ 0.12 m, hold_drift ≤ 0.02 m)
# Sahibi: qa-bringup-engineer
# Kontrat: docs/INTERFACES.md §3, §4, §5, §6, §7, §8; docs/DECISIONS.md D-011

set -u

# --- Yapılandırma ve izolasyon ---
# Kritik: Kullanıcının ROS_DOMAIN_ID=0 simülasyonuna asla dokunma!
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}"
export GZ_PARTITION="${GZ_PARTITION:-qa}"
SIM_LOG="/tmp/nav_smoke_sim_${ROS_DOMAIN_ID}.log"
INVALID_LOG="/tmp/nav_smoke_invalid_${ROS_DOMAIN_ID}.log"
SPAWN_LOG="/tmp/nav_smoke_spawn_${ROS_DOMAIN_ID}.log"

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

kill_pgid() {
  local pgid="$1"
  if [[ -n "${pgid}" ]]; then
    kill -TERM -- "-${pgid}" 2>/dev/null || true
    sleep 2
    kill -KILL -- "-${pgid}" 2>/dev/null || true
    wait "${pgid}" 2>/dev/null || true
  fi
}

cleanup() {
  # Yalnızca bu script'in başlattığı setsid süreç grubunu kapat (global pkill YASAK!)
  if [[ -n "${SIM_PGID}" ]]; then
    echo "--- Temizlik: simülasyon süreç grubu (PGID=${SIM_PGID}) kapatılıyor ---"
    kill_pgid "${SIM_PGID}"
    local rem
    rem="$(pgrep -g "${SIM_PGID}" 2>/dev/null | wc -l || true)"
    echo "  Kalan PGID süreci: ${rem}"
    SIM_PGID=""
  fi
}
trap cleanup EXIT INT TERM

cd "${WS_DIR}" || exit 1
set +u
source /opt/ros/jazzy/setup.bash
source "${WS_DIR}/install/setup.bash"
set -u

echo "============================================================"
echo "TEKNOFEST Forklift Faz 1b / D-011 Nav2 (RPP) Slalom QA Test"
echo "WS: ${WS_DIR} | ROS_DOMAIN_ID=${ROS_DOMAIN_ID} | GZ_PARTITION=${GZ_PARTITION}"
echo "============================================================"

# 1. Geçersiz nav_mode kontrolü + 0 yetim süreç
echo ""
echo "=== 1. Geçersiz nav_mode hata ve yetim süreç kontrolü ==="
setsid timeout 10 ros2 launch robot_bringup sim.launch.py nav_mode:=invalid_mode rviz:=false headless:=true > "${INVALID_LOG}" 2>&1 &
INVALID_PGID=$!
wait "${INVALID_PGID}" 2>/dev/null
INVALID_RC=$?
INVALID_OUT="$(cat "${INVALID_LOG}")"
ORPHAN_CNT="$(pgrep -g "${INVALID_PGID}" 2>/dev/null | wc -l || true)"
if [[ "${ORPHAN_CNT}" -gt 0 ]]; then
  kill_pgid "${INVALID_PGID}"
fi

if echo "${INVALID_OUT}" | grep -q "Geçersiz nav_mode" && [[ "${ORPHAN_CNT}" -eq 0 ]]; then
  record_pass "Geçersiz nav_mode temiz hata üretti (rc=${INVALID_RC}, yetim süreç=${ORPHAN_CNT})"
else
  echo "${INVALID_OUT}" | tail -n 15
  record_fail "Geçersiz nav_mode testi başarısız (rc=${INVALID_RC}, yetim süreç=${ORPHAN_CNT})"
fi

# 2. Headless simülasyon + EKF + Nav2 (RPP) başlatma
echo ""
echo "=== 2. Headless simülasyon (nav_mode:=nav) başlatılıyor ==="
setsid ros2 launch robot_bringup sim.launch.py nav_mode:=nav headless:=true rviz:=false > "${SIM_LOG}" 2>&1 &
SIM_PGID=$!
echo "Simülasyon başlatıldı (PGID=${SIM_PGID}), Nav2 aktivasyonu bekleniyor..."

NAV2_NODES=(
  map_server
  amcl
  controller_server
  smoother_server
  planner_server
  behavior_server
  velocity_smoother
  collision_monitor
  bt_navigator
  waypoint_follower
)

# En fazla 60 sn boyunca çekirdek Nav2 düğümlerinin active [3] olmasını bekle
READY=0
for i in $(seq 1 12); do
  sleep 5
  if ! kill -0 "${SIM_PGID}" 2>/dev/null; then
    echo "HATA: Simülasyon erken kapandı. Log sonu:"
    tail -n 40 "${SIM_LOG}"
    record_fail "sim.launch.py nav_mode:=nav erken sonlandı"
    exit 1
  fi
  BT_STATE="$(timeout 5 ros2 lifecycle get /bt_navigator 2>/dev/null || true)"
  AMCL_STATE="$(timeout 5 ros2 lifecycle get /amcl 2>/dev/null || true)"
  if echo "${BT_STATE}" | grep -q "active \[3\]" && echo "${AMCL_STATE}" | grep -q "active \[3\]"; then
    READY=1
    echo "  Nav2 çekirdek düğümleri aktif oldu (~$((i * 5)) sn)."
    break
  fi
done

if [[ "${READY}" -eq 1 ]]; then
  record_pass "sim.launch.py nav_mode:=nav ayakta ve Nav2 aktif"
else
  record_fail "Nav2 60 sn içinde aktif olmadı (${SIM_LOG})"
fi

# 3. Kontrolcüler ve 10/10 Nav2 lifecycle durumu
echo ""
echo "=== 3. Kontrolcüler ve Nav2 lifecycle düğümleri ==="
CTRL_OUT=""
# Nav2 hızlı (~5 sn) aktif olduğunda kontrolcü spawner'ları henüz bitmemiş olabilir; kısa retry.
for attempt in $(seq 1 8); do
  CTRL_OUT="$(timeout 10 ros2 control list_controllers 2>&1 || true)"
  if echo "${CTRL_OUT}" | grep -q "joint_state_broadcaster.*active" && \
     echo "${CTRL_OUT}" | grep -q "diff_drive_controller.*active"; then
    break
  fi
  if [[ "${attempt}" -lt 8 ]]; then
    sleep 2
  fi
done
echo "${CTRL_OUT}"
if echo "${CTRL_OUT}" | grep -q "joint_state_broadcaster.*active" && \
   echo "${CTRL_OUT}" | grep -q "diff_drive_controller.*active"; then
  record_pass "joint_state_broadcaster ve diff_drive_controller active"
else
  record_fail "Kontrolcüler active değil"
fi

INACTIVE_NAV=()
for n in "${NAV2_NODES[@]}"; do
  STATE="UNKNOWN"
  # Soğuk DDS/lifecycle sorgu düşmelerine karşı kısa retry döngüsü (6 deneme × 5 sn)
  for attempt in $(seq 1 6); do
    STATE="$(timeout 5 ros2 lifecycle get "/${n}" 2>/dev/null || echo "UNKNOWN")"
    if echo "${STATE}" | grep -q "active \[3\]"; then
      break
    fi
    if [[ "${attempt}" -lt 6 ]]; then
      sleep 1
    fi
  done
  echo "  /${n}: ${STATE}"
  if ! echo "${STATE}" | grep -q "active \[3\]"; then
    INACTIVE_NAV+=("${n}(${STATE})")
  fi
done
if [[ ${#INACTIVE_NAV[@]} -eq 0 ]]; then
  record_pass "Tüm ${#NAV2_NODES[@]}/10 Nav2 lifecycle düğümü active [3]"
else
  record_fail "Aktif olmayan Nav2 düğümleri: ${INACTIVE_NAV[*]}"
fi

# 4. /odometry/filtered akışı (sim-time ölçümü, EKF hedefi 30 Hz)
echo ""
echo "=== 4. /odometry/filtered topic akışı ==="
ODOM_FILT_OUT="$(timeout 8 ros2 topic hz -s /odometry/filtered 2>&1 || true)"
ODOM_FILT_RATE="$(echo "${ODOM_FILT_OUT}" | grep "average rate:" | tail -n 1 | awk '{print $3}' || true)"
if [[ -n "${ODOM_FILT_RATE}" ]]; then
  echo "  /odometry/filtered: ${ODOM_FILT_RATE} Hz (sim-time, beklenen: 24–36 Hz)"
  if python3 -c "import sys; sys.exit(0 if 24.0 <= float('${ODOM_FILT_RATE}') <= 36.0 else 1)"; then
    record_pass "/odometry/filtered akıyor (${ODOM_FILT_RATE} Hz)"
  else
    record_fail "/odometry/filtered hız sınır dışı (${ODOM_FILT_RATE} Hz, beklenen 24–36 Hz)"
  fi
else
  record_fail "/odometry/filtered veri üretmiyor"
fi

# 5. TF zinciri (map -> odom -> base_footprint ve map -> base_footprint)
echo ""
echo "=== 5. TF zinciri kontrolü ==="
check_tf() {
  local parent="$1"
  local child="$2"
  local out
  out="$(timeout 6 ros2 run tf2_ros tf2_echo "${parent}" "${child}" --ros-args -p use_sim_time:=true 2>&1 || true)"
  if echo "${out}" | grep -q "Translation:"; then
    echo "  ${parent} -> ${child}: OK"
    record_pass "TF ${parent} -> ${child} erişilebilir"
  else
    echo "  ${parent} -> ${child}: FAIL"
    echo "${out}" | head -n 6
    record_fail "TF ${parent} -> ${child} alınamadı"
  fi
}
check_tf map odom
check_tf odom base_footprint
check_tf map base_footprint

# 6. /cmd_vel izolasyonu (twist_mux -> /cmd_vel, collision_monitor -> /cmd_vel/nav, e_stop_guard -> /cmd_vel/e_stop)
echo ""
echo "=== 6. /cmd_vel izolasyonu kontrolü ==="
CMD_VEL_INFO="$(timeout 6 ros2 topic info /cmd_vel -v 2>&1 || true)"
echo "${CMD_VEL_INFO}"
if echo "${CMD_VEL_INFO}" | grep -q "Type: geometry_msgs/msg/TwistStamped" && \
   echo "${CMD_VEL_INFO}" | grep -q "Publisher count: 1" && \
   echo "${CMD_VEL_INFO}" | grep -q "Node name: twist_mux"; then
  record_pass "/cmd_vel yalnızca 1 yayıncıya (twist_mux, TwistStamped) sahip"
else
  record_fail "/cmd_vel izolasyon kuralı ihlal edildi"
fi

CMD_NAV_INFO="$(timeout 6 ros2 topic info /cmd_vel/nav -v 2>&1 || true)"
echo "${CMD_NAV_INFO}"
if echo "${CMD_NAV_INFO}" | grep -q "Type: geometry_msgs/msg/TwistStamped" && \
   echo "${CMD_NAV_INFO}" | grep -q "Publisher count: 1" && \
   echo "${CMD_NAV_INFO}" | grep -q "Node name: collision_monitor"; then
  record_pass "/cmd_vel/nav yayıncısı yalnızca collision_monitor (TwistStamped)"
else
  record_fail "/cmd_vel/nav yayıncı kontrolü başarısız"
fi

CMD_ESTOP_INFO="$(timeout 6 ros2 topic info /cmd_vel/e_stop -v 2>&1 || true)"
echo "${CMD_ESTOP_INFO}"
if echo "${CMD_ESTOP_INFO}" | grep -q "Type: geometry_msgs/msg/TwistStamped" && \
   echo "${CMD_ESTOP_INFO}" | grep -q "Publisher count: 1" && \
   echo "${CMD_ESTOP_INFO}" | grep -q "Node name: e_stop_guard"; then
  record_pass "/cmd_vel/e_stop yayıncısı yalnızca e_stop_guard (TwistStamped)"
else
  record_fail "/cmd_vel/e_stop yayıncı kontrolü başarısız"
fi

# 7. Süre eşikli Slalom + Haritasız Sürpriz Engel + /e_stop kesme testi
echo ""
echo "=== 7. AMCL /initialpose, Süre Eşikli Slalom, Sürpriz Engel ve /e_stop Testi ==="
SPAWN_LOG="${SPAWN_LOG}" python3 - <<'PYEOF'
import math
import os
import subprocess
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


# D-011: Haritada bulunmayan geçici sürpriz engel SDF tanımı (0.5 x 0.5 x 0.8 m).
# z=0.40 m verilerek kutunun alt yüzeyi z=0 zeminine tam oturur.
SURPRISE_BOX_SDF = """<sdf version="1.8">
  <model name="dynamic_surprise_box">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <geometry>
          <box>
            <size>0.5 0.5 0.8</size>
          </box>
        </geometry>
      </collision>
      <visual name="visual">
        <geometry>
          <box>
            <size>0.5 0.5 0.8</size>
          </box>
        </geometry>
        <material>
          <ambient>0.9 0.2 0.8 1</ambient>
          <diffuse>0.9 0.2 0.8 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_diff(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


class NavSlalomClient(Node):
    def __init__(self):
        super().__init__(
            'nav_slalom_qa_client',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
        )
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.estop_pub = self.create_publisher(Bool, '/e_stop', 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.odom_pose = None
        self.amcl_pose = None
        self.min_scan_window = float('inf')
        self._track_scan = False
        self.recoveries = 0
        self.create_subscription(Odometry, '/odometry/filtered', self._odom_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl_cb, 10)
        scan_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, scan_qos)

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        self.odom_pose = (p.x, p.y, yaw)

    def _amcl_cb(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        self.amcl_pose = (p.x, p.y, yaw)

    def _scan_cb(self, msg: LaserScan):
        if not self._track_scan:
            return
        # 0.12 m altındaki sensör gürültüsü/gövde içi okumaları hariç tut
        valid = [r for r in msg.ranges if math.isfinite(r) and r >= max(0.12, msg.range_min)]
        if valid:
            self.min_scan_window = min(self.min_scan_window, min(valid))

    def _feedback_cb(self, feedback_msg):
        self.recoveries = max(self.recoveries, feedback_msg.feedback.number_of_recoveries)

    def spin_for(self, wall_sec: float):
        end = time.monotonic() + wall_sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def publish_initial_pose(self, x: float, y: float, yaw: float):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        qx, qy, qz, qw = yaw_to_quat(yaw)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        # AMCL başlangıç kovaryansı: x,y = 0.05 m^2, yaw = 0.05 rad^2
        cov = [0.0] * 36
        cov[0] = 0.05
        cov[7] = 0.05
        cov[35] = 0.05
        msg.pose.covariance = cov
        for _ in range(5):
            self.init_pub.publish(msg)
            self.spin_for(0.2)

    def make_goal(self, x: float, y: float, yaw: float) -> NavigateToPose.Goal:
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        qx, qy, qz, qw = yaw_to_quat(yaw)
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw
        return goal

    def send_and_measure(self, label: str, x: float, y: float, yaw: float, max_wall_sec: float):
        self.min_scan_window = float('inf')
        self.recoveries = 0
        self._track_scan = True

        goal = self.make_goal(x, y, yaw)
        t0_wall = time.monotonic()
        t0_sim = self.get_clock().now().nanoseconds * 1e-9

        send_future = self.nav_client.send_goal_async(goal, feedback_callback=self._feedback_cb)
        end_send = time.monotonic() + 10.0
        while not send_future.done() and time.monotonic() < end_send:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not send_future.done():
            self._track_scan = False
            return False, 'GOAL_SEND_TIMEOUT'
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            self._track_scan = False
            return False, 'GOAL_REJECTED'

        # Süre eşiğinin aşılması durumunda teşhis için bir miktar ek bekleme (en fazla +15 s)
        result_future = goal_handle.get_result_async()
        hard_deadline = t0_wall + max_wall_sec + 15.0
        while not result_future.done() and time.monotonic() < hard_deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

        t1_wall = time.monotonic()
        t1_sim = self.get_clock().now().nanoseconds * 1e-9
        self._track_scan = False
        wall_dt = t1_wall - t0_wall
        sim_dt = t1_sim - t0_sim
        rtf = (sim_dt / wall_dt) if wall_dt > 0 else 0.0

        if not result_future.done():
            goal_handle.cancel_goal_async()
            self.spin_for(1.0)
            return False, f'RESULT_TIMEOUT (wall={wall_dt:.2f}s, sim={sim_dt:.2f}s, limit<{max_wall_sec:.0f}s)'

        status = result_future.result().status
        pose = self.amcl_pose or self.odom_pose
        err_xy = math.hypot(pose[0] - x, pose[1] - y) if pose else float('nan')
        err_yaw = angle_diff(pose[2], yaw) if pose else float('nan')
        ok = (status == GoalStatus.STATUS_SUCCEEDED) and (wall_dt < max_wall_sec)
        info = (
            f'status={status}, wall={wall_dt:.2f}s (limit<{max_wall_sec:.0f}s), '
            f'sim={sim_dt:.2f}s, RTF={rtf:.2f}, recoveries={self.recoveries}, '
            f'min_scan={self.min_scan_window:.2f}m, err_xy={err_xy:.3f}m, err_yaw={err_yaw:.3f}rad'
        )
        print(f'  [{label}] {info}')
        return ok, info

    def spawn_surprise_box(self, x: float, y: float, z: float):
        spawn_log = os.environ.get('SPAWN_LOG', '/tmp/nav_smoke_spawn.log')
        cmd = [
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-world', 'test_arena',
            '-name', 'dynamic_surprise_box',
            '-x', str(x), '-y', str(y), '-z', str(z),
            '-string', SURPRISE_BOX_SDF,
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=20)
        with open(spawn_log, 'w', encoding='utf-8') as f:
            f.write(res.stdout + '\n' + res.stderr)
        if res.returncode != 0:
            return False, f'rc={res.returncode}, stderr={res.stderr.strip()[:200]}'
        # Yeni engelin LiDAR taramasına ve local costmap'e işlenmesi için 2 s döndür
        self.spin_for(2.0)
        return True, f'spawned at ({x}, {y}, {z})'

    def test_estop_interrupt(self, x: float, y: float, yaw: float):
        start = self.odom_pose
        if start is None:
            return False, 'NO_ODOM'
        goal = self.make_goal(x, y, yaw)
        send_future = self.nav_client.send_goal_async(goal)
        end = time.monotonic() + 10.0
        while not send_future.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not send_future.done() or not send_future.result().accepted:
            return False, 'GOAL4_NOT_ACCEPTED'
        goal_handle = send_future.result()

        # Robotun gerçekten hareket halinde olduğunu doğrula (≥ 0.20 m yer değiştirme)
        moved = 0.0
        move_deadline = time.monotonic() + 10.0
        while time.monotonic() < move_deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.odom_pose is not None:
                moved = math.hypot(self.odom_pose[0] - start[0], self.odom_pose[1] - start[1])
                if moved >= 0.20:
                    break
        print(f'  [E-STOP] Hareket tespit edildi: {moved:.3f} m -> /e_stop=true yayınlanıyor...')
        if moved < 0.05:
            goal_handle.cancel_goal_async()
            self.spin_for(1.0)
            return False, f'ROBOT_DID_NOT_MOVE (moved={moved:.3f} m)'

        # /e_stop=true yayınlandığı anki konumu kaydet ve 20 Hz ile kilidi aktif tut
        pos_trigger = (self.odom_pose[0], self.odom_pose[1])
        estop_msg = Bool(data=True)
        stop_end = time.monotonic() + 1.0
        while time.monotonic() < stop_end:
            self.estop_pub.publish(estop_msg)
            rclpy.spin_once(self, timeout_sec=0.05)

        pos_a = (self.odom_pose[0], self.odom_pose[1])
        stop_dist = math.hypot(pos_a[0] - pos_trigger[0], pos_a[1] - pos_trigger[1])

        hold_end = time.monotonic() + 2.5
        while time.monotonic() < hold_end:
            self.estop_pub.publish(estop_msg)
            rclpy.spin_once(self, timeout_sec=0.05)
        pos_b = (self.odom_pose[0], self.odom_pose[1])
        hold_drift = math.hypot(pos_b[0] - pos_a[0], pos_b[1] - pos_a[1])

        print(
            f'  [E-STOP] Tetik->duruş mesafesi: {stop_dist:.4f} m | '
            f'2.5 s tutma kayması: {hold_drift:.4f} m'
        )

        # Temizlik: hedefi iptal et ve e_stop kilidini bırak
        goal_handle.cancel_goal_async()
        release_end = time.monotonic() + 0.5
        while time.monotonic() < release_end:
            self.estop_pub.publish(Bool(data=False))
            rclpy.spin_once(self, timeout_sec=0.05)

        # Aktif e_stop_guard (/cmd_vel/e_stop, öncelik 255) ve max_deceleration=-2.0 m/s² için
        # fiziksel alt sınır v²/(2|a|) = 0.45²/4.0 ≈ 0.051 m + aktarım/tepki payıdır.
        # stop_dist ≤ 0.12 m eski 0.5 s timeout süzülmesini (~0.30 m) kesin yakalar;
        # hold_drift ≤ 0.02 m kilit altında robotun tam sabit kaldığını doğrular.
        ok = (stop_dist <= 0.12) and (hold_drift <= 0.02)
        return ok, f'stop_dist={stop_dist:.4f}m (limit≤0.12m), hold_drift={hold_drift:.4f}m (limit≤0.02m)'


rclpy.init()
node = NavSlalomClient()
ok_all = True
try:
    if not node.nav_client.wait_for_server(timeout_sec=15.0):
        print('RESULT_FAIL|navigate_to_pose action sunucusu bulunamadı')
        sys.exit(2)

    # /odometry/filtered gelene kadar kısa bekleme ve AMCL başlangıç pozu
    node.spin_for(2.0)
    node.publish_initial_pose(0.0, 0.0, 0.0)
    node.spin_for(1.5)
    print(f'RESULT_INFO|initialpose set (0,0,0), amcl={node.amcl_pose}, odom={node.odom_pose}')

    # Hedef 1: Mavi ön-orta slalom kutusunun etrafından geçiş (< 20 s)
    ok1, info1 = node.send_and_measure('Slalom Hedef 1', 2.80, 0.00, 0.00, max_wall_sec=20.0)
    if ok1:
        print(f'RESULT_PASS|Slalom Hedef 1 (2.80, 0.00, yaw=0.00) [{info1}]')
    else:
        print(f'RESULT_FAIL|Slalom Hedef 1 (2.80, 0.00, yaw=0.00) [{info1}]')
        ok_all = False

    # Hedef 2: Tüm arenayı geçip mavi kutu + sarı silindir arasından slalom (< 28 s)
    ok2, info2 = node.send_and_measure('Slalom Hedef 2', -2.60, 0.00, 3.14, max_wall_sec=28.0)
    if ok2:
        print(f'RESULT_PASS|Slalom Hedef 2 (-2.60, 0.00, yaw=3.14) [{info2}]')
    else:
        print(f'RESULT_FAIL|Slalom Hedef 2 (-2.60, 0.00, yaw=3.14) [{info2}]')
        ok_all = False

    # Dinamik (haritasız) sürpriz engel spawn + Hedef 3 (< 25 s)
    ok_sp, info_sp = node.spawn_surprise_box(-0.20, 0.65, 0.40)
    if ok_sp:
        print(f'RESULT_PASS|dynamic_surprise_box spawn edildi ({info_sp})')
        ok3, info3 = node.send_and_measure('Sürpriz Engel Hedef 3', 1.80, 1.50, 0.00, max_wall_sec=25.0)
        if ok3:
            print(f'RESULT_PASS|Sürpriz Engel Hedef 3 (1.80, 1.50, yaw=0.00) [{info3}]')
        else:
            print(f'RESULT_FAIL|Sürpriz Engel Hedef 3 (1.80, 1.50, yaw=0.00) [{info3}]')
            ok_all = False
    else:
        print(f'RESULT_FAIL|dynamic_surprise_box spawn başarısız ({info_sp})')
        ok_all = False

    # Hedef 4 sırasında /e_stop=true kesme testi (açık alt-orta hedefe giderken)
    ok_es, info_es = node.test_estop_interrupt(0.00, -2.00, -1.57)
    if ok_es:
        print(f'RESULT_PASS|Nav2 hareketi sırasında /e_stop=true anında durdurdu ({info_es})')
    else:
        print(f'RESULT_FAIL|Nav2 /e_stop kesme testi başarısız ({info_es})')
        ok_all = False
finally:
    node.destroy_node()
    rclpy.shutdown()

sys.exit(0 if ok_all else 1)
PYEOF
PY_RC=$?
if [[ "${PY_RC}" -eq 0 ]]; then
  record_pass "AMCL + 2x Slalom (<20s, <28s) + Sürpriz Engel (<25s) + aktif /e_stop (≤0.12m, drift≤0.02m)"
else
  record_fail "AMCL + Slalom + Sürpriz Engel + /e_stop testi başarısız (rc=${PY_RC})"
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
