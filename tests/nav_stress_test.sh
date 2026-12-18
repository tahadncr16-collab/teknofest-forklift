#!/usr/bin/env bash
# Amaç: Faz 1b Hassasiyet Kalibrasyonu ve Stres Testi (5/5 Kabul Kriteri).
#       - sim.launch.py nav_mode:=nav (test_arena.sdf) açılışı, 2x kontrolcü + 10/10 Nav2 lifecycle active
#       - /cmd_vel (twist_mux), /cmd_vel/nav (collision_monitor), /cmd_vel/e_stop (e_stop_guard) izolasyonu
#       - Tüm tur boyunca Gazebo GT (/world/test_arena/dynamic_pose/info) vs /amcl_pose,
#         TF (map -> base_footprint) ve EKF (/odometry/filtered) sapmasının sürekli (~5 Hz) örneklenmesi
#       - K1 & K2: Ardışık 5 hedef (SUCCEEDED; hem AMCL hem GT için err_xy <= 0.05 m, err_yaw <= 0.08 rad)
#       - K3: Haritasız geçici kutu (0.5x0.5x0.8 m @ 1.05,-0.30,0.40) -> hedefe çarpışmasız (min_scan > 0.35 m)
#       - K4: Seyirde /e_stop=true (duruş doğrula + 2.0 s bekle) -> /e_stop=false -> 1.2 s /cmd_vel/teleop
#             müdahalesi -> sistem kilitlenmeden aynı hedefe SUCCEEDED ulaşımı
#       - K5: Tüm tur boyunca max(/amcl_pose - GT) <= 0.10 m
# Sahibi: qa-bringup-engineer
# Kontrat: docs/INTERFACES.md §3, §4, §5, §6, §7, §8; docs/DECISIONS.md D-011; AGENTS.md §3, §5, §6

set -u

# --- Yapılandırma ve izolasyon ---
# Kritik: Kullanıcının ROS_DOMAIN_ID=0 simülasyonuna asla dokunma!
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}"
export GZ_PARTITION="${GZ_PARTITION:-qa}"
SIM_LOG="/tmp/nav_stress_sim_${ROS_DOMAIN_ID}.log"
SPAWN_LOG="/tmp/nav_stress_spawn_${ROS_DOMAIN_ID}.log"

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
echo "TEKNOFEST Forklift Faz 1b Stres & Hassasiyet Testi (5/5)"
echo "WS: ${WS_DIR} | ROS_DOMAIN_ID=${ROS_DOMAIN_ID} | GZ_PARTITION=${GZ_PARTITION}"
echo "============================================================"

# 1. Headless simülasyon + EKF + Nav2 (RPP) başlatma
echo ""
echo "=== 1. Headless simülasyon (nav_mode:=nav, test_arena.sdf) başlatılıyor ==="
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

# 2. Kontrolcüler ve 10/10 Nav2 lifecycle durumu
echo ""
echo "=== 2. Kontrolcüler ve 10/10 Nav2 lifecycle düğümleri ==="
CTRL_OUT="$(timeout 10 ros2 control list_controllers 2>&1 || true)"
echo "${CTRL_OUT}"
if echo "${CTRL_OUT}" | grep -q "joint_state_broadcaster.*active" && \
   echo "${CTRL_OUT}" | grep -q "diff_drive_controller.*active"; then
  record_pass "joint_state_broadcaster ve diff_drive_controller active"
else
  record_fail "Kontrolcüler active değil"
fi

INACTIVE_NAV=()
for n in "${NAV2_NODES[@]}"; do
  STATE="$(timeout 5 ros2 lifecycle get "/${n}" 2>/dev/null || echo "UNKNOWN")"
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

# 3. /cmd_vel izolasyon kontrolü
echo ""
echo "=== 3. /cmd_vel izolasyonu kontrolü ==="
check_single_pub() {
  local topic="$1"
  local expected_node="$2"
  local info
  info="$(timeout 6 ros2 topic info "${topic}" -v 2>&1 || true)"
  echo "${info}"
  if echo "${info}" | grep -q "Type: geometry_msgs/msg/TwistStamped" && \
     echo "${info}" | grep -q "Publisher count: 1" && \
     echo "${info}" | grep -q "Node name: ${expected_node}"; then
    record_pass "${topic} yalnızca 1 yayıncıya (${expected_node}, TwistStamped) sahip"
  else
    record_fail "${topic} izolasyon kuralı ihlal edildi (beklenen: ${expected_node})"
  fi
}

check_single_pub "/cmd_vel" "twist_mux"
check_single_pub "/cmd_vel/nav" "collision_monitor"
check_single_pub "/cmd_vel/e_stop" "e_stop_guard"

# 4. 5/5 Stres ve Hassasiyet Testi (Python + gz.transport13 GT)
echo ""
echo "=== 4. Stres Testi (K1–K5): 5 Hedef + Sürpriz Engel + E-stop/Teleop + Sürekli GT İzleme ==="
SPAWN_LOG="${SPAWN_LOG}" python3 - <<'PYEOF'
# Amaç: Gazebo GT pose'u gz.transport13 üzerinden dinlerken ardışık 5 hedef, haritasız kutu
#       engeli ve seyirde E-stop + teleop kesintisini yürütüp K1–K5 kriterlerini doğrulamak.
import math
import os
import subprocess
import sys
import threading
import time

import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


# --- Kabul eşikleri (pano #31 / Faz 1b stres testi) ---
XY_TOL = 0.05          # K2: Hedef konum hatası üst sınırı (m), hem AMCL hem GT
YAW_TOL = 0.08         # K2: Hedef açı hatası üst sınırı (rad), hem AMCL hem GT
MIN_SCAN_TOL = 0.35    # K3: Sürpriz engel etrafında minimum LiDAR mesafesi (m)
MAX_AMCL_GT_TOL = 0.10 # K5: Tüm tur boyunca maksimum |AMCL - GT| xy sapması (m)
STOP_DIST_TOL = 0.15   # K4: /e_stop=true sonrası maksimum duruş mesafesi (m)
HOLD_DRIFT_TOL = 0.02  # K4: 2 s /e_stop tutma sırasında maksimum kayma (m)
SAMPLE_PERIOD = 0.20   # ~5 Hz sürekli sapma örnekleme periyodu (s)

# Haritada bulunmayan geçici sürpriz engel SDF tanımı (0.5 x 0.5 x 0.8 m).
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

# Ardışık 5 stres hedefi (x, y, yaw, wall_limit_s, açıklama)
STRESS_GOALS = [
    ('H1', 2.80, 0.00, 0.00, 30.0, 'ön slalom'),
    ('H2', 3.15, 2.85, 1.57, 30.0, 'duvar dibi + dar dönüş'),
    ('H3', -2.85, -0.50, 3.14, 40.0, 'çapraz geçiş'),
    ('H4', 2.90, -2.90, -1.57, 40.0, 'duvar dibi + dar dönüş'),
    ('H5', 0.00, 0.00, 0.00, 35.0, 'başlangıca dönüş'),
]


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_diff(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


class GzGroundTruth:
    """Gazebo Harmonic dynamic_pose/info üzerinden forklift_bot gerçek pozunu okur."""

    def __init__(self, world_name: str = 'test_arena', model_name: str = 'forklift_bot'):
        self._model_name = model_name
        self._lock = threading.Lock()
        self._pose = None  # (x, y, yaw, monotonic_ts)
        self._node = GzNode()
        self._topic = f'/world/{world_name}/dynamic_pose/info'
        ok = self._node.subscribe(Pose_V, self._topic, self._cb)
        if not ok:
            raise RuntimeError(f'Gazebo topic aboneliği başarısız: {self._topic}')

    def _cb(self, msg: Pose_V):
        for p in msg.pose:
            if p.name == self._model_name:
                yaw = quat_to_yaw(p.orientation)
                with self._lock:
                    self._pose = (p.position.x, p.position.y, yaw, time.monotonic())
                return

    def get(self):
        with self._lock:
            return None if self._pose is None else self._pose[:3]

    def get_with_ts(self):
        with self._lock:
            return self._pose


class NavStressClient(Node):
    def __init__(self, gt: GzGroundTruth):
        super().__init__(
            'nav_stress_qa_client',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
        )
        self.gt = gt
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.estop_pub = self.create_publisher(Bool, '/e_stop', 10)
        self.teleop_pub = self.create_publisher(TwistStamped, '/cmd_vel/teleop', 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.odom_pose = None
        self.amcl_pose = None
        self.min_scan_window = float('inf')
        self._track_scan = False
        self.recoveries = 0

        # Sürekli örnekleme (~5 Hz) kayıtları
        self._sampling_enabled = False
        self._next_sample_t = 0.0
        self.sample_start_t = None
        self.sample_end_t = None
        self.amcl_gt_xy = []
        self.amcl_gt_yaw = []
        self.tf_gt_xy = []
        self.tf_gt_yaw = []
        self.ekf_gt_xy = []
        self.ekf_gt_yaw = []

        self.create_subscription(Odometry, '/odometry/filtered', self._odom_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl_cb, 10)
        scan_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, scan_qos)

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        self.odom_pose = (p.x, p.y, quat_to_yaw(msg.pose.pose.orientation))

    def _amcl_cb(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose.position
        self.amcl_pose = (p.x, p.y, quat_to_yaw(msg.pose.pose.orientation))

    def _scan_cb(self, msg: LaserScan):
        if not self._track_scan:
            return
        # 0.12 m altındaki gövde içi/sensör gürültüsü yansımalarını hariç tut
        valid = [r for r in msg.ranges if math.isfinite(r) and r >= max(0.12, msg.range_min)]
        if valid:
            self.min_scan_window = min(self.min_scan_window, min(valid))

    def _feedback_cb(self, feedback_msg):
        self.recoveries = max(self.recoveries, feedback_msg.feedback.number_of_recoveries)

    def get_tf_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
            tr = tf.transform.translation
            rot = tf.transform.rotation
            return (tr.x, tr.y, quat_to_yaw(rot))
        except Exception:
            return None

    def start_sampling(self):
        self._sampling_enabled = True
        now = time.monotonic()
        self.sample_start_t = now
        self._next_sample_t = now

    def stop_sampling(self):
        self._sampling_enabled = False
        self.sample_end_t = time.monotonic()

    def _maybe_sample(self):
        if not self._sampling_enabled:
            return
        now = time.monotonic()
        if now < self._next_sample_t:
            return
        # Birikmeyi önlemek için ileri sar (sürekli ~5 Hz ritmini koru)
        self._next_sample_t = now + SAMPLE_PERIOD
        gt = self.gt.get()
        if gt is None:
            return
        if self.amcl_pose is not None:
            self.amcl_gt_xy.append(math.hypot(self.amcl_pose[0] - gt[0], self.amcl_pose[1] - gt[1]))
            self.amcl_gt_yaw.append(abs(angle_diff(self.amcl_pose[2], gt[2])))
        tfp = self.get_tf_pose()
        if tfp is not None:
            self.tf_gt_xy.append(math.hypot(tfp[0] - gt[0], tfp[1] - gt[1]))
            self.tf_gt_yaw.append(abs(angle_diff(tfp[2], gt[2])))
        if self.odom_pose is not None:
            self.ekf_gt_xy.append(math.hypot(self.odom_pose[0] - gt[0], self.odom_pose[1] - gt[1]))
            self.ekf_gt_yaw.append(abs(angle_diff(self.odom_pose[2], gt[2])))

    def spin_step(self, timeout_sec: float = 0.05):
        rclpy.spin_once(self, timeout_sec=timeout_sec)
        self._maybe_sample()

    def spin_for(self, wall_sec: float):
        end = time.monotonic() + wall_sec
        while time.monotonic() < end:
            self.spin_step(0.04)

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
        # AMCL başlangıç kovaryansı: x, y = 0.05 m^2, yaw = 0.05 rad^2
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

    def _measure_pose_errors(self, x: float, y: float, yaw: float):
        amcl = self.amcl_pose
        tfp = self.get_tf_pose()
        gt = self.gt.get()

        def err(p):
            if p is None:
                return (float('nan'), float('nan'))
            return (math.hypot(p[0] - x, p[1] - y), abs(angle_diff(p[2], yaw)))

        amcl_e = err(amcl)
        tf_e = err(tfp)
        gt_e = err(gt)
        amcl_gt = (
            math.hypot(amcl[0] - gt[0], amcl[1] - gt[1])
            if (amcl is not None and gt is not None)
            else float('nan')
        )
        return amcl_e, tf_e, gt_e, amcl_gt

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
            self.spin_step(0.04)
        if not send_future.done():
            self._track_scan = False
            return {'label': label, 'status': 'SEND_TIMEOUT', 'ok': False}
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            self._track_scan = False
            return {'label': label, 'status': 'REJECTED', 'ok': False}

        result_future = goal_handle.get_result_async()
        deadline = t0_wall + max_wall_sec
        while not result_future.done() and time.monotonic() < deadline:
            self.spin_step(0.04)

        t1_wall = time.monotonic()
        t1_sim = self.get_clock().now().nanoseconds * 1e-9
        self._track_scan = False

        if not result_future.done():
            goal_handle.cancel_goal_async()
            self.spin_for(1.0)
            return {
                'label': label,
                'status': 'TIMEOUT',
                'wall': t1_wall - t0_wall,
                'sim': t1_sim - t0_sim,
                'rec': self.recoveries,
                'min_scan': self.min_scan_window,
                'ok': False,
            }

        status = result_future.result().status
        # Duruş sonrası son AMCL / TF / GT paketlerinin oturması için kısa bekleme
        self.spin_for(0.6)
        amcl_e, tf_e, gt_e, amcl_gt = self._measure_pose_errors(x, y, yaw)
        status_str = 'SUCCEEDED' if status == GoalStatus.STATUS_SUCCEEDED else f'STATUS_{status}'
        wall_dt = t1_wall - t0_wall
        sim_dt = t1_sim - t0_sim
        rtf = (sim_dt / wall_dt) if wall_dt > 0 else 0.0
        print(
            f'  [{label}] {status_str} | wall={wall_dt:.2f}s (RTF={rtf:.2f}) | rec={self.recoveries} | '
            f'min_scan={self.min_scan_window:.3f}m | '
            f'AMCL=({amcl_e[0]:.3f}m, {amcl_e[1]:.3f}rad) | '
            f'TF=({tf_e[0]:.3f}m, {tf_e[1]:.3f}rad) | '
            f'GT=({gt_e[0]:.3f}m, {gt_e[1]:.3f}rad) | '
            f'AMCL-GT={amcl_gt:.3f}m'
        )
        return {
            'label': label,
            'target': (x, y, yaw),
            'status': status_str,
            'wall': wall_dt,
            'sim': sim_dt,
            'rtf': rtf,
            'rec': self.recoveries,
            'min_scan': self.min_scan_window,
            'amcl_e': amcl_e,
            'tf_e': tf_e,
            'gt_e': gt_e,
            'amcl_gt': amcl_gt,
            'ok': status == GoalStatus.STATUS_SUCCEEDED,
        }

    def spawn_surprise_box(self, x: float, y: float, z: float):
        spawn_log = os.environ.get('SPAWN_LOG', '/tmp/nav_stress_spawn.log')
        cmd = [
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-world', 'test_arena',
            '-name', 'dynamic_surprise_box',
            '-x', str(x), '-y', str(y), '-z', str(z),
            '-string', SURPRISE_BOX_SDF,
        ]
        # Spawn sırasında da ROS callback + ~5 Hz örneklemenin akması için Popen kullan
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        deadline = time.monotonic() + 20.0
        while proc.poll() is None and time.monotonic() < deadline:
            self.spin_step(0.05)
        if proc.poll() is None:
            proc.kill()
            return False, 'SPAWN_TIMEOUT'
        out, err = proc.communicate()
        with open(spawn_log, 'w', encoding='utf-8') as f:
            f.write((out or '') + '\n' + (err or ''))
        if proc.returncode != 0:
            return False, f'rc={proc.returncode}, stderr={(err or "").strip()[:200]}'
        # Engelin LiDAR ve local costmap'e işlenmesi için 2 s bekle
        self.spin_for(2.0)
        return True, f'spawned at ({x}, {y}, {z})'

    def test_estop_and_teleop_interrupt(self, x: float, y: float, yaw: float, max_wall_sec: float = 40.0):
        """Seyirde /e_stop=true (duruş + 2 s bekle) -> /e_stop=false -> 1.2 s teleop -> aynı hedef."""
        start_gt = self.gt.get()
        if start_gt is None:
            return {'label': 'K4_estop_teleop', 'ok': False, 'status': 'NO_GT'}

        self.min_scan_window = float('inf')
        self.recoveries = 0
        self._track_scan = True

        t0_wall = time.monotonic()
        goal = self.make_goal(x, y, yaw)
        send_future = self.nav_client.send_goal_async(goal, feedback_callback=self._feedback_cb)
        end_send = time.monotonic() + 10.0
        while not send_future.done() and time.monotonic() < end_send:
            self.spin_step(0.04)
        if not send_future.done() or not send_future.result().accepted:
            self._track_scan = False
            return {'label': 'K4_estop_teleop', 'ok': False, 'status': 'GOAL_NOT_ACCEPTED'}
        goal_handle = send_future.result()
        result_future = goal_handle.get_result_async()

        # 1) Robotun seyir halinde olduğunu doğrula (>= 0.30 m yer değiştirme)
        moved = 0.0
        move_deadline = time.monotonic() + 12.0
        while time.monotonic() < move_deadline and not result_future.done():
            self.spin_step(0.02)
            cur = self.gt.get()
            if cur is not None:
                moved = math.hypot(cur[0] - start_gt[0], cur[1] - start_gt[1])
                if moved >= 0.30:
                    break
        print(f'  [K4] Seyir tespit edildi: moved={moved:.3f} m -> /e_stop=true uygulanıyor...')
        if moved < 0.15:
            goal_handle.cancel_goal_async()
            self.spin_for(0.5)
            self._track_scan = False
            return {'label': 'K4_estop_teleop', 'ok': False, 'status': f'LOW_MOTION({moved:.3f}m)'}

        # 2) /e_stop=true gönder, duruşu doğrula (0.7 s), ardından 2.0 s kilitte tut
        pos_trigger = self.gt.get()
        estop_true = Bool(data=True)
        stop_end = time.monotonic() + 0.7
        while time.monotonic() < stop_end:
            self.estop_pub.publish(estop_true)
            self.spin_step(0.05)
        pos_stopped = self.gt.get()
        stop_dist = math.hypot(pos_stopped[0] - pos_trigger[0], pos_stopped[1] - pos_trigger[1])

        hold_end = time.monotonic() + 2.0
        while time.monotonic() < hold_end:
            self.estop_pub.publish(estop_true)
            self.spin_step(0.05)
        pos_held = self.gt.get()
        hold_drift = math.hypot(pos_held[0] - pos_stopped[0], pos_held[1] - pos_stopped[1])
        print(f'  [K4] /e_stop duruşu: stop_dist={stop_dist:.4f} m | 2.0 s hold_drift={hold_drift:.4f} m')

        # 3) /e_stop=false bırak (e_stop_guard yayını hemen keser)
        estop_false = Bool(data=False)
        rel_end = time.monotonic() + 0.3
        while time.monotonic() < rel_end:
            self.estop_pub.publish(estop_false)
            self.spin_step(0.05)

        # 4) 1.2 s /cmd_vel/teleop müdahalesi (öncelik 100 > nav öncelik 10)
        # Güvenli sağ koridorda hafif ileri + sola dönüş vererek gerçek müdahaleyi doğrula
        pos_pre_teleop = self.gt.get()
        teleop_msg = TwistStamped()
        teleop_msg.header.frame_id = 'base_footprint'
        teleop_msg.twist.linear.x = 0.15
        teleop_msg.twist.angular.z = 0.35
        teleop_end = time.monotonic() + 1.2
        while time.monotonic() < teleop_end:
            teleop_msg.header.stamp = self.get_clock().now().to_msg()
            self.teleop_pub.publish(teleop_msg)
            self.spin_step(0.05)
        pos_post_teleop = self.gt.get()
        teleop_dist = math.hypot(pos_post_teleop[0] - pos_pre_teleop[0], pos_post_teleop[1] - pos_pre_teleop[1])
        teleop_dyaw = abs(angle_diff(pos_post_teleop[2], pos_pre_teleop[2]))
        print(f'  [K4] Teleop (1.2 s) etkisi: dist={teleop_dist:.3f} m, |dyaw|={teleop_dyaw:.3f} rad -> bırakıldı')

        # 5) Aynı hedefin kilitlenmeden SUCCEEDED olmasını bekle
        deadline = t0_wall + max_wall_sec
        while not result_future.done() and time.monotonic() < deadline:
            self.spin_step(0.04)
        self._track_scan = False
        wall_dt = time.monotonic() - t0_wall

        if not result_future.done():
            goal_handle.cancel_goal_async()
            self.spin_for(0.5)
            return {
                'label': 'K4_estop_teleop',
                'status': 'TIMEOUT',
                'wall': wall_dt,
                'rec': self.recoveries,
                'min_scan': self.min_scan_window,
                'stop_dist': stop_dist,
                'hold_drift': hold_drift,
                'teleop_dist': teleop_dist,
                'teleop_dyaw': teleop_dyaw,
                'ok': False,
            }

        status = result_future.result().status
        self.spin_for(0.6)
        amcl_e, tf_e, gt_e, amcl_gt = self._measure_pose_errors(x, y, yaw)
        status_str = 'SUCCEEDED' if status == GoalStatus.STATUS_SUCCEEDED else f'STATUS_{status}'
        teleop_effective = (teleop_dist >= 0.05) or (teleop_dyaw >= 0.10)
        ok = (
            status == GoalStatus.STATUS_SUCCEEDED
            and stop_dist <= STOP_DIST_TOL
            and hold_drift <= HOLD_DRIFT_TOL
            and teleop_effective
        )
        print(
            f'  [K4] {status_str} | wall={wall_dt:.2f}s | rec={self.recoveries} | '
            f'min_scan={self.min_scan_window:.3f}m | '
            f'AMCL=({amcl_e[0]:.3f}m, {amcl_e[1]:.3f}rad) | '
            f'GT=({gt_e[0]:.3f}m, {gt_e[1]:.3f}rad) | AMCL-GT={amcl_gt:.3f}m'
        )
        return {
            'label': 'K4_estop_teleop',
            'status': status_str,
            'wall': wall_dt,
            'rec': self.recoveries,
            'min_scan': self.min_scan_window,
            'amcl_e': amcl_e,
            'tf_e': tf_e,
            'gt_e': gt_e,
            'amcl_gt': amcl_gt,
            'stop_dist': stop_dist,
            'hold_drift': hold_drift,
            'teleop_dist': teleop_dist,
            'teleop_dyaw': teleop_dyaw,
            'teleop_effective': teleop_effective,
            'ok': ok,
        }


def stats(vals):
    if not vals:
        return float('nan'), float('nan')
    return max(vals), sum(vals) / len(vals)


gt = GzGroundTruth('test_arena', 'forklift_bot')
rclpy.init()
node = NavStressClient(gt)
all_ok = True
try:
    if not node.nav_client.wait_for_server(timeout_sec=15.0):
        print('RESULT_FAIL|navigate_to_pose action sunucusu bulunamadı')
        sys.exit(2)

    # Gazebo GT ve EKF/AMCL verilerinin gelmesini bekle
    wait_end = time.monotonic() + 10.0
    while time.monotonic() < wait_end:
        node.spin_step(0.05)
        if gt.get() is not None and node.odom_pose is not None:
            break
    if gt.get() is None:
        print('RESULT_FAIL|Gazebo GT (/world/test_arena/dynamic_pose/info) verisi alınamadı')
        sys.exit(3)

    print(f'GT ilk poz: {tuple(round(v, 3) for v in gt.get())}')
    node.publish_initial_pose(0.0, 0.0, 0.0)
    node.spin_for(1.5)
    print(f'AMCL initialpose (0,0,0) sonrası: amcl={tuple(round(v, 3) for v in node.amcl_pose) if node.amcl_pose else None}')

    # Tüm stres turu boyunca sürekli ~5 Hz örnekleme başlat
    node.start_sampling()

    # --- Kriter 1 & 2: Ardışık 5 hedef ---
    print('\n--- K1 & K2: Ardışık 5 Hedef ---')
    goal_results = []
    for label, x, y, yaw, limit_s, desc in STRESS_GOALS:
        print(f'-> {label} ({x:.2f}, {y:.2f}, yaw={yaw:.2f}) [{desc}]')
        res = node.send_and_measure(label, x, y, yaw, limit_s)
        goal_results.append(res)

    k1_ok = all(r['ok'] for r in goal_results)
    k2_failures = []
    for r in goal_results:
        if not r['ok']:
            k2_failures.append(f"{r['label']}:{r['status']}")
            continue
        ax, ayaw = r['amcl_e']
        gx, gyaw = r['gt_e']
        if not (ax <= XY_TOL and ayaw <= YAW_TOL and gx <= XY_TOL and gyaw <= YAW_TOL):
            k2_failures.append(
                f"{r['label']}(AMCL={ax:.3f}/{ayaw:.3f}, GT={gx:.3f}/{gyaw:.3f})"
            )
    k2_ok = len(k2_failures) == 0

    # --- Kriter 3: Haritasız geçici engel (dynamic_surprise_box) ---
    print('\n--- K3: Haritasız Geçici Engel (0.5x0.5x0.8 m @ 1.05, -0.30, 0.40) ---')
    ok_sp, info_sp = node.spawn_surprise_box(1.05, -0.30, 0.40)
    if ok_sp:
        print(f'  [K3] dynamic_surprise_box spawn edildi ({info_sp})')
        k3_res = node.send_and_measure('K3_box', 2.60, -0.30, 0.00, 35.0)
        k3_ok = k3_res['ok'] and (k3_res['min_scan'] > MIN_SCAN_TOL)
    else:
        print(f'  [K3] Spawn hatası: {info_sp}')
        k3_res = {'label': 'K3_box', 'status': f'SPAWN_FAIL:{info_sp}', 'min_scan': float('nan'), 'ok': False}
        k3_ok = False

    # --- Kriter 4: Seyirde /e_stop (2 s) + /cmd_vel/teleop (1.2 s) ---
    # K3 bitişi (2.60, -0.30) noktasından açık sağ koridor boyunca (2.80, 2.40, 1.57) hedefi
    print('\n--- K4: Seyirde /e_stop (2.0 s) + /cmd_vel/teleop (1.2 s) -> (2.80, 2.40, 1.57) ---')
    k4_res = node.test_estop_and_teleop_interrupt(2.80, 2.40, 1.57, max_wall_sec=40.0)
    k4_ok = k4_res['ok']

    node.stop_sampling()

    # --- Kriter 5: Sürekli AMCL vs GT sapması ---
    print('\n--- K5: Sürekli Sapma İstatistikleri (~5 Hz) ---')
    elapsed = (node.sample_end_t - node.sample_start_t) if (node.sample_end_t and node.sample_start_t) else 0.0
    n_amcl = len(node.amcl_gt_xy)
    rate_hz = (n_amcl / elapsed) if elapsed > 0 else 0.0
    amcl_max_xy, amcl_mean_xy = stats(node.amcl_gt_xy)
    amcl_max_yaw, amcl_mean_yaw = stats(node.amcl_gt_yaw)
    tf_max_xy, tf_mean_xy = stats(node.tf_gt_xy)
    tf_max_yaw, tf_mean_yaw = stats(node.tf_gt_yaw)
    ekf_max_xy, ekf_mean_xy = stats(node.ekf_gt_xy)
    ekf_max_yaw, ekf_mean_yaw = stats(node.ekf_gt_yaw)

    print(f'  Örnek sayısı: n_amcl={n_amcl}, süre={elapsed:.1f} s, ort_hız={rate_hz:.2f} Hz')
    print(f'  /amcl_pose vs GT      : max_xy={amcl_max_xy:.4f} m, mean_xy={amcl_mean_xy:.4f} m | max_yaw={amcl_max_yaw:.4f} rad, mean_yaw={amcl_mean_yaw:.4f} rad')
    print(f'  TF map->base_ft vs GT : max_xy={tf_max_xy:.4f} m, mean_xy={tf_mean_xy:.4f} m | max_yaw={tf_max_yaw:.4f} rad, mean_yaw={tf_mean_yaw:.4f} rad')
    print(f'  EKF odom vs GT        : max_xy={ekf_max_xy:.4f} m, mean_xy={ekf_mean_xy:.4f} m | max_yaw={ekf_max_yaw:.4f} rad, mean_yaw={ekf_mean_yaw:.4f} rad')
    k5_ok = (n_amcl >= 100) and math.isfinite(amcl_max_xy) and (amcl_max_xy <= MAX_AMCL_GT_TOL)

    # --- Özet tablo ---
    print('\n--- Özet Tablo ---')
    print('| Test | Durum | Süre | Rec | min_scan | AMCL Hata (xy, yaw) | TF Hata (xy, yaw) | GT Hata (xy, yaw) | AMCL-GT |')
    print('|---|---|---|---|---|---|---|---|---|')
    for r in goal_results + [k3_res, k4_res]:
        if 'amcl_e' in r:
            print(
                f"| {r['label']} | {r['status']} | {r['wall']:.2f} s | {r['rec']} | {r['min_scan']:.3f} m | "
                f"{r['amcl_e'][0]:.3f} m, {r['amcl_e'][1]:.3f} rad | "
                f"{r['tf_e'][0]:.3f} m, {r['tf_e'][1]:.3f} rad | "
                f"{r['gt_e'][0]:.3f} m, {r['gt_e'][1]:.3f} rad | {r['amcl_gt']:.3f} m |"
            )
        else:
            print(f"| {r['label']} | {r['status']} | {r.get('wall', 0):.2f} s | {r.get('rec', '-')} | {r.get('min_scan', float('nan')):.3f} m | — | — | — | — |")

    # --- Kriter sonuçları (bash tarafının parse edebileceği özet satırları) ---
    print('')
    results = [
        ('K1 (5/5 ardışık hedef SUCCEEDED)', k1_ok, f"{sum(1 for r in goal_results if r['ok'])}/5 SUCCEEDED"),
        ('K2 (AMCL & GT xy<=0.05m, yaw<=0.08rad)', k2_ok, 'tümü sınır içinde' if k2_ok else ', '.join(k2_failures)),
        ('K3 (haritasız kutu, min_scan>0.35m)', k3_ok, f"status={k3_res['status']}, min_scan={k3_res['min_scan']:.3f}m"),
        (
            'K4 (/e_stop 2s + teleop 1.2s devam)',
            k4_ok,
            f"status={k4_res.get('status')}, stop={k4_res.get('stop_dist', float('nan')):.4f}m, "
            f"drift={k4_res.get('hold_drift', float('nan')):.4f}m, "
            f"teleop=({k4_res.get('teleop_dist', float('nan')):.3f}m, {k4_res.get('teleop_dyaw', float('nan')):.3f}rad)",
        ),
        ('K5 (sürekli max|AMCL-GT|<=0.10m)', k5_ok, f"n={n_amcl}, max={amcl_max_xy:.4f}m, mean={amcl_mean_xy:.4f}m"),
    ]
    for name, ok, detail in results:
        tag = 'CRIT_PASS' if ok else 'CRIT_FAIL'
        print(f'{tag}|{name} [{detail}]')
        if not ok:
            all_ok = False
finally:
    node.destroy_node()
    rclpy.shutdown()

sys.exit(0 if all_ok else 1)
PYEOF
PY_RC=$?
if [[ "${PY_RC}" -eq 0 ]]; then
  record_pass "Stres testi K1–K5 tüm kriterler (5/5) PASS"
else
  record_fail "Stres testi K1–K5 başarısız (rc=${PY_RC})"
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
