#!/usr/bin/env bash
# Amaç: Faz 1b Nav2 + AMCL + EKF + twist_mux uçtan uca doğrulama script'i
#       (lifecycle aktivasyonu, /odometry/filtered, map->odom->base_footprint TF,
#       /cmd_vel izolasyonu, /initialpose, 2x NavigateToPose hedef ulaşımı,
#       hareket halindeyken /e_stop=true kesme testi).
# Sahibi: qa-bringup-engineer
# Kontrat: docs/INTERFACES.md §3, §4, §5, §7, §8; docs/PHASE1B_PLAN.md Kart 2

set -u

# --- Yapılandırma ve izolasyon ---
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}"
export GZ_PARTITION="${GZ_PARTITION:-qa}"
SIM_LOG="/tmp/nav_smoke_sim_${ROS_DOMAIN_ID}.log"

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
source "${WS_DIR}/install/setup.bash"
set -u

echo "============================================================"
echo "TEKNOFEST Forklift Faz 1b Nav2 Smoke Test"
echo "WS: ${WS_DIR} | ROS_DOMAIN_ID=${ROS_DOMAIN_ID} | GZ_PARTITION=${GZ_PARTITION}"
echo "============================================================"

# 1. Geçersiz nav_mode kontrolü (hızlı birim kontrolü)
echo ""
echo "=== 1. Geçersiz nav_mode hata kontrolü ==="
INVALID_OUT="$(timeout 10 ros2 launch robot_bringup sim.launch.py nav_mode:=invalid_mode rviz:=false headless:=true 2>&1 || true)"
if echo "${INVALID_OUT}" | grep -q "Geçersiz nav_mode"; then
  record_pass "Geçersiz nav_mode anlamlı hata üretti"
else
  echo "${INVALID_OUT}" | tail -n 15
  record_fail "Geçersiz nav_mode beklenen hatayı üretmedi"
fi

# 2. Headless simülasyon + EKF + Nav2 başlatma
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

# En fazla 60 sn boyunca tüm kontrolcü ve Nav2 düğümlerinin active olmasını bekle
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

# 3. Kontrolcüler ve tüm Nav2 lifecycle durumları
echo ""
echo "=== 3. Kontrolcüler ve Nav2 lifecycle düğümleri ==="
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
  record_pass "Tüm ${#NAV2_NODES[@]} Nav2 lifecycle düğümü active [3]"
else
  record_fail "Aktif olmayan Nav2 düğümleri: ${INACTIVE_NAV[*]}"
fi

# 4. /odometry/filtered akışı
echo ""
echo "=== 4. /odometry/filtered topic akışı ==="
ODOM_FILT_OUT="$(timeout 8 ros2 topic hz /odometry/filtered 2>&1 || true)"
ODOM_FILT_RATE="$(echo "${ODOM_FILT_OUT}" | grep -m1 "average rate:" | awk '{print $3}' || true)"
if [[ -n "${ODOM_FILT_RATE}" ]]; then
  echo "  /odometry/filtered: ${ODOM_FILT_RATE} Hz"
  if python3 -c "import sys; sys.exit(0 if float('${ODOM_FILT_RATE}') >= 10.0 else 1)"; then
    record_pass "/odometry/filtered akıyor (${ODOM_FILT_RATE} Hz)"
  else
    record_fail "/odometry/filtered düşük hızda (${ODOM_FILT_RATE} Hz)"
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

# 6. /cmd_vel izolasyonu (yalnızca twist_mux -> /cmd_vel, collision_monitor -> /cmd_vel/nav)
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

# 7. /initialpose (0, 0, 0) + 2x NavigateToPose hedef ulaşımı + /e_stop kesme testi
echo ""
echo "=== 7. AMCL /initialpose, 2x NavigateToPose ve /e_stop kesme testi ==="
python3 - <<'PYEOF'
import math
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
from std_msgs.msg import Bool


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class NavSmokeClient(Node):
    def __init__(self):
        super().__init__(
            'nav_smoke_client',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
        )
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.estop_pub = self.create_publisher(Bool, '/e_stop', 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.odom_xy = None
        self.amcl_xy = None
        self.create_subscription(Odometry, '/odometry/filtered', self._odom_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl_cb, 10)

    def _odom_cb(self, msg: Odometry):
        self.odom_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _amcl_cb(self, msg: PoseWithCovarianceStamped):
        self.amcl_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def spin_for(self, wall_sec: float):
        end = time.monotonic() + wall_sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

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
        # AMCL için makul başlangıç belirsizliği (x, y: 0.05 m^2, yaw: 0.05 rad^2)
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

    def send_and_wait(self, x: float, y: float, yaw: float, timeout_sec: float = 60.0):
        goal = self.make_goal(x, y, yaw)
        send_future = self.nav_client.send_goal_async(goal)
        end = time.monotonic() + 10.0
        while not send_future.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not send_future.done():
            return False, 'GOAL_SEND_TIMEOUT'
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            return False, 'GOAL_REJECTED'
        result_future = goal_handle.get_result_async()
        end = time.monotonic() + timeout_sec
        while not result_future.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not result_future.done():
            goal_handle.cancel_goal_async()
            self.spin_for(1.0)
            return False, 'RESULT_TIMEOUT'
        status = result_future.result().status
        return status == GoalStatus.STATUS_SUCCEEDED, f'status={status}'

    def test_estop_interrupt(self, x: float, y: float, yaw: float):
        start_xy = self.odom_xy
        if start_xy is None:
            return False, 'NO_ODOM'
        goal = self.make_goal(x, y, yaw)
        send_future = self.nav_client.send_goal_async(goal)
        end = time.monotonic() + 10.0
        while not send_future.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not send_future.done() or not send_future.result().accepted:
            return False, 'GOAL3_NOT_ACCEPTED'
        goal_handle = send_future.result()

        # Robotun gerçekten hareket ettiğini doğrula (en az 0.10 m yer değiştirme veya 6 s)
        moved = 0.0
        move_deadline = time.monotonic() + 8.0
        while time.monotonic() < move_deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.odom_xy is not None:
                moved = math.hypot(self.odom_xy[0] - start_xy[0], self.odom_xy[1] - start_xy[1])
                if moved >= 0.15:
                    break
        print(f"  [E-STOP] Hareket tespit edildi: {moved:.3f} m -> /e_stop=true yayınlanıyor...")
        if moved < 0.05:
            goal_handle.cancel_goal_async()
            self.spin_for(1.0)
            return False, f'ROBOT_DID_NOT_MOVE (moved={moved:.3f} m)'

        # /e_stop=true kilidini aktif tut ve frenleme sonrası konumun donduğunu doğrula
        estop_msg = Bool(data=True)
        stop_end = time.monotonic() + 1.0
        while time.monotonic() < stop_end:
            self.estop_pub.publish(estop_msg)
            rclpy.spin_once(self, timeout_sec=0.05)

        pos_a = self.odom_xy
        hold_end = time.monotonic() + 2.5
        while time.monotonic() < hold_end:
            self.estop_pub.publish(estop_msg)
            rclpy.spin_once(self, timeout_sec=0.05)
        pos_b = self.odom_xy

        drift = math.hypot(pos_b[0] - pos_a[0], pos_b[1] - pos_a[1])
        print(f"  [E-STOP] Frenleme sonrası 2.5 s kayma: {drift:.4f} m (pos_a={pos_a}, pos_b={pos_b})")

        # Temizlik: hedefi iptal et ve e_stop kilidini kaldır
        goal_handle.cancel_goal_async()
        release_end = time.monotonic() + 0.5
        while time.monotonic() < release_end:
            self.estop_pub.publish(Bool(data=False))
            rclpy.spin_once(self, timeout_sec=0.05)

        return drift <= 0.05, f'drift={drift:.4f} m'


rclpy.init()
node = NavSmokeClient()
ok_all = True
try:
    if not node.nav_client.wait_for_server(timeout_sec=15.0):
        print('RESULT_FAIL|navigate_to_pose action sunucusu bulunamadı')
        sys.exit(2)

    # /odometry/filtered gelene kadar kısa bekleme
    node.spin_for(2.0)
    node.publish_initial_pose(0.0, 0.0, 0.0)
    node.spin_for(1.5)
    print(f'RESULT_INFO|initialpose set (0,0,0), amcl={node.amcl_xy}, odom={node.odom_xy}')

    targets = [
        (1.20, 0.00, 0.00),
        (0.50, 1.50, 1.57),
    ]
    for idx, (gx, gy, gyaw) in enumerate(targets, start=1):
        ok, info = node.send_and_wait(gx, gy, gyaw, timeout_sec=60.0)
        print(f'  Hedef {idx} ({gx:.2f}, {gy:.2f}, yaw={gyaw:.2f}): ok={ok} {info} amcl={node.amcl_xy} odom={node.odom_xy}')
        if ok:
            print(f'RESULT_PASS|Hedef {idx} ({gx:.2f}, {gy:.2f}, yaw={gyaw:.2f}) SUCCEEDED')
        else:
            print(f'RESULT_FAIL|Hedef {idx} ({gx:.2f}, {gy:.2f}, yaw={gyaw:.2f}) başarısız ({info})')
            ok_all = False

    ok_es, info_es = node.test_estop_interrupt(-1.00, 0.50, 3.14)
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
  record_pass "AMCL + 2x NavigateToPose + /e_stop kesme testi"
else
  record_fail "AMCL + 2x NavigateToPose + /e_stop kesme testi (rc=${PY_RC})"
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
