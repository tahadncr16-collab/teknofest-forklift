#!/usr/bin/env bash
# Amaç: Faz 2 hardening doğrulama script'i:
#       1) sim.launch.py eksik/geçersiz world SDF dosyasında düğüm açmadan Türkçe RuntimeError
#          ve mevcut SDF listesini döndürür.
#       2) /mission/cancel servisi canlı testi: görev başlat -> IDLE dışına çık -> /mission/cancel
#          çağır -> success=True, /mission/state == IDLE ve robotun durduğunu doğrula.
#       3) auto_start_mission:=true canlı testi: /amcl_pose QoS eşleşmesi + Nav2 hazır beklemesi
#          sayesinde yarış durumu/goal reddi olmadan temizce NAV_TO_PREDOCK'a geçiş, ardından
#          /mission/cancel ile temiz kapanış.
# Sahibi: qa-bringup-engineer
# Kontrat: docs/INTERFACES.md §4, §6, §7, §8; AGENTS.md §3, §5, §6

set -u

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}"
export GZ_PARTITION="${GZ_PARTITION:-qa}"

WORLD_ERR_LOG="/tmp/phase2_hard_world_${ROS_DOMAIN_ID}.log"
CANCEL_LOG="/tmp/phase2_hard_cancel_${ROS_DOMAIN_ID}.log"
AUTOSTART_LOG="/tmp/phase2_hard_autostart_${ROS_DOMAIN_ID}.log"

SIM_PGID=""
PASS_COUNT=0
FAIL_COUNT=0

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
    local rem
    rem="$(pgrep -g "${pgid}" 2>/dev/null | wc -l || true)"
    echo "  Temizlik PGID=${pgid}: kalan süreç=${rem}"
  fi
}

cleanup() {
  if [[ -n "${SIM_PGID}" ]]; then
    kill_pgid "${SIM_PGID}"
    SIM_PGID=""
  fi
}
trap cleanup EXIT INT TERM

cd "${WS_DIR}" || exit 1
set +u
source /opt/ros/jazzy/setup.bash
source "${WS_DIR}/install/setup.bash"
set -u

wait_for_nav2() {
  local pgid="$1"
  local log="$2"
  local i bt amcl
  for i in $(seq 1 15); do
    sleep 5
    if ! kill -0 "${pgid}" 2>/dev/null; then
      echo "HATA: Simülasyon erken kapandı. Log sonu:"
      tail -n 30 "${log}"
      return 1
    fi
    bt="$(timeout 5 ros2 lifecycle get /bt_navigator 2>/dev/null || true)"
    amcl="$(timeout 5 ros2 lifecycle get /amcl 2>/dev/null || true)"
    if echo "${bt}" | grep -q "active \[3\]" && echo "${amcl}" | grep -q "active \[3\]"; then
      echo "  Nav2 çekirdek düğümleri aktif (~$((i * 5)) sn)."
      return 0
    fi
  done
  return 1
}

echo "============================================================"
echo "TEKNOFEST Forklift Faz 2 Hardening Canlı Doğrulama Testi"
echo "WS: ${WS_DIR} | ROS_DOMAIN_ID=${ROS_DOMAIN_ID} | GZ_PARTITION=${GZ_PARTITION}"
echo "============================================================"

# 1. Geçersiz world SDF kontrolü
echo ""
echo "=== 1. sim.launch.py geçersiz world doğrulaması ==="
timeout 20 ros2 launch robot_bringup sim.launch.py \
  world:=yok_boyle_dunya.sdf headless:=true rviz:=false > "${WORLD_ERR_LOG}" 2>&1
WORLD_RC=$?
if [[ "${WORLD_RC}" -ne 0 ]] && \
   grep -q "Dünya dosyası bulunamadı" "${WORLD_ERR_LOG}" && \
   grep -q "warehouse_phase2.sdf" "${WORLD_ERR_LOG}" && \
   grep -q "test_arena.sdf" "${WORLD_ERR_LOG}"; then
  grep -m1 "Dünya dosyası bulunamadı" "${WORLD_ERR_LOG}"
  record_pass "Geçersiz world SDF için düğüm açmadan Türkçe RuntimeError + mevcut SDF listesi (rc=${WORLD_RC})"
else
  cat "${WORLD_ERR_LOG}"
  record_fail "Geçersiz world kontrolü beklenen hatayı üretmedi (rc=${WORLD_RC})"
fi

# 2. /mission/cancel canlı testi
echo ""
echo "=== 2. /mission/cancel servisi canlı testi ==="
setsid ros2 launch robot_bringup sim.launch.py \
  nav_mode:=nav \
  world:=warehouse_phase2.sdf \
  enable_perception:=true \
  enable_mission:=true \
  headless:=true \
  rviz:=false > "${CANCEL_LOG}" 2>&1 &
SIM_PGID=$!

if wait_for_nav2 "${SIM_PGID}" "${CANCEL_LOG}"; then
  if grep -qiE "smoother_server.*(timed out|timeout|failed to configure|failed to activate)" "${CANCEL_LOG}"; then
    grep -iE "smoother_server.*(timed out|timeout|failed)" "${CANCEL_LOG}" | head -n 5
    record_fail "Cancel testi soğuk başlangıçta smoother_server timeout görüldü"
  else
    record_pass "Cancel testi Nav2 soğuk başlangıç (smoother_server timeout yok)"
  fi

  python3 - <<'PYEOF'
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
from std_srvs.srv import Trigger


class CancelTester(Node):
    def __init__(self):
        super().__init__(
            'phase2_cancel_tester',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
        )
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.start_cli = self.create_client(Trigger, '/mission/start_pick_place')
        self.cancel_cli = self.create_client(Trigger, '/mission/cancel')
        self.state = 'UNKNOWN'
        self.states_seen = []
        self.odom_pose = None
        self.odom_lin = None
        self.create_subscription(String, '/mission/state', self._on_state, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self._on_odom, 20)

    def _on_state(self, msg):
        val = msg.data.strip()
        if val != self.state:
            print(f'  [STATE] {self.state} -> {val}', flush=True)
            self.state = val
            self.states_seen.append(val)

    def _on_odom(self, msg):
        self.odom_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.odom_lin = abs(msg.twist.twist.linear.x)

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def publish_initial_pose(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.orientation.w = 1.0
        cov = [0.0] * 36
        cov[0] = cov[7] = cov[35] = 0.05
        msg.pose.covariance = cov
        for _ in range(5):
            self.init_pub.publish(msg)
            self.spin_for(0.2)

    def call_srv(self, cli, name):
        if not cli.wait_for_service(timeout_sec=15.0):
            return False, f'{name}_NOT_AVAILABLE'
        fut = cli.call_async(Trigger.Request())
        end = time.monotonic() + 10.0
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not fut.done():
            return False, f'{name}_TIMEOUT'
        resp = fut.result()
        return bool(resp.success), str(resp.message)


rclpy.init()
node = CancelTester()
try:
    node.spin_for(2.0)
    node.publish_initial_pose()
    node.spin_for(1.5)

    ok_s, msg_s = node.call_srv(node.start_cli, 'start')
    print(f'  start_pick_place: success={ok_s}, msg={msg_s}', flush=True)
    if not ok_s:
        sys.exit(2)

    # Görevin IDLE dışına çıkmasını ve robotun biraz ilerlemesini bekle
    deadline = time.monotonic() + 15.0
    left_idle = False
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.state not in ('UNKNOWN', 'IDLE', 'DONE', 'FAILED'):
            left_idle = True
            break
    if not left_idle:
        print(f'  HATA: Görev IDLE dışına çıkmadı (son={node.state})', flush=True)
        sys.exit(3)

    node.spin_for(3.0)
    state_before = node.state
    ok_c, msg_c = node.call_srv(node.cancel_cli, 'cancel')
    print(f'  cancel: success={ok_c}, msg={msg_c}, önceki_durum={state_before}', flush=True)
    if not ok_c:
        sys.exit(4)

    # IDLE'a dönmesini ve robotun durmasını doğrula
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline and node.state != 'IDLE':
        rclpy.spin_once(node, timeout_sec=0.05)
    idle_ok = (node.state == 'IDLE')

    # Fren oturması için 2.5 s bekle, sonra 2.0 s boyunca poz kayması ve hız ölç.
    # Not: diff_drive_controller/EKF durma anında küçük artık twist (~0.04 m/s) tutabildiği
    # için gerçek durma ölçütü 2 s poz kayması (drift <= 0.05 m) ve |vx| <= 0.06 m/s'dir.
    node.spin_for(2.5)
    p1 = node.odom_pose
    node.spin_for(2.0)
    p2 = node.odom_pose
    lin_end = node.odom_lin if node.odom_lin is not None else 99.0
    drift = math.hypot(p2[0] - p1[0], p2[1] - p1[1]) if (p1 and p2) else 99.0
    print(f'  Cancel sonrası: state={node.state}, drift={drift:.4f}m, |vx|={lin_end:.4f}m/s', flush=True)
    if idle_ok and drift <= 0.05 and lin_end <= 0.06:
        sys.exit(0)
    sys.exit(5)
finally:
    node.destroy_node()
    rclpy.shutdown()
PYEOF
  CANCEL_RC=$?
  if [[ "${CANCEL_RC}" -eq 0 ]]; then
    record_pass "/mission/cancel canlı testi (IDLE dışına çıktı -> success=True, state=IDLE, robot durdu)"
  else
    record_fail "/mission/cancel canlı testi başarısız (rc=${CANCEL_RC})"
  fi
else
  record_fail "Cancel testi için Nav2 aktif olmadı (${CANCEL_LOG})"
fi

kill_pgid "${SIM_PGID}"
SIM_PGID=""
sleep 2

# 3. auto_start_mission:=true canlı testi
echo ""
echo "=== 3. auto_start_mission:=true canlı testi ==="
setsid ros2 launch robot_bringup sim.launch.py \
  nav_mode:=nav \
  world:=warehouse_phase2.sdf \
  enable_perception:=true \
  enable_mission:=true \
  auto_start_mission:=true \
  headless:=true \
  rviz:=false > "${AUTOSTART_LOG}" 2>&1 &
SIM_PGID=$!

# Not: Nav2'nin henüz tam aktif olmadığı anı görmek için /initialpose hemen verilmez;
# wait_for_nav2 sonrası bile bt_navigator ACTIVE olmadan goal reddi olmamalıdır.
if wait_for_nav2 "${SIM_PGID}" "${AUTOSTART_LOG}"; then
  python3 - <<'PYEOF'
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


class AutoStartTester(Node):
    def __init__(self):
        super().__init__(
            'phase2_autostart_tester',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
        )
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.cancel_cli = self.create_client(Trigger, '/mission/cancel')
        self.state = 'UNKNOWN'
        self.states_seen = []
        self.amcl_seen = False
        self.amcl_before_start = None
        amcl_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(String, '/mission/state', self._on_state, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, amcl_qos)

    def _on_amcl(self, _msg):
        if not self.amcl_seen:
            self.amcl_seen = True
            print(f'  [AMCL] /amcl_pose alındı (state={self.state})', flush=True)

    def _on_state(self, msg):
        val = msg.data.strip()
        if val != self.state:
            print(f'  [STATE] {self.state} -> {val} (amcl_seen={self.amcl_seen})', flush=True)
            if val == 'NAV_TO_PREDOCK' and self.amcl_before_start is None:
                self.amcl_before_start = self.amcl_seen
            self.state = val
            self.states_seen.append(val)

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def publish_initial_pose(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.orientation.w = 1.0
        cov = [0.0] * 36
        cov[0] = cov[7] = cov[35] = 0.05
        msg.pose.covariance = cov
        for _ in range(5):
            self.init_pub.publish(msg)
            self.spin_for(0.2)

    def call_cancel(self):
        if not self.cancel_cli.wait_for_service(timeout_sec=10.0):
            return False, 'NOT_AVAILABLE'
        fut = self.cancel_cli.call_async(Trigger.Request())
        end = time.monotonic() + 10.0
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not fut.done():
            return False, 'TIMEOUT'
        resp = fut.result()
        return bool(resp.success), str(resp.message)


rclpy.init()
node = AutoStartTester()
try:
    # AMCL set_initial_pose varsayılan olarak aktif olduğundan wait_for_nav2 sırasında
    # auto_start çoktan NAV_TO_PREDOCK veya daha ileri aşamaya geçmiş olabilir.
    active_or_done = {
        'NAV_TO_PREDOCK', 'ALIGN_AND_DOCK', 'LIFT_AND_BACKOUT',
        'TRANSPORT', 'PLACE_AND_RETRACT', 'DONE',
    }
    node.spin_for(3.0)
    print(f'  /initialpose öncesi durum={node.state}, amcl_seen={node.amcl_seen}', flush=True)
    if not any(s in active_or_done for s in node.states_seen):
        node.publish_initial_pose()

    deadline = time.monotonic() + 25.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if any(s in active_or_done for s in node.states_seen) or node.state == 'FAILED':
            break

    reached_mission = any(s in active_or_done for s in node.states_seen)
    not_failed = ('FAILED' not in node.states_seen)
    print(f'  states_seen={node.states_seen}, amcl_seen={node.amcl_seen}, amcl_before_start={node.amcl_before_start}', flush=True)

    # Temizce /mission/cancel ile kapat
    ok_c, msg_c = node.call_cancel()
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline and node.state != 'IDLE':
        rclpy.spin_once(node, timeout_sec=0.05)
    print(f'  cancel sonrası: success={ok_c}, msg={msg_c}, state={node.state}', flush=True)

    if reached_mission and not_failed and node.amcl_seen and ok_c and node.state == 'IDLE':
        sys.exit(0)
    sys.exit(7)
finally:
    node.destroy_node()
    rclpy.shutdown()
PYEOF
  AUTO_RC=$?
  # Logda yarış durumu / goal reddi / smoother_server timeout / logger severity crash var mı kontrol et
  BAD_LOG="$(grep -iE "(goal was rejected|rejecting the goal|action server is inactive|failed to send goal|logger severity cannot be changed|smoother_server.*(timed out|timeout|failed)|aborting.*failed)" "${AUTOSTART_LOG}" | head -n 10 || true)"
  AUTO_ORDER_OK=0
  if grep -q "AMCL pozu alındı" "${AUTOSTART_LOG}" && \
     grep -q "bt_navigator ACTIVE durumuna geçti" "${AUTOSTART_LOG}" && \
     grep -q "auto_start tetiklendi" "${AUTOSTART_LOG}" && \
     grep -q "Durum: NAV_TO_PREDOCK" "${AUTOSTART_LOG}"; then
    AUTO_ORDER_OK=1
  fi
  if [[ -n "${BAD_LOG}" ]]; then
    echo "  Log uyarısı/hatası:"
    echo "${BAD_LOG}"
  fi
  if [[ "${AUTO_RC}" -eq 0 ]] && [[ "${AUTO_ORDER_OK}" -eq 1 ]] && [[ -z "${BAD_LOG}" ]]; then
    record_pass "auto_start_mission:=true (AMCL + bt_navigator ACTIVE -> NAV_TO_PREDOCK, goal reddi/timeout/crash yok, /mission/cancel -> IDLE)"
  else
    record_fail "auto_start_mission:=true testi başarısız (rc=${AUTO_RC}, order_ok=${AUTO_ORDER_OK}, bad_log=$([[ -n "${BAD_LOG}" ]] && echo yes || echo no))"
  fi
else
  record_fail "auto_start testi için Nav2 aktif olmadı (${AUTOSTART_LOG})"
fi

kill_pgid "${SIM_PGID}"
SIM_PGID=""

echo ""
echo "============================================================"
echo "SONUÇ: PASS=${PASS_COUNT}, FAIL=${FAIL_COUNT}"
echo "Logs: ${WORLD_ERR_LOG} | ${CANCEL_LOG} | ${AUTOSTART_LOG}"
echo "============================================================"

if [[ "${FAIL_COUNT}" -eq 0 ]]; then
  exit 0
else
  exit 1
fi
