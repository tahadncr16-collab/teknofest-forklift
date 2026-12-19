#!/usr/bin/env bash
# Amaç: Faz 2 uçtan uca otonom forklift (A→B palet alma, PID görsel docking, gerçek temas
#       fiziğiyle kaldırma, yüklü taşıma, devrilmeme ve B pedine bırakma) QA doğrulama script'i.
#       - colcon build --symlink-install (tüm 7 paket: 0 hata, 0 uyarı)
#       - sim.launch.py nav_mode:=nav world:=warehouse_phase2.sdf enable_perception:=true enable_mission:=true
#         açılışı (otomatik harita eşlemesi, 3/3 kontrolcü, 10/10 Nav2 lifecycle)
#       - /cmd_vel, /cmd_vel/nav, /cmd_vel/e_stop, /cmd_vel/docking tek yayıncı izolasyonu
#       - /initialpose (0,0,0) -> /mission/start_pick_place (Trigger)
#       - Gazebo GT (/world/warehouse_phase2/dynamic_pose/info) + ROS topic telemetrisiyle 4 doğruluk kapısı:
#         1) Algılama (ALIGN_AND_DOCK): konum hatası <= 0.03 m, açı hatası <= 3° (0.052 rad)
#         2) Gerçek kaldırma (LIFT_AND_BACKOUT): fork >= 0.092 m VE palet GT z >= 0.03 m
#         3) Yüklü taşıma & devrilmeme (TRANSPORT): palet z >= 0.02 m, göreli mesafe sabit, max(|r|,|p|) <= 0.08 rad
#         4) Bırakma & bitiş (DONE): palet z <= 0.015 m, taşıma >= 2.5 m, B pedi mesafesi <= 0.45 m, temiz geri çekilme
# Sahibi: qa-bringup-engineer
# Kontrat: docs/INTERFACES.md §2, §3, §4, §5, §6, §7, §8; docs/PHASE2_PLAN.md; AGENTS.md §3, §5, §6

set -u

# --- Yapılandırma ve izolasyon ---
# Kritik: Kullanıcının ROS_DOMAIN_ID=0 simülasyonuna asla dokunma!
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}"
export GZ_PARTITION="${GZ_PARTITION:-qa}"
BUILD_LOG="/tmp/phase2_build_${ROS_DOMAIN_ID}.log"
SIM_LOG="/tmp/phase2_sim_${ROS_DOMAIN_ID}.log"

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
set -u

echo "============================================================"
echo "TEKNOFEST Forklift Faz 2 Uçtan Uca A→B Forklift QA Testi"
echo "WS: ${WS_DIR} | ROS_DOMAIN_ID=${ROS_DOMAIN_ID} | GZ_PARTITION=${GZ_PARTITION}"
echo "============================================================"

# 1. Build (colcon --symlink-install, tüm 7 paket)
echo ""
echo "=== 1. colcon build --symlink-install ==="
if colcon build --symlink-install > "${BUILD_LOG}" 2>&1; then
  if grep -qE "stderr:" "${BUILD_LOG}"; then
    echo "UYARI: Build stderr çıktısı tespit edildi:"
    grep -A 5 "stderr:" "${BUILD_LOG}" | head -n 30
    record_fail "colcon build uyarısız değil (${BUILD_LOG})"
  else
    tail -n 10 "${BUILD_LOG}"
    record_pass "colcon build --symlink-install (0 hata, 0 uyarı)"
  fi
else
  tail -n 30 "${BUILD_LOG}"
  record_fail "colcon build başarısız (${BUILD_LOG})"
  exit 1
fi

set +u
source "${WS_DIR}/install/setup.bash"
set -u

# 2. Headless birleşik simülasyon başlatma (otomatik harita eşleme ile)
echo ""
echo "=== 2. sim.launch.py (warehouse_phase2 + perception + mission) başlatılıyor ==="
setsid ros2 launch robot_bringup sim.launch.py \
  nav_mode:=nav \
  world:=warehouse_phase2.sdf \
  enable_perception:=true \
  enable_mission:=true \
  headless:=true \
  rviz:=false > "${SIM_LOG}" 2>&1 &
SIM_PGID=$!
echo "Simülasyon başlatıldı (PGID=${SIM_PGID}), Nav2 ve alt sistemler bekleniyor..."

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

# En fazla 75 sn boyunca çekirdek Nav2 düğümlerinin active [3] olmasını bekle
READY=0
for i in $(seq 1 15); do
  sleep 5
  if ! kill -0 "${SIM_PGID}" 2>/dev/null; then
    echo "HATA: Simülasyon erken kapandı. Log sonu:"
    tail -n 40 "${SIM_LOG}"
    record_fail "sim.launch.py erken sonlandı"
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
  record_pass "Birleşik sim.launch.py ayakta ve Nav2 aktif"
else
  record_fail "Nav2 75 sn içinde aktif olmadı (${SIM_LOG})"
fi

# Otomatik harita eşleme kontrolü (warehouse_phase2.yaml seçilmiş olmalı)
if grep -q "warehouse_phase2.yaml" "${SIM_LOG}"; then
  record_pass "Otomatik harita eşlemesi warehouse_phase2.yaml seçti"
else
  echo "  Uyarı: sim logunda warehouse_phase2.yaml bulunamadı"
  grep "Kullanılan Nav2 haritası" "${SIM_LOG}" || true
  record_fail "Otomatik harita eşlemesi warehouse_phase2.yaml seçmedi"
fi

# 3a. Kontrolcüler (3/3 active) ve 10/10 Nav2 lifecycle
echo ""
echo "=== 3a. Kontrolcüler (3/3) ve Nav2 lifecycle (10/10) ==="
CTRL_OUT="$(timeout 10 ros2 control list_controllers 2>&1 || true)"
echo "${CTRL_OUT}"
if echo "${CTRL_OUT}" | grep -q "joint_state_broadcaster.*active" && \
   echo "${CTRL_OUT}" | grep -q "diff_drive_controller.*active" && \
   echo "${CTRL_OUT}" | grep -q "fork_controller.*active"; then
  record_pass "3/3 kontrolcü active (joint_state_broadcaster, diff_drive_controller, fork_controller)"
else
  record_fail "3/3 kontrolcü active değil"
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

# 3b. /cmd_vel* yayıncı izolasyon kontrolü
echo ""
echo "=== 3b. /cmd_vel yayıncı izolasyonu kontrolü ==="
check_single_pub() {
  local topic="$1"
  local expected_node="$2"
  local info
  info="$(timeout 6 ros2 topic info "${topic}" -v 2>&1 || true)"
  echo "${info}"
  if echo "${info}" | grep -q "Type: geometry_msgs/msg/TwistStamped" && \
     echo "${info}" | grep -q "Publisher count: 1" && \
     echo "${info}" | grep -q "Node name: ${expected_node}"; then
    record_pass "${topic} tek yayıncısı ${expected_node} (TwistStamped)"
  else
    record_fail "${topic} izolasyon kontrolü başarısız (beklenen: ${expected_node})"
  fi
}

check_single_pub "/cmd_vel" "twist_mux"
check_single_pub "/cmd_vel/nav" "collision_monitor"
check_single_pub "/cmd_vel/e_stop" "e_stop_guard"
check_single_pub "/cmd_vel/docking" "forklift_mission_node"

# 3c & 3d. /initialpose -> /mission/start_pick_place -> GT + ROS Telemetri Doğrulama
echo ""
echo "=== 3c-3d. Uçtan uca A→B otonom forklift görevi ve GT doğrulama ==="
python3 - <<'PYEOF'
import math
import statistics
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger


# Sabit referanslar (docs/INTERFACES.md §2, §6 ve docs/PHASE2_PLAN.md)
PALLET_START_XY = (4.80, 0.00)
DROP_PAD_XY = (0.50, 2.20)
MARKER_LOCAL_X = -0.211  # ArUco ön-yüz x_local [m]
FORK_JOINT_NAME = 'fork_carriage_joint'
MISSION_TIMEOUT_WALL_SEC = 180.0


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def quat_to_rpy(q):
    # REP-103 ZYX (roll, pitch, yaw) dönüşümü
    sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
    cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def angle_diff(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


class GzDualGroundTruth:
    """warehouse_phase2 dünyasından forklift_bot ve aruco_pallet_0 GT pozlarını okur."""

    def __init__(self, world_name: str = 'warehouse_phase2'):
        self._lock = threading.Lock()
        self._poses = {}  # name -> (x, y, z, roll, pitch, yaw, monotonic_ts)
        self._node = GzNode()
        self._topic = f'/world/{world_name}/dynamic_pose/info'
        if not self._node.subscribe(Pose_V, self._topic, self._cb):
            raise RuntimeError(f'Gazebo topic aboneliği başarısız: {self._topic}')

    def _cb(self, msg: Pose_V):
        now = time.monotonic()
        with self._lock:
            for p in msg.pose:
                if p.name in ('forklift_bot', 'aruco_pallet_0'):
                    r, pi, y = quat_to_rpy(p.orientation)
                    self._poses[p.name] = (
                        p.position.x,
                        p.position.y,
                        p.position.z,
                        r,
                        pi,
                        y,
                        now,
                    )

    def get(self, name: str):
        with self._lock:
            return self._poses.get(name)


class Phase2Monitor(Node):
    def __init__(self, gt: GzDualGroundTruth):
        super().__init__(
            'phase2_qa_monitor',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
        )
        self.gt = gt
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.start_cli = self.create_client(Trigger, '/mission/start_pick_place')

        self.state = 'UNKNOWN'
        self.state_history = []
        self.t0_wall = time.monotonic()
        self.fork_pos = None
        self.imu_max_tilt = 0.0
        self.transport_imu_max_tilt = 0.0
        self.last_perception = None

        # Durum bazlı metrik toplayıcılar
        self.align_pos_errs = []
        self.align_yaw_errs = []
        self.align_samples_detail = []

        self.lift_max_fork = -1.0
        self.lift_max_pallet_z = -1.0

        self.transport_pallet_zs = []
        self.transport_rel_dists = []
        self.transport_gt_max_tilt = 0.0

        self.create_subscription(String, '/mission/state', self._state_cb, 10)
        self.create_subscription(PoseStamped, '/perception/pallet_pose', self._perc_cb, 10)
        self.create_subscription(JointState, '/joint_states', self._joint_cb, 20)
        self.create_subscription(Imu, '/imu/data', self._imu_cb, 50)

    def _elapsed_wall(self) -> float:
        return time.monotonic() - self.t0_wall

    def _state_cb(self, msg: String):
        new_state = msg.data.strip()
        if new_state != self.state:
            t_w = self._elapsed_wall()
            t_s = self.get_clock().now().nanoseconds * 1e-9
            print(f'  [STATE {t_w:6.2f}s | sim={t_s:6.2f}s] {self.state} -> {new_state}', flush=True)
            self.state = new_state
            self.state_history.append((t_w, new_state))

    def _joint_cb(self, msg: JointState):
        try:
            idx = msg.name.index(FORK_JOINT_NAME)
            self.fork_pos = msg.position[idx]
            if self.state == 'LIFT_AND_BACKOUT' and self.fork_pos > self.lift_max_fork:
                self.lift_max_fork = self.fork_pos
        except (ValueError, IndexError):
            pass

    def _imu_cb(self, msg: Imu):
        r, pi, _ = quat_to_rpy(msg.orientation)
        tilt = max(abs(r), abs(pi))
        if tilt > self.imu_max_tilt:
            self.imu_max_tilt = tilt
        if self.state == 'TRANSPORT' and tilt > self.transport_imu_max_tilt:
            self.transport_imu_max_tilt = tilt

    def _perc_cb(self, msg: PoseStamped):
        self.last_perception = msg
        if self.state != 'ALIGN_AND_DOCK':
            return
        if msg.header.frame_id != 'base_footprint':
            return
        bot = self.gt.get('forklift_bot')
        pal = self.gt.get('aruco_pallet_0')
        if bot is None or pal is None:
            return

        # Gazebo GT: palet ön-yüzü (x_local = -0.211 m) dünya ve robot (base_footprint) çerçevesinde
        rx, ry, _, _, _, ryaw, _ = bot
        px, py, _, _, _, pyaw, _ = pal
        fx = px + MARKER_LOCAL_X * math.cos(pyaw)
        fy = py + MARKER_LOCAL_X * math.sin(pyaw)
        dx = fx - rx
        dy = fy - ry
        gt_rel_x = dx * math.cos(ryaw) + dy * math.sin(ryaw)
        gt_rel_y = -dx * math.sin(ryaw) + dy * math.cos(ryaw)
        gt_rel_yaw = angle_diff(pyaw, ryaw)

        est_x = msg.pose.position.x
        est_y = msg.pose.position.y
        _, _, est_yaw = quat_to_rpy(msg.pose.orientation)

        pos_err = math.hypot(est_x - gt_rel_x, est_y - gt_rel_y)
        yaw_err = abs(angle_diff(est_yaw, gt_rel_yaw))

        self.align_pos_errs.append(pos_err)
        self.align_yaw_errs.append(yaw_err)
        self.align_samples_detail.append(
            (gt_rel_x, est_x, gt_rel_y, est_y, gt_rel_yaw, est_yaw, pos_err, yaw_err)
        )

    def sample_gt(self):
        bot = self.gt.get('forklift_bot')
        pal = self.gt.get('aruco_pallet_0')
        if bot is None or pal is None:
            return
        rx, ry, rz, rroll, rpitch, _, _ = bot
        px, py, pz, _, _, _, _ = pal

        if self.state == 'LIFT_AND_BACKOUT':
            if pz > self.lift_max_pallet_z:
                self.lift_max_pallet_z = pz
            if self.fork_pos is not None and self.fork_pos > self.lift_max_fork:
                self.lift_max_fork = self.fork_pos

        if self.state == 'TRANSPORT':
            self.transport_pallet_zs.append(pz)
            self.transport_rel_dists.append(math.hypot(px - rx, py - ry))
            tilt = max(abs(rroll), abs(rpitch))
            if tilt > self.transport_gt_max_tilt:
                self.transport_gt_max_tilt = tilt

    def spin_for(self, wall_sec: float):
        end = time.monotonic() + wall_sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            self.sample_gt()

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
        cov = [0.0] * 36
        cov[0] = 0.05
        cov[7] = 0.05
        cov[35] = 0.05
        msg.pose.covariance = cov
        for _ in range(5):
            self.init_pub.publish(msg)
            self.spin_for(0.2)

    def call_start_mission(self):
        if not self.start_cli.wait_for_service(timeout_sec=15.0):
            return False, 'SERVICE_NOT_AVAILABLE'
        req = Trigger.Request()
        fut = self.start_cli.call_async(req)
        end = time.monotonic() + 10.0
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not fut.done():
            return False, 'SERVICE_TIMEOUT'
        resp = fut.result()
        return bool(resp.success), str(resp.message)


def check(name: str, ok: bool, detail: str, results: list):
    tag = 'PASS' if ok else 'FAIL'
    print(f'[{tag}] {name}: {detail}', flush=True)
    results.append((name, ok, detail))


def main():
    results = []
    gt = GzDualGroundTruth('warehouse_phase2')
    rclpy.init()
    node = Phase2Monitor(gt)
    try:
        # GT verilerinin gelmesini bekle (en fazla 10 sn)
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            if gt.get('forklift_bot') is not None and gt.get('aruco_pallet_0') is not None:
                break
            rclpy.spin_once(node, timeout_sec=0.05)
        bot0 = gt.get('forklift_bot')
        pal0 = gt.get('aruco_pallet_0')
        if bot0 is None or pal0 is None:
            check('Gazebo GT başlangıç', False, f'bot={bot0}, pallet={pal0}', results)
            return 1
        print(
            f'  GT başlangıç: forklift_bot=({bot0[0]:.3f}, {bot0[1]:.3f}, z={bot0[2]:.4f}) '
            f'| aruco_pallet_0=({pal0[0]:.3f}, {pal0[1]:.3f}, z={pal0[2]:.4f})',
            flush=True,
        )

        # /initialpose (0, 0, 0) yayınla ve AMCL oturması için bekle
        node.spin_for(2.0)
        node.publish_initial_pose(0.0, 0.0, 0.0)
        node.spin_for(1.5)

        # Görevi başlat
        srv_ok, srv_msg = node.call_start_mission()
        check('Görev başlatma servisi', srv_ok, f'success={srv_ok}, msg={srv_msg}', results)
        if not srv_ok:
            return 1

        # Görev DONE veya FAILED olana (veya zaman aşımına) kadar izle
        mission_deadline = time.monotonic() + MISSION_TIMEOUT_WALL_SEC
        while time.monotonic() < mission_deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            node.sample_gt()
            if node.state in ('DONE', 'FAILED'):
                break

        # Son duruşun oturması için kısa örnekleme
        node.spin_for(1.0)
        bot_end = gt.get('forklift_bot')
        pal_end = gt.get('aruco_pallet_0')

        print('\n--- Görev Telemetri Özeti ---', flush=True)
        print(f'  Durum sırası: {[s for _, s in node.state_history]}', flush=True)
        print(f'  Toplam süre: {node._elapsed_wall():.2f} s', flush=True)

        # KAPI 1: Algılama Doğruluk Kapısı (ALIGN_AND_DOCK)
        if node.align_pos_errs:
            med_pos = statistics.median(node.align_pos_errs)
            max_pos = max(node.align_pos_errs)
            med_yaw = statistics.median(node.align_yaw_errs)
            max_yaw = max(node.align_yaw_errs)
            # Referans örnekler: ilk, orta, son
            s_first = node.align_samples_detail[0]
            s_last = node.align_samples_detail[-1]
            print(
                f'  Algılama ({len(node.align_pos_errs)} örnek): '
                f'ilk(gt_x={s_first[0]:.3f}, est_x={s_first[1]:.3f}, gt_y={s_first[2]:.3f}, est_y={s_first[3]:.3f}, '
                f'pos_err={s_first[6]:.4f}m, yaw_err={math.degrees(s_first[7]):.2f}°) | '
                f'son(gt_x={s_last[0]:.3f}, est_x={s_last[1]:.3f}, gt_y={s_last[2]:.3f}, est_y={s_last[3]:.3f}, '
                f'pos_err={s_last[6]:.4f}m, yaw_err={math.degrees(s_last[7]):.2f}°)',
                flush=True,
            )
            det_ok = (med_pos <= 0.03) and (med_yaw <= 0.052)
            check(
                'Algılama doğruluk (ALIGN_AND_DOCK)',
                det_ok,
                f'med_pos={med_pos:.4f}m (<=0.03), max_pos={max_pos:.4f}m, '
                f'med_yaw={med_yaw:.4f}rad/{math.degrees(med_yaw):.2f}° (<=0.052rad/3.0°), '
                f'max_yaw={math.degrees(max_yaw):.2f}°, n={len(node.align_pos_errs)}',
                results,
            )
        else:
            check('Algılama doğruluk (ALIGN_AND_DOCK)', False, 'Hiç /perception/pallet_pose örneği alınmadı', results)

        # KAPI 2: Gerçek Kaldırma Kapısı (LIFT_AND_BACKOUT)
        lift_ok = (node.lift_max_fork >= 0.092) and (node.lift_max_pallet_z >= 0.03)
        check(
            'Gerçek kaldırma (LIFT_AND_BACKOUT)',
            lift_ok,
            f'max_fork={node.lift_max_fork:.4f}m (>=0.092), max_pallet_z={node.lift_max_pallet_z:.4f}m (>=0.03)',
            results,
        )

        # KAPI 3: Yüklü Taşıma & Devrilmeme Kapısı (TRANSPORT)
        if node.transport_pallet_zs:
            min_tz = min(node.transport_pallet_zs)
            med_dist = statistics.median(node.transport_rel_dists)
            dist_spread = max(node.transport_rel_dists) - min(node.transport_rel_dists)
            max_tilt = max(node.transport_gt_max_tilt, node.transport_imu_max_tilt)
            trans_ok = (min_tz >= 0.02) and (dist_spread <= 0.15) and (max_tilt <= 0.08)
            check(
                'Yüklü taşıma ve devrilmeme (TRANSPORT)',
                trans_ok,
                f'min_pallet_z={min_tz:.4f}m (>=0.02), rel_dist_med={med_dist:.4f}m, '
                f'rel_dist_spread={dist_spread:.4f}m (<=0.15), '
                f'gt_tilt={node.transport_gt_max_tilt:.4f}rad, imu_tilt={node.transport_imu_max_tilt:.4f}rad (<=0.08), '
                f'n={len(node.transport_pallet_zs)}',
                results,
            )
        else:
            check('Yüklü taşıma ve devrilmeme (TRANSPORT)', False, 'Hiç TRANSPORT GT örneği alınmadı', results)

        # KAPI 4: Bırakma & Bitiş Kapısı (PLACE_AND_RETRACT -> DONE)
        moved_dist = math.hypot(pal_end[0] - PALLET_START_XY[0], pal_end[1] - PALLET_START_XY[1])
        pad_err = math.hypot(pal_end[0] - DROP_PAD_XY[0], pal_end[1] - DROP_PAD_XY[1])
        retract_dist = math.hypot(bot_end[0] - pal_end[0], bot_end[1] - pal_end[1])
        final_ok = (
            (node.state == 'DONE')
            and (pal_end[2] <= 0.015)
            and (moved_dist >= 2.5)
            and (pad_err <= 0.45)
            and (retract_dist >= 0.90)
        )
        check(
            'Bırakma ve bitiş (DONE)',
            final_ok,
            f'state={node.state}, pallet_end=({pal_end[0]:.3f}, {pal_end[1]:.3f}, z={pal_end[2]:.4f}<=0.015), '
            f'moved={moved_dist:.3f}m (>=2.5), B_pad_err={pad_err:.3f}m (<=0.45), '
            f'retract_sep={retract_dist:.3f}m (>=0.90), robot_end=({bot_end[0]:.3f}, {bot_end[1]:.3f})',
            results,
        )

        # Ek bilgi: Tüm görev boyunca IMU maksimum eğim
        print(f'  Tüm görev max IMU eğimi: {node.imu_max_tilt:.4f} rad ({math.degrees(node.imu_max_tilt):.2f}°)', flush=True)

        failed = [r for r in results if not r[1]]
        return 0 if not failed else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


sys.exit(main())
PYEOF
PY_RC=$?
if [[ "${PY_RC}" -eq 0 ]]; then
  record_pass "Faz 2 uçtan uca A→B otonom forklift doğrulama (tüm kapılar PASS)"
else
  record_fail "Faz 2 uçtan uca A→B doğrulama başarısız (rc=${PY_RC})"
fi

echo ""
echo "============================================================"
echo "SONUÇ: PASS=${PASS_COUNT}, FAIL=${FAIL_COUNT}"
echo "Build log: ${BUILD_LOG} | Sim log: ${SIM_LOG}"
echo "============================================================"

if [[ "${FAIL_COUNT}" -eq 0 ]]; then
  exit 0
else
  exit 1
fi
