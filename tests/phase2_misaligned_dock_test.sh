#!/usr/bin/env bash
# Amaç: Faz 2.1 kaçık palet docking stres testi (4 kombinasyon: y=±0.12 m, yaw=±15°).
#       warehouse_phase2.sdf ve nominal aruco_pallet modelini DEĞİŞTİRMEDEN her koşuda
#       temiz izole headless simülasyon açar, gz service set_pose ile aruco_pallet_0'ı
#       (4.80, dy, z_settle, yaw) pozuna taşır ve aşağıdaki 5 sıkı kabul kriterini doğrular:
#         1) Görev DONE
#         2) Kaldırma öncesi palet itilmesi <= 0.03 m (3 cm)
#         3) max_pallet_z >= 0.03 m (3 cm)
#         4) B pedi mesafesi B_pad_err <= 0.15 m
#         5) REALIGN_BACKUP deneme sayısı <= max_realign_attempts (2)
# Sahibi: qa-bringup-engineer
# Kontrat: docs/INTERFACES.md §2, §4, §6, §7, §8; docs/DECISIONS.md D-013; AGENTS.md §3, §5, §6

set -u

# --- Yapılandırma ve izolasyon ---
# Kritik: Kullanıcının ROS_DOMAIN_ID=0 simülasyonuna asla dokunma!
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}"
export GZ_PARTITION="${GZ_PARTITION:-qa}"
SUMMARY_FILE="/tmp/phase2_misaligned_summary_${ROS_DOMAIN_ID}.txt"

SIM_PGID=""
PASS_COUNT=0
FAIL_COUNT=0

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
    echo "  --- Temizlik: PGID=${SIM_PGID} kapatılıyor ---"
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

# mission.yaml içinden max_realign_attempts değerini oku (varsayılan 2)
MAX_REALIGN="$(python3 -c "
import yaml
with open('${WS_DIR}/src/robot_mission/config/mission.yaml', 'r', encoding='utf-8') as f:
    data = yaml.safe_load(f)
print(int(data['forklift_mission_node']['ros__parameters'].get('max_realign_attempts', 2)))
" 2>/dev/null || echo 2)"

echo "============================================================"
echo "TEKNOFEST Forklift Faz 2.1 Kaçık Palet Docking Stres Testi"
echo "WS: ${WS_DIR} | ROS_DOMAIN_ID=${ROS_DOMAIN_ID} | GZ_PARTITION=${GZ_PARTITION}"
echo "max_realign_attempts=${MAX_REALIGN}"
echo "============================================================"

: > "${SUMMARY_FILE}"

# 4 kombinasyon: label|dy[m]|yaw_deg|yaw_rad
CASES=(
  "pos_y_pos_yaw|0.12|+15|0.261799387799"
  "pos_y_neg_yaw|0.12|-15|-0.261799387799"
  "neg_y_pos_yaw|-0.12|+15|0.261799387799"
  "neg_y_neg_yaw|-0.12|-15|-0.261799387799"
)

for case_spec in "${CASES[@]}"; do
  IFS='|' read -r LABEL DY YAW_DEG YAW_RAD <<< "${case_spec}"
  SIM_LOG="/tmp/phase2_misaligned_${LABEL}_${ROS_DOMAIN_ID}.log"

  echo ""
  echo "============================================================"
  echo "KOŞU: ${LABEL} (x=4.80, y=${DY} m, yaw=${YAW_DEG}° / ${YAW_RAD} rad)"
  echo "Log: ${SIM_LOG}"
  echo "============================================================"

  setsid ros2 launch robot_bringup sim.launch.py \
    nav_mode:=nav \
    world:=warehouse_phase2.sdf \
    enable_perception:=true \
    enable_mission:=true \
    headless:=true \
    rviz:=false > "${SIM_LOG}" 2>&1 &
  SIM_PGID=$!
  echo "  Simülasyon başlatıldı (PGID=${SIM_PGID}), Nav2 bekleniyor..."

  READY=0
  for i in $(seq 1 15); do
    sleep 5
    if ! kill -0 "${SIM_PGID}" 2>/dev/null; then
      echo "  HATA: Simülasyon erken kapandı. Log sonu:"
      tail -n 30 "${SIM_LOG}"
      break
    fi
    BT_STATE="$(timeout 5 ros2 lifecycle get /bt_navigator 2>/dev/null || true)"
    AMCL_STATE="$(timeout 5 ros2 lifecycle get /amcl 2>/dev/null || true)"
    if echo "${BT_STATE}" | grep -q "active \[3\]" && echo "${AMCL_STATE}" | grep -q "active \[3\]"; then
      READY=1
      echo "  Nav2 çekirdek düğümleri aktif (~$((i * 5)) sn)."
      break
    fi
  done

  if [[ "${READY}" -ne 1 ]]; then
    record_fail "${LABEL}: Nav2 75 sn içinde aktif olmadı (${SIM_LOG})"
    echo "${LABEL}|FAIL|NAV2_NOT_READY|-|-|-|-|-" >> "${SUMMARY_FILE}"
    cleanup
    continue
  fi

  # gz service ile paleti hedef kaçık poza yerleştir (zeminin 2 mm üstü -> yumuşak oturma)
  QZ="$(python3 -c "import math; print(f'{math.sin(${YAW_RAD} / 2.0):.8f}')")"
  QW="$(python3 -c "import math; print(f'{math.cos(${YAW_RAD} / 2.0):.8f}')")"
  SET_POSE_REQ="name: \"aruco_pallet_0\" position { x: 4.80 y: ${DY} z: 0.002 } orientation { x: 0.0 y: 0.0 z: ${QZ} w: ${QW} }"
  SET_POSE_OUT="$(timeout 10 gz service -s /world/warehouse_phase2/set_pose \
    --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 5000 \
    --req "${SET_POSE_REQ}" 2>&1 || true)"
  echo "  set_pose yanıtı: $(echo "${SET_POSE_OUT}" | tr '\n' ' ')"
  if ! echo "${SET_POSE_OUT}" | grep -q "data: true"; then
    record_fail "${LABEL}: set_pose başarısız (${SET_POSE_OUT})"
    echo "${LABEL}|FAIL|SET_POSE_ERR|-|-|-|-|-" >> "${SUMMARY_FILE}"
    cleanup
    continue
  fi

  # Python doğrulama koşusu (GT yakalama, pre-lift push takibi, kaldırma, B pedi, realign sayısı)
  CASE_LABEL="${LABEL}" \
  TARGET_Y="${DY}" \
  TARGET_YAW="${YAW_RAD}" \
  MAX_REALIGN="${MAX_REALIGN}" \
  SIM_LOG="${SIM_LOG}" \
  SUMMARY_FILE="${SUMMARY_FILE}" \
  python3 - <<'PYEOF'
import math
import os
import re
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

LABEL = os.environ['CASE_LABEL']
TARGET_X = 4.80
TARGET_Y = float(os.environ['TARGET_Y'])
TARGET_YAW = float(os.environ['TARGET_YAW'])
MAX_REALIGN = int(os.environ['MAX_REALIGN'])
SIM_LOG = os.environ['SIM_LOG']
SUMMARY_FILE = os.environ['SUMMARY_FILE']

DROP_PAD_XY = (0.50, 2.20)
FORK_JOINT_NAME = 'fork_carriage_joint'
MISSION_TIMEOUT_WALL_SEC = 180.0


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def quat_to_rpy(q):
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


class MisalignedGtMonitor:
    """Yüksek frekanslı Gazebo GT aboneliği: kaldırma öncesi itilme tepelerini kaçırmaz."""

    def __init__(self, world_name: str = 'warehouse_phase2'):
        self._lock = threading.Lock()
        self._poses = {}
        self.tracking_started = False
        self.pre_lift_active = False
        self.pal_init_xy = None
        self.pre_lift_max_push = 0.0
        self.pre_lift_peak_detail = None
        self.max_pallet_z = -1.0
        self.max_gt_tilt = 0.0
        self.current_state = 'UNKNOWN'
        self._node = GzNode()
        topic = f'/world/{world_name}/dynamic_pose/info'
        if not self._node.subscribe(Pose_V, topic, self._cb):
            raise RuntimeError(f'Gazebo topic aboneliği başarısız: {topic}')

    def _cb(self, msg: Pose_V):
        with self._lock:
            for p in msg.pose:
                if p.name in ('forklift_bot', 'aruco_pallet_0'):
                    r, pi, y = quat_to_rpy(p.orientation)
                    self._poses[p.name] = (p.position.x, p.position.y, p.position.z, r, pi, y)
                    if not self.tracking_started:
                        continue
                    if p.name == 'forklift_bot':
                        tilt = max(abs(r), abs(pi))
                        if tilt > self.max_gt_tilt:
                            self.max_gt_tilt = tilt
                    elif p.name == 'aruco_pallet_0':
                        if p.position.z > self.max_pallet_z:
                            self.max_pallet_z = p.position.z
                        if self.pre_lift_active and self.pal_init_xy is not None:
                            dx = p.position.x - self.pal_init_xy[0]
                            dy = p.position.y - self.pal_init_xy[1]
                            push = math.hypot(dx, dy)
                            if push > self.pre_lift_max_push:
                                self.pre_lift_max_push = push
                                self.pre_lift_peak_detail = (
                                    self.current_state, dx, dy, p.position.z, y
                                )

    def get(self, name: str):
        with self._lock:
            return self._poses.get(name)

    def start_tracking(self, pal_init_xy):
        with self._lock:
            self.pal_init_xy = pal_init_xy
            self.pre_lift_max_push = 0.0
            self.pre_lift_peak_detail = None
            self.max_pallet_z = -1.0
            self.max_gt_tilt = 0.0
            self.pre_lift_active = True
            self.tracking_started = True

    def stop_pre_lift(self, reason: str):
        with self._lock:
            if self.pre_lift_active:
                self.pre_lift_active = False
                return True, reason
            return False, ''

    def set_state(self, state: str):
        with self._lock:
            self.current_state = state

    def snapshot_metrics(self):
        with self._lock:
            return (
                self.pre_lift_max_push,
                self.pre_lift_peak_detail,
                self.max_pallet_z,
                self.max_gt_tilt,
            )


class MisalignedMissionNode(Node):
    def __init__(self, gt: MisalignedGtMonitor):
        super().__init__(
            'phase2_misaligned_qa',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
        )
        self.gt = gt
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.start_cli = self.create_client(Trigger, '/mission/start_pick_place')
        self.state = 'UNKNOWN'
        self.state_history = []
        self.t0_wall = time.monotonic()
        self.fork_pos = None
        self.max_imu_tilt = 0.0
        self.create_subscription(String, '/mission/state', self._state_cb, 10)
        self.create_subscription(JointState, '/joint_states', self._joint_cb, 20)
        self.create_subscription(Imu, '/imu/data', self._imu_cb, 50)

    def _elapsed(self):
        return time.monotonic() - self.t0_wall

    def _state_cb(self, msg: String):
        new_state = msg.data.strip()
        if new_state != self.state:
            print(f'  [STATE {self._elapsed():6.2f}s] {self.state} -> {new_state}', flush=True)
            self.state = new_state
            self.state_history.append((self._elapsed(), new_state))
            self.gt.set_state(new_state)
            if new_state in ('LIFT_AND_BACKOUT', 'TRANSPORT', 'PLACE_AND_RETRACT', 'DONE'):
                stopped, why = self.gt.stop_pre_lift(f'state={new_state}')
                if stopped:
                    print(f'  [PRE-LIFT END] {why}', flush=True)

    def _joint_cb(self, msg: JointState):
        try:
            idx = msg.name.index(FORK_JOINT_NAME)
            self.fork_pos = msg.position[idx]
            # fork_down (0.005) + fork_tolerance (0.008) üstünde belirgin yükselme başlangıcı
            if self.gt.tracking_started and self.fork_pos >= 0.015:
                stopped, why = self.gt.stop_pre_lift(f'fork_pos={self.fork_pos:.4f}m')
                if stopped:
                    print(f'  [PRE-LIFT END] {why}', flush=True)
        except (ValueError, IndexError):
            pass

    def _imu_cb(self, msg: Imu):
        if not self.gt.tracking_started:
            return
        r, pi, _ = quat_to_rpy(msg.orientation)
        tilt = max(abs(r), abs(pi))
        if tilt > self.max_imu_tilt:
            self.max_imu_tilt = tilt

    def spin_for(self, sec: float):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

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
        cov[0] = cov[7] = cov[35] = 0.05
        msg.pose.covariance = cov
        for _ in range(5):
            self.init_pub.publish(msg)
            self.spin_for(0.2)

    def call_start_mission(self):
        if not self.start_cli.wait_for_service(timeout_sec=15.0):
            return False, 'SERVICE_NOT_AVAILABLE'
        fut = self.start_cli.call_async(Trigger.Request())
        end = time.monotonic() + 10.0
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
        if not fut.done():
            return False, 'SERVICE_TIMEOUT'
        resp = fut.result()
        return bool(resp.success), str(resp.message)


def count_realigns_in_log(log_path: str) -> int:
    try:
        with open(log_path, 'r', encoding='utf-8', errors='replace') as f:
            text = f.read()
        return len(re.findall(r'Durum:\s*ALIGN_AND_DOCK\s*/\s*REALIGN_BACKUP', text))
    except OSError:
        return -1


def main():
    gt = MisalignedGtMonitor('warehouse_phase2')
    rclpy.init()
    node = MisalignedMissionNode(gt)
    try:
        # set_pose sonrası paletin zemine oturması için bekle ve GT doğrula
        node.spin_for(2.0)
        deadline = time.monotonic() + 8.0
        pal0 = None
        while time.monotonic() < deadline:
            p = gt.get('aruco_pallet_0')
            b = gt.get('forklift_bot')
            if p is not None and b is not None:
                y_err = abs(p[1] - TARGET_Y)
                yaw_err = abs(angle_diff(p[5], TARGET_YAW))
                if y_err <= 0.025 and yaw_err <= math.radians(2.5) and abs(p[2]) <= 0.015:
                    pal0 = p
                    break
            rclpy.spin_once(node, timeout_sec=0.05)

        if pal0 is None:
            p = gt.get('aruco_pallet_0')
            print(f'  [FAIL] {LABEL}: set_pose sonrası palet hedef poza oturmadı: {p}', flush=True)
            with open(SUMMARY_FILE, 'a', encoding='utf-8') as sf:
                sf.write(f'{LABEL}|FAIL|SETTLE_ERR|-|-|-|-|-\n')
            return 1

        print(
            f'  Oturmuş palet GT başlangıç: x={pal0[0]:.4f}, y={pal0[1]:.4f}, '
            f'z={pal0[2]:.4f}, yaw={math.degrees(pal0[5]):+.2f}°',
            flush=True,
        )

        # /initialpose yayınla
        node.publish_initial_pose(0.0, 0.0, 0.0)
        node.spin_for(1.5)

        # Görev başlamadan hemen önce güncel oturmuş palet GT pozunu referans al
        pal_ref = gt.get('aruco_pallet_0')
        gt.start_tracking((pal_ref[0], pal_ref[1]))

        srv_ok, srv_msg = node.call_start_mission()
        if not srv_ok:
            print(f'  [FAIL] {LABEL}: Görev başlatma servisi hata: {srv_msg}', flush=True)
            with open(SUMMARY_FILE, 'a', encoding='utf-8') as sf:
                sf.write(f'{LABEL}|FAIL|START_ERR|-|-|-|-|-\n')
            return 1

        mission_deadline = time.monotonic() + MISSION_TIMEOUT_WALL_SEC
        while time.monotonic() < mission_deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.state in ('DONE', 'FAILED'):
                break

        node.spin_for(1.0)
        pal_end = gt.get('aruco_pallet_0')
        bot_end = gt.get('forklift_bot')
        pre_push, push_detail, max_z, max_gt_tilt = gt.snapshot_metrics()
        realign_cnt = count_realigns_in_log(SIM_LOG)
        b_pad_err = math.hypot(pal_end[0] - DROP_PAD_XY[0], pal_end[1] - DROP_PAD_XY[1]) if pal_end else 99.0

        c_done = (node.state == 'DONE')
        c_push = (pre_push <= 0.03)
        c_lift = (max_z >= 0.03)
        c_pad = (b_pad_err <= 0.15)
        c_realign = (0 <= realign_cnt <= MAX_REALIGN)

        all_ok = c_done and c_push and c_lift and c_pad and c_realign

        print(f'\n  --- {LABEL} Metrikleri ---', flush=True)
        print(f'  Durum sırası: {[s for _, s in node.state_history]}', flush=True)
        print(f'  Görev son durumu: {node.state} (kriter: DONE) -> {"OK" if c_done else "FAIL"}', flush=True)
        print(
            f'  Kaldırma öncesi itilme: {pre_push:.4f} m (kriter: <=0.030 m) -> {"OK" if c_push else "FAIL"} '
            f'| tepe={push_detail}',
            flush=True,
        )
        print(f'  max_pallet_z: {max_z:.4f} m (kriter: >=0.030 m) -> {"OK" if c_lift else "FAIL"}', flush=True)
        print(
            f'  B_pad_err: {b_pad_err:.4f} m (kriter: <=0.150 m) -> {"OK" if c_pad else "FAIL"} '
            f'| pal_end=({pal_end[0]:.3f}, {pal_end[1]:.3f}, z={pal_end[2]:.4f})',
            flush=True,
        )
        print(
            f'  realign sayısı: {realign_cnt} (kriter: <={MAX_REALIGN}) -> {"OK" if c_realign else "FAIL"}',
            flush=True,
        )
        print(
            f'  Ek tanı: bot_end=({bot_end[0]:.3f}, {bot_end[1]:.3f}), '
            f'max_gt_tilt={math.degrees(max_gt_tilt):.2f}°, max_imu_tilt={math.degrees(node.max_imu_tilt):.2f}°',
            flush=True,
        )

        # Mission logundan ilgili satırları (FAIL veya REALIGN) özetle
        if not all_ok:
            try:
                with open(SIM_LOG, 'r', encoding='utf-8', errors='replace') as lf:
                    lines = [ln.strip() for ln in lf if 'forklift_mission_node' in ln]
                print('  --- forklift_mission_node log son 20 satır ---', flush=True)
                for ln in lines[-20:]:
                    print(f'    {ln}', flush=True)
            except OSError:
                pass

        with open(SUMMARY_FILE, 'a', encoding='utf-8') as sf:
            sf.write(
                f'{LABEL}|{"PASS" if all_ok else "FAIL"}|{node.state}|'
                f'{pre_push:.4f}|{max_z:.4f}|{b_pad_err:.4f}|{realign_cnt}|'
                f'{math.degrees(max(max_gt_tilt, node.max_imu_tilt)):.2f}\n'
            )

        return 0 if all_ok else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


sys.exit(main())
PYEOF
  PY_RC=$?
  if [[ "${PY_RC}" -eq 0 ]]; then
    record_pass "${LABEL} (dy=${DY}m, yaw=${YAW_DEG}°): 5/5 kriter PASS"
  else
    record_fail "${LABEL} (dy=${DY}m, yaw=${YAW_DEG}°): kriter ihlali (rc=${PY_RC}, log=${SIM_LOG})"
  fi

  cleanup
done

echo ""
echo "============================================================"
echo "ÖZET TABLO (label | sonuc | state | pre_push[m] | max_z[m] | B_pad_err[m] | realign | max_tilt[deg])"
cat "${SUMMARY_FILE}"
echo "------------------------------------------------------------"
echo "SONUÇ: PASS=${PASS_COUNT}/4, FAIL=${FAIL_COUNT}/4"
echo "============================================================"

if [[ "${FAIL_COUNT}" -eq 0 ]]; then
  exit 0
else
  exit 1
fi
