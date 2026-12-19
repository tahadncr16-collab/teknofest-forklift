#!/usr/bin/env bash
# Amaç: Faz 2.1 ağır yük (5.0 kg) + yükseltilmiş taşıma (fork_carry=0.130 m) + sürpriz engel + /e_stop stres testi.
#       - warehouse_phase2.sdf ve models/aruco_pallet (2 kg) ile mission.yaml (0.100 m) ASLA değişmez!
#       - Test içinde nominal aruco_pallet_0 kaldırılıp aynı (4.80, 0.00, 0.002) pozuna 5.0 kg kütleli,
#         2.5x ölçekli ataletli (ixx=0.09905, iyy=0.09188, izz=0.15418, CoG z=0.100) SDF palet spawn edilir.
#       - sim.launch.py mission_params_file:=... ile YALNIZCA bu testte fork_carry: 0.130 uygulanır.
#         (Not: 0.160 m değerinde cargo_top_z≈0.319 m > LiDAR z=0.300 m olduğu için kendi kutusu
#          taramayı kesip collision_monitor'ü kilitler; 0.130 m ile cargo_top_z≈0.289 m < 0.300 m kalır.)
#       - TRANSPORT sırasında:
#         1) Haritasız sürpriz engel (2.0, 0.90) spawn edilir
#         2) Hareket halindeyken 1.5 s boyunca /e_stop=true ani fren uygulanır (stop_dist <= 0.12 m)
#       - Kabul kriterleri:
#         1) Görev DONE
#         2) Tüm tur boyunca |pitch|, |roll| < 5° (0.087266 rad) — GT ve /imu/data ayrı ayrı
#         3) TRANSPORT boyunca (ani fren dahil) palet çatal göreli kayması <= 0.02 m (2 cm)
#         4) TRANSPORT boyunca min_pallet_z >= 0.03 m (3 cm)
#         5) /e_stop duruş mesafesi <= 0.12 m
#       - Ek gözlem: fork_carry=0.130 iken cargo_box üstü z ≈ 0.289 m olduğundan LiDAR (z=0.300 m) taraması raporlanır.
# Sahibi: qa-bringup-engineer
# Kontrat: docs/INTERFACES.md §2, §3, §4, §5, §6, §7, §8; docs/DECISIONS.md D-011, D-013; AGENTS.md §3, §5, §6

set -u

# --- Yapılandırma ve izolasyon ---
# Kritik: Kullanıcının ROS_DOMAIN_ID=0 simülasyonuna asla dokunma!
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}"
export GZ_PARTITION="${GZ_PARTITION:-qa}"

SIM_LOG="/tmp/phase2_loaded_stress_sim_${ROS_DOMAIN_ID}.log"
SPAWN_LOG="/tmp/phase2_loaded_stress_spawn_${ROS_DOMAIN_ID}.log"
PALLET_5KG_SDF="/tmp/aruco_pallet_5kg_${ROS_DOMAIN_ID}.sdf"
MISSION_OVERRIDE_YAML="/tmp/mission_loaded_stress_${ROS_DOMAIN_ID}.yaml"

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
echo "TEKNOFEST Forklift Faz 2.1 Ağır Yük (5 kg) + fork_carry=0.130 Stres Testi"
echo "WS: ${WS_DIR} | ROS_DOMAIN_ID=${ROS_DOMAIN_ID} | GZ_PARTITION=${GZ_PARTITION}"
echo "============================================================"

# 1. Geçici mission override YAML (YALNIZCA bu testte fork_carry=0.130; cargo_top≈0.289 m < LiDAR 0.300 m)
python3 - <<PYEOF
from pathlib import Path
src = Path('${WS_DIR}/src/robot_mission/config/mission.yaml').read_text(encoding='utf-8')
assert 'fork_carry: 0.100' in src, 'mission.yaml içinde fork_carry: 0.100 bulunamadı!'
dst = src.replace('fork_carry: 0.100', 'fork_carry: 0.130', 1)
Path('${MISSION_OVERRIDE_YAML}').write_text(dst, encoding='utf-8')
print('  Mission override yazıldı: ${MISSION_OVERRIDE_YAML} (fork_carry: 0.130)')
PYEOF
if [[ $? -ne 0 ]]; then
  record_fail "Geçici mission override YAML oluşturulamadı"
  exit 1
fi

# 2. Geçici 5.0 kg ArUco palet SDF şablonu (nominal model.sdf ile birebir aynı geometri, sürtünme ve doku;
#    yalnızca kütle 5.0 kg ve 2.5x ölçekli atalet tensörü)
cat > "${PALLET_5KG_SDF}" <<'SDFEOF'
<?xml version="1.0"?>
<sdf version="1.9">
  <model name="aruco_pallet_5kg">
    <static>false</static>
    <link name="pallet_link">
      <!-- 5.0 kg ağır yük testi: nominal 2.0 kg ataletinin 2.5x ölçekli karşılığı, CoG z=0.100 m -->
      <inertial>
        <pose>0.0 0.0 0.100 0 0 0</pose>
        <mass>5.0</mass>
        <inertia>
          <ixx>0.09905</ixx>
          <ixy>0.0</ixy>
          <ixz>0.0</ixz>
          <iyy>0.09188</iyy>
          <iyz>0.0</iyz>
          <izz>0.15418</izz>
        </inertia>
      </inertial>

      <!-- Sol ayak -->
      <collision name="stringer_left_collision">
        <pose>0.0 0.195 0.0375 0 0 0</pose>
        <geometry><box><size>0.42 0.05 0.075</size></box></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>
      <visual name="stringer_left_visual">
        <pose>0.0 0.195 0.0375 0 0 0</pose>
        <geometry><box><size>0.42 0.05 0.075</size></box></geometry>
        <material>
          <ambient>0.52 0.36 0.20 1</ambient>
          <diffuse>0.65 0.46 0.26 1</diffuse>
          <specular>0.05 0.05 0.05 1</specular>
        </material>
      </visual>

      <!-- Orta ayak -->
      <collision name="stringer_center_collision">
        <pose>0.0 0.0 0.0375 0 0 0</pose>
        <geometry><box><size>0.42 0.06 0.075</size></box></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>
      <visual name="stringer_center_visual">
        <pose>0.0 0.0 0.0375 0 0 0</pose>
        <geometry><box><size>0.42 0.06 0.075</size></box></geometry>
        <material>
          <ambient>0.52 0.36 0.20 1</ambient>
          <diffuse>0.65 0.46 0.26 1</diffuse>
          <specular>0.05 0.05 0.05 1</specular>
        </material>
      </visual>

      <!-- Sağ ayak -->
      <collision name="stringer_right_collision">
        <pose>0.0 -0.195 0.0375 0 0 0</pose>
        <geometry><box><size>0.42 0.05 0.075</size></box></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>
      <visual name="stringer_right_visual">
        <pose>0.0 -0.195 0.0375 0 0 0</pose>
        <geometry><box><size>0.42 0.05 0.075</size></box></geometry>
        <material>
          <ambient>0.52 0.36 0.20 1</ambient>
          <diffuse>0.65 0.46 0.26 1</diffuse>
          <specular>0.05 0.05 0.05 1</specular>
        </material>
      </visual>

      <!-- Üst tabla -->
      <collision name="top_deck_collision">
        <pose>0.0 0.0 0.0825 0 0 0</pose>
        <geometry><box><size>0.42 0.44 0.015</size></box></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>
      <visual name="top_deck_visual">
        <pose>0.0 0.0 0.0825 0 0 0</pose>
        <geometry><box><size>0.42 0.44 0.015</size></box></geometry>
        <material>
          <ambient>0.58 0.42 0.24 1</ambient>
          <diffuse>0.72 0.53 0.30 1</diffuse>
          <specular>0.05 0.05 0.05 1</specular>
        </material>
      </visual>

      <!-- Yük kutusu (koyu kırmızımsı ton: 5 kg ağır yükü görsel olarak ayırt etmek için) -->
      <collision name="cargo_box_collision">
        <pose>0.0 0.0 0.150 0 0 0</pose>
        <geometry><box><size>0.36 0.38 0.12</size></box></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>
      <visual name="cargo_box_visual">
        <pose>0.0 0.0 0.150 0 0 0</pose>
        <geometry><box><size>0.36 0.38 0.12</size></box></geometry>
        <material>
          <ambient>0.62 0.36 0.24 1</ambient>
          <diffuse>0.78 0.44 0.28 1</diffuse>
          <specular>0.05 0.05 0.05 1</specular>
        </material>
      </visual>

      <!-- Ön yüz ArUco ID 0 paneli -->
      <collision name="aruco_backing_collision">
        <pose>-0.195 0.0 0.150 0 0 0</pose>
        <geometry><box><size>0.030 0.12 0.12</size></box></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>
      <visual name="aruco_backing_visual">
        <pose>-0.195 0.0 0.150 0 0 0</pose>
        <geometry><box><size>0.030 0.12 0.12</size></box></geometry>
        <material>
          <ambient>0.95 0.95 0.95 1</ambient>
          <diffuse>0.98 0.98 0.98 1</diffuse>
          <specular>0.0 0.0 0.0 1</specular>
        </material>
      </visual>

      <visual name="aruco_marker_visual">
        <pose>-0.211 0.0 0.150 1.57079632679 0.0 -1.57079632679</pose>
        <cast_shadows>false</cast_shadows>
        <geometry>
          <plane>
            <normal>0 0 1</normal>
            <size>0.11905 0.11905</size>
          </plane>
        </geometry>
        <material>
          <ambient>0.90 0.90 0.90 1</ambient>
          <diffuse>1.0 1.0 1.0 1</diffuse>
          <specular>0.0 0.0 0.0 1</specular>
          <pbr>
            <metal>
              <albedo_map>model://aruco_pallet/materials/textures/aruco_0.png</albedo_map>
              <roughness>0.95</roughness>
              <metalness>0.0</metalness>
            </metal>
          </pbr>
        </material>
      </visual>
    </link>
  </model>
</sdf>
SDFEOF

# 3. Headless simülasyon başlatma (fork_carry=0.130 override ile)
echo ""
echo "=== 1. sim.launch.py (warehouse_phase2 + mission_params_file fork_carry=0.130) ==="
setsid ros2 launch robot_bringup sim.launch.py \
  nav_mode:=nav \
  world:=warehouse_phase2.sdf \
  enable_perception:=true \
  enable_mission:=true \
  mission_params_file:="${MISSION_OVERRIDE_YAML}" \
  headless:=true \
  rviz:=false > "${SIM_LOG}" 2>&1 &
SIM_PGID=$!
echo "  Simülasyon başlatıldı (PGID=${SIM_PGID}), Nav2 bekleniyor..."

READY=0
for i in $(seq 1 15); do
  sleep 5
  if ! kill -0 "${SIM_PGID}" 2>/dev/null; then
    echo "  HATA: Simülasyon erken kapandı. Log sonu:"
    tail -n 35 "${SIM_LOG}"
    record_fail "sim.launch.py erken sonlandı"
    exit 1
  fi
  BT_STATE="$(timeout 5 ros2 lifecycle get /bt_navigator 2>/dev/null || true)"
  AMCL_STATE="$(timeout 5 ros2 lifecycle get /amcl 2>/dev/null || true)"
  if echo "${BT_STATE}" | grep -q "active \[3\]" && echo "${AMCL_STATE}" | grep -q "active \[3\]"; then
    READY=1
    echo "  Nav2 çekirdek düğümleri aktif (~$((i * 5)) sn)."
    break
  fi
done
if [[ "${READY}" -eq 1 ]]; then
  record_pass "sim.launch.py ayakta ve Nav2 aktif (mission_params_file override)"
else
  record_fail "Nav2 75 sn içinde aktif olmadı (${SIM_LOG})"
  exit 1
fi

# fork_carry=0.130 parametresinin gerçekten yüklendiğini doğrula
FORK_CARRY_VAL="$(timeout 8 ros2 param get /forklift_mission_node fork_carry 2>&1 || true)"
echo "  /forklift_mission_node fork_carry: $(echo "${FORK_CARRY_VAL}" | tr '\n' ' ')"
if echo "${FORK_CARRY_VAL}" | grep -q "0.13"; then
  record_pass "fork_carry override doğrulandı (${FORK_CARRY_VAL})"
else
  record_fail "fork_carry 0.130 olarak yüklenmedi (${FORK_CARRY_VAL})"
fi

# 4. Nominal 2 kg paleti kaldırıp 5.0 kg paleti aynı pozisyona spawn et
echo ""
echo "=== 2. Nominal aruco_pallet_0 (2 kg) kaldırılıyor -> 5.0 kg palet spawn ==="
REM_OUT="$(timeout 10 gz service -s /world/warehouse_phase2/remove \
  --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 5000 \
  --req 'name: "aruco_pallet_0" type: MODEL' 2>&1 || true)"
echo "  remove yanıtı: $(echo "${REM_OUT}" | tr '\n' ' ')"
if echo "${REM_OUT}" | grep -q "data: true"; then
  record_pass "Nominal aruco_pallet_0 (2 kg) kaldırıldı"
else
  record_fail "Nominal aruco_pallet_0 kaldırılamadı (${REM_OUT})"
  exit 1
fi

sleep 1.0

ros2 run ros_gz_sim create \
  -world warehouse_phase2 \
  -name aruco_pallet_0 \
  -x 4.80 -y 0.00 -z 0.002 \
  -file "${PALLET_5KG_SDF}" > "${SPAWN_LOG}" 2>&1
CREATE_RC=$?
cat "${SPAWN_LOG}" | tail -n 10
if [[ "${CREATE_RC}" -eq 0 ]]; then
  record_pass "5.0 kg test paleti (aruco_pallet_0) spawn edildi"
else
  record_fail "5.0 kg test paleti spawn başarısız (rc=${CREATE_RC})"
  exit 1
fi

sleep 1.5

# 5. Görev + Sürpriz Engel + /e_stop + GT/IMU/LiDAR Doğrulama
echo ""
echo "=== 3. Ağır yük A→B görevi + sürpriz engel + 1.5 s /e_stop + LiDAR gözlemi ==="
SPAWN_LOG="${SPAWN_LOG}" python3 - <<'PYEOF'
import math
import os
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

PALLET_NAME = 'aruco_pallet_0'
BOT_NAME = 'forklift_bot'
DROP_PAD_XY = (0.50, 2.20)
FORK_JOINT_NAME = 'fork_carriage_joint'
MISSION_TIMEOUT_WALL_SEC = 210.0

MAX_TILT_RAD = math.radians(5.0)  # 0.087266 rad
MAX_SLIP_M = 0.02
MIN_TRANSPORT_Z_M = 0.03
MAX_ESTOP_STOP_DIST_M = 0.12

SURPRISE_BOX_XY = (2.00, 0.90)
SURPRISE_BOX_SDF = """
<sdf version="1.9">
  <model name="dynamic_surprise_box">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <geometry><box><size>0.35 0.35 0.80</size></box></geometry>
      </collision>
      <visual name="visual">
        <geometry><box><size>0.35 0.35 0.80</size></box></geometry>
        <material>
          <ambient>0.85 0.15 0.15 1</ambient>
          <diffuse>0.95 0.20 0.20 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>
""".strip()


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


def world_to_body_xy(bot, pal):
    rx, ry, _, _, _, ryaw, _ = bot
    px, py, _, _, _, _, _ = pal
    dx = px - rx
    dy = py - ry
    rel_x = dx * math.cos(ryaw) + dy * math.sin(ryaw)
    rel_y = -dx * math.sin(ryaw) + dy * math.cos(ryaw)
    return rel_x, rel_y


class StressGtMonitor:
    """50 Hz Gazebo GT: tüm tur eğim, TRANSPORT palet z ve çatal üstü göreli kayma."""

    def __init__(self, world_name: str = 'warehouse_phase2'):
        self._lock = threading.Lock()
        self._poses = {}
        self._prev_bot = None
        self.bot_speed_gt = 0.0

        self.tracking = False
        self.in_transport = False
        self.max_gt_tilt = 0.0
        self.max_gt_roll = 0.0
        self.max_gt_pitch = 0.0
        self.max_pallet_z = -1.0

        self.transport_ref_rel = None
        self.transport_min_z = 999.0
        self.transport_max_z = -1.0
        self.transport_max_slip = 0.0
        self.transport_slip_peak = None
        self.transport_samples = 0

        self.estop_active = False
        self.estop_max_slip = 0.0

        self._node = GzNode()
        topic = f'/world/{world_name}/dynamic_pose/info'
        if not self._node.subscribe(Pose_V, topic, self._cb):
            raise RuntimeError(f'Gazebo topic aboneliği başarısız: {topic}')

    def _cb(self, msg: Pose_V):
        now = time.monotonic()
        with self._lock:
            for p in msg.pose:
                if p.name in (BOT_NAME, PALLET_NAME):
                    r, pi, y = quat_to_rpy(p.orientation)
                    tup = (p.position.x, p.position.y, p.position.z, r, pi, y, now)
                    self._poses[p.name] = tup
                    if p.name == BOT_NAME:
                        if self._prev_bot is not None:
                            dt = now - self._prev_bot[6]
                            if dt >= 0.05:
                                dist = math.hypot(tup[0] - self._prev_bot[0], tup[1] - self._prev_bot[1])
                                self.bot_speed_gt = dist / dt
                                self._prev_bot = tup
                        else:
                            self._prev_bot = tup

            if not self.tracking:
                return

            bot = self._poses.get(BOT_NAME)
            pal = self._poses.get(PALLET_NAME)
            if bot is not None:
                ar, ap = abs(bot[3]), abs(bot[4])
                if ar > self.max_gt_roll:
                    self.max_gt_roll = ar
                if ap > self.max_gt_pitch:
                    self.max_gt_pitch = ap
                t = max(ar, ap)
                if t > self.max_gt_tilt:
                    self.max_gt_tilt = t

            if pal is not None and pal[2] > self.max_pallet_z:
                self.max_pallet_z = pal[2]

            if self.in_transport and bot is not None and pal is not None:
                self.transport_samples += 1
                pz = pal[2]
                if pz < self.transport_min_z:
                    self.transport_min_z = pz
                if pz > self.transport_max_z:
                    self.transport_max_z = pz

                rel_x, rel_y = world_to_body_xy(bot, pal)
                if self.transport_ref_rel is None:
                    self.transport_ref_rel = (rel_x, rel_y)
                else:
                    slip = math.hypot(rel_x - self.transport_ref_rel[0], rel_y - self.transport_ref_rel[1])
                    if slip > self.transport_max_slip:
                        self.transport_max_slip = slip
                        self.transport_slip_peak = (
                            rel_x - self.transport_ref_rel[0],
                            rel_y - self.transport_ref_rel[1],
                            pz,
                            self.estop_active,
                        )
                    if self.estop_active and slip > self.estop_max_slip:
                        self.estop_max_slip = slip

    def get(self, name: str):
        with self._lock:
            return self._poses.get(name)

    def get_speed(self) -> float:
        with self._lock:
            return self.bot_speed_gt

    def start_tracking(self):
        with self._lock:
            self.tracking = True

    def set_transport(self, active: bool):
        with self._lock:
            self.in_transport = active

    def set_estop(self, active: bool):
        with self._lock:
            self.estop_active = active

    def summary(self):
        with self._lock:
            return {
                'max_gt_tilt': self.max_gt_tilt,
                'max_gt_roll': self.max_gt_roll,
                'max_gt_pitch': self.max_gt_pitch,
                'max_pallet_z': self.max_pallet_z,
                'transport_ref_rel': self.transport_ref_rel,
                'transport_min_z': self.transport_min_z,
                'transport_max_z': self.transport_max_z,
                'transport_max_slip': self.transport_max_slip,
                'transport_slip_peak': self.transport_slip_peak,
                'transport_samples': self.transport_samples,
                'estop_max_slip': self.estop_max_slip,
            }


class StressMissionNode(Node):
    def __init__(self, gt: StressGtMonitor):
        super().__init__(
            'phase2_loaded_stress_qa',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
        )
        self.gt = gt
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.estop_pub = self.create_publisher(Bool, '/e_stop', 10)
        self.start_cli = self.create_client(Trigger, '/mission/start_pick_place')

        self.state = 'UNKNOWN'
        self.state_history = []
        self.t0_wall = time.monotonic()
        self.transport_enter_wall = None
        self.transport_start_bot_xy = None
        self.fork_pos = None
        self.odom_pose = None
        self.odom_lin_x = 0.0

        self.max_imu_tilt = 0.0
        self.max_imu_roll = 0.0
        self.max_imu_pitch = 0.0

        # LiDAR gözlem sayaçları (fork_carry=0.130 iken cargo_box üstü z≈0.289 m, LiDAR z=0.300 m)
        self.scan_front_min_transport = float('inf')
        self.scan_close_035_hits = 0
        self.scan_close_045_hits = 0
        self.scan_transport_msgs = 0

        self.create_subscription(String, '/mission/state', self._state_cb, 10)
        self.create_subscription(JointState, '/joint_states', self._joint_cb, 20)
        self.create_subscription(Imu, '/imu/data', self._imu_cb, 50)
        self.create_subscription(Odometry, '/odometry/filtered', self._odom_cb, 20)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)

    def _elapsed(self):
        return time.monotonic() - self.t0_wall

    def _state_cb(self, msg: String):
        new_state = msg.data.strip()
        if new_state != self.state:
            print(f'  [STATE {self._elapsed():6.2f}s] {self.state} -> {new_state}', flush=True)
            self.state = new_state
            self.state_history.append((self._elapsed(), new_state))
            if new_state == 'TRANSPORT':
                self.gt.set_transport(True)
                self.transport_enter_wall = time.monotonic()
                bot = self.gt.get(BOT_NAME)
                if bot is not None:
                    self.transport_start_bot_xy = (bot[0], bot[1])
            else:
                self.gt.set_transport(False)

    def _joint_cb(self, msg: JointState):
        try:
            idx = msg.name.index(FORK_JOINT_NAME)
            self.fork_pos = msg.position[idx]
        except (ValueError, IndexError):
            pass

    def _odom_cb(self, msg: Odometry):
        self.odom_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.odom_lin_x = msg.twist.twist.linear.x

    def _imu_cb(self, msg: Imu):
        if not self.gt.tracking:
            return
        r, pi, _ = quat_to_rpy(msg.orientation)
        ar, ap = abs(r), abs(pi)
        if ar > self.max_imu_roll:
            self.max_imu_roll = ar
        if ap > self.max_imu_pitch:
            self.max_imu_pitch = ap
        t = max(ar, ap)
        if t > self.max_imu_tilt:
            self.max_imu_tilt = t

    def _scan_cb(self, msg: LaserScan):
        if self.state != 'TRANSPORT':
            return
        self.scan_transport_msgs += 1
        ang = msg.angle_min
        front_min = float('inf')
        for r in msg.ranges:
            if abs(ang) <= math.radians(35.0) and math.isfinite(r) and r >= msg.range_min:
                if r < front_min:
                    front_min = r
                if r < 0.35:
                    self.scan_close_035_hits += 1
                if r < 0.45:
                    self.scan_close_045_hits += 1
            ang += msg.angle_increment
        if front_min < self.scan_front_min_transport:
            self.scan_front_min_transport = front_min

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

    def spawn_surprise_box(self):
        spawn_log = os.environ.get('SPAWN_LOG', '/tmp/phase2_loaded_stress_spawn.log')
        cmd = [
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-world', 'warehouse_phase2',
            '-name', 'dynamic_surprise_box',
            '-x', str(SURPRISE_BOX_XY[0]),
            '-y', str(SURPRISE_BOX_XY[1]),
            '-z', '0.40',
            '-string', SURPRISE_BOX_SDF,
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=20)
        with open(spawn_log, 'a', encoding='utf-8') as f:
            f.write('\n--- dynamic_surprise_box ---\n' + res.stdout + '\n' + res.stderr)
        return res.returncode == 0, res.stderr.strip()[:200]


def check(name: str, ok: bool, detail: str, results: list):
    tag = 'PASS' if ok else 'FAIL'
    print(f'[{tag}] {name}: {detail}', flush=True)
    results.append((name, ok, detail))


def main():
    results = []
    gt = StressGtMonitor('warehouse_phase2')
    rclpy.init()
    node = StressMissionNode(gt)
    try:
        # 5 kg paletin GT akışında göründüğünü ve zemine oturduğunu doğrula
        deadline = time.monotonic() + 10.0
        pal0 = None
        while time.monotonic() < deadline:
            p = gt.get(PALLET_NAME)
            b = gt.get(BOT_NAME)
            if p is not None and b is not None and abs(p[2]) <= 0.015:
                pal0 = p
                break
            rclpy.spin_once(node, timeout_sec=0.05)

        if pal0 is None:
            check('5 kg palet GT doğrulama', False, f'aruco_pallet_0 GT yok veya oturmadı: {gt.get(PALLET_NAME)}', results)
            return 1

        print(
            f'  GT başlangıç (5 kg palet): ({pal0[0]:.3f}, {pal0[1]:.3f}, z={pal0[2]:.4f})',
            flush=True,
        )

        node.publish_initial_pose(0.0, 0.0, 0.0)
        node.spin_for(1.5)

        gt.start_tracking()
        srv_ok, srv_msg = node.call_start_mission()
        check('Görev başlatma servisi', srv_ok, f'success={srv_ok}, msg={srv_msg}', results)
        if not srv_ok:
            return 1

        box_spawned = False
        box_spawn_info = 'SPAWN_EDILMEDI'
        estop_done = False
        estop_stop_dist_gt = None
        estop_stop_dist_odom = None
        estop_trigger_speed = None

        mission_deadline = time.monotonic() + MISSION_TIMEOUT_WALL_SEC
        while time.monotonic() < mission_deadline:
            rclpy.spin_once(node, timeout_sec=0.02)

            if node.state == 'TRANSPORT':
                bot = gt.get(BOT_NAME)
                elapsed_t = time.monotonic() - (node.transport_enter_wall or time.monotonic())
                moved_t = 0.0
                if bot is not None and node.transport_start_bot_xy is not None:
                    moved_t = math.hypot(
                        bot[0] - node.transport_start_bot_xy[0],
                        bot[1] - node.transport_start_bot_xy[1],
                    )

                # 1) Haritasız sürpriz engel spawn (robot rotanın başındayken, üstüne düşmeyecek mesafede)
                if not box_spawned and bot is not None and elapsed_t >= 1.5:
                    dist_to_box = math.hypot(bot[0] - SURPRISE_BOX_XY[0], bot[1] - SURPRISE_BOX_XY[1])
                    if dist_to_box >= 1.10:
                        ok_b, err_b = node.spawn_surprise_box()
                        box_spawned = True
                        box_spawn_info = (
                            f'ok={ok_b}, pos={SURPRISE_BOX_XY}, bot_at_spawn=({bot[0]:.2f},{bot[1]:.2f}), '
                            f'dist={dist_to_box:.2f}m' + ('' if ok_b else f', err={err_b}')
                        )
                        print(f'  [SURPRISE BOX] {box_spawn_info}', flush=True)

                # 2) Hareket halindeyken 1.5 s /e_stop=true ani fren testi
                spd_gt = gt.get_speed()
                if (
                    box_spawned
                    and not estop_done
                    and bot is not None
                    and moved_t >= 0.55
                    and (spd_gt >= 0.08 or abs(node.odom_lin_x) >= 0.08)
                ):
                    estop_trigger_speed = max(spd_gt, abs(node.odom_lin_x))
                    pos0_gt = (bot[0], bot[1])
                    pos0_odom = node.odom_pose
                    print(
                        f'  [E-STOP] Tetikleniyor @ bot=({pos0_gt[0]:.3f}, {pos0_gt[1]:.3f}), '
                        f'moved_in_transport={moved_t:.2f}m, v_gt={spd_gt:.3f}m/s, v_odom={node.odom_lin_x:.3f}m/s',
                        flush=True,
                    )
                    gt.set_estop(True)
                    hold_end = time.monotonic() + 1.5
                    while time.monotonic() < hold_end:
                        node.estop_pub.publish(Bool(data=True))
                        rclpy.spin_once(node, timeout_sec=0.05)

                    bot1 = gt.get(BOT_NAME)
                    pos1_gt = (bot1[0], bot1[1]) if bot1 else pos0_gt
                    estop_stop_dist_gt = math.hypot(pos1_gt[0] - pos0_gt[0], pos1_gt[1] - pos0_gt[1])
                    if pos0_odom is not None and node.odom_pose is not None:
                        estop_stop_dist_odom = math.hypot(
                            node.odom_pose[0] - pos0_odom[0],
                            node.odom_pose[1] - pos0_odom[1],
                        )
                    gt.set_estop(False)

                    # Kilidi bırak (20 Hz x 0.5 s)
                    rel_end = time.monotonic() + 0.5
                    while time.monotonic() < rel_end:
                        node.estop_pub.publish(Bool(data=False))
                        rclpy.spin_once(node, timeout_sec=0.05)

                    estop_done = True
                    print(
                        f'  [E-STOP] Bırakıldı: stop_dist_gt={estop_stop_dist_gt:.4f}m, '
                        f'stop_dist_odom={estop_stop_dist_odom}, fork_pos={node.fork_pos:.4f}m',
                        flush=True,
                    )

            if node.state in ('DONE', 'FAILED'):
                break

        node.spin_for(1.0)
        s = gt.summary()
        pal_end = gt.get(PALLET_NAME)
        bot_end = gt.get(BOT_NAME)
        b_pad_err = math.hypot(pal_end[0] - DROP_PAD_XY[0], pal_end[1] - DROP_PAD_XY[1]) if pal_end else 99.0

        print('\n--- Ağır Yük (5 kg) + fork_carry=0.130 Stres Özeti ---', flush=True)
        print(f'  Durum sırası: {[st for _, st in node.state_history]}', flush=True)
        print(f'  Toplam süre: {node._elapsed():.2f} s', flush=True)
        print(f'  Sürpriz engel: {box_spawn_info}', flush=True)
        print(
            f'  LiDAR gözlemi (TRANSPORT, fork_carry=0.130 -> cargo_top_z≈{s["transport_max_z"]+0.210:.3f}m, '
            f'LiDAR z=0.300m): msgs={node.scan_transport_msgs}, '
            f'front_min={node.scan_front_min_transport:.3f}m, '
            f'hits<0.35m={node.scan_close_035_hits}, hits<0.45m={node.scan_close_045_hits}',
            flush=True,
        )
        print(
            f'  Ek bilgi: max_pallet_z={s["max_pallet_z"]:.4f}m, '
            f'B_pad_err={b_pad_err:.4f}m, pal_end=({pal_end[0]:.3f}, {pal_end[1]:.3f}, z={pal_end[2]:.4f}), '
            f'bot_end=({bot_end[0]:.3f}, {bot_end[1]:.3f})',
            flush=True,
        )

        # Kabul Kriteri 1: Görev DONE
        check('Görev DONE', node.state == 'DONE', f'state={node.state}', results)

        # Kabul Kriteri 2: Tüm tur boyunca |pitch|, |roll| < 5° (GT ve IMU ayrı ayrı)
        gt_tilt_ok = (s['max_gt_tilt'] < MAX_TILT_RAD)
        imu_tilt_ok = (node.max_imu_tilt < MAX_TILT_RAD)
        check(
            'GT eğim (<5°)',
            gt_tilt_ok,
            f'max_roll={math.degrees(s["max_gt_roll"]):.2f}°, '
            f'max_pitch={math.degrees(s["max_gt_pitch"]):.2f}° '
            f'(max={s["max_gt_tilt"]:.4f}rad / {math.degrees(s["max_gt_tilt"]):.2f}°, limit<5.0°)',
            results,
        )
        check(
            'IMU eğim (<5°)',
            imu_tilt_ok,
            f'max_roll={math.degrees(node.max_imu_roll):.2f}°, '
            f'max_pitch={math.degrees(node.max_imu_pitch):.2f}° '
            f'(max={node.max_imu_tilt:.4f}rad / {math.degrees(node.max_imu_tilt):.2f}°, limit<5.0°)',
            results,
        )

        # Kabul Kriteri 3: TRANSPORT boyunca (ani fren dahil) çatal göreli kayması <= 0.02 m
        slip_ok = (s['transport_samples'] > 0) and (s['transport_max_slip'] <= MAX_SLIP_M)
        check(
            'Palet göreli kayma (TRANSPORT <=0.02 m)',
            slip_ok,
            f'max_slip={s["transport_max_slip"]:.4f}m (limit<=0.02m), '
            f'estop_max_slip={s["estop_max_slip"]:.4f}m, '
            f'ref_rel={s["transport_ref_rel"]}, peak={s["transport_slip_peak"]}, n={s["transport_samples"]}',
            results,
        )

        # Kabul Kriteri 4: Palet düşmez (min_pallet_z >= 0.03 m)
        z_ok = (s['transport_samples'] > 0) and (s['transport_min_z'] >= MIN_TRANSPORT_Z_M)
        check(
            'TRANSPORT min_pallet_z (>=0.03 m)',
            z_ok,
            f'min_z={s["transport_min_z"]:.4f}m, max_z={s["transport_max_z"]:.4f}m (limit>=0.03m)',
            results,
        )

        # Kabul Kriteri 5: /e_stop duruş mesafesi <= 0.12 m
        if estop_done and estop_stop_dist_gt is not None:
            es_ok = (estop_stop_dist_gt <= MAX_ESTOP_STOP_DIST_M)
            check(
                '/e_stop duruş mesafesi (<=0.12 m)',
                es_ok,
                f'stop_dist_gt={estop_stop_dist_gt:.4f}m (limit<=0.12m), '
                f'stop_dist_odom={estop_stop_dist_odom}, trigger_v={estop_trigger_speed:.3f}m/s',
                results,
            )
        else:
            check('/e_stop duruş mesafesi (<=0.12 m)', False, 'TRANSPORT sırasında /e_stop tetiklenemedi', results)

        failed = [r for r in results if not r[1]]
        return 0 if not failed else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


sys.exit(main())
PYEOF
PY_RC=$?
if [[ "${PY_RC}" -eq 0 ]]; then
  record_pass "Ağır yük (5 kg) + fork_carry=0.130 + sürpriz engel + /e_stop stres testi PASS"
else
  record_fail "Ağır yük stres testi başarısız (rc=${PY_RC}, log=${SIM_LOG})"
fi

echo ""
echo "============================================================"
echo "SONUÇ: PASS=${PASS_COUNT}, FAIL=${FAIL_COUNT}"
echo "Sim log: ${SIM_LOG} | Spawn log: ${SPAWN_LOG}"
echo "============================================================"

if [[ "${FAIL_COUNT}" -eq 0 ]]; then
  exit 0
else
  exit 1
fi
