#!/usr/bin/env python3
"""
Amaç: Faz 2 otonom forklift (A→B palet alma, ArUco + RGB-D algılama, PID visual docking,
      gerçek temas fiziğiyle kaldırma, yüklü taşıma ve yeşil B pedine bırakma) simülasyonunda
      harita önizlemesi, başlangıç çok açılı çekimler, ALIGN_AND_DOCK algılama/RViz2,
      LIFT_AND_BACKOUT/TRANSPORT yüklü taşıma yakın çekimleri + RViz2 ve DONE bırakma/geri
      çekilme kanıt PNG'lerini PGID/PID izolasyonu ile otomatik yakalar.
Sahibi: visual-inspector
Kontrat: docs/INTERFACES.md §2, §3, §4 (/perception/*, /mission/*, /joint_states, /imu/data,
         /plan, /lookahead_collision_arc), §6 (warehouse_phase2, forklift_bot, aruco_pallet_0),
         §7 (ROS_DOMAIN_ID=14, GZ_PARTITION=visual); docs/DECISIONS.md (D-013);
         .agents/skills/visual-inspection/SKILL.md
"""

import argparse
import datetime
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Dict, Optional, Tuple

import cv2
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, Imu, JointState
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger

from capture import (
    capture_pose,
    capture_rviz_screenshot,
    ros_image_to_bgr,
    spawn_inspector_camera,
)
from capture_nav import export_map_preview, quat_to_yaw, yaw_to_quaternion


# Kontrat §2 & §6 sabitleri
FORK_JOINT_NAME = "fork_carriage_joint"
PALLET_MODEL_NAME = "aruco_pallet_0"
ROBOT_MODEL_NAME = "forklift_bot"
DROP_PAD_XY = (0.50, 2.20)
PALLET_START_XY = (4.80, 0.00)


def quat_to_rpy(qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float]:
    """REP-103 ZYX (roll, pitch, yaw) açılarını (rad) hesaplar."""
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def robot_rel_to_world(
    rx: float,
    ry: float,
    ryaw: float,
    lx: float,
    ly: float,
    lz: float,
) -> Tuple[float, float, float]:
    """
    Robot yerel koordinatlarındaki (lx ileri, ly sol, lz zemin üstü) noktayı
    dünya koordinatlarına (wx, wy, wz) dönüştürür.
    """
    c = math.cos(ryaw)
    s = math.sin(ryaw)
    wx = rx + lx * c - ly * s
    wy = ry + lx * s + ly * c
    return (wx, wy, lz)


def clamp_inside_warehouse(pos: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """
    Gözlem kamerasının 10x8 m warehouse_phase2 duvarlarının dışına taşmasını önler.
    Duvar iç sınırları: x in [-2.0, +8.0], y in [-4.0, +4.0]; 0.35 m güvenlik payı bırakılır.
    """
    x = max(-1.65, min(7.65, pos[0]))
    y = max(-3.65, min(3.65, pos[1]))
    z = max(0.06, pos[2])
    return (x, y, z)


class GzDualGroundTruth:
    """
    Gazebo /world/<world>/dynamic_pose/info topic'inden forklift_bot ve aruco_pallet_0
    modellerinin gerçek (ground-truth) konum ve yönelimini okur.
    Neden: Yakın plan çatal-palet temas çekimlerinde kamerayı milimetrik olarak robot ve
    palet eksenine hizalamak, ayrıca gerçek kaldırma yüksekliği ve devrilmeme kanıtı toplamak için.
    """

    def __init__(self, world_name: str = "warehouse_phase2") -> None:
        self._lock = threading.Lock()
        self._poses: Dict[str, Tuple[float, float, float, float, float, float, float]] = {}
        self._node = GzNode()
        self._topic = f"/world/{world_name}/dynamic_pose/info"
        if not self._node.subscribe(Pose_V, self._topic, self._cb):
            raise RuntimeError(f"Gazebo GT topic aboneliği başarısız: {self._topic}")

    def _cb(self, msg: Pose_V) -> None:
        now = time.monotonic()
        with self._lock:
            for p in msg.pose:
                if p.name in (ROBOT_MODEL_NAME, PALLET_MODEL_NAME):
                    r, pi, y = quat_to_rpy(
                        p.orientation.x,
                        p.orientation.y,
                        p.orientation.z,
                        p.orientation.w,
                    )
                    self._poses[p.name] = (
                        float(p.position.x),
                        float(p.position.y),
                        float(p.position.z),
                        float(r),
                        float(pi),
                        float(y),
                        now,
                    )

    def get(self, name: str) -> Optional[Tuple[float, float, float, float, float, float, float]]:
        with self._lock:
            return self._poses.get(name)


class Phase2VisualCaptureNode(Node):
    """Faz 2 görev akışı, algılama debug görüntüsü, çatal/IMU telemetrisi ve gözlem kamerası düğümü."""

    def __init__(self, gt: GzDualGroundTruth) -> None:
        super().__init__(
            "visual_inspector_phase2_capture",
            # AGENTS.md §4: simülasyondaki tüm ROS 2 düğümlerinde use_sim_time=true zorunlu
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.gt = gt

        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        reliable_10 = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        amcl_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Görüntü tamponları
        self.inspector_img: Optional[Image] = None
        self.debug_img: Optional[Image] = None

        # Görev ve sensör telemetrisi
        self.mission_state: str = "UNKNOWN"
        self.state_history = []
        self.t0_wall: float = time.monotonic()
        self.latest_amcl: Optional[PoseWithCovarianceStamped] = None
        self.latest_odom: Optional[Odometry] = None
        self.pallet_detected: bool = False
        self.pallet_id: int = -1
        self.latest_pallet_pose: Optional[PoseStamped] = None
        self.fork_pos: Optional[float] = None
        self.plan_count: int = 0
        self.lookahead_arc_count: int = 0

        # Yüklü taşıma kanıt metrikleri
        self.lift_max_fork: float = -1.0
        self.lift_max_pallet_z: float = -1.0
        self.transport_min_pallet_z: Optional[float] = None
        self.transport_max_gt_tilt: float = 0.0
        self.transport_max_imu_tilt: float = 0.0

        # Abonelikler (docs/INTERFACES.md §4)
        self.create_subscription(
            Image, "/inspector_camera/image", self._on_inspector_img, reliable_qos
        )
        self.create_subscription(
            Image, "/perception/debug_image", self._on_debug_img, reliable_qos
        )
        self.create_subscription(
            String, "/mission/state", self._on_mission_state, reliable_10
        )
        self.create_subscription(
            Bool, "/perception/pallet_detected", self._on_pallet_detected, reliable_10
        )
        self.create_subscription(
            Int32, "/perception/pallet_id", self._on_pallet_id, reliable_10
        )
        self.create_subscription(
            PoseStamped, "/perception/pallet_pose", self._on_pallet_pose, reliable_10
        )
        self.create_subscription(
            JointState, "/joint_states", self._on_joint_states, reliable_10
        )
        self.create_subscription(
            Imu, "/imu/data", self._on_imu, sensor_qos
        )
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl, amcl_qos
        )
        self.create_subscription(
            Odometry, "/odometry/filtered", self._on_odom, reliable_qos
        )
        self.create_subscription(
            NavPath, "/plan", self._on_plan, reliable_10
        )
        self.create_subscription(
            NavPath, "/lookahead_collision_arc", self._on_lookahead_arc, reliable_10
        )

        # Yayıncı ve servis istemcisi
        self.initialpose_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10
        )
        self.start_mission_cli = self.create_client(Trigger, "/mission/start_pick_place")

    def _on_inspector_img(self, msg: Image) -> None:
        self.inspector_img = msg

    def _on_debug_img(self, msg: Image) -> None:
        self.debug_img = msg

    def _on_mission_state(self, msg: String) -> None:
        new_state = msg.data.strip()
        if new_state and new_state != self.mission_state:
            elapsed = round(time.monotonic() - self.t0_wall, 2)
            print(f"[STATE {elapsed:6.2f}s] {self.mission_state} -> {new_state}", flush=True)
            self.mission_state = new_state
            self.state_history.append({"t_sec": elapsed, "state": new_state})

    def _on_pallet_detected(self, msg: Bool) -> None:
        self.pallet_detected = bool(msg.data)

    def _on_pallet_id(self, msg: Int32) -> None:
        self.pallet_id = int(msg.data)

    def _on_pallet_pose(self, msg: PoseStamped) -> None:
        self.latest_pallet_pose = msg

    def _on_joint_states(self, msg: JointState) -> None:
        try:
            idx = msg.name.index(FORK_JOINT_NAME)
            self.fork_pos = float(msg.position[idx])
            if self.mission_state == "LIFT_AND_BACKOUT" and self.fork_pos > self.lift_max_fork:
                self.lift_max_fork = self.fork_pos
        except (ValueError, IndexError):
            pass

    def _on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        r, pi, _ = quat_to_rpy(q.x, q.y, q.z, q.w)
        tilt = max(abs(r), abs(pi))
        if self.mission_state == "TRANSPORT" and tilt > self.transport_max_imu_tilt:
            self.transport_max_imu_tilt = tilt

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        self.latest_amcl = msg

    def _on_odom(self, msg: Odometry) -> None:
        self.latest_odom = msg

    def _on_plan(self, _msg: NavPath) -> None:
        self.plan_count += 1

    def _on_lookahead_arc(self, msg: NavPath) -> None:
        if len(msg.poses) > 0:
            self.lookahead_arc_count += 1

    def sample_gt_metrics(self) -> None:
        """Görev sırasında GT kaldırma ve yüklü taşıma metriklerini sürekli örnekler."""
        bot = self.gt.get(ROBOT_MODEL_NAME)
        pal = self.gt.get(PALLET_MODEL_NAME)
        if bot is None or pal is None:
            return
        _, _, _, rroll, rpitch, _, _ = bot
        _, _, pz, _, _, _, _ = pal

        if self.mission_state == "LIFT_AND_BACKOUT":
            if pz > self.lift_max_pallet_z:
                self.lift_max_pallet_z = pz
            if self.fork_pos is not None and self.fork_pos > self.lift_max_fork:
                self.lift_max_fork = self.fork_pos

        if self.mission_state == "TRANSPORT":
            if self.transport_min_pallet_z is None or pz < self.transport_min_pallet_z:
                self.transport_min_pallet_z = pz
            tilt = max(abs(rroll), abs(rpitch))
            if tilt > self.transport_max_gt_tilt:
                self.transport_max_gt_tilt = tilt

    def spin_wait(self, duration_sec: float) -> None:
        """Belirtilen duvar saati süresi boyunca callback'leri ve GT örneklemesini işler."""
        end = time.monotonic() + duration_sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            self.sample_gt_metrics()

    def wait_for_fresh_image(self, attr: str, timeout_sec: float = 10.0) -> Optional[Image]:
        """Önceki kareyi temizleyip taze bir görüntü karesi gelene kadar bekler."""
        setattr(self, attr, None)
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            self.sample_gt_metrics()
            img = getattr(self, attr)
            if img is not None:
                return img
        return None

    def get_robot_pose_gt(self) -> Tuple[float, float, float, float]:
        """Robotun (x, y, z, yaw) konumunu öncelikle Gazebo GT, yoksa AMCL/EKF'den döner."""
        bot = self.gt.get(ROBOT_MODEL_NAME)
        if bot is not None:
            return (bot[0], bot[1], bot[2], bot[5])
        if self.latest_amcl is not None:
            p = self.latest_amcl.pose.pose.position
            q = self.latest_amcl.pose.pose.orientation
            return (float(p.x), float(p.y), float(p.z), quat_to_yaw(q.x, q.y, q.z, q.w))
        if self.latest_odom is not None:
            p = self.latest_odom.pose.pose.position
            q = self.latest_odom.pose.pose.orientation
            return (float(p.x), float(p.y), float(p.z), quat_to_yaw(q.x, q.y, q.z, q.w))
        return (0.0, 0.0, 0.0, 0.0)

    def set_initial_pose(
        self, x: float = 0.0, y: float = 0.0, yaw: float = 0.0, wait_timeout: float = 15.0
    ) -> bool:
        """AMCL başlangıç pozunu /initialpose üzerinden yayınlar ve /amcl_pose yanıtını bekler."""
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        # AMCL başlangıç yakınsaması için sıkı kovaryans (tests/phase2_forklift_test.sh ile uyumlu)
        cov = [0.0] * 36
        cov[0] = 0.05
        cov[7] = 0.05
        cov[35] = 0.05
        msg.pose.covariance = cov

        self.latest_amcl = None
        for _ in range(5):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.initialpose_pub.publish(msg)
            self.spin_wait(0.25)

        deadline = time.monotonic() + wait_timeout
        while self.latest_amcl is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

        if self.latest_amcl is not None:
            p = self.latest_amcl.pose.pose.position
            print(f"[OK] AMCL başlangıç pozu onaylandı: x={p.x:.3f}, y={p.y:.3f}", flush=True)
            return True
        print("[UYARI] /amcl_pose yanıtı zaman aşımına uğradı.", flush=True)
        return False

    def call_start_mission(self, timeout_sec: float = 15.0) -> Tuple[bool, str]:
        """Kontrat §4: /mission/start_pick_place (std_srvs/Trigger) servisini çağırır."""
        if not self.start_mission_cli.wait_for_service(timeout_sec=timeout_sec):
            return (False, "SERVICE_NOT_AVAILABLE")
        fut = self.start_mission_cli.call_async(Trigger.Request())
        deadline = time.monotonic() + 10.0
        while not fut.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not fut.done():
            return (False, "SERVICE_TIMEOUT")
        resp = fut.result()
        return (bool(resp.success), str(resp.message))


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Faz 2 otonom forklift (warehouse_phase2) çok açılı Gazebo + RViz2 + algılama görsel denetim yakalayıcı"
    )
    default_stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("artifacts/visual") / default_stamp,
        help="PNG ve telemetry.json çıktılarının yazılacağı klasör",
    )
    parser.add_argument(
        "--world",
        default="warehouse_phase2",
        help="Gazebo dünya adı (kontrat §6: warehouse_phase2)",
    )
    parser.add_argument(
        "--map-pgm",
        type=Path,
        default=Path("src/robot_navigation/maps/warehouse_phase2.pgm"),
        help="PNG önizlemesi üretilecek kayıtlı PGM harita dosyası",
    )
    parser.add_argument(
        "--rviz-pid",
        type=int,
        default=None,
        help="Yalnızca bu PID'ye ait RViz2 penceresini yakala (ROS_DOMAIN_ID=0 penceresini korumak için)",
    )
    parser.add_argument(
        "--sim-pgid",
        type=int,
        default=None,
        help="Simülasyon süreç grubu PGID'si; içindeki rviz2 PID'sini otomatik bularak yakalar",
    )
    parser.add_argument("--skip-rviz", action="store_true", help="RViz2 ekran görüntülerini atla")
    parser.add_argument(
        "--auto-start",
        action="store_true",
        help="sim.launch.py auto_start_mission:=true ile çalışırken /initialpose ve servis çağırmadan otomatik akışı izle",
    )
    parser.add_argument(
        "--mission-timeout",
        type=float,
        default=180.0,
        help="Uçtan uca A→B görev tamamlama zaman aşımı (saniye)",
    )
    args = parser.parse_args()

    out_dir: Path = args.output_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    sdf_path = Path(__file__).resolve().parent / "inspector_camera.sdf"

    results: Dict[str, bool] = {}
    telemetry: Dict[str, object] = {"world": args.world}

    # 1. warehouse_phase2.pgm -> map_preview.png (scale=4: 200x160 -> 800x640 piksel keskin önizleme)
    results["map_preview.png"] = export_map_preview(
        args.map_pgm.resolve(), out_dir / "map_preview.png", scale=4
    )

    # Gözlem kamerası görüntüsünü ROS 2'ye aktaran izole bridge süreci (kendi PGID'si ile güvenli kapatma)
    bridge_proc = subprocess.Popen(
        [
            "ros2",
            "run",
            "ros_gz_bridge",
            "parameter_bridge",
            "/inspector_camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "--ros-args",
            "-p",
            "use_sim_time:=true",
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
        start_new_session=True,
    )

    gt = GzDualGroundTruth(args.world)
    rclpy.init()
    node = Phase2VisualCaptureNode(gt)

    try:
        # Önce robot ve paletin Gazebo GT pozlarının gelmesini bekle (özellikle auto-start erken başlatmada)
        gt_deadline = time.monotonic() + (35.0 if args.auto_start else 15.0)
        while time.monotonic() < gt_deadline:
            if gt.get(ROBOT_MODEL_NAME) is not None and gt.get(PALLET_MODEL_NAME) is not None:
                break
            rclpy.spin_once(node, timeout_sec=0.05)

        # Gözlem kamerasını warehouse_phase2 dünyasına ekle
        spawn_inspector_camera(sdf_path, args.world)
        node.spin_wait(1.0 if args.auto_start else 2.0)

        rx, ry, rz, ryaw = node.get_robot_pose_gt()
        pal0 = gt.get(PALLET_MODEL_NAME)
        telemetry["auto_start_mode"] = bool(args.auto_start)
        telemetry["start_robot_gt"] = {"x": round(rx, 4), "y": round(ry, 4), "z": round(rz, 4), "yaw": round(ryaw, 4)}
        if pal0 is not None:
            telemetry["start_pallet_gt"] = {"x": round(pal0[0], 4), "y": round(pal0[1], 4), "z": round(pal0[2], 4), "yaw": round(pal0[5], 4)}
        print(f"[INFO] Başlangıç GT robot: ({rx:.3f}, {ry:.3f}, z={rz:.4f}, yaw={ryaw:.3f}, state={node.mission_state})", flush=True)

        # 2. Başlangıç statik çekimler:
        #    - iso_start.png: teker, caster, çift raylı mast, çatallar, LiDAR, karşı ağırlık ve depo görünümü
        #    - side_fork.png: yatay yan profil — teker/caster zemin teması, çatal 10 mm yerden açıklık, mast ve karşı ağırlık
        #    Robot x_base in [-0.32, +0.66] olduğundan optik merkez x = +0.17 m seçilir.
        start_settle = 0.55 if args.auto_start else 1.0
        iso_start_cam = clamp_inside_warehouse(robot_rel_to_world(rx, ry, ryaw, 1.30, 1.25, 0.78))
        iso_start_tgt = robot_rel_to_world(rx, ry, ryaw, 0.14, 0.0, 0.14)
        results["iso_start.png"] = capture_pose(
            node, args.world, out_dir / "iso_start.png", iso_start_cam, iso_start_tgt, settle_sec=start_settle
        )

        rx_s, ry_s, _, ryaw_s = node.get_robot_pose_gt()
        side_fork_cam = clamp_inside_warehouse(robot_rel_to_world(rx_s, ry_s, ryaw_s, 0.17, 1.48, 0.11))
        side_fork_tgt = robot_rel_to_world(rx_s, ry_s, ryaw_s, 0.17, 0.0, 0.11)
        results["side_fork.png"] = capture_pose(
            node, args.world, out_dir / "side_fork.png", side_fork_cam, side_fork_tgt, settle_sec=start_settle
        )

        if args.auto_start:
            # auto_start_mission:=true modunda /initialpose veya servis çağrısı yapılmaz;
            # robotun tamamen otonom başlatma akışı (AMCL + bt_navigator ACTIVE -> NAV_TO_PREDOCK) gözlenir.
            telemetry["initial_pose_set"] = "auto_amcl"
            telemetry["start_mission_service"] = {"mode": "auto_start_mission:=true"}
            print(f"[INFO] auto-start modu etkin; aktif durum={node.mission_state}", flush=True)
        else:
            # 3. /initialpose (0, 0, 0) set et ve AMCL oturmasını bekle
            amcl_ok = node.set_initial_pose(0.0, 0.0, 0.0, wait_timeout=15.0)
            telemetry["initial_pose_set"] = amcl_ok
            node.spin_wait(1.0)

            # 4. /mission/start_pick_place servisini çağır
            node.t0_wall = time.monotonic()
            srv_ok, srv_msg = node.call_start_mission(timeout_sec=15.0)
            telemetry["start_mission_service"] = {"success": srv_ok, "message": srv_msg}
            print(f"[{'OK' if srv_ok else 'HATA'}] /mission/start_pick_place: {srv_ok} ({srv_msg})", flush=True)
            if not srv_ok:
                return 1

        # Kritik görev anları için tekil yakalama bayrakları
        dock_captured = False
        dock_entered_at: Optional[float] = None
        carry_captured = False
        lift_ready_at: Optional[float] = None
        transport_rviz_captured = False
        transport_entered_at: Optional[float] = None
        transport_plans_at_entry: int = 0
        transport_arcs_at_entry: int = 0

        deadline = time.monotonic() + args.mission_timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            node.sample_gt_metrics()
            now = time.monotonic()
            st = node.mission_state

            # --- A) ALIGN_AND_DOCK: /perception/debug_image + dock_iso.png + rviz_docking.png ---
            if st == "ALIGN_AND_DOCK":
                if dock_entered_at is None:
                    dock_entered_at = now
                # Palet tespiti aktif olduktan ~0.8 sn sonra (RViz2'de /perception/pallet_pose
                # okunun ve ArUco eksenlerinin oturması için) yakala
                ready_for_dock = (
                    node.pallet_detected
                    and node.latest_pallet_pose is not None
                    and (now - dock_entered_at) >= 0.8
                )
                fallback_dock = (now - dock_entered_at) >= 3.5
                if not dock_captured and (ready_for_dock or fallback_dock):
                    dbg_msg = node.wait_for_fresh_image("debug_img", timeout_sec=5.0)
                    if dbg_msg is not None:
                        bgr = ros_image_to_bgr(dbg_msg)
                        cv2.imwrite(str(out_dir / "perception_debug.png"), bgr)
                        print(
                            f"[OK] perception_debug.png kaydedildi ({bgr.shape[1]}x{bgr.shape[0]}, "
                            f"detected={node.pallet_detected}, id={node.pallet_id}).",
                            flush=True,
                        )
                        results["perception_debug.png"] = True
                    else:
                        print("[HATA] /perception/debug_image karesi alınamadı.", flush=True)
                        results["perception_debug.png"] = False

                    # Ön-yanaşma / hizalama anında Gazebo dış açı (forklift + çatallar + ArUco palet birlikte)
                    # Raf bloğu (x=[2.2..3.8], y=[2.0..2.6]) dışında kalacak şekilde ön-sol açı seçilir.
                    dx, dy, _, dyaw = node.get_robot_pose_gt()
                    dock_iso_cam = clamp_inside_warehouse(
                        robot_rel_to_world(dx, dy, dyaw, 0.90, 1.48, 0.72)
                    )
                    dock_iso_tgt = robot_rel_to_world(dx, dy, dyaw, 0.62, 0.0, 0.14)
                    results["dock_iso.png"] = capture_pose(
                        node, args.world, out_dir / "dock_iso.png", dock_iso_cam, dock_iso_tgt, settle_sec=0.55
                    )

                    if not args.skip_rviz:
                        results["rviz_docking.png"] = capture_rviz_screenshot(
                            out_dir / "rviz_docking.png",
                            wait_sec=0.35,
                            rviz_pid=args.rviz_pid,
                            sim_pgid=args.sim_pgid,
                        )
                    if node.latest_pallet_pose is not None:
                        pp = node.latest_pallet_pose.pose.position
                        pq = node.latest_pallet_pose.pose.orientation
                        telemetry["dock_perception_snapshot"] = {
                            "detected": node.pallet_detected,
                            "pallet_id": node.pallet_id,
                            "frame_id": node.latest_pallet_pose.header.frame_id,
                            "x": round(float(pp.x), 4),
                            "y": round(float(pp.y), 4),
                            "yaw": round(quat_to_yaw(pq.x, pq.y, pq.z, pq.w), 4),
                        }
                    dock_captured = True

            # --- B) LIFT_AND_BACKOUT / TRANSPORT: carry_side.png & carry_iso.png (palet havada!) ---
            if st in ("LIFT_AND_BACKOUT", "TRANSPORT") and not carry_captured:
                pal = gt.get(PALLET_MODEL_NAME)
                fork_ok = (node.fork_pos is not None and node.fork_pos >= 0.090)
                pal_lifted = (pal is not None and pal[2] >= 0.035)
                if fork_ok and pal_lifted:
                    if lift_ready_at is None:
                        lift_ready_at = now
                    # Çatal tam 0.100 m seviyesine ulaşıp oturduktan 0.25 sn sonra yakın çekim al
                    if (now - lift_ready_at) >= 0.25:
                        cx, cy, cz, cyaw = node.get_robot_pose_gt()
                        pal_now = gt.get(PALLET_MODEL_NAME)
                        print(
                            f"[INFO] Yüklü taşıma yakın çekimi ({st}): robot=({cx:.3f},{cy:.3f},yaw={cyaw:.2f}) "
                            f"fork={node.fork_pos:.4f}m pallet_z={pal_now[2] if pal_now else -1:.4f}m",
                            flush=True,
                        )
                        # Yakın yatay yan açı: robot (-0.32..+0.66) + palet (+0.35..+0.78) merkezi x=+0.26 m;
                        # z=0.10 m alçak kamera açısı 5 cm zemin boşluğunu ve çatal-cep temasını net gösterir.
                        # Geri çıkış hızı 0.15 m/s olduğundan 0.45 s bekleme için -0.04 m küçük önleme eklenir.
                        lead_x = -0.04 if st == "LIFT_AND_BACKOUT" else 0.04
                        c_side_cam = clamp_inside_warehouse(
                            robot_rel_to_world(cx, cy, cyaw, 0.26 + lead_x, 1.42, 0.10)
                        )
                        c_side_tgt = robot_rel_to_world(cx, cy, cyaw, 0.26 + lead_x, 0.0, 0.11)
                        results["carry_side.png"] = capture_pose(
                            node, args.world, out_dir / "carry_side.png", c_side_cam, c_side_tgt, settle_sec=0.45
                        )

                        # Yakın ön-sol izometrik açı: canlı GT'yi tekrar okuyarak paletin havadaki gölgesi,
                        # ceplerin içindeki çatallar, yükseltilmiş mast ve düz şasiyi kadrajla
                        cx2, cy2, cz2, cyaw2 = node.get_robot_pose_gt()
                        c_iso_cam = clamp_inside_warehouse(
                            robot_rel_to_world(cx2, cy2, cyaw2, 1.38, 1.18, 0.62)
                        )
                        c_iso_tgt = robot_rel_to_world(cx2, cy2, cyaw2, 0.28, 0.0, 0.14)
                        results["carry_iso.png"] = capture_pose(
                            node, args.world, out_dir / "carry_iso.png", c_iso_cam, c_iso_tgt, settle_sec=0.45
                        )

                        pal_snap = gt.get(PALLET_MODEL_NAME)
                        bot_snap = gt.get(ROBOT_MODEL_NAME)
                        telemetry["carry_capture_snapshot"] = {
                            "state": st,
                            "fork_pos_m": round(float(node.fork_pos or 0.0), 4),
                            "pallet_z_m": round(float(pal_snap[2]) if pal_snap else -1.0, 4),
                            "robot_roll_rad": round(float(bot_snap[3]) if bot_snap else 0.0, 5),
                            "robot_pitch_rad": round(float(bot_snap[4]) if bot_snap else 0.0, 5),
                        }
                        carry_captured = True

            # --- C) TRANSPORT: rviz_transport.png ---
            if st == "TRANSPORT":
                if transport_entered_at is None:
                    transport_entered_at = now
                    transport_plans_at_entry = node.plan_count
                    transport_arcs_at_entry = node.lookahead_arc_count
                if not args.skip_rviz and not transport_rviz_captured:
                    plan_active = node.plan_count > transport_plans_at_entry
                    arc_active = (node.lookahead_arc_count - transport_arcs_at_entry) >= 5
                    if (plan_active and arc_active and (now - transport_entered_at) >= 3.0) or (
                        (now - transport_entered_at) >= 6.0
                    ):
                        results["rviz_transport.png"] = capture_rviz_screenshot(
                            out_dir / "rviz_transport.png",
                            wait_sec=0.4,
                            rviz_pid=args.rviz_pid,
                            sim_pgid=args.sim_pgid,
                        )
                        transport_rviz_captured = True

            if st in ("DONE", "FAILED"):
                break

        # Son duruşun oturması için kısa bekleme
        node.spin_wait(1.2)

        # --- D) DONE: drop_iso.png ve drop_top.png ---
        bot_end = gt.get(ROBOT_MODEL_NAME)
        pal_end = gt.get(PALLET_MODEL_NAME)
        if bot_end is not None and pal_end is not None:
            bx, by, bz, br, bp, byaw, _ = bot_end
            px, py, pz, pr, pp, pyaw, _ = pal_end
            # Hem yeşil B pedindeki paleti hem de güneye geri çekilmiş robotu tek kadrajda ortala
            mid_x = 0.5 * (bx + px)
            mid_y = 0.5 * (by + py)

            # Bırakma izometrik açısı: batı-güneybatı yüksek açı (-x duvarı -2.0 m içinde kalacak şekilde)
            drop_iso_cam = clamp_inside_warehouse((mid_x - 1.55, mid_y - 0.55, 1.15))
            drop_iso_tgt = (mid_x, mid_y + 0.08, 0.12)
            results["drop_iso.png"] = capture_pose(
                node, args.world, out_dir / "drop_iso.png", drop_iso_cam, drop_iso_tgt, settle_sec=1.0
            )

            # Bırakma tepe açısı: z=3.4 m'den dikey bakış (1280px genişlik Y ekseninde ~3.9 m kapsar)
            drop_top_cam = clamp_inside_warehouse((mid_x, mid_y, 3.40))
            drop_top_tgt = (mid_x, mid_y, 0.0)
            results["drop_top.png"] = capture_pose(
                node, args.world, out_dir / "drop_top.png", drop_top_cam, drop_top_tgt, settle_sec=1.0
            )

            moved_dist = math.hypot(px - PALLET_START_XY[0], py - PALLET_START_XY[1])
            pad_err = math.hypot(px - DROP_PAD_XY[0], py - DROP_PAD_XY[1])
            retract_sep = math.hypot(bx - px, by - py)
            telemetry["final_gt"] = {
                "mission_state": node.mission_state,
                "robot_end": {"x": round(bx, 4), "y": round(by, 4), "z": round(bz, 4), "yaw": round(byaw, 4)},
                "pallet_end": {"x": round(px, 4), "y": round(py, 4), "z": round(pz, 4), "yaw": round(pyaw, 4)},
                "pallet_moved_m": round(moved_dist, 4),
                "b_pad_err_m": round(pad_err, 4),
                "retract_sep_m": round(retract_sep, 4),
                "final_fork_pos_m": round(float(node.fork_pos or 0.0), 4),
            }
            print(
                f"[INFO] Bitiş ({node.mission_state}): pallet=({px:.3f},{py:.3f},z={pz:.4f}), "
                f"B_pad_err={pad_err:.3f}m, retract_sep={retract_sep:.3f}m, moved={moved_dist:.3f}m",
                flush=True,
            )

        telemetry["state_history"] = node.state_history
        telemetry["lift_and_transport_metrics"] = {
            "lift_max_fork_m": round(node.lift_max_fork, 4),
            "lift_max_pallet_z_m": round(node.lift_max_pallet_z, 4),
            "transport_min_pallet_z_m": (
                round(node.transport_min_pallet_z, 4)
                if node.transport_min_pallet_z is not None
                else None
            ),
            "transport_max_gt_tilt_rad": round(node.transport_max_gt_tilt, 5),
            "transport_max_imu_tilt_rad": round(node.transport_max_imu_tilt, 5),
        }
        telemetry["capture_results"] = results

        (out_dir / "telemetry.json").write_text(
            json.dumps(telemetry, indent=2, ensure_ascii=False), encoding="utf-8"
        )
        print(f"[INFO] Özet telemetri yazıldı: {out_dir / 'telemetry.json'}", flush=True)

        expected_keys = [
            "map_preview.png",
            "iso_start.png",
            "side_fork.png",
            "perception_debug.png",
            "dock_iso.png",
            "carry_side.png",
            "carry_iso.png",
            "drop_iso.png",
            "drop_top.png",
        ]
        if not args.skip_rviz:
            expected_keys.extend(["rviz_docking.png", "rviz_transport.png"])

        all_captured = all(results.get(k, False) for k in expected_keys)
        all_ok = all_captured and (node.mission_state == "DONE")
        print(
            f"[SUMMARY] state={node.mission_state}, captured={sum(1 for k in expected_keys if results.get(k))}/{len(expected_keys)}, "
            f"missing={[k for k in expected_keys if not results.get(k)]}",
            flush=True,
        )
        return 0 if all_ok else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        # Yalnızca bu script'in başlattığı bridge süreç grubunu temiz kapat (global pkill YASAK!)
        try:
            os.killpg(os.getpgid(bridge_proc.pid), signal.SIGTERM)
            bridge_proc.wait(timeout=5)
        except Exception:
            try:
                os.killpg(os.getpgid(bridge_proc.pid), signal.SIGKILL)
            except Exception:
                pass


if __name__ == "__main__":
    sys.exit(main())
