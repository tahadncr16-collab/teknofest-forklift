#!/usr/bin/env python3
"""
Amaç: Faz 2.1 görsel denetim yakalayıcı — iki ayrı senaryoyu (A: kaçık palet docking,
      B: 5.0 kg ağır yük + fork_carry=0.130 m + haritasız sürpriz engel + /e_stop)
      Gazebo Harmonic gözlem kamerası (inspector_camera.sdf) ve robot ön/debug kamerası
      üzerinden PGID izolasyonu ile fotoğraflar ve telemetri JSON'u kaydeder.
Sahibi: visual-inspector
Kontrat: docs/INTERFACES.md §2, §3, §4 (/perception/*, /mission/*, /joint_states, /imu/data,
         /cmd_vel/docking, /e_stop, /scan), §6 (warehouse_phase2, forklift_bot, aruco_pallet_0),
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
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, Imu, JointState, LaserScan
from std_msgs.msg import Bool, Int32, String
from std_srvs.srv import Trigger

from capture import (
    capture_pose,
    ros_image_to_bgr,
    spawn_inspector_camera,
)
from capture_nav import quat_to_yaw, yaw_to_quaternion
from capture_phase2 import (
    DROP_PAD_XY,
    FORK_JOINT_NAME,
    PALLET_MODEL_NAME,
    ROBOT_MODEL_NAME,
    clamp_inside_warehouse,
    quat_to_rpy,
    robot_rel_to_world,
)


# Kontrat §2 & §6: palet uzunluğu 0.42 m -> ön yüz merkezden -0.21 m öndedir.
PALLET_HALF_LEN_X = 0.21
SURPRISE_BOX_XY = (2.00, 0.90)

# Faz 2.1 Senaryo B: nominal aruco_pallet ile aynı geometri/doku, 5.0 kg kütle ve 2.5x atalet
# (tests/phase2_loaded_stress_test.sh ile birebir uyumlu; nominal model.sdf'e dokunulmaz).
PALLET_5KG_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="aruco_pallet_5kg">
    <static>false</static>
    <link name="pallet_link">
      <!-- 5.0 kg ağır yük: 2.0 kg nominal ataletinin 2.5x ölçekli karşılığı, CoG z=0.100 m -->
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

      <!-- Koyu kırmızımsı yük kutusu: 5 kg ağır yükü görsel olarak ayırt etmek için -->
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
"""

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


def angle_diff(a: float, b: float) -> float:
    """[-pi, +pi] aralığında en kısa açı farkını döndürür."""
    return math.atan2(math.sin(a - b), math.cos(a - b))


def pallet_front_offsets_gt(
    bot: Tuple[float, float, float, float, float, float, float],
    pal: Tuple[float, float, float, float, float, float, float],
) -> Tuple[float, float, float]:
    """
    Gazebo GT üzerinden robotun palet ön yüzüne dik mesafesi (d_perp),
    palet merkez çizgisinden yanal sapması (lat_err) ve yönelim farkını (yaw_err) hesaplar.
    Neden: Çatal uçlarının palet ceplerine girdiği milimetrik anı yakalamak için.
    """
    rx, ry, _, _, _, ryaw, _ = bot
    px, py, _, _, _, pyaw, _ = pal
    fx = px - PALLET_HALF_LEN_X * math.cos(pyaw)
    fy = py - PALLET_HALF_LEN_X * math.sin(pyaw)
    dx = fx - rx
    dy = fy - ry
    d_perp = dx * math.cos(pyaw) + dy * math.sin(pyaw)
    lat_err = -dx * math.sin(pyaw) + dy * math.cos(pyaw)
    yaw_err = angle_diff(pyaw, ryaw)
    return d_perp, lat_err, yaw_err


def world_to_body_xy(
    bot: Tuple[float, float, float, float, float, float, float],
    pal: Tuple[float, float, float, float, float, float, float],
) -> Tuple[float, float]:
    """Palet merkezinin robot gövde çerçevesindeki (rel_x, rel_y) konumunu hesaplar."""
    rx, ry, _, _, _, ryaw, _ = bot
    px, py, _, _, _, _, _ = pal
    dx = px - rx
    dy = py - ry
    rel_x = dx * math.cos(ryaw) + dy * math.sin(ryaw)
    rel_y = -dx * math.sin(ryaw) + dy * math.cos(ryaw)
    return rel_x, rel_y


class Phase21GtMonitor:
    """
    Gazebo /world/<world>/dynamic_pose/info üzerinden 50 Hz GT takibi:
    - Kaldırma öncesi palet itilmesi (pre-lift push)
    - Tüm tur boyunca robot roll/pitch eğimi ve hızı
    - TRANSPORT boyunca palet min/max yüksekliği ve çatal üstü göreli kayması
    """

    def __init__(self, world_name: str = "warehouse_phase2") -> None:
        self._lock = threading.Lock()
        self._poses: Dict[str, Tuple[float, float, float, float, float, float, float]] = {}
        self._prev_bot = None
        self.bot_speed_gt: float = 0.0

        self.tracking: bool = False
        self.pre_lift_active: bool = False
        self.pal_init_xy: Optional[Tuple[float, float]] = None
        self.pre_lift_max_push: float = 0.0

        self.in_transport: bool = False
        self.estop_active: bool = False
        self.max_gt_tilt: float = 0.0
        self.max_gt_roll: float = 0.0
        self.max_gt_pitch: float = 0.0
        self.max_pallet_z: float = -1.0
        self.transport_ref_rel: Optional[Tuple[float, float]] = None
        self.transport_min_z: float = 999.0
        self.transport_max_z: float = -1.0
        self.transport_max_slip: float = 0.0
        self.estop_max_slip: float = 0.0

        self._node = GzNode()
        topic = f"/world/{world_name}/dynamic_pose/info"
        if not self._node.subscribe(Pose_V, topic, self._cb):
            raise RuntimeError(f"Gazebo GT topic aboneliği başarısız: {topic}")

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
                    tup = (
                        float(p.position.x),
                        float(p.position.y),
                        float(p.position.z),
                        float(r),
                        float(pi),
                        float(y),
                        now,
                    )
                    self._poses[p.name] = tup
                    if p.name == ROBOT_MODEL_NAME:
                        if self._prev_bot is not None:
                            dt = now - self._prev_bot[6]
                            if dt >= 0.05:
                                dist = math.hypot(
                                    tup[0] - self._prev_bot[0],
                                    tup[1] - self._prev_bot[1],
                                )
                                self.bot_speed_gt = dist / dt
                                self._prev_bot = tup
                        else:
                            self._prev_bot = tup

            if not self.tracking:
                return

            bot = self._poses.get(ROBOT_MODEL_NAME)
            pal = self._poses.get(PALLET_MODEL_NAME)
            if bot is not None:
                ar, ap = abs(bot[3]), abs(bot[4])
                if ar > self.max_gt_roll:
                    self.max_gt_roll = ar
                if ap > self.max_gt_pitch:
                    self.max_gt_pitch = ap
                t = max(ar, ap)
                if t > self.max_gt_tilt:
                    self.max_gt_tilt = t

            if pal is not None:
                if pal[2] > self.max_pallet_z:
                    self.max_pallet_z = pal[2]
                if self.pre_lift_active and self.pal_init_xy is not None:
                    push = math.hypot(
                        pal[0] - self.pal_init_xy[0],
                        pal[1] - self.pal_init_xy[1],
                    )
                    if push > self.pre_lift_max_push:
                        self.pre_lift_max_push = push

            if self.in_transport and bot is not None and pal is not None:
                pz = pal[2]
                if pz < self.transport_min_z:
                    self.transport_min_z = pz
                if pz > self.transport_max_z:
                    self.transport_max_z = pz
                rel_x, rel_y = world_to_body_xy(bot, pal)
                if self.transport_ref_rel is None:
                    self.transport_ref_rel = (rel_x, rel_y)
                else:
                    slip = math.hypot(
                        rel_x - self.transport_ref_rel[0],
                        rel_y - self.transport_ref_rel[1],
                    )
                    if slip > self.transport_max_slip:
                        self.transport_max_slip = slip
                    if self.estop_active and slip > self.estop_max_slip:
                        self.estop_max_slip = slip

    def get(self, name: str) -> Optional[Tuple[float, float, float, float, float, float, float]]:
        with self._lock:
            return self._poses.get(name)

    def get_speed(self) -> float:
        with self._lock:
            return self.bot_speed_gt

    def start_tracking(self, pal_init_xy: Optional[Tuple[float, float]] = None) -> None:
        with self._lock:
            self.pal_init_xy = pal_init_xy
            self.pre_lift_active = pal_init_xy is not None
            self.tracking = True

    def stop_pre_lift(self) -> None:
        with self._lock:
            self.pre_lift_active = False

    def set_transport(self, active: bool) -> None:
        with self._lock:
            self.in_transport = active

    def set_estop(self, active: bool) -> None:
        with self._lock:
            self.estop_active = active

    def snapshot(self) -> Dict[str, object]:
        with self._lock:
            return {
                "pre_lift_max_push_m": round(self.pre_lift_max_push, 4),
                "max_pallet_z_m": round(self.max_pallet_z, 4),
                "max_gt_roll_deg": round(math.degrees(self.max_gt_roll), 3),
                "max_gt_pitch_deg": round(math.degrees(self.max_gt_pitch), 3),
                "max_gt_tilt_deg": round(math.degrees(self.max_gt_tilt), 3),
                "transport_min_z_m": (
                    round(self.transport_min_z, 4) if self.transport_min_z < 900.0 else None
                ),
                "transport_max_z_m": (
                    round(self.transport_max_z, 4) if self.transport_max_z > -0.5 else None
                ),
                "transport_max_slip_m": round(self.transport_max_slip, 4),
                "estop_max_slip_m": round(self.estop_max_slip, 4),
            }


class Phase21CaptureNode(Node):
    """Faz 2.1 senaryo yürütme, gözlem/onboard kamera yakalama ve telemetri düğümü."""

    def __init__(self, gt: Phase21GtMonitor) -> None:
        super().__init__(
            "visual_inspector_phase2_1",
            # AGENTS.md §4: simülasyondaki tüm ROS 2 düğümlerinde use_sim_time=true zorunlu
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.gt = gt

        reliable_1 = QoSProfile(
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
        self.onboard_img: Optional[Image] = None
        self.debug_img: Optional[Image] = None

        # Görev ve telemetri
        self.mission_state: str = "UNKNOWN"
        self.state_history = []
        self.t0_wall: float = time.monotonic()
        self.transport_enter_wall: Optional[float] = None
        self.transport_start_bot_xy: Optional[Tuple[float, float]] = None

        self.latest_amcl: Optional[PoseWithCovarianceStamped] = None
        self.odom_pose: Optional[Tuple[float, float]] = None
        self.odom_lin_x: float = 0.0
        self.fork_pos: Optional[float] = None
        self.dock_cmd_vx: float = 0.0
        self.dock_cmd_wz: float = 0.0
        self.dock_cmd_rx_wall: float = 0.0

        self.pallet_detected: bool = False
        self.pallet_id: int = -1
        self.latest_pallet_pose: Optional[PoseStamped] = None

        self.max_imu_tilt: float = 0.0
        self.max_imu_roll: float = 0.0
        self.max_imu_pitch: float = 0.0

        # LiDAR gözlemi (5 kg + fork_carry=0.130 m -> cargo_top=0.289 m < 0.300 m LiDAR)
        self.scan_transport_msgs: int = 0
        self.scan_front_min_transport: float = float("inf")
        self.scan_close_035_hits: int = 0

        # Abonelikler (docs/INTERFACES.md §4)
        self.create_subscription(Image, "/inspector_camera/image", self._on_inspector_img, reliable_1)
        self.create_subscription(Image, "/front_camera/image_raw", self._on_onboard_img, reliable_1)
        self.create_subscription(Image, "/perception/debug_image", self._on_debug_img, reliable_1)
        self.create_subscription(String, "/mission/state", self._on_mission_state, reliable_10)
        self.create_subscription(Bool, "/perception/pallet_detected", self._on_pallet_detected, reliable_10)
        self.create_subscription(Int32, "/perception/pallet_id", self._on_pallet_id, reliable_10)
        self.create_subscription(PoseStamped, "/perception/pallet_pose", self._on_pallet_pose, reliable_10)
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, reliable_10)
        self.create_subscription(Imu, "/imu/data", self._on_imu, sensor_qos)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl, amcl_qos)
        self.create_subscription(Odometry, "/odometry/filtered", self._on_odom, reliable_10)
        self.create_subscription(TwistStamped, "/cmd_vel/docking", self._on_dock_cmd, reliable_10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, sensor_qos)

        # Yayıncılar ve servis istemcisi
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.estop_pub = self.create_publisher(Bool, "/e_stop", 10)
        self.start_mission_cli = self.create_client(Trigger, "/mission/start_pick_place")

    def _on_inspector_img(self, msg: Image) -> None:
        self.inspector_img = msg

    def _on_onboard_img(self, msg: Image) -> None:
        self.onboard_img = msg

    def _on_debug_img(self, msg: Image) -> None:
        self.debug_img = msg

    def _on_mission_state(self, msg: String) -> None:
        new_state = msg.data.strip()
        if new_state and new_state != self.mission_state:
            elapsed = round(time.monotonic() - self.t0_wall, 2)
            print(f"[STATE {elapsed:6.2f}s] {self.mission_state} -> {new_state}", flush=True)
            self.mission_state = new_state
            self.state_history.append({"t_sec": elapsed, "state": new_state})
            if new_state in ("LIFT_AND_BACKOUT", "TRANSPORT", "PLACE_AND_RETRACT", "DONE"):
                self.gt.stop_pre_lift()
            if new_state == "TRANSPORT":
                self.gt.set_transport(True)
                self.transport_enter_wall = time.monotonic()
                bot = self.gt.get(ROBOT_MODEL_NAME)
                if bot is not None:
                    self.transport_start_bot_xy = (bot[0], bot[1])
            else:
                self.gt.set_transport(False)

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
            if self.gt.tracking and self.fork_pos >= 0.015:
                self.gt.stop_pre_lift()
        except (ValueError, IndexError):
            pass

    def _on_imu(self, msg: Imu) -> None:
        if not self.gt.tracking:
            return
        q = msg.orientation
        r, pi, _ = quat_to_rpy(q.x, q.y, q.z, q.w)
        ar, ap = abs(r), abs(pi)
        if ar > self.max_imu_roll:
            self.max_imu_roll = ar
        if ap > self.max_imu_pitch:
            self.max_imu_pitch = ap
        t = max(ar, ap)
        if t > self.max_imu_tilt:
            self.max_imu_tilt = t

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        self.latest_amcl = msg

    def _on_odom(self, msg: Odometry) -> None:
        self.odom_pose = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))
        self.odom_lin_x = float(msg.twist.twist.linear.x)

    def _on_dock_cmd(self, msg: TwistStamped) -> None:
        self.dock_cmd_vx = float(msg.twist.linear.x)
        self.dock_cmd_wz = float(msg.twist.angular.z)
        self.dock_cmd_rx_wall = time.monotonic()

    def _on_scan(self, msg: LaserScan) -> None:
        if self.mission_state != "TRANSPORT":
            return
        self.scan_transport_msgs += 1
        ang = msg.angle_min
        front_min = float("inf")
        for r in msg.ranges:
            if abs(ang) <= math.radians(35.0) and math.isfinite(r) and r >= msg.range_min:
                if r < front_min:
                    front_min = r
                if r < 0.35:
                    self.scan_close_035_hits += 1
            ang += msg.angle_increment
        if front_min < self.scan_front_min_transport:
            self.scan_front_min_transport = front_min

    def spin_wait(self, duration_sec: float) -> None:
        end = time.monotonic() + duration_sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.03)

    def wait_for_fresh_image(self, attr: str, timeout_sec: float = 8.0) -> Optional[Image]:
        setattr(self, attr, None)
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.03)
            img = getattr(self, attr)
            if img is not None:
                return img
        return None

    def set_initial_pose(
        self, x: float = 0.0, y: float = 0.0, yaw: float = 0.0, wait_timeout: float = 15.0
    ) -> bool:
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        cov = [0.0] * 36
        cov[0] = cov[7] = cov[35] = 0.05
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
        if not self.start_mission_cli.wait_for_service(timeout_sec=timeout_sec):
            return False, "SERVICE_NOT_AVAILABLE"
        fut = self.start_mission_cli.call_async(Trigger.Request())
        deadline = time.monotonic() + 10.0
        while not fut.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.03)
        if not fut.done():
            return False, "SERVICE_TIMEOUT"
        resp = fut.result()
        return bool(resp.success), str(resp.message)


def set_pallet_pose(world: str, x: float, y: float, z: float, yaw_rad: float) -> bool:
    """gz service /world/<world>/set_pose ile aruco_pallet_0 modelini kaçık poza taşır."""
    qz = math.sin(yaw_rad / 2.0)
    qw = math.cos(yaw_rad / 2.0)
    req = (
        f'name: "{PALLET_MODEL_NAME}" '
        f"position {{ x: {x:.4f} y: {y:.4f} z: {z:.4f} }} "
        f"orientation {{ x: 0.0 y: 0.0 z: {qz:.8f} w: {qw:.8f} }}"
    )
    res = subprocess.run(
        [
            "gz", "service", "-s", f"/world/{world}/set_pose",
            "--reqtype", "gz.msgs.Pose",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "5000",
            "--req", req,
        ],
        capture_output=True,
        text=True,
        timeout=10,
    )
    ok = res.returncode == 0 and "data: true" in res.stdout.lower()
    print(f"[{'OK' if ok else 'HATA'}] set_pose ({PALLET_MODEL_NAME}): {res.stdout.strip()}", flush=True)
    return ok


def replace_with_5kg_pallet(world: str) -> bool:
    """Nominal 2 kg aruco_pallet_0'ı kaldırıp aynı poza 5.0 kg test paletini spawn eder."""
    rem = subprocess.run(
        [
            "gz", "service", "-s", f"/world/{world}/remove",
            "--reqtype", "gz.msgs.Entity",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "5000",
            "--req", f'name: "{PALLET_MODEL_NAME}" type: MODEL',
        ],
        capture_output=True,
        text=True,
        timeout=10,
    )
    if rem.returncode != 0 or "data: true" not in rem.stdout.lower():
        print(f"[HATA] Nominal palet kaldırılamadı: {rem.stdout} {rem.stderr}", flush=True)
        return False
    print(f"[OK] Nominal {PALLET_MODEL_NAME} kaldırıldı.", flush=True)
    time.sleep(1.0)

    create = subprocess.run(
        [
            "ros2", "run", "ros_gz_sim", "create",
            "-world", world,
            "-name", PALLET_MODEL_NAME,
            "-x", "4.80", "-y", "0.00", "-z", "0.002",
            "-string", PALLET_5KG_SDF,
        ],
        capture_output=True,
        text=True,
        timeout=20,
    )
    ok = create.returncode == 0
    print(f"[{'OK' if ok else 'HATA'}] 5.0 kg palet spawn rc={create.returncode}", flush=True)
    return ok


def spawn_surprise_box(world: str) -> bool:
    """Haritasız sürpriz kırmızı engeli TRANSPORT koridorunda (2.00, 0.90) konumuna spawn eder."""
    res = subprocess.run(
        [
            "ros2", "run", "ros_gz_sim", "create",
            "-world", world,
            "-name", "dynamic_surprise_box",
            "-x", str(SURPRISE_BOX_XY[0]),
            "-y", str(SURPRISE_BOX_XY[1]),
            "-z", "0.40",
            "-string", SURPRISE_BOX_SDF,
        ],
        capture_output=True,
        text=True,
        timeout=20,
    )
    ok = res.returncode == 0
    print(f"[{'OK' if ok else 'HATA'}] dynamic_surprise_box spawn @ {SURPRISE_BOX_XY}: rc={res.returncode}", flush=True)
    return ok


def run_misaligned_scenario(
    node: Phase21CaptureNode,
    gt: Phase21GtMonitor,
    world: str,
    out_dir: Path,
    pallet_y: float,
    pallet_yaw_deg: float,
    mission_timeout: float,
) -> Tuple[bool, Dict[str, bool], Dict[str, object]]:
    """Senaryo A: Kaçık palet docking görsel denetim akışı."""
    results: Dict[str, bool] = {}
    telemetry: Dict[str, object] = {
        "scenario": "misaligned",
        "world": world,
        "target_pallet_offset": {"x": 4.80, "y": pallet_y, "yaw_deg": pallet_yaw_deg},
    }

    yaw_rad = math.radians(pallet_yaw_deg)
    if not set_pallet_pose(world, 4.80, pallet_y, 0.002, yaw_rad):
        return False, results, telemetry

    node.spin_wait(2.0)
    settle_deadline = time.monotonic() + 8.0
    pal0 = None
    while time.monotonic() < settle_deadline:
        p = gt.get(PALLET_MODEL_NAME)
        if p is not None:
            if (
                abs(p[1] - pallet_y) <= 0.025
                and abs(angle_diff(p[5], yaw_rad)) <= math.radians(2.5)
                and abs(p[2]) <= 0.015
            ):
                pal0 = p
                break
        rclpy.spin_once(node, timeout_sec=0.05)

    if pal0 is None:
        print(f"[HATA] Kaçık palet hedef poza oturmadı: {gt.get(PALLET_MODEL_NAME)}", flush=True)
        return False, results, telemetry

    telemetry["settled_pallet_gt"] = {
        "x": round(pal0[0], 4),
        "y": round(pal0[1], 4),
        "z": round(pal0[2], 4),
        "yaw_deg": round(math.degrees(pal0[5]), 2),
    }
    print(f"[OK] Kaçık palet oturdu: {telemetry['settled_pallet_gt']}", flush=True)

    telemetry["initial_pose_set"] = node.set_initial_pose(0.0, 0.0, 0.0)
    node.spin_wait(1.0)

    pal_ref = gt.get(PALLET_MODEL_NAME)
    gt.start_tracking((pal_ref[0], pal_ref[1]) if pal_ref else None)
    node.t0_wall = time.monotonic()
    srv_ok, srv_msg = node.call_start_mission()
    telemetry["start_mission_service"] = {"success": srv_ok, "message": srv_msg}
    if not srv_ok:
        print(f"[HATA] Görev başlatılamadı: {srv_msg}", flush=True)
        return False, results, telemetry

    initial_captured = False
    realign_captured = False
    onboard_captured = False
    aligned_front_captured = False
    lifted_side_captured = False
    dock_entered_at: Optional[float] = None
    realign_started_at: Optional[float] = None
    lift_ready_at: Optional[float] = None

    deadline = time.monotonic() + mission_timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        now = time.monotonic()
        st = node.mission_state
        bot = gt.get(ROBOT_MODEL_NAME)
        pal = gt.get(PALLET_MODEL_NAME)

        # 1) ALIGN_AND_DOCK başlangıcı: kaçık palet + pre-dock robot (misaligned_initial_iso.png)
        if st == "ALIGN_AND_DOCK" and bot is not None and pal is not None:
            if dock_entered_at is None:
                dock_entered_at = now

            d_perp, lat_err, yaw_err = pallet_front_offsets_gt(bot, pal)

            if not initial_captured and (now - dock_entered_at) >= 0.20:
                # Raf (x in [2.2, 3.8], y in [2.0, 2.6]) dışında, paletin +y'ye dönük ArUco yüzünü
                # ve pre-dock robotu birlikte gösteren ön-sol izometrik açı.
                mid_x = 0.5 * (bot[0] + pal[0])
                mid_y = 0.5 * (bot[1] + pal[1])
                cam_pos = clamp_inside_warehouse((mid_x + 0.05, mid_y + 1.50, 0.98))
                tgt_pos = (mid_x + 0.12, mid_y, 0.14)
                results["misaligned_initial_iso.png"] = capture_pose(
                    node, world, out_dir / "misaligned_initial_iso.png", cam_pos, tgt_pos, settle_sec=0.35
                )
                telemetry["initial_iso_snapshot"] = {
                    "d_perp_m": round(d_perp, 4),
                    "lat_err_m": round(lat_err, 4),
                    "yaw_err_deg": round(math.degrees(yaw_err), 2),
                }
                initial_captured = True

            # 2) REALIGN_BACKUP anı (/cmd_vel/docking vx < -0.02 -> misaligned_realign_iso.png)
            dock_fresh = (now - node.dock_cmd_rx_wall) < 0.5
            if initial_captured and not realign_captured and dock_fresh and node.dock_cmd_vx < -0.02:
                if realign_started_at is None:
                    realign_started_at = now
                if (now - realign_started_at) >= 0.35:
                    # Palet eksenine göre geri çıkış hareketini gösteren izometrik açı
                    cam_pos = clamp_inside_warehouse(
                        robot_rel_to_world(pal[0], pal[1], pal[5], -1.45, 1.50, 0.95)
                    )
                    tgt_pos = (0.5 * (bot[0] + pal[0]), 0.5 * (bot[1] + pal[1]), 0.14)
                    results["misaligned_realign_iso.png"] = capture_pose(
                        node, world, out_dir / "misaligned_realign_iso.png", cam_pos, tgt_pos, settle_sec=0.35
                    )
                    telemetry["realign_snapshot"] = {
                        "d_perp_m": round(d_perp, 4),
                        "lat_err_m": round(lat_err, 4),
                        "yaw_err_deg": round(math.degrees(yaw_err), 2),
                        "dock_vx": round(node.dock_cmd_vx, 3),
                    }
                    realign_captured = True

            # 3) Hizalanmış standoff / yaklaşma onboard görüntüsü (misaligned_onboard.png)
            # Realign sonrası (veya zaten iyi hizalıysa) palet kamerada ortalanmışken debug/onboard kare al.
            aligned_good = abs(lat_err) <= 0.055 and abs(yaw_err) <= math.radians(7.0)
            if (
                initial_captured
                and not onboard_captured
                and d_perp <= 0.92
                and (aligned_good or d_perp <= 0.72)
            ):
                img_msg = node.debug_img if node.debug_img is not None else node.onboard_img
                if img_msg is None:
                    img_msg = node.wait_for_fresh_image("debug_img", timeout_sec=1.5)
                if img_msg is None:
                    img_msg = node.wait_for_fresh_image("onboard_img", timeout_sec=1.5)
                if img_msg is not None:
                    bgr = ros_image_to_bgr(img_msg)
                    cv2.imwrite(str(out_dir / "misaligned_onboard.png"), bgr)
                    print(
                        f"[OK] misaligned_onboard.png kaydedildi ({bgr.shape[1]}x{bgr.shape[0]}, "
                        f"d_perp={d_perp:.3f}m, lat={lat_err:.3f}m, yaw={math.degrees(yaw_err):.1f}°).",
                        flush=True,
                    )
                    results["misaligned_onboard.png"] = True
                    telemetry["onboard_snapshot"] = {
                        "d_perp_m": round(d_perp, 4),
                        "lat_err_m": round(lat_err, 4),
                        "yaw_err_deg": round(math.degrees(yaw_err), 2),
                        "detected": node.pallet_detected,
                        "pallet_id": node.pallet_id,
                    }
                else:
                    results["misaligned_onboard.png"] = False
                onboard_captured = True

            # 4) Çatal ceplere temiz girerken yakın ön-çapraz çekim (misaligned_aligned_front.png)
            # Fork tips = x_base +0.66 m -> d_perp <= 0.65 m iken çatal uçları ceplerin içine girmiş olur.
            if (
                initial_captured
                and not aligned_front_captured
                and d_perp <= 0.65
                and (dock_fresh and node.dock_cmd_vx > 0.02 or d_perp <= 0.56)
            ):
                # Palet çerçevesinde ön-sol yakın alçak açı: her iki çatal bıçağının ceplere
                # sürtmeden/ezmeden temiz girişini net gösterir.
                cam_pos = clamp_inside_warehouse(
                    robot_rel_to_world(pal[0], pal[1], pal[5], -0.88, 0.86, 0.34)
                )
                tgt_pos = robot_rel_to_world(pal[0], pal[1], pal[5], -0.18, 0.0, 0.09)
                results["misaligned_aligned_front.png"] = capture_pose(
                    node, world, out_dir / "misaligned_aligned_front.png", cam_pos, tgt_pos, settle_sec=0.35
                )
                bot_now = gt.get(ROBOT_MODEL_NAME)
                pal_now = gt.get(PALLET_MODEL_NAME)
                if bot_now and pal_now:
                    d2, l2, y2 = pallet_front_offsets_gt(bot_now, pal_now)
                    telemetry["aligned_front_snapshot"] = {
                        "d_perp_m": round(d2, 4),
                        "lat_err_m": round(l2, 4),
                        "yaw_err_deg": round(math.degrees(y2), 2),
                    }
                aligned_front_captured = True

        # 5) Palet kaldırılmış halde yan görünüm (misaligned_lifted_side.png)
        if st in ("LIFT_AND_BACKOUT", "TRANSPORT") and not lifted_side_captured and bot is not None and pal is not None:
            fork_ok = node.fork_pos is not None and node.fork_pos >= 0.090
            pal_lifted = pal[2] >= 0.035
            if fork_ok and pal_lifted:
                if lift_ready_at is None:
                    lift_ready_at = now
                if (now - lift_ready_at) >= 0.25:
                    lead_x = -0.04 if st == "LIFT_AND_BACKOUT" else 0.04
                    cam_pos = clamp_inside_warehouse(
                        robot_rel_to_world(bot[0], bot[1], bot[5], 0.26 + lead_x, 1.45, 0.11)
                    )
                    tgt_pos = robot_rel_to_world(bot[0], bot[1], bot[5], 0.26 + lead_x, 0.0, 0.12)
                    results["misaligned_lifted_side.png"] = capture_pose(
                        node, world, out_dir / "misaligned_lifted_side.png", cam_pos, tgt_pos, settle_sec=0.40
                    )
                    pal_snap = gt.get(PALLET_MODEL_NAME)
                    bot_snap = gt.get(ROBOT_MODEL_NAME)
                    telemetry["lifted_side_snapshot"] = {
                        "state": st,
                        "fork_pos_m": round(float(node.fork_pos or 0.0), 4),
                        "pallet_z_m": round(float(pal_snap[2]) if pal_snap else -1.0, 4),
                        "robot_roll_deg": round(math.degrees(bot_snap[3]) if bot_snap else 0.0, 3),
                        "robot_pitch_deg": round(math.degrees(bot_snap[4]) if bot_snap else 0.0, 3),
                    }
                    lifted_side_captured = True

        if st in ("DONE", "FAILED"):
            break

    node.spin_wait(1.0)
    pal_end = gt.get(PALLET_MODEL_NAME)
    bot_end = gt.get(ROBOT_MODEL_NAME)
    b_pad_err = (
        math.hypot(pal_end[0] - DROP_PAD_XY[0], pal_end[1] - DROP_PAD_XY[1])
        if pal_end is not None
        else 99.0
    )

    telemetry["final_state"] = node.mission_state
    telemetry["state_history"] = node.state_history
    telemetry["gt_metrics"] = gt.snapshot()
    telemetry["imu_max_tilt_deg"] = round(math.degrees(node.max_imu_tilt), 3)
    telemetry["b_pad_err_m"] = round(b_pad_err, 4)
    if bot_end and pal_end:
        telemetry["final_poses"] = {
            "robot": {"x": round(bot_end[0], 4), "y": round(bot_end[1], 4), "yaw_deg": round(math.degrees(bot_end[5]), 2)},
            "pallet": {"x": round(pal_end[0], 4), "y": round(pal_end[1], 4), "z": round(pal_end[2], 4)},
        }
    telemetry["capture_results"] = results

    req_keys = [
        "misaligned_initial_iso.png",
        "misaligned_aligned_front.png",
        "misaligned_onboard.png",
        "misaligned_lifted_side.png",
    ]
    all_ok = (node.mission_state == "DONE") and all(results.get(k, False) for k in req_keys)
    return all_ok, results, telemetry


def run_loaded_scenario(
    node: Phase21CaptureNode,
    gt: Phase21GtMonitor,
    world: str,
    out_dir: Path,
    mission_timeout: float,
) -> Tuple[bool, Dict[str, bool], Dict[str, object]]:
    """Senaryo B: 5.0 kg palet + fork_carry=0.130 m + sürpriz engel + /e_stop görsel denetimi."""
    results: Dict[str, bool] = {}
    telemetry: Dict[str, object] = {
        "scenario": "loaded_5kg_fork013",
        "world": world,
        "surprise_box_xy": list(SURPRISE_BOX_XY),
    }

    if not replace_with_5kg_pallet(world):
        return False, results, telemetry

    node.spin_wait(1.5)
    settle_deadline = time.monotonic() + 10.0
    pal0 = None
    while time.monotonic() < settle_deadline:
        p = gt.get(PALLET_MODEL_NAME)
        if p is not None and abs(p[2]) <= 0.015:
            pal0 = p
            break
        rclpy.spin_once(node, timeout_sec=0.05)

    if pal0 is None:
        print(f"[HATA] 5.0 kg palet zemine oturmadı: {gt.get(PALLET_MODEL_NAME)}", flush=True)
        return False, results, telemetry

    telemetry["pallet_5kg_start_gt"] = {
        "x": round(pal0[0], 4),
        "y": round(pal0[1], 4),
        "z": round(pal0[2], 4),
    }
    print(f"[OK] 5.0 kg palet oturdu: {telemetry['pallet_5kg_start_gt']}", flush=True)

    telemetry["initial_pose_set"] = node.set_initial_pose(0.0, 0.0, 0.0)
    node.spin_wait(1.0)

    gt.start_tracking()
    node.t0_wall = time.monotonic()
    srv_ok, srv_msg = node.call_start_mission()
    telemetry["start_mission_service"] = {"success": srv_ok, "message": srv_msg}
    if not srv_ok:
        print(f"[HATA] Görev başlatılamadı: {srv_msg}", flush=True)
        return False, results, telemetry

    lift_side_captured = False
    lift_ready_at: Optional[float] = None
    box_spawned = False
    estop_done = False
    estop_done_wall: Optional[float] = None
    estop_stop_dist_gt: Optional[float] = None
    estop_trigger_speed: Optional[float] = None
    obstacle_captured = False

    deadline = time.monotonic() + mission_timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        now = time.monotonic()
        st = node.mission_state
        bot = gt.get(ROBOT_MODEL_NAME)
        pal = gt.get(PALLET_MODEL_NAME)

        # 1) 5 kg palet fork_carry=0.130 m yüksekte yan görünüm (loaded_lift_side.png)
        if st in ("LIFT_AND_BACKOUT", "TRANSPORT") and not lift_side_captured and bot is not None and pal is not None:
            fork_ok = node.fork_pos is not None and node.fork_pos >= 0.120
            pal_lifted = pal[2] >= 0.065
            if fork_ok and pal_lifted:
                if lift_ready_at is None:
                    lift_ready_at = now
                if (now - lift_ready_at) >= 0.25:
                    lead_x = -0.04 if st == "LIFT_AND_BACKOUT" else 0.04
                    # Yatay yan profil (z=0.14 m -> z=0.15 m): teker/caster zemin teması ve
                    # palet üstünün (0.289 m) LiDAR düzleminin (0.300 m) altında kaldığı net görünür.
                    cam_pos = clamp_inside_warehouse(
                        robot_rel_to_world(bot[0], bot[1], bot[5], 0.26 + lead_x, 1.52, 0.14)
                    )
                    tgt_pos = robot_rel_to_world(bot[0], bot[1], bot[5], 0.26 + lead_x, 0.0, 0.15)
                    results["loaded_lift_side.png"] = capture_pose(
                        node, world, out_dir / "loaded_lift_side.png", cam_pos, tgt_pos, settle_sec=0.40
                    )
                    pal_snap = gt.get(PALLET_MODEL_NAME)
                    bot_snap = gt.get(ROBOT_MODEL_NAME)
                    telemetry["loaded_lift_snapshot"] = {
                        "state": st,
                        "fork_pos_m": round(float(node.fork_pos or 0.0), 4),
                        "pallet_z_m": round(float(pal_snap[2]) if pal_snap else -1.0, 4),
                        "cargo_top_z_m": round((float(pal_snap[2]) + 0.210) if pal_snap else -1.0, 4),
                        "robot_roll_deg": round(math.degrees(bot_snap[3]) if bot_snap else 0.0, 3),
                        "robot_pitch_deg": round(math.degrees(bot_snap[4]) if bot_snap else 0.0, 3),
                    }
                    lift_side_captured = True

        # 2) TRANSPORT: sürpriz engel + /e_stop + engel çevresinden geçiş fotoğrafları
        if st == "TRANSPORT" and bot is not None:
            elapsed_t = now - (node.transport_enter_wall or now)
            moved_t = (
                math.hypot(
                    bot[0] - node.transport_start_bot_xy[0],
                    bot[1] - node.transport_start_bot_xy[1],
                )
                if node.transport_start_bot_xy is not None
                else 0.0
            )

            # 2a) Haritasız sürpriz engel spawn
            if not box_spawned and elapsed_t >= 1.5:
                dist_to_box = math.hypot(bot[0] - SURPRISE_BOX_XY[0], bot[1] - SURPRISE_BOX_XY[1])
                if dist_to_box >= 1.10:
                    ok_b = spawn_surprise_box(world)
                    box_spawned = True
                    telemetry["surprise_box_spawn"] = {
                        "ok": ok_b,
                        "bot_xy": [round(bot[0], 3), round(bot[1], 3)],
                        "dist_m": round(dist_to_box, 3),
                    }

            # 2b) Hareket halindeyken 1.5 s /e_stop ani fren testi
            spd_gt = gt.get_speed()
            if (
                box_spawned
                and not estop_done
                and moved_t >= 0.55
                and (spd_gt >= 0.08 or abs(node.odom_lin_x) >= 0.08)
            ):
                estop_trigger_speed = max(spd_gt, abs(node.odom_lin_x))
                pos0 = (bot[0], bot[1])
                print(
                    f"[E-STOP] Tetikleniyor @ bot=({pos0[0]:.3f}, {pos0[1]:.3f}), v={estop_trigger_speed:.3f} m/s",
                    flush=True,
                )
                gt.set_estop(True)
                hold_end = time.monotonic() + 1.5
                while time.monotonic() < hold_end:
                    node.estop_pub.publish(Bool(data=True))
                    rclpy.spin_once(node, timeout_sec=0.05)

                bot1 = gt.get(ROBOT_MODEL_NAME)
                pos1 = (bot1[0], bot1[1]) if bot1 is not None else pos0
                estop_stop_dist_gt = math.hypot(pos1[0] - pos0[0], pos1[1] - pos0[1])
                gt.set_estop(False)

                rel_end = time.monotonic() + 0.5
                while time.monotonic() < rel_end:
                    node.estop_pub.publish(Bool(data=False))
                    rclpy.spin_once(node, timeout_sec=0.05)

                estop_done = True
                estop_done_wall = time.monotonic()
                telemetry["estop"] = {
                    "trigger_speed_mps": round(estop_trigger_speed, 4),
                    "stop_dist_gt_m": round(estop_stop_dist_gt, 4),
                    "bot_xy": [round(pos1[0], 3), round(pos1[1], 3)],
                }
                print(
                    f"[E-STOP] Bırakıldı: stop_dist_gt={estop_stop_dist_gt:.4f} m",
                    flush=True,
                )

            # 2c) Yüklü taşıma ve sürpriz engel çevresinden geçiş anı (iso + top)
            if box_spawned and estop_done and not obstacle_captured:
                dist_box = math.hypot(bot[0] - SURPRISE_BOX_XY[0], bot[1] - SURPRISE_BOX_XY[1])
                since_estop = now - (estop_done_wall or now)
                if dist_box <= 1.55 or bot[0] <= 2.75 or since_estop >= 8.0:
                    mx = 0.5 * (bot[0] + SURPRISE_BOX_XY[0])
                    my = 0.5 * (bot[1] + SURPRISE_BOX_XY[1])
                    # Güneybatı açık alanından (raflardan tamamen uzak) yüksek izometrik açı
                    iso_cam = clamp_inside_warehouse((mx - 1.45, my - 1.50, 1.32))
                    iso_tgt = (mx, my, 0.22)
                    results["loaded_transport_obstacle_iso.png"] = capture_pose(
                        node,
                        world,
                        out_dir / "loaded_transport_obstacle_iso.png",
                        iso_cam,
                        iso_tgt,
                        settle_sec=0.35,
                    )

                    # Güncel GT ile dikey tepe açısı (robot + 5 kg palet + kırmızı sürpriz engel + koridor)
                    bot2 = gt.get(ROBOT_MODEL_NAME) or bot
                    mx2 = 0.5 * (bot2[0] + SURPRISE_BOX_XY[0])
                    my2 = 0.5 * (bot2[1] + SURPRISE_BOX_XY[1])
                    top_cam = clamp_inside_warehouse((mx2, my2, 4.30))
                    top_tgt = (mx2, my2, 0.0)
                    results["loaded_transport_top.png"] = capture_pose(
                        node,
                        world,
                        out_dir / "loaded_transport_top.png",
                        top_cam,
                        top_tgt,
                        settle_sec=0.35,
                    )
                    telemetry["obstacle_pass_snapshot"] = {
                        "bot_xy": [round(bot2[0], 3), round(bot2[1], 3)],
                        "dist_to_box_m": round(
                            math.hypot(bot2[0] - SURPRISE_BOX_XY[0], bot2[1] - SURPRISE_BOX_XY[1]),
                            3,
                        ),
                        "fork_pos_m": round(float(node.fork_pos or 0.0), 4),
                    }
                    obstacle_captured = True

        if st in ("DONE", "FAILED"):
            break

    node.spin_wait(1.2)

    # 3) DONE: B pedine temiz bırakılmış 5 kg palet + geri çekilmiş robot (loaded_drop_iso.png)
    bot_end = gt.get(ROBOT_MODEL_NAME)
    pal_end = gt.get(PALLET_MODEL_NAME)
    if bot_end is not None and pal_end is not None:
        mid_x = 0.5 * (bot_end[0] + pal_end[0])
        mid_y = 0.5 * (bot_end[1] + pal_end[1])
        drop_cam = clamp_inside_warehouse((mid_x - 1.55, mid_y - 0.55, 1.15))
        drop_tgt = (mid_x, mid_y + 0.08, 0.12)
        results["loaded_drop_iso.png"] = capture_pose(
            node, world, out_dir / "loaded_drop_iso.png", drop_cam, drop_tgt, settle_sec=0.90
        )

    b_pad_err = (
        math.hypot(pal_end[0] - DROP_PAD_XY[0], pal_end[1] - DROP_PAD_XY[1])
        if pal_end is not None
        else 99.0
    )
    telemetry["final_state"] = node.mission_state
    telemetry["state_history"] = node.state_history
    telemetry["gt_metrics"] = gt.snapshot()
    telemetry["imu_metrics"] = {
        "max_roll_deg": round(math.degrees(node.max_imu_roll), 3),
        "max_pitch_deg": round(math.degrees(node.max_imu_pitch), 3),
        "max_tilt_deg": round(math.degrees(node.max_imu_tilt), 3),
    }
    telemetry["lidar_transport_observation"] = {
        "msgs": node.scan_transport_msgs,
        "front_min_m": (
            round(node.scan_front_min_transport, 3)
            if math.isfinite(node.scan_front_min_transport)
            else None
        ),
        "hits_under_035m": node.scan_close_035_hits,
    }
    telemetry["b_pad_err_m"] = round(b_pad_err, 4)
    if bot_end and pal_end:
        telemetry["final_poses"] = {
            "robot": {"x": round(bot_end[0], 4), "y": round(bot_end[1], 4), "yaw_deg": round(math.degrees(bot_end[5]), 2)},
            "pallet": {"x": round(pal_end[0], 4), "y": round(pal_end[1], 4), "z": round(pal_end[2], 4)},
            "retract_sep_m": round(math.hypot(bot_end[0] - pal_end[0], bot_end[1] - pal_end[1]), 4),
        }
    telemetry["capture_results"] = results

    req_keys = [
        "loaded_lift_side.png",
        "loaded_transport_obstacle_iso.png",
        "loaded_transport_top.png",
        "loaded_drop_iso.png",
    ]
    all_ok = (node.mission_state == "DONE") and all(results.get(k, False) for k in req_keys)
    return all_ok, results, telemetry


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Faz 2.1 görsel denetim yakalayıcı (Senaryo A: hizasız docking, Senaryo B: 5 kg yük + sürpriz engel + /e_stop)"
    )
    parser.add_argument(
        "--scenario",
        required=True,
        choices=("misaligned", "loaded"),
        help="Çalıştırılacak Faz 2.1 görsel denetim senaryosu",
    )
    default_stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("artifacts/visual") / default_stamp,
        help="PNG ve telemetri JSON çıktılarının yazılacağı klasör",
    )
    parser.add_argument(
        "--world",
        default="warehouse_phase2",
        help="Gazebo dünya adı (kontrat §6: warehouse_phase2)",
    )
    parser.add_argument(
        "--pallet-y",
        type=float,
        default=0.12,
        help="Senaryo A kaçık palet Y ofseti [m] (varsayılan +0.12)",
    )
    parser.add_argument(
        "--pallet-yaw-deg",
        type=float,
        default=-15.0,
        help="Senaryo A kaçık palet yaw açısı [derece] (varsayılan -15.0)",
    )
    parser.add_argument(
        "--mission-timeout",
        type=float,
        default=210.0,
        help="Görev tamamlama zaman aşımı [sn]",
    )
    args = parser.parse_args()

    out_dir: Path = args.output_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    sdf_path = Path(__file__).resolve().parent / "inspector_camera.sdf"

    # Gözlem kamerası köprüsü kendi PGID oturumunda başlatılır (global pkill YASAK!)
    bridge_proc = subprocess.Popen(
        [
            "ros2", "run", "ros_gz_bridge", "parameter_bridge",
            "/inspector_camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "--ros-args", "-p", "use_sim_time:=true",
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
        start_new_session=True,
    )

    gt = Phase21GtMonitor(args.world)
    rclpy.init()
    node = Phase21CaptureNode(gt)

    try:
        # Robot ve palet GT akışı oturana kadar bekle
        gt_deadline = time.monotonic() + 20.0
        while time.monotonic() < gt_deadline:
            if gt.get(ROBOT_MODEL_NAME) is not None and gt.get(PALLET_MODEL_NAME) is not None:
                break
            rclpy.spin_once(node, timeout_sec=0.05)

        spawn_inspector_camera(sdf_path, args.world)
        node.spin_wait(1.5)

        if args.scenario == "misaligned":
            ok, results, telemetry = run_misaligned_scenario(
                node, gt, args.world, out_dir, args.pallet_y, args.pallet_yaw_deg, args.mission_timeout
            )
            telem_path = out_dir / "telemetry_misaligned.json"
        else:
            ok, results, telemetry = run_loaded_scenario(
                node, gt, args.world, out_dir, args.mission_timeout
            )
            telem_path = out_dir / "telemetry_loaded.json"

        telem_path.write_text(
            json.dumps(telemetry, indent=2, ensure_ascii=False), encoding="utf-8"
        )
        print(f"[INFO] Telemetri yazıldı: {telem_path}", flush=True)
        print(
            f"[SUMMARY {args.scenario}] ok={ok}, state={node.mission_state}, results={results}",
            flush=True,
        )
        return 0 if ok else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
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
