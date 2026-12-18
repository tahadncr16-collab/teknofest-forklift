#!/usr/bin/env python3
"""
Amaç: Faz 1b (EKF + AMCL + Nav2) simülasyonunda kayıtlı harita önizlemesini üretir,
      AMCL başlangıç pozunu set eder, çok açılı başlangıç görüntülerini alır,
      NavigateToPose ile otonom hedeflere sürüş yaparken ve varışta RViz2 (nav.rviz)
      ile hareket sonrası Gazebo görüntülerini yakalar.
Sahibi: visual-inspector
Kontrat: docs/INTERFACES.md §4 (topic'ler ve NavigateToPose), §5 (EKF/AMCL/Nav2),
         §6 (test_arena, forklift_bot), §7 (ROS_DOMAIN_ID=14, GZ_PARTITION=visual),
         docs/PHASE1B_PLAN.md (Kart 3), .agents/skills/visual-inspection/SKILL.md
"""

import argparse
import datetime
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Optional, Tuple

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from capture import (
    capture_pose,
    capture_rviz_screenshot,
    ros_image_to_bgr,
    spawn_inspector_camera,
)


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """Düzlemsel yaw (rad) açısını (x, y, z, w) birim kuaterniyona çevirir."""
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Kuaterniyondan (x, y, z, w) düzlemsel yaw (rad) açısını hesaplar."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def export_map_preview(pgm_path: Path, out_path: Path, scale: int = 4) -> bool:
    """
    Kayıtlı PGM haritasını görsel denetim için keskin (en yakın komşu ölçekli) PNG'ye çevirir.
    scale=4 seçimi: 0.05 m/px çözünürlüklü ~160x160 haritayı piksel bulanıklığı olmadan
    duvar ve engel sınırları net seçilebilecek boyuta (~640x640) büyütür.
    """
    if not pgm_path.exists():
        print(f"[HATA] Harita dosyası bulunamadı: {pgm_path}")
        return False
    img = cv2.imread(str(pgm_path), cv2.IMREAD_GRAYSCALE)
    if img is None:
        print(f"[HATA] PGM haritası okunamadı: {pgm_path}")
        return False
    if scale > 1:
        img = cv2.resize(
            img,
            (img.shape[1] * scale, img.shape[0] * scale),
            interpolation=cv2.INTER_NEAREST,
        )
    cv2.imwrite(str(out_path), img)
    print(f"[OK] {out_path.name} kaydedildi ({img.shape[1]}x{img.shape[0]}).")
    return True


class NavVisualCaptureNode(Node):
    """Gözlem kamerası, ön kamera, EKF/AMCL pozu, /initialpose ve NavigateToPose istemcisi."""

    def __init__(self) -> None:
        super().__init__(
            "visual_inspector_nav_capture",
            # AGENTS.md §4: simülasyondaki tüm ROS 2 düğümlerinde use_sim_time=true zorunlu
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.inspector_img: Optional[Image] = None
        self.onboard_img: Optional[Image] = None
        self.latest_odom: Optional[Odometry] = None
        self.latest_amcl: Optional[PoseWithCovarianceStamped] = None
        self.plan_count: int = 0

        self.create_subscription(
            Image, "/inspector_camera/image", self._on_inspector_img, reliable_qos
        )
        self.create_subscription(
            Image, "/front_camera/image_raw", self._on_onboard_img, reliable_qos
        )
        # Kontrat §4 & §5: EKF füzyonlu odometri (/odometry/filtered) birincil konum kaynağıdır
        self.create_subscription(
            Odometry, "/odometry/filtered", self._on_odom, reliable_qos
        )
        self.create_subscription(
            Odometry, "/odometry/filtered", self._on_odom, sensor_qos
        )
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl, reliable_qos
        )
        self.create_subscription(NavPath, "/plan", self._on_plan, reliable_qos)

        self.initialpose_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10
        )
        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")

    def _on_inspector_img(self, msg: Image) -> None:
        self.inspector_img = msg

    def _on_onboard_img(self, msg: Image) -> None:
        self.onboard_img = msg

    def _on_odom(self, msg: Odometry) -> None:
        self.latest_odom = msg

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        self.latest_amcl = msg

    def _on_plan(self, _msg: NavPath) -> None:
        self.plan_count += 1

    def spin_wait(self, duration_sec: float) -> None:
        """Belirtilen duvar saati süresi boyunca ROS 2 callback'lerini işler."""
        end = time.monotonic() + duration_sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_for_fresh_image(self, attr: str, timeout_sec: float = 10.0) -> Optional[Image]:
        """Önceki kareyi temizleyip taze bir görüntü karesi gelene kadar bekler."""
        setattr(self, attr, None)
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            img = getattr(self, attr)
            if img is not None:
                return img
        return None

    def get_robot_position(self, timeout_sec: float = 5.0) -> Tuple[float, float, float, float]:
        """
        Öncelikle /amcl_pose (map çerçevesi), yoksa /odometry/filtered üzerinden
        robotun (x, y, z, yaw) konumunu döner.
        """
        deadline = time.monotonic() + timeout_sec
        while self.latest_amcl is None and self.latest_odom is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.latest_amcl is not None:
            p = self.latest_amcl.pose.pose.position
            q = self.latest_amcl.pose.pose.orientation
            return (float(p.x), float(p.y), float(p.z), quat_to_yaw(q.x, q.y, q.z, q.w))
        if self.latest_odom is not None:
            p = self.latest_odom.pose.pose.position
            q = self.latest_odom.pose.pose.orientation
            return (float(p.x), float(p.y), float(p.z), quat_to_yaw(q.x, q.y, q.z, q.w))
        self.get_logger().warning("Konum alınamadı, (0, 0, 0, 0) varsayılıyor.")
        return (0.0, 0.0, 0.0, 0.0)

    def set_initial_pose(
        self, x: float = 0.0, y: float = 0.0, yaw: float = 0.0, wait_timeout: float = 15.0
    ) -> bool:
        """
        AMCL başlangıç pozunu /initialpose üzerinden yayınlar ve /amcl_pose yanıtını bekler.
        Yayın 3 kez tekrarlanır çünkü AMCL başlangıç aboneliği yeni aktifleşmiş olabilir.
        """
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        # AMCL parçacık bulutunun başlangıçta sıkı yakınsaması için standart küçük kovaryans
        cov = [0.0] * 36
        cov[0] = 0.25   # x varyansı (m^2)
        cov[7] = 0.25   # y varyansı (m^2)
        cov[35] = 0.0685  # yaw varyansı (rad^2, ~15 derece^2)
        msg.pose.covariance = cov

        self.latest_amcl = None
        for _ in range(3):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.initialpose_pub.publish(msg)
            self.spin_wait(0.5)

        deadline = time.monotonic() + wait_timeout
        while self.latest_amcl is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

        if self.latest_amcl is not None:
            p = self.latest_amcl.pose.pose.position
            print(f"[OK] AMCL başlangıç pozu onaylandı: x={p.x:.3f}, y={p.y:.3f}")
            return True
        print("[UYARI] /amcl_pose yanıtı zaman aşımına uğradı.")
        return False

    def navigate_to_pose(
        self,
        x: float,
        y: float,
        yaw: float,
        timeout_sec: float = 60.0,
        mid_rviz_path: Optional[Path] = None,
        mid_delay_sec: float = 1.5,
    ) -> Tuple[bool, float, Optional[bool]]:
        """
        /navigate_to_pose action'ı ile hedefe otonom gider.
        mid_rviz_path verilirse rota planlandıktan mid_delay_sec sonra sürüş sırasında
        RViz2 ekran görüntüsü alır (Global/Local Path görünürlüğü için).
        """
        if not self.nav_client.wait_for_server(timeout_sec=25.0):
            print("[HATA] /navigate_to_pose action sunucusu hazır değil.")
            return (False, 0.0, None)

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        plans_before = self.plan_count
        start_t = time.monotonic()
        send_future = self.nav_client.send_goal_async(goal)
        while not send_future.done() and (time.monotonic() - start_t) < 10.0:
            rclpy.spin_once(self, timeout_sec=0.05)

        if not send_future.done():
            print("[HATA] NavigateToPose hedef gönderimi zaman aşımına uğradı.")
            return (False, time.monotonic() - start_t, None)

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            print("[HATA] NavigateToPose hedefi reddedildi.")
            return (False, time.monotonic() - start_t, None)

        print(f"[INFO] Hedef kabul edildi: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}")
        result_future = goal_handle.get_result_async()
        mid_captured = False
        mid_ok: Optional[bool] = None
        plan_seen_at: Optional[float] = None

        while not result_future.done() and (time.monotonic() - start_t) < timeout_sec:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            if plan_seen_at is None and self.plan_count > plans_before:
                plan_seen_at = now
            # Sürüş esnasında plan çiziliyken RViz2 yakala
            if (
                mid_rviz_path is not None
                and not mid_captured
                and (
                    (plan_seen_at is not None and (now - plan_seen_at) >= mid_delay_sec)
                    or (now - start_t) >= (mid_delay_sec + 1.5)
                )
            ):
                mid_ok = capture_rviz_screenshot(mid_rviz_path, wait_sec=0.5)
                mid_captured = True

        elapsed = time.monotonic() - start_t
        if not result_future.done():
            print(f"[HATA] Hedef {timeout_sec:.0f} sn içinde tamamlanamadı; iptal ediliyor.")
            goal_handle.cancel_goal_async()
            return (False, elapsed, mid_ok)

        res = result_future.result()
        # action_msgs/GoalStatus.STATUS_SUCCEEDED == 4
        succeeded = res is not None and res.status == 4
        print(f"[{'OK' if succeeded else 'HATA'}] Hedef sonucu: status={res.status if res else 'None'} ({elapsed:.1f} sn)")
        return (succeeded, elapsed, mid_ok)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Faz 1b Nav2 + RViz2 + Gazebo çok açılı görsel denetim yakalayıcı"
    )
    default_stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("artifacts/visual") / default_stamp,
        help="PNG çıktılarının yazılacağı klasör",
    )
    parser.add_argument("--world", default="test_arena", help="Gazebo dünya adı (kontrat: test_arena)")
    parser.add_argument(
        "--map-pgm",
        type=Path,
        default=Path("src/robot_navigation/maps/test_arena.pgm"),
        help="PNG önizlemesi üretilecek kayıtlı PGM harita dosyası",
    )
    parser.add_argument("--skip-rviz", action="store_true", help="RViz2 ekran görüntülerini atla")
    args = parser.parse_args()

    out_dir: Path = args.output_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    sdf_path = Path(__file__).resolve().parent / "inspector_camera.sdf"

    results = {}
    telemetry = {}

    # 1. Harita önizlemesi (PGM -> PNG)
    results["map_preview.png"] = export_map_preview(args.map_pgm.resolve(), out_dir / "map_preview.png")

    # Gözlem kamerası görüntüsünü ROS 2'ye aktaran izole bridge süreci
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

    rclpy.init()
    node = NavVisualCaptureNode()

    try:
        spawn_inspector_camera(sdf_path, args.world)
        node.spin_wait(2.0)

        # 2. AMCL başlangıç pozunu (0, 0, 0) set et
        amcl_ok = node.set_initial_pose(0.0, 0.0, 0.0, wait_timeout=15.0)
        telemetry["initial_pose_set"] = amcl_ok
        node.spin_wait(1.0)

        rx, ry, rz, ryaw = node.get_robot_position()
        telemetry["initial_pose"] = {"x": rx, "y": ry, "z": rz, "yaw": ryaw}
        print(f"[INFO] Başlangıç robot konumu: x={rx:.3f}, y={ry:.3f}, z={rz:.3f}, yaw={ryaw:.3f}")

        # 3. Başlangıç statik çok açılı çekimler
        static_poses = [
            ("iso", (rx + 1.5, ry + 1.5, 1.2), (rx, ry, 0.15)),
            ("side", (rx + 0.0, ry + 1.8, 0.10), (rx, ry, 0.10)),
            ("front", (rx + 1.8, ry + 0.0, 0.35), (rx, ry, 0.12)),
            ("top", (rx + 0.0, ry + 0.0, 3.0), (rx, ry, 0.0)),
            ("rear", (rx - 1.8, ry + 0.0, 0.50), (rx, ry, 0.12)),
        ]
        for name, cam_pos, target_pos in static_poses:
            results[f"{name}.png"] = capture_pose(
                node, args.world, out_dir / f"{name}.png", cam_pos, target_pos
            )

        # Robotun kendi ön kamerası (/front_camera/image_raw -> onboard.png)
        onboard_msg = node.wait_for_fresh_image("onboard_img", timeout_sec=10.0)
        if onboard_msg is not None:
            bgr = ros_image_to_bgr(onboard_msg)
            cv2.imwrite(str(out_dir / "onboard.png"), bgr)
            print(f"[OK] onboard.png kaydedildi ({bgr.shape[1]}x{bgr.shape[0]}).")
            results["onboard.png"] = True
        else:
            print("[HATA] /front_camera/image_raw karesi alınamadı.")
            results["onboard.png"] = False

        # 4. Otonom navigasyon: Hedef 1 (1.20, 0.00, yaw=0.0) -> Hedef 2 (0.50, 1.50, yaw=1.57)
        # Hedef 1 düz ileri doğrulama, Hedef 2 dönüş + çapraz rota (Global/Local Path için net görünüm)
        g1_ok, g1_sec, _ = node.navigate_to_pose(1.20, 0.00, 0.0, timeout_sec=60.0)
        g1x, g1y, g1z, g1yaw = node.get_robot_position()
        telemetry["goal_1"] = {
            "target": {"x": 1.20, "y": 0.00, "yaw": 0.0},
            "succeeded": g1_ok,
            "elapsed_sec": round(g1_sec, 2),
            "reached": {"x": g1x, "y": g1y, "z": g1z, "yaw": g1yaw},
        }

        mid_path = None if args.skip_rviz else (out_dir / "rviz_nav_path.png")
        g2_ok, g2_sec, mid_rviz_ok = node.navigate_to_pose(
            0.50, 1.50, 1.57, timeout_sec=60.0, mid_rviz_path=mid_path, mid_delay_sec=1.5
        )
        if mid_path is not None:
            results["rviz_nav_path.png"] = bool(mid_rviz_ok)

        node.spin_wait(1.0)
        mx, my, mz, myaw = node.get_robot_position()
        telemetry["goal_2"] = {
            "target": {"x": 0.50, "y": 1.50, "yaw": 1.57},
            "succeeded": g2_ok,
            "elapsed_sec": round(g2_sec, 2),
            "reached": {"x": mx, "y": my, "z": mz, "yaw": myaw},
        }
        print(f"[INFO] Nav2 varış konumu: x={mx:.3f}, y={my:.3f}, z={mz:.3f}, yaw={myaw:.3f}")

        # 5. Varış sonrası RViz2 ekran görüntüsü
        if not args.skip_rviz:
            results["rviz_nav.png"] = capture_rviz_screenshot(out_dir / "rviz_nav.png", wait_sec=1.5)

        # 6. Hareket sonrası Gazebo görüntüleri (iso_after_move.png, top_after_move.png)
        move_poses = [
            ("iso_after_move", (mx + 1.5, my + 1.5, 1.2), (mx, my, 0.15)),
            ("top_after_move", (mx + 0.0, my + 0.0, 3.0), (mx, my, 0.0)),
        ]
        for name, cam_pos, target_pos in move_poses:
            results[f"{name}.png"] = capture_pose(
                node, args.world, out_dir / f"{name}.png", cam_pos, target_pos
            )

        telemetry["capture_results"] = results
        (out_dir / "telemetry.json").write_text(
            json.dumps(telemetry, indent=2, ensure_ascii=False), encoding="utf-8"
        )
        print(f"[INFO] Özet telemetri yazıldı: {out_dir / 'telemetry.json'}")
        all_ok = all(results.values()) and g1_ok and g2_ok
        return 0 if all_ok else 1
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
