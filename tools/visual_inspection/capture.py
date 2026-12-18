#!/usr/bin/env python3
"""
Amaç: Çalışan Gazebo Harmonic + ROS 2 simülasyonundan çok açılı (iso, side, front, top, rear),
      onboard kamera, hareket sonrası ve RViz2 ekran görüntülerini otomatik olarak yakalar.
Sahibi: visual-inspector
Kontrat: docs/INTERFACES.md §4 (topic'ler ve TwistStamped), §6 (test_arena, forklift_bot),
         §7 (ROS_DOMAIN_ID=14, GZ_PARTITION=visual), .agents/skills/visual-inspection/SKILL.md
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
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image


def look_at_quaternion(
    cam_pos: Tuple[float, float, float],
    target_pos: Tuple[float, float, float],
) -> Tuple[float, float, float, float]:
    """
    Gazebo kamera sensörü yerel +X eksenine bakar, +Y sol, +Z yukarıdır (REP-103).
    Verilen kamera konumundan hedef noktaya bakan birim kuaterniyonu (x, y, z, w) hesaplar.
    """
    fx = target_pos[0] - cam_pos[0]
    fy = target_pos[1] - cam_pos[1]
    fz = target_pos[2] - cam_pos[2]
    norm = math.sqrt(fx * fx + fy * fy + fz * fz)
    if norm < 1e-6:
        return (0.0, 0.0, 0.0, 1.0)
    forward = np.array([fx / norm, fy / norm, fz / norm], dtype=np.float64)

    # Tam aşağı/yukarı bakışta (top pozu) gimbal kilidini önlemek için referans yukarı eksenini +X seç
    if abs(forward[2]) > 0.999:
        up_ref = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    else:
        up_ref = np.array([0.0, 0.0, 1.0], dtype=np.float64)

    left = np.cross(up_ref, forward)
    left /= np.linalg.norm(left)
    up = np.cross(forward, left)

    # Sütun vektörleri [forward, left, up] sağ el ortonormal dönme matrisini oluşturur
    R = np.column_stack((forward, left, up))
    trace = R[0, 0] + R[1, 1] + R[2, 2]

    if trace > 0.0:
        s = 0.5 / math.sqrt(trace + 1.0)
        qw = 0.25 / s
        qx = (R[2, 1] - R[1, 2]) * s
        qy = (R[0, 2] - R[2, 0]) * s
        qz = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s

    return (float(qx), float(qy), float(qz), float(qw))


def ros_image_to_bgr(msg: Image) -> np.ndarray:
    """sensor_msgs/Image mesajını OpenCV BGR dizisine dönüştürür (cv_bridge bağımlılığı olmadan)."""
    arr = np.frombuffer(msg.data, dtype=np.uint8)
    enc = msg.encoding.lower()
    if enc in ("rgb8", "rgba8"):
        channels = 4 if enc == "rgba8" else 3
        img = arr.reshape((msg.height, msg.width, channels))
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR if channels == 4 else cv2.COLOR_RGB2BGR)
    if enc in ("bgr8", "bgra8"):
        channels = 4 if enc == "bgra8" else 3
        img = arr.reshape((msg.height, msg.width, channels))
        return img[:, :, :3].copy()
    if enc == "mono8":
        img = arr.reshape((msg.height, msg.width))
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    raise ValueError(f"Desteklenmeyen görüntü kodlaması: {msg.encoding}")


class VisualCaptureNode(Node):
    """Gözlem kamerası, robot ön kamerası, odometri dinleyici ve teleop komut yayıncısı."""

    def __init__(self) -> None:
        super().__init__(
            "visual_inspector_capture",
            # AGENTS.md §4: simülasyondaki tüm ROS 2 düğümlerinde use_sim_time=true zorunlu
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        # Sensör görüntüleri için düşük gecikmeli son kareyi tutan QoS profili
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.inspector_img: Optional[Image] = None
        self.onboard_img: Optional[Image] = None
        self.latest_odom: Optional[Odometry] = None

        self.create_subscription(
            Image, "/inspector_camera/image", self._on_inspector_img, reliable_qos
        )
        # /front_camera/image_raw ros_gz_bridge varsayılan RELIABLE yayınlar; uyumluluk için RELIABLE dinlenir
        self.create_subscription(
            Image, "/front_camera/image_raw", self._on_onboard_img, reliable_qos
        )
        self.create_subscription(Odometry, "/odom", self._on_odom, sensor_qos)
        self.create_subscription(Odometry, "/odom", self._on_odom, reliable_qos)

        # Kontrat §4: teleop girişi TwistStamped tipinde /cmd_vel/teleop (öncelik 100)
        self.cmd_pub = self.create_publisher(TwistStamped, "/cmd_vel/teleop", 10)

    def _on_inspector_img(self, msg: Image) -> None:
        self.inspector_img = msg

    def _on_onboard_img(self, msg: Image) -> None:
        self.onboard_img = msg

    def _on_odom(self, msg: Odometry) -> None:
        self.latest_odom = msg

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
        """/odom üzerinden robotun (x, y, z, yaw) konumunu döner; veri yoksa (0,0,0,0)."""
        deadline = time.monotonic() + timeout_sec
        while self.latest_odom is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.latest_odom is None:
            self.get_logger().warning("/odom alınamadı, robot konumu (0, 0, 0) varsayılıyor.")
            return (0.0, 0.0, 0.0, 0.0)
        p = self.latest_odom.pose.pose.position
        q = self.latest_odom.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return (float(p.x), float(p.y), float(p.z), float(yaw))

    def send_cmd(self, linear_x: float, angular_z: float, duration_sec: float) -> None:
        """TwistStamped hız komutunu 20 Hz ile belirtilen süre boyunca yayınlar."""
        end = time.monotonic() + duration_sec
        while time.monotonic() < end:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_footprint"
            msg.twist.linear.x = float(linear_x)
            msg.twist.angular.z = float(angular_z)
            self.cmd_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.03)


def spawn_inspector_camera(sdf_path: Path, world: str) -> None:
    """inspector_camera.sdf modelini Gazebo dünyasına ekler."""
    cmd = [
        "ros2",
        "run",
        "ros_gz_sim",
        "create",
        "-world",
        world,
        "-file",
        str(sdf_path),
        "-name",
        "inspector_camera",
        "-x",
        "1.5",
        "-y",
        "1.5",
        "-z",
        "1.2",
    ]
    res = subprocess.run(cmd, capture_output=True, text=True, timeout=20)
    if res.returncode != 0:
        print(f"[UYARI] inspector_camera spawn çıktısı (rc={res.returncode}): {res.stderr.strip()}")
    else:
        print("[OK] inspector_camera dünyaya eklendi.")


def set_camera_pose(
    world: str,
    cam_pos: Tuple[float, float, float],
    target_pos: Tuple[float, float, float],
) -> bool:
    """gz service /world/<world>/set_pose çağrısı ile gözlem kamerasını taşır."""
    qx, qy, qz, qw = look_at_quaternion(cam_pos, target_pos)
    req = (
        f'name: "inspector_camera", '
        f"position: {{x: {cam_pos[0]:.4f}, y: {cam_pos[1]:.4f}, z: {cam_pos[2]:.4f}}}, "
        f"orientation: {{x: {qx:.6f}, y: {qy:.6f}, z: {qz:.6f}, w: {qw:.6f}}}"
    )
    cmd = [
        "gz",
        "service",
        "-s",
        f"/world/{world}/set_pose",
        "--reqtype",
        "gz.msgs.Pose",
        "--reptype",
        "gz.msgs.Boolean",
        "--timeout",
        "3000",
        "--req",
        req,
    ]
    res = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
    ok = res.returncode == 0 and "true" in res.stdout.lower()
    if not ok:
        print(f"[HATA] set_pose başarısız: rc={res.returncode} out={res.stdout.strip()} err={res.stderr.strip()}")
    return ok


def capture_pose(
    node: VisualCaptureNode,
    world: str,
    out_path: Path,
    cam_pos: Tuple[float, float, float],
    target_pos: Tuple[float, float, float],
    settle_sec: float = 1.0,
) -> bool:
    """Kamerayı belirtilen poza taşır, settle_sec bekler ve taze kareyi PNG kaydeder."""
    if not set_camera_pose(world, cam_pos, target_pos):
        return False
    # SKILL.md: her pozdan sonra 1 sn beklenip kare kaydedilir
    node.spin_wait(settle_sec)
    msg = node.wait_for_fresh_image("inspector_img", timeout_sec=10.0)
    if msg is None:
        print(f"[HATA] {out_path.name} için /inspector_camera/image karesi alınamadı.")
        return False
    bgr = ros_image_to_bgr(msg)
    cv2.imwrite(str(out_path), bgr)
    print(f"[OK] {out_path.name} kaydedildi ({bgr.shape[1]}x{bgr.shape[0]}).")
    return True


def find_rviz_pid_in_pgid(sim_pgid: int) -> Optional[int]:
    """
    Yalnızca belirtilen PGID süreç grubunun içindeki rviz2 sürecinin PID'sini bulur.
    Amaç: Kullanıcının ROS_DOMAIN_ID=0 üzerinde açık olabilecek kendi RViz2 penceresine
    asla dokunmadan yalnızca bu denetim oturumuna ait RViz2 penceresini hedeflemek.
    """
    try:
        res = subprocess.run(
            ["ps", "-eo", "pid=,pgid=,comm="],
            capture_output=True,
            text=True,
            timeout=5,
        )
        if res.returncode != 0:
            return None
        for line in res.stdout.splitlines():
            parts = line.strip().split(None, 2)
            if len(parts) < 3:
                continue
            pid_s, pgid_s, comm = parts
            if int(pgid_s) == sim_pgid and "rviz2" in comm:
                return int(pid_s)
    except Exception:
        return None
    return None


def capture_rviz_screenshot(
    out_path: Path,
    wait_sec: float = 2.0,
    rviz_pid: Optional[int] = None,
    sim_pgid: Optional[int] = None,
) -> bool:
    """
    X11 DISPLAY üzerinde açık RViz2 penceresini öne alıp scrot ile kaydeder.
    rviz_pid veya sim_pgid verilirse yalnızca ilgili PID'ye ait pencere aranır;
    kullanıcının başka bir domain'deki RViz2 penceresi asla yakalanmaz.
    """
    env = os.environ.copy()
    env.setdefault("DISPLAY", ":1")

    target_pid = rviz_pid
    if target_pid is None and sim_pgid is not None:
        target_pid = find_rviz_pid_in_pgid(sim_pgid)
        if target_pid is None:
            print(f"[UYARI] PGID={sim_pgid} içinde rviz2 süreci bulunamadı; {out_path.name} atlandı.")
            return False

    win_ids = []
    if target_pid is not None:
        # Önce yalnızca görünür pencereleri ara (Qt'nin görünmez yardımcı pencerelerini ele)
        for extra in (["--onlyvisible", "--pid", str(target_pid)], ["--pid", str(target_pid)]):
            search = subprocess.run(
                ["xdotool", "search", *extra],
                capture_output=True,
                text=True,
                env=env,
                timeout=5,
            )
            win_ids = [w.strip() for w in search.stdout.splitlines() if w.strip()]
            if win_ids:
                break
        if not win_ids:
            print(f"[UYARI] PID={target_pid} için X11 RViz2 penceresi bulunamadı; {out_path.name} atlandı.")
            return False
    else:
        search = subprocess.run(
            ["xdotool", "search", "--onlyvisible", "--name", "RViz"],
            capture_output=True,
            text=True,
            env=env,
            timeout=5,
        )
        win_ids = [w.strip() for w in search.stdout.splitlines() if w.strip()]
        if not win_ids:
            print(f"[UYARI] Açık RViz2 penceresi bulunamadı; {out_path.name} atlandı.")
            return False

    # Birden fazla pencere dönmüşse başlığında RViz geçen en büyük/ana pencereyi seç
    win_id = win_ids[-1]
    for candidate in win_ids:
        name_res = subprocess.run(
            ["xdotool", "getwindowname", candidate],
            capture_output=True,
            text=True,
            env=env,
            timeout=3,
        )
        if "rviz" in name_res.stdout.lower():
            win_id = candidate
            break

    subprocess.run(
        ["xdotool", "windowactivate", "--sync", win_id],
        capture_output=True,
        text=True,
        env=env,
        timeout=5,
    )
    time.sleep(wait_sec)
    res = subprocess.run(
        ["scrot", "-u", "-o", str(out_path)],
        capture_output=True,
        text=True,
        env=env,
        timeout=10,
    )
    if res.returncode != 0 or not out_path.exists():
        # Yalnızca aktif pencere başarısız olursa pencereyi tekrar yükseltip dene
        subprocess.run(
            ["xdotool", "windowraise", win_id],
            capture_output=True,
            text=True,
            env=env,
            timeout=5,
        )
        time.sleep(0.3)
        res = subprocess.run(
            ["scrot", "-u", "-o", str(out_path)],
            capture_output=True,
            text=True,
            env=env,
            timeout=10,
        )
    if out_path.exists():
        pid_note = f", PID={target_pid}" if target_pid is not None else ""
        print(f"[OK] {out_path.name} kaydedildi (pencere ID: {win_id}{pid_note}).")
        return True
    print(f"[HATA] {out_path.name} yakalanamadı: {res.stderr.strip()}")
    return False


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Gazebo + ROS 2 çok açılı görsel denetim görüntü yakalayıcı"
    )
    default_stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("artifacts/visual") / default_stamp,
        help="PNG çıktılarının yazılacağı klasör",
    )
    parser.add_argument("--world", default="test_arena", help="Gazebo dünya adı (kontrat: test_arena)")
    parser.add_argument("--capture-rviz", action="store_true", help="Açık RViz2 penceresini rviz.png olarak yakala")
    parser.add_argument("--skip-move", action="store_true", help="Hareket testini atla")
    args = parser.parse_args()

    out_dir: Path = args.output_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    sdf_path = Path(__file__).resolve().parent / "inspector_camera.sdf"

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
    node = VisualCaptureNode()
    results = {}
    telemetry = {}

    try:
        spawn_inspector_camera(sdf_path, args.world)
        node.spin_wait(2.0)

        rx, ry, rz, ryaw = node.get_robot_position()
        telemetry["initial_odom"] = {"x": rx, "y": ry, "z": rz, "yaw": ryaw}
        print(f"[INFO] Başlangıç robot konumu: x={rx:.3f}, y={ry:.3f}, z={rz:.3f}, yaw={ryaw:.3f}")

        # SKILL.md §Yöntem tablosundaki 5 standart açı (robota göre göreli)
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

        # Hareket testi: 2 sn ileri (0.3 m/s) + 1 sn dönüş (0.8 rad/s)
        if not args.skip_move:
            print("[INFO] Hareket testi başlıyor: 2.0 sn ileri (0.3 m/s) + 1.0 sn dönüş (0.8 rad/s)...")
            node.send_cmd(0.3, 0.0, 2.0)
            node.send_cmd(0.0, 0.8, 1.0)
            node.send_cmd(0.0, 0.0, 0.5)
            node.spin_wait(0.5)

            mx, my, mz, myaw = node.get_robot_position()
            telemetry["after_move_odom"] = {"x": mx, "y": my, "z": mz, "yaw": myaw}
            print(f"[INFO] Hareket sonrası robot konumu: x={mx:.3f}, y={my:.3f}, z={mz:.3f}, yaw={myaw:.3f}")

            move_poses = [
                ("iso_after_move", (mx + 1.5, my + 1.5, 1.2), (mx, my, 0.15)),
                ("top_after_move", (mx + 0.0, my + 0.0, 3.0), (mx, my, 0.0)),
            ]
            for name, cam_pos, target_pos in move_poses:
                results[f"{name}.png"] = capture_pose(
                    node, args.world, out_dir / f"{name}.png", cam_pos, target_pos
                )

        if args.capture_rviz:
            results["rviz.png"] = capture_rviz_screenshot(out_dir / "rviz.png")

        telemetry["capture_results"] = results
        (out_dir / "telemetry.json").write_text(
            json.dumps(telemetry, indent=2, ensure_ascii=False), encoding="utf-8"
        )
        print(f"[INFO] Özet telemetri yazıldı: {out_dir / 'telemetry.json'}")
        return 0 if all(results.values()) else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        # Yalnızca bu script'in başlattığı bridge süreç grubunu temiz kapat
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
