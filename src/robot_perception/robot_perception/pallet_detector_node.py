#!/usr/bin/env python3
# Amaç: Klasik OpenCV 4.6 ArUco (DICT_4X4_50) + RGB-D derinlik füzyonlu palet poz kestirim düğümü.
# Sahibi: perception-engineer
# Kontrat: docs/INTERFACES.md §2, §3, §4 (/perception/*); docs/DECISIONS.md D-009, D-013; docs/PHASE2_PLAN.md

import math
from typing import Dict, Iterable, Optional, Tuple

import cv2
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PoseStamped, TransformStamped
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Int32, String
import tf2_ros


# Desteklenen OpenCV 4.6 ArUco sözlük adları (D-009: deterministik klasik yöntem).
ARUCO_DICTIONARIES = {
    'DICT_4X4_50': cv2.aruco.DICT_4X4_50,
    'DICT_4X4_100': cv2.aruco.DICT_4X4_100,
    'DICT_4X4_250': cv2.aruco.DICT_4X4_250,
    'DICT_5X5_50': cv2.aruco.DICT_5X5_50,
    'DICT_5X5_100': cv2.aruco.DICT_5X5_100,
    'DICT_6X6_50': cv2.aruco.DICT_6X6_50,
    'DICT_6X6_100': cv2.aruco.DICT_6X6_100,
}


def wrap_angle(angle: float) -> float:
    """Açıyı [-pi, +pi] aralığına indirger."""
    return math.atan2(math.sin(angle), math.cos(angle))


def stamp_to_ns(stamp) -> int:
    """ROS 2 builtin_interfaces/Time damgasını nanosaniye tamsayısına çevirir."""
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """Düzlemsel (Z ekseni) yaw açısını (x, y, z, w) kuaterniyonuna çevirir."""
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def quaternion_to_rotation_matrix(
    qx: float, qy: float, qz: float, qw: float
) -> np.ndarray:
    """Birim kuaterniyonu (x, y, z, w) 3x3 rotasyon matrisine dönüştürür."""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-12:
        return np.eye(3, dtype=np.float64)
    x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=np.float64)


def transform_msg_to_rt(tf_msg: TransformStamped) -> Tuple[np.ndarray, np.ndarray]:
    """TransformStamped mesajından (R_target_source, t_target_source) çıkarır."""
    tr = tf_msg.transform.translation
    rot = tf_msg.transform.rotation
    rotation = quaternion_to_rotation_matrix(rot.x, rot.y, rot.z, rot.w)
    translation = np.array([tr.x, tr.y, tr.z], dtype=np.float64)
    return rotation, translation


def build_aruco_dictionary(dict_name: str):
    """OpenCV 4.6 API ile istenen ArUco sözlüğünü oluşturur."""
    if dict_name not in ARUCO_DICTIONARIES:
        supported = ', '.join(sorted(ARUCO_DICTIONARIES.keys()))
        raise ValueError(f'Desteklenmeyen ArUco sözlüğü: {dict_name} (desteklenenler: {supported})')
    return cv2.aruco.Dictionary_get(ARUCO_DICTIONARIES[dict_name])


def build_aruco_parameters():
    """OpenCV 4.6 dedektör parametrelerini alt-piksel köşe hassasiyetiyle oluşturur."""
    params = cv2.aruco.DetectorParameters_create()
    # Alt-piksel köşe iyileştirme, 0.10 m etikette solvePnP açı hatasını dramatik azaltır.
    if hasattr(cv2.aruco, 'CORNER_REFINE_SUBPIX'):
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.cornerRefinementWinSize = 5
        params.cornerRefinementMaxIterations = 30
        params.cornerRefinementMinAccuracy = 0.01
    return params


def build_marker_object_points(marker_size: float) -> np.ndarray:
    """SOLVEPNP_IPPE_SQUARE ile uyumlu 4 ArUco köşesini etiket çerçevesinde döndürür.

    Köşe sırası OpenCV detectMarkers çıktısıyla birebir aynıdır: sol-üst, sağ-üst, sağ-alt, sol-alt.
    Sağ-el kuralına göre +Z_marker etiket düzleminden dışarı, yani kameraya doğru bakar.
    """
    half = 0.5 * float(marker_size)
    return np.array([
        [-half, half, 0.0],
        [half, half, 0.0],
        [half, -half, 0.0],
        [-half, -half, 0.0],
    ], dtype=np.float64)


def fuse_depth_with_tvec(
    tvec: np.ndarray,
    corners_px: np.ndarray,
    depth_img: Optional[np.ndarray],
    rgb_shape_hw: Tuple[int, int],
    roi_ratio: float,
    max_diff: float,
    min_range: float = 0.15,
    max_range: float = 6.0,
) -> Tuple[np.ndarray, Optional[float], bool]:
    """Etiket merkez ROI derinlik medyanı ile PnP tvec vektörünü ışın boyunca ölçekler.

    Pinhole RGB-D kameralarda derinlik görüntüsü optik +Z mesafesini taşır; bu yüzden
    tvec * (z_depth / tvec[2]) işlemi piksel doğrultusunu korurken monoküler Z-gürültüsünü giderir.
    """
    tvec_out = np.asarray(tvec, dtype=np.float64).reshape(3).copy()
    if depth_img is None or tvec_out[2] <= 1e-6:
        return tvec_out, None, False

    rgb_h, rgb_w = rgb_shape_hw
    dep_h, dep_w = depth_img.shape[:2]
    if rgb_h <= 0 or rgb_w <= 0 or dep_h <= 0 or dep_w <= 0:
        return tvec_out, None, False

    pts = np.asarray(corners_px, dtype=np.float64).reshape(-1, 2)
    scale_x = dep_w / float(rgb_w)
    scale_y = dep_h / float(rgb_h)
    xs = pts[:, 0] * scale_x
    ys = pts[:, 1] * scale_y

    cx = 0.5 * (float(xs.min()) + float(xs.max()))
    cy = 0.5 * (float(ys.min()) + float(ys.max()))
    clamped_ratio = min(max(float(roi_ratio), 0.05), 1.0)
    half_w = max(0.5 * (float(xs.max()) - float(xs.min())) * clamped_ratio, 1.0)
    half_h = max(0.5 * (float(ys.max()) - float(ys.min())) * clamped_ratio, 1.0)

    x0 = max(int(math.floor(cx - half_w)), 0)
    x1 = min(int(math.ceil(cx + half_w)) + 1, dep_w)
    y0 = max(int(math.floor(cy - half_h)), 0)
    y1 = min(int(math.ceil(cy + half_h)) + 1, dep_h)
    if x1 <= x0 or y1 <= y0:
        return tvec_out, None, False

    roi = depth_img[y0:y1, x0:x1]
    valid = roi[np.isfinite(roi) & (roi > min_range) & (roi < max_range)]
    if valid.size == 0:
        return tvec_out, None, False

    z_depth = float(np.median(valid))
    if abs(z_depth - tvec_out[2]) > max_diff:
        # Büyük fark (örn. çatal/arka plan örtmesi) durumunda güvenli olarak PnP korunur.
        return tvec_out, z_depth, False

    tvec_out *= z_depth / tvec_out[2]
    return tvec_out, z_depth, True


def optical_pose_to_target_frame(
    tvec_opt: np.ndarray,
    rvec_opt: np.ndarray,
    r_target_opt: np.ndarray,
    t_target_opt: np.ndarray,
    front_offset: float = 0.0,
) -> Optional[Tuple[np.ndarray, float]]:
    """Optik çerçevedeki ArUco pozunu hedef çerçeveye (base_footprint) dönüştürür.

    PHASE2_PLAN koordinat sözleşmesi:
    - Robot palete dik bakarken etiket normali (+Z_marker) base_footprint'te (-1, 0, 0) yönündedir.
    - Bu yüzden palet ön yüzünün ileri ekseni (-n_x, -n_y) olup pallet_yaw = atan2(-n_y, -n_x):
      dikken 0.0 rad, palet CCW dönükse pozitif yaw üretir.
    """
    t_opt = np.asarray(tvec_opt, dtype=np.float64).reshape(3)
    r_opt = np.asarray(rvec_opt, dtype=np.float64).reshape(3, 1)
    r_opt_marker, _ = cv2.Rodrigues(r_opt)

    p_marker = r_target_opt @ t_opt + t_target_opt
    n_opt = r_opt_marker[:, 2]
    n_target = r_target_opt @ n_opt

    nx, ny = float(n_target[0]), float(n_target[1])
    norm_xy = math.hypot(nx, ny)
    if norm_xy < 1e-6:
        # Etiket yere/tavana yatay bakıyorsa düzlemsel palet yönelimi tanımsızdır.
        return None

    # Birim ileri vektör (+X_palet): etiketin kameraya bakan normalinin tersi.
    fx = -nx / norm_xy
    fy = -ny / norm_xy
    pallet_yaw = math.atan2(fy, fx)

    p_front = p_marker.copy()
    p_front[0] += float(front_offset) * fx
    p_front[1] += float(front_offset) * fy
    return p_front, pallet_yaw


def detect_best_marker(
    gray_img: np.ndarray,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
    aruco_dict,
    aruco_params,
    marker_size: float,
    target_marker_id: int = -1,
    obj_pts: Optional[np.ndarray] = None,
):
    """Gri tonlamalı karede ArUco arar, ID filtresi/en yakın seçimi ve IPPE_SQUARE PnP uygular.

    obj_pts verilirse her karede yeniden dizi tahsis edilmeden önbellekli 3B köşe şablonu kullanılır.
    """
    corners_all, ids_all, _ = cv2.aruco.detectMarkers(
        gray_img, aruco_dict, parameters=aruco_params
    )
    if ids_all is None or len(ids_all) == 0:
        return None, corners_all, ids_all

    if obj_pts is None:
        obj_pts = build_marker_object_points(marker_size)
    best = None
    best_dist = float('inf')

    for corners, raw_id in zip(corners_all, ids_all.flatten()):
        marker_id = int(raw_id)
        if target_marker_id >= 0 and marker_id != target_marker_id:
            continue

        img_pts = corners.reshape(4, 2).astype(np.float64)
        ok, rvec, tvec = cv2.solvePnP(
            obj_pts,
            img_pts,
            camera_matrix,
            dist_coeffs,
            flags=cv2.SOLVEPNP_IPPE_SQUARE,
        )
        if not ok:
            continue

        tvec_flat = tvec.reshape(3)
        if tvec_flat[2] <= 0.0:
            continue

        dist = float(np.linalg.norm(tvec_flat))
        if dist < best_dist:
            best_dist = dist
            best = (marker_id, rvec.reshape(3, 1), tvec_flat, corners)

    return best, corners_all, ids_all


class AdaptiveRateLimiter:
    """Görev durumuna göre aktif/boşta işleme hızını sınırlayan deterministik kapı.

    /mission/state henüz gelmediyse (bağımsız testler) veya aktif durumlardaysa max_rate_hz;
    aksi durumda CPU yükünü düşürmek için idle_rate_hz uygulanır. Zaman geri sıçrarsa
    (ör. simülasyon sıfırlaması) kilitlenmeyi önlemek için kare kabul edilip referans yenilenir.
    """

    def __init__(
        self,
        max_rate_hz: float,
        idle_rate_hz: float,
        active_states: Optional[Iterable[str]] = None,
    ):
        self._max_rate_hz = float(max_rate_hz)
        self._idle_rate_hz = float(idle_rate_hz)
        self._active_states = frozenset(str(s).strip() for s in (active_states or ()))
        self._mission_state: Optional[str] = None
        self._last_process_sec: Optional[float] = None

    def set_mission_state(self, state: str) -> None:
        self._mission_state = str(state).strip()

    @property
    def mission_state(self) -> Optional[str]:
        return self._mission_state

    def target_rate_hz(self) -> float:
        if self._mission_state is None or self._mission_state in self._active_states:
            return self._max_rate_hz
        return self._idle_rate_hz

    def should_process(self, now_sec: float) -> bool:
        rate_hz = self.target_rate_hz()
        if rate_hz <= 0.0:
            # 0 veya negatif hız değeri kısıtlama olmadığı anlamına gelir.
            self._last_process_sec = now_sec
            return True

        min_period_sec = 1.0 / rate_hz
        if self._last_process_sec is None:
            self._last_process_sec = now_sec
            return True

        dt = now_sec - self._last_process_sec
        if dt < 0.0:
            # Geri sıçrayan saat (sim reset / rosbag loop) durumunda kalıcı bloklamayı önle.
            self._last_process_sec = now_sec
            return True

        # Kayan nokta yuvarlamasında sınırda gelen kareyi kaçırmamak için 1 us tolerans.
        if dt + 1e-6 >= min_period_sec:
            self._last_process_sec = now_sec
            return True
        return False


class PoseEmaSmoother:
    """Pozisyon (x, y, z) ve dairesel yaw açısı için deterministik EMA yumuşatıcısı."""

    def __init__(self, alpha: float, missed_frames_before_reset: int = 1):
        if not (0.0 < alpha <= 1.0):
            raise ValueError(f'pose_smoothing_alpha (0.0, 1.0] aralığında olmalı, gelen: {alpha}')
        self._alpha = float(alpha)
        # Tek karelik hareket bulanıklığında filtre geçmişini hemen atmamak için eşik tutulur.
        self._missed_frames_before_reset = max(int(missed_frames_before_reset), 1)
        self._missed_count = 0
        self._last_id: Optional[int] = None
        self._pos: Optional[np.ndarray] = None
        self._yaw: Optional[float] = None

    @property
    def missed_count(self) -> int:
        return self._missed_count

    @property
    def has_state(self) -> bool:
        return self._pos is not None and self._yaw is not None

    def reset(self) -> None:
        self._missed_count = 0
        self._last_id = None
        self._pos = None
        self._yaw = None

    def note_miss(self) -> bool:
        """Kayıp kare sayacını artırır; eşiğe ulaşılırsa durumu sıfırlayıp True döndürür."""
        self._missed_count += 1
        if self._missed_count >= self._missed_frames_before_reset:
            self.reset()
            return True
        return False

    def update(self, marker_id: int, pos: np.ndarray, yaw: float) -> Tuple[np.ndarray, float]:
        self._missed_count = 0
        pos_arr = np.asarray(pos, dtype=np.float64).reshape(3)
        if self._pos is None or self._yaw is None or self._last_id != marker_id:
            # Farklı bir palet ID'sine geçildiğinde veya tespit yeni başladığında eski durum sıfırlanır.
            self._last_id = marker_id
            self._pos = pos_arr.copy()
            self._yaw = wrap_angle(yaw)
            return self._pos.copy(), self._yaw

        a = self._alpha
        self._pos = a * pos_arr + (1.0 - a) * self._pos
        delta_yaw = wrap_angle(yaw - self._yaw)
        self._yaw = wrap_angle(self._yaw + a * delta_yaw)
        return self._pos.copy(), self._yaw


class PalletDetectorNode(Node):
    """Klasik ArUco + RGB-D derinlik füzyonu ile palet ön-merkez pozunu yayınlayan düğüm."""

    def __init__(self):
        super().__init__('pallet_detector_node')

        # use_sim_time rclpy tarafından otomatik ilan edilir; tekrar declare edilmez.
        self.declare_parameter('aruco_dictionary', 'DICT_4X4_50')
        self.declare_parameter('marker_size', 0.10)
        self.declare_parameter('target_marker_id', -1)
        self.declare_parameter('target_frame', 'base_footprint')
        self.declare_parameter('camera_image_topic', '/front_camera/image_raw')
        self.declare_parameter('camera_info_topic', '/front_camera/camera_info')
        self.declare_parameter('depth_image_topic', '/front_camera/depth/image_raw')
        self.declare_parameter('use_depth_fusion', True)
        self.declare_parameter('depth_roi_ratio', 0.4)
        self.declare_parameter('depth_max_diff', 0.25)
        self.declare_parameter('depth_min_range', 0.15)
        self.declare_parameter('depth_max_range', 6.0)
        self.declare_parameter('depth_max_age_sec', 0.5)
        self.declare_parameter('marker_to_pallet_front_offset', 0.0)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('pose_smoothing_alpha', 0.4)
        self.declare_parameter('missed_frames_before_reset', 3)
        self.declare_parameter('max_process_rate_hz', 15.0)
        self.declare_parameter('idle_process_rate_hz', 2.0)
        self.declare_parameter('mission_state_topic', '/mission/state')
        self.declare_parameter('active_mission_states', ['ALIGN_AND_DOCK'])
        self.declare_parameter('cache_static_tf', True)

        dict_name = self.get_parameter('aruco_dictionary').value
        self._marker_size = float(self.get_parameter('marker_size').value)
        self._target_marker_id = int(self.get_parameter('target_marker_id').value)
        self._target_frame = str(self.get_parameter('target_frame').value)
        image_topic = str(self.get_parameter('camera_image_topic').value)
        info_topic = str(self.get_parameter('camera_info_topic').value)
        depth_topic = str(self.get_parameter('depth_image_topic').value)
        self._use_depth_fusion = bool(self.get_parameter('use_depth_fusion').value)
        self._depth_roi_ratio = float(self.get_parameter('depth_roi_ratio').value)
        self._depth_max_diff = float(self.get_parameter('depth_max_diff').value)
        self._depth_min_range = float(self.get_parameter('depth_min_range').value)
        self._depth_max_range = float(self.get_parameter('depth_max_range').value)
        self._depth_max_age_sec = float(self.get_parameter('depth_max_age_sec').value)
        self._front_offset = float(self.get_parameter('marker_to_pallet_front_offset').value)
        self._publish_debug_image = bool(self.get_parameter('publish_debug_image').value)
        alpha = float(self.get_parameter('pose_smoothing_alpha').value)
        missed_reset = int(self.get_parameter('missed_frames_before_reset').value)
        max_rate_hz = float(self.get_parameter('max_process_rate_hz').value)
        idle_rate_hz = float(self.get_parameter('idle_process_rate_hz').value)
        mission_state_topic = str(self.get_parameter('mission_state_topic').value)
        active_mission_states = list(self.get_parameter('active_mission_states').value)
        self._cache_static_tf = bool(self.get_parameter('cache_static_tf').value)

        self._aruco_dict = build_aruco_dictionary(dict_name)
        self._aruco_params = build_aruco_parameters()
        # 3B etiket köşe şablonu sabit boyutlu olduğundan kare başına tahsis etmemek için ön-hesaplanır.
        self._obj_pts = build_marker_object_points(self._marker_size)
        self._smoother = PoseEmaSmoother(alpha, missed_frames_before_reset=missed_reset)
        self._rate_limiter = AdaptiveRateLimiter(
            max_rate_hz=max_rate_hz,
            idle_rate_hz=idle_rate_hz,
            active_states=active_mission_states,
        )
        self._bridge = CvBridge()

        self._camera_matrix: Optional[np.ndarray] = None
        self._dist_coeffs: Optional[np.ndarray] = None
        # Tembel derinlik çözme: callback yalnızca ham Image referansını saklar, çözme PnP sonrası yapılır.
        self._latest_depth_msg: Optional[Image] = None
        self._latest_depth_stamp_ns: Optional[int] = None
        self._decoded_depth_msg: Optional[Image] = None
        self._latest_depth: Optional[np.ndarray] = None
        self._tf_cache: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}
        self._warned_no_cam_info = False
        self._warned_depth_encoding = False

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        # BEST_EFFORT giriş QoS'u hem RELIABLE (ros_gz_bridge) hem BEST_EFFORT yayıncılarla uyumludur.
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        # Çıkış topic'leri görev düğümü ve RViz2 uyumluluğu için RELIABLE tutulur.
        output_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self._pose_pub = self.create_publisher(PoseStamped, '/perception/pallet_pose', output_qos)
        self._detected_pub = self.create_publisher(Bool, '/perception/pallet_detected', output_qos)
        self._id_pub = self.create_publisher(Int32, '/perception/pallet_id', output_qos)
        self._debug_pub = self.create_publisher(Image, '/perception/debug_image', output_qos)

        self._info_sub = self.create_subscription(
            CameraInfo, info_topic, self._camera_info_cb, sensor_qos
        )
        self._depth_sub = self.create_subscription(
            Image, depth_topic, self._depth_cb, sensor_qos
        )
        self._image_sub = self.create_subscription(
            Image, image_topic, self._image_cb, sensor_qos
        )
        self._mission_state_sub = None
        if mission_state_topic:
            # /mission/state opsiyoneldir; robot_mission RELIABLE yayınladığından output_qos ile uyumludur.
            self._mission_state_sub = self.create_subscription(
                String, mission_state_topic, self._mission_state_cb, output_qos
            )

        self.get_logger().info(
            f'pallet_detector_node hazır | sözlük={dict_name}, etiket={self._marker_size:.3f} m, '
            f'target_id={self._target_marker_id}, hedef_frame={self._target_frame}, '
            f'depth_fusion={self._use_depth_fusion}, alpha={alpha:.2f}, '
            f'max_hz={max_rate_hz:.1f}, idle_hz={idle_rate_hz:.1f}, '
            f'cache_static_tf={self._cache_static_tf}, miss_reset={missed_reset}'
        )

    def _camera_info_cb(self, msg: CameraInfo) -> None:
        if len(msg.k) != 9:
            return
        k = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        if k[0, 0] <= 0.0 or k[1, 1] <= 0.0:
            return
        self._camera_matrix = k
        if len(msg.d) > 0:
            self._dist_coeffs = np.array(msg.d, dtype=np.float64).reshape(-1)
        else:
            self._dist_coeffs = np.zeros(5, dtype=np.float64)

    def _mission_state_cb(self, msg: String) -> None:
        self._rate_limiter.set_mission_state(msg.data)

    def _msg_or_clock_sec(self, msg: Image) -> float:
        """Hız kısıtlama zaman ölçümünde header stamp kullanır; sıfırsa node saatine düşer."""
        stamp_ns = stamp_to_ns(msg.header.stamp)
        if stamp_ns > 0:
            return stamp_ns * 1e-9
        return self.get_clock().now().nanoseconds * 1e-9

    def _depth_cb(self, msg: Image) -> None:
        if not self._use_depth_fusion:
            return
        # Her 30 Hz derinlik karesinde imgmsg_to_cv2 CPU maliyeti ödememek için yalnızca mesaj saklanır.
        self._latest_depth_msg = msg
        self._latest_depth_stamp_ns = stamp_to_ns(msg.header.stamp)
        if msg is not self._decoded_depth_msg:
            self._decoded_depth_msg = None
            self._latest_depth = None

    def _get_fresh_depth(self, rgb_msg: Image) -> Optional[np.ndarray]:
        if not self._use_depth_fusion or self._latest_depth_msg is None:
            return None
        if self._latest_depth_stamp_ns is None:
            return None
        rgb_ns = stamp_to_ns(rgb_msg.header.stamp)
        if rgb_ns > 0 and self._latest_depth_stamp_ns > 0:
            age_sec = abs(rgb_ns - self._latest_depth_stamp_ns) * 1e-9
            if age_sec > self._depth_max_age_sec:
                return None

        depth_msg = self._latest_depth_msg
        if self._decoded_depth_msg is depth_msg:
            return self._latest_depth

        # Aynı mesajı (başarısız olsa bile) tekrar çözmemek için referans önce işaretlenir.
        self._decoded_depth_msg = depth_msg
        self._latest_depth = None
        try:
            if depth_msg.encoding == '32FC1':
                depth = self._bridge.imgmsg_to_cv2(depth_msg, desired_encoding='32FC1')
            elif depth_msg.encoding == '16UC1':
                depth_mm = self._bridge.imgmsg_to_cv2(depth_msg, desired_encoding='16UC1')
                depth = depth_mm.astype(np.float32) * 0.001
            else:
                if not self._warned_depth_encoding:
                    self.get_logger().warn(
                        f'Beklenmeyen derinlik kodlaması ({depth_msg.encoding}); yalnızca PnP kullanılacak.'
                    )
                    self._warned_depth_encoding = True
                return None
        except CvBridgeError as exc:
            self.get_logger().warn(f'Derinlik görüntüsü dönüştürülemedi: {exc}')
            return None

        self._latest_depth = depth
        return depth

    def _get_target_transform(self, source_frame: str) -> Tuple[np.ndarray, np.ndarray]:
        """Hedef çerçeveye (R, t) dönüşümünü getirir; açıksa statik TF sonucunu önbellekler."""
        if self._cache_static_tf and source_frame in self._tf_cache:
            return self._tf_cache[source_frame]

        tf_msg = self._tf_buffer.lookup_transform(
            self._target_frame,
            source_frame,
            rclpy.time.Time(),
            timeout=Duration(seconds=0.05),
        )
        rt = transform_msg_to_rt(tf_msg)
        if self._cache_static_tf:
            # Kamera gövdeye sabit bağlı olduğundan her karede TF2/kuaterniyon hesabı gereksizdir.
            self._tf_cache[source_frame] = rt
        return rt

    def _publish_detection_status(self, detected: bool, marker_id: int) -> None:
        self._detected_pub.publish(Bool(data=bool(detected)))
        self._id_pub.publish(Int32(data=int(marker_id)))

    def _publish_debug(
        self,
        bgr_img: np.ndarray,
        header,
        corners_all,
        ids_all,
        rvec=None,
        tvec=None,
        hud_text: str = 'NO PALLET',
        detected: bool = False,
    ) -> None:
        if not self._publish_debug_image or self._debug_pub.get_subscription_count() == 0:
            return
        canvas = bgr_img.copy()
        if ids_all is not None and len(ids_all) > 0:
            cv2.aruco.drawDetectedMarkers(canvas, corners_all, ids_all)
        if rvec is not None and tvec is not None and self._camera_matrix is not None:
            cv2.drawFrameAxes(
                canvas,
                self._camera_matrix,
                self._dist_coeffs,
                rvec,
                tvec.reshape(3, 1),
                self._marker_size * 0.6,
            )

        color = (0, 220, 0) if detected else (0, 80, 255)
        cv2.putText(
            canvas,
            hud_text,
            (12, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 0, 0),
            4,
            cv2.LINE_AA,
        )
        cv2.putText(
            canvas,
            hud_text,
            (12, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            color,
            2,
            cv2.LINE_AA,
        )
        try:
            dbg_msg = self._bridge.cv2_to_imgmsg(canvas, encoding='bgr8')
            dbg_msg.header = header
            self._debug_pub.publish(dbg_msg)
        except CvBridgeError as exc:
            self.get_logger().warn(f'Debug görüntü yayınlanamadı: {exc}')

    def _image_cb(self, msg: Image) -> None:
        if not self._rate_limiter.should_process(self._msg_or_clock_sec(msg)):
            return

        if self._camera_matrix is None or self._dist_coeffs is None:
            if not self._warned_no_cam_info:
                self.get_logger().info('CameraInfo bekleniyor (/front_camera/camera_info)...')
                self._warned_no_cam_info = True
            self._publish_detection_status(False, -1)
            return

        try:
            bgr_img = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as exc:
            self.get_logger().warn(f'RGB görüntü dönüştürülemedi: {exc}')
            self._publish_detection_status(False, -1)
            return

        gray = cv2.cvtColor(bgr_img, cv2.COLOR_BGR2GRAY)
        best, corners_all, ids_all = detect_best_marker(
            gray,
            self._camera_matrix,
            self._dist_coeffs,
            self._aruco_dict,
            self._aruco_params,
            self._marker_size,
            self._target_marker_id,
            obj_pts=self._obj_pts,
        )

        if best is None:
            self._smoother.note_miss()
            self._publish_detection_status(False, -1)
            self._publish_debug(bgr_img, msg.header, corners_all, ids_all)
            return

        marker_id, rvec_opt, tvec_pnp, selected_corners = best
        depth_img = self._get_fresh_depth(msg)
        tvec_opt, _, depth_used = fuse_depth_with_tvec(
            tvec_pnp,
            selected_corners,
            depth_img,
            gray.shape[:2],
            self._depth_roi_ratio,
            self._depth_max_diff,
            self._depth_min_range,
            self._depth_max_range,
        )

        source_frame = msg.header.frame_id or 'front_camera_optical_link'
        try:
            r_target_opt, t_target_opt = self._get_target_transform(source_frame)
        except tf2_ros.TransformException as exc:
            self.get_logger().warn(
                f'TF bulunamadı ({source_frame} -> {self._target_frame}): {exc}',
                throttle_duration_sec=2.0,
            )
            self._publish_detection_status(False, -1)
            self._publish_debug(
                bgr_img,
                msg.header,
                corners_all,
                ids_all,
                rvec_opt,
                tvec_opt,
                hud_text=f'ID:{marker_id} NO TF',
                detected=False,
            )
            return

        result = optical_pose_to_target_frame(
            tvec_opt, rvec_opt, r_target_opt, t_target_opt, self._front_offset
        )
        if result is None:
            self._smoother.note_miss()
            self._publish_detection_status(False, -1)
            self._publish_debug(
                bgr_img,
                msg.header,
                corners_all,
                ids_all,
                rvec_opt,
                tvec_opt,
                hud_text=f'ID:{marker_id} BAD NORMAL',
                detected=False,
            )
            return

        raw_pos, raw_yaw = result
        smooth_pos, smooth_yaw = self._smoother.update(marker_id, raw_pos, raw_yaw)

        pose_msg = PoseStamped()
        pose_msg.header.stamp = msg.header.stamp
        pose_msg.header.frame_id = self._target_frame
        pose_msg.pose.position.x = float(smooth_pos[0])
        pose_msg.pose.position.y = float(smooth_pos[1])
        pose_msg.pose.position.z = float(smooth_pos[2])
        qx, qy, qz, qw = yaw_to_quaternion(smooth_yaw)
        pose_msg.pose.orientation.x = qx
        pose_msg.pose.orientation.y = qy
        pose_msg.pose.orientation.z = qz
        pose_msg.pose.orientation.w = qw

        self._pose_pub.publish(pose_msg)
        self._publish_detection_status(True, marker_id)

        src_tag = 'RGBD' if depth_used else 'PnP'
        hud = (
            f'ID:{marker_id} [{src_tag}] '
            f'x:{smooth_pos[0]:.3f}m y:{smooth_pos[1]:+.3f}m '
            f'yaw:{math.degrees(smooth_yaw):+.1f}deg'
        )
        self._publish_debug(
            bgr_img,
            msg.header,
            corners_all,
            ids_all,
            rvec_opt,
            tvec_opt,
            hud_text=hud,
            detected=True,
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PalletDetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Dışarıdan SIGTERM/ros2 launch kapanışı sırasında gereksiz traceback yerine temiz çıkış sağlanır.
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
