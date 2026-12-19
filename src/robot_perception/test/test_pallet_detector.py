# Amaç: Sentetik kalibre kamera ve ArUco ID 0 projeksiyonuyla pallet_detector_node geometrisini doğrulayan birim testleri.
# Sahibi: perception-engineer
# Kontrat: docs/INTERFACES.md §2, §3, §4; docs/PHASE2_PLAN.md (koordinat sözleşmesi)

import math

import cv2
import numpy as np
import pytest

from robot_perception.pallet_detector_node import (
    PoseEmaSmoother,
    build_aruco_dictionary,
    build_aruco_parameters,
    build_marker_object_points,
    detect_best_marker,
    fuse_depth_with_tvec,
    optical_pose_to_target_frame,
    wrap_angle,
)


def _rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """REP-103 Rz(yaw) * Ry(pitch) * Rx(roll) rotasyon matrisi."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def _camera_extrinsics_base_to_optical() -> tuple:
    """properties.xacro ve sensors.xacro ile birebir aynı kamera -> base_footprint dönüşümü."""
    t_bf_bl = np.array([0.0, 0.0, 0.08], dtype=np.float64)
    t_bl_cam = np.array([0.315, 0.0, 0.075], dtype=np.float64)
    r_bl_cam = _rpy_to_matrix(0.0, 0.15, 0.0)
    r_cam_opt = _rpy_to_matrix(-math.pi / 2.0, 0.0, -math.pi / 2.0)

    r_bf_opt = r_bl_cam @ r_cam_opt
    t_bf_opt = t_bf_bl + t_bl_cam
    return r_bf_opt, t_bf_opt


def _synthetic_camera_matrix(width: int = 640, height: int = 480, hfov: float = 1.204):
    """sensors.xacro hfov=1.204 rad (~69 deg) değerinden ideal pinhole kamera matrisi üretir."""
    fx = (width / 2.0) / math.tan(hfov / 2.0)
    fy = fx
    cx = width / 2.0
    cy = height / 2.0
    return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)


def _project_marker_corners(
    marker_pos_bf: np.ndarray,
    pallet_yaw_rad: float,
    marker_size: float = 0.10,
    width: int = 640,
    height: int = 480,
):
    """Etiket köşelerinin tam float64 piksel izdüşümlerini ve optik Z derinliğini döndürür."""
    k = _synthetic_camera_matrix(width, height)
    dist = np.zeros(5, dtype=np.float64)
    r_bf_opt, t_bf_opt = _camera_extrinsics_base_to_optical()
    r_opt_bf = r_bf_opt.T

    # Palet dikken (yaw=0): +X_marker -> -Y_bf, +Y_marker -> +Z_bf, +Z_marker -> -X_bf.
    r_bf_marker_zero = np.array([
        [0.0, 0.0, -1.0],
        [-1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
    ], dtype=np.float64)
    r_bf_marker = _rpy_to_matrix(0.0, 0.0, pallet_yaw_rad) @ r_bf_marker_zero

    obj_pts = build_marker_object_points(marker_size)
    pts_bf = (r_bf_marker @ obj_pts.T).T + marker_pos_bf.reshape(1, 3)
    pts_opt = (r_opt_bf @ (pts_bf - t_bf_opt.reshape(1, 3)).T).T
    assert np.all(pts_opt[:, 2] > 0.1), 'Etiket kameranın önünde olmalı'

    proj = (k @ pts_opt.T).T
    img_pts = proj[:, :2] / proj[:, 2:3]
    center_opt = r_opt_bf @ (marker_pos_bf - t_bf_opt)
    return img_pts, k, dist, r_bf_opt, t_bf_opt, float(center_opt[2])


def _render_marker_scene(
    marker_pos_bf: np.ndarray,
    pallet_yaw_rad: float,
    marker_size: float = 0.10,
    marker_id: int = 0,
    width: int = 640,
    height: int = 480,
    supersample: int = 4,
):
    """Belirtilen base_footprint pozundaki palet ArUco etiketini anti-aliased sentetik görüntüye çizer."""
    k_lo = _synthetic_camera_matrix(width, height)
    # Alt-örneklemede piksel merkezi hizasını koru: u_hi = ss * (u_lo + 0.5) - 0.5.
    k_hi = k_lo.copy()
    k_hi[0, 0] *= supersample
    k_hi[1, 1] *= supersample
    k_hi[0, 2] = supersample * (k_lo[0, 2] + 0.5) - 0.5
    k_hi[1, 2] = supersample * (k_lo[1, 2] + 0.5) - 0.5

    dist = np.zeros(5, dtype=np.float64)
    r_bf_opt, t_bf_opt = _camera_extrinsics_base_to_optical()
    r_opt_bf = r_bf_opt.T

    r_bf_marker_zero = np.array([
        [0.0, 0.0, -1.0],
        [-1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
    ], dtype=np.float64)
    r_bf_marker = _rpy_to_matrix(0.0, 0.0, pallet_yaw_rad) @ r_bf_marker_zero

    obj_pts = build_marker_object_points(marker_size)
    pts_bf = (r_bf_marker @ obj_pts.T).T + marker_pos_bf.reshape(1, 3)
    pts_opt = (r_opt_bf @ (pts_bf - t_bf_opt.reshape(1, 3)).T).T
    assert np.all(pts_opt[:, 2] > 0.1), 'Etiket kameranın önünde olmalı'

    proj_hi = (k_hi @ pts_opt.T).T
    dst_hi = (proj_hi[:, :2] / proj_hi[:, 2:3]).astype(np.float32)

    tex_px = 360
    pad = 120
    aruco_dict = build_aruco_dictionary('DICT_4X4_50')
    marker_tex = cv2.aruco.drawMarker(aruco_dict, marker_id, tex_px)
    tex_pad = cv2.copyMakeBorder(marker_tex, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
    # Dış siyah karenin tam kenarlarını eşle (piksel merkezi değil: -0.5 offset).
    src_pts = np.array([
        [pad - 0.5, pad - 0.5],
        [pad + tex_px - 0.5, pad - 0.5],
        [pad + tex_px - 0.5, pad + tex_px - 0.5],
        [pad - 0.5, pad + tex_px - 0.5],
    ], dtype=np.float32)

    homography = cv2.getPerspectiveTransform(src_pts, dst_hi)
    canvas_hi = cv2.warpPerspective(
        tex_pad,
        homography,
        (width * supersample, height * supersample),
        flags=cv2.INTER_NEAREST,
        borderValue=220,
    )
    gray = cv2.resize(canvas_hi, (width, height), interpolation=cv2.INTER_AREA)

    center_opt = r_opt_bf @ (marker_pos_bf - t_bf_opt)
    return gray, k_lo, dist, r_bf_opt, t_bf_opt, float(center_opt[2])


@pytest.mark.parametrize(
    'name, pos_xyz, yaw_deg',
    [
        ('merkez_dik', (1.50, 0.00, 0.150), 0.0),
        ('yanal_sol_kayik', (1.40, 0.20, 0.150), 0.0),
        ('acili_ccw_pozitif', (1.50, 0.00, 0.150), 15.0),
        ('acili_cw_negatif', (1.50, -0.10, 0.150), -10.0),
    ],
)
def test_geometry_exact_corners_accuracy(name, pos_xyz, yaw_deg):
    """SOLVEPNP_IPPE_SQUARE + derinlik füzyonu + TF dönüşümü <= 0.005 m ve <= 0.5 deg olmalı."""
    target_pos = np.array(pos_xyz, dtype=np.float64)
    target_yaw = math.radians(yaw_deg)

    img_pts, k, dist, r_bf_opt, t_bf_opt, true_z_opt = _project_marker_corners(
        target_pos, target_yaw, marker_size=0.10, width=640, height=480
    )
    obj_pts = build_marker_object_points(0.10)
    ok, rvec_opt, tvec_opt = cv2.solvePnP(
        obj_pts, img_pts, k, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE
    )
    assert ok, f'{name}: solvePnP başarısız'

    depth_img = np.full((480, 640), true_z_opt, dtype=np.float32)
    tvec_fused, z_med, fused = fuse_depth_with_tvec(
        tvec_opt, img_pts, depth_img, (480, 640), roi_ratio=0.4, max_diff=0.25
    )
    assert fused
    assert abs(z_med - true_z_opt) < 1e-4

    est = optical_pose_to_target_frame(
        tvec_fused, rvec_opt, r_bf_opt, t_bf_opt, front_offset=0.0
    )
    assert est is not None
    est_pos, est_yaw = est

    pos_err = float(np.linalg.norm(est_pos - target_pos))
    yaw_err_deg = abs(math.degrees(wrap_angle(est_yaw - target_yaw)))
    assert pos_err <= 0.005, f'{name}: konum hatası çok yüksek ({pos_err:.5f} m)'
    assert yaw_err_deg <= 0.5, f'{name}: açı hatası çok yüksek ({yaw_err_deg:.3f} deg)'

    # PHASE2_PLAN işaret kuralları: +x ileri, +y sol, yaw=0 dik, +yaw CCW.
    assert est_pos[0] > 0.0
    if pos_xyz[1] > 0.05:
        assert est_pos[1] > 0.0
    elif pos_xyz[1] < -0.05:
        assert est_pos[1] < 0.0


@pytest.mark.parametrize(
    'name, pos_xyz, yaw_deg',
    [
        ('640x480_merkez_dik', (1.20, 0.00, 0.150), 0.0),
        ('640x480_yanal_sol', (1.20, 0.20, 0.150), 0.0),
        ('640x480_acili_ccw', (1.20, 0.00, 0.150), 15.0),
        ('640x480_acili_cw', (1.20, -0.10, 0.150), -10.0),
    ],
)
def test_end_to_end_rendered_640x480_aruco(name, pos_xyz, yaw_deg):
    """Gerçek 640x480 görüntü + cv2.aruco tespiti + RGB-D füzyonunda <= 0.005 m ve <= 3.0 deg."""
    target_pos = np.array(pos_xyz, dtype=np.float64)
    target_yaw = math.radians(yaw_deg)

    gray, k, dist, r_bf_opt, t_bf_opt, true_z_opt = _render_marker_scene(
        target_pos, target_yaw, marker_size=0.10, marker_id=0, width=640, height=480
    )

    best, _, _ = detect_best_marker(
        gray,
        k,
        dist,
        build_aruco_dictionary('DICT_4X4_50'),
        build_aruco_parameters(),
        marker_size=0.10,
        target_marker_id=-1,
    )
    assert best is not None, f'{name}: ArUco ID 0 tespit edilemedi'
    marker_id, rvec_opt, tvec_opt, corners = best
    assert marker_id == 0

    depth_img = np.full(gray.shape, true_z_opt, dtype=np.float32)
    tvec_fused, _, fused = fuse_depth_with_tvec(
        tvec_opt, corners, depth_img, gray.shape, roi_ratio=0.4, max_diff=0.25
    )
    assert fused
    est_pos, est_yaw = optical_pose_to_target_frame(
        tvec_fused, rvec_opt, r_bf_opt, t_bf_opt, front_offset=0.0
    )

    pos_err = float(np.linalg.norm(est_pos - target_pos))
    yaw_err_deg = abs(math.degrees(wrap_angle(est_yaw - target_yaw)))
    assert pos_err <= 0.005, f'{name}: konum hatası çok yüksek ({pos_err:.5f} m)'
    assert yaw_err_deg <= 3.0, f'{name}: açı hatası çok yüksek ({yaw_err_deg:.3f} deg)'


def test_depth_fusion_scales_ray_and_rejects_outlier():
    """Geçerli derinlik PnP Z hatasını düzeltir; aykırı derinlik güvenli biçimde reddedilir."""
    corners = np.array([[[280.0, 200.0], [360.0, 200.0], [360.0, 280.0], [280.0, 280.0]]])
    tvec_noisy = np.array([0.12, -0.04, 1.28], dtype=np.float64)
    true_z = 1.20

    depth_valid = np.full((480, 640), true_z, dtype=np.float32)
    tvec_fused, z_med, used = fuse_depth_with_tvec(
        tvec_noisy, corners, depth_valid, (480, 640), roi_ratio=0.4, max_diff=0.25
    )
    assert used
    assert abs(z_med - true_z) < 1e-4
    assert abs(tvec_fused[2] - true_z) < 1e-5
    # Işın yönü (X/Z ve Y/Z oranları) ölçekleme sonrasında birebir korunmalıdır.
    assert abs((tvec_fused[0] / tvec_fused[2]) - (tvec_noisy[0] / tvec_noisy[2])) < 1e-9
    assert abs((tvec_fused[1] / tvec_fused[2]) - (tvec_noisy[1] / tvec_noisy[2])) < 1e-9

    depth_outlier = np.full((480, 640), 1.90, dtype=np.float32)
    tvec_fb, _, used_outlier = fuse_depth_with_tvec(
        tvec_noisy, corners, depth_outlier, (480, 640), roi_ratio=0.4, max_diff=0.25
    )
    assert not used_outlier
    assert np.allclose(tvec_fb, tvec_noisy)


def test_marker_to_pallet_front_offset():
    """Negatif ofset değeri etiketi palet ön yüzüne (robota doğru) taşır."""
    pos_bf = np.array([1.20, 0.0, 0.15], dtype=np.float64)
    gray, k, dist, r_bf_opt, t_bf_opt, _ = _render_marker_scene(pos_bf, 0.0)
    best, _, _ = detect_best_marker(
        gray, k, dist, build_aruco_dictionary('DICT_4X4_50'), build_aruco_parameters(), 0.10
    )
    assert best is not None
    _, rvec_opt, tvec_opt, _ = best

    p_zero, yaw_zero = optical_pose_to_target_frame(
        tvec_opt, rvec_opt, r_bf_opt, t_bf_opt, front_offset=0.0
    )
    p_off, yaw_off = optical_pose_to_target_frame(
        tvec_opt, rvec_opt, r_bf_opt, t_bf_opt, front_offset=-0.029
    )
    assert abs((p_off[0] - p_zero[0]) - (-0.029)) < 1e-6
    assert abs(p_off[1] - p_zero[1]) < 1e-6
    assert abs(wrap_angle(yaw_off - yaw_zero)) < 1e-9


def test_target_id_filter_and_ema_smoother():
    """target_marker_id filtresi yanlış ID'yi eler; EMA dairesel yaw sarmasını doğru işler."""
    pos_bf = np.array([1.20, 0.0, 0.15], dtype=np.float64)
    gray, k, dist, _, _, _ = _render_marker_scene(pos_bf, 0.0, marker_id=0)
    best_filtered, _, _ = detect_best_marker(
        gray,
        k,
        dist,
        build_aruco_dictionary('DICT_4X4_50'),
        build_aruco_parameters(),
        0.10,
        target_marker_id=1,
    )
    assert best_filtered is None

    smoother = PoseEmaSmoother(alpha=0.5)
    p1, y1 = smoother.update(0, np.array([1.0, 0.0, 0.15]), math.radians(179.0))
    assert np.allclose(p1, [1.0, 0.0, 0.15])
    assert abs(math.degrees(y1) - 179.0) < 1e-6

    p2, y2 = smoother.update(0, np.array([1.2, 0.2, 0.15]), math.radians(-179.0))
    assert np.allclose(p2, [1.1, 0.1, 0.15])
    # +179 deg ile -179 deg ortalaması +/-180 deg olmalı (0 deg değil!).
    assert abs(abs(math.degrees(y2)) - 180.0) < 1e-6

    # ID değişiminde eski durum sıfırlanmalı.
    p3, y3 = smoother.update(1, np.array([2.0, -0.5, 0.15]), 0.1)
    assert np.allclose(p3, [2.0, -0.5, 0.15])
    assert abs(y3 - 0.1) < 1e-9
