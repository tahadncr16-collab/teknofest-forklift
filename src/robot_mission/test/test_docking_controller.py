# Amaç: forklift_mission_node deterministik PID docking ve 5 adımlı durum makinesi birim testleri.
# Sahibi: mission-engineer
# Kontrat: docs/INTERFACES.md §2, §4 (/cmd_vel/docking, /mission/*);
#          docs/DECISIONS.md D-005, D-009, D-013; docs/PHASE2_PLAN.md

import math

import pytest

from robot_mission.docking_controller import (
    ForkliftMissionStateMachine,
    MissionConfig,
    MissionInputs,
    MissionState,
    MissionSubState,
    quaternion_to_rpy,
    signed_forward_distance,
    wrap_angle,
    yaw_to_quaternion,
)


def _make_sm(**overrides) -> ForkliftMissionStateMachine:
    cfg = MissionConfig(**overrides)
    return ForkliftMissionStateMachine(cfg)


def test_approach_pid_signs_and_clamping():
    sm = _make_sm()

    # Palet robotun solunda (+y): CCW (+wz) dönüş ve ileri hız.
    vx, wz = sm.compute_approach_cmd(pallet_y=0.05, pallet_yaw=0.0)
    assert vx > 0.0
    assert wz == pytest.approx(sm.cfg.kp_y * 0.05, abs=1e-6)

    # Palet robotun sağında (-y): CW (-wz) dönüş.
    vx_r, wz_r = sm.compute_approach_cmd(pallet_y=-0.05, pallet_yaw=0.0)
    assert vx_r > 0.0
    assert wz_r == pytest.approx(-sm.cfg.kp_y * 0.05, abs=1e-6)

    # Palet CCW dönük (+yaw): paralel olmak için CCW (+wz).
    _, wz_yaw_pos = sm.compute_approach_cmd(pallet_y=0.0, pallet_yaw=0.10)
    assert wz_yaw_pos == pytest.approx(sm.cfg.kp_yaw * 0.10, abs=1e-6)

    # Aşırı hata ±max_dock_omega ile kırpılmalı.
    _, wz_hi = sm.compute_approach_cmd(pallet_y=1.0, pallet_yaw=0.5)
    _, wz_lo = sm.compute_approach_cmd(pallet_y=-1.0, pallet_yaw=-0.5)
    assert wz_hi == pytest.approx(sm.cfg.max_dock_omega)
    assert wz_lo == pytest.approx(-sm.cfg.max_dock_omega)

    # Büyük açı hatasında (>0.30 rad) önce yerinde dönüş yapılır (vx=0).
    vx_turn, wz_turn = sm.compute_approach_cmd(pallet_y=0.0, pallet_yaw=0.40)
    assert vx_turn == 0.0
    assert wz_turn == pytest.approx(sm.cfg.max_dock_omega)


def test_fine_align_cmd_and_clamping():
    sm = _make_sm()
    assert sm.compute_fine_align_cmd(0.05) == pytest.approx(sm.cfg.kp_yaw * 0.05)
    assert sm.compute_fine_align_cmd(-0.05) == pytest.approx(-sm.cfg.kp_yaw * 0.05)
    assert sm.compute_fine_align_cmd(1.0) == pytest.approx(sm.cfg.max_dock_omega)
    assert sm.compute_fine_align_cmd(-1.0) == pytest.approx(-sm.cfg.max_dock_omega)


def test_insert_dist_clamping():
    sm = _make_sm(target_insert_pallet_x=0.37, min_insert_dist=0.25, max_insert_dist=0.55)
    assert sm.compute_insert_dist(0.78) == pytest.approx(0.41)
    assert sm.compute_insert_dist(0.50) == pytest.approx(0.25)
    assert sm.compute_insert_dist(1.20) == pytest.approx(0.55)


def test_heading_hold_pi_wraparound_and_clamping():
    sm = _make_sm(kp_heading_hold=1.5, max_hold_omega=0.25)

    # +pi / -pi geçişi: robot 3.10 rad'dan -3.12 rad'a ~+0.063 rad CCW kaymış -> negatif wz gerekir.
    wz = sm.compute_heading_hold_omega(hold_yaw=3.10, current_yaw=-3.12)
    expected_err = wrap_angle(-3.12 - 3.10)
    assert expected_err > 0.0
    assert wz == pytest.approx(-1.5 * expected_err, abs=1e-6)
    assert wz < 0.0

    # Ters yönde geçiş: robot -3.10 rad'dan +3.12 rad'a CW kaymış -> pozitif wz gerekir.
    wz_ccw = sm.compute_heading_hold_omega(hold_yaw=-3.10, current_yaw=3.12)
    assert wz_ccw > 0.0

    # Aşırı sapmada ±max_hold_omega kırpması.
    assert sm.compute_heading_hold_omega(0.0, 1.0) == pytest.approx(-0.25)
    assert sm.compute_heading_hold_omega(0.0, -1.0) == pytest.approx(0.25)


def test_signed_forward_distance_and_quat_helpers():
    assert signed_forward_distance(0.0, 0.0, 0.0, 0.4, 0.1) == pytest.approx(0.4)
    assert signed_forward_distance(0.0, 0.0, math.pi / 2.0, 0.0, 0.5) == pytest.approx(0.5)
    assert signed_forward_distance(0.0, 0.0, math.pi, -0.3, 0.0) == pytest.approx(0.3)

    qx, qy, qz, qw = yaw_to_quaternion(1.2)
    rpy = quaternion_to_rpy(qx, qy, qz, qw)
    assert rpy is not None
    assert rpy[0] == pytest.approx(0.0, abs=1e-6)
    assert rpy[1] == pytest.approx(0.0, abs=1e-6)
    assert rpy[2] == pytest.approx(1.2, abs=1e-6)
    assert quaternion_to_rpy(0.0, 0.0, 0.0, 0.0) is None


def test_full_pick_and_place_happy_path():
    sm = _make_sm()
    assert sm.state == MissionState.IDLE

    # IDLE iken /cmd_vel/docking yayınlanmaz.
    out = sm.step(0.0, (0.0, 0.0, 0.0), 0.005, None, False, None)
    assert not out.publish_cmd_vel

    ok, _ = sm.start(1.0)
    assert ok
    assert sm.state == MissionState.NAV_TO_PREDOCK
    assert sm.sub_state == MissionSubState.LOWER_FORK

    # Görev aktifken ikinci start çağrısı reddedilir.
    ok_busy, _ = sm.start(1.1)
    assert not ok_busy

    # 1) Çatal aşağıda -> Nav2 predock hedefi gönderilir, docking susar.
    out = sm.step(1.1, (0.0, 0.0, 0.0), 0.005, None, False, None)
    assert out.nav_goal == sm.cfg.predock_pose
    assert out.sub_state == MissionSubState.NAVIGATING
    assert not out.publish_cmd_vel

    # NAV_TO_PREDOCK boyunca /cmd_vel/docking kesinlikle kapalıdır.
    out = sm.step(2.0, (1.5, 0.0, 0.0), 0.005, None, False, None)
    assert not out.publish_cmd_vel

    # Predock tamamlandı -> ALIGN_AND_DOCK / APPROACH.
    sm.notify_nav_succeeded(5.0)
    out = sm.step(5.1, (3.4, 0.0, 0.0), 0.005, None, False, None)
    assert out.state == MissionState.ALIGN_AND_DOCK
    assert out.sub_state == MissionSubState.APPROACH
    assert out.publish_cmd_vel

    # 2A) Standoff öncesi görsel PID yaklaşımı.
    out = sm.step(5.2, (3.4, 0.0, 0.0), 0.005, (1.10, 0.02, 0.01), True, 5.2)
    assert out.sub_state == MissionSubState.APPROACH
    assert out.publish_cmd_vel
    assert out.linear_x > 0.0
    assert out.angular_z > 0.0

    # Standoff mesafesine girince FINE_ALIGN'a geçer.
    out = sm.step(6.0, (3.81, 0.0, 0.0), 0.005, (0.78, 0.01, 0.08), True, 6.0)
    assert out.sub_state == MissionSubState.FINE_ALIGN

    # Önce yerinde yaw düzeltmesi.
    out = sm.step(6.1, (3.81, 0.0, 0.0), 0.005, (0.78, 0.01, 0.08), True, 6.1)
    assert out.linear_x == 0.0
    assert out.angular_z > 0.0

    # Hizalama kilitlenince BLIND_INSERT'e geçer (insert_dist = 0.78 - 0.37 = 0.41 m).
    out = sm.step(6.5, (3.81, 0.0, 0.0), 0.005, (0.78, 0.01, 0.01), True, 6.5)
    assert out.sub_state == MissionSubState.BLIND_INSERT
    assert out.linear_x == pytest.approx(sm.cfg.insert_vel_x)

    # 2B) Kör giriş sırasında kamera kaybı sorun oluşturmaz; odometri ile devam eder.
    out = sm.step(7.5, (4.00, 0.0, 0.02), 0.005, None, False, None)
    assert out.sub_state == MissionSubState.BLIND_INSERT
    assert out.linear_x == pytest.approx(sm.cfg.insert_vel_x)
    assert out.angular_z < 0.0  # heading_hold düzeltmesi

    # 0.41 m tamamlandı -> LIFT_AND_BACKOUT / LIFTING.
    out = sm.step(10.6, (4.221, 0.0, 0.0), 0.005, None, False, None)
    assert out.state == MissionState.LIFT_AND_BACKOUT
    assert out.sub_state == MissionSubState.LIFTING
    assert out.fork_cmd == pytest.approx(sm.cfg.fork_carry)

    # 3) Çatal taşıma yüksekliğine ulaştı -> SETTLING -> BACKING_OUT.
    out = sm.step(11.3, (4.22, 0.0, 0.0), 0.098, None, False, None)
    assert out.sub_state == MissionSubState.SETTLING

    out = sm.step(11.85, (4.22, 0.0, 0.0), 0.100, None, False, None)
    assert out.sub_state == MissionSubState.BACKING_OUT
    assert out.linear_x == pytest.approx(-sm.cfg.backout_vel_x)

    # 0.65 m geri çıkıldı -> stop pulse + docking susar + TRANSPORT hedefi gönderilir.
    out = sm.step(16.2, (3.56, 0.0, 0.0), 0.100, None, False, None)
    assert out.state == MissionState.TRANSPORT
    assert out.sub_state == MissionSubState.NAVIGATING
    assert out.send_stop_pulse
    assert not out.publish_cmd_vel
    assert out.nav_goal == sm.cfg.drop_pose

    # 4) TRANSPORT boyunca /cmd_vel/docking kesinlikle suskundur.
    out = sm.step(18.0, (2.0, 0.5, 0.4), 0.100, None, False, None)
    assert not out.publish_cmd_vel

    # Bırakma noktasına varıldı -> PLACE_AND_RETRACT / LOWERING.
    sm.notify_nav_succeeded(30.0)
    out = sm.step(30.1, (0.50, 1.65, math.pi / 2.0), 0.100, None, False, None)
    assert out.state == MissionState.PLACE_AND_RETRACT
    assert out.sub_state == MissionSubState.LOWERING
    assert out.fork_cmd == pytest.approx(sm.cfg.fork_down)

    # 5) Çatal indirildi -> SETTLING -> RETRACTING -> DONE.
    out = sm.step(31.0, (0.50, 1.65, math.pi / 2.0), 0.005, None, False, None)
    assert out.sub_state == MissionSubState.SETTLING

    out = sm.step(31.6, (0.50, 1.65, math.pi / 2.0), 0.005, None, False, None)
    assert out.sub_state == MissionSubState.RETRACTING
    assert out.linear_x == pytest.approx(-sm.cfg.backout_vel_x)

    # +y yönüne bakan robotta geri çekilme -y yönünde gerçekleşir.
    out = sm.step(36.0, (0.50, 0.99, math.pi / 2.0), 0.005, None, False, None)
    assert out.state == MissionState.DONE
    assert out.send_stop_pulse
    assert not out.publish_cmd_vel


def test_realign_backup_and_max_attempts_failure():
    sm = _make_sm(max_realign_attempts=2, realign_backup_dist=0.35)
    sm.start(0.0)
    sm.step(0.1, (0.0, 0.0, 0.0), 0.005, None, False, None)
    sm.notify_nav_succeeded(1.0)
    sm.step(1.1, (3.4, 0.0, 0.0), 0.005, None, False, None)

    for attempt in (1, 2):
        # Standoff'a gir, FINE_ALIGN'da yaw uygun ama |y| > 0.025 -> REALIGN_BACKUP.
        sm.step(1.2 + attempt * 5.0, (3.8, 0.0, 0.0), 0.005, (0.78, 0.06, 0.0), True, 1.2 + attempt * 5.0)
        out = sm.step(1.3 + attempt * 5.0, (3.8, 0.0, 0.0), 0.005, (0.78, 0.06, 0.0), True, 1.3 + attempt * 5.0)
        assert out.sub_state == MissionSubState.REALIGN_BACKUP
        assert out.linear_x == pytest.approx(-sm.cfg.backout_vel_x)

        # 0.35 m geri çıkınca APPROACH'a döner.
        out = sm.step(3.8 + attempt * 5.0, (3.44, 0.0, 0.0), 0.005, None, False, None)
        assert out.sub_state == MissionSubState.APPROACH

    # 3. kez hizasız gelince FAILED olmalı.
    sm.step(20.0, (3.8, 0.0, 0.0), 0.005, (0.78, 0.06, 0.0), True, 20.0)
    out = sm.step(20.1, (3.8, 0.0, 0.0), 0.005, (0.78, 0.06, 0.0), True, 20.1)
    assert out.state == MissionState.FAILED
    assert out.send_stop_pulse
    assert not out.publish_cmd_vel


def test_timeouts_and_safety_tilt():
    # Algılama zaman aşımı -> FAILED.
    sm = _make_sm(perception_timeout_sec=1.5)
    sm.start(0.0)
    sm.step(0.1, (0.0, 0.0, 0.0), 0.005, None, False, None)
    sm.notify_nav_succeeded(1.0)
    sm.step(1.1, (3.4, 0.0, 0.0), 0.005, None, False, None)
    out = sm.step(2.0, (3.4, 0.0, 0.0), 0.005, None, False, None)
    assert out.state == MissionState.ALIGN_AND_DOCK
    assert out.linear_x == 0.0  # Timeout dolana kadar kör ilerlemez.
    out = sm.step(2.7, (3.4, 0.0, 0.0), 0.005, None, False, None)
    assert out.state == MissionState.FAILED
    assert out.send_stop_pulse

    # Nav2 başarısızlığı -> FAILED.
    sm_nav = _make_sm()
    sm_nav.start(0.0)
    sm_nav.step(0.1, (0.0, 0.0, 0.0), 0.005, None, False, None)
    sm_nav.notify_nav_failed(2.0, 'ABORTED')
    out = sm_nav.step(2.1, (0.5, 0.0, 0.0), 0.005, None, False, None)
    assert out.state == MissionState.FAILED

    # Çatal zaman aşımı -> FAILED.
    sm_fork = _make_sm(fork_timeout_sec=2.0)
    sm_fork.start(0.0)
    out = sm_fork.step(2.5, (0.0, 0.0, 0.0), 0.12, None, False, None)
    assert out.state == MissionState.FAILED

    # Aşırı devrilme eğimi -> Nav2 iptal edilir ve FAILED.
    sm_tilt = _make_sm(max_tilt_rad=0.35)
    sm_tilt.start(0.0)
    sm_tilt.step(0.1, (0.0, 0.0, 0.0), 0.005, None, False, None)
    out = sm_tilt.step(0.5, (0.2, 0.0, 0.0), 0.005, None, False, None, imu_rpy=(0.45, 0.0, 0.0))
    assert out.state == MissionState.FAILED
    assert out.cancel_nav

    # FAILED durumundan servisle yeniden başlatılabilir.
    ok_restart, _ = sm_tilt.start(3.0)
    assert ok_restart
    assert sm_tilt.state == MissionState.NAV_TO_PREDOCK


def test_default_config_hardened_parameters():
    cfg = MissionConfig()
    assert cfg.max_tilt_rad == pytest.approx(0.15)
    assert cfg.realign_backup_dist == pytest.approx(0.50)

    # Varsayılan ~8.6° (0.15 rad) sınırı 0.18 rad eğimde erken FAILED tetiklemeli.
    sm = ForkliftMissionStateMachine()
    sm.start(0.0)
    sm.step(0.1, (0.0, 0.0, 0.0), 0.005, None, False, None)
    out = sm.step(0.2, (0.1, 0.0, 0.0), 0.005, None, False, None, imu_rpy=(0.18, 0.0, 0.0))
    assert out.state == MissionState.FAILED
    assert out.cancel_nav


def test_cancel_resets_active_and_terminal_states():
    # 1) NAV_TO_PREDOCK içinden iptal.
    sm = _make_sm()
    ok, _ = sm.cancel(0.5)
    assert ok
    assert sm.state == MissionState.IDLE

    sm.start(1.0)
    sm.step(1.1, (0.0, 0.0, 0.0), 0.005, None, False, None)
    assert sm.state == MissionState.NAV_TO_PREDOCK
    assert sm.sub_state == MissionSubState.NAVIGATING

    ok, _ = sm.cancel(2.0)
    assert ok
    assert sm.state == MissionState.IDLE
    assert sm.sub_state == MissionSubState.NONE
    assert not sm._nav_active
    assert sm._last_step_sec is None
    # İptal sonrası gecikmiş Nav2 sonucu durumu bozmamalı.
    sm.notify_nav_succeeded(2.5)
    out = sm.step(2.6, (0.0, 0.0, 0.0), 0.005, None, False, None)
    assert out.state == MissionState.IDLE
    assert not out.publish_cmd_vel

    # 2) ALIGN_AND_DOCK / REALIGN_BACKUP içinden iptal tüm sayaç ve hedefleri temizlemeli.
    sm.start(3.0)
    sm.step(3.1, (0.0, 0.0, 0.0), 0.005, None, False, None)
    sm.notify_nav_succeeded(4.0)
    sm.step(4.1, (3.4, 0.0, 0.0), 0.005, None, False, None)
    sm.step(4.2, (3.8, 0.0, 0.0), 0.005, (0.78, 0.06, 0.0), True, 4.2)
    out = sm.step(4.3, (3.8, 0.0, 0.0), 0.005, (0.78, 0.06, 0.0), True, 4.3)
    assert out.sub_state == MissionSubState.REALIGN_BACKUP
    assert sm._realign_attempts == 1
    assert sm._target_drive_dist == pytest.approx(0.50)

    ok, _ = sm.cancel(4.5)
    assert ok
    assert sm.state == MissionState.IDLE
    assert sm.sub_state == MissionSubState.NONE
    assert sm._realign_attempts == 0
    assert sm._drive_start_x == 0.0
    assert sm._drive_start_y == 0.0
    assert sm._hold_yaw == 0.0
    assert sm._target_drive_dist == 0.0

    # 3) FAILED durumundan iptal -> IDLE ve yeniden başlatılabilir.
    sm.start(5.0)
    sm.step(5.2, (0.0, 0.0, 0.0), 0.005, None, False, None, imu_rpy=(0.25, 0.0, 0.0))
    assert sm.state == MissionState.FAILED
    ok, _ = sm.cancel(6.0)
    assert ok
    assert sm.state == MissionState.IDLE
    ok_restart, _ = sm.start(7.0)
    assert ok_restart
    assert sm.state == MissionState.NAV_TO_PREDOCK


def test_estop_freezes_timers_and_resumes():
    sm = _make_sm(perception_timeout_sec=1.5, drive_timeout_sec=5.0)
    sm.start(0.0)
    sm.step(MissionInputs(now_sec=0.1, odom_pose=(0.0, 0.0, 0.0), fork_pos=0.005))
    sm.notify_nav_succeeded(1.0)
    sm.step(MissionInputs(now_sec=1.1, odom_pose=(3.4, 0.0, 0.0), fork_pos=0.005))

    # 1) APPROACH sırasında E-stop: perception_timeout_sec (1.5 s) dolmamalı ve 0 hız dönmeli.
    out = sm.step(MissionInputs(
        now_sec=1.2, odom_pose=(3.4, 0.0, 0.0), fork_pos=0.005,
        pallet_pose=(1.10, 0.01, 0.0), pallet_detected=True, pallet_stamp_sec=1.2,
    ))
    assert out.sub_state == MissionSubState.APPROACH
    assert out.linear_x > 0.0

    out = sm.step(MissionInputs(
        now_sec=10.0, odom_pose=(3.4, 0.0, 0.0), fork_pos=0.005,
        pallet_detected=False, e_stop_active=True,
    ))
    assert out.state == MissionState.ALIGN_AND_DOCK
    assert out.sub_state == MissionSubState.APPROACH
    assert out.publish_cmd_vel
    assert out.linear_x == 0.0
    assert out.angular_z == 0.0

    # E-stop kalkınca kaldığı yerden taze algılama ile devam eder.
    out = sm.step(MissionInputs(
        now_sec=10.2, odom_pose=(3.81, 0.0, 0.0), fork_pos=0.005,
        pallet_pose=(0.78, 0.0, 0.0), pallet_detected=True, pallet_stamp_sec=10.2,
        e_stop_active=False,
    ))
    assert out.sub_state == MissionSubState.FINE_ALIGN

    # 2) BLIND_INSERT sırasında E-stop: drive_timeout_sec (5.0 s) donmalı.
    out = sm.step(MissionInputs(
        now_sec=10.3, odom_pose=(3.81, 0.0, 0.0), fork_pos=0.005,
        pallet_pose=(0.78, 0.0, 0.0), pallet_detected=True, pallet_stamp_sec=10.3,
    ))
    assert out.sub_state == MissionSubState.BLIND_INSERT

    # 3.0 s normal sürüş (drive elapsed = 3.0 s).
    out = sm.step(MissionInputs(now_sec=13.3, odom_pose=(3.95, 0.0, 0.0), fork_pos=0.005))
    assert out.sub_state == MissionSubState.BLIND_INSERT
    assert out.linear_x == pytest.approx(sm.cfg.insert_vel_x)

    # 20.0 s E-stop -> hala FAILED olmamalı, hız 0 olmalı.
    out = sm.step(MissionInputs(
        now_sec=13.4, odom_pose=(3.95, 0.0, 0.0), fork_pos=0.005, e_stop_active=True
    ))
    out = sm.step(MissionInputs(
        now_sec=33.4, odom_pose=(3.95, 0.0, 0.0), fork_pos=0.005, e_stop_active=True
    ))
    assert out.state == MissionState.ALIGN_AND_DOCK
    assert out.sub_state == MissionSubState.BLIND_INSERT
    assert out.linear_x == 0.0
    assert out.angular_z == 0.0

    # E-stop kalkınca kalan ~2.0 s içinde sürüş devam eder, sonra normal timeout çalışır.
    out = sm.step(MissionInputs(
        now_sec=34.0, odom_pose=(4.05, 0.0, 0.0), fork_pos=0.005, e_stop_active=False
    ))
    assert out.sub_state == MissionSubState.BLIND_INSERT
    assert out.linear_x == pytest.approx(sm.cfg.insert_vel_x)

    # 3) LIFT_AND_BACKOUT / BACKING_OUT sırasında E-stop.
    out = sm.step(MissionInputs(now_sec=34.5, odom_pose=(4.23, 0.0, 0.0), fork_pos=0.005))
    assert out.state == MissionState.LIFT_AND_BACKOUT
    out = sm.step(MissionInputs(now_sec=35.0, odom_pose=(4.23, 0.0, 0.0), fork_pos=0.100))
    assert out.sub_state == MissionSubState.SETTLING
    out = sm.step(MissionInputs(now_sec=35.6, odom_pose=(4.23, 0.0, 0.0), fork_pos=0.100))
    assert out.sub_state == MissionSubState.BACKING_OUT

    out = sm.step(MissionInputs(
        now_sec=50.0, odom_pose=(4.23, 0.0, 0.0), fork_pos=0.100, e_stop_active=True
    ))
    assert out.state == MissionState.LIFT_AND_BACKOUT
    assert out.sub_state == MissionSubState.BACKING_OUT
    assert out.linear_x == 0.0
    assert out.angular_z == 0.0

    out = sm.step(MissionInputs(
        now_sec=50.5, odom_pose=(3.55, 0.0, 0.0), fork_pos=0.100, e_stop_active=False
    ))
    assert out.state == MissionState.TRANSPORT

    # 4) PLACE_AND_RETRACT / RETRACTING sırasında E-stop -> serbest kalınca DONE.
    sm.notify_nav_succeeded(60.0)
    sm.step(MissionInputs(now_sec=60.1, odom_pose=(0.50, 1.65, math.pi / 2.0), fork_pos=0.100))
    sm.step(MissionInputs(now_sec=60.5, odom_pose=(0.50, 1.65, math.pi / 2.0), fork_pos=0.005))
    out = sm.step(MissionInputs(now_sec=61.1, odom_pose=(0.50, 1.65, math.pi / 2.0), fork_pos=0.005))
    assert out.sub_state == MissionSubState.RETRACTING

    out = sm.step(MissionInputs(
        now_sec=75.0, odom_pose=(0.50, 1.65, math.pi / 2.0), fork_pos=0.005, e_stop_active=True
    ))
    assert out.state == MissionState.PLACE_AND_RETRACT
    assert out.sub_state == MissionSubState.RETRACTING
    assert out.linear_x == 0.0

    out = sm.step(MissionInputs(
        now_sec=75.5, odom_pose=(0.50, 0.99, math.pi / 2.0), fork_pos=0.005, e_stop_active=False
    ))
    assert out.state == MissionState.DONE
    assert out.send_stop_pulse
