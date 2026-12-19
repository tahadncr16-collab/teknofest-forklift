# Amaç: Saf deterministik iki aşamalı PID görsel docking ve 5 adımlı A→B forklift görev durum makinesi.
# Sahibi: mission-engineer
# Kontrat: docs/INTERFACES.md §2, §4 (/cmd_vel/docking, /fork_controller/commands, /mission/*);
#          docs/DECISIONS.md D-005, D-009, D-013; docs/PHASE2_PLAN.md

from dataclasses import dataclass
from enum import Enum
import math
from typing import Optional, Tuple, Union


class MissionState(str, Enum):
    """docs/INTERFACES.md §4 kontratındaki /mission/state durum adları."""

    IDLE = 'IDLE'
    NAV_TO_PREDOCK = 'NAV_TO_PREDOCK'
    ALIGN_AND_DOCK = 'ALIGN_AND_DOCK'
    LIFT_AND_BACKOUT = 'LIFT_AND_BACKOUT'
    TRANSPORT = 'TRANSPORT'
    PLACE_AND_RETRACT = 'PLACE_AND_RETRACT'
    DONE = 'DONE'
    FAILED = 'FAILED'


class MissionSubState(str, Enum):
    """Her ana faz içindeki deterministik alt adımlar (log ve birim testi için)."""

    NONE = 'NONE'
    LOWER_FORK = 'LOWER_FORK'
    NAVIGATING = 'NAVIGATING'
    APPROACH = 'APPROACH'
    FINE_ALIGN = 'FINE_ALIGN'
    REALIGN_BACKUP = 'REALIGN_BACKUP'
    BLIND_INSERT = 'BLIND_INSERT'
    LIFTING = 'LIFTING'
    SETTLING = 'SETTLING'
    BACKING_OUT = 'BACKING_OUT'
    LOWERING = 'LOWERING'
    RETRACTING = 'RETRACTING'


def wrap_angle(angle: float) -> float:
    """Açıyı [-pi, +pi] aralığına indirger (±pi sarma hatalarını önler)."""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value: float, low: float, high: float) -> float:
    """Değeri [low, high] aralığına kırpar."""
    return max(low, min(high, value))


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """Düzlemsel (Z ekseni) yaw açısını (x, y, z, w) kuaterniyonuna çevirir."""
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def quaternion_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Kuaterniyondan düzlemsel yaw açısını [rad] çıkarır."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_to_rpy(
    qx: float, qy: float, qz: float, qw: float
) -> Optional[Tuple[float, float, float]]:
    """Kuaterniyonu (roll, pitch, yaw) açılarına [rad] dönüştürür.

    Gazebo IMU yönelimi sıfır normlu gelebileceğinden geçersiz girdi için None döndürür.
    """
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-9:
        return None
    x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm

    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = clamp(2.0 * (w * y - z * x), -1.0, 1.0)
    pitch = math.asin(sinp)

    yaw = quaternion_to_yaw(x, y, z, w)
    return (roll, pitch, yaw)


def signed_forward_distance(
    start_x: float,
    start_y: float,
    start_yaw: float,
    cur_x: float,
    cur_y: float,
) -> float:
    """Başlangıç pozunun ileri ekseni (+X) üzerindeki işaretli ilerleme mesafesini [m] döndürür.

    Öklid mesafesi yerine işaretli izdüşüm kullanmak, ufak geri/yanal salınımların
    yanlışlıkla ileri mesafe olarak sayılmasını engeller.
    """
    dx = cur_x - start_x
    dy = cur_y - start_y
    return dx * math.cos(start_yaw) + dy * math.sin(start_yaw)


def pallet_frame_offsets(
    pallet_x: float, pallet_y: float, pallet_yaw: float
) -> Tuple[float, float]:
    """Palet ön yüzüne dik mesafeyi (d_perp) ve palet merkez ekseninden yanal sapmayı (lat_err) döndürür.

    2B rijit dönüşüm:
    - d_perp: robotun palet ön düzlemine dik uzaklığı [m] (paletin -X_palet ekseni boyunca).
    - lat_err: palet merkez çizgisinin palet çerçevesinde robota göre işaretli yanal konumu [m]
      (+ değer palet ekseninin robotun solunda olduğunu gösterir; robot yöneliminden bağımsızdır).
    """
    psi = wrap_angle(pallet_yaw)
    c = math.cos(psi)
    s = math.sin(psi)
    d_perp = pallet_x * c + pallet_y * s
    lat_err = pallet_y * c - pallet_x * s
    return d_perp, lat_err


@dataclass
class MissionConfig:
    """config/mission.yaml ile birebir eşleşen görev ve PID parametreleri."""

    predock_pose: Tuple[float, float, float] = (3.40, 0.00, 0.00)
    drop_pose: Tuple[float, float, float] = (0.50, 1.65, 1.5708)

    fork_down: float = 0.005
    fork_carry: float = 0.100
    fork_tolerance: float = 0.008
    fork_settle_sec: float = 0.5

    standoff_dist: float = 0.78
    target_insert_pallet_x: float = 0.37
    min_insert_dist: float = 0.25
    max_insert_dist: float = 0.55

    align_y_tol: float = 0.025
    align_yaw_tol: float = 0.035

    kp_y: float = 1.6
    kp_yaw: float = 1.4
    kp_heading_hold: float = 1.5

    approach_vel_x: float = 0.12
    insert_vel_x: float = 0.10
    backout_vel_x: float = 0.15
    max_dock_omega: float = 0.40
    max_hold_omega: float = 0.25

    backout_dist: float = 0.65
    retract_dist: float = 0.65
    # Büyük yanal kaçıklıklarda tek denemede hizalanma payı için 0.50 m geri çıkış.
    realign_backup_dist: float = 0.50

    perception_timeout_sec: float = 1.5
    max_realign_attempts: int = 2
    fork_timeout_sec: float = 8.0
    nav_timeout_sec: float = 90.0
    drive_timeout_sec: float = 15.0
    # Yüklü devrilmeyi erken yakalamak için ~8.6° (0.15 rad) güvenlik sınırı.
    max_tilt_rad: float = 0.15


@dataclass
class MissionInputs:
    """Durum makinesinin tek kontrol adımında okuduğu sensör ve güvenlik girdileri."""

    now_sec: float
    odom_pose: Optional[Tuple[float, float, float]] = None
    fork_pos: Optional[float] = None
    pallet_pose: Optional[Tuple[float, float, float]] = None
    pallet_detected: bool = False
    pallet_stamp_sec: Optional[float] = None
    imu_rpy: Optional[Tuple[float, float, float]] = None
    # Operatör E-stop aktifken docking zamanlayıcıları dondurulur ve 0 hız üretilir.
    e_stop_active: bool = False


@dataclass
class MissionOutput:
    """Durum makinesinin tek kontrol adımında ürettiği komut paketi."""

    state: MissionState
    sub_state: MissionSubState
    publish_cmd_vel: bool = False
    linear_x: float = 0.0
    angular_z: float = 0.0
    fork_cmd: Optional[float] = None
    nav_goal: Optional[Tuple[float, float, float]] = None
    cancel_nav: bool = False
    send_stop_pulse: bool = False
    state_changed: bool = False
    reason: str = ''


class ForkliftMissionStateMachine:
    """ROS 2 bağımlılığı olmayan deterministik 5 adımlı forklift görev durum makinesi.

    Akış: IDLE -> NAV_TO_PREDOCK -> ALIGN_AND_DOCK -> LIFT_AND_BACKOUT
          -> TRANSPORT -> PLACE_AND_RETRACT -> DONE (herhangi bir hatada -> FAILED).
    """

    def __init__(self, config: Optional[MissionConfig] = None) -> None:
        self.cfg = config if config is not None else MissionConfig()
        self.state: MissionState = MissionState.IDLE
        self.sub_state: MissionSubState = MissionSubState.NONE
        self.last_reason: str = ''

        self._phase_enter_sec: float = 0.0
        self._sub_enter_sec: float = 0.0
        self._last_valid_perception_sec: float = 0.0
        self._last_step_sec: Optional[float] = None
        self._realign_attempts: int = 0

        self._drive_start_x: float = 0.0
        self._drive_start_y: float = 0.0
        self._hold_yaw: float = 0.0
        self._target_drive_dist: float = 0.0
        # Odometri tabanlı eksene oturan geri çıkış (REALIGN_BACKUP) hedef pozu ve alt fazı.
        self._realign_goal_x: float = 0.0
        self._realign_goal_y: float = 0.0
        self._realign_goal_yaw: float = 0.0
        self._realign_turn_phase: bool = False

        self._nav_active: bool = False
        self._pending_nav_result: Optional[Tuple[bool, str]] = None
        self._pending_stop_pulse: bool = False
        self._pending_cancel_nav: bool = False
        self._pending_state_changed: bool = False

    def compute_approach_cmd(
        self,
        pallet_y: float,
        pallet_yaw: float,
        pallet_x: Optional[float] = None,
    ) -> Tuple[float, float]:
        """Aşama A görsel hizalama hızlarını (vx, wz) hesaplar.

        PHASE2_PLAN işaret sözleşmesi:
        - +pallet_y: palet robotun solunda -> CCW (+wz) dönüş gerekir.
        - +pallet_yaw: palet CCW dönük -> paralel olmak için CCW (+wz) dönüş gerekir.

        pallet_x verildiğinde palet merkez eksenine Stanley cross-track yönelimi uygulanır
        ve front_camera yatay görüş açısı (±34.5° yarım açı içinde güvenli ±0.30 rad pay)
        korunarak etiketin kadrajdan çıkması engellenir.
        """
        yaw_err = wrap_angle(pallet_yaw)
        if pallet_x is None:
            omega = clamp(
                self.cfg.kp_y * pallet_y + self.cfg.kp_yaw * yaw_err,
                -self.cfg.max_dock_omega,
                self.cfg.max_dock_omega,
            )
            if abs(yaw_err) > 0.30:
                # Büyük açı hatasında ilerlemek yanal sapmayı büyütür; önce yerinde hizalan.
                return 0.0, omega
            # Yanal sapma büyüdükçe doğrusal hız azaltılarak standoff öncesi hizalanma payı artırılır.
            speed_scale = clamp(1.0 - 0.5 * (abs(pallet_y) / 0.15), 0.4, 1.0)
            return self.cfg.approach_vel_x * speed_scale, omega

        d_perp, lat_err = pallet_frame_offsets(pallet_x, pallet_y, yaw_err)
        # Palet merkez eksenine yumuşak oturma için kalan mesafeye uyarlanan bakış mesafesi [m].
        lookahead = clamp(d_perp - self.cfg.standoff_dist + 0.35, 0.35, 0.80)
        desired_heading = wrap_angle(yaw_err + math.atan2(lat_err, lookahead))

        # Kamera FOV koruması: front_camera (x_base = +0.315 m, HFOV = 69°) içinde 10 cm etiketi
        # ve EMA gecikmesini güvenle tutmak için etiket yönünden en fazla ±0.30 rad sapılır.
        cam_dx = max(pallet_x - 0.315, 0.15)
        marker_bearing = math.atan2(pallet_y, cam_dx)
        fov_margin_rad = 0.30
        desired_heading = clamp(
            desired_heading,
            marker_bearing - fov_margin_rad,
            marker_bearing + fov_margin_rad,
        )

        omega = clamp(
            1.4 * self.cfg.kp_yaw * desired_heading,
            -self.cfg.max_dock_omega,
            self.cfg.max_dock_omega,
        )
        if abs(desired_heading) > 0.30:
            # Büyük yönelim hatasında ilerlemek yanal sapmayı büyütür; önce yerinde dön.
            return 0.0, omega
        # Palet ekseninden yanal sapma büyüdükçe doğrusal hız düşürülerek hizalanma payı artırılır.
        speed_scale = clamp(1.0 - 0.6 * (abs(lat_err) / 0.20), 0.35, 1.0)
        return self.cfg.approach_vel_x * speed_scale, omega

    def compute_fine_align_cmd(self, pallet_yaw: float) -> float:
        """Standoff noktasında yerinde ince açı düzeltme hızını (wz) hesaplar."""
        yaw_err = wrap_angle(pallet_yaw)
        return clamp(
            self.cfg.kp_yaw * yaw_err,
            -self.cfg.max_dock_omega,
            self.cfg.max_dock_omega,
        )

    def compute_heading_hold_omega(self, hold_yaw: float, current_yaw: float) -> float:
        """Kör giriş ve düz geri çıkışta başlangıç yönünü koruyan oransal açısal hızı döndürür."""
        yaw_err = wrap_angle(current_yaw - hold_yaw)
        return clamp(
            -self.cfg.kp_heading_hold * yaw_err,
            -self.cfg.max_hold_omega,
            self.cfg.max_hold_omega,
        )

    def compute_insert_dist(self, measured_x: float) -> float:
        """Ölçülen palet ön yüz mesafesinden güvenli kör giriş mesafesini hesaplar."""
        raw = measured_x - self.cfg.target_insert_pallet_x
        return clamp(raw, self.cfg.min_insert_dist, self.cfg.max_insert_dist)

    def _transition(
        self,
        new_state: MissionState,
        new_sub_state: MissionSubState,
        now_sec: float,
        reason: str = '',
    ) -> None:
        if new_state != self.state:
            self._pending_state_changed = True
            self._phase_enter_sec = now_sec
        self.state = new_state
        self.sub_state = new_sub_state
        self._sub_enter_sec = now_sec
        self.last_reason = reason

    def _fail(self, now_sec: float, reason: str) -> MissionOutput:
        was_nav = self._nav_active
        was_docking = self.state in (
            MissionState.ALIGN_AND_DOCK,
            MissionState.LIFT_AND_BACKOUT,
            MissionState.PLACE_AND_RETRACT,
        )
        self._nav_active = False
        self._pending_nav_result = None
        if was_nav:
            self._pending_cancel_nav = True
        if was_docking:
            self._pending_stop_pulse = True
        self._transition(MissionState.FAILED, MissionSubState.NONE, now_sec, reason)
        return self._build_output(publish_cmd_vel=False, reason=reason)

    def _build_output(
        self,
        publish_cmd_vel: bool = False,
        linear_x: float = 0.0,
        angular_z: float = 0.0,
        fork_cmd: Optional[float] = None,
        nav_goal: Optional[Tuple[float, float, float]] = None,
        reason: str = '',
    ) -> MissionOutput:
        out = MissionOutput(
            state=self.state,
            sub_state=self.sub_state,
            publish_cmd_vel=publish_cmd_vel,
            linear_x=linear_x,
            angular_z=angular_z,
            fork_cmd=fork_cmd,
            nav_goal=nav_goal,
            cancel_nav=self._pending_cancel_nav,
            send_stop_pulse=self._pending_stop_pulse,
            state_changed=self._pending_state_changed,
            reason=reason if reason else self.last_reason,
        )
        self._pending_cancel_nav = False
        self._pending_stop_pulse = False
        self._pending_state_changed = False
        return out

    def start(self, now_sec: float) -> Tuple[bool, str]:
        """IDLE / DONE / FAILED durumundayken yeni A→B görevi başlatır."""
        if self.state not in (MissionState.IDLE, MissionState.DONE, MissionState.FAILED):
            return False, f'Görev zaten aktif ({self.state.value})'

        self._realign_attempts = 0
        self._realign_goal_x = 0.0
        self._realign_goal_y = 0.0
        self._realign_goal_yaw = 0.0
        self._realign_turn_phase = False
        self._nav_active = False
        self._pending_nav_result = None
        self._pending_cancel_nav = False
        self._pending_stop_pulse = False
        self._last_valid_perception_sec = now_sec
        self._last_step_sec = now_sec
        self._transition(
            MissionState.NAV_TO_PREDOCK,
            MissionSubState.LOWER_FORK,
            now_sec,
            'Görev başlatıldı: çatal indiriliyor',
        )
        return True, 'Görev başlatıldı'

    def cancel(self, now_sec: float = 0.0) -> Tuple[bool, str]:
        """Aktif görevi veya DONE/FAILED durumunu temizleyerek IDLE durumuna sıfırlar."""
        prev_state = self.state
        self.state = MissionState.IDLE
        self.sub_state = MissionSubState.NONE
        self._phase_enter_sec = now_sec
        self._sub_enter_sec = now_sec
        self._last_valid_perception_sec = now_sec
        self._last_step_sec = None
        self._realign_attempts = 0
        self._drive_start_x = 0.0
        self._drive_start_y = 0.0
        self._hold_yaw = 0.0
        self._target_drive_dist = 0.0
        self._realign_goal_x = 0.0
        self._realign_goal_y = 0.0
        self._realign_goal_yaw = 0.0
        self._realign_turn_phase = False
        self._nav_active = False
        self._pending_nav_result = None
        self._pending_cancel_nav = False
        self._pending_stop_pulse = False
        self._pending_state_changed = False
        if prev_state == MissionState.IDLE:
            msg = 'Görev zaten IDLE durumunda'
        else:
            msg = f'Görev iptal edildi ({prev_state.value} -> IDLE)'
        self.last_reason = msg
        return True, msg

    def notify_nav_succeeded(self, now_sec: float) -> None:
        """Nav2 NavigateToPose eylemi başarıyla tamamlandığında çağrılır."""
        if self._nav_active:
            self._pending_nav_result = (True, f'Nav2 hedefi tamamlandı ({now_sec:.2f}s)')

    def notify_nav_failed(self, now_sec: float, reason: str) -> None:
        """Nav2 NavigateToPose eylemi iptal edildiğinde veya başarısız olduğunda çağrılır."""
        if self._nav_active:
            self._pending_nav_result = (False, f'{reason} ({now_sec:.2f}s)')

    def _snapshot_drive_origin(self, odom_pose: Tuple[float, float, float]) -> None:
        self._drive_start_x, self._drive_start_y, self._hold_yaw = odom_pose

    def _is_perception_fresh(
        self,
        now_sec: float,
        pallet_pose: Optional[Tuple[float, float, float]],
        pallet_detected: bool,
        pallet_stamp_sec: Optional[float],
    ) -> bool:
        if not pallet_detected or pallet_pose is None or pallet_stamp_sec is None:
            return False
        age = now_sec - pallet_stamp_sec
        return -0.2 <= age <= self.cfg.perception_timeout_sec

    def step(
        self,
        now_sec: Union[float, MissionInputs],
        odom_pose: Optional[Tuple[float, float, float]] = None,
        fork_pos: Optional[float] = None,
        pallet_pose: Optional[Tuple[float, float, float]] = None,
        pallet_detected: bool = False,
        pallet_stamp_sec: Optional[float] = None,
        imu_rpy: Optional[Tuple[float, float, float]] = None,
        e_stop_active: bool = False,
    ) -> MissionOutput:
        """Durum makinesini tek bir kontrol adımı ilerletir.

        Hem doğrudan konumsal argümanları hem de MissionInputs nesnesini kabul eder.
        """
        if isinstance(now_sec, MissionInputs):
            inp = now_sec
            now_sec = inp.now_sec
            odom_pose = inp.odom_pose
            fork_pos = inp.fork_pos
            pallet_pose = inp.pallet_pose
            pallet_detected = inp.pallet_detected
            pallet_stamp_sec = inp.pallet_stamp_sec
            imu_rpy = inp.imu_rpy
            e_stop_active = inp.e_stop_active

        if self._last_step_sec is not None and now_sec > self._last_step_sec:
            dt = now_sec - self._last_step_sec
        else:
            dt = 0.0
        self._last_step_sec = now_sec

        if self.state in (MissionState.IDLE, MissionState.DONE, MissionState.FAILED):
            return self._build_output(publish_cmd_vel=False)

        # Güvenlik: aşırı roll/pitch (devrilme başlangıcı) her aktif fazda anında duruş tetikler.
        if imu_rpy is not None:
            roll, pitch, _ = imu_rpy
            if abs(roll) > self.cfg.max_tilt_rad or abs(pitch) > self.cfg.max_tilt_rad:
                return self._fail(
                    now_sec,
                    f'Güvenlik eğim sınırı aşıldı (roll={roll:.3f}, pitch={pitch:.3f} rad)',
                )

        # E-stop aktifken docking/sürüş zamanlayıcılarını dt kadar ileri kaydır ki operatör
        # freni tutarken drive_timeout_sec veya perception_timeout_sec yanlışlıkla FAILED üretmesin.
        if e_stop_active and self.state in (
            MissionState.ALIGN_AND_DOCK,
            MissionState.LIFT_AND_BACKOUT,
            MissionState.PLACE_AND_RETRACT,
        ):
            self._phase_enter_sec += dt
            self._sub_enter_sec += dt
            self._last_valid_perception_sec += dt
            return self._build_output(
                publish_cmd_vel=True,
                linear_x=0.0,
                angular_z=0.0,
                reason='E-stop aktif: hareket ve zamanlayıcılar donduruldu',
            )

        if self.state == MissionState.NAV_TO_PREDOCK:
            return self._step_nav_to_predock(now_sec, fork_pos)
        if self.state == MissionState.ALIGN_AND_DOCK:
            return self._step_align_and_dock(
                now_sec, odom_pose, pallet_pose, pallet_detected, pallet_stamp_sec
            )
        if self.state == MissionState.LIFT_AND_BACKOUT:
            return self._step_lift_and_backout(now_sec, odom_pose, fork_pos)
        if self.state == MissionState.TRANSPORT:
            return self._step_transport(now_sec)
        if self.state == MissionState.PLACE_AND_RETRACT:
            return self._step_place_and_retract(now_sec, odom_pose, fork_pos)

        return self._build_output(publish_cmd_vel=False)

    def _step_nav_to_predock(
        self, now_sec: float, fork_pos: Optional[float]
    ) -> MissionOutput:
        if self.sub_state == MissionSubState.LOWER_FORK:
            if (now_sec - self._sub_enter_sec) > self.cfg.fork_timeout_sec:
                return self._fail(now_sec, 'NAV_TO_PREDOCK çatal indirme zaman aşımı')
            if fork_pos is not None and fork_pos <= self.cfg.fork_down + self.cfg.fork_tolerance:
                self._nav_active = True
                self._pending_nav_result = None
                self._transition(
                    MissionState.NAV_TO_PREDOCK,
                    MissionSubState.NAVIGATING,
                    now_sec,
                    'Nav2 predock hedefine gönderiliyor',
                )
                return self._build_output(
                    publish_cmd_vel=False,
                    fork_cmd=self.cfg.fork_down,
                    nav_goal=self.cfg.predock_pose,
                )
            return self._build_output(publish_cmd_vel=False, fork_cmd=self.cfg.fork_down)

        # NAVIGATING: /cmd_vel/docking kesinlikle yayınlanmaz -> twist_mux /cmd_vel/nav'ı geçirir.
        if self._pending_nav_result is not None:
            ok, msg = self._pending_nav_result
            self._pending_nav_result = None
            self._nav_active = False
            if not ok:
                return self._fail(now_sec, f'NAV_TO_PREDOCK başarısız: {msg}')
            self._realign_attempts = 0
            self._last_valid_perception_sec = now_sec
            self._transition(
                MissionState.ALIGN_AND_DOCK,
                MissionSubState.APPROACH,
                now_sec,
                'Predock tamamlandı, görsel PID hizalama başlıyor',
            )
            return self._build_output(publish_cmd_vel=True, linear_x=0.0, angular_z=0.0)

        if (now_sec - self._sub_enter_sec) > self.cfg.nav_timeout_sec:
            return self._fail(now_sec, 'NAV_TO_PREDOCK Nav2 zaman aşımı')
        return self._build_output(publish_cmd_vel=False)

    def _start_realign_backup(
        self,
        now_sec: float,
        odom_pose: Tuple[float, float, float],
        pallet_pose: Tuple[float, float, float],
        err_desc: str,
    ) -> MissionOutput:
        """Palet merkez ekseninde gerideki yeniden yaklaşım noktasına odometri güdümlü geri çıkış başlatır.

        Düz geri çıkmak palete paralel eksendeki yanal hatayı azaltmadığından, anlık taze
        pallet_pose odometri çerçevesine taşınır ve palet normal ekseninde
        (standoff_dist + realign_backup_dist) mesafedeki merkez noktası hedef seçilir.
        """
        if self._realign_attempts >= self.cfg.max_realign_attempts:
            return self._fail(
                now_sec,
                f'Maksimum yeniden hizalama denemesi aşıldı ({err_desc})',
            )

        self._realign_attempts += 1
        self._target_drive_dist = self.cfg.realign_backup_dist
        self._snapshot_drive_origin(odom_pose)

        rx, ry, rth = odom_pose
        pallet_x, pallet_y, pallet_yaw = pallet_pose
        pal_yaw_odom = wrap_angle(rth + pallet_yaw)
        pal_x_odom = rx + pallet_x * math.cos(rth) - pallet_y * math.sin(rth)
        pal_y_odom = ry + pallet_x * math.sin(rth) + pallet_y * math.cos(rth)

        d_realign = self.cfg.standoff_dist + self.cfg.realign_backup_dist
        self._realign_goal_x = pal_x_odom - d_realign * math.cos(pal_yaw_odom)
        self._realign_goal_y = pal_y_odom - d_realign * math.sin(pal_yaw_odom)
        self._realign_goal_yaw = pal_yaw_odom
        self._realign_turn_phase = False

        self._transition(
            MissionState.ALIGN_AND_DOCK,
            MissionSubState.REALIGN_BACKUP,
            now_sec,
            (
                f'Yanal sapma yüksek ({err_desc}), eksene oturan geri çıkış denemesi '
                f'{self._realign_attempts}/{self.cfg.max_realign_attempts}'
            ),
        )
        return self._build_output(
            publish_cmd_vel=True, linear_x=-self.cfg.backout_vel_x, angular_z=0.0
        )

    def _step_align_and_dock(
        self,
        now_sec: float,
        odom_pose: Optional[Tuple[float, float, float]],
        pallet_pose: Optional[Tuple[float, float, float]],
        pallet_detected: bool,
        pallet_stamp_sec: Optional[float],
    ) -> MissionOutput:
        if self.sub_state in (MissionSubState.APPROACH, MissionSubState.FINE_ALIGN):
            fresh = self._is_perception_fresh(
                now_sec, pallet_pose, pallet_detected, pallet_stamp_sec
            )
            if not fresh:
                if (now_sec - self._last_valid_perception_sec) > self.cfg.perception_timeout_sec:
                    return self._fail(now_sec, 'ALIGN_AND_DOCK palet algılama zaman aşımı')
                # Kısa süreli kare kaybında robot kör ilerlemez, bekler.
                return self._build_output(publish_cmd_vel=True, linear_x=0.0, angular_z=0.0)

            self._last_valid_perception_sec = now_sec
            assert pallet_pose is not None
            pallet_x, pallet_y, pallet_yaw = pallet_pose
            d_perp, lat_err = pallet_frame_offsets(pallet_x, pallet_y, pallet_yaw)

            if self.sub_state == MissionSubState.APPROACH:
                # Hem pallet_x hem palet ön düzlemine dik d_perp standoff_dist altına inmeden dur:
                # çatal uçlarının dönüş yarıçapı (0.672 m) palet ön yüzünden >=10 cm uzakta kalır.
                if min(pallet_x, d_perp) <= self.cfg.standoff_dist:
                    self._transition(
                        MissionState.ALIGN_AND_DOCK,
                        MissionSubState.FINE_ALIGN,
                        now_sec,
                        f'Standoff mesafesine ulaşıldı (x={pallet_x:.3f} m, lat={lat_err:.3f} m)',
                    )
                    return self._build_output(publish_cmd_vel=True, linear_x=0.0, angular_z=0.0)
                vx, wz = self.compute_approach_cmd(pallet_y, pallet_yaw, pallet_x=pallet_x)
                return self._build_output(publish_cmd_vel=True, linear_x=vx, angular_z=wz)

            # FINE_ALIGN: palet ekseninden büyük yanal kaçıklıkta (>0.08 m) yerinde yaw=0'a dönmek
            # hem yanal hatayı azaltmaz hem etiketi kamera kadrajından çıkarabilir; doğrudan geri çık.
            if abs(lat_err) > 0.08:
                if odom_pose is None:
                    return self._fail(now_sec, 'ALIGN_AND_DOCK için /odometry/filtered verisi yok')
                return self._start_realign_backup(
                    now_sec, odom_pose, pallet_pose, f'lat={lat_err:.3f} m'
                )

            # Küçük yanal hatada önce açı hatasını sıfırla ki y ölçümü palete dik eksende doğrulansın.
            if abs(pallet_yaw) > self.cfg.align_yaw_tol:
                wz = self.compute_fine_align_cmd(pallet_yaw)
                return self._build_output(publish_cmd_vel=True, linear_x=0.0, angular_z=wz)

            if odom_pose is None:
                return self._fail(now_sec, 'ALIGN_AND_DOCK için /odometry/filtered verisi yok')

            if abs(pallet_y) <= self.cfg.align_y_tol:
                self._target_drive_dist = self.compute_insert_dist(pallet_x)
                self._snapshot_drive_origin(odom_pose)
                self._transition(
                    MissionState.ALIGN_AND_DOCK,
                    MissionSubState.BLIND_INSERT,
                    now_sec,
                    (
                        f'Hizalama kilitlendi (y={pallet_y:.3f} m, yaw={pallet_yaw:.3f} rad), '
                        f'kör giriş={self._target_drive_dist:.3f} m'
                    ),
                )
                return self._build_output(
                    publish_cmd_vel=True, linear_x=self.cfg.insert_vel_x, angular_z=0.0
                )

            return self._start_realign_backup(
                now_sec, odom_pose, pallet_pose, f'y={pallet_y:.3f} m'
            )

        if self.sub_state == MissionSubState.REALIGN_BACKUP:
            if odom_pose is None:
                return self._fail(now_sec, 'REALIGN_BACKUP için odometri verisi yok')
            if (now_sec - self._sub_enter_sec) > self.cfg.drive_timeout_sec:
                return self._fail(now_sec, 'REALIGN_BACKUP zaman aşımı')

            if not self._realign_turn_phase:
                gx = self._realign_goal_x - odom_pose[0]
                gy = self._realign_goal_y - odom_pose[1]
                dist_to_goal = math.hypot(gx, gy)
                # Palet -X_palet yönünde hedef düzleme ulaşılınca (veya <=3 cm yaklaşınca) dönüş fazına geç.
                past_goal = (
                    gx * math.cos(self._realign_goal_yaw)
                    + gy * math.sin(self._realign_goal_yaw)
                )
                if dist_to_goal <= 0.03 or past_goal >= 0.0:
                    self._realign_turn_phase = True
                else:
                    # Robotun arkasını hedef noktaya çevirerek paletten uzaklaşan yayla merkeze otur.
                    rev_heading = wrap_angle(math.atan2(gy, gx) + math.pi)
                    heading_err = wrap_angle(rev_heading - odom_pose[2])
                    wz = clamp(
                        self.cfg.kp_heading_hold * heading_err,
                        -self.cfg.max_dock_omega,
                        self.cfg.max_dock_omega,
                    )
                    if abs(heading_err) > 0.35:
                        vx = 0.0
                    else:
                        rev_scale = clamp(1.0 - 0.5 * (abs(heading_err) / 0.35), 0.4, 1.0)
                        vx = -self.cfg.backout_vel_x * rev_scale
                    return self._build_output(publish_cmd_vel=True, linear_x=vx, angular_z=wz)

            # Dönüş fazı: gerideki palet merkez noktasında palet normaline paralel hale gel.
            yaw_err = wrap_angle(self._realign_goal_yaw - odom_pose[2])
            if abs(yaw_err) <= self.cfg.align_yaw_tol:
                self._last_valid_perception_sec = now_sec
                self._transition(
                    MissionState.ALIGN_AND_DOCK,
                    MissionSubState.APPROACH,
                    now_sec,
                    'Eksene oturan yeniden hizalama geri çıkışı tamamlandı',
                )
                return self._build_output(publish_cmd_vel=True, linear_x=0.0, angular_z=0.0)

            wz = clamp(
                self.cfg.kp_yaw * yaw_err,
                -self.cfg.max_dock_omega,
                self.cfg.max_dock_omega,
            )
            return self._build_output(publish_cmd_vel=True, linear_x=0.0, angular_z=wz)

        # BLIND_INSERT: kamera palete çok yaklaştığında etiket kadrajdan çıkabileceği için odometri ile.
        if odom_pose is None:
            return self._fail(now_sec, 'BLIND_INSERT için odometri verisi yok')
        if (now_sec - self._sub_enter_sec) > self.cfg.drive_timeout_sec:
            return self._fail(now_sec, 'BLIND_INSERT zaman aşımı')
        progress = signed_forward_distance(
            self._drive_start_x, self._drive_start_y, self._hold_yaw,
            odom_pose[0], odom_pose[1],
        )
        if progress >= self._target_drive_dist:
            self._transition(
                MissionState.LIFT_AND_BACKOUT,
                MissionSubState.LIFTING,
                now_sec,
                'Çatallar palet ceplerine girdi, yük kaldırılıyor',
            )
            return self._build_output(
                publish_cmd_vel=True,
                linear_x=0.0,
                angular_z=0.0,
                fork_cmd=self.cfg.fork_carry,
            )
        wz = self.compute_heading_hold_omega(self._hold_yaw, odom_pose[2])
        return self._build_output(
            publish_cmd_vel=True, linear_x=self.cfg.insert_vel_x, angular_z=wz
        )

    def _step_lift_and_backout(
        self,
        now_sec: float,
        odom_pose: Optional[Tuple[float, float, float]],
        fork_pos: Optional[float],
    ) -> MissionOutput:
        if self.sub_state == MissionSubState.LIFTING:
            if (now_sec - self._sub_enter_sec) > self.cfg.fork_timeout_sec:
                return self._fail(now_sec, 'LIFT_AND_BACKOUT çatal kaldırma zaman aşımı')
            if fork_pos is not None and fork_pos >= self.cfg.fork_carry - self.cfg.fork_tolerance:
                self._transition(
                    MissionState.LIFT_AND_BACKOUT,
                    MissionSubState.SETTLING,
                    now_sec,
                    'Çatal taşıma yüksekliğinde, yük oturması bekleniyor',
                )
            return self._build_output(
                publish_cmd_vel=True,
                linear_x=0.0,
                angular_z=0.0,
                fork_cmd=self.cfg.fork_carry,
            )

        if self.sub_state == MissionSubState.SETTLING:
            if (now_sec - self._sub_enter_sec) >= self.cfg.fork_settle_sec:
                if odom_pose is None:
                    return self._fail(now_sec, 'Geri çıkış için odometri verisi yok')
                self._snapshot_drive_origin(odom_pose)
                self._target_drive_dist = self.cfg.backout_dist
                self._transition(
                    MissionState.LIFT_AND_BACKOUT,
                    MissionSubState.BACKING_OUT,
                    now_sec,
                    'Yüklü düz geri çıkış başlıyor',
                )
                return self._build_output(
                    publish_cmd_vel=True,
                    linear_x=-self.cfg.backout_vel_x,
                    angular_z=0.0,
                )
            return self._build_output(
                publish_cmd_vel=True,
                linear_x=0.0,
                angular_z=0.0,
                fork_cmd=self.cfg.fork_carry,
            )

        # BACKING_OUT
        if odom_pose is None:
            return self._fail(now_sec, 'BACKING_OUT için odometri verisi yok')
        if (now_sec - self._sub_enter_sec) > self.cfg.drive_timeout_sec:
            return self._fail(now_sec, 'BACKING_OUT zaman aşımı')
        progress = -signed_forward_distance(
            self._drive_start_x, self._drive_start_y, self._hold_yaw,
            odom_pose[0], odom_pose[1],
        )
        if progress >= self._target_drive_dist:
            self._pending_stop_pulse = True
            self._nav_active = True
            self._pending_nav_result = None
            self._transition(
                MissionState.TRANSPORT,
                MissionSubState.NAVIGATING,
                now_sec,
                'Geri çıkış tamamlandı, B bırakma bölgesine taşınıyor',
            )
            return self._build_output(
                publish_cmd_vel=False,
                nav_goal=self.cfg.drop_pose,
            )
        wz = self.compute_heading_hold_omega(self._hold_yaw, odom_pose[2])
        return self._build_output(
            publish_cmd_vel=True, linear_x=-self.cfg.backout_vel_x, angular_z=wz
        )

    def _step_transport(self, now_sec: float) -> MissionOutput:
        # TRANSPORT: /cmd_vel/docking kesinlikle yayınlanmaz -> twist_mux /cmd_vel/nav'ı geçirir.
        if self._pending_nav_result is not None:
            ok, msg = self._pending_nav_result
            self._pending_nav_result = None
            self._nav_active = False
            if not ok:
                return self._fail(now_sec, f'TRANSPORT başarısız: {msg}')
            self._transition(
                MissionState.PLACE_AND_RETRACT,
                MissionSubState.LOWERING,
                now_sec,
                'Bırakma noktasına varıldı, palet indiriliyor',
            )
            return self._build_output(
                publish_cmd_vel=True,
                linear_x=0.0,
                angular_z=0.0,
                fork_cmd=self.cfg.fork_down,
            )

        if (now_sec - self._sub_enter_sec) > self.cfg.nav_timeout_sec:
            return self._fail(now_sec, 'TRANSPORT Nav2 zaman aşımı')
        return self._build_output(publish_cmd_vel=False)

    def _step_place_and_retract(
        self,
        now_sec: float,
        odom_pose: Optional[Tuple[float, float, float]],
        fork_pos: Optional[float],
    ) -> MissionOutput:
        if self.sub_state == MissionSubState.LOWERING:
            if (now_sec - self._sub_enter_sec) > self.cfg.fork_timeout_sec:
                return self._fail(now_sec, 'PLACE_AND_RETRACT çatal indirme zaman aşımı')
            if fork_pos is not None and fork_pos <= self.cfg.fork_down + self.cfg.fork_tolerance:
                self._transition(
                    MissionState.PLACE_AND_RETRACT,
                    MissionSubState.SETTLING,
                    now_sec,
                    'Palet B pedine indi, oturması bekleniyor',
                )
            return self._build_output(
                publish_cmd_vel=True,
                linear_x=0.0,
                angular_z=0.0,
                fork_cmd=self.cfg.fork_down,
            )

        if self.sub_state == MissionSubState.SETTLING:
            if (now_sec - self._sub_enter_sec) >= self.cfg.fork_settle_sec:
                if odom_pose is None:
                    return self._fail(now_sec, 'Geri çekilme için odometri verisi yok')
                self._snapshot_drive_origin(odom_pose)
                self._target_drive_dist = self.cfg.retract_dist
                self._transition(
                    MissionState.PLACE_AND_RETRACT,
                    MissionSubState.RETRACTING,
                    now_sec,
                    'Palet bırakıldı, düz geri çekilme başlıyor',
                )
                return self._build_output(
                    publish_cmd_vel=True,
                    linear_x=-self.cfg.backout_vel_x,
                    angular_z=0.0,
                )
            return self._build_output(
                publish_cmd_vel=True,
                linear_x=0.0,
                angular_z=0.0,
                fork_cmd=self.cfg.fork_down,
            )

        # RETRACTING
        if odom_pose is None:
            return self._fail(now_sec, 'RETRACTING için odometri verisi yok')
        if (now_sec - self._sub_enter_sec) > self.cfg.drive_timeout_sec:
            return self._fail(now_sec, 'RETRACTING zaman aşımı')
        progress = -signed_forward_distance(
            self._drive_start_x, self._drive_start_y, self._hold_yaw,
            odom_pose[0], odom_pose[1],
        )
        if progress >= self._target_drive_dist:
            self._pending_stop_pulse = True
            self._transition(
                MissionState.DONE,
                MissionSubState.NONE,
                now_sec,
                'A→B palet görevi başarıyla tamamlandı',
            )
            return self._build_output(publish_cmd_vel=False)
        wz = self.compute_heading_hold_omega(self._hold_yaw, odom_pose[2])
        return self._build_output(
            publish_cmd_vel=True, linear_x=-self.cfg.backout_vel_x, angular_z=wz
        )
