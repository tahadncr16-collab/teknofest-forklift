#!/usr/bin/env python3
# Amaç: 5 adımlı deterministik A→B palet görev orkestrasyonu ve iki aşamalı PID visual docking ROS 2 düğümü.
# Sahibi: mission-engineer
# Kontrat: docs/INTERFACES.md §1, §2, §4 (/cmd_vel/docking, /fork_controller/commands, /perception/*, /mission/*);
#          docs/DECISIONS.md D-005, D-009, D-010, D-013; docs/PHASE2_PLAN.md

from typing import Optional, Tuple

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, Float64MultiArray, String
from std_srvs.srv import Trigger

from robot_mission.docking_controller import (
    ForkliftMissionStateMachine,
    MissionConfig,
    MissionInputs,
    MissionState,
    MissionSubState,
    quaternion_to_rpy,
    quaternion_to_yaw,
    yaw_to_quaternion,
)


def _stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class ForkliftMissionNode(Node):
    """Nav2, robot_perception ve fork_controller'ı deterministik olarak orkestre eden düğüm."""

    def __init__(self) -> None:
        super().__init__('forklift_mission_node')
        self._declare_parameters()
        self._load_parameters()

        self.sm = ForkliftMissionStateMachine(self.cfg)
        self._last_sub_state: MissionSubState = MissionSubState.NONE

        # Sensör ve durum önbellekleri.
        self._odom_pose: Optional[Tuple[float, float, float]] = None
        self._fork_pos: Optional[float] = None
        self._pallet_pose: Optional[Tuple[float, float, float]] = None
        self._pallet_stamp_sec: Optional[float] = None
        self._pallet_detected: bool = False
        self._imu_rpy: Optional[Tuple[float, float, float]] = None
        self._amcl_pose_received: bool = False
        self._e_stop_active: bool = False
        # bt_navigator configure sonrası inactive halde action server açtığından ACTIVE doğrulaması tutulur.
        self._bt_navigator_active: bool = False
        self._bt_state_future = None
        self._last_bt_state_query_sec: Optional[float] = None

        # Çatal komutunu kontrolcüye tekrarlı (2 Hz) göndermek için son gönderim zamanı.
        self._last_fork_cmd_sec: Optional[float] = None
        self._last_fork_cmd_val: Optional[float] = None

        # Aktif Nav2 hedef yönetimi.
        self._nav_goal_handle = None
        self._nav_send_future = None
        self._nav_result_future = None
        self._nav_goal_seq: int = 0
        self._pending_nav_goal: Optional[Tuple[float, float, float]] = None
        self._auto_start_done: bool = False

        # QoS: sensor/IMU akışlarında kayıpsız yerine güncel veri önceliklidir;
        # komut ve görev durumu topic'lerinde RELIABLE kullanılır.
        reliable_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        # Nav2 AMCL /amcl_pose topic'ini TRANSIENT_LOCAL yayınlar; düğüm AMCL'den
        # sonra açılsa bile son kilitlenmiş pozu kaçırmamak için aynı QoS kullanılır.
        amcl_pose_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # Yayıncılar (docs/INTERFACES.md §4).
        self._dock_cmd_pub = self.create_publisher(
            TwistStamped, self._dock_cmd_vel_topic, reliable_qos
        )
        self._fork_cmd_pub = self.create_publisher(
            Float64MultiArray, self._fork_cmd_topic, reliable_qos
        )
        self._state_pub = self.create_publisher(
            String, self._mission_state_topic, reliable_qos
        )

        # Abonelikler (docs/INTERFACES.md §4).
        self.create_subscription(
            PoseStamped, self._pallet_pose_topic, self._on_pallet_pose, reliable_qos
        )
        self.create_subscription(
            Bool, self._pallet_detected_topic, self._on_pallet_detected, reliable_qos
        )
        self.create_subscription(
            Odometry, self._odom_topic, self._on_odom, reliable_qos
        )
        self.create_subscription(
            JointState, self._joint_states_topic, self._on_joint_states, reliable_qos
        )
        self.create_subscription(
            Imu, self._imu_topic, self._on_imu, sensor_qos
        )
        self.create_subscription(
            PoseWithCovarianceStamped, self._amcl_pose_topic, self._on_amcl_pose, amcl_pose_qos
        )
        self.create_subscription(
            Bool, self._e_stop_topic, self._on_e_stop, reliable_qos
        )

        # Servisler ve Nav2 Action istemcisi.
        self._start_srv = self.create_service(
            Trigger, self._start_service_name, self._on_start_service
        )
        self._cancel_srv = self.create_service(
            Trigger, self._cancel_service_name, self._on_cancel_service
        )
        self._bt_state_client = self.create_client(
            GetState, self._bt_navigator_state_service
        )
        self._nav_client = ActionClient(self, NavigateToPose, self._nav_action_name)

        # Kontrol (20 Hz) ve durum yayın (2 Hz) zamanlayıcıları.
        self._control_timer = self.create_timer(
            1.0 / max(self._control_rate_hz, 1.0), self._on_control_timer
        )
        self._state_timer = self.create_timer(
            1.0 / max(self._state_publish_rate_hz, 0.2), self._publish_state
        )

        self._publish_state()
        self.get_logger().info(
            f'forklift_mission_node hazır | durum={self.sm.state.value} '
            f'auto_start={self._auto_start} require_amcl={self._require_amcl_for_auto_start} '
            f'predock={self.cfg.predock_pose} drop={self.cfg.drop_pose}'
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter('auto_start', False)
        self.declare_parameter('require_amcl_for_auto_start', True)
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('state_publish_rate_hz', 2.0)

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_frame', 'base_footprint')

        self.declare_parameter('pallet_pose_topic', '/perception/pallet_pose')
        self.declare_parameter('pallet_detected_topic', '/perception/pallet_detected')
        self.declare_parameter('odom_topic', '/odometry/filtered')
        self.declare_parameter('amcl_pose_topic', '/amcl_pose')
        self.declare_parameter('joint_states_topic', '/joint_states')
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('e_stop_topic', '/e_stop')
        self.declare_parameter('dock_cmd_vel_topic', '/cmd_vel/docking')
        self.declare_parameter('fork_cmd_topic', '/fork_controller/commands')
        self.declare_parameter('mission_state_topic', '/mission/state')
        self.declare_parameter('start_service_name', '/mission/start_pick_place')
        self.declare_parameter('cancel_service_name', '/mission/cancel')
        self.declare_parameter('nav_action_name', '/navigate_to_pose')
        self.declare_parameter('bt_navigator_state_service', '/bt_navigator/get_state')
        self.declare_parameter('fork_joint_name', 'fork_carriage_joint')

        self.declare_parameter('predock_pose', [3.40, 0.00, 0.00])
        self.declare_parameter('drop_pose', [0.50, 1.65, 1.5708])

        self.declare_parameter('fork_down', 0.005)
        self.declare_parameter('fork_carry', 0.100)
        self.declare_parameter('fork_tolerance', 0.008)
        self.declare_parameter('fork_settle_sec', 0.5)

        self.declare_parameter('standoff_dist', 0.78)
        self.declare_parameter('target_insert_pallet_x', 0.37)
        self.declare_parameter('min_insert_dist', 0.25)
        self.declare_parameter('max_insert_dist', 0.55)

        self.declare_parameter('align_y_tol', 0.025)
        self.declare_parameter('align_yaw_tol', 0.035)

        self.declare_parameter('kp_y', 1.6)
        self.declare_parameter('kp_yaw', 1.4)
        self.declare_parameter('kp_heading_hold', 1.5)

        self.declare_parameter('approach_vel_x', 0.12)
        self.declare_parameter('insert_vel_x', 0.10)
        self.declare_parameter('backout_vel_x', 0.15)
        self.declare_parameter('max_dock_omega', 0.40)
        self.declare_parameter('max_hold_omega', 0.25)

        self.declare_parameter('backout_dist', 0.65)
        self.declare_parameter('retract_dist', 0.65)
        self.declare_parameter('realign_backup_dist', 0.50)

        self.declare_parameter('perception_timeout_sec', 1.5)
        self.declare_parameter('max_realign_attempts', 2)
        self.declare_parameter('fork_timeout_sec', 8.0)
        self.declare_parameter('nav_timeout_sec', 90.0)
        self.declare_parameter('drive_timeout_sec', 15.0)
        self.declare_parameter('max_tilt_rad', 0.15)

    def _load_parameters(self) -> None:
        self._auto_start = bool(self.get_parameter('auto_start').value)
        self._require_amcl_for_auto_start = bool(
            self.get_parameter('require_amcl_for_auto_start').value
        )
        self._control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        self._state_publish_rate_hz = float(self.get_parameter('state_publish_rate_hz').value)

        self._map_frame = str(self.get_parameter('map_frame').value)
        self._robot_frame = str(self.get_parameter('robot_frame').value)

        self._pallet_pose_topic = str(self.get_parameter('pallet_pose_topic').value)
        self._pallet_detected_topic = str(self.get_parameter('pallet_detected_topic').value)
        self._odom_topic = str(self.get_parameter('odom_topic').value)
        self._amcl_pose_topic = str(self.get_parameter('amcl_pose_topic').value)
        self._joint_states_topic = str(self.get_parameter('joint_states_topic').value)
        self._imu_topic = str(self.get_parameter('imu_topic').value)
        self._e_stop_topic = str(self.get_parameter('e_stop_topic').value)
        self._dock_cmd_vel_topic = str(self.get_parameter('dock_cmd_vel_topic').value)
        self._fork_cmd_topic = str(self.get_parameter('fork_cmd_topic').value)
        self._mission_state_topic = str(self.get_parameter('mission_state_topic').value)
        self._start_service_name = str(self.get_parameter('start_service_name').value)
        self._cancel_service_name = str(self.get_parameter('cancel_service_name').value)
        self._nav_action_name = str(self.get_parameter('nav_action_name').value)
        self._bt_navigator_state_service = str(
            self.get_parameter('bt_navigator_state_service').value
        )
        self._fork_joint_name = str(self.get_parameter('fork_joint_name').value)

        predock = [float(v) for v in self.get_parameter('predock_pose').value]
        drop = [float(v) for v in self.get_parameter('drop_pose').value]
        if len(predock) != 3 or len(drop) != 3:
            raise ValueError('predock_pose ve drop_pose tam 3 elemanlı [x, y, yaw] olmalıdır.')

        self.cfg = MissionConfig(
            predock_pose=(predock[0], predock[1], predock[2]),
            drop_pose=(drop[0], drop[1], drop[2]),
            fork_down=float(self.get_parameter('fork_down').value),
            fork_carry=float(self.get_parameter('fork_carry').value),
            fork_tolerance=float(self.get_parameter('fork_tolerance').value),
            fork_settle_sec=float(self.get_parameter('fork_settle_sec').value),
            standoff_dist=float(self.get_parameter('standoff_dist').value),
            target_insert_pallet_x=float(self.get_parameter('target_insert_pallet_x').value),
            min_insert_dist=float(self.get_parameter('min_insert_dist').value),
            max_insert_dist=float(self.get_parameter('max_insert_dist').value),
            align_y_tol=float(self.get_parameter('align_y_tol').value),
            align_yaw_tol=float(self.get_parameter('align_yaw_tol').value),
            kp_y=float(self.get_parameter('kp_y').value),
            kp_yaw=float(self.get_parameter('kp_yaw').value),
            kp_heading_hold=float(self.get_parameter('kp_heading_hold').value),
            approach_vel_x=float(self.get_parameter('approach_vel_x').value),
            insert_vel_x=float(self.get_parameter('insert_vel_x').value),
            backout_vel_x=float(self.get_parameter('backout_vel_x').value),
            max_dock_omega=float(self.get_parameter('max_dock_omega').value),
            max_hold_omega=float(self.get_parameter('max_hold_omega').value),
            backout_dist=float(self.get_parameter('backout_dist').value),
            retract_dist=float(self.get_parameter('retract_dist').value),
            realign_backup_dist=float(self.get_parameter('realign_backup_dist').value),
            perception_timeout_sec=float(self.get_parameter('perception_timeout_sec').value),
            max_realign_attempts=int(self.get_parameter('max_realign_attempts').value),
            fork_timeout_sec=float(self.get_parameter('fork_timeout_sec').value),
            nav_timeout_sec=float(self.get_parameter('nav_timeout_sec').value),
            drive_timeout_sec=float(self.get_parameter('drive_timeout_sec').value),
            max_tilt_rad=float(self.get_parameter('max_tilt_rad').value),
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_pallet_pose(self, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        self._pallet_pose = (float(msg.pose.position.x), float(msg.pose.position.y), yaw)
        stamp_sec = _stamp_to_sec(msg.header.stamp)
        # Bazı test yayıncıları boş header.stamp bırakabildiğinden düğüm saati yedeği kullanılır.
        self._pallet_stamp_sec = stamp_sec if stamp_sec > 0.0 else self._now_sec()

    def _on_pallet_detected(self, msg: Bool) -> None:
        self._pallet_detected = bool(msg.data)

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        self._odom_pose = (float(p.x), float(p.y), yaw)

    def _on_joint_states(self, msg: JointState) -> None:
        # Eklem sırası sabit kabul edilmez; ad ile arama yapılır.
        try:
            idx = msg.name.index(self._fork_joint_name)
        except ValueError:
            return
        if idx < len(msg.position):
            self._fork_pos = float(msg.position[idx])

    def _on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        rpy = quaternion_to_rpy(q.x, q.y, q.z, q.w)
        if rpy is not None:
            self._imu_rpy = rpy

    def _on_amcl_pose(self, _msg: PoseWithCovarianceStamped) -> None:
        if not self._amcl_pose_received:
            self._amcl_pose_received = True
            self.get_logger().info('AMCL pozu alındı: konumlandırma hazır.')

    def _on_e_stop(self, msg: Bool) -> None:
        active = bool(msg.data)
        if active != self._e_stop_active:
            self._e_stop_active = active
            if active:
                self.get_logger().warn('E-stop aktif: görev zamanlayıcıları donduruluyor.')
            else:
                self.get_logger().info('E-stop kaldırıldı: görev kaldığı yerden devam ediyor.')

    def _on_start_service(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        now_sec = self._now_sec()
        ok, msg = self.sm.start(now_sec)
        response.success = ok
        response.message = msg
        if ok:
            self._last_fork_cmd_sec = None
            self._last_fork_cmd_val = None
            self._pending_nav_goal = None
            self._publish_state()
            self.get_logger().info(f'Servis çağrısı: {msg}')
        else:
            self.get_logger().warn(f'Servis çağrısı reddedildi: {msg}')
        return response

    def _on_cancel_service(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        now_sec = self._now_sec()
        self._cancel_active_nav()
        # Aktif docking hızını kesmek için tek bir sıfır hız durdurma darbesi basılır.
        self._publish_dock_cmd(0.0, 0.0)
        ok, msg = self.sm.cancel(now_sec)
        self._last_sub_state = self.sm.sub_state
        self._last_fork_cmd_sec = None
        self._last_fork_cmd_val = None
        self._publish_state()
        response.success = ok
        response.message = msg
        self.get_logger().info(f'İptal servisi: {msg}')
        return response

    def _publish_state(self) -> None:
        msg = String()
        msg.data = self.sm.state.value
        self._state_pub.publish(msg)

    def _publish_dock_cmd(self, linear_x: float, angular_z: float) -> None:
        msg = TwistStamped()
        # Jazzy twist_mux / diff_drive_controller taze sim-time damgalı TwistStamped gerektirir.
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._robot_frame
        msg.twist.linear.x = float(linear_x)
        msg.twist.angular.z = float(angular_z)
        self._dock_cmd_pub.publish(msg)

    def _publish_fork_cmd(self, target_z: float, now_sec: float) -> None:
        if (
            self._last_fork_cmd_val is not None
            and abs(self._last_fork_cmd_val - target_z) < 1e-6
            and self._last_fork_cmd_sec is not None
            and (now_sec - self._last_fork_cmd_sec) < 0.5
        ):
            return
        msg = Float64MultiArray()
        msg.data = [float(target_z)]
        self._fork_cmd_pub.publish(msg)
        self._last_fork_cmd_val = float(target_z)
        self._last_fork_cmd_sec = now_sec

    def _try_send_pending_nav_goal(self) -> None:
        if self._pending_nav_goal is None:
            return
        if not self._nav_client.server_is_ready():
            return

        x, y, yaw = self._pending_nav_goal
        self._pending_nav_goal = None
        qx, qy, qz, qw = yaw_to_quaternion(yaw)

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self._map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self._nav_goal_seq += 1
        seq = self._nav_goal_seq
        self.get_logger().info(
            f'Nav2 hedefi gönderildi (#{seq}): ({x:.2f}, {y:.2f}, yaw={yaw:.2f})'
        )
        send_future = self._nav_client.send_goal_async(goal)
        self._nav_send_future = send_future
        send_future.add_done_callback(
            lambda fut, goal_seq=seq: self._on_nav_goal_response(fut, goal_seq)
        )

    def _on_nav_goal_response(self, future, goal_seq: int) -> None:
        if goal_seq != self._nav_goal_seq:
            return
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.sm.notify_nav_failed(self._now_sec(), f'Nav2 hedef gönderim hatası: {exc}')
            return

        if not goal_handle.accepted:
            self.sm.notify_nav_failed(self._now_sec(), 'Nav2 hedefi reddetti')
            return

        self._nav_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        self._nav_result_future = result_future
        result_future.add_done_callback(
            lambda fut, seq=goal_seq: self._on_nav_result(fut, seq)
        )

    def _on_nav_result(self, future, goal_seq: int) -> None:
        if goal_seq != self._nav_goal_seq:
            return
        self._nav_goal_handle = None
        try:
            result = future.result()
            status = result.status
        except Exception as exc:
            self.sm.notify_nav_failed(self._now_sec(), f'Nav2 sonuç hatası: {exc}')
            return

        now_sec = self._now_sec()
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.sm.notify_nav_succeeded(now_sec)
        else:
            self.sm.notify_nav_failed(now_sec, f'Nav2 durum kodu: {status}')

    def _cancel_active_nav(self) -> None:
        self._pending_nav_goal = None
        self._nav_goal_seq += 1
        if self._nav_goal_handle is not None:
            try:
                self._nav_goal_handle.cancel_goal_async()
            except Exception as exc:
                self.get_logger().warn(f'Nav2 iptal hatası: {exc}')
            self._nav_goal_handle = None

    def _poll_bt_navigator_active(self, now_sec: float) -> None:
        if self._bt_navigator_active or self._bt_state_future is not None:
            return
        if (
            self._last_bt_state_query_sec is not None
            and 0.0 <= (now_sec - self._last_bt_state_query_sec) < 0.5
        ):
            return
        if not self._bt_state_client.service_is_ready():
            return
        self._last_bt_state_query_sec = now_sec
        future = self._bt_state_client.call_async(GetState.Request())
        self._bt_state_future = future
        future.add_done_callback(self._on_bt_state_response)

    def _on_bt_state_response(self, future) -> None:
        self._bt_state_future = None
        try:
            res = future.result()
        except Exception as exc:
            self.get_logger().warn(f'bt_navigator durum sorgu hatası: {exc}')
            return
        if res is not None and res.current_state.id == State.PRIMARY_STATE_ACTIVE:
            self._bt_navigator_active = True
            self.get_logger().info('bt_navigator ACTIVE durumuna geçti: Nav2 hedef kabulüne hazır.')

    def _on_control_timer(self) -> None:
        now_sec = self._now_sec()
        if now_sec <= 0.0:
            # Simülasyon saati henüz /clock üzerinden başlamamışken zamanlayıcıyı beklet.
            return

        if self._auto_start and not self._auto_start_done:
            if not self._bt_navigator_active:
                self._poll_bt_navigator_active(now_sec)
            # Açılış yarış durumunu önlemek için odometri, çatal durumu, Nav2 sunucusu,
            # bt_navigator ACTIVE lifecycle durumu ve (isteniyorsa) AMCL ilk pozu gelmeden görev başlatılmaz.
            amcl_ready = (not self._require_amcl_for_auto_start) or self._amcl_pose_received
            if (
                self._odom_pose is not None
                and self._fork_pos is not None
                and self._nav_client.server_is_ready()
                and self._bt_navigator_active
                and amcl_ready
            ):
                ok, msg = self.sm.start(now_sec)
                self._auto_start_done = True
                if ok:
                    self._publish_state()
                    self.get_logger().info(f'auto_start tetiklendi: {msg}')

        inputs = MissionInputs(
            now_sec=now_sec,
            odom_pose=self._odom_pose,
            fork_pos=self._fork_pos,
            pallet_pose=self._pallet_pose,
            pallet_detected=self._pallet_detected,
            pallet_stamp_sec=self._pallet_stamp_sec,
            imu_rpy=self._imu_rpy,
            e_stop_active=self._e_stop_active,
        )
        out = self.sm.step(inputs)

        if out.cancel_nav:
            self._cancel_active_nav()

        if out.fork_cmd is not None:
            self._publish_fork_cmd(out.fork_cmd, now_sec)

        if out.nav_goal is not None:
            self._pending_nav_goal = out.nav_goal

        self._try_send_pending_nav_goal()

        # /cmd_vel/docking yalnızca docking fazlarında yayınlanır; NAV_TO_PREDOCK ve
        # TRANSPORT sırasında susarak twist_mux öncelik 10 olan /cmd_vel/nav'ı serbest bırakır.
        if out.send_stop_pulse:
            self._publish_dock_cmd(0.0, 0.0)
        elif out.publish_cmd_vel:
            self._publish_dock_cmd(out.linear_x, out.angular_z)

        if out.state_changed or out.sub_state != self._last_sub_state:
            self._last_sub_state = out.sub_state
            if out.state_changed:
                self._publish_state()
            status_msg = (
                f'Durum: {out.state.value} / {out.sub_state.value}'
                + (f' | {out.reason}' if out.reason else '')
            )
            # Jazzy rclpy aynı çağrı satırında logger severity değişiminde ValueError fırlatır.
            if out.state == MissionState.FAILED:
                self.get_logger().error(status_msg)
            else:
                self.get_logger().info(status_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ForkliftMissionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
