"""spine_align: puts the tool on a planned screw axis and holds it still.

Wiring only: the maths is spine_align.geometry, the rules spine_align.phases.

- Action /spine_align/align (AlignToTrajectory): checks the preconditions, freezes the DRB
  pose (mean of fresh camera -> DRB frames, composed with the base <- camera lock), computes
  the approach and final waypoints on the axis, rolls the tool about the axis if a joint would
  otherwise come too close to its limit (spine_align.reach), and succeeds once holding.
- Services ~/retract and ~/stop (std_srvs/Trigger). Cancelling the goal is a stop.
- While moving or holding it streams a ramped target pose to the MPC at control_rate_hz and
  raises /tracking_active_flag, which lets dashboard_server pass the MPC's twist to Servo.
- Publishes ~/status (AlignStatus) at 10 Hz and on change, and ~/plan_marker in the DRB frame.
- Follows the camera lock check (/camera_lock/status): Align needs it 'ok'; while streaming,
  'stale' or 'locking' stops the arm where it is; 'unverified' or a silent check only warns.
"""
from __future__ import annotations

import math
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, TwistStamped
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Int8, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from spine_interfaces.action import AlignToTrajectory
from spine_interfaces.msg import AlignStatus, BridgeStatus, CameraLockStatus

from . import geometry as geo
from . import phases as ph
from . import reach
from . import servo_status

SERVO_ALIVE_S = 0.5
DRB_AVERAGE_WAIT_S = 0.5
JOINTS_MAX_AGE_S = 0.5


def _pose_from_tf(tf) -> geo.Pose:
    t, q = tf.transform.translation, tf.transform.rotation
    return geo.Pose(np.array([t.x, t.y, t.z]), geo.matrix_from_quat(np.array([q.w, q.x, q.y, q.z])))


class AlignNode(Node):
    def __init__(self):
        super().__init__('spine_align')
        p = self.declare_parameter
        self.base_frame = p('base_frame', 'elfin_base_link').value
        self.camera_frame = p('camera_frame', 'aimooe_camera_link').value
        self.tool_frame = p('tool_frame', 'pen_tip_link').value
        self.tool_axis = p('tool_axis', '-z').value
        geo.axis_vector(self.tool_axis)  # fail fast on a bad axis
        self.standoff_m = p('standoff_m', 0.10).value
        self.approach_extra_m = p('approach_extra_m', 0.10).value
        self.max_start_distance_m = p('max_start_distance_m', 0.30).value
        self.approach_speed_mps = p('approach_speed_mps', 0.03).value
        self.approach_rot_speed_dps = p('approach_rot_speed_dps', 10.0).value
        self.insert_speed_mps = p('insert_speed_mps', 0.01).value
        self.waypoint_tol_mm = p('waypoint_tol_mm', 2.0).value
        self.waypoint_tol_deg = p('waypoint_tol_deg', 2.0).value
        self.final_tol_mm = p('final_tol_mm', 1.0).value
        self.final_tol_deg = p('final_tol_deg', 1.0).value
        self.joint_clearance_rad = p('joint_clearance_rad', 0.15).value
        self.max_roll_deg = p('max_roll_deg', 60.0).value
        self.settle_cycles = p('settle_cycles', 20).value
        self.settle_timeout_s = p('settle_timeout_s', 10.0).value
        self.drb_max_age_s = p('drb_max_age_s', 0.15).value
        self.drb_average_frames = p('drb_average_frames', 10).value
        self.drb_moved_warn_mm = p('drb_moved_warn_mm', 2.0).value
        self.control_rate_hz = p('control_rate_hz', 100.0).value
        self.require_bridge_gate = p('require_bridge_gate', True).value
        self.require_lock_check = p('require_lock_check', True).value
        lock_check_topic = p('lock_check_topic', '/camera_lock/status').value
        target_topic = p('target_pose_topic', '/align/target_pose').value

        self.lock = threading.RLock()
        self.machine = ph.AlignMachine()
        self.settle = ph.SettleCounter(self.settle_cycles)
        self.plan = None          # dict: drb_frame, entry, direction, length, T_base_drb, approach, final
        self.segment = None       # dict: start, goal, duration, t0, final (bool)
        self.last_ref = None      # last published reference pose
        self.errors = (math.nan, math.nan)
        self.plan_moved = math.nan
        self.warning = ''
        self.servo_code, self.servo_t = -1, -math.inf
        self.robot_enabled = False
        self.robot_faulted = False
        self.bridge_armed, self.bridge_t = False, -math.inf
        self.lock_check_msg, self.lock_check_t = None, -math.inf
        self.arm = None           # reach.Arm, once /robot_description has arrived
        self.joints, self.joints_t = {}, -math.inf

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.target_pub = self.create_publisher(PoseStamped, target_topic, 10)
        self.twist_pub = self.create_publisher(TwistStamped, '/tracking/delta_twist_cmds', 10)
        self.flag_pub = self.create_publisher(Bool, '/tracking_active_flag', 10)
        self.status_pub = self.create_publisher(AlignStatus, '~/status', 10)
        self.marker_pub = self.create_publisher(Marker, '~/plan_marker', 10)

        self.create_subscription(Int8, '/servo_node/status', self._on_servo, 10)
        self.create_subscription(Bool, '/enable_state', self._on_enable, 10)
        self.create_subscription(Bool, '/fault_state', self._on_fault, 10)
        self.create_subscription(BridgeStatus, '/slicer_bridge/status', self._on_bridge, 10)
        self.create_subscription(CameraLockStatus, lock_check_topic, self._on_lock_check, 10)

        self.create_subscription(JointState, '/joint_states', self._on_joints, 10)
        self.create_subscription(String, '/robot_description', self._on_description,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        services = MutuallyExclusiveCallbackGroup()
        self.create_service(Trigger, '~/retract', self._srv_retract, callback_group=services)
        self.create_service(Trigger, '~/stop', self._srv_stop, callback_group=services)

        self.create_timer(1.0 / self.control_rate_hz, self._control_tick,
                          callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(0.1, self._publish_status, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(1.0, self._publish_marker)

        self.action = ActionServer(
            self, AlignToTrajectory, '~/align', execute_callback=self._execute,
            goal_callback=self._on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        self.get_logger().info(
            f'spine_align ready: {self.base_frame} -> {self.tool_frame} ({self.tool_axis}), '
            f'standoff {self.standoff_m * 1000:.0f} mm')

    # ---------- inputs ----------
    def _now(self) -> float:
        return time.monotonic()

    def _on_servo(self, msg):
        with self.lock:
            self.servo_code, self.servo_t = int(msg.data), self._now()
            before = self.machine.phase
            self.machine.on_servo_status(self.servo_code)
            if before != self.machine.phase:
                self._halt_motion()

    def _on_enable(self, msg):
        self.robot_enabled = bool(msg.data)

    def _on_fault(self, msg):
        self.robot_faulted = bool(msg.data)

    def _on_bridge(self, msg):
        self.bridge_armed, self.bridge_t = bool(msg.armed), self._now()

    def _on_lock_check(self, msg):
        self.lock_check_msg, self.lock_check_t = msg.state, self._now()

    def _on_joints(self, msg):
        self.joints, self.joints_t = dict(zip(msg.name, msg.position)), self._now()

    def _on_description(self, msg):
        try:
            self.arm = reach.Arm.from_urdf(msg.data, self.base_frame, self.tool_frame)
        except (ValueError, ET.ParseError) as e:
            self.arm = None
            self.get_logger().error(f'robot description not usable, Align will refuse: {e}')

    def _lock_check(self) -> str:
        return ph.lock_check_state(self.lock_check_msg, self._now() - self.lock_check_t,
                                   self.require_lock_check)

    def _lookup(self, parent, child):
        return self.tf_buffer.lookup_transform(parent, child, Time())

    def _tool_pose(self) -> geo.Pose:
        return _pose_from_tf(self._lookup(self.base_frame, self.tool_frame))

    def _drb_age(self, drb_frame):
        try:
            tf = self._lookup(self.camera_frame, drb_frame)
        except TransformException:
            return None
        stamp = Time.from_msg(tf.header.stamp)
        if stamp.nanoseconds == 0:
            return None  # a static frame is not a live camera pose
        return (self.get_clock().now() - stamp).nanoseconds / 1e9

    # ---------- action ----------
    def _on_goal(self, goal):
        with self.lock:
            return GoalResponse.REJECT if self.machine.phase in ph.MOVING else GoalResponse.ACCEPT

    def _abort(self, goal_handle, reason):
        goal_handle.abort()
        return AlignToTrajectory.Result(success=False, phase=self.machine.phase, reason=reason)

    def _choose_roll(self, current: geo.Pose, approach: geo.Pose, final: geo.Pose, direction) -> reach.RollChoice:
        """The waypoints with the tool rolled clear of the joint limits, or the problem."""
        arm, joints = self.arm, self.joints
        if arm is None:
            return reach.RollChoice(problem='robot model not received: is the robot driver running?')
        if self._now() - self.joints_t > JOINTS_MAX_AGE_S or not all(n in joints for n in arm.names):
            return reach.RollChoice(problem='joint angles not received: is the robot driver running?')
        return reach.choose_roll(arm, np.array([joints[n] for n in arm.names]), current, approach, final,
                                 direction, self.joint_clearance_rad, self.max_roll_deg)

    def _preconditions(self, goal, current: geo.Pose, approach: geo.Pose | None, lock_present, drb_age,
                       reach_problem=''):
        gate_ok = (not self.require_bridge_gate) or (
            self.bridge_armed and self._now() - self.bridge_t <= ph.BRIDGE_STALE_S)
        distance = math.inf if approach is None else float(np.linalg.norm(approach.p - current.p))
        return ph.Preconditions(
            robot_enabled=self.robot_enabled, robot_faulted=self.robot_faulted,
            servo_alive=self._now() - self.servo_t <= SERVO_ALIVE_S, lock_present=lock_present,
            lock_check=self._lock_check(),
            drb_age_s=drb_age, start_distance_m=distance, mode=goal.mode, gate_ok=gate_ok,
            reach_problem=reach_problem)

    def _frozen_drb(self, drb_frame):
        """Mean of drb_average_frames fresh camera -> DRB poses, composed with the lock."""
        frames, seen = [], set()
        deadline = self._now() + DRB_AVERAGE_WAIT_S
        while len(frames) < self.drb_average_frames and self._now() < deadline:
            age = self._drb_age(drb_frame)
            if age is not None and age <= self.drb_max_age_s:
                tf = self._lookup(self.camera_frame, drb_frame)
                key = (tf.header.stamp.sec, tf.header.stamp.nanosec)
                if key not in seen:
                    seen.add(key)
                    frames.append(_pose_from_tf(tf))
            time.sleep(0.002)
        if len(frames) < self.drb_average_frames:
            return None
        lock = _pose_from_tf(self._lookup(self.base_frame, self.camera_frame))
        return geo.compose(lock, geo.average_poses(frames))

    def _execute(self, goal_handle):
        goal = goal_handle.request
        entry = np.array([goal.entry.x, goal.entry.y, goal.entry.z])
        direction = np.array([goal.direction.x, goal.direction.y, goal.direction.z])
        try:
            current = self._tool_pose()
        except TransformException as e:
            return self._abort(goal_handle, f'tool frame not on TF: {e}')
        lock_present = self.tf_buffer.can_transform(self.base_frame, self.camera_frame, Time())
        drb_age = self._drb_age(goal.drb_frame)

        approach = final = T_base_drb = None
        if lock_present and drb_age is not None and drb_age <= self.drb_max_age_s:
            try:
                T_base_drb = self._frozen_drb(goal.drb_frame)
            except TransformException:
                T_base_drb = None
            if T_base_drb is None:
                drb_age = None
            else:
                try:
                    approach, final = geo.waypoints(T_base_drb, entry, direction, self.standoff_m,
                                                    self.approach_extra_m, self.tool_axis, current.R)
                except ValueError as e:
                    return self._abort(goal_handle, f'bad plan: {e}')

        # Up to about a second of arithmetic: outside the lock, so a running hold keeps streaming.
        choice = reach.RollChoice()
        if approach is not None and np.linalg.norm(approach.p - current.p) <= self.max_start_distance_m:
            choice = self._choose_roll(current, approach, final, T_base_drb.R @ direction)
            if not choice.problem:
                approach, final = choice.approach, choice.final

        with self.lock:
            reason = ph.check(self._preconditions(goal, current, approach, lock_present, drb_age, choice.problem),
                              self.drb_max_age_s, self.max_start_distance_m)
            if reason is None and self.machine.phase in ph.MOVING:
                reason = f'busy: {self.machine.phase}'
            if reason is not None:
                self.get_logger().warn(f'Align refused: {reason}')
                return self._abort(goal_handle, reason)
            self.plan = dict(drb_frame=goal.drb_frame, entry=entry, direction=direction, length=goal.length,
                             T_base_drb=T_base_drb, approach=approach, final=final)
            self.warning = ''
            self.machine.start(goal.segment, bytes(goal_handle.goal_id.uuid).hex())
            self._begin_segment(current, approach, self.approach_speed_mps, final=False)
        roll = f', tool rolled {choice.roll_deg:+.0f}° to clear the joint limits' if choice.roll_deg else ''
        self.get_logger().info(f'Align {goal.segment}: approaching{roll}')
        self._publish_marker()

        while rclpy.ok():
            time.sleep(0.05)
            with self.lock:
                phase = self.machine.phase
                if goal_handle.is_cancel_requested:
                    self._stop('stopped by request')
                    goal_handle.canceled()
                    return AlignToTrajectory.Result(success=False, phase=self.machine.phase,
                                                    reason=self.machine.reason)
                fb = AlignToTrajectory.Feedback(
                    phase=phase, position_error_mm=float(self.errors[0]), angle_error_deg=float(self.errors[1]),
                    plan_moved_mm=float(self.plan_moved), servo_status=servo_status.text(self.servo_code))
                reason = self.machine.reason
            goal_handle.publish_feedback(fb)
            if phase == ph.HOLDING:
                goal_handle.succeed()
                return AlignToTrajectory.Result(success=True, phase=phase, reason='')
            if phase in (ph.STOPPED, ph.ERROR, ph.IDLE, ph.RETRACTING):
                goal_handle.abort()
                return AlignToTrajectory.Result(success=False, phase=phase, reason=reason or phase)
        return self._abort(goal_handle, 'shutting down')

    # ---------- motion ----------
    def _begin_segment(self, start: geo.Pose, goal: geo.Pose, speed_mps: float, final: bool):
        duration = geo.ramp_duration(start, goal, speed_mps, self.approach_rot_speed_dps)
        self.segment = dict(start=start, goal=goal, duration=duration, t0=self._now(), final=final)
        self.settle.reset()

    def _halt_motion(self):
        """Stop streaming, brake once, drop the tracking flag. Called with the lock held."""
        self.segment = None
        stamp = self.get_clock().now().to_msg()
        brake = TwistStamped()
        brake.header.stamp, brake.header.frame_id = stamp, self.base_frame
        self.twist_pub.publish(brake)
        self.flag_pub.publish(Bool(data=False))

    def _stop(self, reason):
        with self.lock:
            self.machine.stop(reason)
            self._halt_motion()
        self.get_logger().warn(f'Align stopped: {reason}')

    def _control_tick(self):
        with self.lock:
            if self.require_bridge_gate and self.machine.streams_target:
                before = self.machine.phase
                self.machine.on_gate(self.bridge_armed, self._now() - self.bridge_t)
                if self.machine.phase != before:
                    self._halt_motion()
                    self.get_logger().warn(f'Align stopped: {self.machine.reason}')
            lock_check = self._lock_check()
            if self.machine.streams_target:
                before = self.machine.phase
                self.machine.on_lock_check(lock_check)
                if self.machine.phase != before:
                    self._halt_motion()
                    self.get_logger().warn(f'Align stopped: {self.machine.reason}')
            patient = self._update_plan_moved()
            self.warning = '; '.join(w for w in (patient, ph.lock_check_warning(lock_check)) if w)
            if not self.machine.streams_target or self.segment is None:
                return
            seg = self.segment
            elapsed = self._now() - seg['t0']
            s = 1.0 if seg['duration'] <= 0 else elapsed / seg['duration']
            ref = geo.interpolate(seg['start'], seg['goal'], s)
            self._publish_target(ref)
            try:
                tool = self._tool_pose()
            except TransformException as e:
                self.machine.fail(f'tool frame lost: {e}')
                self._halt_motion()
                return
            if self.machine.phase == ph.HOLDING:
                self.errors = geo.axis_errors(tool, self.plan['final'], self.tool_axis)
                return
            self.errors = geo.axis_errors(tool, seg['goal'], self.tool_axis)
            if seg['final']:
                tol = (self.final_tol_mm, self.final_tol_deg)
            else:
                tol = (self.waypoint_tol_mm, self.waypoint_tol_deg)
            if self.settle.update(s >= 1.0, *self.errors, *tol):
                self._advance()
            elif elapsed > seg['duration'] + self.settle_timeout_s:
                self.machine.stop(f'did not reach the {self.machine.phase} waypoint '
                                  f'({self.errors[0]:.1f} mm, {self.errors[1]:.1f}°)')
                self._halt_motion()

    def _advance(self):
        """The current segment settled: next phase and segment. Called with the lock held."""
        phase = self.machine.phase
        self.machine.on_settled()
        if phase == ph.APPROACHING:
            self._begin_segment(self.plan['approach'], self.plan['final'], self.insert_speed_mps, final=True)
        elif phase == ph.ALIGNING:
            self.segment = dict(start=self.plan['final'], goal=self.plan['final'], duration=0.0,
                                t0=self._now(), final=True)
        elif phase == ph.RETRACTING:
            self._halt_motion()
        self.get_logger().info(f'Align {self.machine.segment}: {self.machine.phase}')

    def _publish_target(self, ref: geo.Pose):
        self.last_ref = ref
        msg = PoseStamped()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), self.base_frame
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, ref.p)
        w, x, y, z = geo.quat_from_matrix(ref.R)
        msg.pose.orientation.w, msg.pose.orientation.x = float(w), float(x)
        msg.pose.orientation.y, msg.pose.orientation.z = float(y), float(z)
        self.target_pub.publish(msg)
        self.flag_pub.publish(Bool(data=True))

    def _update_plan_moved(self) -> str:
        """Updates plan_moved; returns the patient-moved warning, or ''."""
        if self.plan is None or self.plan['T_base_drb'] is None:
            return ''
        age = self._drb_age(self.plan['drb_frame'])
        if age is None or age > self.drb_max_age_s:
            self.plan_moved = math.nan
            return ''
        try:
            live = geo.compose(_pose_from_tf(self._lookup(self.base_frame, self.camera_frame)),
                               _pose_from_tf(self._lookup(self.camera_frame, self.plan['drb_frame'])))
        except TransformException:
            self.plan_moved = math.nan
            return ''
        self.plan_moved = geo.plan_moved_mm(self.plan['T_base_drb'], live, self.plan['entry'])
        return (f'patient moved {self.plan_moved:.1f} mm since Align'
                if self.plan_moved > self.drb_moved_warn_mm else '')

    # ---------- services ----------
    def _srv_retract(self, _req, res):
        with self.lock:
            start = self.last_ref
            if start is None or not self.machine.retract():
                res.success, res.message = False, f'nothing to retract ({self.machine.phase})'
                return res
            self._begin_segment(start, self.plan['approach'], self.approach_speed_mps, final=False)
        self.get_logger().info('Align: retracting')
        res.success, res.message = True, 'retracting'
        return res

    def _srv_stop(self, _req, res):
        self._stop('stopped by request')
        res.success, res.message = True, 'stopped'
        return res

    # ---------- outputs ----------
    def _publish_status(self):
        with self.lock:
            msg = AlignStatus()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.base_frame
            msg.phase, msg.segment, msg.request_id = self.machine.phase, self.machine.segment, self.machine.request_id
            msg.position_error_mm, msg.angle_error_deg = float(self.errors[0]), float(self.errors[1])
            msg.plan_moved_mm = float(self.plan_moved)
            msg.servo_status = max(-128, min(127, self.servo_code))
            msg.servo_status_text = servo_status.text(self.servo_code)
            msg.reason = self.machine.reason or self.warning
        self.status_pub.publish(msg)

    def _publish_marker(self):
        with self.lock:
            plan = self.plan
        if plan is None:
            return
        m = Marker()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), plan['drb_frame']
        m.ns, m.id, m.type, m.action = 'plan', 0, Marker.ARROW, Marker.ADD
        d = plan['direction'] / np.linalg.norm(plan['direction'])
        tip = plan['entry'] + plan['length'] * d
        m.points = [Point(x=float(a), y=float(b), z=float(c)) for a, b, c in (plan['entry'], tip)]
        m.scale.x, m.scale.y, m.scale.z = 0.003, 0.006, 0.008
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.9, 0.2, 1.0
        m.lifetime = Duration(seconds=2.0).to_msg()
        self.marker_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = AlignNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
