#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger
from controller_manager_msgs.srv import SwitchController, ListControllers

# Custom Interfaces
from spine_interfaces.msg import AlignStatus, BridgeStatus, DashboardStatus, JogCommand
from spine_align import servo_status

from spine_gui import slicer_panel

# PySide6 Imports
from PySide6.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                               QHBoxLayout, QGridLayout, QLabel, QLineEdit, 
                               QPushButton, QGroupBox, QRadioButton,
                               QButtonGroup, QTabWidget, QSlider, QCheckBox)
from PySide6.QtCore import QThread, Signal, Slot, Qt, QTimer


# ---------------------------------------------------------
# 1. LIGHTWEIGHT ROS WORKER (Frontend Only)
# ---------------------------------------------------------
class RosFrontendWorker(QThread):
    status_signal = Signal(DashboardStatus)
    service_response_signal = Signal(bool, str)
    bridge_signal = Signal(dict)   # /slicer_bridge/status, as slicer_panel reads it
    align_signal = Signal(dict)    # /spine_align/status, as slicer_panel reads it
    # (request_id, success, servo_enabled_requested, message)
    servo_mode_signal = Signal(int, bool, bool, str)

    SERVO_CONTROLLER = 'elfin_servo_controller'
    ARM_CONTROLLER = 'elfin_arm_controller'

    def __init__(self):
        super().__init__()
        self.node = None
        self.current_vel_scale = 0.4
        self.client_map = {}

    def run(self):
        rclpy.init(args=sys.argv)
        self.node = Node('dashboard_gui_client')

        # --- Publishers ---
        self.jog_pub = self.node.create_publisher(JogCommand, '/dashboard/jog_cmds', 10)
        self.cart_publisher_ = self.node.create_publisher(PoseStamped, '/cart_goal', 10)
        self.joint_publisher_ = self.node.create_publisher(JointState, '/joint_goal', 10)
        self.vel_publisher_ = self.node.create_publisher(Float32, '/vel', 10)

        # --- Subscribers ---
        self.node.create_subscription(DashboardStatus, '/dashboard/status', self.cb_status, 10)
        self.node.create_subscription(BridgeStatus, '/slicer_bridge/status', self.cb_bridge, 10)
        self.node.create_subscription(AlignStatus, '/spine_align/status', self.cb_align, 10)

        # --- Service Clients ---
        self.client_map = {
            'enable': self.node.create_client(SetBool, '/enable_robot'),
            'disable': self.node.create_client(SetBool, '/disable_robot'),
            'clear': self.node.create_client(SetBool, '/clear_fault'),
            'home': self.node.create_client(SetBool, '/home_teleop'),
            'stop': self.node.create_client(SetBool, '/stop_teleop'),
            'clear_rviz': self.node.create_client(Trigger, '/dashboard/clear_rviz_path'),
            'start_servo': self.node.create_client(Trigger, '/servo_node/start_servo'),
            'stop_servo': self.node.create_client(Trigger, '/servo_node/stop_servo'),
            'align_stop': self.node.create_client(Trigger, '/spine_align/stop'),
        }
        self.set_armed_client = self.node.create_client(SetBool, '/slicer_bridge/set_armed')
        self.switch_controller_client = self.node.create_client(SwitchController, '/controller_manager/switch_controller')
        self.list_controllers_client = self.node.create_client(ListControllers, '/controller_manager/list_controllers')

        rclpy.spin(self.node)
        self.node.destroy_node()
        rclpy.shutdown()

    def cb_status(self, msg: DashboardStatus):
        self.status_signal.emit(msg)

    def cb_bridge(self, msg: BridgeStatus):
        stamp = msg.last_plan_stamp.sec + msg.last_plan_stamp.nanosec * 1e-9
        self.bridge_signal.emit(dict(
            t=time.monotonic(), connected=msg.connected, armed=msg.armed,
            last_segment=msg.last_segment, last_plan_stamp=stamp or None, reason=msg.reason))

    def cb_align(self, msg: AlignStatus):
        self.align_signal.emit(dict(
            t=time.monotonic(), phase=msg.phase, segment=msg.segment,
            position_error_mm=msg.position_error_mm, angle_error_deg=msg.angle_error_deg,
            plan_moved_mm=msg.plan_moved_mm, servo_status=msg.servo_status, reason=msg.reason))

    def set_armed(self, value):
        """Arm or disarm the Slicer link (the bridge decides; the panel follows its status)."""
        if not self.set_armed_client.service_is_ready():
            self.service_response_signal.emit(False, "slicer_bridge is not running")
            return
        future = self.set_armed_client.call_async(SetBool.Request(data=bool(value)))
        future.add_done_callback(lambda f: self.service_response_signal.emit(
            f.result().success, f"Slicer link: {f.result().message}"))

    def call_service(self, action_name):
        client = self.client_map.get(action_name)
        if not client: 
            self.service_response_signal.emit(False, f"Client {action_name} not defined")
            return
        if client.wait_for_service(timeout_sec=1.0):
            req = SetBool.Request() if client.srv_type == SetBool else Trigger.Request()
            if hasattr(req, 'data'): req.data = True
            future = client.call_async(req)
            future.add_done_callback(lambda f: self.service_response_signal.emit(f.result().success, f.result().message))
        else:
            self.service_response_signal.emit(False, f"Service {action_name} not available")

    def publish_cart_goal(self, pos, orient, frame_id):
        q = np.array(orient)
        norm = np.linalg.norm(q)
        q = q / norm if norm != 0 else [0,0,0,1]
        goal = PoseStamped()
        goal.header.frame_id = frame_id
        goal.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = pos
        goal.pose.orientation.x, goal.pose.orientation.y, goal.pose.orientation.z, goal.pose.orientation.w = q
        self.cart_publisher_.publish(goal)

    def publish_joint_goal(self, degrees_list):
        rads = [math.radians(d) for d in degrees_list]
        msg = JointState()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name = [f'elfin_joint{i+1}' for i in range(6)]
        msg.position = rads
        self.joint_publisher_.publish(msg)

    def publish_velocity_scale(self, scale_percent):
        msg = Float32()
        msg.data = float(scale_percent / 100.0)
        self.vel_publisher_.publish(msg)

    # --- Action Handling ---
    def set_servo_mode(self, request_id, enable):
        """Switch between MoveIt Servo mode and standard planning mode.

        Non-blocking. Each step is chained on the previous step's result, and the
        final outcome is reported once via servo_mode_signal. Nothing is assumed
        to have succeeded until the controller manager confirms it.

          enable=True : switch arm -> servo controller, then start_servo
          enable=False: stop_servo, then switch servo -> arm controller
        """
        def finish(ok, msg):
            self.servo_mode_signal.emit(request_id, ok, enable, msg)

        if self.node is None:
            return finish(False, "ROS node not ready yet, retrying...")
        if not (self.list_controllers_client.service_is_ready()
                and self.switch_controller_client.service_is_ready()):
            return finish(False, "Controller manager not ready yet, retrying...")
        servo_client = self.client_map['start_servo' if enable else 'stop_servo']
        if not servo_client.service_is_ready():
            return finish(False, "MoveIt Servo node not ready yet, retrying...")

        on_ctrl, off_ctrl = ((self.SERVO_CONTROLLER, self.ARM_CONTROLLER) if enable
                             else (self.ARM_CONTROLLER, self.SERVO_CONTROLLER))

        def call_servo(next_step):
            def _cb(f):
                try:
                    res = f.result()
                except Exception as e:
                    return finish(False, f"Servo service call failed: {e}")
                if not res.success:
                    return finish(False, f"MoveIt Servo refused: {res.message}")
                next_step()
            servo_client.call_async(Trigger.Request()).add_done_callback(_cb)

        def switch_controllers(next_step):
            def _on_list(f):
                try:
                    states = {c.name: c.state for c in f.result().controller}
                except Exception as e:
                    return finish(False, f"list_controllers failed: {e}")
                for name in (on_ctrl, off_ctrl):
                    if name not in states:
                        return finish(False, f"Controller '{name}' is not loaded!")

                req = SwitchController.Request()
                req.activate_controllers = [on_ctrl] if states[on_ctrl] != 'active' else []
                req.deactivate_controllers = [off_ctrl] if states[off_ctrl] == 'active' else []
                if not req.activate_controllers and not req.deactivate_controllers:
                    return next_step()  # Already in the requested mode
                req.strictness = SwitchController.Request.STRICT

                def _on_switch(sf):
                    try:
                        ok = sf.result().ok
                    except Exception as e:
                        return finish(False, f"switch_controller failed: {e}")
                    if not ok:
                        return finish(False, f"Controller manager refused switch to {on_ctrl}, retrying...")
                    next_step()
                self.switch_controller_client.call_async(req).add_done_callback(_on_switch)

            self.list_controllers_client.call_async(ListControllers.Request()).add_done_callback(_on_list)

        if enable:
            switch_controllers(lambda: call_servo(
                lambda: finish(True, "MoveIt Servo Started (servo controller active).")))
        else:
            call_servo(lambda: switch_controllers(
                lambda: finish(True, "MoveIt Servo Stopped (Standard Planning Mode).")))

    def send_zero_jog(self):
        """Forces the robot to a complete halt by explicitly sending 0.0 velocities."""
        # 1. Zero Cartesian Twist
        msg_cart = JogCommand()
        msg_cart.jog_type = 'cart'
        msg_cart.axis = 0
        msg_cart.direction = 0.0
        msg_cart.velocity_scale = 0.0
        msg_cart.frame_id = 'elfin_base_link'
        self.jog_pub.publish(msg_cart)

        # 2. Zero Joint Jog
        msg_joint = JogCommand()
        msg_joint.jog_type = 'joint'
        msg_joint.axis = 0
        msg_joint.direction = 0.0
        msg_joint.velocity_scale = 0.0
        msg_joint.frame_id = 'elfin_base_link'
        self.jog_pub.publish(msg_joint)

# ---------------------------------------------------------
# 2. MAIN WINDOW GUI
# ---------------------------------------------------------
class DashboardClient(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Spine Surgery Robot Dashboard")
        self.resize(1300, 850)

        self.worker = RosFrontendWorker()
        self.worker.start()
        
        # Connect Signals
        self.worker.status_signal.connect(self.update_ui_from_status)
        self.worker.service_response_signal.connect(self.update_result_log)
        self.worker.bridge_signal.connect(self.on_bridge_status)
        self.worker.align_signal.connect(self.on_align_status)
        self.worker.servo_mode_signal.connect(self.on_servo_mode_result)

        self.joint_limits = [(-180, 180), (-135, 135), (-150, 150), (-180, 180), (-147, 147), (-180, 180)]
        self.vel_sliders_ui = []

        # --- MoveIt Servo mode state ---
        # servo_desired: what the current tab needs. servo_active: what the controller
        # manager has CONFIRMED. A request is in flight while servo_request_id is set.
        self.servo_desired = False
        self.servo_active = False
        self.servo_request_id = None
        self._servo_request_counter = 0
        self.servo_retry_timer = QTimer()
        self.servo_retry_timer.setSingleShot(True)
        self.servo_retry_timer.setInterval(2000)
        self.servo_retry_timer.timeout.connect(self.apply_servo_mode)
        
        # --- Slicer panel state (see slicer_panel.model) ---
        self.bridge_status = None
        self.align_status = None
        self.slicer_armed = False
        self.panel_timer = QTimer()
        self.panel_timer.setInterval(200)
        self.panel_timer.timeout.connect(self.refresh_slicer_panel)

        # Jogging Timer
        self.jog_timer = QTimer()
        self.jog_timer.setInterval(50)
        self.jog_timer.timeout.connect(self.jog_loop)
        self.active_jog = None

        self.setup_ui()

    def setup_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QVBoxLayout(central)

        # --- Top Bar ---
        hw_group = QGroupBox("Hardware Control")
        hw_layout = QHBoxLayout()
        buttons = [("SERVO ON", "#63E363", 'enable'), ("SERVO OFF", "#FC657C", 'disable'),
                   ("CLEAR FAULT", None, 'clear'), ("HOME", "#FFD700", 'home'), ("STOP", "#FF4500", 'stop')]
        for label, color, cmd in buttons:
            btn = QPushButton(label)
            if color: btn.setStyleSheet(f"background-color: {color}; color: black; font-weight: bold; padding: 10px;")
            else: btn.setStyleSheet("padding: 10px;")
            btn.clicked.connect(lambda _, c=cmd: self.worker.call_service(c))
            hw_layout.addWidget(btn)
        hw_group.setLayout(hw_layout)
        main_layout.addWidget(hw_group)
        main_layout.addWidget(self.create_slicer_group())

        # --- Middle Area ---
        middle_layout = QHBoxLayout()
        self.tabs = QTabWidget()

        self.tabs.addTab(self.create_cartesian_goal_tab(), "Cartesian Goal")
        self.tabs.addTab(self.create_joint_goal_tab(), "Joint Goal")
        self.jog_tab_index = self.tabs.addTab(self.create_jogging_tab(), "Jogging")

        middle_layout.addWidget(self.tabs, stretch=2)
        middle_layout.addWidget(self.create_right_panel(), stretch=1)
        main_layout.addLayout(middle_layout)

        # --- Bottom Bar ---
        log_group = QGroupBox("Result Message")
        log_layout = QVBoxLayout()
        self.result_log = QLineEdit("Client Ready."); self.result_log.setReadOnly(True)
        self.result_log.setAlignment(Qt.AlignCenter); self.result_log.setStyleSheet("font-size: 14px; padding: 5px;")
        log_layout.addWidget(self.result_log)
        log_group.setLayout(log_layout)
        main_layout.addWidget(log_group)

        self.tabs.currentChanged.connect(self.on_tab_changed)

        # Wait 500ms to ensure the ROS thread has created the clients before waking the servo
        QTimer.singleShot(500, lambda: self.on_tab_changed(self.tabs.currentIndex()))
        self.panel_timer.start()
        
    # --- SLICER PANEL ---
    def create_slicer_group(self):
        """Show IntraopPlanner's moves: link, last plan, align phase, arm gate."""
        gb = QGroupBox("Slicer")
        lay = QGridLayout(gb)
        self.lbl_slicer_link = QLabel("○ no Slicer")
        self.lbl_slicer_plan = QLabel("No plan")
        self.lbl_slicer_phase = QLabel("No status from spine_align")
        self.lbl_slicer_servo = QLabel("")
        self.lbl_slicer_warning = QLabel("")
        self.lbl_slicer_warning.setStyleSheet("color: #C04000; font-weight: bold;")
        self.lbl_slicer_warning.setWordWrap(True)
        self.chk_slicer_armed = QCheckBox("Accept moves from Slicer")
        self.chk_slicer_armed.setEnabled(False)
        self.chk_slicer_armed.toggled.connect(self.on_slicer_arm_toggled)
        btn_stop_align = QPushButton("Stop align")
        btn_stop_align.setStyleSheet(
            "background-color: #FF4500; color: black; font-weight: bold; padding: 8px;")
        btn_stop_align.clicked.connect(lambda: self.worker.call_service('align_stop'))
        lay.addWidget(self.lbl_slicer_link, 0, 0)
        lay.addWidget(self.lbl_slicer_plan, 0, 1)
        lay.addWidget(self.lbl_slicer_phase, 0, 2)
        lay.addWidget(self.lbl_slicer_servo, 0, 3)
        lay.addWidget(self.chk_slicer_armed, 0, 4)
        lay.addWidget(btn_stop_align, 0, 5)
        lay.addWidget(self.lbl_slicer_warning, 1, 0, 1, 6)
        return gb

    # --- TABS ---
    def create_cartesian_goal_tab(self):
        w = QWidget(); l = QVBoxLayout(w)
        self.frame_group = QButtonGroup(self)
        self.rb_local = QRadioButton("Local Frame"); self.rb_local.setChecked(True)
        self.rb_global = QRadioButton("Global Frame")
        self.frame_group.addButton(self.rb_local, 0); self.frame_group.addButton(self.rb_global, 1)
        rl = QHBoxLayout(); rl.addWidget(self.rb_local); rl.addWidget(self.rb_global); l.addLayout(rl)
        
        self.inputs = {}
        g = QGridLayout()
        lbs = ["X", "Y", "Z", "Qx", "Qy", "Qz", "Qw"]
        defs = ["0.50", "0.40", "0.30", "0.00", "1.00", "0.00", "0.00"]
        for i, (lb, v) in enumerate(zip(lbs, defs)):
            g.addWidget(QLabel(lb+":"), i, 0)
            self.inputs[lb] = QLineEdit(v)
            g.addWidget(self.inputs[lb], i, 1)
        l.addLayout(g)
        
        v_w, v_s = self.create_velocity_control(); self.vel_sliders_ui.append(v_s); l.addWidget(v_w)
        btn = QPushButton("PUBLISH CARTESIAN GOAL"); btn.setMinimumHeight(40); btn.clicked.connect(self.on_publish_cart)
        l.addWidget(btn); l.addStretch()
        return w

    def create_joint_goal_tab(self):
        w = QWidget(); l = QVBoxLayout(w)
        self.joint_sliders = []
        for i in range(6):
            hl = QHBoxLayout(); hl.addWidget(QLabel(f"J{i+1}"))
            mn, mx = self.joint_limits[i]
            s = QSlider(Qt.Horizontal); s.setRange(mn, mx); s.setValue(0)
            lbl = QLabel("0°"); lbl.setFixedWidth(40)
            s.valueChanged.connect(lambda val, lb=lbl: lb.setText(f"{val}°"))
            hl.addWidget(s); hl.addWidget(lbl)
            self.joint_sliders.append(s); l.addLayout(hl)
            
        v_w, v_s = self.create_velocity_control(); self.vel_sliders_ui.append(v_s); l.addWidget(v_w)
        btn = QPushButton("PUBLISH JOINT GOAL"); btn.setMinimumHeight(40); btn.clicked.connect(self.on_publish_joints)
        l.addWidget(btn); l.addStretch()
        return w

    def create_jogging_tab(self):
        w = QWidget(); l = QVBoxLayout(w)
        v_w, v_s = self.create_velocity_control(); self.vel_sliders_ui.append(v_s); l.addWidget(v_w)

        gb_c = QGroupBox("Cartesian Jog"); vl_c = QVBoxLayout(gb_c)
        self.jog_frame_btn_group = QButtonGroup(self)
        r_base = QRadioButton("Base Frame"); r_base.setChecked(True)
        r_ee = QRadioButton("Tool Frame")
        self.jog_frame_btn_group.addButton(r_base, 0); self.jog_frame_btn_group.addButton(r_ee, 1)
        frame_lay = QHBoxLayout(); frame_lay.addWidget(QLabel("Frame:")); frame_lay.addWidget(r_base); frame_lay.addWidget(r_ee)
        vl_c.addLayout(frame_lay)

        gl_c = QGridLayout()
        for i, ax in enumerate(["X", "Y", "Z", "Rx", "Ry", "Rz"]):
            btn_n = QPushButton(f"{ax} -"); btn_p = QPushButton(f"{ax} +")
            btn_n.pressed.connect(lambda i=i: self.start_jog('cart', i, -1.0)); btn_n.released.connect(self.stop_jog)
            btn_p.pressed.connect(lambda i=i: self.start_jog('cart', i, 1.0)); btn_p.released.connect(self.stop_jog)
            gl_c.addWidget(QLabel(ax), i, 0); gl_c.addWidget(btn_n, i, 1); gl_c.addWidget(btn_p, i, 2)
        vl_c.addLayout(gl_c); l.addWidget(gb_c)

        gb_j = QGroupBox("Joint Jog"); gl_j = QGridLayout()
        for i in range(6):
            btn_n = QPushButton(f"J{i+1} -"); btn_p = QPushButton(f"J{i+1} +")
            btn_n.pressed.connect(lambda i=i: self.start_jog('joint', i, -1.0)); btn_n.released.connect(self.stop_jog)
            btn_p.pressed.connect(lambda i=i: self.start_jog('joint', i, 1.0)); btn_p.released.connect(self.stop_jog)
            gl_j.addWidget(QLabel(f"J{i+1}"), i, 0); gl_j.addWidget(btn_n, i, 1); gl_j.addWidget(btn_p, i, 2)
        gb_j.setLayout(gl_j); l.addWidget(gb_j)
        l.addStretch()
        return w

    def create_right_panel(self):
        w = QWidget(); l = QVBoxLayout(w); l.setContentsMargins(0,0,0,0)
        
        gb_s = QGroupBox("Robot Status (from Server)"); gl_s = QGridLayout()
        self.lbl_servo = QLineEdit("Waiting..."); self.lbl_servo.setReadOnly(True); self.lbl_servo.setAlignment(Qt.AlignCenter)
        self.lbl_fault = QLineEdit("Waiting..."); self.lbl_fault.setReadOnly(True); self.lbl_fault.setAlignment(Qt.AlignCenter)
        gl_s.addWidget(QLabel("Servo State:"), 0, 0); gl_s.addWidget(self.lbl_servo, 0, 1)
        gl_s.addWidget(QLabel("Fault State:"), 1, 0); gl_s.addWidget(self.lbl_fault, 1, 1)
        self.lbl_moveit_status = QLineEdit("Code: -"); self.lbl_moveit_status.setReadOnly(True)
        gl_s.addWidget(QLabel("MoveIt Status:"), 2, 0); gl_s.addWidget(self.lbl_moveit_status, 2, 1)
        gb_s.setLayout(gl_s); l.addWidget(gb_s)
        
        gb_e = QGroupBox("End-Effector Pose"); vl_e = QVBoxLayout()
        self.ee_disp = {}
        ge = QGridLayout()
        for i, lb in enumerate(["X", "Y", "Z", "Qx", "Qy", "Qz", "Qw"]):
            ge.addWidget(QLabel(lb+":"), i, 0)
            self.ee_disp[lb] = QLineEdit(); self.ee_disp[lb].setReadOnly(True)
            ge.addWidget(self.ee_disp[lb], i, 1)
        vl_e.addLayout(ge); gb_e.setLayout(vl_e); l.addWidget(gb_e)

        gb_j = QGroupBox("Joint State (deg)"); gj = QGridLayout()
        self.j_disp_widgets = []
        for i in range(6):
            gj.addWidget(QLabel(f"J{i+1}:"), i, 0)
            le = QLineEdit("0.00"); le.setReadOnly(True)
            self.j_disp_widgets.append(le)
            gj.addWidget(le, i, 1)
        gb_j.setLayout(gj); l.addWidget(gb_j)
        l.addStretch()
        return w

    def create_velocity_control(self):
        c = QWidget(); h = QHBoxLayout(c); h.setContentsMargins(0, 5, 0, 5)
        s = QSlider(Qt.Horizontal); s.setRange(1, 100); s.setValue(40)
        l = QLabel("40%"); l.setFixedWidth(40)
        s.valueChanged.connect(lambda v: l.setText(f"{v}%")); s.valueChanged.connect(self.sync_velocity_sliders)
        h.addWidget(QLabel("Velocity Scale:")); h.addWidget(s); h.addWidget(l)
        return c, s
    
    # --- Interaction Logic ---
    @Slot(int)
    def on_tab_changed(self, index):
        # MoveIt Servo runs for the Jogging tab and whenever Slicer moves are accepted;
        # the goal tabs plan with MoveIt and need the arm controller instead.
        self.servo_desired = index == self.jog_tab_index or self.slicer_armed
        self.apply_servo_mode()

    def apply_servo_mode(self):
        """Drive the robot's servo mode towards servo_desired, one request at a time."""
        if self.servo_request_id is not None:
            return  # A request is in flight; its result handler will re-check
        if self.servo_desired == self.servo_active:
            self.servo_retry_timer.stop()
            return
        if not self.servo_desired:
            self.worker.send_zero_jog()

        self._servo_request_counter += 1
        req_id = self._servo_request_counter
        self.servo_request_id = req_id
        self.update_result_log(True, "Starting MoveIt Servo..." if self.servo_desired
                               else "Stopping MoveIt Servo...")
        self.worker.set_servo_mode(req_id, self.servo_desired)
        # Watchdog: if a service never answers, release the request so we can retry
        QTimer.singleShot(10000, lambda: self._servo_request_timeout(req_id))

    def _servo_request_timeout(self, req_id):
        if self.servo_request_id == req_id:
            self.servo_request_id = None
            self.update_result_log(False, "Servo mode switch timed out, retrying...")
            self.servo_retry_timer.start()

    @Slot(int, bool, bool, str)
    def on_servo_mode_result(self, req_id, success, enabled, message):
        if req_id != self.servo_request_id:
            return  # Stale result from a timed-out request
        self.servo_request_id = None
        self.update_result_log(success, message)
        if success:
            self.servo_active = enabled
            self.apply_servo_mode()  # The user may have changed tabs meanwhile
        else:
            self.servo_retry_timer.start()
    
    def sync_velocity_sliders(self, value):
        self.worker.current_vel_scale = float(value) / 100.0
        for s in self.vel_sliders_ui:
            if s.value() != value:
                s.blockSignals(True); s.setValue(value); s.blockSignals(False)
        self.worker.publish_velocity_scale(value)

    def refuse_while_armed(self):
        if self.slicer_armed:
            self.update_result_log(
                False, "Untick 'Accept moves from Slicer' before planning a move here.")
        return self.slicer_armed

    def on_publish_cart(self):
        if self.refuse_while_armed():
            return
        try: vals = [float(self.inputs[k].text()) for k in ["X","Y","Z","Qx","Qy","Qz","Qw"]]
        except: return
        f = 'elfin_base_link' if self.frame_group.checkedId() == 0 else 'world'
        self.worker.publish_cart_goal(vals[:3], vals[3:], f)

    def on_publish_joints(self):
        if self.refuse_while_armed():
            return
        self.worker.publish_joint_goal([s.value() for s in self.joint_sliders])

    def start_jog(self, jtype, axis, direction):
        frame = 'elfin_base_link'
        if jtype == 'cart' and self.jog_frame_btn_group.checkedId() == 1: frame = 'pen_tip_link'
        self.active_jog = (jtype, axis, direction, frame)
        self.jog_timer.start()

    def stop_jog(self):
        self.jog_timer.stop()
        if self.active_jog:
            jtype, axis, _, frame = self.active_jog
            self.send_jog_msg(jtype, axis, 0.0, frame)
        self.active_jog = None

    def jog_loop(self):
        if not self.active_jog: return
        jtype, axis, direction, frame = self.active_jog
        self.send_jog_msg(jtype, axis, direction, frame)

    def send_jog_msg(self, jtype, axis, direction, frame):
        msg = JogCommand()
        msg.jog_type = jtype
        msg.axis = int(axis)
        msg.direction = float(direction)
        msg.velocity_scale = float(self.worker.current_vel_scale)
        msg.frame_id = frame
        self.worker.jog_pub.publish(msg)

    # --- UI Updating (Powered by the Server's DashboardStatus message) ---
    @Slot(DashboardStatus)
    def update_ui_from_status(self, msg: DashboardStatus):
        for k, val in zip(["X","Y","Z","Qx","Qy","Qz","Qw"], [msg.x, msg.y, msg.z, msg.qx, msg.qy, msg.qz, msg.qw]): 
            self.ee_disp[k].setText(f"{val:.3f}")
        for i, val in enumerate(msg.joint_positions): 
            self.j_disp_widgets[i].setText(f"{val:.1f}")
        
        self.lbl_servo.setText("ENABLED" if msg.is_enabled else "DISABLED")
        self.lbl_servo.setStyleSheet(f"background-color: {'#90EE90' if msg.is_enabled else '#FFB6C1'}; font-weight: bold;")
        self.lbl_fault.setText("FAULT" if msg.is_faulted else "NO FAULT")
        self.lbl_fault.setStyleSheet(f"background-color: {'#FF4500' if msg.is_faulted else '#90EE90'}; font-weight: bold;")
        
        self.lbl_moveit_status.setText(servo_status.text(msg.servo_status))
        if msg.servo_status == 0:
            self.lbl_moveit_status.setStyleSheet("background-color: #90EE90; color: black;")
        elif servo_status.is_halt(msg.servo_status) or msg.servo_status < 0:
            self.lbl_moveit_status.setStyleSheet("background-color: #FF4500; color: white")
        else:
            self.lbl_moveit_status.setStyleSheet("background-color: #FFD700; color: black;")

    @Slot(dict)
    def on_bridge_status(self, status):
        self.bridge_status = status

    @Slot(dict)
    def on_align_status(self, status):
        self.align_status = status

    def on_slicer_arm_toggled(self, checked):
        # The box shows what the bridge reports; a click only asks.
        # refresh_slicer_panel puts it back to the bridge's answer.
        self.worker.set_armed(checked)

    def refresh_slicer_panel(self):
        m = slicer_panel.model(self.bridge_status, self.align_status, time.monotonic())
        self.lbl_slicer_link.setText(m.link_text)
        self.lbl_slicer_plan.setText(m.plan_text)
        self.lbl_slicer_phase.setText(m.phase_text)
        self.lbl_slicer_servo.setText(m.servo_text)
        self.lbl_slicer_warning.setText(m.warning)
        self.chk_slicer_armed.blockSignals(True)
        self.chk_slicer_armed.setChecked(m.armed)
        self.chk_slicer_armed.blockSignals(False)
        self.chk_slicer_armed.setEnabled(m.can_arm or m.armed)
        if m.armed != self.slicer_armed:
            self.slicer_armed = m.armed
            self.on_tab_changed(self.tabs.currentIndex())

    @Slot(bool, str)
    def update_result_log(self, s, m):
        self.result_log.setText(m)
        self.result_log.setStyleSheet(f"background-color: {'#C8E1C8' if s else '#E1C8C8'};")

    def closeEvent(self, event):
        self.worker.quit()
        event.accept()

def main(args=None):
    app = QApplication(sys.argv)
    window = DashboardClient()
    window.show()
    sys.exit(app.exec())

if __name__ == "__main__":
    main()