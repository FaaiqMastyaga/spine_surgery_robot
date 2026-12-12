"""slicer_bridge: the TCP link to IntraopPlanner, the arm gate and the DRB file check.

Wiring only: messages are slicer_bridge.protocol, the gate slicer_bridge.gate, the file check
slicer_bridge.drb_file. One non-blocking server socket polled by a 20 ms timer (no threads),
one Slicer at a time.

- align: refused unless armed and ROS's DRB file matches Slicer's; otherwise sent to the
  executive as an AlignToTrajectory goal. The reply waits until the executive either starts
  moving (accepted) or refuses (its reason).
- retract / stop: the executive's services.
- ~/set_armed (SetBool) arms and disarms (the dashboard's checkbox); ~/status (BridgeStatus).
- The executive's status goes to Slicer on every phase change and at least every 0.2 s.
- A dropped or silent link disarms and stops any move.
"""
from __future__ import annotations

import errno
import socket
import time
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger

from spine_interfaces.action import AlignToTrajectory
from spine_interfaces.msg import AlignStatus, BridgeStatus

from . import drb_file
from . import protocol as pr
from .gate import Gate

STREAMING = ('approaching', 'aligning', 'holding', 'retracting')
REPLY_TIMEOUT_S = 3.0
STATUS_PERIOD_S = 0.15  # under the promised 0.2 s, leaving room for timer slip


class BridgeNode(Node):
    def __init__(self):
        super().__init__('slicer_bridge')
        p = self.declare_parameter
        self.bind_host = p('bind_host', '0.0.0.0').value
        self.port = int(p('port', 18950).value)
        self.tools_dir = Path(p('tools_dir', '/home/dian/.aimooe/tools/surface_tracking').value).expanduser()
        self.standoff_m = float(p('standoff_m', 0.10).value)
        self.link_timeout_s = float(p('link_timeout_s', 2.0).value)

        self.gate = Gate()
        self.robot_enabled = False
        self.robot_faulted = False
        self.align_status = None       # last AlignStatus
        self.sent_phase = None
        self.last_status_sent = 0.0
        self.last_segment = ''
        self.last_plan_stamp = None
        self.reason = ''
        self.uuid_to_id = {}           # executive goal UUID (hex) -> Slicer request id
        self.pending = {}              # Slicer request id -> dict(goal_future, result_future, uuid, t0)

        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind((self.bind_host, self.port))
        self.server.listen(2)
        self.server.setblocking(False)
        self.client = None
        self.buffer = None

        self.align_client = ActionClient(self, AlignToTrajectory, '/spine_align/align')
        self.retract_client = self.create_client(Trigger, '/spine_align/retract')
        self.stop_client = self.create_client(Trigger, '/spine_align/stop')

        self.status_pub = self.create_publisher(BridgeStatus, '~/status', 10)
        self.create_subscription(AlignStatus, '/spine_align/status', self._on_align_status, 10)
        self.create_subscription(Bool, '/enable_state', self._on_enable, 10)
        self.create_subscription(Bool, '/fault_state', self._on_fault, 10)
        self.create_service(SetBool, '~/set_armed', self._srv_set_armed)

        self.create_timer(0.02, self._poll)
        self.create_timer(0.5, self._publish_bridge_status)
        self.get_logger().info(f'slicer_bridge listening on {self.bind_host}:{self.port}, tools_dir {self.tools_dir}')

    # ---------- robot and executive ----------
    def _on_enable(self, msg):
        self.robot_enabled = bool(msg.data)
        self._robot_changed()

    def _on_fault(self, msg):
        self.robot_faulted = bool(msg.data)
        self._robot_changed()

    def _robot_changed(self):
        was = self.gate.armed
        self.gate.on_robot(self.robot_enabled, self.robot_faulted)
        if was and not self.gate.armed:
            self.reason = 'disarmed: robot disabled or in fault'
            self._publish_bridge_status()

    def _on_align_status(self, msg):
        self.align_status = msg
        if msg.phase != self.sent_phase:
            self._send_status()

    def _srv_set_armed(self, req, res):
        reason = self.gate.set_armed(req.data, robot_ok=self.robot_enabled and not self.robot_faulted)
        res.success, res.message = reason is None, reason or ('armed' if req.data else 'disarmed')
        if reason is None:
            self.reason = ''
        self._publish_bridge_status()
        self._send_status()
        return res

    # ---------- socket ----------
    def _poll(self):
        self._accept()
        if self.client is not None:
            self._read()
        if self.gate.tick(time.monotonic(), self.link_timeout_s):
            self._lost_link('Slicer link went quiet')
        self._resolve_pending()
        if self.client is not None and time.monotonic() - self.last_status_sent >= STATUS_PERIOD_S:
            self._send_status()

    def _accept(self):
        try:
            conn, addr = self.server.accept()
        except BlockingIOError:
            return
        conn.setblocking(False)
        if self.client is not None:
            self._send_raw(conn, pr.reply('', False, 'another Slicer is connected'))
            conn.close()
            self.get_logger().warn(f'refused a second Slicer from {addr[0]}')
            return
        self.client, self.buffer = conn, pr.LineBuffer()
        self.reason = ''
        self.gate.on_message(time.monotonic())
        self.get_logger().info(f'Slicer connected from {addr[0]}')
        self._publish_bridge_status()

    def _read(self):
        try:
            data = self.client.recv(65536)
        except BlockingIOError:
            return
        except OSError as e:
            self.get_logger().warn(f'Slicer link error: {e}')
            data = b''
        if not data:
            self._close_client('Slicer disconnected')
            return
        for msg in self.buffer.feed(data):
            self.gate.on_message(time.monotonic())
            self._handle(msg)

    def _send_raw(self, conn, msg):
        try:
            conn.sendall(pr.encode(msg))
            return True
        except (BlockingIOError, OSError) as e:
            if getattr(e, 'errno', None) not in (errno.EAGAIN,):
                self.get_logger().warn(f'send failed: {e}')
            return False

    def _send(self, msg):
        if self.client is not None and not self._send_raw(self.client, msg):
            self._close_client('Slicer link broken')

    def _close_client(self, why):
        if self.client is not None:
            try:
                self.client.close()
            except OSError:
                pass
        self.client, self.buffer = None, None
        self.gate.on_disconnect()
        self.get_logger().warn(f'{why}: disarmed')
        self._lost_link(why)

    def _lost_link(self, why):
        self.reason = why
        if self.client is not None:
            self._close_client(why)
            return
        if self.align_status is not None and self.align_status.phase in STREAMING:
            self._call(self.stop_client, None)
        self._publish_bridge_status()

    # ---------- messages ----------
    def _handle(self, msg):
        kind = msg.get('type')
        if kind == 'hello':
            if msg.get('protocol') != pr.PROTOCOL_VERSION:
                self._send(pr.reply('', False, 'protocol version mismatch'))
                self._close_client('protocol version mismatch')
                return
            self._send(pr.hello(self.standoff_m * 1000.0))
            self._send_status()
        elif kind == 'ping':
            pass
        elif kind == 'align':
            self._handle_align(msg)
        elif kind in ('retract', 'stop'):
            client = self.retract_client if kind == 'retract' else self.stop_client
            self._call(client, str(msg.get('id', '')))
        else:
            self.get_logger().warn(f'unknown message type {kind!r} ignored')

    def _handle_align(self, msg):
        request_id = str(msg.get('id', ''))
        try:
            req = pr.parse_align(msg)
        except pr.ProtocolError as e:
            self._send(pr.reply(request_id, False, str(e)))
            return
        if not self.gate.armed:
            self._send(pr.reply(request_id, False, 'Robot not armed on the dashboard'))
            return
        reason = drb_file.check(self.tools_dir, req.drb_tool, req.drb_file_sha256)
        if reason is not None:
            self._send(pr.reply(request_id, False, reason))
            return
        if not self.align_client.server_is_ready():
            self._send(pr.reply(request_id, False, 'robot software not running (spine_align)'))
            return
        goal = AlignToTrajectory.Goal(segment=req.segment, drb_frame=req.drb_tool, length=req.length_m,
                                      mode=req.mode)
        goal.entry.x, goal.entry.y, goal.entry.z = req.entry_m
        goal.direction.x, goal.direction.y, goal.direction.z = req.direction
        self.pending[request_id] = dict(goal_future=self.align_client.send_goal_async(goal), result_future=None,
                                        uuid=None, t0=time.monotonic())
        self.last_segment, self.last_plan_stamp = req.segment, self.get_clock().now().to_msg()
        self._publish_bridge_status()

    def _resolve_pending(self):
        for request_id, p in list(self.pending.items()):
            if p['uuid'] is None and p['goal_future'].done():
                handle = p['goal_future'].result()
                if not handle.accepted:
                    self._send(pr.reply(request_id, False, 'robot busy: wait for the current move or stop it'))
                    del self.pending[request_id]
                    continue
                p['uuid'] = bytes(handle.goal_id.uuid).hex()
                p['result_future'] = handle.get_result_async()
                self.uuid_to_id[p['uuid']] = request_id
            if p['result_future'] is not None and p['result_future'].done():
                result = p['result_future'].result().result
                self._send(pr.reply(request_id, result.success or result.phase in STREAMING, result.reason))
                del self.pending[request_id]
            elif (p['uuid'] is not None and self.align_status is not None
                  and self.align_status.request_id == p['uuid'] and self.align_status.phase in STREAMING):
                self._send(pr.reply(request_id, True))
                del self.pending[request_id]
            elif time.monotonic() - p['t0'] > REPLY_TIMEOUT_S:
                self._send(pr.reply(request_id, False, 'robot software did not answer'))
                del self.pending[request_id]

    def _call(self, client, request_id):
        if not client.service_is_ready():
            if request_id is not None:
                self._send(pr.reply(request_id, False, 'robot software not running (spine_align)'))
            return
        future = client.call_async(Trigger.Request())
        if request_id is not None:
            future.add_done_callback(lambda f: self._send(pr.reply(request_id, f.result().success,
                                                                   '' if f.result().success else f.result().message)))

    def _send_status(self):
        if self.client is None:
            return
        a = self.align_status
        nan = float('nan')
        fields = dict(
            armed=self.gate.armed, robot_ready=self.robot_enabled and not self.robot_faulted,
            phase=a.phase if a else 'idle', segment=a.segment if a else '',
            request_id=self.uuid_to_id.get(a.request_id, '') if a else '',
            position_error_mm=a.position_error_mm if a else nan, angle_error_deg=a.angle_error_deg if a else nan,
            plan_moved_mm=a.plan_moved_mm if a else nan, reason=(a.reason if a else '') or self.reason)
        self.sent_phase = fields['phase']
        self.last_status_sent = time.monotonic()
        self._send(pr.status(fields))

    def _publish_bridge_status(self):
        msg = BridgeStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.connected, msg.armed = self.client is not None, self.gate.armed
        msg.last_segment, msg.reason = self.last_segment, self.reason
        if self.last_plan_stamp is not None:
            msg.last_plan_stamp = self.last_plan_stamp
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.server.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
