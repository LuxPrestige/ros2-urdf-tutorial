"""Educational FK/IK interface using MoveIt services; not a hardware controller."""
import math
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import RobotState, MoveItErrorCodes
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from visualization_msgs.msg import Marker, InteractiveMarker, InteractiveMarkerControl, InteractiveMarkerFeedback
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from PyQt5 import QtWidgets as W, QtCore as C

# Non-singular textbook FK poses and reachable position-only IK goals.
SEEDS = {
    'problem1': (30., 45.), 'problem2': (20., 40., -30.),
    'problem3': (30., .5, .4), 'problem4': (45., 30., .6),
    'problem5': (30., 60., .15, 20.), 'problem6': (30., 45., -60.),
}
GOALS = {
    'problem1': (1.2, .9, 0.), 'problem2': (1.3, .9, 0.),
    'problem3': (-.3, .4, .6), 'problem4': (.3, .3, .9),
    'problem5': (.3, .35, .25), 'problem6': (.3, .2, .6),
}
TIPS = dict(zip(SEEDS, ('link3', 'link4', 'link3', 'link3', 'link4', 'link4')))


class KinematicsLab(W.QWidget):
    def __init__(self, node, path):
        super().__init__()
        self.node = node
        robot = ET.parse(path).getroot()
        self.model = robot.get('name')
        self.tip = TIPS[self.model]
        self.planar = self.model in ('problem1', 'problem2')
        joints = [j for j in robot.findall('joint') if j.get('type') != 'fixed']
        self.names = [j.get('name') for j in joints]
        self.rotary = [j.get('type') == 'revolute' for j in joints]
        self.limits = [(float(j.find('limit').get('lower')), float(j.find('limit').get('upper'))) for j in joints]
        self.pub = node.create_publisher(JointState, '/joint_states', 10)
        self.pose_pub = node.create_publisher(PoseStamped, '/end_effector_pose', 10)
        self.text_pub = node.create_publisher(Marker, '/fk_label', 10)
        self.fk_client = node.create_client(GetPositionFK, '/compute_fk')
        self.ik_client = node.create_client(GetPositionIK, '/compute_ik')
        self.server = InteractiveMarkerServer(node, '/ik_target')
        self.fk_pending = None
        self.fk_deadline = 0.
        self.ik_pending = None
        self.ik_deadline = 0.
        self.ik_phase = None
        self.ik_target = None
        self.ik_solution = None
        self.last_pose = None
        self.last_fk_values = None
        self.setWindowTitle(f'{self.model} | MoveIt 2 FK / IK')
        self.resize(580, 530)
        layout = W.QVBoxLayout(self)
        layout.addWidget(W.QLabel(f'Base: base_link    Tip: {self.tip}    Group: arm'))
        fk_box = W.QGroupBox('FK — Joint values (deg / m)')
        fk_layout = W.QFormLayout(fk_box)
        self.inputs = []
        self.sliders = []
        for i, (name, rotary, (lo, hi)) in enumerate(zip(self.names, self.rotary, self.limits)):
            if rotary:
                lo, hi = math.degrees(lo), math.degrees(hi)
            row = W.QWidget(); row_layout = W.QHBoxLayout(row)
            row_layout.setContentsMargins(0, 0, 0, 0)
            slider = W.QSlider(C.Qt.Horizontal); slider.setRange(0, 1000)
            spin = W.QDoubleSpinBox(); spin.setDecimals(5); spin.setRange(lo, hi)
            spin.setSingleStep(1. if rotary else .01)
            spin.setValue(SEEDS[self.model][i])
            slider.setValue(round((spin.value()-lo)/(hi-lo)*1000))
            slider.valueChanged.connect(lambda value, s=spin, a=lo, b=hi: s.setValue(a+(b-a)*value/1000))
            def sync(value, sl=slider, a=lo, b=hi):
                old = sl.blockSignals(True); sl.setValue(round((value-a)/(b-a)*1000)); sl.blockSignals(old)
            spin.valueChanged.connect(sync)
            row_layout.addWidget(slider, 1); row_layout.addWidget(spin)
            self.inputs.append(spin); self.sliders.append(slider)
            fk_layout.addRow(f'{name} ({"deg" if rotary else "m"})', row)
        reset = W.QPushButton('Textbook FK example')
        reset.clicked.connect(self.reset_fk); fk_layout.addRow(reset)
        self.fk_label = W.QLabel('Waiting for /compute_fk ...')
        self.fk_label.setStyleSheet('font-family: monospace; font-size: 15px;')
        self.fk_label.setWordWrap(True); fk_layout.addRow(self.fk_label)
        layout.addWidget(fk_box)
        ik_box = W.QGroupBox('IK — Target position in base_link (m)')
        ik_layout = W.QFormLayout(ik_box)
        self.targets = []
        for name, value in zip('XYZ', GOALS[self.model]):
            spin = W.QDoubleSpinBox(); spin.setDecimals(5); spin.setRange(-5., 5.)
            spin.setSingleStep(.01); spin.setValue(value)
            if self.planar and name == 'Z':
                spin.setRange(0., 0.); spin.setEnabled(False)
            spin.valueChanged.connect(self.update_marker)
            self.targets.append(spin); ik_layout.addRow(name, spin)
        buttons = W.QHBoxLayout()
        self.solve_btn = W.QPushButton('Solve IK and show pose')
        self.solve_btn.clicked.connect(self.solve); buttons.addWidget(self.solve_btn)
        example = W.QPushButton('Textbook target'); example.clicked.connect(self.reset_target); buttons.addWidget(example)
        copy = W.QPushButton('Use current FK'); copy.clicked.connect(self.copy_fk); buttons.addWidget(copy)
        ik_layout.addRow(buttons)
        self.auto = W.QCheckBox('Solve when RViz target arrow is released'); self.auto.setChecked(True)
        ik_layout.addRow(self.auto)
        self.status = W.QLabel('Position-only IK. Virtual visualization only.')
        self.status.setWordWrap(True); ik_layout.addRow(self.status)
        layout.addWidget(ik_box)
        self.create_marker()
        self.joint_timer = node.create_timer(.05, self.publish_joints)
        self.fk_timer = node.create_timer(.15, self.poll_fk)
        self.timeout_timer = node.create_timer(.1, self.check_timeout)

    def values(self):
        return [math.radians(s.value()) if rot else s.value() for s, rot in zip(self.inputs, self.rotary)]

    def goal(self):
        return tuple(s.value() for s in self.targets)

    def state(self, values):
        state = RobotState(); state.is_diff = False
        state.joint_state.header.stamp = self.node.get_clock().now().to_msg()
        state.joint_state.name = self.names; state.joint_state.position = list(values)
        return state

    def publish_joints(self):
        self.pub.publish(self.state(self.values()).joint_state)

    def fk_request(self, values):
        req = GetPositionFK.Request(); req.header.frame_id = 'base_link'
        req.fk_link_names = [self.tip]; req.robot_state = self.state(values)
        return req

    def poll_fk(self):
        if self.fk_pending is not None or not self.fk_client.service_is_ready():
            return
        values = self.values()
        self.fk_pending = self.fk_client.call_async(self.fk_request(values))
        self.fk_deadline = time.monotonic() + 3.
        self.fk_pending.add_done_callback(lambda f: self.on_fk(f, values))

    def on_fk(self, future, values):
        if future is not self.fk_pending:
            return
        self.fk_pending = None
        try:
            result = future.result()
            if result.error_code.val != MoveItErrorCodes.SUCCESS or not result.pose_stamped:
                raise ValueError(f'FK error {result.error_code.val}')
            pose = result.pose_stamped[0]
        except Exception as exc:
            self.fk_label.setText(f'FK failed: {exc}'); return
        self.last_pose = pose; self.last_fk_values = values
        p = pose.pose.position
        self.fk_label.setText(f'X = {p.x:.5f} m\nY = {p.y:.5f} m\nZ = {p.z:.5f} m')
        pose.header.stamp = self.node.get_clock().now().to_msg()
        self.pose_pub.publish(pose)
        text = Marker(); text.header = pose.header; text.ns = 'fk'; text.id = 0
        text.type = Marker.TEXT_VIEW_FACING; text.action = Marker.ADD
        text.pose.position.x = p.x; text.pose.position.y = p.y; text.pose.position.z = p.z + .12
        text.pose.orientation.w = 1.; text.scale.z = .07
        text.color.r = 1.; text.color.g = 1.; text.color.b = 1.; text.color.a = 1.
        text.text = f'X {p.x:.3f}  Y {p.y:.3f}  Z {p.z:.3f} m'
        text.lifetime.sec = 1
        self.text_pub.publish(text)

    def reset_fk(self):
        if self.ik_pending is not None:
            return
        for s, v in zip(self.inputs, SEEDS[self.model]): s.setValue(v)

    def set_target(self, xyz):
        for s, v in zip(self.targets, xyz):
            blocked = s.blockSignals(True); s.setValue(v); s.blockSignals(blocked)
        self.update_marker()

    def reset_target(self):
        self.set_target(GOALS[self.model])

    def copy_fk(self):
        if self.last_pose is not None:
            p = self.last_pose.pose.position; self.set_target((p.x, p.y, p.z))

    def target_pose(self):
        p = Pose(); p.position.x, p.position.y, p.position.z = self.goal(); p.orientation.w = 1.
        return p

    def create_marker(self):
        marker = InteractiveMarker(); marker.header.frame_id = 'base_link'
        marker.name = 'ik_goal'; marker.description = 'IK goal'; marker.scale = .28
        marker.pose = self.target_pose()
        center = InteractiveMarkerControl(); center.name = 'center'; center.always_visible = True
        ball = Marker(); ball.type = Marker.SPHERE; ball.pose.orientation.w = 1.
        ball.scale.x = ball.scale.y = ball.scale.z = .055
        ball.color.r = 1.; ball.color.g = .55; ball.color.b = .1; ball.color.a = .9
        center.markers.append(ball); marker.controls.append(center)
        # MOVE_AXIS uses the control's local X axis. Unit quaternions rotate X to each axis.
        s = math.sqrt(.5)
        for name, quat in [('x',(0.,0.,0.,1.)), ('y',(0.,0.,s,s)), ('z',(0.,-s,0.,s))]:
            if self.planar and name == 'z': continue
            ctrl = InteractiveMarkerControl(); ctrl.name = 'move_' + name
            ctrl.orientation.x, ctrl.orientation.y, ctrl.orientation.z, ctrl.orientation.w = quat
            ctrl.orientation_mode = InteractiveMarkerControl.FIXED
            ctrl.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
            marker.controls.append(ctrl)
        self.server.insert(marker)
        # Register separately: some Jazzy releases use a non-reentrant server lock.
        self.server.setCallback(marker.name, self.marker_feedback)
        self.server.applyChanges()

    def update_marker(self, *_):
        if len(self.targets) == 3:
            self.server.setPose('ik_goal', self.target_pose()); self.server.applyChanges()

    def marker_feedback(self, feedback):
        if feedback.event_type not in (InteractiveMarkerFeedback.POSE_UPDATE, InteractiveMarkerFeedback.MOUSE_UP):
            return
        p = feedback.pose.position
        xyz = (p.x, p.y, 0. if self.planar else p.z)
        released = feedback.event_type == InteractiveMarkerFeedback.MOUSE_UP
        # Defer Qt and server changes until the feedback callback releases its lock.
        C.QTimer.singleShot(0, lambda: self.handle_marker(xyz, released))

    def handle_marker(self, xyz, released):
        if not all(math.isfinite(v) and abs(v) <= 5. for v in xyz):
            self.update_marker(); return
        for spin, v in zip(self.targets, xyz):
            old = spin.blockSignals(True); spin.setValue(v); spin.blockSignals(old)
        if released:
            self.update_marker()
            if self.auto.isChecked(): self.solve()

    def set_busy(self, busy):
        self.solve_btn.setEnabled(not busy)
        for spin, slider in zip(self.inputs, self.sliders):
            spin.setEnabled(not busy); slider.setEnabled(not busy)

    def solve(self):
        if self.ik_pending is not None: return
        if not self.ik_client.service_is_ready() or not self.fk_client.service_is_ready():
            self.status.setText('Waiting for MoveIt /compute_ik and /compute_fk. Check Zenoh and move_group.'); return
        self.ik_target = self.goal()
        req = GetPositionIK.Request(); ik = req.ik_request
        ik.group_name = 'arm'; ik.ik_link_name = self.tip
        ik.robot_state = self.state(self.values()); ik.avoid_collisions = False
        ik.pose_stamped.header.frame_id = 'base_link'; ik.pose_stamped.pose = self.target_pose()
        ik.timeout.sec = 1
        self.set_busy(True); self.status.setText('Solving position-only IK ...')
        self.ik_phase = 'ik'; self.ik_deadline = time.monotonic() + 5.
        self.ik_pending = self.ik_client.call_async(req); self.ik_pending.add_done_callback(self.on_ik)

    def finish_ik(self, message):
        self.ik_pending = None; self.ik_phase = None; self.set_busy(False); self.status.setText(message)

    def on_ik(self, future):
        if future is not self.ik_pending: return
        try:
            result = future.result()
            if result.error_code.val != MoveItErrorCodes.SUCCESS:
                raise ValueError(f'No solution (MoveIt code {result.error_code.val}). Try another seed or target.')
            js = result.solution.joint_state
            returned = dict(zip(js.name, js.position))
            values = [returned[n] for n in self.names]
            if not all(math.isfinite(q) and lo-1e-8 <= q <= hi+1e-8 for q,(lo,hi) in zip(values,self.limits)):
                raise ValueError('Solver returned invalid joint values.')
            self.ik_solution = values
            self.ik_phase = 'verify'; self.ik_deadline = time.monotonic() + 3.
            self.ik_pending = self.fk_client.call_async(self.fk_request(values))
            self.ik_pending.add_done_callback(self.verify_ik)
        except Exception as exc:
            self.finish_ik(str(exc))

    def verify_ik(self, future):
        if future is not self.ik_pending: return
        try:
            result = future.result()
            if result.error_code.val != MoveItErrorCodes.SUCCESS or not result.pose_stamped:
                raise ValueError('IK solution FK verification failed.')
            p = result.pose_stamped[0].pose.position
            error = math.dist((p.x,p.y,p.z), self.ik_target)
            if not math.isfinite(error) or error > .001:
                raise ValueError(f'Position error {error:.6f} m exceeds 1 mm. Pose not applied.')
            if math.dist(self.goal(), self.ik_target) > 1e-5:
                raise ValueError('Target changed during computation. Solve again.')
            for spin, q, rotary in zip(self.inputs, self.ik_solution, self.rotary):
                spin.setValue(math.degrees(q) if rotary else q)
            self.finish_ik(f'IK success. Position error: {error*1000:.4f} mm. Virtual joint state updated.')
        except Exception as exc:
            self.finish_ik(str(exc))

    def check_timeout(self):
        now = time.monotonic()
        if self.fk_pending is not None and now > self.fk_deadline:
            old = self.fk_pending; self.fk_pending = None
            self.fk_client.remove_pending_request(old); old.cancel()
            self.fk_label.setText('FK response timed out. Check move_group and Zenoh.')
        if self.ik_pending is not None and now > self.ik_deadline:
            old = self.ik_pending; client = self.ik_client if self.ik_phase == 'ik' else self.fk_client
            self.finish_ik('Service timed out. Check move_group and Zenoh.'); client.remove_pending_request(old); old.cancel()


def main():
    if len(sys.argv) != 2: raise SystemExit('Usage: kinematics_gui.py <URDF path>')
    path = Path(sys.argv[1]); rclpy.init(args=[])
    app = W.QApplication([sys.argv[0]])
    node = Node('kinematics_lab'); executor = SingleThreadedExecutor(); executor.add_node(node)
    gui = KinematicsLab(node, path); gui.show()
    timer = C.QTimer(); timer.timeout.connect(lambda: executor.spin_once(timeout_sec=0.) if rclpy.ok() else app.quit()); timer.start(5)
    try:
        app.exec_()
    except KeyboardInterrupt:
        pass
    finally:
        timer.stop(); gui.server.shutdown(); executor.remove_node(node); executor.shutdown(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
