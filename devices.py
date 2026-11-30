"""Local arm/motor adapters. No force sensor or old task imports."""
import sys
import time
from pathlib import Path
import numpy as np
from runtime import Fault, transform, angle
VENDOR = str(Path(__file__).resolve().parent / 'vendor')
if VENDOR not in sys.path: sys.path.insert(0, VENDOR)

class Arm:
    sdk_initialized = False

    def __init__(self, cfg, check_frames=False):
        from Robotic_Arm.rm_robot_interface import RoboticArm, rm_thread_mode_e
        self.cfg = cfg
        self.robot = RoboticArm(rm_thread_mode_e.RM_DUAL_MODE_E) if not Arm.sdk_initialized else RoboticArm()
        Arm.sdk_initialized = True
        self.connected = False
        h = self.robot.rm_create_robot_arm(cfg['ip'], cfg['port'])
        if h is None or h.id <= 0:
            raise Fault(f"Connection failed: {cfg['ip']}")
        self.connected = True
        try:
            if check_frames:
                self.verify_frames()
        except BaseException:
            self.close()
            raise

    @staticmethod
    def ok(result, operation):
        if result != 0:
            raise Fault(f'{operation}: SDK error {result}')

    def frames(self):
        rc, tool = self.robot.rm_get_current_tool_frame()
        self.ok(rc, 'read tool')
        rc, world = self.robot.rm_get_current_work_frame()
        self.ok(rc, 'read work frame')
        return {'tool': tool, 'work': world}

    def verify_frames(self):
        f = self.frames()
        if f['tool']['name'] != self.cfg['tool'] or f['work']['name'] != 'World':
            raise Fault('Select configured tool and World on controller before running')
        a, b = transform(f['tool']['pose']), transform(self.cfg['tool_pose_m_rad'])
        if np.linalg.norm(a[:3,3]-b[:3,3]) > .0001 or angle(a[:3,:3].T@b[:3,:3]) > .002:
            raise Fault('Controller tool offset differs from recorded calibration')
        W = transform(f['work']['pose'])
        if np.linalg.norm(W[:3,3]) > 1e-6 or angle(W[:3,:3]) > 1e-5:
            raise Fault('World frame is not the expected identity base frame')

    def state(self):
        rc, s = self.robot.rm_get_current_arm_state()
        self.ok(rc, 'read state')
        if np.shape(s.get('pose')) != (6,) or np.shape(s.get('joint')) != (7,) or not np.isfinite(s['pose'] + s['joint']).all():
            raise Fault('Invalid arm state')
        errors = s.get('err', {}).get('err')
        if not isinstance(errors, list) or any(str(v) not in ('0', '0x0', '0x0000') for v in errors):
            raise Fault(f'Controller fault: {errors}')
        return s

    def check_workspace(self, xyz):
        lo, hi = self.cfg['workspace_min_m'], self.cfg['workspace_max_m']
        if lo is None or hi is None or np.any(np.array(xyz)<lo) or np.any(np.array(xyz)>hi):
            raise Fault(f'Cartesian target outside configured workspace: {xyz}')

    def linear(self, target, speed):
        self.check_workspace(target[:3])
        self.ok(self.robot.rm_movel([float(x) for x in target], int(speed), 0, 0, 0), 'movel')

    def joint(self, target, speed):
        self.ok(self.robot.rm_movej(list(target), int(speed), 0, 0, 0), 'movej')

    def stop(self, hard=False):
        op = self.robot.rm_set_arm_stop if hard else self.robot.rm_set_arm_slow_stop
        self.ok(op(), 'stop')

    def close(self):
        if self.connected:
            self.robot.rm_delete_robot_arm()
            self.connected = False

class Motor:
    def __init__(self, c):
        from dm_motor import SkinStretchController
        self.c, self.target = c, None
        self.driver = SkinStretchController(c['serial']['motor_port'], baudrate=c['serial']['baud'],
                    pos_min=c['motor']['open_limit_rad'], pos_max=c['motor']['close_limit_rad'])

    def initialize(self, pump):
        d = self.driver
        d.switch_to_mit_mode()
        d.enable()
        d.last_rx_time = 0.
        deadline = time.monotonic()+2.
        while time.monotonic()<deadline:
            d.send_mit(0., 0., 0.)
            pump(check_motor=False)
            d.update_feedback()
            if d.last_rx_time:
                self.target = d.status['pos']
                self.tick()
                return
        raise Fault('No initial motor feedback')

    def tick(self):
        d, c = self.driver, self.c['motor']
        d.update_feedback()
        s = d.status
        if s['pos'] is None or time.monotonic()-d.last_rx_time > self.c['serial']['motor_timeout_s']:
            raise Fault('Motor feedback stale')
        if not np.isfinite([s['pos'], s['vel'], s['torque']]).all():
            raise Fault('Invalid motor feedback')
        if s['err'] not in (0,1) or abs(s['torque']) >= c['max_torque_nm']:
            raise Fault('Motor status/torque fault')
        if not c['open_limit_rad']-c['position_margin_rad'] <= s['pos'] <= c['close_limit_rad']+c['position_margin_rad']:
            raise Fault('Motor position outside limits')
        if self.target is not None:
            d.send_mit(c['kp'], c['kd'], self.target)

    def close(self):
        try:
            self.driver.disable()
        finally:
            self.driver.ser.close()
