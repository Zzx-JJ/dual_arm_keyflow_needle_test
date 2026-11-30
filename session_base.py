"""Local monitored motion primitives; no contact, vision, or tactile dependencies."""
import json
import time
from pathlib import Path
import numpy as np
from runtime import Fault, angle, transform

class Session:
    def __init__(self, config, directory):
        self.c, self.dir = config, Path(directory)
        self.dir.mkdir(parents=True, exist_ok=False)
        self.log = (self.dir/'events.jsonl').open('x', encoding='utf-8')
        self.arms, self.motor, self.states = {}, None, {}
        self.phase, self.last_log = 'setup', 0.

    def pump(self, check_motor=True):
        start = time.monotonic()
        if self.motor is not None and check_motor:
            self.motor.tick()
        for side, arm in self.arms.items():
            self.states[side] = arm.state()
        if time.monotonic() - self.last_log >= .1:
            self.event('sample', arm_states=self.states,
                       motor=None if self.motor is None else self.motor.driver.status)
            self.last_log = time.monotonic()
        time.sleep(max(0., self.c['motion']['period_s'] - (time.monotonic() - start)))

    def close(self, fault=False):
        if fault:
            for side, arm in self.arms.items():
                try:
                    arm.stop(hard=True)
                except Exception as exc:
                    self.event('stop_failed', side=side, error=str(exc))
        if self.motor is not None:
            try:
                self.motor.close()
            except Exception as exc:
                self.event('motor_cleanup_failed', error=str(exc))
        for arm in self.arms.values():
            try:
                arm.close()
            except Exception as exc:
                self.event('arm_cleanup_failed', error=str(exc))
        self.log.close()

    def event(self, event, **data):
        self.log.write(json.dumps({'event':event,'phase':self.phase,'time_ns':time.time_ns(),
                                  'monotonic':time.monotonic(),**data},ensure_ascii=False)+'\n')
        self.log.flush()
        if event != 'sample':
            print(f'[{self.phase}] {event}',flush=True)

    def connect_arms(self, check_frames=True, sides=('left', 'right')):
        from devices import Arm
        connected = []
        try:
            for side in sides:
                if side not in ('left', 'right'):
                    raise Fault(f'Invalid arm side: {side}')
                self.arms[side] = Arm(self.c['arms'][side], check_frames)
                connected.append(side)
            self.pump()
        except BaseException:
            for side in connected:
                try:
                    self.arms[side].close()
                except BaseException:
                    pass
                self.arms.pop(side, None)
            raise

    def idle(self, side):
        d = self.arms[side].robot.rm_get_arm_current_trajectory()
        self.arms[side].ok(d['return_code'],'read trajectory')
        return d['trajectory_type']==0

    def move(self, side, target, speed, joint=False):
        arm, cfg = self.arms[side], self.c['motion']
        if joint:
            arm.joint(target,speed)
        else:
            arm.linear(target,speed)
        self.event('motion_sent',side=side,target=list(target),speed_percent=speed,joint=joint)
        deadline = time.monotonic()+cfg['timeout_s']
        stable = 0
        while time.monotonic()<deadline:
            self.pump()
            s = self.states[side]
            if joint:
                reached = np.max(np.abs(np.array(s['joint'])-target)) <= cfg['joint_tolerance_deg']
            else:
                A, B = transform(s['pose']), transform(target)
                reached = (np.linalg.norm(A[:3,3]-B[:3,3])<=cfg['position_tolerance_m'] and
                           angle(A[:3,:3].T@B[:3,:3])<=cfg['rotation_tolerance_rad'])
            stable = stable+1 if reached and self.idle(side) else 0
            if stable>=3:
                return True
        raise Fault(f'{side}: motion timeout')

    def motor_move(self, target, speed):
        if not self.c['motor']['open_limit_rad'] <= target <= self.c['motor']['close_limit_rad']:
            raise Fault('Motor target out of range')
        command = self.motor.driver.status['pos']
        deadline = time.monotonic()+abs(target-command)/speed+8
        last_rx, stable = 0., 0
        while time.monotonic()<deadline:
            # No unbounded elapsed-time jump after slow SDK calls.
            command += np.clip(target-command,-speed*self.c['motion']['period_s'],speed*self.c['motion']['period_s'])
            self.motor.target = float(command)
            self.pump()
            d = self.motor.driver
            if d.last_rx_time != last_rx:
                stable = stable+1 if abs(command-target)<1e-6 and abs(d.status['pos']-target)<=.12 else 0
                last_rx = d.last_rx_time
            if stable>=5:
                return
        raise Fault('Motor movement timeout')
