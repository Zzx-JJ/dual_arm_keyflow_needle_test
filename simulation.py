"""Exercise the same fixed-point sequence/motor logic against explicit fake devices."""
import copy
from contextlib import ExitStack
import time
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from runtime import Fault
from plan import build_plan, template, save_json
from sequence import Sequence


def demo_inputs(config, count=3):
    c = copy.deepcopy(config)
    for arm in c['arms'].values():
        arm['workspace_min_m'] = [-2., -2., -2.]
        arm['workspace_max_m'] = [2., 2., 2.]
    c['serial'].update(motor_port='SIM_MOTOR')
    r = template(count)
    r['simulation_only'] = True
    for entry, name in zip(r['points'], ('鹤顶穴', '血海穴')):
        entry['name'] = name
    def record(side, pose, press):
        return {'state': {'joint': [0.] * 7, 'pose': pose, 'err': {'err': ['0']}},
                'frames': {'tool': {'name': c['arms'][side]['tool'], 'pose': c['arms'][side]['tool_pose_m_rad']},
                           'work': {'name': 'World', 'pose': [0.] * 6}},
                'operator_reference': {'press_rad': press, 'stage_mm': 40, 'source': 'SIMULATION'}}
    for side in ('left', 'right'):
        r['home'][side] = record(side, [.1, -.2 if side == 'left' else .2, .5, 0., 0., 0.], 0.)
    for index, entry in enumerate(r['points']):
        for side in ('left', 'right'):
            entry[side] = record(side, [.3 + index * .02, 0., .2, 0., 0., 0.], 9.)
            entry[side]['state']['joint'][0] = float(index + 1) * (1 if side == 'left' else -1)
            entry[side + '_hover'] = copy.deepcopy(entry[side])
            entry[side + '_hover']['state']['pose'][2] += .08
            entry[side + '_hover']['state']['joint'][1] = 2.
    return r, c


def run_demo(config, directory, count=3, auto=False, fault=None, start_gate=None, announcer=None,
             sequence_factory=None):
    if auto and start_gate is not None:
        raise Fault('语音演练不能自动代替每点退针 Enter')
    recipe, config = demo_inputs(config, count)
    plan = build_plan(recipe, config)
    s = (sequence_factory or Sequence)(plan, directory)
    s.start_gate, s.announcer = start_gate, announcer
    save_json(s.dir / 'plan.json', plan)
    commands, counter = [], [100.]

    def clock():
        counter[0] += .001
        return counter[0]

    class FakeArm:
        def __init__(self, side):
            self.side = side
            self.s = copy.deepcopy(recipe['home'][side]['state'])
            self.robot = SimpleNamespace(rm_get_arm_current_trajectory=lambda: {'return_code': 0, 'trajectory_type': 0})
        def state(self):
            if fault == 'arm_feedback' and s.phase == 'right_target':
                raise Fault('Injected arm feedback failure')
            return copy.deepcopy(self.s)
        def linear(self, pose, speed):
            commands.append((s.point_index, s.phase, self.side, 'movel', list(pose)))
            if fault == 'sdk_error' and s.phase == 'right_transfer':
                self.ok(-1, 'movel')
            self.s['pose'] = list(pose)
        def joint(self, joints, speed):
            commands.append((s.point_index, s.phase, self.side, 'movej', list(joints)))
            if fault == 'sdk_error' and s.phase == 'right_hover':
                self.ok(-1, 'movej')
            if s.phase.endswith('_hover'):
                record = recipe['points'][s.point_index-1][self.side + '_hover']
            elif s.phase.endswith('_target'):
                record = recipe['points'][s.point_index-1][self.side]
            else:
                record = recipe['home'][self.side]
            self.s = copy.deepcopy(record['state'])
            if fault == 'left_target_pose_mismatch' and s.phase == 'left_target':
                self.s['pose'][0] += .01
            if fault == 'right_home_mismatch' and s.phase == 'right_home':
                self.s['pose'][0] += .01
        def stop(self, hard=False):
            commands.append((s.point_index, s.phase, self.side, 'stop', hard))
        def close(self):
            pass
        @staticmethod
        def ok(rc, operation):
            if rc != 0:
                raise Fault(f'{operation}: SDK error {rc}')

    class FakeMotor:
        def __init__(self):
            self.target = 0.
            self.last_endpoint = None
            self.driver = SimpleNamespace(status={'pos': 0., 'vel': 0., 'torque': 0., 'err': 1}, last_rx_time=0.)
        def initialize(self, pump):
            commands.append((0, s.phase, 'motor', 'enable', 0.))
            self.tick()
        def tick(self):
            if self.target in (0., recipe['freeze']['target_rad'], 9.) and self.target != self.last_endpoint:
                commands.append((s.point_index, s.phase, 'motor', 'endpoint', self.target))
                self.last_endpoint = self.target
            if fault == 'motor_torque' and s.phase == 'stretch_to_angle':
                raise Fault('Injected motor torque limit')
            if fault == 'motor_drift' and s.phase == 'right_target':
                self.driver.status['pos'] = self.target + .5
            elif fault == 'motor_stuck' and s.phase == 'stretch_to_angle':
                self.driver.status['pos'] = 9.
            else:
                self.driver.status['pos'] = self.target
            self.driver.status['vel'] = .2 if ((fault == 'freeze_velocity' and s.phase == 'verify_freeze') or
                                               (fault == 'motor_unstable_on_close' and s.phase == 'close_at_home')) else 0.
            if fault == 'motor_stale' and s.phase == 'wait_retracted':
                raise Fault('Injected stale motor feedback')
            self.driver.last_rx_time = clock()
        def close(self):
            commands.append((s.point_index, s.phase, 'motor', 'disable', self.target))

    s.arms = {side: FakeArm(side) for side in ('left', 'right')}
    if fault == 'initial_not_home':
        s.arms['left'].s['joint'][0] += 2.
    s.motor_factory = FakeMotor
    if auto:
        def confirm(*args, **kwargs):
            s.pump(check_motor=s.motor is not None)
            if fault == 'operator_timeout' and s.phase == 'wait_retracted':
                raise Fault('Injected operator timeout')
            s.event('simulated_operator_confirmation')
        s.terminal = confirm
    failed = True
    try:
        with ExitStack() as stack:
            if auto:
                stack.enter_context(patch.object(time, 'monotonic', clock))
                def advance(seconds):
                    counter[0] += seconds
                stack.enter_context(patch.object(time, 'sleep', advance))
            s.operate()
            failed = False
    except BaseException as exc:
        s.event('aborted', error=str(exc))
        raise
    finally:
        s.close(fault=failed)
        save_json(s.dir / 'fake_commands.json', commands)
    return s.dir
