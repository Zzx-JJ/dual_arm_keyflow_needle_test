"""Two/three-point sequence with manual defaults and optional needle-control hooks."""
import os
import select
import sys
import termios
import time
import numpy as np
from runtime import Fault, angle, transform
from session_base import Session


class Sequence(Session):
    def __init__(self, plan, directory):
        super().__init__(plan['config'], directory)
        self.plan, self.recipe = plan, plan['recipe']
        self.frozen = None
        self.frozen_since = None
        self.fixed_arms = {}
        self.point_index = 0
        self.motor_factory = None
        self.start_gate = None
        self.announcer = None

    def announce(self, text):
        """Queue informational audio only; never wait for playback in the control loop."""
        if self.announcer is not None:
            self.event('speech_queued', text=text, point=self.point_index)
            self.announcer.say(text)

    def pump(self, check_motor=True):
        super().pump(check_motor)
        for side, state in self.states.items():
            errors = state.get('err', {}).get('err')
            if not isinstance(errors, list) or any(str(e) not in ('0', '0x0', '0x0000') for e in errors):
                raise Fault(f'{side}: 控制器错误状态缺失/异常')
        if self.motor is not None and check_motor:
            status = self.motor.driver.status
            if not np.isfinite([status['pos'], status['vel'], status['torque']]).all():
                raise Fault('电机反馈包含无效值')
            if self.frozen is not None:
                if abs(status['pos'] - self.frozen) > self.recipe['freeze']['position_tolerance_rad']:
                    raise Fault('电机偏离冻结位置')
                if time.monotonic() - self.frozen_since > self.c['motor']['max_hold_seconds']:
                    raise Fault('押手保持总时间超限；不会自动退臂')
        for side, saved in self.fixed_arms.items():
            if not self.at_state(side, saved):
                raise Fault(f'{side}: 应保持不动的机械臂发生位移')

    def at_state(self, side, saved):
        current = self.states[side]
        A, B = transform(current['pose']), transform(saved['pose'])
        c = self.c['motion']
        return (np.max(np.abs(np.array(current['joint']) - saved['joint'])) <= c['joint_tolerance_deg']
                and np.linalg.norm(A[:3, 3] - B[:3, 3]) <= c['position_tolerance_m']
                and angle(A[:3, :3].T @ B[:3, :3]) <= c['rotation_tolerance_rad'])

    def home_verified(self):
        for side in ('left', 'right'):
            if not self.at_state(side, self.recipe['home'][side]['state']) or not self.idle(side):
                raise Fault(f'{side}: 未处于已采集初始位/尚未停止；不自动寻找初始位')
        self.event('both_arms_home_verified', point=self.point_index)

    def terminal(self, prompt, accepted=('',), timeout=None):
        if not sys.stdin.isatty():
            raise Fault('按键运行需要交互终端；不接受管道自动回车')
        fd = sys.stdin.fileno()
        # Discard Enter pressed during motion or queued for an earlier point.
        termios.tcflush(fd, termios.TCIFLUSH)
        print(prompt + '\n[Enter 确认；q + Enter 中止；Ctrl+C 随时请求停止]', flush=True)
        end = time.monotonic() + (timeout or self.c['motor']['max_hold_seconds'])
        buffer = b''
        while time.monotonic() < end:
            self.pump()
            if select.select([fd], [], [], 0)[0]:
                chunk = os.read(fd, 4096)
                if not chunk:
                    raise Fault('终端断开；没有获得退针确认')
                buffer += chunk
                if b'\n' in buffer:
                    value = buffer.split(b'\n', 1)[0].decode('utf-8').strip()
                    if value not in accepted:
                        raise Fault('操作员中止/输入无效')
                    self.event('operator_confirmation', point=self.point_index,
                               meaning='needle_fully_retracted' if self.phase == 'wait_retracted' else 'start_unloaded')
                    return value
        raise Fault('等待确认超时；不会自动继续或回初始位')

    def remember_fixed(self, side):
        self.fixed_arms[side] = {k: list(self.states[side][k]) for k in ('pose', 'joint')}

    def joint_to_record(self, side, record, speed):
        self.move(side, record['state']['joint'], speed, joint=True)
        # The joint-only completion check can precede TCP settling. Require three
        # fresh monitored samples satisfying the full tolerance and idle state.
        deadline = time.monotonic() + self.c['motion']['timeout_s']
        stable = 0
        while time.monotonic() < deadline:
            self.pump()
            stable = stable + 1 if self.at_state(side, record['state']) and self.idle(side) else 0
            if stable >= 3:
                self.event('joint_and_tcp_arrival_verified', side=side, target=record['state'])
                return
        self.event('arrival_verification_timeout', side=side, target=record['state'], actual=self.states.get(side))
        raise Fault(f'{side}: 等待关节、TCP 和静止状态稳定超时；停止')

    def motor_move(self, target, speed):
        super().motor_move(target, speed)
        cfg = self.recipe['freeze']
        deadline, last_rx, since, count = time.monotonic()+5., None, None, 0
        while time.monotonic() < deadline:
            self.pump()
            d = self.motor.driver
            if d.last_rx_time == last_rx:
                continue
            last_rx = d.last_rx_time
            good = (abs(d.status['pos']-target) <= cfg['position_tolerance_rad'] and
                    abs(d.status['vel']) <= cfg['velocity_tolerance_rad_s'])
            now = time.monotonic()
            since = (now if since is None else since) if good else None
            count = count+1 if good else 0
            if since is not None and count >= self.c['motor']['ready_frames'] and now-since >= cfg['stable_seconds']:
                self.event('motor_arrival_verified', target_rad=target, actual_rad=d.status['pos'])
                return
        raise Fault(f'电机在目标 {target:g} rad 未稳定；停止')

    def stretch_and_freeze(self):
        self.phase = 'stretch_to_angle'
        cfg = self.recipe['freeze']
        target = cfg['target_rad']
        self.motor_move(target, self.c['motor']['open_speed_rad_s'])
        self.phase = 'verify_freeze'
        # Keep the configured target, rather than replacing it
        # with whichever measured angle happened to cross a force threshold.
        self.motor.target = target
        end = time.monotonic() + cfg['timeout_s']
        since, last_motor, hits = None, -1, 0
        while time.monotonic() < end:
            self.pump()
            d = self.motor.driver
            if d.last_rx_time == last_motor:
                continue
            last_motor = d.last_rx_time
            good = (abs(d.status['pos'] - target) <= cfg['position_tolerance_rad']
                    and abs(d.status['vel']) <= cfg['velocity_tolerance_rad_s'])
            now = time.monotonic()
            since = (now if since is None else since) if good else None
            hits = hits + 1 if good else 0
            if since is not None and hits >= self.c['motor']['ready_frames'] and now - since >= cfg['stable_seconds']:
                self.frozen, self.frozen_since = target, now
                self.event('motor_frozen_verified', target_rad=target, actual_rad=d.status['pos'])
                return
        raise Fault('电机未在目标角度稳定冻结；右臂禁止下降')

    def prepare_sequence(self):
        """Optional device preparation at home; True also supplies the start confirmation."""
        return False

    def finish_sequence(self):
        """Optional device reset after both arms are home, before completion is emitted."""
        pass

    def needle_at_point(self, entry, index):
        """Default/manual behavior; automatic needle control overrides this hook."""
        self.phase = 'wait_retracted'
        self.event('needle_ui_ready', index=index)
        rehearsal = self.recipe.get('simulation_only') or getattr(self, 'empty_bench', False)
        instruction = '等待确认' if rehearsal else '请开始扎针'
        self.announce(f'右手到{entry["name"]}，{instruction}。')
        if self.recipe.get('simulation_only'):
            self.terminal(f'第 {index} 个模拟点到位。按 Enter 模拟退针完成；不要操作真实刺手。')
        else:
            self.terminal(f'第 {index}/{len(self.plan["points"])} 点已到位。操作刺手 UI；完全退针后按 Enter。')

    def left_arrival_text(self, entry, rehearsal):
        action = '展开押手' if rehearsal else '开始撑皮'
        return f'左手到{entry["name"]}，{action}。'

    def stretch_complete_text(self, rehearsal):
        return '押手展开完成。' if rehearsal else '撑皮完成。'

    def operate(self):
        """Fixed taught points; no tactile sensor, contact baseline, or old task."""
        self.phase = 'start'
        self.pump(check_motor=False)
        self.home_verified()
        prepared = self.prepare_sequence()
        if self.start_gate is None:
            if not prepared:
                self.terminal('确认两臂在初始位、押手空载为 0 rad、刺手已完全退针。按 Enter 启动。')
        else:
            # Only this initial gate can be replaced by speech. Point-level
            # retraction confirmations always continue through terminal().
            listener = getattr(self.start_gate, 'listener', self.start_gate)
            self.event('voice_start_waiting', phrase=getattr(listener, 'phrase', None),
                       command_grammar=getattr(listener, 'command_grammar', None))
            self.start_gate.wait(self.pump, self.event)
            self.event('operator_confirmation', point=0,
                       meaning=getattr(self.start_gate, 'confirmation_meaning', 'start_by_voice'))
        self.pump(check_motor=False)
        self.home_verified()
        rehearsal = self.recipe.get('simulation_only') or getattr(self, 'empty_bench', False)
        if rehearsal:
            self.announce(getattr(self, 'start_announcement', '扎针治疗开始。'))
        self.fixed_arms = {s: self.recipe['home'][s]['state'] for s in ('left', 'right')}
        self.motor = self.motor_factory()
        self.motor.initialize(self.pump)
        self.pump()
        if abs(self.motor.driver.status['pos']) > .12:
            raise Fault('当前电机不在 0 rad；停止，不自动归零')
        for index, entry in enumerate(self.plan['points'], 1):
            self.point_index = index
            self.home_verified()
            self.phase = 'close_at_home'
            self.event('point_started', index=index, name=entry['name'])
            self.motor_move(9., self.c['motor']['close_speed_rad_s'])
            self.phase = 'left_hover'
            self.fixed_arms.pop('left', None)
            self.joint_to_record('left', entry['left_hover'], self.recipe['speed']['travel'])
            self.phase = 'left_target'
            self.joint_to_record('left', entry['left'], self.recipe['speed']['descent'])
            self.remember_fixed('left')
            self.event('left_at_taught_point')
            self.announce(self.left_arrival_text(entry, rehearsal))
            self.stretch_and_freeze()
            if self.frozen is None:
                raise Fault('缺少冻结完成信号')
            self.announce(self.stretch_complete_text(rehearsal))
            self.fixed_arms.pop('right', None)
            self.phase = 'right_hover'
            self.joint_to_record('right', entry['right_hover'], self.recipe['speed']['travel'])
            self.phase = 'right_target'
            self.joint_to_record('right', entry['right'], self.recipe['speed']['descent'])
            self.remember_fixed('right')
            self.needle_at_point(entry, index)
            self.fixed_arms.pop('right', None)
            self.phase = 'right_retreat_hover'
            self.joint_to_record('right', entry['right_hover'], self.recipe['speed']['retreat'])
            self.phase = 'right_home'
            self.joint_to_record('right', self.recipe['home']['right'], self.recipe['speed']['home'])
            if not self.at_state('right', self.recipe['home']['right']['state']) or not self.idle('right'):
                raise Fault('右臂未确认回初始位；左臂禁止撤离')
            self.fixed_arms['right'] = self.recipe['home']['right']['state']
            self.announce('右手已归位。')
            self.fixed_arms.pop('left', None)
            self.phase = 'left_retreat_hover'
            self.joint_to_record('left', entry['left_hover'], self.recipe['speed']['retreat'])
            self.phase = 'left_home'
            self.joint_to_record('left', self.recipe['home']['left'], self.recipe['speed']['home'])
            self.home_verified()
            self.fixed_arms['left'] = self.recipe['home']['left']['state']
            self.announce('左手已归位。')
            # Hold the configured angle through both retreats, until both arms are home.
            self.frozen = self.frozen_since = None
            self.phase = 'open_at_home'
            self.motor_move(0., self.c['motor']['open_speed_rad_s'])
            self.event('point_complete_at_home_open', index=index)
        self.finish_sequence()
        self.phase = 'complete'
        self.announce(getattr(self, 'completion_announcement', '流程完成。'))
        self.event('sequence_complete', points=len(self.plan['points']), motor_target_rad=0.)
