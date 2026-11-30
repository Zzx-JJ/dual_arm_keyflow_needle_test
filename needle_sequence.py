"""Two-point phantom workflow: keep the needle clamped and retract at both points."""
import math
import time

from runtime import Fault
from sequence import Sequence
from needle_zdt import ZdtController, SimulatedTransport


def validate_needle_config(c):
    if c.get('schema_version') != 1 or c.get('interface') not in ('canalystii', 'socketcan'):
        raise Fault('刺手配置需要 v1 和 canalystii/socketcan 接口')
    if c.get('bitrate') != 1000000:
        raise Fault('当前 Qt 原工程使用 1 Mbps；请勿猜测其他波特率')
    if type(c.get('device')) is not int or c['device'] < 0:
        raise Fault('USB-CAN 设备序号无效')
    if c['interface'] == 'canalystii' and (type(c.get('channel')) is not int or c['channel'] not in (0, 1)):
        raise Fault('CANalyst-II 需要明确指定单个通道 0 或 1')
    if c['interface'] == 'socketcan' and (not isinstance(c.get('channel'), str) or not c['channel']):
        raise Fault('SocketCAN 需要明确的接口名')
    for name in ('mm_per_motor_degree', 'ready_z_mm', 'lift_speed_mm_s', 'z_tolerance_mm',
                 'reply_timeout_s', 'move_timeout_s', 'clamp_timeout_s'):
        v = c.get(name)
        if type(v) not in (int, float) or not math.isfinite(v) or v <= 0:
            raise Fault(f'刺手参数 {name} 需要有限正数')
    if c['ready_z_mm'] != 40 or c['mm_per_motor_degree'] != .004674989:
        raise Fault('本流程固定工作坐标 40 mm 和当前 UI 齿轮换算；改变需重新标定')
    if not 1 <= c['lift_speed_mm_s'] <= 12 or c['z_tolerance_mm'] > .03:
        raise Fault('抬针速度/到位容差超出当前 UI 范围')
    if c['reply_timeout_s'] > .3 or c['move_timeout_s'] > 60 or c['clamp_timeout_s'] > 6:
        raise Fault('刺手反馈/运动超时不得超过当前 UI 上限')
    if (c.get('final_action') != 'hold_40_clamped_after_both_arms_home'
            or type(c.get('final_z_mm')) not in (int, float) or c['final_z_mm'] != 40):
        raise Fault('需要两点均回抬40mm，双臂归位后保持40mm/夹针，不再移动刺手')
    if (type(c.get('second_right_retreat_speed_percent')) is not int
            or c['second_right_retreat_speed_percent'] != 2):
        raise Fault('第二点回抬后右臂退至悬停位需要 2% 速度')
    if len(c.get('points', [])) != 2:
        raise Fault('当前刺手流程仅支持两个任务点')
    for index, p in enumerate(c['points']):
        for name in ('depth_mm', 'first_depth_mm', 'first_speed_mm_s', 'first_time_s', 'second_speed_mm_s'):
            v = p.get(name)
            if type(v) not in (int, float) or not math.isfinite(v) or v <= 0:
                raise Fault(f'第 {index+1} 点 {name} 需要有限正数')
        if not 0 < p['first_depth_mm'] <= p['depth_mm'] <= c['ready_z_mm']-1:
            raise Fault('刺手第一段深度不得超过总深度，总深度需保留 1 mm 余量')
        if not (1 <= p['first_speed_mm_s'] <= 20 and 1 <= p['second_speed_mm_s'] <= 8
                and .1 <= p['first_time_s'] <= 10):
            raise Fault('扎针速度/时间超出 UI 专用范围')
        a = 600 * 6 * c['mm_per_motor_degree']
        d, v = p['first_depth_mm'], p['first_speed_mm_s']
        minimum = 2*math.sqrt(d/a) if d <= v*v/a else d/v+v/a
        if p['first_time_s'] < minimum:
            raise Fault('第一段时间不足以完成当前梯形运动')
        if p.get('after_insertion') != 'lift_40':
            raise Fault('两个点均需保持夹针并回抬40mm，禁止松夹留针')
    return c


class NeedleSequence(Sequence):
    def __init__(self, plan, directory, transport_factory=None, auto_prepare=False):
        validate_needle_config(plan['config']['needle'])
        if len(plan['points']) != 2:
            raise Fault('自动刺手流程需要且仅支持两个点')
        if auto_prepare and not plan['recipe'].get('simulation_only'):
            raise Fault('实机禁止自动代替首次装针确认')
        super().__init__(plan, directory)
        self.transport_factory = transport_factory
        self.auto_prepare = auto_prepare
        self.needle, self.last_needle_check = None, 0.
        self.press_ramping = False
        self.load_command = None

    def needle_pump(self):
        # The controller calls this during CAN transactions; do not recursively start
        # another transaction while matching replies from its single receive queue.
        # Motor.initialize intentionally waits with check_motor=False until its
        # first feedback is read and target is set. A nested needle CAN poll must
        # not turn the press watchdog on before that handshake has completed.
        ready = self.motor is not None and self.motor.target is not None
        Sequence.pump(self, check_motor=ready)

    def pump(self, check_motor=True):
        super().pump(check_motor)
        if (check_motor and not self.press_ramping and self.needle is not None and self.needle.initialized
                and time.monotonic()-self.last_needle_check >= .1):
            self.needle.check_hold()
            self.last_needle_check = time.monotonic()

    def motor_move(self, target, speed):
        # Do not insert synchronous CAN round trips into the existing press-motor
        # 20ms target ramp: it advances a fixed increment each loop. Check the idle
        # needle before/after instead; all original arm/press monitoring stays active.
        if self.needle is not None:
            self.needle.check_hold()
        self.press_ramping = True
        try:
            super().motor_move(target, speed)
        finally:
            self.press_ramping = False
        if self.needle is not None:
            self.needle.check_hold()
            self.last_needle_check = time.monotonic()

    def make_needle_controller(self, transport):
        return ZdtController(transport, self.c['needle'], self.needle_pump, self.event)

    def joint_to_record(self, side, record, speed):
        # Select the speed before move(), so the staged gate and actual command
        # show the same value. Other point/arm/home segments retain recipe speeds.
        if side == 'right' and self.point_index == 2 and self.phase == 'right_retreat_hover':
            speed = self.c['needle']['second_right_retreat_speed_percent']
        return super().joint_to_record(side, record, speed)

    def load_action(self, command):
        """A typed c/u command authorizes exactly that one loading motion."""
        if command not in ('c', 'u'):
            raise Fault('无效装针动作')
        self.load_command = command
        try:
            if command == 'c':
                self.needle.clamp()
            else:
                self.needle.lift()
        finally:
            self.load_command = None

    def prepare_sequence(self):
        self.phase = 'needle_initialize'
        self.fixed_arms = {side: self.recipe['home'][side]['state'] for side in ('left', 'right')}
        resume = self.c.get('needle_start')
        if resume:
            from auto_needle_flow import prepared_manifest
            from needle_cycle_test import check_prepared_record
            if resume.get('mode') != 'prepared' or resume.get('usb_timeout_ms') not in (50, 100):
                raise Fault('无效装针接续模式')
            if prepared_manifest(resume['prepared_log']) != resume['record_sha256']:
                raise Fault('装针记录在生成计划后发生变化；禁止接续')
            check_prepared_record(resume['prepared_log'], self.c['needle'],
                                  live=not self.recipe.get('simulation_only', False))
        if self.recipe.get('simulation_only'):
            transport = self.transport_factory() if self.transport_factory else SimulatedTransport()
        elif self.transport_factory is not None:
            transport = self.transport_factory()
        else:
            raise Fault('未显式提供实机 CAN transport')
        self.needle = self.make_needle_controller(transport)
        if resume:
            from needle_cycle_test import adopt_prepared
            self.phase = 'needle_adopt_prepared'
            adopt_prepared(self.needle)
            self.event('needle_load_confirmed', id2_ready_z_mm=40., source='prepared_log',
                       prepared_log=resume['prepared_log'], usb_timeout_ms=resume['usb_timeout_ms'])
            self.home_verified()
            self.phase = 'start'
            return True
        self.needle.initialize()
        self.phase = 'needle_load'
        self.announce('请装针，夹针后抬至四十毫米。')
        if self.auto_prepare:
            self.needle.clamp()
            self.needle.lift()
            self.needle.ready()
            self.event('simulated_needle_load_confirmation')
        else:
            while True:
                value = self.terminal('初始位装针菜单：c + Enter 夹针；u + Enter 抬至工作坐标 40 mm；'
                                      's + Enter 查看；直接 Enter 确认装针完成。操作前将手移开机构。',
                                      accepted=('', 'c', 'u', 's'))
                if value in ('c', 'u'):
                    self.load_action(value)
                elif value == 's':
                    print(f'ID2 工作坐标 {self.needle.z_mm():.3f} mm；ID3 {self.needle.position(3):.2f} 度')
                else:
                    try:
                        self.needle.ready()
                    except Fault as exc:
                        self.event('needle_load_not_ready', error=str(exc))
                        print(str(exc))
                        continue
                    self.event('needle_load_confirmed', id2_ready_z_mm=40.)
                    break
        self.home_verified()
        self.phase = 'start'
        return True

    def needle_at_point(self, entry, index):
        if index not in (1, 2):
            raise Fault('刺手任务序号无效')
        if not all(self.idle(side) for side in ('left', 'right')):
            raise Fault('扎针前双臂未静止')
        self.phase = 'needle_insert'
        self.announce(f'右手到{entry["name"]}，开始扎针。')
        self.event('needle_point_started', index=index)
        self.needle.insert(self.c['needle']['points'][index-1])
        self.phase = 'needle_first_lift' if index == 1 else 'needle_second_lift'
        self.announce('扎针完成，刺手回抬。')
        self.needle.lift()
        self.needle.ready()
        self.event('needle_retreat_permitted', basis='id2_at_40_clamp_closed', index=index)

    def finish_sequence(self):
        self.home_verified()
        self.phase = 'needle_final_ready'
        # Read-only verification: both axes must remain at the last point's
        # verified ready state. No lift, release, zeroing or return motion here.
        self.needle.ready()
        self.event('needle_final_ready_complete', working_z_mm=self.c['needle']['final_z_mm'], clamp='closed')

    def close(self, fault=False):
        try:
            if self.needle is not None:
                self.needle.stop()
        finally:
            try:
                if self.needle is not None:
                    self.needle.close()
            finally:
                super().close(fault)
