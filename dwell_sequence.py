"""No needle I/O: monitored five-second hold at each taught right-arm point."""
import math
import time

from runtime import Fault
from sequence import Sequence


def validate_dwell_config(config):
    if config.get('schema_version') != 1 or config.get('mode') != 'no_needle_dwell':
        raise Fault('需要不扎针、到位保持模式的配置')
    seconds = config.get('hold_seconds')
    if type(seconds) not in (int, float) or not math.isfinite(seconds) or seconds != 5.:
        raise Fault('本轮两个任务点均固定保持5秒')
    if config.get('second_right_retreat_speed_percent') != 2:
        raise Fault('保留第二点右臂以2%退至悬停位')
    if config.get('speech_mode') != 'fixed_demo_not_force_control':
        raise Fault('阈值播报必须明确为固定演示台词，不可作为力反馈控制依据')
    for field in ('start_text', 'end_text', 'left_arrival_text', 'stretch_complete_text'):
        if not isinstance(config.get(field), str) or not config[field].strip():
            raise Fault(f'缺少播报文本：{field}')
    return config


class DwellSequence(Sequence):
    empty_bench = True

    def __init__(self, plan, directory):
        self.dwell = validate_dwell_config(plan['config']['dwell'])
        if plan['recipe']['freeze']['target_rad'] != 1.:
            raise Fault('本轮撑皮完成条件保留为1 rad角度稳定，不使用力阈值判定')
        if 'needle' in plan['config'] or 'needle_start' in plan['config']:
            raise Fault('保持流程禁止携带刺手初始化或接续配置')
        super().__init__(plan, directory)
        self.start_announcement = self.dwell['start_text']
        self.completion_announcement = self.dwell['end_text']

    def prepare_sequence(self):
        self.event('needle_actuation_disabled', motor_ids=[2, 3], needle_connection=False)
        self.event('force_voice_demo', semantics='fixed_demo_not_force_control',
                   normal_text=self.dwell['left_arrival_text'],
                   transverse_text=self.dwell['stretch_complete_text'])
        self.event('dwell_speech_demo', start_text=self.start_announcement,
                   point_text='开始扎针', end_text=self.completion_announcement,
                   actual_action='stationary_hold_5_seconds', needle_connection=False)
        return False

    def left_arrival_text(self, entry, rehearsal):
        return f'左手到{entry["name"]}。{self.dwell["left_arrival_text"]}。'

    def stretch_complete_text(self, rehearsal):
        return self.dwell['stretch_complete_text'] + '。'

    def needle_at_point(self, entry, index):
        self.phase = 'right_dwell'
        self.pump()
        if not all(self.idle(side) for side in ('left', 'right')):
            raise Fault('两臂未静止，禁止开始到位保持')
        duration = self.dwell['hold_seconds']
        self.announce(f'右手到{entry["name"]}，开始扎针。')
        started = time.monotonic()
        self.event('right_dwell_started', index=index, seconds=duration, name=entry['name'])
        while time.monotonic() - started < duration:
            # Keep SDK, press feedback, fixed-arm and freeze monitoring active.
            self.pump()
            if not all(self.idle(side) for side in ('left', 'right')):
                raise Fault('保持期间机械臂出现运动；停止，不自动回程')
        self.event('right_dwell_complete', index=index, elapsed_s=time.monotonic()-started,
                   needle_connection=False)

    def joint_to_record(self, side, record, speed):
        if side == 'right' and self.point_index == 2 and self.phase == 'right_retreat_hover':
            speed = self.dwell['second_right_retreat_speed_percent']
        return super().joint_to_record(side, record, speed)
