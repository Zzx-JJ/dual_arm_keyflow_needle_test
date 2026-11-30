#!/usr/bin/env python3
"""Unloaded integrated rehearsal with a fresh operator gate before each motion."""
import argparse
import json
import sys
import time
from pathlib import Path

from devices import Motor
from plan import build_plan, read_json, save_json
from runtime import ROOT, Fault
from sequence import Sequence
from teaching import load_points
from speech_io import add_speech_arguments, speech_session, validate_speech_arguments


class StagedBench(Sequence):
    empty_bench = True

    def announce_arm_step(self):
        point_name = self.plan['points'][self.point_index - 1]['name']
        labels = {
            'left_hover': f'左手去{point_name}悬停点',
            'left_target': f'左手去{point_name}',
            'right_hover': f'右手去{point_name}悬停点',
            'right_target': f'右手去{point_name}',
            'right_retreat_hover': '右手退至悬停位',
            'right_home': '右手准备归位',
            'left_retreat_hover': '左手退至悬停位',
            'left_home': '左手准备归位',
        }
        self.announce(labels[self.phase] + '，回车执行。')

    def move(self, side, target, speed, joint=False):
        if not joint:
            raise Fault('空载分段测试只允许 MoveJ')
        self.event('stage_gate', side=side, phase_name=self.phase,
                   target_joint_deg=list(target), speed=speed)
        if getattr(self, 'announcer', None) is not None:
            self.announce_arm_step()
        self.terminal(f'下一段：{side} 臂 {self.phase}，MoveJ 速度 {speed}。确认空载、路径和急停。')
        return super().move(side, target, speed, joint=joint)

    def motor_move(self, target, speed):
        self.event('stage_gate', device='motor', phase_name=self.phase,
                   target_rad=target, speed_rad_s=speed)
        labels = {'close_at_home': '押手准备闭合', 'stretch_to_angle': '押手准备展开',
                  'open_at_home': '押手准备归零'}
        self.announce(labels[self.phase] + '，回车执行。')
        self.terminal(f'下一段：押手电机 {self.phase}，目标 {target:g} rad，确认空载无阻挡。')
        return super().motor_move(target, speed)

    def terminal(self, prompt, accepted=('',), timeout=None):
        if self.phase == 'wait_retracted':
            prompt = (f'第 {self.point_index} 点空载到位。针必须始终完全退出；'
                      '这是空载测试，不操作刺手进针。确认后继续回程。')
        return super().terminal(prompt, accepted=accepted, timeout=timeout)


def main(argv=None):
    parser = argparse.ArgumentParser(description='两点空载完整流程；每段运动前等待确认，默认仅预览')
    parser.add_argument('--live', action='store_true')
    parser.add_argument('--out', type=Path)
    add_speech_arguments(parser)
    args = parser.parse_args(argv)
    validate_speech_arguments(args)
    c = read_json(ROOT/'hardware_config.json')
    r = load_points(ROOT/'points.py', read_json(ROOT/'recipe.json'))
    plan = build_plan(r, c)
    if r.get('simulation_only'):
        raise Fault('模拟点位不能执行实机')
    print(json.dumps({'point_count': len(plan['points']), 'live': args.live,
                      'motion': plan['motion'], 'limitations': plan['limitations'],
                      'motor_close_rad_s': c['motor']['close_speed_rad_s'],
                      'motor_open_rad_s': c['motor']['open_speed_rad_s'],
                      'plan_sha256': plan['plan_sha256']}, ensure_ascii=False, indent=2))
    if not args.live:
        print('仅预览；未连接硬件，未发送任何命令。')
        return
    if not sys.stdin.isatty():
        raise Fault('空载测试需要交互终端')
    if args.voice_start or args.fixed_dialogue:
        print('语音启动前确认：仿体移开、针完全退出、无人进入运动范围且急停可用；后续每段仍需 Enter。')
    elif input('确认移开仿体、针已完全退出、无人进入运动范围且急停可用；输入 START：').strip() != 'START':
        raise Fault('未开始')
    with speech_session(args) as (gate, speaker):
        run_bench(plan, c, args.out, gate, speaker)


def run_bench(plan, config, out=None, start_gate=None, announcer=None):
    directory = out or ROOT/'logs'/f'staged_bench_{time.time_ns()}'
    s = StagedBench(plan, directory)
    s.start_gate, s.announcer = start_gate, announcer
    failed, started = True, False
    try:
        save_json(s.dir/'plan.json', plan)
        s.connect_arms(check_frames=True)
        s.home_verified()
        s.motor_factory = lambda: Motor(config)
        started = True
        s.operate()
        failed = False
    except BaseException as exc:
        s.event('aborted', error=str(exc))
        raise
    finally:
        s.close(fault=failed and started)
        print(f'日志目录：{directory}')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\n已中断并尝试停止；不自动退针或回位。', file=sys.stderr)
        raise SystemExit(130)
    except Exception as exc:
        print(f'\n测试停止：{exc}', file=sys.stderr)
        raise SystemExit(1)
