#!/usr/bin/env python3
"""Unloaded automatic rehearsal gated on the same-plan staged bench record."""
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


def check_stage(plan, directory):
    recorded = read_json(directory/'plan.json')
    if recorded.get('plan_sha256') != plan['plan_sha256']:
        raise Fault('逐段测试记录与当前点位、配置或代码不一致；需重新逐段测试')
    events = [json.loads(line) for line in (directory/'events.jsonl').read_text().splitlines()]
    points = len(plan['points'])
    if (any(event.get('event') == 'aborted' for event in events) or
            sum(event.get('event') == 'sequence_complete' and event.get('points') == points for event in events) != 1 or
            sum(event.get('event') == 'point_complete_at_home_open' for event in events) != points or
            sum(event.get('event') == 'stage_gate' for event in events) != points*11 or
            sum(event.get('event') == 'joint_and_tcp_arrival_verified' for event in events) != points*8 or
            sum(event.get('event') == 'motor_arrival_verified' for event in events) != points*3 or
            sum(event.get('event') == 'motor_frozen_verified' for event in events) != points or
            not events or events[-1].get('event') != 'sequence_complete'):
        raise Fault('逐段测试记录不完整或曾中止；禁止自动演练')


class AutoEmptyBench(Sequence):
    empty_bench = True

    def terminal(self, prompt, accepted=('',), timeout=None):
        if self.phase == 'wait_retracted':
            prompt = (f'第 {self.point_index} 点空载到位，针必须始终完全退出；'
                      '确认安全后继续自动回程。')
        return super().terminal(prompt, accepted=accepted, timeout=timeout)


def main(argv=None):
    parser = argparse.ArgumentParser(description='已完成逐段测试后的空载自动演练；默认预览')
    parser.add_argument('--stage-log', type=Path, required=True)
    parser.add_argument('--live', action='store_true')
    parser.add_argument('--out', type=Path)
    add_speech_arguments(parser)
    args = parser.parse_args(argv)
    validate_speech_arguments(args)
    config = read_json(ROOT/'hardware_config.json')
    recipe = load_points(ROOT/'points.py', read_json(ROOT/'recipe.json'))
    plan = build_plan(recipe, config)
    if recipe.get('simulation_only'):
        raise Fault('模拟点位不能用于实机')
    check_stage(plan, args.stage_log)
    print(json.dumps({'live': args.live, 'point_count': len(plan['points']),
                      'plan_sha256': plan['plan_sha256'], 'stage_log': str(args.stage_log),
                      'limitations': plan['limitations']}, ensure_ascii=False, indent=2))
    if not args.live:
        print('仅预览，未连接设备或发送运动。')
        return
    if not sys.stdin.isatty():
        raise Fault('实机演练需要交互终端')
    if args.voice_start or args.fixed_dialogue:
        print('语音启动前请确认：仿体移开、针完全退出、无人进入运动范围且急停可用。')
    elif input('确认仿体移开、针完全退出、无人进入运动范围且急停可用；输入 START：').strip() != 'START':
        raise Fault('未开始')
    with speech_session(args) as (gate, speaker):
        run_bench(plan, config, args.out, gate, speaker)


def run_bench(plan, config, out=None, start_gate=None, announcer=None):
    directory = out or ROOT/'logs'/f'auto_empty_bench_{time.time_ns()}'
    s = AutoEmptyBench(plan, directory)
    s.start_gate, s.announcer = start_gate, announcer
    started, failed = False, True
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
        s.close(fault=started and failed)
        print(f'日志目录：{directory}')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\n已中断并尝试停止；不会自动退针或回位。', file=sys.stderr)
        raise SystemExit(130)
    except Exception as exc:
        print(f'\n测试停止：{exc}', file=sys.stderr)
        raise SystemExit(1)
