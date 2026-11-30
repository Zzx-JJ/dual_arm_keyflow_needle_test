#!/usr/bin/env python3
"""Voice-started two-point workflow with no needle connection or needle actions."""
import argparse
import copy
from pathlib import Path
import sys
import time

from runtime import ROOT, Fault
from plan import build_plan, read_json, save_json, review_template, require_review
from teaching import load_points
from dwell_sequence import DwellSequence, validate_dwell_config
from speech_io import add_speech_arguments, validate_speech_arguments, speech_session


def inputs(args):
    config = copy.deepcopy(read_json(args.config))
    config.pop('needle', None)
    config.pop('needle_start', None)
    config['dwell'] = validate_dwell_config(read_json(args.dwell_config))
    return config


def live_run(plan, review, out, start_gate=None, speaker=None):
    require_review(plan, review)
    if not sys.stdin.isatty():
        raise Fault('实机运行需要交互终端')
    print('本轮不连接ID2/ID3：两个右臂任务位均保持5秒，然后沿原悬停位回程。')
    print('两句力阈值提示为固定演示播报；撑皮仍按1rad角度稳定判定，传感器界面仅显示数据。')
    if input('确认已取下针、刺手静止、双臂在初始位、押手0rad、路径间隙及急停可用；输入 START：').strip() != 'START':
        raise Fault('未开始')
    from devices import Motor
    session = DwellSequence(plan, out)
    session.start_gate, session.announcer = start_gate, speaker
    started, failed = False, True
    try:
        save_json(session.dir/'plan.json', plan)
        save_json(session.dir/'review.json', review)
        session.connect_arms(check_frames=True)
        session.home_verified()
        session.motor_factory = lambda: Motor(session.c)
        started = True
        session.operate()
        failed = False
    except BaseException as exc:
        session.event('aborted', error=str(exc))
        raise
    finally:
        session.close(fault=started and failed)
        print(f'日志目录：{session.dir}')


def main(argv=None):
    parser = argparse.ArgumentParser(description='两点不扎针保持5秒流程；默认离线检查')
    parser.add_argument('command', nargs='?', default='check', choices=('check', 'demo', 'run', 'probe'))
    parser.add_argument('--live', action='store_true')
    parser.add_argument('--config', type=Path, default=ROOT/'hardware_config.json')
    parser.add_argument('--recipe', type=Path, default=ROOT/'recipe.json')
    parser.add_argument('--points', type=Path, default=ROOT/'points.py')
    parser.add_argument('--dwell-config', type=Path, default=ROOT/'dwell_config.json')
    parser.add_argument('--review', type=Path)
    parser.add_argument('--out', type=Path)
    # Reject old commands explicitly instead of silently accepting stale needle state.
    parser.add_argument('--prepared-log', type=Path, help=argparse.SUPPRESS)
    parser.add_argument('--needle-config', type=Path, help=argparse.SUPPRESS)
    parser.add_argument('--usb-timeout-ms', type=int, help=argparse.SUPPRESS)
    parser.add_argument('--auto-prepare', action='store_true', help=argparse.SUPPRESS)
    add_speech_arguments(parser)
    args = parser.parse_args(argv)
    if (args.command == 'probe' or args.prepared_log is not None or args.needle_config is not None
            or args.usb_timeout_ms is not None or args.auto_prepare):
        raise Fault('当前完整流程已停用刺手；请去掉原装针记录、USB-CAN参数和自动装针选项')
    validate_speech_arguments(args)
    if args.live and args.command != 'run':
        raise Fault('--live仅用于run')
    if (args.fixed_dialogue or args.voice_start or args.speak) and args.command not in ('demo', 'run'):
        raise Fault('语音仅用于demo/run')
    config = inputs(args)
    if args.command == 'demo':
        from simulation import run_demo
        out = args.out or ROOT/'logs'/f'dwell_demo_{time.time_ns()}'
        with speech_session(args) as (gate, speaker):
            run_demo(config, out, count=2, auto=gate is None, start_gate=gate,
                     announcer=speaker, sequence_factory=DwellSequence)
        print(f'不扎针离线演练完成，未访问机械臂、押手或刺手。日志：{out}')
        return
    recipe = load_points(args.points, read_json(args.recipe))
    if len(recipe['points']) != 2:
        raise Fault('本轮流程需要两个任务点')
    plan = build_plan(recipe, config)
    if args.command == 'check':
        out = args.out or ROOT/'logs'/f'dwell_plan_{time.time_ns()}'
        out.mkdir(parents=True, exist_ok=False)
        save_json(out/'plan.json', plan)
        save_json(out/'review.template.json', review_template(plan))
        print(f'离线检查通过：右臂两点均保持5秒，无刺手连接。计划：{plan["plan_sha256"]}')
        print(f'新计划及验证模板：{out}；旧计划记录不能代替本版本的验证。')
        return
    if not args.live or args.review is None:
        raise Fault('实机需要run --live --review 当前有效记录；可先运行demo/check')
    review = read_json(args.review)
    require_review(plan, review)
    if not sys.stdin.isatty():
        raise Fault('实机需要交互终端')
    with speech_session(args) as (gate, speaker):
        live_run(plan, review, args.out or ROOT/'logs'/f'dwell_run_{time.time_ns()}', gate, speaker)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\n已请求停止；不会自动回程。', file=sys.stderr)
        raise SystemExit(130)
    except Exception as exc:
        print(f'流程停止：{exc}', file=sys.stderr)
        raise SystemExit(1)
