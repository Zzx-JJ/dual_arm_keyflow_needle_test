#!/usr/bin/env python3
"""Compatibility CLI for the no-needle hold flow; old needle library code is paused."""
import argparse
import copy
import hashlib
import sys
import time
from pathlib import Path

from runtime import ROOT, Fault
from plan import read_json, save_json, build_plan, review_template, require_review
from teaching import load_points
from speech_io import add_speech_arguments, validate_speech_arguments, speech_session
from needle_sequence import NeedleSequence, validate_needle_config
from needle_zdt import PythonCanTransport, ZdtController


def prepared_manifest(directory):
    directory = Path(directory).resolve()
    return {name: hashlib.sha256((directory/name).read_bytes()).hexdigest()
            for name in ('needle_config.json', 'result.json', 'events.jsonl')}


def inputs(args):
    config = copy.deepcopy(read_json(args.config))
    config['needle'] = validate_needle_config(read_json(args.needle_config))
    prepared = getattr(args, 'prepared_log', None)
    usb_wait = getattr(args, 'usb_timeout_ms', 50)
    if prepared is not None:
        from needle_cycle_test import check_prepared_record
        check_prepared_record(prepared, config['needle'])
        config['needle_start'] = {'mode': 'prepared', 'prepared_log': str(prepared.resolve()),
                                  'record_sha256': prepared_manifest(prepared),
                                  'usb_timeout_ms': usb_wait}
    elif usb_wait != 50:
        raise Fault('100ms USB等待仅用于明确指定 --prepared-log 的接续模式')
    return config


def live_run(plan, review, out, start_gate=None, speaker=None):
    # Same existing live review gate, now also binding the new needle config in plan.config.
    require_review(plan, review)
    if not sys.stdin.isatty():
        raise Fault('实机需要交互终端，首次装针不得用管道或自动回车代替')
    resumed = plan['config'].get('needle_start', {}).get('mode') == 'prepared'
    if resumed:
        print('本轮接续已完成装针：必须仍为40mm/夹针0度；装针后未断电、清零、重新初始化或改变坐标参考。')
        print('不再初始化、装针或松夹；双臂须在初始位，沿用已验证空行程场景。')
    else:
        print('本轮：手动恢复ID2工作零位、ID3机械初始位；初始化将把ID3当前位设零并张开。')
    depths = [p['depth_mm'] for p in plan['config']['needle']['points']]
    print(f'第一点扎{depths[0]:g}mm后回抬40mm；第二点扎{depths[1]:g}mm后同样保持夹针并回抬40mm；'
          '第二点右臂以2%退至悬停位；双臂归位后ID2/ID3不再移动，保持40mm/夹针0度。')
    print('请核对实际配置；40mm为已有工作坐标，位置反馈不独立检测针尖脱离；回程路径需事先验证。')
    if input('确认仿体测试准备及运动范围、独立急停，输入 START：').strip() != 'START':
        raise Fault('未开始')
    from devices import Motor
    usb_wait = plan['config'].get('needle_start', {}).get('usb_timeout_ms', 50)
    s = NeedleSequence(plan, out, transport_factory=lambda: PythonCanTransport(
        plan['config']['needle'], usb_timeout_ms=usb_wait))
    s.start_gate, s.announcer = start_gate, speaker
    started, failed = False, True
    try:
        save_json(s.dir/'plan.json', plan)
        save_json(s.dir/'review.json', review)
        s.connect_arms(check_frames=True)
        s.home_verified()
        s.motor_factory = lambda: Motor(s.c)
        started = True
        s.operate()
        failed = False
    except BaseException as exc:
        s.event('aborted', error=str(exc))
        raise
    finally:
        s.close(fault=started and failed)
        print(f'日志目录：{s.dir}')


def _legacy_needle_main(argv=None):
    parser = argparse.ArgumentParser(description='仿体两点刺手流程；默认仅离线检查，不连接设备')
    parser.add_argument('command', nargs='?', default='check', choices=('check', 'demo', 'probe', 'run'))
    parser.add_argument('--live', action='store_true')
    parser.add_argument('--auto-prepare', action='store_true', help='仅demo：模拟一次夹针、抬40mm和装针确认')
    parser.add_argument('--config', type=Path, default=ROOT/'hardware_config.json')
    parser.add_argument('--recipe', type=Path, default=ROOT/'recipe.json')
    parser.add_argument('--points', type=Path, default=ROOT/'points.py')
    parser.add_argument('--needle-config', type=Path, default=ROOT/'needle_config.json')
    parser.add_argument('--review', type=Path)
    parser.add_argument('--prepared-log', type=Path, help='接续已成功装针记录；不重新初始化/夹针/抬针')
    parser.add_argument('--usb-timeout-ms', type=int, choices=(50, 100), default=50,
                        help='接续模式USB等待；不改变电机回复期限或增加重试')
    parser.add_argument('--out', type=Path)
    add_speech_arguments(parser)
    args = parser.parse_args(argv)
    if args.prepared_log is not None and args.command not in ('check', 'run'):
        raise Fault('--prepared-log 仅用于 check/run')
    validate_speech_arguments(args)
    if args.auto_prepare and args.command != 'demo':
        raise Fault('--auto-prepare 仅用于不连接设备的 demo')
    if args.live and args.command not in ('probe', 'run'):
        raise Fault('--live 仅用于 probe/run')
    if (args.fixed_dialogue or args.voice_start or args.speak) and args.command not in ('demo', 'run'):
        raise Fault('语音仅用于 demo/run')
    config = inputs(args)
    if args.command == 'demo':
        from simulation import run_demo
        out = args.out or ROOT/'logs'/f'needle_demo_{time.time_ns()}'
        factory = lambda p, d: NeedleSequence(p, d, auto_prepare=args.auto_prepare)
        with speech_session(args) as (gate, speaker):
            run_demo(config, out, count=2, auto=args.auto_prepare and gate is None, start_gate=gate,
                     announcer=speaker, sequence_factory=factory)
        print(f'自动刺手离线演练完成，无设备访问。日志：{out}')
        return
    if args.command == 'probe':
        print(f'指定 CAN 后端：{config["needle"]["interface"]}，通道：{config["needle"]["channel"]}')
        if not args.live:
            print('仅预览，未打开 CAN。加 --live 只发送 0x36 位置和 0x3A 状态查询，不使能、不初始化、不运动。')
            return
        transport = PythonCanTransport(config['needle'])
        try:
            n = ZdtController(transport, config['needle'])
            for address in (2, 3):
                print(f'ID{address}: position_deg={n.position(address):.3f}, '
                      f'status=0x{n.status(address, require_enabled=False):02X}')
        finally:
            transport.close()
        return
    recipe = load_points(args.points, read_json(args.recipe))
    if len(recipe['points']) != 2:
        raise Fault('刺手流程需要两个已采集任务点')
    plan = build_plan(recipe, config)
    if args.command == 'check':
        out = args.out or ROOT/'logs'/f'needle_plan_{time.time_ns()}'
        out.mkdir(parents=True, exist_ok=False)
        save_json(out/'plan.json', plan)
        save_json(out/'review.template.json', review_template(plan))
        print(f'结构与参数检查通过，未连接设备。当前计划：{plan["plan_sha256"]}')
        for index, p in enumerate(config['needle']['points'], 1):
            print(f'第{index}点：深度{p["depth_mm"]:g}mm；第一段{p["first_depth_mm"]:g}mm，'
                  f'{p["first_speed_mm_s"]:g}mm/s，{p["first_time_s"]:g}s；第二段{p["second_speed_mm_s"]:g}mm/s；'
                  f'后续{p["after_insertion"]}')
        print('两个点扎针后均保持夹针并回抬40mm；第二点右臂以2%退至悬停位；'
              '双臂回初始位并完成原押手复位后，ID2/ID3保持40mm/夹针0度，不再移动。')
        print(f'计划/现有审核模板：{out}。软件检查不证明USB-CAN兼容、参考坐标准确或留针回程安全。')
        return
    if not args.live or args.review is None:
        raise Fault('实机需要 run --live --review 当前有效记录；先用 demo/check/probe')
    review = read_json(args.review)
    require_review(plan, review)  # Fail before audio initialization or any connection.
    if not sys.stdin.isatty():
        raise Fault('实机需要交互终端')
    with speech_session(args) as (gate, speaker):
        live_run(plan, review, args.out or ROOT/'logs'/f'needle_run_{time.time_ns()}', gate, speaker)


def main(argv=None):
    # Paused on 2026-11-11: standard run/demo/check must never open needle CAN.
    # Original implementation is retained for explicit future restoration only.
    from auto_dwell_flow import main as dwell_main
    return dwell_main(argv)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\n已中止并尝试停止；不会自动退针、松夹或回位。', file=sys.stderr)
        raise SystemExit(130)
    except Exception as exc:
        print(f'流程停止：{exc}', file=sys.stderr)
        raise SystemExit(1)
