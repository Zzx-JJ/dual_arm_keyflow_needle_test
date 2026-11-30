#!/usr/bin/env python3
"""Default offline demo; live capture is read-only; run requires reviewed plan."""
import argparse
import copy
import json
import math
import sys
import time
from pathlib import Path
from runtime import ROOT, Fault
from plan import (read_json, save_json, template, build_plan, review_template,
                  require_review, check_hover, record_ok)
from teaching import export_points, load_points
from speech_io import add_speech_arguments, speech_session, validate_speech_arguments


def live_run(plan, review, directory, start_gate=None, announcer=None):
    # Complete all file/config checks before touching any controller or serial port.
    require_review(plan, review)
    if not sys.stdin.isatty():
        raise Fault('实机执行需要交互终端')
    from devices import Motor
    from sequence import Sequence
    s = Sequence(plan, directory)
    s.start_gate, s.announcer = start_gate, announcer
    save_json(s.dir / 'plan.json', plan)
    save_json(s.dir / 'review.json', review)
    if start_gate is not None or announcer is not None:
        s.event('interaction_config', voice_start=start_gate is not None,
                speech=announcer is not None, retraction_confirmation='terminal_enter',
                point_mapping='fixed_taught_points_no_llm_mapping')
    failed, started = True, False
    try:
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
        s.close(fault=failed and started)


def main(argv=None):
    parser = argparse.ArgumentParser(description='双臂多点按键流程：默认离线，刺手机构由原 UI 控制')
    parser.add_argument('command', nargs='?', default='demo', choices=('init', 'state', 'capture', 'capture-hover', 'hover-info', 'export', 'check', 'demo', 'run'))
    parser.add_argument('--recipe', type=Path, default=ROOT / 'recipe.json')
    parser.add_argument('--config', type=Path, default=ROOT / 'hardware_config.json')
    parser.add_argument('--points', type=Path, default=ROOT / 'points.py', help='可编辑的关节角/TCP 常量文件')
    parser.add_argument('--count', type=int, choices=(2, 3), default=3)
    parser.add_argument('--slot', choices=('home', '1', '2', '3'))
    parser.add_argument('--side', choices=('both', 'left', 'right'), default='both')
    parser.add_argument('--press-rad', type=float, help='采集时人工记录的押手读数，不会命令电机')
    parser.add_argument('--stage-mm', type=float, help='采集时人工记录的滑台读数，不会命令滑台')
    parser.add_argument('--live', action='store_true')
    parser.add_argument('--auto', action='store_true', help='仅 demo：自动模拟每次 Enter')
    parser.add_argument('--review', type=Path)
    parser.add_argument('--replace-hover', action='store_true', help='明确允许覆盖已采集的悬停位')
    parser.add_argument('--out', type=Path)
    add_speech_arguments(parser)
    args = parser.parse_args(argv)
    validate_speech_arguments(args)
    if (args.voice_start or args.fixed_dialogue or args.speak) and args.command not in ('demo', 'run'):
        raise Fault('语音启动/播报仅用于 demo 或 run')
    if (args.voice_start or args.fixed_dialogue) and args.auto:
        raise Fault('语音演练保留每点 Enter，不能与 --auto 同用')
    if args.auto and args.command != 'demo':
        raise Fault('--auto 只能用于离线 demo')
    if args.live and args.command not in ('state', 'capture', 'capture-hover', 'run'):
        raise Fault('--live 仅用于 state/capture/capture-hover/run')
    if args.command == 'init':
        if args.recipe.exists() or args.config.exists() or args.points.exists():
            raise Fault('文件已存在；不会覆盖已有点位或参数')
        c = read_json(ROOT / 'hardware_defaults.json')
        c['serial']['motor_port'] = 'FILL_MOTOR_BY_ID'
        recipe = template(args.count)
        save_json(args.recipe, recipe)
        save_json(args.config, c)
        args.points.write_text(export_points(recipe), encoding='utf-8')
        print('已创建点位模板与硬件参数副本。未使用历史关节角。')
        return
    config_path = args.config
    if args.command == 'demo' and not config_path.exists():
        config_path = ROOT / 'hardware_defaults.json'
    c = read_json(config_path)
    if args.command == 'demo':
        from simulation import run_demo
        out = args.out or ROOT / 'logs' / f'demo_{time.time_ns()}'
        with speech_session(args) as (gate, speaker):
            run_demo(c, out, args.count, args.auto, start_gate=gate, announcer=speaker)
        print(f'离线演练完成，无硬件访问。日志：{out}')
        return
    if args.command == 'state':
        if not args.live:
            raise Fault('读取实机状态需要 state --live')
        from capture import capture
        sides = ('left', 'right') if args.side == 'both' else (args.side,)
        output = capture(c, sides)
        out = args.out or ROOT / 'logs' / f'read_state_{time.time_ns()}'
        out.mkdir(parents=True, exist_ok=False)
        save_json(out / 'arm_states.json', output)
        print(json.dumps(output, ensure_ascii=False, indent=2))
        print(f'只读状态已保存：{out / "arm_states.json"}；点位文件未修改。')
        return
    r = read_json(args.recipe)
    if args.command == 'export':
        args.points.write_text(export_points(r), encoding='utf-8')
        print(f'已导出 {args.points}')
        return
    if args.points.exists():
        r = load_points(args.points, r)
    if args.command == 'hover-info':
        info = []
        for index, point in enumerate(r['points'], 1):
            for side in ('left', 'right'):
                record_ok(point[side], side, c)
                pose = list(point[side]['state']['pose'])
                pose[2] += r['hover_height_m']
                info.append({'point': index, 'side': side, 'world_hover_pose_m_rad': pose,
                             'captured': point.get(side+'_hover') is not None})
        print(json.dumps(info, ensure_ascii=False, indent=2))
        print('仅计算端点，不控制设备、不检查路径或碰撞。')
        return
    if args.command == 'capture-hover':
        if not args.live or args.slot not in ('1', '2', '3') or args.side not in ('left', 'right'):
            raise Fault('悬停只读采集需要 --live --slot 1|2|3 --side left|right')
        if r.get('simulation_only') or int(args.slot) > len(r['points']):
            raise Fault('不能采集模拟或不存在的任务点')
        index, side = int(args.slot)-1, args.side
        point = r['points'][index]
        if point.get(side+'_hover') is not None and not args.replace_hover:
            raise Fault('已有悬停位；需要显式 --replace-hover 才能覆盖')
        record_ok(point[side], side, c)
        from capture import capture
        record = capture(c, (side,))[side]
        geometry = check_hover(record, point[side], side, c, r['hover_height_m'])
        raw = read_json(args.recipe)
        out = args.out or ROOT / 'logs' / f'capture_hover_{time.time_ns()}'
        out.mkdir(parents=True, exist_ok=False)
        save_json(out / 'hover_state.json', record)
        save_json(out / 'recipe_before.json', raw)
        if args.points.exists():
            (out / 'points_before.py').write_bytes(args.points.read_bytes())
        updated = copy.deepcopy(r)
        updated['points'][index][side+'_hover'] = record
        args.points.write_text(export_points(updated), encoding='utf-8')
        save_json(args.recipe, updated)
        name = f'{side.upper()}_HOVER_{index+1}'
        print(f'{name} = {record["state"]["joint"]!r}')
        print(f'{name}_POSE = {record["state"]["pose"]!r}')
        print('相对任务点的位移（米）及姿态差（弧度）：' + json.dumps(geometry, ensure_ascii=False))
        if (abs(geometry['height_error_from_nominal_m']) > .001 or
                geometry['horizontal_offset_m'] > .001 or geometry['rotation_difference_rad'] > .015):
            print('提示：采集点与任务点正上方 8 cm 有偏差，请核对是否符合预期。')
        print(f'已保存到 {args.points} 和 {args.recipe}；修改前备份：{out}。')
        return
    if args.command == 'capture':
        if not args.live or args.slot is None:
            raise Fault('只读采集需 --live --slot home|1|2|3')
        if r.get('simulation_only'):
            raise Fault('不能把实物采集写入模拟点位文件')
        if args.press_rad is not None and (not math.isfinite(args.press_rad) or not 0 <= args.press_rad <= 9):
            raise Fault('--press-rad 如填写，需为实际读数 0..9')
        if args.stage_mm is not None and not math.isfinite(args.stage_mm):
            raise Fault('--stage-mm 如填写，需为实际有限读数')
        if args.slot == 'home' and args.side != 'both':
            raise Fault('初始位同时读取两臂')
        if args.slot != 'home' and int(args.slot) > len(r['points']):
            raise Fault('点位序号超过配置数量')
        from capture import capture
        sides = ('left', 'right') if args.side == 'both' else (args.side,)
        output = capture(c, sides, args.press_rad, args.stage_mm)
        out = args.out or ROOT / 'logs' / f'capture_{time.time_ns()}'
        out.mkdir(parents=True, exist_ok=False)
        save_json(out / 'arm_states.json', output)
        save_json(out / 'recipe_before.json', r)
        updated = copy.deepcopy(r)
        destination = updated['home'] if args.slot == 'home' else updated['points'][int(args.slot) - 1]
        destination.update(output)
        save_json(args.recipe, updated)
        text = export_points(updated)
        args.points.write_text(text, encoding='utf-8')
        label = 'INIT' if args.slot == 'home' else f'TARGET_{args.slot}'
        for side, record in output.items():
            print(f'{side.upper()}_{label} = {record["state"]["joint"]!r}')
            print(f'{side.upper()}_{label}_POSE = {record["state"]["pose"]!r}')
        print(f'只读采集完成：{args.slot}/{args.side}；保存：{out}。未访问押手/刺手串口。')
        return
    plan = build_plan(r, c)
    if args.command == 'check':
        out = args.out or ROOT / 'logs' / f'plan_{time.time_ns()}'
        out.mkdir(parents=True, exist_ok=False)
        save_json(out / 'plan.json', plan)
        save_json(out / 'review.template.json', review_template(plan))
        print(f'数据结构/端点检查通过。尚未检查 IK、全路径碰撞或实机响应。\n计划及验证记录模板：{out}')
        return
    if not args.live or args.review is None:
        raise Fault('实机执行需要 --live --review 已完成验证记录.json；演练请用 demo')
    if str(c['serial']['motor_port']).startswith('FILL_'):
        raise Fault('先核对并填写实际电机串口')
    review = read_json(args.review)
    require_review(plan, review)
    if not sys.stdin.isatty():
        raise Fault('实机执行需要交互终端；每点保留退针 Enter 确认')
    with speech_session(args) as (gate, speaker):
        live_run(plan, review, args.out or ROOT / 'logs' / f'run_{time.time_ns()}', gate, speaker)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('已中止；请求停止和设备清理，不自动回初始位。', file=sys.stderr)
        raise SystemExit(130)
    except Exception as exc:
        print(f'停止：{exc}', file=sys.stderr)
        raise SystemExit(1)
