#!/usr/bin/env python3
"""Staged ID2/ID3 stroke test, resuming prepared coordinates without reinitializing."""
import argparse
import json
import math
import os
from pathlib import Path
import select
import sys
import termios
import time

from runtime import ROOT, Fault
from plan import read_json, save_json
from needle_sequence import validate_needle_config
from needle_zdt import ZdtController, PythonCanTransport, SimulatedTransport


def check_prepared_record(directory, config, live=True):
    directory = Path(directory)
    recorded = read_json(directory/'needle_config.json')
    result = read_json(directory/'result.json')
    events = [json.loads(line) for line in (directory/'events.jsonl').read_text().splitlines()]
    if recorded != config:
        raise Fault('装针记录的刺手配置与当前配置不一致')
    if (result.get('simulation_only') is not (not live)
            or result.get('clamped_position_verified') is not True
            or any(e.get('event') == 'aborted' for e in events)
            or sum(e.get('event') == 'needle_preparation_complete' for e in events) != 1
            or any(e.get('simulation_only') is not (not live) for e in events)):
        raise Fault('需要对应实物/模拟模式的完整成功装针记录')
    for key, target, tolerance in (('working_z_mm', 40., config['z_tolerance_mm']), ('clamp_deg', 0., 2.)):
        value = result.get(key)
        if type(value) not in (int, float) or not math.isfinite(value) or abs(value-target) > tolerance:
            raise Fault('装针记录的位置不满足夹针/40mm准备条件')
    return result


def adopt_prepared(controller):
    """Read and verify the existing coordinate state. No enable, zero or home commands."""
    if controller.initialized:
        raise Fault('该控制器已初始化；禁止重复接续装针状态')
    last = None
    for _ in range(3):
        controller.status(2)
        controller.status(3)
        z, clamp = controller.z_mm(), controller.position(3)
        if abs(z-40.) > controller.c['z_tolerance_mm'] or abs(clamp) > 2.:
            raise Fault('当前状态不在40mm/夹针位置，禁止接续测试；不自动修复坐标')
        if last is not None and (abs(z-last[0]) > controller.c['z_tolerance_mm']/2
                                  or abs(clamp-last[1]) > 1.):
            raise Fault('接续装针状态期间位置未稳定')
        last = (z, clamp)
        controller.pause(.05)
    controller.initialized, controller.clamped = True, True
    controller.expected = {2: 40./controller.c['mm_per_motor_degree'], 3: 0.}
    controller.ready()
    controller.event('needle_prepared_state_adopted', working_z_mm=z, clamp_deg=clamp,
                     reference_source='previous_preparation_and_operator_continuity_confirmation')


def confirm_step(controller, message):
    if not sys.stdin.isatty():
        raise Fault('分段刺手测试需要交互终端')
    fd = sys.stdin.fileno()
    termios.tcflush(fd, termios.TCIFLUSH)
    print(message+'\nEnter执行本段；q + Enter中止；Ctrl+C中止。', flush=True)
    end, next_check, buffer = time.monotonic()+300, 0., b''
    while time.monotonic() < end:
        if time.monotonic() >= next_check:
            controller.check_hold()
            next_check = time.monotonic()+.1
        if select.select([fd], [], [], .01)[0]:
            chunk = os.read(fd, 4096)
            if not chunk:
                raise Fault('终端断开')
            buffer += chunk
            if b'\n' in buffer:
                if buffer.split(b'\n', 1)[0].strip():
                    raise Fault('操作者中止/输入无效')
                controller.event('needle_stage_confirmation', step=message)
                return
    raise Fault('分段确认等待超时')


def exercise(controller, gate=confirm_step):
    adopt_prepared(controller)
    first, second = (p['depth_mm'] for p in controller.c['points'])
    first_z, second_z = controller.c['ready_z_mm']-first, controller.c['ready_z_mm']-second
    gate(controller, f'第1段：第一点参数，ID2从40mm下行{first:g}mm到工作坐标{first_z:g}mm，夹爪保持夹针。')
    controller.insert(controller.c['points'][0])
    gate(controller, f'第2段：ID2从{first_z:g}mm回抬至工作坐标40mm，夹爪仍保持夹针。')
    controller.lift()
    controller.ready()
    gate(controller, f'第3段：第二点参数，ID2从40mm下行{second:g}mm到工作坐标{second_z:g}mm。')
    controller.insert(controller.c['points'][1])
    gate(controller, f'第4段：ID2从{second_z:g}mm回抬至工作坐标40mm，ID3仍保持夹针；确认回抬行程无阻挡。')
    controller.lift()
    controller.ready()
    result = {'working_z_mm': controller.z_mm(), 'clamp_deg': controller.position(3),
              'arms_connected': False, 'physical_clearance_not_sensed': True}
    controller.event('needle_cycle_test_complete', **result)
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description='接续当前夹针/40mm，逐段测试刺手；默认仅预览')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--live', action='store_true')
    mode.add_argument('--simulate', action='store_true')
    parser.add_argument('--prepared-log', type=Path)
    parser.add_argument('--needle-config', type=Path, default=ROOT/'needle_config.json')
    parser.add_argument('--out', type=Path)
    args = parser.parse_args(argv)
    config = validate_needle_config(read_json(args.needle_config))
    depths = [p['depth_mm'] for p in config['points']]
    print(f'仅测试刺手：{depths[0]:g}mm下行 → 回抬40mm → {depths[1]:g}mm下行 → 回抬40mm；'
          'ID3始终保持夹针，不松夹、不归零。四段各Enter。')
    print('不连接双臂或押手，不重新初始化、清零或寻零。')
    if not (args.live or args.simulate):
        print('仅预览，未连接设备。--simulate为模拟；--live才运动实机。')
        return
    if not sys.stdin.isatty():
        raise Fault('分段测试需要交互终端')
    if args.live:
        if args.prepared_log is None:
            raise Fault('实机需要 --prepared-log 成功装针记录目录')
        check_prepared_record(args.prepared_log, config)
        print('先移开仿体做空行程，针有支撑、人员离开动作范围，独立急停可用。')
        print('确认自该装针测试后未断电、未清零、未重新初始化、未改变坐标参考，仍为夹针/40mm。')
        if input('确认上述条件，输入 START：').strip() != 'START':
            raise Fault('未开始')
    out = args.out or ROOT/'logs'/f'needle_cycle_test_{time.time_ns()}'
    out.mkdir(parents=True, exist_ok=False)
    save_json(out/'needle_config.json', config)
    save_json(out/'context.json', {'simulation_only': not args.live,
                                  'prepared_log': str(args.prepared_log) if args.prepared_log else None})
    with (out/'events.jsonl').open('x', encoding='utf-8') as log:
        def event(name, **data):
            log.write(json.dumps({'event': name, 'time_ns': time.time_ns(),
                                  'simulation_only': not args.live, **data}, ensure_ascii=False)+'\n')
            log.flush()
            print(name, data, flush=True)
        n = None
        try:
            bus = PythonCanTransport(config) if args.live else SimulatedTransport()
            if args.simulate:
                bus.positions.update({2: 40./config['mm_per_motor_degree'], 3: 0.})
                bus.enabled.update((2, 3))
            n = ZdtController(bus, config, event=event)
            result = exercise(n)
            save_json(out/'result.json', {'simulation_only': not args.live, **result})
        except BaseException as exc:
            event('aborted', error=str(exc))
            raise
        finally:
            if n is not None:
                try:
                    n.stop()
                finally:
                    n.close()
            print(f'日志目录：{out}')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\n已中止并尝试停止；不自动松夹、退针或回位。', file=sys.stderr)
        raise SystemExit(130)
    except Exception as exc:
        print(f'刺手测试停止：{exc}', file=sys.stderr)
        raise SystemExit(1)
