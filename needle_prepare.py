#!/usr/bin/env python3
"""Standalone ID2/ID3 preparation test; default preview never opens hardware."""
import argparse
import json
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


def wait_command(controller):
    """Monitor fixed needle positions while waiting; no queued keystrokes execute."""
    if not sys.stdin.isatty():
        raise Fault('实机装针测试需要交互终端')
    fd = sys.stdin.fileno()
    termios.tcflush(fd, termios.TCIFLUSH)
    print('c + Enter：夹针；u + Enter：抬至40mm；s + Enter：查看；'
          '直接Enter：确认并结束测试；q + Enter：中止。发送动作前把手移开机构。', flush=True)
    deadline, next_check, buffer = time.monotonic()+300, 0., b''
    while time.monotonic() < deadline:
        if time.monotonic() >= next_check:
            controller.check_hold()
            next_check = time.monotonic()+.1
        if select.select([fd], [], [], .01)[0]:
            chunk = os.read(fd, 4096)
            if not chunk:
                raise Fault('终端已断开')
            buffer += chunk
            if b'\n' in buffer:
                value = buffer.split(b'\n', 1)[0].decode('utf-8').strip()
                if value == 'q':
                    raise Fault('操作者中止')
                if value not in ('', 'c', 'u', 's'):
                    raise Fault('输入无效，测试已停止')
                return value
    raise Fault('装针菜单等待超时，测试停止')


def prepare(controller, command_reader=wait_command):
    controller.initialize()
    while True:
        command = command_reader(controller)
        if command == 'c':
            controller.clamp()
        elif command == 'u':
            if not controller.clamped:
                print('请先装针并执行 c 夹针，再抬至40mm。')
                continue
            controller.lift()
        elif command == 's':
            print(f'ID2工作坐标：{controller.z_mm():.3f} mm；'
                  f'ID3位置：{controller.position(3):.3f} 度', flush=True)
        elif command == '':
            if not controller.clamped:
                print('请先执行夹针。')
                continue
            # Readiness failure from bad feedback is a fault, not an invitation to retry motion.
            z = controller.z_mm()
            if abs(z-controller.c['ready_z_mm']) > controller.c['z_tolerance_mm']:
                print('请先执行 u 抬至40mm。')
                continue
            controller.ready()
            result = {'working_z_mm': z, 'clamp_deg': controller.position(3),
                      'clamped_position_verified': True, 'needle_grip_not_sensed': True}
            controller.event('needle_preparation_complete', **result)
            return result
        else:
            raise Fault('操作者中止/无效命令')


def main(argv=None):
    parser = argparse.ArgumentParser(description='刺手独立准备测试；默认预览，无双臂/押手连接')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--live', action='store_true')
    mode.add_argument('--simulate', action='store_true', help='交互模拟机构初始化、夹针、抬40mm')
    parser.add_argument('--needle-config', type=Path, default=ROOT/'needle_config.json')
    parser.add_argument('--out', type=Path)
    args = parser.parse_args(argv)
    config = validate_needle_config(read_json(args.needle_config))
    print('范围：仅ID2/ID3。初始化一次 → 装针菜单夹针 → 抬至工作坐标40mm → 确认结束。')
    if not (args.live or args.simulate):
        print('仅预览，未连接设备。--simulate为模拟；--live会实际初始化和运动。')
        return
    if not sys.stdin.isatty():
        raise Fault('准备测试需要交互终端')
    if args.live:
        print('初始化会把ID3当前位置设为运行零点并张开；不会自动寻零或清除ID2坐标。')
        print('确认ID2/ID3已手动恢复初始状态、无针接触、动作范围无障碍，独立急停可用。')
        if input('仅测试刺手，不会驱动双臂；输入 START：').strip() != 'START':
            raise Fault('未开始')
    out = args.out or ROOT/'logs'/f'needle_prepare_{time.time_ns()}'
    out.mkdir(parents=True, exist_ok=False)
    save_json(out/'needle_config.json', config)
    with (out/'events.jsonl').open('x', encoding='utf-8') as log:
        def event(name, **data):
            item = {'event': name, 'time_ns': time.time_ns(), 'simulation_only': not args.live, **data}
            log.write(json.dumps(item, ensure_ascii=False)+'\n')
            log.flush()
            print(name, data, flush=True)
        controller = None
        try:
            transport = PythonCanTransport(config) if args.live else SimulatedTransport()
            controller = ZdtController(transport, config, event=event)
            result = prepare(controller)
            save_json(out/'result.json', {'simulation_only': not args.live, **result})
            print('刺手准备测试完成。设备保持夹针/40mm；未扎针、未松夹，不自动回零。')
        except BaseException as exc:
            event('aborted', error=str(exc))
            raise
        finally:
            if controller is not None:
                try:
                    controller.stop()  # Stop request only; no disable/release/home motion.
                finally:
                    controller.close()
            print(f'日志目录：{out}')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\n已中止并尝试停止；不自动松夹或回零。', file=sys.stderr)
        raise SystemExit(130)
    except Exception as exc:
        print(f'准备测试停止：{exc}', file=sys.stderr)
        raise SystemExit(1)
