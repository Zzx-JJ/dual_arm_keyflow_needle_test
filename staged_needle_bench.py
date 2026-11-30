#!/usr/bin/env python3
"""Per-motion confirmation bench for arms, press and ID2/ID3; default preview."""
import argparse
import json
import math
from pathlib import Path
import sys
import time

from runtime import ROOT, Fault
from plan import read_json, save_json, build_plan
from teaching import load_points
from needle_sequence import NeedleSequence, validate_needle_config
from needle_zdt import PythonCanTransport
from speech_io import add_speech_arguments, validate_speech_arguments, speech_session


def check_cycle_log(directory, config):
    directory = Path(directory)
    recorded = read_json(directory/'needle_config.json')
    result = read_json(directory/'result.json')
    events = [json.loads(x) for x in (directory/'events.jsonl').read_text().splitlines()]
    if recorded != config:
        raise Fault('刺手行程测试参数与当前刺手配置不同')
    for key, target, tolerance in (('working_z_mm', config['final_z_mm'], config['z_tolerance_mm']), ('clamp_deg', 0., 2.)):
        value = result.get(key)
        if type(value) not in (int, float) or not math.isfinite(value) or abs(value-target) > tolerance:
            raise Fault('刺手行程测试结束位置无效')
    if (result.get('simulation_only') is not False or result.get('arms_connected') is not False
            or any(e.get('simulation_only') is not False or e.get('event') == 'aborted' for e in events)
            or sum(e.get('event') == 'needle_cycle_test_complete' for e in events) != 1
            or sum(e.get('event') == 'needle_stage_confirmation' for e in events) != 4
            or sum(e.get('event') == 'needle_arrival_verified' for e in events) != 6
            or [e['depth_mm'] for e in events if e.get('event') == 'needle_insertion_complete']
                != [p['depth_mm'] for p in config['points']]
            or abs(result.get('working_z_mm', -999)-config['final_z_mm']) > config['z_tolerance_mm']
            or abs(result.get('clamp_deg', -999)) > 2.):
        raise Fault('需要当前参数的完整、成功实物刺手分段测试记录')


class StagedNeedleBench(NeedleSequence):
    def gate(self, device, description, **data):
        self.event('integrated_stage_gate', device=device, point=self.point_index, **data)
        # Keep stage-by-stage detail on the terminal; TTS keeps only key milestones.
        self.terminal(description+'；确认针/工具间隙、空行程及急停后按Enter。')

    def make_needle_controller(self, transport):
        controller = super().make_needle_controller(transport)
        def before_move(address, degrees, rpm):
            command = self.load_command
            if (self.phase == 'needle_load'
                    and ((command == 'c' and address == 3 and degrees == 0.)
                         or (command == 'u' and address == 2
                             and abs(degrees*self.c['needle']['mm_per_motor_degree']-40.) < 1e-6))):
                # The menu has already waited for this specific c/u + Enter.
                # Consume that authorization once; do not ask for a second Enter.
                self.load_command = None
                self.event('integrated_stage_gate', device='needle', point=self.point_index,
                           motor_id=address, target_deg=degrees, rpm=rpm,
                           confirmation='load_menu_command', command=command)
                self.event('needle_load_action_confirmed', command=command)
                return
            target = f'{degrees*self.c["needle"]["mm_per_motor_degree"]:.3f} mm' if address == 2 else f'{degrees:g} 度'
            self.gate('needle', f'下一段刺手ID{address}：{self.phase}，目标{target}',
                      motor_id=address, target_deg=degrees, rpm=rpm)
        controller.before_move = before_move
        return controller

    def move(self, side, target, speed, joint=False):
        if not joint:
            raise Fault('逐段联动仅使用原MoveJ路径')
        self.gate('arm', f'下一段{side}臂：{self.phase}，速度{speed}%', side=side,
                  target_joint_deg=list(target), speed=speed)
        return super().move(side, target, speed, joint=joint)

    def motor_move(self, target, speed):
        self.gate('press', f'下一段押手：{self.phase}，目标{target:g} rad',
                  target_rad=target, speed_rad_s=speed)
        return super().motor_move(target, speed)


def run_bench(plan, out, cycle_log, start_gate=None, speaker=None):
    from devices import Motor
    s = StagedNeedleBench(plan, out, transport_factory=lambda: PythonCanTransport(plan['config']['needle']))
    s.start_gate, s.announcer = start_gate, speaker
    started, failed = False, True
    try:
        save_json(s.dir/'plan.json', plan)
        save_json(s.dir/'context.json', {'cycle_log': str(cycle_log), 'mode': 'staged_empty_integrated',
                 'manual_gate_before_each_motion': True, 'contact_or_clearance_verified': False})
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


def main(argv=None):
    parser = argparse.ArgumentParser(description='双臂+押手+刺手逐段空行程联动；默认仅预览')
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--live', action='store_true')
    modes.add_argument('--simulate', action='store_true')
    parser.add_argument('--cycle-log', type=Path)
    parser.add_argument('--config', type=Path, default=ROOT/'hardware_config.json')
    parser.add_argument('--needle-config', type=Path, default=ROOT/'needle_config.json')
    parser.add_argument('--recipe', type=Path, default=ROOT/'recipe.json')
    parser.add_argument('--points', type=Path, default=ROOT/'points.py')
    parser.add_argument('--out', type=Path)
    add_speech_arguments(parser)
    args = parser.parse_args(argv)
    validate_speech_arguments(args)
    config = read_json(args.config)
    config['needle'] = validate_needle_config(read_json(args.needle_config))
    depths = [p['depth_mm'] for p in config['needle']['points']]
    print(f'逐段联动：机构初始化、装针夹针/抬40mm、第一点{depths[0]:g}mm及回抬、'
          f'第二点{depths[1]:g}mm及回抬40mm、右臂以2%退至悬停位；双臂归位后保持40mm/夹针0度，不再移动刺手。')
    if args.simulate:
        from simulation import run_demo
        with speech_session(args) as (gate, speaker):
            run_demo(config, args.out or ROOT/'logs'/f'staged_needle_demo_{time.time_ns()}',
                     count=2, auto=gate is None, start_gate=gate, announcer=speaker,
                     sequence_factory=lambda p, d: StagedNeedleBench(p, d, auto_prepare=True))
        print('逐段联动模拟完成；全为模拟设备，首次装针由模拟替代，终端确认按所选模式执行。')
        return
    recipe = load_points(args.points, read_json(args.recipe))
    if recipe.get('simulation_only') or len(recipe['points']) != 2:
        raise Fault('需要两个真实已示教任务点')
    plan = build_plan(recipe, config)
    if args.cycle_log is not None:
        check_cycle_log(args.cycle_log, config['needle'])
        print('刺手单独测试记录完整，配置匹配。')
    print(f'当前计划：{plan["plan_sha256"]}')
    if not args.live:
        print('仅预览；未连接CAN、机械臂、押手或音频。')
        return
    if args.cycle_log is None:
        raise Fault('逐段实机联动需要 --cycle-log 成功的刺手分段记录')
    if not sys.stdin.isatty():
        raise Fault('逐段实机联动需要交互终端')
    print('本轮仅空行程：仿体移开，两点均保持夹针；每段执行前现场核对间隙和急停。')
    print('开始前取下上一轮测试针，手动恢复ID2工作0位、ID3机械初始位；双臂在当前初始位，押手约0rad。')
    print('沿用原MoveJ示教路径，中间轨迹不保证竖直。语音只播关键点，逐段Enter看终端。')
    if input('确认上述条件，输入 START：').strip() != 'START':
        raise Fault('未开始')
    with speech_session(args) as (gate, speaker):
        run_bench(plan, args.out or ROOT/'logs'/f'staged_needle_bench_{time.time_ns()}',
                  args.cycle_log, gate, speaker)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\n已中止并尝试停止；不自动退针、松夹或回位。', file=sys.stderr)
        raise SystemExit(130)
    except Exception as exc:
        print(f'逐段联动停止：{exc}', file=sys.stderr)
        raise SystemExit(1)
