#!/usr/bin/env python3
"""Safe interactive MoveJ return-to-home utility (arm-only by default, optional press 0 rad reset).

Placed under tools/ so top-level source_sha256 / plan_sha256 remain unchanged.
"""
import argparse
import json
import os
from pathlib import Path
import select
import sys
import termios
import time
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from devices import Motor
from plan import read_json, record_ok, save_json
from runtime import Fault, angle, transform
from session_base import Session
from teaching import load_points


def default_files(root: Path):
    if (root / 'five_points.py').exists() and (root / 'five_point_recipe.json').exists():
        return root / 'five_points.py', root / 'five_point_recipe.json', 'five_point'
    return root / 'points.py', root / 'recipe.json', 'two_point'


class ReturnHomeSession(Session):
    def __init__(self, config, recipe, directory):
        super().__init__(config, directory)
        self.recipe = recipe
        self.stationary = {}

    def at_record(self, side, record):
        state = self.states[side]
        saved = record['state']
        a, b = transform(state['pose']), transform(saved['pose'])
        tol = self.c['motion']
        return (
            np.max(np.abs(np.array(state['joint']) - saved['joint'])) <= tol['joint_tolerance_deg']
            and np.linalg.norm(a[:3, 3] - b[:3, 3]) <= tol['position_tolerance_m']
            and angle(a[:3, :3].T @ b[:3, :3]) <= tol['rotation_tolerance_rad']
        )

    def max_joint_diff_deg(self, side, record):
        return float(np.max(np.abs(np.array(self.states[side]['joint']) - record['state']['joint'])))

    def pump(self, check_motor=True):
        super().pump(check_motor=check_motor)
        for side, saved_joint in self.stationary.items():
            if side in self.states:
                drift = float(np.max(np.abs(np.array(self.states[side]['joint']) - saved_joint)))
                if drift > max(0.5, self.c['motion']['joint_tolerance_deg'] * 2.5):
                    raise Fault(f'{side}: 非运动侧机械臂发生偏移 ({drift:.3f} deg)，已中止')

    def confirm_gate(self, prompt):
        if not sys.stdin.isatty():
            raise Fault('实机回初始位需要交互终端，禁止管道输入')
        fd = sys.stdin.fileno()
        termios.tcflush(fd, termios.TCIFLUSH)
        print(f'\n{prompt}\n[按 Enter 执行本段；输入 q + Enter 中止；Ctrl+C 紧急停止]', flush=True)
        deadline = time.monotonic() + 300.0
        buf = b''
        while time.monotonic() < deadline:
            self.pump(check_motor=self.motor is not None)
            if select.select([fd], [], [], 0)[0]:
                chunk = os.read(fd, 4096)
                if not chunk:
                    raise Fault('终端输入断开，已中止')
                buf += chunk
                if b'\n' in buf:
                    val = buf.split(b'\n', 1)[0].decode('utf-8', errors='replace').strip()
                    if val != '':
                        raise Fault('操作员主动中止回程')
                    self.event('operator_confirmation', phase=self.phase)
                    return
        raise Fault('等待人工确认超时（300s），已中止')

    def move_joint_verified(self, side, record, speed, phase_name):
        self.phase = phase_name
        self.move(side, record['state']['joint'], speed, joint=True)
        deadline = time.monotonic() + self.c['motion']['timeout_s']
        stable = 0
        while time.monotonic() < deadline:
            self.pump(check_motor=self.motor is not None)
            stable = stable + 1 if (self.at_record(side, record) and self.idle(side)) else 0
            if stable >= 3:
                self.event('joint_and_tcp_arrival_verified', side=side, target=record['state'])
                return
        raise Fault(f'{side}: 关节与 TCP 到位稳定复核超时')


def build_steps(recipe, config, sides, via_hover):
    steps = []
    for side in sides:
        record_ok(recipe['home'][side], side, config)
        if via_hover is not None:
            point = recipe['points'][via_hover - 1]
            hover_rec = point.get(f'{side}_hover')
            if hover_rec is not None:
                record_ok(hover_rec, side, config)
                steps.append((side, f'retreat_hover_p{via_hover}_{side}', hover_rec,
                              f'{side} 臂 MoveJ 先退至第 {via_hover} 点（{point["name"]}）悬停位'))
        steps.append((side, f'return_home_{side}', recipe['home'][side],
                      f'{side} 臂 MoveJ 回到初始位（HOME）'))
    return steps


def main(argv=None):
    default_pts, default_rec, mode_name = default_files(PROJECT_ROOT)
    parser = argparse.ArgumentParser(description='双臂安全回初始位工具（默认右臂先回、左臂后回；默认只预览）')
    parser.add_argument('--live', action='store_true', help='连接实机并经人工逐段确认后执行回程')
    parser.add_argument('--side', choices=('both', 'right', 'left'), default='both',
                        help='回程机械臂：both（默认，先右后左）、right 或 left')
    parser.add_argument('--speed', type=int, default=3, help='MoveJ 速度百分比（1..10，默认 3%%）')
    parser.add_argument('--via-hover', type=int, metavar='POINT_INDEX',
                        help='可选：回初始位前先经过第 N 点的悬停位（如 1..5）')
    parser.add_argument('--reset-press', action='store_true',
                        help='可选：双臂归位后将左臂押手电机平滑归零（0 rad）并失能释放力矩')
    parser.add_argument('--config', type=Path, default=PROJECT_ROOT / 'hardware_config.json')
    parser.add_argument('--points', type=Path, default=default_pts)
    parser.add_argument('--recipe', type=Path, default=default_rec)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args(argv)

    if not 1 <= args.speed <= 10:
        raise Fault('安全回程 MoveJ 速度限制为 1..10%')

    config = read_json(args.config)
    recipe = load_points(args.points, read_json(args.recipe))
    if recipe.get('simulation_only'):
        raise Fault('当前点位标记为模拟数据，禁止用于实机回程')
    if args.via_hover is not None and not (1 <= args.via_hover <= len(recipe['points'])):
        raise Fault(f'--via-hover 超出当前配方点数范围 (1..{len(recipe["points"])})')

    # Always retreat right arm (needle side) before left arm (press side) when moving both.
    ordered_sides = ('right', 'left') if args.side == 'both' else (args.side,)
    planned_steps = build_steps(recipe, config, ordered_sides, args.via_hover)

    summary = {
        'project': str(PROJECT_ROOT),
        'recipe_mode': mode_name,
        'points_file': str(args.points),
        'live': args.live,
        'order': list(ordered_sides),
        'speed_percent': args.speed,
        'via_hover_point': args.via_hover,
        'reset_press_to_zero_rad': args.reset_press,
        'needle_can_connection': False,
        'home_targets': {
            s: {
                'joint_deg': recipe['home'][s]['state']['joint'],
                'pose_m_rad': recipe['home'][s]['state']['pose'],
            }
            for s in ordered_sides
        },
    }
    print(json.dumps(summary, ensure_ascii=False, indent=2))

    if not args.live:
        print('\n当前为离线预览模式，未连接硬件。确认点位无误后请加 --live 运行。')
        return

    if not sys.stdin.isatty():
        raise Fault('实机执行需要交互终端')

    print('\n=== 实机回初始位安全检查 ===')
    print('1. 本脚本不连接刺手 USB-CAN（ID2/ID3），请先肉眼确认针已取下或完全退回安全位、仿体无干涉。')
    print('2. MoveJ 为关节插补，中间轨迹非直线；若有近距离遮挡请配合 --via-hover 或示教器点动抬高后再回程。')
    print(f'3. 执行顺序：{" -> ".join(ordered_sides)}，速度 {args.speed}%'
          + ('，最后押手电机归 0 rad。' if args.reset_press else '（不操作押手电机）。'))
    if input('确认现场无干涉且硬件急停可用，输入 START 继续：').strip() != 'START':
        raise Fault('未输入 START，已取消')

    out = args.out or (PROJECT_ROOT / 'logs' / f'return_home_{time.time_ns()}')
    session = ReturnHomeSession(config, recipe, out)
    connect_sides = ('left', 'right') if args.side == 'both' else (args.side,)
    started, failed = False, True
    try:
        save_json(session.dir / 'summary.json', summary)
        session.event('return_home_context', live=True, sides=list(ordered_sides),
                      speed_percent=args.speed, via_hover=args.via_hover,
                      reset_press=args.reset_press, needle_connection=False)
        session.connect_arms(check_frames=True, sides=connect_sides)

        for s in connect_sides:
            if not session.idle(s):
                raise Fault(f'{s} 臂当前未静止，拒绝发送运动')
            at_home = session.at_record(s, recipe['home'][s])
            diff = session.max_joint_diff_deg(s, recipe['home'][s])
            print(f'当前状态 [{s}]：已在初始位={at_home}，最大关节差={diff:.3f} deg')
            session.stationary[s] = list(session.states[s]['joint'])

        started = True
        for side, phase, target_rec, desc in planned_steps:
            if phase.startswith('return_home_') and session.at_record(side, target_rec) and session.idle(side):
                print(f'[{side}] 已在初始位容差内且静止，跳过该段移动。')
                session.event('already_at_home_skipped', side=side)
                continue
            session.confirm_gate(f'准备执行：{desc}（速度 {args.speed}%）')
            session.stationary.pop(side, None)
            session.move_joint_verified(side, target_rec, args.speed, phase)
            session.stationary[side] = list(session.states[side]['joint'])
            print(f'[{side}] {phase} 到位验证通过。')

        for s in ordered_sides:
            if not (session.at_record(s, recipe['home'][s]) and session.idle(s)):
                raise Fault(f'{s} 臂最终初始位复核未通过')
        session.event('arms_home_verified', sides=list(ordered_sides))

        if args.reset_press:
            session.phase = 'press_reset_zero'
            session.motor = Motor(session.c)
            session.motor.initialize(session.pump)
            session.pump()
            cur_rad = float(session.motor.driver.status['pos'])
            print(f'当前押手电机位置：{cur_rad:.3f} rad')
            if abs(cur_rad) <= 0.05:
                print('押手电机已在 0 rad 附近，无需大幅移动。')
            else:
                session.confirm_gate(f'准备将押手电机从 {cur_rad:.3f} rad 归零至 0.0 rad')
                session.motor_move(0.0, session.c['motor']['open_speed_rad_s'])
            deadline = time.monotonic() + 5.0
            stable = 0
            while time.monotonic() < deadline:
                session.pump()
                st = session.motor.driver.status
                stable = stable + 1 if (abs(st['pos']) <= 0.12 and abs(st['vel']) <= 0.05) else 0
                if stable >= 3:
                    session.event('press_zero_verified', actual_rad=st['pos'])
                    print(f'押手归零验证完成（当前 {st["pos"]:.3f} rad），退出时将自动失能释放力矩。')
                    break
            else:
                raise Fault('押手电机归零后未在容差内稳定')

        save_json(session.dir / 'result.json', {
            'completed': True,
            'sides': list(ordered_sides),
            'arm_states': session.states,
            'reset_press': args.reset_press,
        })
        session.phase = 'complete'
        session.event('return_home_complete')
        failed = False
        print('\n回初始位流程全部完成！')
    except BaseException as exc:
        session.event('aborted', error=str(exc))
        raise
    finally:
        session.close(fault=started and failed)
        print(f'日志目录：{session.dir}')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\n收到中断信号，已请求机械臂急停并清理连接，不自动继续。', file=sys.stderr)
        raise SystemExit(130)
    except Exception as exc:
        print(f'\n回程中止：{exc}', file=sys.stderr)
        raise SystemExit(1)
