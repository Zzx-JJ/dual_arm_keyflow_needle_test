"""Saved teaching records and deterministic command plans; no hardware I/O."""
import copy
import hashlib
import json
import math
import os
import tempfile
from pathlib import Path
import numpy as np
from runtime import ROOT, Fault, angle, transform

REVIEW_ITEMS = ('full_paths_and_clearance', 'tcp_and_world_axes',
                'hover_joint_arrival_and_motor_hold', 'fault_stop')


def check_joint_target(target, name):
    limits = read_json(ROOT / 'joint_limits.json')['limits']
    a = finite(target, 7, name)
    return [f'{name}[{i}]={q:g} 超出 [{lo:g}, {hi:g}] deg'
            for i, (q, (lo, hi)) in enumerate(zip(a, limits), 1) if not lo <= q <= hi]


def read_json(path):
    return json.loads(Path(path).read_text(encoding='utf-8-sig'))


def save_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(dir=path.parent, prefix='.' + path.name)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as f:
            json.dump(value, f, ensure_ascii=False, indent=2, allow_nan=False)
            f.write('\n')
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def template(count=3):
    return {'schema_version': 2, 'simulation_only': False,
            'needle_control': 'external_ui_enter_confirms_retracted',
            'arrival_order': 'left_hover_target_freeze_then_right',
            'hover_height_m': 0.08,
            'home': {'left': None, 'right': None},
            'points': [{'name': f'点位{i + 1}', 'left': None, 'right': None,
                        'left_hover': None, 'right_hover': None,
                        'left_via_poses': [], 'right_via_poses': []}
                       for i in range(count)],
            'speed': {'travel': 5, 'descent': 2, 'retreat': 3, 'home': 5},
            'freeze': {'target_rad': 1.0, 'position_tolerance_rad': 0.12,
                       'velocity_tolerance_rad_s': 0.05, 'stable_seconds': 0.3, 'timeout_s': 3.0}}


def finite(value, length, label):
    try:
        a = np.asarray(value, dtype=float)
        valid = a.shape == (length,) and np.isfinite(a).all()
    except (ValueError, TypeError):
        valid = False
    if not valid:
        raise Fault(f'{label}: 需要 {length} 个有限数值')
    return a


def positive(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise Fault(f'{label}: 需要正数')
    return value


def record_ok(record, side, config):
    if not isinstance(record, dict):
        raise Fault(f'{side}: 尚未采集点位')
    finite(record['state']['pose'], 6, side + '.pose')
    joints = finite(record['state']['joint'], 7, side + '.joint')
    errors = check_joint_target(joints, side)
    if errors:
        raise Fault('; '.join(errors))
    frames = record['frames']
    if frames['tool']['name'] != config['arms'][side]['tool'] or frames['work']['name'] != 'World':
        raise Fault(f'{side}: 采集工具/工作系不匹配')
    tool = transform(finite(frames['tool']['pose'], 6, 'tool.pose'))
    expected = transform(config['arms'][side]['tool_pose_m_rad'])
    if np.linalg.norm(tool[:3, 3] - expected[:3, 3]) > .0001 or angle(tool[:3, :3].T @ expected[:3, :3]) > .002:
        raise Fault(f'{side}: 采集 TCP 偏移与配置不匹配')
    world = transform(finite(frames['work']['pose'], 6, 'work.pose'))
    if np.linalg.norm(world[:3, 3]) > 1e-6 or angle(world[:3, :3]) > 1e-5:
        raise Fault(f'{side}: World 必须是控制器基坐标系')
    err = record['state'].get('err', {}).get('err')
    if not isinstance(err, list) or any(str(e) not in ('0', '0x0', '0x0000') for e in err):
        raise Fault(f'{side}: 控制器错误状态缺失/异常')


def validate_parameters(recipe, config):
    if recipe['schema_version'] != 2 or len(recipe['points']) not in (2, 3):
        raise Fault('需要 v2 配置和 2 或 3 个任务点；旧 Fx 配置不能直接运行')
    if recipe['needle_control'] != 'external_ui_enter_confirms_retracted':
        raise Fault('当前仅支持现有 UI 控制针刺，Enter 确认已退针')
    if recipe['arrival_order'] != 'left_hover_target_freeze_then_right':
        raise Fault('需要悬停关节运动流程配置')
    if recipe['hover_height_m'] != 0.08:
        raise Fault('悬停高度应为 0.08 m')
    for value in (recipe['speed']['travel'], recipe['speed']['descent'], recipe['speed']['retreat'], recipe['speed']['home']):
        if type(value) is not int or not 1 <= value <= 100:
            raise Fault('速度必须为 1..100 的整数百分比')
    for key, value in recipe['freeze'].items():
        positive(value, 'freeze.' + key)
    for section, keys in {
        'motion': ('period_s', 'timeout_s', 'joint_tolerance_deg', 'position_tolerance_m',
                   'rotation_tolerance_rad'),
        'motor': ('close_speed_rad_s', 'open_speed_rad_s', 'max_torque_nm',
                  'max_hold_seconds', 'kp', 'kd', 'position_margin_rad'),
        'serial': ('motor_timeout_s',),
    }.items():
        for key in keys:
            positive(config[section][key], section + '.' + key)
    m, serial = config['motor'], config['serial']
    if m['open_limit_rad'] != 0 or m['close_limit_rad'] != 9:
        raise Fault('本流程使用 0 rad 全开、9 rad 闭合约定')
    if type(m['ready_frames']) is not int or m['ready_frames'] < 3:
        raise Fault('稳定反馈至少为 3 帧')
    if not 0 < recipe['freeze']['target_rad'] < 9:
        raise Fault('冻结目标必须在 0..9 rad 内')
    if not serial['motor_port']:
        raise Fault('需要电机串口')
    if m['kp'] > 500 or m['kd'] > 5:
        raise Fault('设备协议参数越界')


def check_hover(record, target_record, side, config, height):
    if record is None:
        raise Fault(f'{side}: 尚未采集悬停位关节角')
    record_ok(record, side, config)
    target = transform(target_record['state']['pose'])
    actual = transform(record['state']['pose'])
    delta = actual[:3, 3] - target[:3, 3]
    if delta[2] <= 0:
        raise Fault(f'{side}: 悬停点 World Z 必须高于任务点')
    return {'world_delta_m': delta.tolist(),
            'height_error_from_nominal_m': float(delta[2] - height),
            'horizontal_offset_m': float(np.linalg.norm(delta[:2])),
            'rotation_difference_rad': float(angle(actual[:3, :3].T @ target[:3, :3]))}


def build_plan(recipe, config):
    validate_parameters(recipe, config)
    for side in ('left', 'right'):
        record_ok(recipe['home'][side], side, config)
    points = []
    for entry in recipe['points']:
        p = copy.deepcopy(entry)
        for side in ('left', 'right'):
            record_ok(p[side], side, config)
            check_hover(p.get(side + '_hover'), p[side], side, config, recipe['hover_height_m'])
            if p.get(side + '_via_poses'):
                raise Fault(f'{p["name"]}/{side}: MoveJ 流程不使用笛卡尔途经点，请先移除或确认')
        points.append(p)
    payload = {'recipe': recipe, 'config': config, 'points': points,
               'motion': 'MoveJ through taught hover joints, target joints and home joints',
               'limitations': ['不检查笛卡尔工作空间、全路径碰撞或最小间隙',
                               '悬停点按人工采集位置执行，未强制精确为任务点上方 80mm',
                               'MoveJ 中间路径不保证竖直或不低于任务点',
                               'MoveJ 去程和回程均需按实际场景验证',
                               '按示教点位运动并展开，不使用法向力、Fx 或触觉接触保护']}
    # Tie review to implementation and reused adapters, not only mutable flags.
    sources = list(Path(__file__).parent.glob('*.py'))
    sources += list((ROOT / 'vendor').rglob('*.py')) + [ROOT / 'joint_limits.json']
    payload['source_sha256'] = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(sources)}
    payload['plan_sha256'] = hashlib.sha256(json.dumps(payload, sort_keys=True, allow_nan=False).encode()).hexdigest()
    return payload


def review_template(plan):
    return {'plan_sha256': plan['plan_sha256'], 'status': 'DRAFT', 'reviewer': '',
            'evidence': {k: '' for k in REVIEW_ITEMS}}


def require_review(plan, review):
    if plan['recipe'].get('simulation_only'):
        raise Fault('模拟点位禁止用于实机')
    if review.get('plan_sha256') != plan['plan_sha256'] or review.get('status') != 'APPROVED':
        raise Fault('缺少与当前点位、配置和代码一致的实机验证记录')
    if not review.get('reviewer', '').strip():
        raise Fault('验证记录缺少负责人')
    if any(not isinstance(review.get('evidence', {}).get(k), str) or not review['evidence'][k].strip() for k in REVIEW_ITEMS):
        raise Fault('关节路径、到位、角度保持和停止等验证证据尚未填写')
