"""Compare a saved read-only snapshot against taught states; never access hardware."""
import argparse
import json
import math
from pathlib import Path
import numpy as np
from runtime import ROOT, Fault, angle, transform
from plan import finite, read_json, record_ok
from teaching import load_points


def compare(snapshot, recipe, config):
    result = {'source': 'saved read-only snapshot', 'motion_commands_sent': False,
              'limitations': ['does not check collision, needle retraction, jaw contact, motor state, or path safety',
                              'states were read sequentially, not hardware-synchronized'], 'arms': {}}
    for side in ('left', 'right'):
        if side not in snapshot:
            raise Fault(f'当前状态缺少 {side} 臂')
        actual = snapshot[side]
        record_ok(actual, side, config)
        actual_joint = finite(actual['state']['joint'], 7, side + '.current_joint')
        actual_pose = finite(actual['state']['pose'], 6, side + '.current_pose')
        candidates = [('home', recipe['home'][side])]
        candidates.extend((f'point_{i}', point[side]) for i, point in enumerate(recipe['points'], 1))
        comparisons = {}
        for label, record in candidates:
            record_ok(record, side, config)
            expected_joint = finite(record['state']['joint'], 7, label + '.joint')
            A, B = transform(actual_pose), transform(record['state']['pose'])
            position_error_m = float(np.linalg.norm(A[:3, 3] - B[:3, 3]))
            rotation_error_rad = angle(A[:3, :3].T @ B[:3, :3])
            max_joint_error_deg = float(np.max(np.abs(actual_joint - expected_joint)))
            c = config['motion']
            comparisons[label] = {
                'max_joint_error_deg': max_joint_error_deg,
                'tcp_position_error_mm': position_error_m * 1000,
                'tcp_rotation_error_deg': math.degrees(rotation_error_rad),
                'within_home_position_tolerances': bool(
                    max_joint_error_deg <= c['joint_tolerance_deg'] and
                    position_error_m <= c['position_tolerance_m'] and
                    rotation_error_rad <= c['rotation_tolerance_rad']),
            }
        result['arms'][side] = {'captured_unix_ns': actual.get('captured_unix_ns'),
                                'comparisons': comparisons}
    return result


def main():
    p = argparse.ArgumentParser(description='只读取已保存的状态文件，比较初始位及任务点')
    p.add_argument('state_file', type=Path)
    p.add_argument('--recipe', type=Path, default=ROOT / 'recipe.json')
    p.add_argument('--points', type=Path, default=ROOT / 'points.py')
    p.add_argument('--config', type=Path, default=ROOT / 'hardware_config.json')
    args = p.parse_args()
    c = read_json(args.config)
    recipe = load_points(args.points, read_json(args.recipe))
    print(json.dumps(compare(read_json(args.state_file), recipe, c), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        raise SystemExit(f'状态比较失败：{exc}')
