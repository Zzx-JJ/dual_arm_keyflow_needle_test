"""Plain Python-style point arrays, parsed as literals without executing code."""
import ast
import copy
import pprint
from pathlib import Path
from runtime import Fault


def labels(recipe):
    yield 'INIT', recipe['home']
    for index, entry in enumerate(recipe['points'], 1):
        yield f'TARGET_{index}', entry


def export_points(recipe):
    lines = ['# 关节角单位：度；POSE = [x, y, z, rx, ry, rz]，单位：米、弧度。',
             '# 自动采集会同时更新此文件。可编辑数组；不要混用不同工具/World 下的位姿。',
             '# 未采集处为 None；不要把示例或模拟值用于实机。',
             f'POINT_COUNT = {len(recipe["points"])}',
             f'SIMULATION_ONLY = {recipe.get("simulation_only", False)!r}', '']
    metadata = {}
    for label, entry in labels(recipe):
        for side in ('left', 'right'):
            name, record = f'{side.upper()}_{label}', entry[side]
            q, pose = (None, None) if record is None else (record['state']['joint'], record['state']['pose'])
            lines += [f'{name} = {q!r}', f'{name}_POSE = {pose!r}', '']
            if record is not None:
                metadata[name] = {k: v for k, v in record.items() if k != 'state'}
    for index, entry in enumerate(recipe['points'], 1):
        for side in ('left', 'right'):
            name, record = f'{side.upper()}_HOVER_{index}', entry.get(side + '_hover')
            q, pose = (None, None) if record is None else (record['state']['joint'], record['state']['pose'])
            lines += [f'{name} = {q!r}', f'{name}_POSE = {pose!r}', '']
            if record is not None:
                metadata[name] = {k: v for k, v in record.items() if k != 'state'}
    lines += ['# 工具/World 及采集来源元数据；手工修改数组不会自动重新测量。',
              'CAPTURE_METADATA = ' + pprint.pformat(metadata, width=100, sort_dicts=True), '']
    return '\n'.join(lines)


def load_points(path, recipe):
    values = {}
    try:
        nodes = ast.parse(Path(path).read_text(encoding='utf-8-sig')).body
        for node in nodes:
            if not isinstance(node, ast.Assign) or len(node.targets) != 1 or not isinstance(node.targets[0], ast.Name):
                raise Fault('点位文件仅允许常量赋值；不执行 import、函数或代码')
            name = node.targets[0].id
            if name in values:
                raise Fault(f'点位变量重复：{name}')
            values[name] = ast.literal_eval(node.value)
    except (SyntaxError, ValueError, TypeError) as exc:
        raise Fault(f'点位文件需使用数字/列表等字面值：{exc}') from exc
    count = values.get('POINT_COUNT', len(recipe['points']))
    if type(count) is not int or count not in (2, 3):
        raise Fault('POINT_COUNT 应为 2 或 3')
    result = copy.deepcopy(recipe)
    if count > len(result['points']):
        from plan import template
        result['points'] += template(count)['points'][len(result['points']):]
    else:
        result['points'] = result['points'][:count]
    simulated = values.get('SIMULATION_ONLY', result.get('simulation_only', False))
    if type(simulated) is not bool:
        raise Fault('SIMULATION_ONLY 必须是布尔值')
    result['simulation_only'] = result.get('simulation_only', False) or simulated
    metadata = values.get('CAPTURE_METADATA', {})
    for label, entry in labels(result):
        for side in ('left', 'right'):
            name = f'{side.upper()}_{label}'
            # Original LEFT_TARGET/RIGHT_TARGET spelling is accepted for point 1.
            alias = f'{side.upper()}_TARGET' if label == 'TARGET_1' else name
            if name in values and alias != name and alias in values:
                raise Fault(f'请只保留 {name} 或 {alias} 中的一种写法')
            name = name if name in values else alias
            if name not in values:
                raise Fault(f'缺少点位数组 {name}')
            joint, pose = values[name], values.get(name + '_POSE')
            if joint is None and pose is None:
                entry[side] = None
                continue
            if joint is None or pose is None:
                raise Fault(f'{name} 还需要配套 {name}_POSE；7 个关节角不能直接加 0.08 m')
            record_meta = metadata.get(name)
            if record_meta is None and entry[side] is not None:
                record_meta = {k: v for k, v in entry[side].items() if k != 'state'}
            if record_meta is None or 'frames' not in record_meta:
                raise Fault(f'{name}: 请先只读采集工具/World 元数据，再填写关节角和对应 TCP 位姿')
            entry[side] = {**copy.deepcopy(record_meta),
                           'state': {'joint': joint, 'pose': pose, 'err': {'err': ['0']}}}
    for index, entry in enumerate(result['points'], 1):
        for side in ('left', 'right'):
            name, key = f'{side.upper()}_HOVER_{index}', side + '_hover'
            if name not in values and name + '_POSE' not in values:
                continue  # Legacy file: retain any existing recipe record.
            joint, pose = values.get(name), values.get(name + '_POSE')
            if joint is None and pose is None:
                entry[key] = None
                continue
            if joint is None or pose is None:
                raise Fault(f'{name} 需要同时填写关节角及配套 TCP 位姿')
            record_meta = metadata.get(name)
            if record_meta is None and entry.get(key) is not None:
                record_meta = {k: v for k, v in entry[key].items() if k != 'state'}
            if record_meta is None or 'frames' not in record_meta:
                raise Fault(f'{name}: 缺少工具/World 采集元数据')
            entry[key] = {**copy.deepcopy(record_meta),
                          'state': {'joint': joint, 'pose': pose, 'err': {'err': ['0']}}}
    return result
