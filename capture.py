"""Only opens robot SDK connections for reads. Never opens motor/needle ports."""
import time
import numpy as np
from runtime import Fault, angle, transform
from plan import record_ok


def capture(config, sides, press_rad=None, stage_mm=None, arm_factory=None):
    if arm_factory is None:
        from devices import Arm
        arm_factory = Arm
    arms, output = {}, {}
    try:
        for side in sides:
            arms[side] = arm_factory(config['arms'][side], check_frames=True)
        for side, arm in arms.items():
            before = arm.state()
            for _ in range(5):
                time.sleep(.05)
                current = arm.state()
                trajectory = arm.robot.rm_get_arm_current_trajectory()
                arm.ok(trajectory['return_code'], 'read trajectory')
                A, B = transform(before['pose']), transform(current['pose'])
                if (trajectory['trajectory_type'] != 0 or
                    np.max(np.abs(np.array(before['joint']) - current['joint'])) > .05 or
                    np.linalg.norm(A[:3, 3] - B[:3, 3]) > .0002 or
                    angle(A[:3, :3].T @ B[:3, :3]) > .002):
                    raise Fault(f'{side}: 采集期间机械臂未静止')
            output[side] = {'state': current, 'frames': arm.frames(),
                            'captured_unix_ns': time.time_ns(),
                            'operator_reference': {'press_rad': press_rad, 'stage_mm': stage_mm,
                                                   'source': 'manual annotation, NOT device telemetry'}}
            record_ok(output[side], side, config)
        return output
    finally:
        # Read failures must never trigger stop or motion commands.
        for arm in arms.values():
            try:
                arm.close()
            except Exception as exc:
                print(f'只读连接关闭失败：{exc}')

