"""Local math and paths; no imports from the former collaboration task."""
import math
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent

class Fault(RuntimeError):
    pass


def transform(pose):
    x, y, z, r, p, yaw = pose
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(yaw), math.sin(yaw)
    t = np.eye(4)
    t[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                 [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
    t[:3, 3] = [x, y, z]
    return t


def angle(rotation):
    return math.acos(float(np.clip((np.trace(rotation) - 1) / 2, -1, 1)))

