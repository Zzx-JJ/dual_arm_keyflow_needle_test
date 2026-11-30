"""Sensor-only acquisition and display state; never imports a motor controller."""
import copy
import importlib
import json
import math
from pathlib import Path
import sys
import threading
import time

from runtime import ROOT

_BUNDLED_SENSOR_SOURCE = ROOT/'sensor_driver'
DEFAULT_SENSOR_SOURCE = (_BUNDLED_SENSOR_SOURCE if (_BUNDLED_SENSOR_SOURCE/'paxini_dual.py').is_file()
                         else Path.home()/'DM_PaXini_WSL2'/'DM_PaXini_WSL2')


def sensor_factory(source):
    """Reuse the exact user's proven dual-board receiver, without its motor script."""
    source = Path(source).resolve()
    for name in ('paxini_dual.py', 'test_dual_m3025.py', 'paxini_sdk/__init__.py'):
        if not (source/name).is_file():
            raise RuntimeError(f'传感器源文件缺失：{source/name}')
    for name in ('paxini_dual', 'paxini_sdk', 'test_dual_m3025'):
        loaded = sys.modules.get(name)
        if loaded is not None and source not in Path(loaded.__file__).resolve().parents:
            raise RuntimeError(f'{name}已从另一目录加载，请重新启动监测程序')
    sys.path.insert(0, str(source))
    try:
        return importlib.import_module('paxini_dual').DualM3025
    finally:
        sys.path.remove(str(source))


class ForceMonitor:
    def __init__(self, source=DEFAULT_SENSOR_SOURCE, stale_after=.2, factory=None):
        self.source, self.stale_after, self.factory = Path(source), stale_after, factory
        self.lock = threading.RLock()
        self.lifecycle = threading.Lock()
        self.stop_event = threading.Event()
        self.thread = None
        self.baseline = {}
        self.baseline_samples = None
        self.latest = None
        self.state = {'mode': 'disconnected', 'status': 'disconnected', 'error': None,
                      'port': None, 'decode': 'gen3', 'baseline_count': 0, 'baseline_ready': False,
                      'baseline_revision': 0}

    def _start(self, mode, port=None, decode='gen3'):
        if decode not in ('gen3', 'gen4'):
            raise ValueError('解码模式只允许gen3或gen4')
        with self.lifecycle:
            if self.thread is not None and self.thread.is_alive():
                raise ValueError('已有采集任务，请先断开')
            self.stop_event = threading.Event()
            with self.lock:
                self.latest, self.baseline, self.baseline_samples = None, {}, None
                self.state = {'mode': mode, 'status': 'connecting', 'port': port, 'decode': decode,
                              'error': None, 'baseline_count': 0, 'baseline_ready': False,
                              'baseline_revision': 0}
            self.thread = threading.Thread(target=self._receive, args=(mode, port, decode),
                                           name='force-display', daemon=True)
            self.thread.start()

    def start_demo(self):
        self._start('demo')

    def start_real(self, port, decode='gen3'):
        path = Path(port)
        if not path.is_absolute() or not str(path).startswith('/dev/'):
            raise ValueError('请选择实际的Linux传感器串口')
        from serial.tools import list_ports
        ports = {str(Path(p.device).resolve()) for p in list_ports.comports()}
        if str(path.resolve()) not in ports:
            raise ValueError('串口不在当前设备列表中；请先挂载USB并刷新')
        # Never let a browser selection open the known press motor's serial link.
        config = json.loads((ROOT/'hardware_config.json').read_text())
        motor_port = Path(config['serial']['motor_port']).resolve()
        if path.resolve() == motor_port:
            raise ValueError('这是押手电机端口，禁止作为传感器打开')
        self._start('real', str(path), decode)

    def _receive(self, mode, port, decode):
        receiver = None
        try:
            if mode == 'real':
                cls = self.factory or sensor_factory(self.source)
                directory = ROOT/'logs'/f'sensor_ui_{time.time_ns()}'
                receiver = cls(port, baudrate=921600, decode=decode, stale_after=self.stale_after,
                               log_path=None)
                receiver.start()
                directory.mkdir(parents=True, exist_ok=False)
                (directory/'connection.json').write_text(json.dumps({
                    'port': port, 'decode': decode, 'baudrate': 921600,
                    'source': str(self.source), 'motor_control': False}, ensure_ascii=False, indent=2)+'\n')
                with self.lock:
                    self.state['log_directory'] = str(directory)
            sequence, last_sequence, origin = 0, -1, time.monotonic()
            while not self.stop_event.is_set():
                if mode == 'demo':
                    elapsed = time.monotonic()-origin
                    sequence += 1
                    sensors = [{'module_index': module, 'resultant_N': [
                        round(1.4*math.sin(elapsed*.9+phase), 3),
                        round(.8*math.sin(elapsed*1.3+phase), 3),
                        round(2.+.7*math.sin(elapsed*.65+phase), 3)]}
                        for module, phase in ((0, 0), (5, math.pi))]
                    value = {'sequence': sequence, 'received_monotonic': time.monotonic(),
                             'host_time_ns': time.time_ns(), 'sensors': sensors}
                else:
                    value = receiver.snapshot()
                if value['sequence'] != last_sequence:
                    self.publish(value)
                    last_sequence = value['sequence']
                self.stop_event.wait(.025)
        except Exception as exc:
            with self.lock:
                self.state.update(status='error', error=str(exc))
        finally:
            try:
                if receiver is not None:
                    receiver.close()
            except Exception as exc:
                with self.lock:
                    self.state.update(status='error', error=f'传感器关闭失败：{exc}')
            with self.lock:
                if self.state['status'] != 'error':
                    self.state['status'] = 'disconnected'

    def publish(self, value):
        sensors = value.get('sensors', [])
        if len(sensors) != 2 or len({s['module_index'] for s in sensors}) != 2:
            raise ValueError('需要两片传感器的独立三轴合力')
        for item in sensors:
            vector = item.get('resultant_N', [])
            if len(vector) != 3 or not all(type(v) in (int, float) and math.isfinite(v) for v in vector):
                raise ValueError('传感器三轴数据无效；不会回退为模拟值')
        with self.lock:
            self.latest = copy.deepcopy(value)
            self.state.update(status='streaming', error=None)
            if self.baseline_samples is not None:
                self.baseline_samples.append(copy.deepcopy(value))
                self.state['baseline_count'] = len(self.baseline_samples)
                if len(self.baseline_samples) == 20:
                    modules = {s['module_index'] for s in sensors}
                    for frame in self.baseline_samples:
                        if {s['module_index'] for s in frame['sensors']} != modules:
                            raise ValueError('基线采集期间模组发生变化')
                    self.baseline = {m: [sum(next(s for s in frame['sensors'] if s['module_index'] == m)
                        ['resultant_N'][axis] for frame in self.baseline_samples)/20
                        for axis in range(3)] for m in modules}
                    self.baseline_samples = None
                    self.state['baseline_ready'] = True
                    self.state['baseline_revision'] += 1

    def capture_baseline(self):
        with self.lock:
            state = self.snapshot()
            if state['status'] != 'streaming':
                raise ValueError('需要新鲜的有效传感器数据才能采集软件基线')
            self.baseline_samples = []
            self.state.update(baseline_count=0)

    def clear_baseline(self):
        with self.lock:
            self.baseline, self.baseline_samples = {}, None
            self.state.update(baseline_count=0, baseline_ready=False)
            self.state['baseline_revision'] += 1

    def snapshot(self):
        with self.lock:
            result = copy.deepcopy(self.state)
            result.update(sequence=0, age_ms=None, sensors=[], baseline_pending=self.baseline_samples is not None)
            if self.latest is not None:
                age = max(0., time.monotonic()-self.latest['received_monotonic'])
                result.update(sequence=self.latest['sequence'], age_ms=round(age*1000, 1),
                              host_time_ns=self.latest['host_time_ns'])
                if age > self.stale_after and result['status'] == 'streaming':
                    result['status'] = 'stale'
                for item in self.latest['sensors']:
                    module = item['module_index']
                    absolute = list(item['resultant_N'])
                    baseline = self.baseline.get(module, [0., 0., 0.])
                    delta = [a-b for a, b in zip(absolute, baseline)]
                    result['sensors'].append({'module_index': module, 'absolute_N': absolute,
                                              'delta_N': delta, 'baseline_N': baseline})
            return result

    def close(self):
        with self.lifecycle:
            self.stop_event.set()
            if self.thread is not None:
                self.thread.join(timeout=4.)
                if self.thread.is_alive():
                    raise RuntimeError('传感器线程仍在退出，请勿重新连接或拔插')
            with self.lock:
                if self.state['status'] != 'error':
                    self.state['status'] = 'disconnected'


class FlowReader:
    """Tail only application logs; never provides a motor-control API."""
    def __init__(self, path=None):
        self.explicit = Path(path) if path else None
        self.path, self.offset, self.partial = None, 0, b''
        self.lock, self.checked_at = threading.Lock(), 0.
        self.state = {'phase': 'idle', 'point': None, 'name': None, 'event': None,
                      'status': 'idle', 'hold_remaining_s': None, 'speech_mode': 'fixed_demo_not_force_control'}
        self.dwell_started_ns = None

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            if now-self.checked_at >= .2:
                self.checked_at = now
                choices = [self.explicit] if self.explicit else list((ROOT/'logs').glob('dwell_*/events.jsonl'))
                choices = [p for p in choices if p and p.is_file()]
                path = max(choices, key=lambda p: p.stat().st_mtime_ns) if choices else None
                if path != self.path:
                    self.path, self.offset, self.partial, self.dwell_started_ns = path, 0, b'', None
                    self.state.update(phase='idle', point=None, name=None, event=None, status='idle', error=None)
                if path:
                    try:
                        if path.stat().st_size < self.offset:
                            self.offset, self.partial = 0, b''
                        with path.open('rb') as stream:
                            stream.seek(self.offset)
                            data = self.partial+stream.read(2*1024*1024)
                            self.offset = stream.tell()
                        lines = data.split(b'\n')
                        self.partial = lines.pop()
                        for line in lines:
                            if not line:
                                continue
                            item = json.loads(line)
                            self.state.update(phase=item.get('phase', 'unknown'), event=item.get('event'),
                                              log_directory=str(path.parent))
                            if self.state['status'] not in ('aborted', 'complete'):
                                self.state['status'] = 'running'
                            if 'index' in item:
                                self.state['point'] = item['index']
                            if 'name' in item:
                                self.state['name'] = item['name']
                            if item.get('event') == 'right_dwell_started':
                                self.dwell_started_ns = item['time_ns']
                            if item.get('event') in ('right_dwell_complete', 'aborted', 'sequence_complete'):
                                self.dwell_started_ns = None
                            if item.get('event') == 'aborted':
                                self.state.update(status='aborted', error=item.get('error', '流程停止'))
                            if item.get('event') == 'sequence_complete':
                                self.state.update(status='complete', error=None)
                    except (OSError, ValueError, KeyError) as exc:
                        self.state.update(status='log_error', error=str(exc))
            result = copy.deepcopy(self.state)
            result['hold_remaining_s'] = (max(0., 5.-(time.time_ns()-self.dwell_started_ns)/1e9)
                                          if self.dwell_started_ns is not None else None)
            return result
