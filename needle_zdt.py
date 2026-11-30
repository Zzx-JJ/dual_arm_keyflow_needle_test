"""ID2 linear / ID3 clamp protocol ported from the local Qt can_thread.cpp.

Only PythonCanTransport opens hardware, and only when explicitly constructed.
No motor ID1, homing commands, force sensor or Windows DLL are used here.
"""
import math
import struct
import time
from collections import deque
from dataclasses import dataclass

from runtime import Fault


CLAMP_STABLE_SECONDS = .3
CLAMP_STABLE_SAMPLES = 4
CLAMP_STABLE_SPAN_DEG = 1.


@dataclass(frozen=True)
class Frame:
    arbitration_id: int
    data: bytes
    is_extended_id: bool = True
    is_remote_frame: bool = False
    is_error_frame: bool = False


def packets(address, payload):
    if address not in (2, 3) or len(payload) < 2 or payload[-1] != 0x6B:
        raise Fault('无效的 ID2/ID3 协议请求')
    result = [Frame(address << 8, payload[:8])]
    for start in range(8, len(payload), 7):
        result.append(Frame((address << 8) | len(result), bytes([payload[0]]) + payload[start:start+7]))
    return result


def position_payload(degrees, rpm, acceleration, current_ma):
    if not math.isfinite(degrees) or abs(degrees) * 10 > 0xFFFFFFFF:
        raise Fault('电机位置不是有效有限数值')
    if not (1 <= rpm <= 2000 and 1 <= acceleration <= 65535 and 1 <= current_ma <= 65535):
        raise Fault('电机 profile 超出编码范围')
    # Same 0.1 degree / 0.1 RPM encoding and round-half-up as the Qt implementation.
    return (bytes([0xCD, int(degrees < 0)]) + struct.pack('>HHHI', acceleration,
            acceleration, rpm * 10, int(abs(degrees) * 10 + .5))
            + bytes([1, 0]) + struct.pack('>H', current_ma) + b'\x6b')


class PythonCanTransport:
    def __init__(self, config, usb_timeout_ms=50):
        if type(usb_timeout_ms) is not int or usb_timeout_ms not in (50, 100):
            raise Fault('USB单次等待只允许50或100ms')
        try:
            import can
        except ImportError as exc:
            raise Fault('缺少 CAN 依赖；请先安装 requirements-needle.txt') from exc
        self.can = can
        self.interface = config['interface']
        options = dict(interface=config['interface'], channel=config['channel'],
                       ignore_config=True)
        if config['interface'] == 'canalystii':
            options.update(device=config['device'], bitrate=config['bitrate'])
        self.bus = None
        try:
            self.bus = can.Bus(**options)
            if self.interface == 'canalystii':
                # Keep PyUSB bulk calls bounded as well as the motor reply deadline.
                self.bus.device._dev.default_timeout = usb_timeout_ms
        except Exception as exc:
            raise Fault(f'无法打开指定 USB-CAN/SocketCAN 接口：{exc}') from exc

    def send(self, frame):
        # Field test on this adapter: COMMAND_MESSAGE_STATUS reports a constant,
        # bogus tx_pending=18574 although a valid motor reply has already arrived.
        # Supplying a timeout makes canalystii poll that field and falsely fail.
        # Submit once (same semantics as Qt VCI_Transmit); exchange() still requires
        # a fresh matching motor reply. Never retry or infer arrival from this return.
        timeout = None if self.interface == 'canalystii' else .05
        self.bus.send(self.can.Message(arbitration_id=frame.arbitration_id,
                      data=frame.data, is_extended_id=True), timeout=timeout)

    def recv(self, timeout):
        return self.bus.recv(timeout)

    def close(self):
        if self.bus is not None:
            self.bus.shutdown()
            self.bus = None


class ZdtController:
    def __init__(self, transport, config, pump=lambda: None, event=lambda *a, **k: None):
        self.transport, self.c, self.pump, self.event = transport, config, pump, event
        self.initialized, self.clamped = False, False
        self.expected = {}  # Positions that must stay fixed between needle actions.
        self.before_move = None  # Optional staged bench gate; never changes automatic defaults.
        self.last_position_reply = {}

    def _drain(self):
        # Bounded, single-owner receive queue; never reuse an old successful reply.
        for _ in range(256):
            if self.transport.recv(0) is None:
                return
        raise Fault('CAN 接收队列持续繁忙；停止，不使用可能过期的状态')

    def exchange(self, address, payload, minimum=3):
        self.pump()
        self._drain()
        for frame in packets(address, payload):
            self.transport.send(frame)
        deadline = time.monotonic() + self.c['reply_timeout_s']
        while time.monotonic() < deadline:
            self.pump()
            frame = self.transport.recv(.005)
            if frame is None:
                continue
            if (not frame.is_extended_id or frame.is_remote_frame or frame.is_error_frame
                    or frame.arbitration_id != address << 8):
                continue
            # python-can's canalystii backend pads data to 8 bytes but preserves DLC.
            # The motor's 0x36 reply is 7 bytes; status/ack replies are 3 bytes.
            dlc = getattr(frame, 'dlc', len(frame.data))
            if not 0 <= dlc <= 8 or dlc > len(frame.data):
                raise Fault('CAN 回复 DLC 无效')
            data = bytes(frame.data[:dlc])
            if data and data[0] == payload[0]:
                if len(data) < minimum or data[-1] != 0x6B:
                    raise Fault(f'ID{address} 0x{payload[0]:02X} 回复格式不完整')
                return data
        raise Fault(f'ID{address} 0x{payload[0]:02X} 反馈超时')

    def ack(self, address, payload):
        reply = self.exchange(address, payload)
        if len(reply) != 3 or reply[1] not in (0x02, 0x9F):
            raise Fault(f'ID{address} 命令被拒绝：{reply.hex()}')

    def position(self, address):
        reply = self.exchange(address, b'\x36\x6b', 7)
        if len(reply) != 7 or reply[1] not in (0, 1):
            raise Fault(f'ID{address} 无效位置反馈')
        value = (-1 if reply[1] else 1) * int.from_bytes(reply[2:6], 'big') / 10.
        self.last_position_reply[address] = reply.hex()
        return value

    def status(self, address, require_enabled=True, allow_stall=False):
        reply = self.exchange(address, b'\x3a\x6b')
        if len(reply) != 3:
            raise Fault(f'ID{address} 无效状态反馈')
        flags = reply[1]
        if flags & 8 or (flags & 4 and not allow_stall) or (require_enabled and not flags & 1):
            raise Fault(f'ID{address} 未使能/堵转/堵转保护：0x{flags:02X}')
        return flags

    def enable(self, address):
        self.ack(address, b'\xf3\xab\x01\x00\x6b')
        self.status(address)

    def pause(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.pump()
            self.check_hold()
            time.sleep(.005)

    def move(self, address, degrees, rpm, acceleration, current_ma, timeout):
        if address not in (2, 3):
            raise Fault('只允许 ID2/ID3 运动')
        if address == 2 and not 0 <= degrees * self.c['mm_per_motor_degree'] <= 50.000001:
            raise Fault('ID2 位置超出 0..50 mm 软件行程')
        if address == 3 and not 0 <= degrees <= 60:
            raise Fault('ID3 位置超出夹爪 0..60 度行程')
        if self.before_move is not None:
            self.before_move(address, degrees, rpm)
        # Check all previously fixed positions AFTER the operator gate and BEFORE
        # submitting a new motion. A known clamp deviation must not first be
        # discovered only after starting ID2 travel.
        self.check_hold()
        self.expected.pop(address, None)
        self.status(address)
        self.event('needle_motion_sent', motor_id=address, target_deg=degrees, rpm=rpm)
        self.ack(address, position_payload(degrees, rpm, acceleration, current_ma))
        deadline, stable, last, stalled = time.monotonic() + timeout, 0, None, 0
        since, low, high = None, None, None
        recent = deque(maxlen=16)
        tolerance = 5. if address == 2 else 2.
        while time.monotonic() < deadline:
            self.check_hold()
            flags = self.status(address, allow_stall=True)
            actual = self.position(address)
            stalled = stalled+1 if flags & 4 else 0
            if stalled >= 6 and abs(actual-degrees) > tolerance:
                raise Fault(f'ID{address} 持续堵转且未到位')
            good = not flags & 4 and abs(actual-degrees) <= tolerance and (last is not None and abs(actual-last) <= tolerance / 2)
            now = time.monotonic()
            if address == 3:
                # Near-target samples during overshoot are not a settled clamp.
                # X-firmware 0x3A bit 0x02 means position reached. Keep the same
                # +/-2 degree target tolerance, but require a continuous narrow
                # position window as well as the driver's reached flag.
                good = good and bool(flags & 2)
                span = max(high, actual)-min(low, actual) if since is not None else 0.
                if stable and (not good or span > CLAMP_STABLE_SPAN_DEG):
                    self.event('needle_settling_reset', motor_id=address, target_deg=degrees,
                               actual_deg=actual, status_flags=flags, stable_samples=stable,
                               stable_seconds=now-since, span_deg=span)
                    stable, since, low, high = 0, None, None, None
                if good:
                    if since is None:
                        since, low, high = now, actual, actual
                    low, high = min(low, actual), max(high, actual)
                    stable += 1
                ready = (stable >= CLAMP_STABLE_SAMPLES and since is not None
                         and now-since >= CLAMP_STABLE_SECONDS)
                recent.append({'actual_deg': actual, 'status_flags': flags,
                               'stable_samples': stable,
                               'stable_seconds': now-since if since is not None else 0.})
            else:
                # Preserve ID2's existing arrival rule and timing.
                stable = stable + 1 if good else 0
                ready = stable >= 2
            last = actual
            if ready:
                self.expected[address] = degrees
                detail = ({'stable_samples': stable, 'stable_seconds': now-since,
                           'span_deg': high-low, 'status_flags': flags} if address == 3 else {})
                self.event('needle_arrival_verified', motor_id=address, target_deg=degrees,
                           actual_deg=actual, **detail)
                return
            self.pause(.05)
        if address == 3:
            self.event('needle_arrival_timeout', motor_id=address, target_deg=degrees,
                       recent_samples=list(recent), required_stable_seconds=CLAMP_STABLE_SECONDS,
                       required_stable_samples=CLAMP_STABLE_SAMPLES,
                       maximum_stable_span_deg=CLAMP_STABLE_SPAN_DEG)
        raise Fault(f'ID{address} 运动到位超时；不继续下一步')

    def z_mm(self):
        return self.position(2) * self.c['mm_per_motor_degree']

    def lift(self):
        if not self.initialized or not self.clamped:
            raise Fault('抬至 40 mm 前需初始化并夹针')
        self.event('needle_lift_start', working_z_mm=self.z_mm(), clamp_deg=self.position(3),
                   id3_position_reply_hex=self.last_position_reply.get(3))
        self.move(2, self.c['ready_z_mm'] / self.c['mm_per_motor_degree'],
                  self.rpm(self.c['lift_speed_mm_s']), 800, 1500, self.c['move_timeout_s'])

    def reset_after_release(self):
        if not self.initialized or self.clamped:
            raise Fault('最后下降至 0 mm 前需确认夹爪已经打开')
        self.status(3)
        if abs(self.position(3)-60.) > 2.:
            raise Fault('最后下降至 0 mm 前 ID3 未在 OPEN 位置')
        # Absolute working-coordinate move only. Do not clear coordinates or
        # command the clamp; ID3 must retain its verified OPEN position.
        self.move(2, self.c['final_z_mm'] / self.c['mm_per_motor_degree'],
                  self.rpm(self.c['lift_speed_mm_s']), 800, 1500, self.c['move_timeout_s'])

    def rpm(self, mm_s):
        return max(1, int(mm_s / self.c['mm_per_motor_degree'] / 6 + .5))

    def clamp(self):
        if not self.initialized:
            raise Fault('夹针前需初始化')
        self.move(3, 0., 10, 100, 3000, self.c['clamp_timeout_s'])
        self.clamped = True

    def release(self):
        if not self.initialized or not self.clamped:
            raise Fault('留针前夹针状态无效')
        self.move(3, 60., 10, 100, 3000, self.c['clamp_timeout_s'])
        self.clamped = False
        self.event('needle_clamp_open_verified', retained_needle=True,
                   physical_clearance='not_sensed')

    def initialize(self):
        # Qt current version: NO homing; clear ID3 current coordinate, OPEN, enable ID2.
        # Check the operator-restored ID2 zero before any motion. Never silently clear it.
        if self.initialized:
            raise Fault('本轮机构已初始化；禁止装针后重复初始化')
        self.position(3)
        actual_z = self.z_mm()
        if abs(actual_z) > self.c['z_tolerance_mm']:
            raise Fault(f'ID2 启动工作坐标 {actual_z:.3f} mm 不在手动恢复的 0 mm 附近；未自动归零')
        self.enable(3)
        self.ack(3, b'\x0a\x6d\x6b')
        if abs(self.position(3)) > 2.:
            raise Fault('ID3 当前位清零反馈不匹配')
        self.move(3, 60., 10, 100, 3000, self.c['clamp_timeout_s'])
        self.enable(2)
        if abs(self.z_mm()) > self.c['z_tolerance_mm']:
            raise Fault('ID2 初始化期间原坐标发生变化')
        self.expected[2] = 0.
        self.initialized = True
        self.event('needle_initialized', id2_reference='operator_restored_no_homing', id3_open=True)

    def ready(self):
        if not self.initialized or not self.clamped:
            raise Fault('装针尚未完成：请先夹针')
        self.check_hold()
        if abs(self.z_mm()-self.c['ready_z_mm']) > self.c['z_tolerance_mm']:
            raise Fault('ID2 尚未确认位于 40 mm；请先执行抬针')
        if abs(self.position(3)) > 2.:
            raise Fault('ID3 尚未处于夹针位置')

    def insert(self, parameters):
        self.ready()
        surface = self.c['ready_z_mm']
        targets = (surface-parameters['first_depth_mm'], surface-parameters['depth_mm'])
        first_started = time.monotonic()
        self.move(2, targets[0] / self.c['mm_per_motor_degree'], self.rpm(parameters['first_speed_mm_s']),
                  600, 1500, self.c['move_timeout_s'])
        # Preserve the requested first-stage duration; it is never a substitute for arrival.
        self.pause(max(0., parameters['first_time_s']-(time.monotonic()-first_started)))
        self.move(2, targets[1] / self.c['mm_per_motor_degree'], self.rpm(parameters['second_speed_mm_s']),
                  600, 1500, self.c['move_timeout_s'])
        self.event('needle_insertion_complete', depth_mm=parameters['depth_mm'], working_z_mm=targets[1])

    def check_hold(self):
        for address, target in list(self.expected.items()):
            flags = self.status(address)
            actual = self.position(address)
            tolerance = 5. if address == 2 else 2.
            difference = actual-target
            if abs(difference) > tolerance:
                self.event('needle_hold_violation', motor_id=address, target_deg=target,
                           actual_deg=actual, error_deg=difference, tolerance_deg=tolerance,
                           status_flags=flags, position_reply_hex=self.last_position_reply.get(address))
                raise Fault(f'ID{address} 在保持阶段偏离已确认位置：实际{actual:.3f}度，'
                            f'目标{target:.3f}度，偏差{difference:+.3f}度，允许±{tolerance:g}度')

    def stop(self):
        failures = []
        # Best effort, both axes attempted even if one send fails. No disable, retract or reset.
        for address in (2, 3):
            try:
                for frame in packets(address, b'\xfe\x98\x00\x6b'):
                    self.transport.send(frame)
            except Exception as exc:
                failures.append(f'ID{address}: {exc}')
        self.event('needle_stop_requested', failures=failures, stop_verified=False)
        return failures

    def close(self):
        self.transport.close()


class SimulatedTransport:
    """In-memory motor protocol model; no CAN/USB modules are imported."""
    def __init__(self, fault=None):
        self.positions, self.enabled, self.queue = {2: 0., 3: 0.}, set(), []
        self.parts, self.commands = {}, []
        self.fault, self.closed, self.release_done = fault, False, False

    def send(self, frame):
        address, packet = frame.arbitration_id >> 8, frame.arbitration_id & 255
        self.commands.append((frame.arbitration_id, frame.data.hex()))
        if packet == 0:
            self.parts[address] = bytes(frame.data)
        else:
            self.parts[address] += bytes(frame.data[1:])
        p = self.parts[address]
        if p[0] == 0xCD and len(p) < 17:
            return
        f = p[0]
        if f == 0x36:
            raw = int(abs(self.positions[address])*10+.5)
            data = bytes([f, int(self.positions[address] < 0)]) + raw.to_bytes(4, 'big') + b'\x6b'
        elif f == 0x3A:
            data = bytes([f, (1 if address in self.enabled else 0) | 2, 0x6B])
        else:
            if f == 0xF3:
                self.enabled.add(address)
            if f == 0x0A:
                self.positions[address] = 0.
            if f == 0xCD:
                target = (-1 if p[1] else 1) * int.from_bytes(p[8:12], 'big') / 10.
                is_return_lift = address == 2 and target > 8500 and 0 < self.positions[2] < 8500
                is_release = address == 3 and target == 60 and 2 in self.enabled
                stuck = ((self.fault == 'lift_stuck' and is_return_lift)
                         or (self.fault == 'final_lower_stuck' and address == 2
                             and target == 0 and self.positions[2] > 0 and self.release_done)
                         or (self.fault == 'release_stuck' and is_release))
                if not stuck:
                    self.positions[address] = target
                if is_release and not stuck:
                    self.release_done = True
            data = bytes([f, 2, 0x6B])
        if self.fault != 'no_reply':
            self.queue.append(Frame(address << 8, data))

    def recv(self, timeout):
        return self.queue.pop(0) if self.queue else None

    def close(self):
        self.closed = True
