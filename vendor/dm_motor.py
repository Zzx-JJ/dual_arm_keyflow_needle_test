# Motor wire protocol adapted from the supplied DM controller.
import struct
import sys
import time
import serial
BAUDRATE = 921600
MOTOR_ID = 1
P_MAX = 12.5
V_MAX = 30.0
T_MAX = 10.0
KP_MAX = 500.0
KD_MAX = 5.0
LIMIT_POS_MIN = 0.0
LIMIT_POS_MAX = 9.0

def float_to_uint(x: float, xmin: float, xmax: float, bits: int) -> int:
    x = max(xmin, min(xmax, x))
    return int((x - xmin) * ((1 << bits) - 1) / (xmax - xmin))

def uint_to_float(x: int, xmin: float, xmax: float, bits: int) -> float:
    return float(x) * (xmax - xmin) / float((1 << bits) - 1) + xmin

def pack_can_send_frame(can_id: int, data: bytes, cmd: int=3) -> bytes:
    """封装达妙 USB2CAN 官方 30 字节发送帧"""
    return struct.pack('<2s B B I I B I B B B B 8s B', b'U\xaa', 30, cmd, 1, 10, 0, can_id, 0, 8, 0, 0, data, 0)

def unpack_can_recv_frame(raw_bytes: bytes):
    """解析达妙 USB2CAN 官方 16 字节接收帧"""
    if len(raw_bytes) != 16:
        return None
    (header, cmd, info, can_id, can_data, frame_end) = struct.unpack('<B B B I 8s B', raw_bytes)
    if cmd == 17 and frame_end == 85:
        err = can_data[0] >> 4
        q_uint = can_data[1] << 8 | can_data[2]
        dq_uint = can_data[3] << 4 | can_data[4] >> 4
        tau_uint = (can_data[4] & 15) << 8 | can_data[5]
        return {'can_id': can_id, 'err': err, 'pos': round(uint_to_float(q_uint, -P_MAX, P_MAX, 16), 3), 'vel': round(uint_to_float(dq_uint, -V_MAX, V_MAX, 12), 3), 'torque': round(uint_to_float(tau_uint, -T_MAX, T_MAX, 12), 3), 't_mos': can_data[6], 't_coil': can_data[7]}
    return None

class SkinStretchController:

    def __init__(self, motor_port, baudrate=BAUDRATE, motor_id=MOTOR_ID,pos_min=LIMIT_POS_MIN, pos_max=LIMIT_POS_MAX):
        if not (-P_MAX <= pos_min < pos_max <= P_MAX):
            raise ValueError(f'软限位需满足 -{P_MAX} <= pos_min < pos_max <= {P_MAX}, '
                             f'收到 [{pos_min}, {pos_max}]')
        self.pos_min = float(pos_min)
        self.pos_max = float(pos_max)
        self._clamp_warned = False
        self.ser = serial.Serial(motor_port, baudrate, timeout=0.01, write_timeout=0.1)
        try:
            self.motor_id = motor_id
            self.rx_buffer = bytearray()
            self.status = dict(pos=None, vel=0.0, torque=0.0, err=0, t_mos=0, t_coil=0)
            self.last_rx_time = 0.0
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            self.ser.write(b'm\r')
            time.sleep(0.3)
            self.ser.reset_input_buffer()
        except BaseException:
            self.ser.close()
            raise

    def _special_cmd(self, last_byte: int):
        frame = pack_can_send_frame(self.motor_id, bytes([255] * 7 + [last_byte]))
        for _ in range(20):
            self.ser.write(frame)
            self.ser.flush()
            time.sleep(0.002)
            self.update_feedback()

    def clear_error(self):
        self._special_cmd(251)
        print('>>> [2/4] 已清除电机错误标志 (0xFB)')

    def switch_to_mit_mode(self):
        data_buf = bytes([self.motor_id & 255, self.motor_id >> 8 & 255, 85, 10, 1, 0, 0, 0])
        self.ser.write(pack_can_send_frame(2047, data_buf))
        self.ser.flush()
        time.sleep(0.2)
        print('>>> [3/4] 已切换至 MIT 控制模式')

    def enable(self):
        self._special_cmd(252)
        print('>>> [4/4] 电机已使能 (0xFC，绿灯常亮)')

    def disable(self):
        self._special_cmd(253)
        print('\n>>> 电机已安全失能 (0xFD，释放力矩)')

    def clamp_pos(self, pos: float) -> float:
        """把位置指令限制在 [pos_min, pos_max]；被钳位时警告一次，避免静默截断。"""
        limited = max(self.pos_min, min(self.pos_max, pos))
        if abs(limited - pos) > 1e-9 and not self._clamp_warned:
            self._clamp_warned = True
            print(f'>>> 警告: 位置指令 {pos:.3f} rad 超出软限位 '
                  f'[{self.pos_min}, {self.pos_max}]，已钳位为 {limited:.3f} rad',
                  file=sys.stderr)
        return limited

    def send_mit(self, kp: float, kd: float, pos: float, vel: float=0.0, t_ff: float=0.0):
        safe_pos = self.clamp_pos(pos)
        kp_u = float_to_uint(kp, 0.0, KP_MAX, 12)
        kd_u = float_to_uint(kd, 0.0, KD_MAX, 12)
        q_u = float_to_uint(safe_pos, -P_MAX, P_MAX, 16)
        dq_u = float_to_uint(vel, -V_MAX, V_MAX, 12)
        tau_u = float_to_uint(t_ff, -T_MAX, T_MAX, 12)
        data = bytearray(8)
        data[0] = q_u >> 8 & 255
        data[1] = q_u & 255
        data[2] = dq_u >> 4
        data[3] = (dq_u & 15) << 4 | kp_u >> 8 & 15
        data[4] = kp_u & 255
        data[5] = kd_u >> 4
        data[6] = (kd_u & 15) << 4 | tau_u >> 8 & 15
        data[7] = tau_u & 255
        self.ser.write(pack_can_send_frame(self.motor_id, bytes(data)))
        self.ser.flush()

    def update_feedback(self) -> bool:
        if self.ser.in_waiting:
            self.rx_buffer.extend(self.ser.read(self.ser.in_waiting))
        if len(self.rx_buffer) > 512:
            self.rx_buffer = self.rx_buffer[-128:]
        got_new = False
        while len(self.rx_buffer) >= 16:
            if self.rx_buffer[1] == 17 and self.rx_buffer[15] == 85:
                fb = unpack_can_recv_frame(bytes(self.rx_buffer[:16]))
                if fb is not None and (self.rx_buffer[7] & 0x0F) == (self.motor_id & 0x0F):
                    self.status = fb
                    self.last_rx_time = time.monotonic()
                    got_new = True
                del self.rx_buffer[:16]
            else:
                del self.rx_buffer[0]
        return got_new
