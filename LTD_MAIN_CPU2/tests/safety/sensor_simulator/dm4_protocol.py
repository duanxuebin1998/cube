"""DM4 普通 V4.0 对端；依据仓库 2026-10-24 参数定义及 72 字节上报格式。"""
import json
import math
from pathlib import Path
import struct

COMMANDS = b'RWDSLC'
ACTIVE_PARAMETERS = tuple(range(13)) + (20, 21)
INTEGER_PARAMETERS = {2, 4, 13, 14, 15, 18, 19, 65, 66, 67, 68, 69, 153, 154}
NEW_DATA_MASK = 0xE00


def crc16_modbus(data: bytes) -> int:
    """与 my_crc.c 的 CRC16_Calculate 一致：初值 FFFF、反射多项式 A001。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return crc


def pack_value(kind: str, text: str) -> bytes:
    try:
        if kind == 'float32':
            value = float(text)
            if math.isinf(value):
                raise ValueError('浮点值须为有限值或 NaN')
            return struct.pack('<f', value)
        value = int(text, 16 if text.strip().lower().lstrip('-').startswith('0x') else 10)
        return struct.pack('<I' if kind == 'hex32' else '<i', value)
    except (ValueError, OverflowError, struct.error) as exc:
        raise ValueError(f'普通 DM4 参数值无效：{exc}') from exc


def describe_value(parameter: int, raw: bytes) -> str:
    if parameter == 2:
        return f'0x{int.from_bytes(raw, "little"):08X}'
    fmt = '<i' if parameter in INTEGER_PARAMETERS or 26 <= parameter <= 64 else '<f'
    return str(struct.unpack(fmt, raw)[0])


class Dm4Peer:
    """只维护电脑上的参数银行；W65～160落本机文件，不写真实设备。"""
    def __init__(self, settings, memory_path: Path):
        self.memory_path = memory_path
        self.parameters = {index: bytes(4) for index in range(161)}
        self.sequence = 0
        self.next_sample = 0.0
        self.previous = None
        self.restored = False
        self.apply(settings)
        for code, value in ((68, 15), (69, 3)):
            if code not in settings.overrides:
                self.parameters[code] = struct.pack('<i', value)
        if settings.values['dm4_restore_memory'] and memory_path.exists():
            saved = json.loads(memory_path.read_text(encoding='utf-8'))
            if saved.get('schema') != 1:
                raise ValueError('普通 DM4 参数记忆文件版本不支持')
            for key, value in saved['parameters'].items():
                code, raw = int(key), bytes.fromhex(value)
                self.validate_writable(code, raw)
                self.parameters[code] = raw
            self.restored = True
            # 本次显式参数覆盖优先于上次主机写入的记忆。
            self.parameters.update(settings.overrides)

    @staticmethod
    def validate_writable(code: int, raw: bytes):
        if not 65 <= code <= 160 or len(raw) != 4:
            raise ValueError('普通 DM4 可写参数范围为 65～160，数据须为 4 字节')
        value = int.from_bytes(raw, 'little', signed=True)
        limits = {65: (0, 1), 66: (0, 255), 68: (1, 60), 69: (1, 10),
                  153: (0, 1), 154: (0, 4095)}
        if code in limits and not limits[code][0] <= value <= limits[code][1]:
            raise ValueError(f'普通 DM4 参数 {code} 超出协议范围')

    @property
    def address(self):
        return int.from_bytes(self.parameters[66], 'little')

    @property
    def communication(self):
        return int.from_bytes(self.parameters[65], 'little')

    @property
    def status_word(self):
        return int.from_bytes(self.parameters[2], 'little')

    def set_status(self, value):
        self.parameters[2] = struct.pack('<I', value)

    def apply(self, settings):
        values = settings.values
        mapping = {
            0: ('software_version', '<f', 100), 1: ('dm4_protocol_version', '<f', 100),
            2: ('status_raw', '<I', 1), 3: ('magnetic_zero', '<f', 1000),
            4: ('frequency', '<i', 1000), 5: ('capacitance', '<f', 1000),
            6: ('temperature', '<f', 100), 7: ('density', '<f', 100),
            8: ('dynamic_viscosity', '<f', 100), 9: ('kinematic_viscosity', '<f', 100),
            10: ('voltage', '<f', 1000), 11: ('angle_x', '<f', 100),
            12: ('angle_y', '<f', 100), 65: ('dm4_communication', '<i', 1),
            66: ('dm4_address', '<i', 1), 67: ('dm4_sensor_id', '<i', 1),
        }
        removed = set(self.previous.overrides if self.previous else ()) - set(settings.overrides)
        for code in removed:
            if code not in mapping:
                self.parameters[code] = struct.pack('<i', {68: 15, 69: 3}.get(code, 0))
        for code, (key, fmt, divisor) in mapping.items():
            if self.previous is None or code in removed or values[key] != self.previous.values[key]:
                value = values[key] / divisor if fmt == '<f' else values[key] // divisor
                self.parameters[code] = struct.pack(fmt, value)
        for code, raw in settings.overrides.items():
            if self.previous is None or self.previous.overrides.get(code) != raw:
                self.parameters[code] = raw
        self.previous = settings

    def persist(self):
        record = {'schema': 1, 'parameters': {str(code): self.parameters[code].hex()
                  for code in range(65, 161)}}
        temporary = self.memory_path.with_suffix('.tmp')
        temporary.write_text(json.dumps(record, indent=2), encoding='utf-8')
        temporary.replace(self.memory_path)

    def sample(self, now):
        if now < self.next_sample:
            return
        status = self.status_word
        for code, bit in ((6, 9), (7, 10), (8, 11)):
            if math.isfinite(struct.unpack('<f', self.parameters[code])[0]):
                status |= 1 << bit
            else:
                status &= ~(1 << bit)
        self.set_status(status)
        self.next_sample = now + self.previous.values['dm4_period_ms'] / 1000

    def control(self, request: bytes) -> tuple[bytes, str]:
        address, command, parameter = request[0], request[1], request[6]
        if address not in (0, self.address):
            return b'', f'DM4 地址 {address} 与本机 {self.address} 不符，未应答'
        reply_address = address or self.address
        data = request[2:6]
        response_data = data
        response_parameter = parameter
        detail = f'DM4 {chr(command)}{parameter:02d}'
        try:
            if command == ord('R'):
                if parameter > 160 or data != bytes(4):
                    raise ValueError('读取地址/数据格式错误')
                response_data = self.parameters[parameter]
                if parameter == 2:
                    self.set_status(self.status_word & ~NEW_DATA_MASK)
                detail += ' = ' + describe_value(parameter, response_data)
            elif command == ord('W'):
                self.validate_writable(parameter, data)
                previous = self.parameters[parameter]
                self.parameters[parameter] = data
                try:
                    self.persist()
                except OSError:
                    self.parameters[parameter] = previous
                    raise
                detail += ' = ' + describe_value(parameter, data) + '（已保存至软件参数记忆）'
            else:
                if parameter != 0 or data != bytes(4):
                    raise ValueError('控制命令的参数和数据须为 0')
                status = self.status_word
                if command == ord('D'):
                    status = (status & ~0x1E7) | 0x60
                elif command == ord('S'):
                    status = (status & ~0x1E7) | 0x81
                elif command == ord('L'):
                    status ^= 1 << 3
                    status = (status & ~(3 << 14)) | (0 if status & (1 << 3) else 1 << 14)
                elif command == ord('C'):
                    status ^= 1 << 4
                self.set_status(status)
                detail += f' → R02=0x{status:08X}'
        except ValueError as exc:
            response_parameter = 0xFF
            response_data = bytes(4)
            detail += f' 拒绝：{exc}'
        response = bytes((reply_address, command | 0x80)) + response_data + bytes((response_parameter,))
        return response + bytes((sum(response) & 0xFF,)), detail

    def active_frame(self, corrupt=False):
        header = b'\x55\xAA\x01\xA1' + struct.pack('<BHBH', self.address, self.sequence, 15, 60)
        frame = header + b''.join(self.parameters[code] for code in ACTIVE_PARAMETERS)
        frame += struct.pack('<H', crc16_modbus(frame))
        self.sequence = (self.sequence + 1) & 0xFFFF
        self.set_status(self.status_word & ~NEW_DATA_MASK)
        return frame[:-1] + bytes((frame[-1] ^ 1,)) if corrupt else frame
