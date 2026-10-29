"""普通 DM4 V4.0 与 SensorSafe V2 电脑串口模拟器；启动时不打开串口。"""
from __future__ import annotations

import argparse
import ctypes as ct
from collections import deque
from dataclasses import dataclass, field as data_field, replace
from datetime import datetime
from decimal import Decimal, InvalidOperation
import json
import os
from pathlib import Path
import queue
import struct
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, scrolledtext, ttk

from dm4_protocol import COMMANDS, Dm4Peer, describe_value, pack_value


BAUDRATE = 9600
APP_VERSION = '1.2.1'
PROTOCOLS = ('自动（普通 DM4 + SensorSafe）', '普通 DM4 V4.0', '安全 SensorSafe V2')
PAYLOAD = struct.Struct('<HBxHHIiIIhiiiHhh')
MODES = ('正常', '暂停周期回报（超时）', '完全掉线（不应答）', '周期帧 CRC 错误', '信号质量差')
STATES = ('等待 HELLO', '已握手，等待 START', '周期回报中', '已收到 STOP', '对端故障锁存')
RESULTS = ('OK', 'INVALID_ARGUMENT', 'BUFFER_TOO_SMALL', 'BAD_SOF', 'BAD_LENGTH',
           'BAD_FRAME_TYPE', 'BAD_WIRE_FORMAT_VERSION', 'BAD_COMMAND', 'BAD_TRANSACTION_SEQ',
           'BAD_RESULT_CODE', 'BAD_RESERVED', 'BAD_SESSION', 'BAD_CRC', 'BAD_PROFILE',
           'PROFILE_NOT_ADMITTED', 'BAD_PROFILE_CONFIG', 'BAD_SAFETY_PARAM', 'BAD_STATUS',
           'BAD_DIAGNOSTIC', 'DATA_INVALID', 'DATA_STALE', 'BUSY', 'TX_BLOCKED', 'TIMEOUT',
           'WRONG_SOURCE', 'BAD_SEQUENCE', 'DEADLINE_EXPIRED', 'STATE_ERROR', 'SNAPSHOT_INVALID',
           'IDENTITY_CONFLICT', 'SEQUENCE_EXHAUSTED')


@dataclass(frozen=True)
class Field:
    key: str
    title: str
    default: str
    scale: int
    minimum: int
    maximum: int

    def parse(self, text: str) -> int:
        """界面用工程单位；仅在线格式允许的精度和整数范围内转换。"""
        try:
            value = (Decimal(int(text, 16)) if text.strip().lower().startswith('0x')
                     else Decimal(text)) * self.scale
            if not value.is_finite() or value != value.to_integral_value():
                raise ValueError('精度不符合字段倍率')
            result = int(value)
            if not self.minimum <= result <= self.maximum:
                raise ValueError('超出线格式范围')
            return result
        except (ValueError, InvalidOperation, OverflowError) as exc:
            raise ValueError(f'{self.title}：{exc}') from exc


SAMPLE_FIELDS = (
    Field('field_valid_mask', '字段有效位（十六进制）', '0x1FFF', 1, 0, 0x1FFF),
    Field('signal_quality', '信号质量（0～100）', '100', 1, 0, 100),
    Field('software_version', '传感器软件版本', '1.00', 100, 0, 65535),
    Field('storage_version', '存储版本', '1.00', 100, 0, 65535),
    Field('status_raw', 'DM4 R02 状态字', '0x99', 1, 0, 0xFFFFFFFF),
    Field('magnetic_zero', '磁零点（mV）', '1200', 1, -2147483648, 2147483647),
    Field('frequency', '液位频率（Hz）', '5300.000', 1000, 0, 0xFFFFFFFF),
    Field('capacitance', '水电容（pF）', '50.000', 1000, 0, 0xFFFFFFFF),
    Field('temperature', '温度（℃）', '25.00', 100, -32768, 32767),
    Field('density', '密度（kg/m³）', '800.00', 100, -2147483648, 2147483647),
    Field('dynamic_viscosity', '动力黏度（cP）', '1.00', 100, -2147483648, 2147483647),
    Field('kinematic_viscosity', '运动黏度（cSt）', '1.25', 100, -2147483648, 2147483647),
    Field('voltage', '供电电压（V）', '24.000', 1000, 0, 65535),
    Field('angle_x', 'X 角度（°）', '0.00', 100, -32768, 32767),
    Field('angle_y', 'Y 角度（°）', '0.00', 100, -32768, 32767),
)
IDENTITY_FIELDS = (
    Field('address', '传感器地址', '2', 1, 2, 254),
    Field('device_id', '设备身份（64 位）', '0x53494D444D340001', 1, 1, 0xFFFFFFFFFFFFFFFF),
    Field('catalog_crc', '目录摘要', '0x00000000', 1, 0, 0xFFFFFFFF),
    Field('sensor_nonce', '传感器 nonce 起点', '1', 1, 1, 0xFFFFFFFF),
    Field('period_ms', '周期回报间隔（ms）', '500', 1, 120, 65535),
    Field('profile_crc', 'Profile 配置摘要', '0x00000000', 1, 0, 0xFFFFFFFF),
    Field('parameter_crc', '安全参数摘要', '0x00000000', 1, 0, 0xFFFFFFFF),
)
HEADER_FIELDS = (
    Field('age_ms', '额外数据年龄（ms）', '0', 1, 0, 65533),
    Field('safety_status', '公共安全状态位', '0x007F', 1, 0, 0x7F),
    Field('safety_diag', '附加诊断位', '0x0000', 1, 0, 0x3FFF),
    Field('response_delay', '控制响应延迟（ms）', '10', 1, 0, 10000),
)
DM4_FIELDS = (
    Field('dm4_address', '普通 DM4 地址', '1', 1, 0, 255),
    Field('dm4_communication', '通信方式（0主动 / 1交互）', '1', 1, 0, 1),
    Field('dm4_protocol_version', 'R01 版本', '4.00', 100, 0, 65535),
    Field('dm4_sensor_id', 'R67 传感器编号', '0', 1, 0, 2147483647),
    Field('dm4_period_ms', '采样 / 上报周期（ms）', '500', 1, 120, 65535),
    Field('dm4_restore_memory', '恢复上次主机写入（0否 / 1是）', '1', 1, 0, 1),
)
ALL_FIELDS = IDENTITY_FIELDS + SAMPLE_FIELDS + HEADER_FIELDS + DM4_FIELDS


@dataclass(frozen=True)
class Settings:
    values: dict[str, int]
    payload: bytes
    mode: str
    protocol: str = PROTOCOLS[2]
    overrides: dict[int, bytes] = data_field(default_factory=dict)

    @classmethod
    def parse(cls, raw: dict[str, str], mode: str = '正常', protocol: str = PROTOCOLS[2],
              overrides: dict[int, bytes] | None = None) -> 'Settings':
        if mode not in MODES:
            raise ValueError('未知模拟模式')
        if protocol not in PROTOCOLS:
            raise ValueError('未知协议选择')
        values = {field.key: field.parse(raw.get(field.key, field.default)) for field in ALL_FIELDS}
        overrides = dict(overrides or {})
        for code, data in overrides.items():
            if not isinstance(code, int) or not 0 <= code <= 160 or len(data) != 4:
                raise ValueError('普通 DM4 参数覆盖须为 0～160 和 4 字节值')
            if code >= 65:
                Dm4Peer.validate_writable(code, data)
        if protocol != PROTOCOLS[2] and 4 not in overrides and values['frequency'] % 1000:
            raise ValueError('普通 DM4 的 R04 是整数 Hz；小数 Hz 请选仅安全协议，或单独覆盖普通参数 4')
        return cls(values, PAYLOAD.pack(*(values[field.key] for field in SAMPLE_FIELDS)), mode, protocol, overrides)


def result_name(code: int) -> str:
    return RESULTS[code] if 0 <= code < len(RESULTS) else str(code)


class NativePeer:
    """只在一个串口线程中使用；协议身份、状态和编码归原 C 实现。"""
    def __init__(self, library: Path, settings: Settings):
        self.lib = ct.CDLL(str(library.resolve()))
        signatures = {
            'sim_create': ([ct.POINTER(ct.c_uint32), ct.c_uint64, ct.c_void_p, ct.POINTER(ct.c_int)], ct.c_void_p),
            'sim_destroy': ([ct.c_void_p], None),
            'sim_set_sample': ([ct.c_void_p, ct.c_void_p], ct.c_int),
            'sim_control': ([ct.c_void_p, ct.c_void_p, ct.c_size_t, ct.c_uint64, ct.c_void_p], ct.c_int),
            'sim_runtime': ([ct.c_void_p, ct.c_uint16, ct.c_uint16, ct.c_uint16, ct.c_uint8, ct.c_void_p], ct.c_int),
            'sim_status': ([ct.c_void_p, ct.POINTER(ct.c_uint64)], ct.c_int),
            'sim_peek_length': ([ct.c_void_p, ct.c_size_t], ct.c_int),
            'sim_validate_frame': ([ct.c_void_p, ct.c_size_t], ct.c_int),
            'sim_crc32c': ([ct.c_void_p, ct.c_size_t], ct.c_uint32),
        }
        for name, (arguments, returned) in signatures.items():
            function = getattr(self.lib, name)
            function.argtypes, function.restype = arguments, returned
        values = settings.values
        config = (ct.c_uint32 * 6)(*(values[key] for key in
            ('address', 'catalog_crc', 'sensor_nonce', 'period_ms', 'profile_crc', 'parameter_crc')))
        error = ct.c_int()
        self.handle = self.lib.sim_create(config, values['device_id'], settings.payload, ct.byref(error))
        if not self.handle:
            raise ValueError(f'模拟器配置被拒绝：{result_name(error.value)}')

    def close(self):
        if self.handle:
            self.lib.sim_destroy(self.handle)
            self.handle = None

    def set_sample(self, payload: bytes):
        result = self.lib.sim_set_sample(self.handle, payload)
        if result:
            raise ValueError(f'采样值被拒绝：{result_name(result)}')

    def status(self) -> tuple[int, ...]:
        data = (ct.c_uint64 * 6)()
        self.lib.sim_status(self.handle, data)
        return tuple(data)

    def control(self, frame: bytes, now_ms: int) -> bytes:
        output = ct.create_string_buffer(120)
        length = self.lib.sim_control(self.handle, frame, len(frame), now_ms, output)
        if length < 0:
            raise ValueError(f'控制请求被拒绝：{result_name(-length)}')
        return output.raw[:length]

    def runtime(self, settings: Settings) -> bytes:
        values = settings.values
        output = ct.create_string_buffer(120)
        length = self.lib.sim_runtime(self.handle, values['age_ms'] + 2,
            values['safety_status'], values['safety_diag'],
            settings.mode == '信号质量差', output)
        if length < 0:
            raise ValueError(f'生成运行帧失败：{result_name(-length)}')
        frame = output.raw[:length]
        if frame and settings.mode == '周期帧 CRC 错误':
            frame = frame[:-1] + bytes([frame[-1] ^ 1])
        return frame


class FrameParser:
    """同一字节流拆两种请求；整帧消费回显，避免把载荷误识别成另一协议。"""
    def __init__(self, peer: NativePeer):
        self.peer = peer
        self.buffer = bytearray()
        self.last_byte_at = 0.0

    def feed(self, data: bytes, now: float) -> list[bytes]:
        if self.buffer and now - self.last_byte_at > 0.3:
            self.buffer.clear()
        if data:
            self.last_byte_at = now
            self.buffer.extend(data)
        frames = []
        while len(self.buffer) >= 2:
            safe = self.buffer[:2] == b'\xA5\x5A'
            active = self.buffer[:2] == b'\x55\xAA'
            normal = self.buffer[1] in COMMANDS
            echo = (self.buffer[1] & 0x7F) in COMMANDS and self.buffer[1] & 0x80
            if safe:
                if len(self.buffer) < 4:
                    break
                length = self.buffer[3]
                valid = (self.buffer[2] in (0xC1, 0xC2) and 24 <= length <= 64 or
                         self.buffer[2] == 0xA2 and 48 <= length <= 120)
                if not valid:
                    del self.buffer[0]
                    continue
            elif active:
                if len(self.buffer) < 4:
                    break
                if self.buffer[2:4] != b'\x01\xA1':
                    del self.buffer[0]
                    continue
                length = 72
            elif normal or echo:
                length = 8
            else:
                del self.buffer[0]
                continue
            if len(self.buffer) < length:
                break
            frame = bytes(self.buffer[:length])
            if (normal or echo) and not (safe or active) and sum(frame[:7]) & 0xFF != frame[7]:
                del self.buffer[0]
                continue
            del self.buffer[:length]
            if (safe and frame[2] == 0xC1) or (normal and not active and not safe):
                frames.append(frame)
        return frames


class SerialWorker(threading.Thread):
    """串口工作线程；所有板端通信必须由用户点击连接后才发生。"""
    def __init__(self, library: Path, port: str, settings: Settings, run_dir: Path, events: queue.Queue):
        super().__init__(daemon=True)
        self.library, self.port_name, self.settings = library, port, settings
        self.run_dir, self.events = run_dir, events
        self.stop_event = threading.Event()
        self.commands = queue.Queue()
        self.rx_count = self.tx_count = self.rx_bytes = self.tx_bytes = 0
        self.log_file = None

    def emit(self, kind: str, **data):
        record = {'time': datetime.now().isoformat(timespec='milliseconds'), 'kind': kind, **data}
        if self.log_file and kind != 'status':
            try:
                self.log_file.write(json.dumps(record, ensure_ascii=False) + '\n')
                self.log_file.flush()
            except OSError:
                failed_log, self.log_file = self.log_file, None
                failed_log.close()
                raise
        try:
            self.events.put_nowait(record)
        except queue.Full:
            # 界面只保留最近事件，保证最终关闭消息仍能送达；文件保留全部原始收发。
            try:
                self.events.get_nowait()
            except queue.Empty:
                pass
            self.events.put_nowait(record)

    def write_frame(self, serial_port, frame: bytes, detail=''):
        if self.stop_event.is_set():
            return
        started = time.monotonic()
        written = serial_port.write(frame)
        self.tx_count += 1
        self.tx_bytes += written
        if len(frame) == 92 and frame.startswith(b'\xA5\x5A\xA2'):
            sample = PAYLOAD.unpack(frame[44:88])
            detail = f'SensorSafe 频率={sample[6]/1000:.3f} Hz，质量={sample[1]}，序号={int.from_bytes(frame[20:24], "little")}'
        self.emit('TX', hex=frame[:written].hex(' ').upper(), length=written,
                  detail=detail or '已交给串口发送')
        if written != len(frame):
            raise OSError(f'串口只写出 {written}/{len(frame)} 字节')
        wire_end = started + len(frame) * 10 / BAUDRATE
        while serial_port.out_waiting or time.monotonic() < wire_end:
            if time.monotonic() - started > 1.0:
                raise TimeoutError('串口发送未在 1 秒内完成')
            if self.stop_event.wait(0.002):
                return

    def sync_dm4_config(self, dm4):
        values = dict(self.settings.values)
        current = {'dm4_address': dm4.address, 'dm4_communication': dm4.communication,
                   'dm4_sensor_id': int.from_bytes(dm4.parameters[67], 'little', signed=True)}
        values.update(current)
        self.settings = replace(self.settings, values=values)
        dm4.previous = self.settings
        self.emit('normal_config', values=current)

    def run(self):
        peer = serial_port = None
        try:
            import serial
            self.run_dir.mkdir(parents=True, exist_ok=True)
            path = self.run_dir / f'session-{datetime.now():%Y%m%d-%H%M%S-%f}.jsonl'
            self.log_file = path.open('x', encoding='utf-8')
            peer = NativePeer(self.library, self.settings) if self.settings.protocol != PROTOCOLS[1] else None
            dm4 = Dm4Peer(self.settings, self.run_dir / 'dm4-memory.json') if self.settings.protocol != PROTOCOLS[2] else None
            parser = FrameParser(peer)
            serial_port = serial.Serial(port=None, baudrate=BAUDRATE,
                                        bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
                                        stopbits=serial.STOPBITS_ONE, timeout=0.01,
                                        write_timeout=0.5, rtscts=False, dsrdtr=False)
            serial_port.rts = False
            serial_port.dtr = False
            serial_port.port = self.port_name
            serial_port.open()
            self.emit('info', message=f'已连接 {self.port_name}，9600 / 8N1；日志：{path}')
            self.emit('info', message=f'协议选择：{self.settings.protocol}；原始 RX/TX 均显示，即使尚未拼成有效帧')
            if dm4 and dm4.restored:
                self.emit('info', message=f'已恢复普通 DM4 参数记忆：地址={dm4.address}，通信方式={dm4.communication}；面板“应用”可修改')
                self.sync_dm4_config(dm4)
            self.emit('config', values=self.settings.values, mode=self.settings.mode,
                      protocol=self.settings.protocol, overrides={str(k): v.hex() for k, v in self.settings.overrides.items()})
            origin = time.monotonic()
            next_report = origin
            next_dm4 = origin + self.settings.values['dm4_period_ms'] / 1000
            active_protocol = 'dm4' if dm4 else 'safe'
            last_status = 0.0
            while not self.stop_event.is_set():
                try:
                    update = self.commands.get_nowait()
                except queue.Empty:
                    update = None
                if update is not None:
                    if peer:
                        peer.set_sample(update.payload)
                    if dm4:
                        dm4.apply(update)
                        dm4.persist()
                    self.settings = update
                    self.emit('config', values=update.values, mode=update.mode,
                              protocol=update.protocol, overrides={str(k): v.hex() for k, v in update.overrides.items()})
                    self.emit('info', message='参数已应用，将用于下一帧；会话与序号没有重置')
                data = serial_port.read(min(max(serial_port.in_waiting, 1), 1024))
                now = time.monotonic()
                if data:
                    self.rx_bytes += len(data)
                    self.emit('RX_BYTES', hex=data.hex(' ').upper(), length=len(data))
                requests = parser.feed(data, now)
                if dm4:
                    dm4.sample(now)
                # 普通主动帧到期优先；不在对方尚未收完的半帧中间发送。
                if dm4 and active_protocol == 'dm4' and dm4.communication == 0 and now >= next_dm4 and not parser.buffer:
                    if self.settings.mode not in ('暂停周期回报（超时）', '完全掉线（不应答）'):
                        self.write_frame(serial_port, dm4.active_frame(self.settings.mode == '周期帧 CRC 错误'),
                                         '普通 DM4 主动上报：72 字节，CRC16/MODBUS')
                    next_dm4 = now + self.settings.values['dm4_period_ms'] / 1000
                for request in requests:
                    self.rx_count += 1
                    ordinary = len(request) == 8
                    self.emit('RX', length=len(request), detail='普通 DM4 请求帧' if ordinary else 'SensorSafe 控制候选帧')
                    if self.settings.mode == '完全掉线（不应答）':
                        self.emit('info', message='按完全掉线设置忽略请求')
                        continue
                    if (ordinary and not dm4) or (not ordinary and not peer):
                        self.emit('info', message='请求属于另一协议，当前手动协议选择不处理；可断开后改为自动识别')
                        continue
                    if ordinary and peer and peer.status()[0] == 2:
                        self.emit('info', message='SensorSafe 正在回报，收到普通 DM4 请求；等待安全 STOP 后再切回普通协议')
                        continue
                    if self.stop_event.wait(self.settings.values['response_delay'] / 1000):
                        break
                    try:
                        if ordinary:
                            response, detail = dm4.control(request)
                            if response:
                                active_protocol = 'dm4'
                                self.write_frame(serial_port, response, detail)
                                if request[1] == ord('W') and response[6] in (65, 66, 67):
                                    self.sync_dm4_config(dm4)
                                if request[1] == ord('W') and request[6] == 65:
                                    next_dm4 = time.monotonic() + self.settings.values['dm4_period_ms'] / 1000
                            else:
                                self.emit('info', message=detail)
                            continue
                        response = peer.control(request, int((time.monotonic() - origin) * 1000))
                    except ValueError as exc:
                        self.emit('error', message=str(exc))
                        continue
                    self.write_frame(serial_port, response)
                    if response[10] == 0:
                        active_protocol = 'safe'
                    # 控制优先；START成功才可发快报，新HELLO和STOP沿原对端停旧流。
                    next_report = time.monotonic() + 0.010
                    if response[10] != 0:
                        self.emit('error', message=f'响应拒绝码 0x{response[10]:02X}；身份/摘要不会自动照抄请求')
                now = time.monotonic()
                state = peer.status() if peer else (0, 0, 0, 0, 0, 0)
                if active_protocol == 'safe' and state[0] == 2 and now >= next_report and not parser.buffer:
                    if self.settings.mode not in ('暂停周期回报（超时）', '完全掉线（不应答）'):
                        self.write_frame(serial_port, peer.runtime(self.settings))
                    # 迟到不突发补发多帧；记录实际电脑串口节奏。
                    next_report = now + self.settings.values['period_ms'] / 1000
                if now - last_status >= 0.2:
                    self.emit('status', state=state, rx=self.rx_count, tx=self.tx_count,
                              rx_bytes=self.rx_bytes, tx_bytes=self.tx_bytes, protocol=active_protocol,
                              dm4_address=dm4.address if dm4 else 0, dm4_communication=dm4.communication if dm4 else 1,
                              dm4_status=dm4.status_word if dm4 else 0)
                    last_status = now
        except Exception as exc:
            self.emit('error', message=f'{type(exc).__name__}: {exc}')
        finally:
            if serial_port is not None:
                try:
                    serial_port.close()
                except OSError as exc:
                    self.emit('error', message=f'关闭串口失败：{exc}')
            if peer is not None:
                peer.close()
            self.emit('closed', message='串口已关闭；CPU2 的故障和运行状态由 CPU2 自己处理')
            if self.log_file:
                self.log_file.close()


class SimulatorApp:
    def __init__(self, root: tk.Tk, library: Path, run_dir: Path):
        self.root, self.library, self.run_dir = root, library, run_dir
        self.worker = None
        self.events = queue.Queue(maxsize=512)
        self.variables = {field.key: tk.StringVar(value=field.default) for field in ALL_FIELDS}
        self.mode = tk.StringVar(value='正常')
        self.protocol = tk.StringVar(value=PROTOCOLS[0])
        self.overrides = {}
        self.override_code = tk.StringVar(value='4')
        self.override_kind = tk.StringVar(value='int32')
        self.override_value = tk.StringVar(value='5300')
        self.port = tk.StringVar()
        self.connection = tk.StringVar(value='未连接')
        self.status = tk.StringVar(value='选择串口和协议，再点击连接。启动不会自动打开串口。')
        self.stats = tk.StringVar(value='请求 0 · 发送 0')
        self.rx_stat, self.tx_stat = tk.StringVar(value='0 B'), tk.StringVar(value='0 B')
        self.config_state = tk.StringVar(value='配置就绪，连接时使用')
        self.active_mode = tk.StringVar(value='模拟：正常')
        self.last_error = ''
        self.pending_applies = 0
        self.updating_fields = False
        self.identity_widgets, self.field_widgets, self.scroll_pages = [], {}, {}
        self.log_records = deque(maxlen=800)
        self.log_filter = tk.StringVar(value='全部')
        self.log_search = tk.StringVar()
        self.log_paused = tk.BooleanVar(value=False)
        self.auto_scroll = tk.BooleanVar(value=True)
        self.log_hint = tk.StringVar(value='等待收发数据；原始字节与完整会话自动记录到文件。')
        root.title(f'DM4 传感器模拟器 {APP_VERSION} · 普通 V4.0 / SensorSafe V2')
        root.geometry(f'{min(1240, root.winfo_screenwidth()-60)}x{min(820, root.winfo_screenheight()-90)}')
        root.minsize(960, 640)
        self.configure_style()
        self.build_ui()
        for variable in (*self.variables.values(), self.mode, self.protocol):
            variable.trace_add('write', self.mark_edited)
        self.log_search.trace_add('write', lambda *_: self.render_log())
        self.refresh_ports()
        self.show_event({'kind': 'info', 'time': datetime.now().isoformat(timespec='milliseconds'),
                         'message': '连接后显示全部原始 RX/TX，未知字节也会记录。可筛选、搜索或暂停显示；完整日志不受影响。'})
        root.bind('<Control-f>', lambda _: self.search_entry.focus_set())
        root.bind('<MouseWheel>', self.scroll_form, add='+')
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.after(100, self.poll_events)

    def configure_style(self):
        style = ttk.Style(self.root)
        style.theme_use('clam')
        self.root.configure(background='#edf2f7')
        style.configure('.', font=('Microsoft YaHei UI', 10), foreground='#172c43')
        style.configure('TFrame', background='#ffffff')
        style.configure('App.TFrame', background='#edf2f7')
        style.configure('TLabel', background='#ffffff')
        style.configure('Muted.TLabel', foreground='#52677c', font=('Microsoft YaHei UI', 9))
        style.configure('Title.TLabel', background='#edf2f7', font=('Microsoft YaHei UI', 19, 'bold'))
        style.configure('Subtitle.TLabel', background='#edf2f7', foreground='#52677c', font=('Microsoft YaHei UI', 9))
        style.configure('Section.TLabel', font=('Microsoft YaHei UI', 11, 'bold'))
        style.configure('Metric.TLabel', font=('Consolas', 18, 'bold'))
        style.configure('RX.Metric.TLabel', foreground='#0c669c')
        style.configure('TX.Metric.TLabel', foreground='#087147')
        style.configure('TButton', padding=(10, 6), background='#f2f6fa', borderwidth=1)
        style.map('TButton', background=[('active', '#e3edf6')])
        style.configure('Accent.TButton', background='#185e9d', foreground='#ffffff', borderwidth=0)
        style.map('Accent.TButton', background=[('disabled', '#dce5ee'), ('active', '#114d84')],
                  foreground=[('disabled', '#7c8da0')])
        style.configure('TEntry', padding=5, fieldbackground='#ffffff')
        style.configure('TCombobox', padding=5, fieldbackground='#ffffff')
        style.map('TCombobox', fieldbackground=[('readonly', '#ffffff')])
        style.configure('TCheckbutton', background='#ffffff', padding=(0, 3))
        style.configure('TNotebook', background='#ffffff', borderwidth=0, tabmargins=(0, 3, 0, 0))
        style.configure('TNotebook.Tab', padding=(9, 7), background='#edf2f7', font=('Microsoft YaHei UI', 9))
        style.map('TNotebook.Tab', background=[('selected', '#ffffff')], foreground=[('selected', '#185e9d')])
        style.configure('TPanedwindow', background='#edf2f7')

    def build_ui(self):
        header = ttk.Frame(self.root, style='App.TFrame', padding=(16, 10, 16, 8))
        header.pack(fill='x')
        ttk.Label(header, text='DM4 传感器模拟器', style='Title.TLabel').pack(side='left')
        ttk.Label(header, text=f'V{APP_VERSION}  /  USB–RS485', style='Subtitle.TLabel').pack(side='left', padx=14)
        ttk.Button(header, text='数据目录', command=self.open_data_directory).pack(side='right')
        self.load_button = ttk.Button(header, text='载入配置', command=self.load_config)
        self.load_button.pack(side='right', padx=6)
        ttk.Button(header, text='保存配置', command=self.save_config).pack(side='right')

        connection = ttk.Frame(self.root, padding=(12, 8))
        connection.pack(fill='x', padx=16)
        ttk.Label(connection, text='串口', style='Muted.TLabel').grid(row=0, column=0, sticky='w')
        ttk.Label(connection, text='通信协议', style='Muted.TLabel').grid(row=0, column=3, sticky='w')
        self.port_box = ttk.Combobox(connection, textvariable=self.port, width=13, state='readonly')
        self.port_box.grid(row=1, column=0, sticky='ew', pady=(3, 0))
        self.refresh_button = ttk.Button(connection, text='刷新', width=5, command=self.refresh_ports)
        self.refresh_button.grid(row=1, column=1, padx=6)
        ttk.Label(connection, text='9600 · 8N1', style='Muted.TLabel').grid(row=1, column=2, padx=(0, 20))
        self.protocol_box = ttk.Combobox(connection, textvariable=self.protocol, values=PROTOCOLS,
                                        state='readonly', width=29)
        self.protocol_box.grid(row=1, column=3, sticky='ew')
        self.protocol_box.bind('<<ComboboxSelected>>', self.update_protocol_hint)
        connection.columnconfigure(3, weight=1)
        self.disconnect_button = ttk.Button(connection, text='断开', command=self.disconnect, state='disabled')
        self.disconnect_button.grid(row=1, column=4, padx=(18, 6))
        self.connect_button = ttk.Button(connection, text='连接', command=self.connect, style='Accent.TButton')
        self.connect_button.grid(row=1, column=5)

        summary = ttk.Frame(self.root, padding=(12, 10))
        summary.pack(fill='x', padx=16, pady=(8, 10))
        info = ttk.Frame(summary)
        info.pack(side='left', fill='both', expand=True)
        ttk.Label(info, textvariable=self.connection, style='Section.TLabel').pack(anchor='w')
        self.status_label = ttk.Label(info, textvariable=self.status, style='Muted.TLabel', wraplength=610)
        self.status_label.pack(anchor='w', pady=(3, 0))
        info.bind('<Configure>', lambda e: self.status_label.configure(wraplength=max(160, e.width-10)))
        for title, variable, style_name in [('接收 RX', self.rx_stat, 'RX.Metric.TLabel'),
                                             ('发送 TX', self.tx_stat, 'TX.Metric.TLabel')]:
            card = ttk.Frame(summary, padding=(18, 0))
            card.pack(side='left')
            ttk.Label(card, text=title, style='Muted.TLabel').pack(anchor='w')
            ttk.Label(card, textvariable=variable, style=style_name).pack(anchor='w')

        self.panes = ttk.Panedwindow(self.root, orient='horizontal')
        self.panes.pack(fill='both', expand=True, padx=16, pady=(0, 8))
        parameters = ttk.Frame(self.panes, padding=10, width=520)
        logs = ttk.Frame(self.panes, padding=10, width=620)
        self.panes.add(parameters, weight=4)
        self.panes.add(logs, weight=5)
        def initial_split(event):
            if event.width > 100:
                self.panes.unbind('<Configure>')
                self.panes.sashpos(0, int(event.width * .44))
        self.panes.bind('<Configure>', initial_split)
        form_title = ttk.Frame(parameters)
        form_title.pack(fill='x', pady=(0, 5))
        ttk.Label(form_title, text='返回参数', style='Section.TLabel').pack(side='left')
        ttk.Label(form_title, textvariable=self.active_mode, style='Muted.TLabel').pack(side='right')
        self.notebook = ttk.Notebook(parameters)
        self.notebook.pack(fill='both', expand=True)
        self.notebook.enable_traversal()
        samples = self.add_page('测量值')
        normal = self.add_page('普通 DM4')
        identity = self.add_page('SensorSafe')
        faults = self.add_page('状态 / 故障')
        self.protocol_hint = tk.StringVar()
        ttk.Label(samples, textvariable=self.protocol_hint, style='Muted.TLabel', wraplength=420).pack(fill='x', pady=(0, 12))
        sample_map = {f.key: f for f in SAMPLE_FIELDS}
        self.add_fields(samples, [sample_map[key] for key in (
            'frequency', 'capacitance', 'temperature', 'density', 'magnetic_zero', 'voltage',
            'dynamic_viscosity', 'kinematic_viscosity', 'angle_x', 'angle_y')])
        self.add_fields(normal, DM4_FIELDS)
        ttk.Separator(normal).pack(fill='x', pady=(4, 12))
        ttk.Label(normal, text='单项参数覆盖', style='Section.TLabel').pack(anchor='w')
        ttk.Label(normal, text='覆盖优先于测量值。R04 为整数 Hz；float32 支持 NaN。',
                  style='Muted.TLabel', wraplength=420).pack(anchor='w', pady=(4, 8))
        editor = ttk.Frame(normal)
        editor.pack(fill='x')
        for column, label in enumerate(('参数码 0～160', '数据类型', '返回值')):
            ttk.Label(editor, text=label, style='Muted.TLabel').grid(row=0, column=column, sticky='w')
        ttk.Entry(editor, textvariable=self.override_code, width=9).grid(row=1, column=0, sticky='ew', padx=(0, 6))
        ttk.Combobox(editor, textvariable=self.override_kind, values=('int32', 'float32', 'hex32'),
                     width=9, state='readonly').grid(row=1, column=1, sticky='ew', padx=(0, 6))
        ttk.Entry(editor, textvariable=self.override_value, width=13).grid(row=1, column=2, sticky='ew')
        editor.columnconfigure(2, weight=1)
        override_actions = ttk.Frame(normal)
        override_actions.pack(fill='x', pady=8)
        ttk.Button(override_actions, text='设置并应用', command=self.set_override).pack(side='left')
        ttk.Button(override_actions, text='移除选中覆盖', command=self.remove_override).pack(side='left', padx=6)
        self.override_list = tk.Listbox(normal, height=4, exportselection=False, relief='solid', borderwidth=1,
                                       font=('Consolas', 10), foreground='#172c43')
        self.override_list.pack(fill='x')
        ttk.Label(normal, text='W65～160 保存到本机。恢复开关在下次连接生效。未设原始/预留参数初值为 0。',
                  style='Muted.TLabel', wraplength=420).pack(anchor='w', pady=10)
        ttk.Label(identity, text='仅安全协议使用。身份、摘要和周期在连接期间锁定；默认值为示例，须与 CPU2 测试配置匹配。',
                  style='Muted.TLabel', wraplength=420).pack(fill='x', pady=(0, 12))
        self.add_fields(identity, IDENTITY_FIELDS, identity=True)
        ttk.Label(faults, text='故障模拟', style='Section.TLabel').pack(anchor='w')
        ttk.Combobox(faults, textvariable=self.mode, values=MODES, state='readonly').pack(fill='x', pady=(5, 8))
        ttk.Label(faults, text='选择后点击下方“应用参数”。暂停回报仍应答控制；完全掉线不应答。低质量仅影响安全协议。',
                  style='Muted.TLabel', wraplength=420).pack(fill='x', pady=(0, 12))
        self.add_fields(faults, [f for f in SAMPLE_FIELDS if f.key in
                                ('software_version', 'status_raw', 'storage_version', 'field_valid_mask', 'signal_quality')]
                        + list(HEADER_FIELDS))
        ttk.Label(faults, text='有效位、质量、存储版本、公共安全位和额外年龄仅用于安全帧；R02 为新版 DM4 状态。',
                  style='Muted.TLabel', wraplength=420).pack(fill='x')
        actions = ttk.Frame(parameters, padding=(0, 10, 0, 0))
        actions.pack(side='bottom', fill='x', before=self.notebook)
        self.apply_button = ttk.Button(actions, text='应用参数', style='Accent.TButton', command=self.apply)
        self.apply_button.pack(side='left')
        self.config_label = ttk.Label(actions, textvariable=self.config_state, foreground='#52677c', wraplength=280)
        self.config_label.pack(side='left', padx=10)
        actions.bind('<Configure>', lambda e: self.config_label.configure(wraplength=max(100, e.width-130)))

        log_header = ttk.Frame(logs)
        log_header.pack(fill='x')
        ttk.Label(log_header, text='收发记录', style='Section.TLabel').pack(side='left')
        ttk.Label(log_header, textvariable=self.stats, style='Muted.TLabel').pack(side='right')
        filters = ttk.Frame(logs)
        filters.pack(fill='x', pady=(10, 5))
        filter_box = ttk.Combobox(filters, textvariable=self.log_filter, state='readonly', width=13,
                                  values=('全部', '接收 RX', '发送 TX', '事件 / 错误'))
        filter_box.pack(side='left')
        filter_box.bind('<<ComboboxSelected>>', lambda _: self.render_log())
        ttk.Label(filters, text='查找', style='Muted.TLabel').pack(side='left', padx=(12, 6))
        self.search_entry = ttk.Entry(filters, textvariable=self.log_search, width=12)
        self.search_entry.pack(side='left', fill='x', expand=True)
        bar = ttk.Frame(logs)
        bar.pack(fill='x', pady=(0, 7))
        ttk.Checkbutton(bar, text='自动滚动', variable=self.auto_scroll,
                         command=lambda: self.log.see('end') if self.auto_scroll.get() else None).pack(side='left')
        ttk.Checkbutton(bar, text='暂停显示', variable=self.log_paused, command=self.render_log).pack(side='left', padx=8)
        ttk.Button(bar, text='导出显示', command=self.export_log).pack(side='right')
        ttk.Button(bar, text='清空显示', command=self.clear_log).pack(side='right', padx=6)
        self.log = scrolledtext.ScrolledText(logs, height=12, width=38, wrap='word', state='disabled',
                                            font=('Consolas', 10), relief='flat', borderwidth=0,
                                            background='#f6f8fb', foreground='#253d54', padx=10, pady=9)
        self.log.pack(fill='both', expand=True)
        self.log.tag_configure('RX_BYTES', foreground='#075f9a')
        self.log.tag_configure('TX', foreground='#087147')
        self.log.tag_configure('error', foreground='#b32832')
        self.log.tag_configure('info', foreground='#52677c')
        self.log_hint_label = ttk.Label(logs, textvariable=self.log_hint, style='Muted.TLabel', wraplength=480)
        self.log_hint_label.pack(side='bottom', fill='x', pady=(8, 0), before=self.log.master)
        logs.bind('<Configure>', lambda e: self.log_hint_label.configure(wraplength=max(180, e.width-20)))
        self.footer = ttk.Label(self.root, text='TX = 已提交串口驱动；不代表 CPU2 已接受。暂停 / 筛选 / 清空仅改变显示，完整 JSONL 记录继续保留。',
                                style='Subtitle.TLabel', wraplength=900)
        self.footer.pack(side='bottom', fill='x', padx=18, pady=(0, 8), before=self.panes)
        self.footer.bind('<Configure>', lambda e: self.footer.configure(wraplength=max(180, e.width)))
        self.update_protocol_hint()

    def add_page(self, title):
        page = ttk.Frame(self.notebook)
        self.notebook.add(page, text=title)
        canvas = tk.Canvas(page, background='#ffffff', highlightthickness=0, width=450, height=300)
        scrollbar = ttk.Scrollbar(page, orient='vertical', command=canvas.yview)
        scrollbar.pack(side='right', fill='y')
        canvas.pack(side='left', fill='both', expand=True)
        canvas.configure(yscrollcommand=scrollbar.set)
        content = ttk.Frame(canvas, padding=(4, 12, 10, 8))
        window = canvas.create_window((0, 0), window=content, anchor='nw')
        canvas.bind('<Configure>', lambda e: canvas.itemconfigure(window, width=e.width))
        def resize_content(event):
            canvas.configure(scrollregion=canvas.bbox('all'))
            for item in content.winfo_children():
                if isinstance(item, ttk.Label):
                    item.configure(wraplength=max(120, event.width-18))
        content.bind('<Configure>', resize_content)
        self.scroll_pages[content] = (page, canvas)
        return content

    def scroll_form(self, event):
        widget = self.root.winfo_containing(event.x_root, event.y_root)
        while widget is not None:
            if widget in self.scroll_pages:
                canvas = self.scroll_pages[widget][1]
                if widget.winfo_height() > canvas.winfo_height():
                    canvas.yview_scroll(-int(event.delta / 120), 'units')
                return 'break'
            widget = getattr(widget, 'master', None)

    def add_fields(self, parent, fields, identity=False):
        group = ttk.Frame(parent)
        group.pack(fill='x')
        for index, field in enumerate(fields):
            row, column = divmod(index, 2)
            cell = ttk.Frame(group)
            cell.grid(row=row, column=column, sticky='ew', padx=(0, 10 if column == 0 else 0), pady=(0, 11))
            group.columnconfigure(column, weight=1, uniform='field')
            label = ttk.Label(cell, text=field.title, style='Muted.TLabel', wraplength=210)
            label.pack(fill='x')
            cell.bind('<Configure>', lambda e, item=label: item.configure(wraplength=max(90, e.width)))
            entry = ttk.Entry(cell, textvariable=self.variables[field.key], width=14)
            entry.pack(fill='x', pady=(3, 0))
            self.field_widgets[field.key] = (entry, parent)
            entry.bind('<FocusIn>', lambda _, key=field.key: self.reveal_field(key))
            if identity:
                self.identity_widgets.append(entry)

    def reveal_field(self, key):
        entry, parent = self.field_widgets[key]
        page, canvas = self.scroll_pages[parent]
        self.notebook.select(page)
        self.root.update_idletasks()
        top = entry.winfo_rooty() - canvas.winfo_rooty() + canvas.canvasy(0)
        bottom = top + entry.winfo_height()
        visible_top = canvas.canvasy(0)
        if top < visible_top or bottom > visible_top + canvas.winfo_height():
            canvas.yview_moveto(max(0, top - 30) / max(1, parent.winfo_height()))

    def update_protocol_hint(self, _=None):
        text = {'普通 DM4 V4.0': '普通 DM4：R04 使用整数 Hz；需要负频率或 NaN，可在“普通 DM4”设置单项覆盖。',
                '安全 SensorSafe V2': 'SensorSafe：按所填工程单位生成安全帧。质量、有效位和故障设置在“状态 / 故障”。'}
        self.protocol_hint.set(text.get(self.protocol.get(), '自动识别普通 DM4 / SensorSafe。普通频率使用整数 Hz；安全流须 STOP 后再切回普通协议。'))

    def mark_edited(self, *_):
        if not self.updating_fields:
            self.config_state.set('有修改，尚未应用')
            self.config_label.configure(foreground='#995500')

    def read_settings(self):
        return Settings.parse({key: value.get().strip() for key, value in self.variables.items()},
                              self.mode.get(), self.protocol.get(), self.overrides)

    def parameter_error(self, title, exc):
        for field in ALL_FIELDS:
            if str(exc).startswith(field.title + '：'):
                self.reveal_field(field.key)
                self.field_widgets[field.key][0].focus_set()
                break
        self.config_state.set('参数未生效，请修正输入')
        self.config_label.configure(foreground='#b32832')
        messagebox.showerror(title, str(exc), parent=self.root)

    def refresh_overrides(self):
        self.override_list.delete(0, 'end')
        for code, data in sorted(self.overrides.items()):
            self.override_list.insert('end', f'R{code:02d} = {describe_value(code, data)}  [LE {data.hex(" ").upper()}]')

    def set_override(self):
        try:
            text = self.override_code.get().strip()
            code = int(text, 16 if text.lower().startswith('0x') else 10)
            candidate = dict(self.overrides)
            candidate[code] = pack_value(self.override_kind.get(), self.override_value.get())
            Settings.parse({k: v.get() for k, v in self.variables.items()}, self.mode.get(), self.protocol.get(), candidate)
            self.overrides = candidate
            self.refresh_overrides()
            self.apply()
        except ValueError as exc:
            self.parameter_error('参数错误', exc)

    def remove_override(self):
        selected = self.override_list.curselection()
        if selected:
            candidate = dict(self.overrides)
            del candidate[sorted(candidate)[selected[0]]]
            try:
                Settings.parse({k: v.get() for k, v in self.variables.items()}, self.mode.get(), self.protocol.get(), candidate)
                self.overrides = candidate
                self.refresh_overrides()
                self.apply()
            except ValueError as exc:
                self.parameter_error('参数错误', exc)

    def clear_log(self):
        self.log_records.clear()
        self.log.configure(state='normal')
        self.log.delete('1.0', 'end')
        self.log.configure(state='disabled')
        self.update_log_hint()

    def open_data_directory(self):
        try:
            os.startfile(str(self.run_dir.resolve()))
        except OSError as exc:
            messagebox.showerror('无法打开目录', str(exc), parent=self.root)

    def refresh_ports(self):
        try:
            from serial.tools import list_ports
            ports = [item.device for item in list_ports.comports()]
            self.port_box['values'] = ports
            if self.port.get() not in ports:
                self.port.set(ports[0] if ports else '')
            if not ports:
                self.status.set('未发现串口。插入 USB–RS485 后点击刷新。')
        except ImportError:
            self.status.set('尚未安装 pyserial；请先运行 Start-Simulator.ps1 -Setup')

    def set_connected(self, connected):
        for widget in self.identity_widgets:
            widget.configure(state='disabled' if connected else 'normal')
        self.connect_button.configure(state='disabled' if connected else 'normal')
        self.disconnect_button.configure(state='normal' if connected else 'disabled')
        self.load_button.configure(state='disabled' if connected else 'normal')
        self.refresh_button.configure(state='disabled' if connected else 'normal')
        self.port_box.configure(state='disabled' if connected else 'readonly')
        self.protocol_box.configure(state='disabled' if connected else 'readonly')

    def connect(self):
        if self.worker is not None:
            return
        try:
            if self.protocol.get() != PROTOCOLS[1] and not self.library.is_file():
                raise ValueError('尚未构建协议库，请先运行 Start-Simulator.ps1 -Setup')
            if not self.port.get():
                raise ValueError('请选择 USB 转 RS485 的 COM 口')
            settings = self.read_settings()
            self.worker = SerialWorker(self.library, self.port.get(), settings, self.run_dir, self.events)
            self.last_error = ''
            self.pending_applies += 1
            self.set_connected(True)
            self.connection.set('正在连接…')
            self.status.set(f'{self.port.get()} · {settings.protocol}')
            self.rx_stat.set('0 B')
            self.tx_stat.set('0 B')
            self.stats.set('请求 0 · 发送 0')
            self.config_state.set('等待串口确认配置')
            self.worker.start()
        except (ValueError, OSError, RuntimeError) as exc:
            self.worker = None
            self.pending_applies = 0
            self.set_connected(False)
            self.connection.set('连接失败')
            self.status.set(str(exc))
            self.parameter_error('无法连接', exc)

    def disconnect(self):
        if self.worker is not None:
            self.worker.stop_event.set()
            self.connection.set('正在断开…')
            self.disconnect_button.configure(state='disabled')

    def apply(self):
        try:
            settings = self.read_settings()
            if self.worker is None:
                self.config_state.set('配置已接受，连接时使用')
                self.config_label.configure(foreground='#087147')
                self.active_mode.set('模拟：' + settings.mode)
            elif self.worker.stop_event.is_set():
                self.config_state.set('正在断开，参数留待下次连接')
            else:
                self.pending_applies += 1
                self.worker.commands.put(settings)
                self.config_state.set('已发送，等待串口线程确认')
                self.config_label.configure(foreground='#995500')
        except ValueError as exc:
            self.parameter_error('参数错误', exc)

    def save_config(self):
        try:
            self.read_settings()
            path = filedialog.asksaveasfilename(parent=self.root, initialdir=self.run_dir, defaultextension='.json',
                initialfile='sensor-config.json', filetypes=[('模拟器配置', '*.json')])
            if path:
                record = {'schema': 2, 'wire_format': 2, 'profile_version': 2, 'function_id': 2,
                          'parameters': {key: value.get() for key, value in self.variables.items()}, 'mode': self.mode.get(),
                          'protocol': self.protocol.get(), 'dm4_overrides': {str(k): v.hex() for k, v in self.overrides.items()}}
                Path(path).write_text(json.dumps(record, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
                self.show_event({'kind': 'info', 'time': datetime.now().isoformat(timespec='milliseconds'),
                                 'message': f'配置已保存：{path}；保存不等于应用。'})
        except (ValueError, OSError) as exc:
            messagebox.showerror('保存失败', str(exc), parent=self.root)

    def load_config(self):
        path = filedialog.askopenfilename(parent=self.root, initialdir=self.run_dir, filetypes=[('模拟器配置', '*.json')])
        if not path:
            return
        try:
            record = json.loads(Path(path).read_text(encoding='utf-8-sig'))
            if record.get('schema') not in (1, 2) or (record.get('wire_format'), record.get('profile_version'), record.get('function_id')) != (2, 2, 2):
                raise ValueError('不是当前 V2 / Profile 2 / 功能 0x02 模拟器配置')
            protocol = record.get('protocol', PROTOCOLS[2])
            overrides = {int(k): bytes.fromhex(v) for k, v in record.get('dm4_overrides', {}).items()}
            Settings.parse(record['parameters'], record['mode'], protocol, overrides)
            for field in ALL_FIELDS:
                self.variables[field.key].set(record['parameters'].get(field.key, field.default))
            self.mode.set(record['mode'])
            self.protocol.set(protocol)
            self.overrides = overrides
            self.refresh_overrides()
            self.update_protocol_hint()
            self.apply()
            self.status.set('配置已载入；点击连接时使用')
        except (ValueError, OSError, KeyError, TypeError) as exc:
            messagebox.showerror('载入失败', str(exc), parent=self.root)

    @staticmethod
    def event_text(event):
        kind = event['kind']
        message = event.get('message', event.get('detail', ''))
        if 'hex' in event:
            message += f" ({event.get('length', 0)} B)\n" + event['hex']
        label = 'RX 原始' if kind == 'RX_BYTES' else kind
        return f"{event['time'][11:]} [{label}] {message}\n"

    def matches_log(self, event):
        selected, kind = self.log_filter.get(), event['kind']
        if selected == '接收 RX' and kind not in ('RX_BYTES', 'RX'):
            return False
        if selected == '发送 TX' and kind != 'TX':
            return False
        if selected == '事件 / 错误' and kind in ('RX_BYTES', 'RX', 'TX'):
            return False
        return self.log_search.get().strip().casefold() in self.event_text(event).casefold()

    def update_log_hint(self):
        prefix = '显示已暂停；串口收发和文件记录继续。' if self.log_paused.get() else '实时显示；'
        self.log_hint.set(f'{prefix} 缓存最近 {len(self.log_records)} / 800 条事件。完整记录见数据目录。')

    def show_event(self, event):
        self.log_records.append(event)
        if not self.log_paused.get() and self.matches_log(event):
            self.log.configure(state='normal')
            self.log.insert('end', self.event_text(event), event['kind'])
            if int(self.log.index('end-1c').split('.')[0]) > 2400:
                self.log.delete('1.0', '201.0')
            if self.auto_scroll.get():
                self.log.see('end')
            self.log.configure(state='disabled')
        self.update_log_hint()

    def render_log(self):
        if not self.log_paused.get():
            position = self.log.yview()[0]
            self.log.configure(state='normal')
            self.log.delete('1.0', 'end')
            for event in self.log_records:
                if self.matches_log(event):
                    self.log.insert('end', self.event_text(event), event['kind'])
            self.log.configure(state='disabled')
            if self.auto_scroll.get():
                self.log.see('end')
            else:
                self.log.yview_moveto(position)
        self.update_log_hint()

    def export_log(self):
        path = filedialog.asksaveasfilename(parent=self.root, initialdir=self.run_dir, defaultextension='.txt',
            initialfile=f'display-{datetime.now():%Y%m%d-%H%M%S}.txt', filetypes=[('当前显示记录', '*.txt')])
        if path:
            try:
                Path(path).write_text(self.log.get('1.0', 'end-1c'), encoding='utf-8-sig')
            except OSError as exc:
                messagebox.showerror('导出失败', str(exc), parent=self.root)

    def accept_config(self, event):
        self.pending_applies = max(0, self.pending_applies - 1)
        self.active_mode.set('模拟：' + event['mode'])
        try:
            draft = self.read_settings()
            same = (draft.values == event['values'] and draft.mode == event['mode']
                    and draft.protocol == event['protocol']
                    and draft.overrides == {int(k): bytes.fromhex(v) for k, v in event['overrides'].items()})
        except ValueError:
            same = False
        if self.pending_applies:
            self.config_state.set('已发送，等待串口线程确认')
        elif same:
            self.config_state.set('已应用 · ' + event['time'][11:19])
            self.config_label.configure(foreground='#087147')
        else:
            self.mark_edited()

    def poll_events(self):
        for _ in range(150):
            try:
                event = self.events.get_nowait()
            except queue.Empty:
                break
            kind = event['kind']
            if kind == 'status':
                state, session, error, sequence, sample, transaction = event['state']
                if self.worker is not None and not self.worker.stop_event.is_set():
                    self.connection.set(f'已连接 · {self.port.get()}')
                if event.get('protocol') == 'dm4':
                    comm = '主动上报' if event['dm4_communication'] == 0 else '交互应答'
                    detail = f"普通 DM4 · 地址 {event['dm4_address']} · {comm} · R02=0x{event['dm4_status']:08X}"
                else:
                    detail = f'SensorSafe · {STATES[state]} · 会话 0x{session:016X} · {result_name(error)}'
                self.status.set(detail if not self.last_error else detail + '\n最近错误：' + self.last_error)
                self.rx_stat.set(f"{event.get('rx_bytes', 0):,} B")
                self.tx_stat.set(f"{event.get('tx_bytes', 0):,} B")
                self.stats.set(f"请求 {event['rx']:,} · 发送 {event['tx']:,}")
            elif kind == 'normal_config':
                self.updating_fields = True
                try:
                    for key, value in event['values'].items():
                        self.variables[key].set(str(value))
                finally:
                    self.updating_fields = False
            elif kind == 'config':
                self.accept_config(event)
            else:
                self.show_event(event)
                if kind == 'error':
                    self.last_error = event.get('message', '未知错误')
                    self.status.set('最近错误：' + self.last_error)
                elif kind == 'closed':
                    self.worker = None
                    self.set_connected(False)
                    self.connection.set('连接已关闭' if self.last_error else '未连接')
                    self.status.set(('最近错误：' + self.last_error) if self.last_error else '串口已关闭；可以修改协议或重新连接。')
                    if self.pending_applies:
                        self.pending_applies = 0
                        self.config_state.set('未确认应用：连接已关闭')
                        self.config_label.configure(foreground='#b32832')
        self.root.after(100, self.poll_events)

    def close(self):
        self.disconnect()
        if self.worker is not None and self.worker.is_alive():
            self.root.after(100, self.close)
        else:
            self.root.destroy()


def main():
    bundled = getattr(sys, 'frozen', False)
    default_library = Path(__file__).resolve().with_name('sensor_safe_peer.dll') if bundled else None
    default_run_dir = (Path(os.environ.get('LOCALAPPDATA', Path.home() / 'AppData/Local')) /
                       'CUBE' / 'SensorSafeSimulator') if bundled else None
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library', required=not bundled, default=default_library, type=Path)
    parser.add_argument('--run-dir', required=not bundled, default=default_run_dir, type=Path)
    parser.add_argument('--deps', type=Path)
    args = parser.parse_args()
    if args.deps:
        sys.path.insert(0, str(args.deps.resolve()))
    root = tk.Tk()
    root.withdraw()
    try:
        args.run_dir.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        messagebox.showerror('无法启动', f'无法创建数据目录：{args.run_dir}\n{exc}', parent=root)
        root.destroy()
        raise SystemExit(1) from exc
    SimulatorApp(root, args.library, args.run_dir)
    root.deiconify()
    root.mainloop()


if __name__ == '__main__':
    main()
