"""Run real RX/parser/switch functions: pure queries must not cancel measurement or hide STOP."""
from __future__ import annotations

import argparse
import importlib.util
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[3]
CPU2 = ROOT / 'LTD_MAIN_CPU2'


def make_source(before_root: Path | None) -> str:
    """提取真实生产函数；端口仅记录中断状态和延后回复，不复制解析或切换算法。"""
    spec = importlib.util.spec_from_file_location('query_source_reader',
        CPU2 / 'tests/safety/test_ordinary_measurement_relay_wait.py')
    reader_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(reader_module)
    reader = reader_module.load_extractor()
    source_root = before_root if before_root else ROOT
    serial = (source_root / 'LTD_MAIN_CPU2/Application/Src/commands/serial_command.c').read_text(encoding='gbk')
    params = (source_root / 'LTD_MAIN_CPU2/Services/ParamStorage/system_parameter.c').read_text(encoding='gbk')
    snapshot = re.search(r'typedef\s+struct\s*\{[^{}]*\}\s*DeviceCommandArgumentSnapshot\s*;', params)
    parts = [PREAMBLE, snapshot.group(),
             'static volatile DeviceCommandArgumentSnapshot g_pending_command_arguments;', PORTS]
    table = re.search(r'static const struct\s*\{[^{}]*\}\s*s_serial_read_only_queries\[\]\s*=\s*\{.*?\n\};', serial, re.S)
    if table:
        parts += ['static volatile uint8_t s_serial_deferred_query_mask;', table.group(),
                  reader_module.definition(reader, serial, 'SerialCommand_DeferReadOnlyReadyLocked')]
    for name in ('SerialCommand_RxByteFromIsr', 'SerialCommand_ProcessDeferredReports'):
        parts.append(reader_module.definition(reader, serial, name))
    parts += [reader_module.definition(reader, params, 'HasEffectiveCommandSwitchRequest'), TESTS]
    return '\n'.join(parts)


def main() -> int:
    """所有主机编译及运行产物只写到指定任务的tmp目录。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root', type=Path, required=True)
    parser.add_argument('--before-root', type=Path)
    parser.add_argument('--cc', default='gcc')
    args = parser.parse_args()
    output = args.output_root.resolve()
    if not output.is_relative_to(ROOT / 'tmp'):
        raise ValueError('output must remain under repository tmp/task')
    output.mkdir(parents=True, exist_ok=True)
    source = output / 'serial_query_host.c'
    source.write_text(make_source(args.before_root), encoding='utf-8', newline='\n')
    executable = output / 'serial_query_host.exe'
    compiler = shutil.which(args.cc)
    if compiler is None:
        raise ValueError('C compiler unavailable: ' + args.cc)
    commands = [
        ('compile', [compiler, '-std=c11', '-Wall', '-Wextra', '-Werror',
                     '-I', str(CPU2 / 'Application/Inc'), '-I', str(CPU2 / 'Services/ParamStorage'),
                     str(source), str(CPU2 / 'Application/Src/commands/serial_command_parser.c'),
                     '-o', str(executable)]),
        ('behavior', [str(executable)])]
    for name, argv in commands:
        result = subprocess.run(argv, cwd=ROOT, capture_output=True)
        (output / (name + '.stdout.txt')).write_bytes(result.stdout)
        (output / (name + '.stderr.txt')).write_bytes(result.stderr)
        (output / (name + '.json')).write_text(json.dumps({
            'argv': argv, 'cwd': str(ROOT), 'exitCode': result.returncode,
            'python': sys.executable, 'version': sys.version,
            'beforeRoot': str(args.before_root) if args.before_root else None,
        }, indent=2) + '\n', encoding='utf-8')
        print(name + ' EXIT=' + str(result.returncode))
        print(result.stdout.decode('utf-8', errors='replace'), end='')
        print(result.stderr.decode('utf-8', errors='replace'), end='', file=sys.stderr)
        if result.returncode:
            return result.returncode
    return 0


PREAMBLE = r'''
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "system_parameter.h"
#include "serial_command_parser.h"
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "QUERY_ASSERT line=%u expression=%s\n", (unsigned)__LINE__, #x); exit(1); } } while (0)
volatile DeviceParameters g_deviceParams;
volatile MeasurementResult g_measurement;
volatile uint8_t new_command_ready;
static SerialCommandRxState s_serial_command_rx;
static volatile uint8_t s_serial_command_too_long_ready;
'''

PORTS = r'''
/* 只模拟RAM端口；实际解析、收帧、查询暂存和切换判断均提取自产品源码。 */
static uint32_t host_primask, host_replies;
static SerialCommandKind host_reply_kinds[6];
static SafetyOutputAccessResult host_admission = SAFETY_OUTPUT_ACCESS_GRANTED;
static uint32_t __get_PRIMASK(void) { return host_primask; }
static void __disable_irq(void) { host_primask = 1U; }
static void __set_PRIMASK(uint32_t value) { host_primask = value; }
SafetyOutputAccessResult SafetyOutputAccess_CheckOrdinaryAdmission(void) { return host_admission; }
typedef struct {
    uint32_t source, receipt_committed, angle, generation;
    int32_t encoder_count;
    char active_slot;
} EncoderEmergencyPersistenceReport;
#define ENCODER_EMERGENCY_SOURCE_ADC 1U
static bool Encoder_TakeEmergencyPersistenceReport(EncoderEmergencyPersistenceReport *report) { (void)report; return false; }
static void PowerMonitor_ReportEmergencyPersistenceFailure(void) { CHECK(false); }
static void SerialCommand_DispatchParsed(const uint8_t *text, SafetyOutputActivityLease activity, SerialCommandParseResult parsed)
{
    CHECK(host_primask == 0U);
    CHECK(host_replies < 6U);
    CHECK(activity.result != SAFETY_OUTPUT_ACCESS_GRANTED);
    CHECK(SerialCommandParser_Parse(text).kind == parsed.kind);
    host_reply_kinds[host_replies++] = parsed.kind;
}
'''

TESTS = r'''
static void Feed(const char *text)
{
    for (; *text != '\0'; text++) { SerialCommand_RxByteFromIsr((uint8_t)*text); }
    SerialCommand_RxByteFromIsr('\n');
    CHECK(new_command_ready != 0U);
}
int main(void)
{
    const char *queries[] = {"HELP", "VER?", "STAT?", "ERR?", "PWR?", "ENC?"};
    const char *controls[] = {"STOP", "K", "BJ+1,0.10", "V4?", "PWRTEST", "STAT? ", "17"};
    SerialCommandRx_Init(&s_serial_command_rx);
    g_measurement.device_status.current_command = CMD_FIND_OIL;
    for (uint32_t repeat = 0U; repeat < 2U; repeat++) {
        for (uint32_t index = 0U; index < 6U; index++) {
            Feed(queries[index]);
            CHECK(!HasEffectiveCommandSwitchRequest());
            CHECK(new_command_ready == 0U);
            CHECK(host_primask == 0U);
            CHECK(host_replies == 0U);
            CHECK(g_measurement.device_status.current_command == CMD_FIND_OIL);
        }
    }
    Feed("STOP");
    CHECK(HasEffectiveCommandSwitchRequest());
    SerialCommand_ProcessDeferredReports();
    CHECK(host_replies == 6U);
    CHECK(new_command_ready != 0U);
    CHECK(strcmp((const char *)s_serial_command_rx.buffer, "STOP") == 0);
    for (uint32_t index = 0U; index < 6U; index++) {
        CHECK(host_reply_kinds[index] == SerialCommandParser_Parse((const uint8_t *)queries[index]).kind);
    }
    SerialCommand_ProcessDeferredReports();
    CHECK(host_replies == 6U);
    new_command_ready = 0U;
    for (uint32_t index = 0U; index < sizeof(controls) / sizeof(controls[0]); index++) {
        Feed(controls[index]);
        CHECK(HasEffectiveCommandSwitchRequest());
        CHECK(new_command_ready != 0U);
        new_command_ready = 0U;
    }
    Feed("STAT?");
    host_admission = SAFETY_OUTPUT_ACCESS_CLOSED;
    CHECK(HasEffectiveCommandSwitchRequest());
    CHECK(new_command_ready != 0U);
    puts("QUERY_PASS six_queries_preserve_measurement=1 repeated_queries_coalesced=1 stop_mailbox_preserved=1 original_control_switch=1 closed_admission_exit=1 replies_only_foreground=1");
    (void)SerialCommand_DispatchParsed;
    return 0;
}
'''


if __name__ == '__main__':
    sys.dont_write_bytecode = True
    raise SystemExit(main())
