"""Compile real ordinary-command and relay-wait functions against timed host ports.

This covers command ownership, arguments, bounded waiting and dispatch. It does
not execute A0, change frozen expectations, or establish hardware timing proof.
"""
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
CPU2 = ROOT / "LTD_MAIN_CPU2"


def read_source(path: Path) -> str:
    """读取原有GBK源码，生成的主机编译单元统一使用UTF-8。"""
    return path.read_text(encoding="gbk")


def load_extractor():
    """只加载已有函数提取器；不执行检查器主入口或任何门禁。"""
    spec = importlib.util.spec_from_file_location(
        "ordinary_relay_source_reader", CPU2 / "tests/safety/check_safety_candidate_core.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def definition(reader, source: str, name: str) -> str:
    """保留真实函数的返回类型和static限定，不复制其算法。"""
    masked = reader.extract_named_c_function_definition(
        source, name, include_declaration_prefix=True)
    return masked[:masked.index(name)] + reader.extract_c_function(source, name)


def build_source(before_root: Path | None) -> str:
    """组合实际产品函数与可定时注入输入的主机端口。"""
    reader = load_extractor()
    measure = read_source(before_root / "measure.c" if before_root else
                          CPU2 / "Application/Src/measurement/measure.c")
    relay = read_source(before_root / "relay_output.c" if before_root else
                        CPU2 / "Services/Relay/relay_output.c")
    relay_h = read_source(before_root / "relay_output.h" if before_root else
                          CPU2 / "Services/Relay/relay_output.h")
    params = read_source(CPU2 / "Services/ParamStorage/system_parameter.c")
    app = read_source(CPU2 / "Application/Src/app/app_main.c")
    recovery = read_source(CPU2 / "Application/Src/diagnostics/fault_recovery.c")
    snapshot = re.search(
        r"typedef\s+struct\s*\{[^{}]*\}\s*DeviceCommandArgumentSnapshot\s*;", params)
    feedback = re.search(
        r"typedef\s+struct\s*\{[^{}]*\}\s*RelayOutputFeedbackSnapshot\s*;", relay_h)
    if snapshot is None or feedback is None:
        raise ValueError("actual snapshot declarations could not be located")
    constants = "\n".join(re.findall(r"^#define RELAY_FEEDBACK_\w+[^\r\n]*", relay, re.MULTILINE))
    parts = [PREAMBLE, snapshot.group(), feedback.group(), constants, PORTS]
    for symbol in (
        "DeviceCommandArguments_ReadGlobal", "DeviceCommandArguments_CapturePendingLocked",
        "DeviceCommandArguments_ActivatePendingLocked", "DeviceCommand_Queue",
        "DeviceCommand_TakePending", "DeviceCommand_PrepareRecoveryExecutionLocked",
        "DeviceCommandArguments_Get", "HasEffectiveCommandSwitchRequest",
    ):
        parts.append(definition(reader, params, symbol))
    for symbol in ("RelayOutput_EnabledMask", "RelayOutput_EnterCritical",
                   "RelayOutput_ExitCritical", "RelayOutput_CheckMeasurementStart"):
        parts.append(definition(reader, relay, symbol))
    has_wait = "RelayOutput_WaitMeasurementStart(" in relay
    parts.append("#define HOST_HAS_WAIT " + ("1" if has_wait else "0"))
    if has_wait:
        parts.append(definition(reader, relay, "RelayOutput_WaitMeasurementStart"))
    parts.extend((CLOCK_PORT, definition(reader, recovery, "FaultRecovery_CommitRetryDispatchLocked")))
    process = definition(reader, measure, "ProcessMeasureCmd")
    commands = sorted(set(re.findall(r"\b(CMD_\w+)\s*\(", process)))
    parts.append("\n".join(
        "static void " + name + "(void) { HostDispatch(); }" for name in commands))
    for symbol in ("Measure_CommandRequiresAoReady", "Measure_CommandRequiresDetectedSensor"):
        parts.append(definition(reader, measure, symbol))
    parts.extend((process, definition(reader, app, "App_CanStartOrdinaryWork"),
                  definition(reader, app, "App_ExecuteMeasureCommand"), TESTS))
    return "\n".join(parts)


def run_logged(output: Path, name: str, argv: list[str]) -> subprocess.CompletedProcess:
    """保留完整命令、退出码和原始输出，便于用其它解释器独立复跑。"""
    result = subprocess.run(argv, cwd=ROOT, capture_output=True)
    (output / (name + ".stdout.txt")).write_bytes(result.stdout)
    (output / (name + ".stderr.txt")).write_bytes(result.stderr)
    (output / (name + ".json")).write_text(json.dumps({
        "cwd": str(ROOT), "argv": argv, "exitCode": result.returncode,
        "python": sys.executable, "pythonVersion": sys.version,
    }, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(name + " EXIT=" + str(result.returncode))
    print(result.stdout.decode("utf-8", errors="replace"), end="")
    print(result.stderr.decode("utf-8", errors="replace"), end="", file=sys.stderr)
    return result


def main() -> int:
    """仅在指定任务tmp目录编译并运行针对性的真实源码回归。"""
    sys.dont_write_bytecode = True
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", required=True)
    parser.add_argument("--before-root", type=Path)
    parser.add_argument("--cc", default="gcc")
    args = parser.parse_args()
    output = Path(args.output_root).resolve()
    if not output.is_relative_to(ROOT / "tmp"):
        raise ValueError("host artifacts must remain under repository tmp/task")
    output.mkdir(parents=True, exist_ok=True)
    compiler = shutil.which(args.cc)
    if compiler is None:
        raise ValueError("host C compiler not found: " + args.cc)
    source = output / "ordinary_relay_wait_host.c"
    executable = output / "ordinary_relay_wait_host.exe"
    source.write_text(build_source(args.before_root), encoding="utf-8", newline="\n")
    includes = ["-I", str(CPU2 / "Services/ParamStorage"),
                "-I", str(CPU2 / "BSP/Peripherals/inc")]
    compiled = run_logged(output, "compile", [compiler, "-std=c11", "-Wall", "-Wextra",
        "-Werror", *includes, str(source), "-o", str(executable)])
    if compiled.returncode:
        return compiled.returncode
    return run_logged(output, "behavior", [str(executable)]).returncode


PREAMBLE = r'''
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "system_parameter.h"
#include "cpu2_board.h"
#define HOST_CHECK(x) do { if (!(x)) { fprintf(stderr, "RELAY_WAIT_ASSERT line=%u expression=%s\n", (unsigned)__LINE__, #x); exit(1); } } while (0)
#define RELAY_OUTPUT_COUNT RELAY_ALARM_CHANNEL_COUNT
#define FAULT_ASYNC_SOURCE_STARTUP 1U
volatile DeviceParameters g_deviceParams;
volatile MeasurementResult g_measurement;
volatile uint8_t new_command_ready;
/* 此用例不注入纯查询；查询与后续STOP的真实收帧另由专用回归覆盖。 */
uint8_t SerialCommand_DeferReadOnlyReadyLocked(void) { return 0U; }
'''

PORTS = r'''
/* 主机端口只产生时间、反馈与新命令事实，不模拟等待或分派算法。 */
static volatile DeviceCommandArgumentSnapshot g_pending_command_arguments;
static DeviceCommandArgumentSnapshot g_active_command_arguments;
static volatile uint32_t g_command_argument_generations[DEVICE_COMMAND_ARG_COUNT];
static RelayOutputFeedbackSnapshot relay_feedback_snapshot;
static uint8_t relay_feedback_fault_mask, relay_output_initialized;
static Cpu2BoardRevision host_board_revision;
static uint32_t host_now, host_elapsed, host_ready_after, host_fault_after;
static uint32_t host_command_after, host_argument_after, host_delay_calls;
static uint32_t host_irq, host_ipsr, host_basepri, host_faultmask;
static uint32_t host_dispatches, host_start_calls, host_cancel_calls, host_failures;
static uint32_t host_recovery_updates, host_recovery_cancels, host_observed_argument;
static uint32_t host_startup_clears, host_async_fault;
static CommandType host_new_command, host_observed_command;
static struct {
    uint8_t active, awaiting_retry_result, requires_running_confirmation;
    CommandType command;
    uint32_t command_retry_count;
} s_fault_recovery;

static uint32_t __get_PRIMASK(void) { return host_irq; }
static uint32_t __get_IPSR(void) { return host_ipsr; }
static uint32_t __get_BASEPRI(void) { return host_basepri; }
static uint32_t __get_FAULTMASK(void) { return host_faultmask; }
static void __disable_irq(void) { host_irq = 1U; }
static void __set_PRIMASK(uint32_t value) { host_irq = value; }
static void __DMB(void) { }
static uint32_t HAL_GetTick(void) { return host_now; }
static void HAL_Delay(uint32_t milliseconds);
Cpu2BoardRevision Cpu2Board_GetRevision(void) { return host_board_revision; }
SafetyOutputAccessResult SafetyOutputAccess_CheckOrdinaryAdmission(void)
{ return SAFETY_OUTPUT_ACCESS_GRANTED; }
static uint32_t FaultManager_GetLatchedAsyncError(void) { return host_async_fault; }
static const char *GetShortFilename(const char *path) { return path; }
static void FaultManager_SetErrorState(uint32_t code, const char *file, uint32_t line, const char *function)
{
    (void)file;
    (void)line;
    (void)function;
    g_measurement.device_status.error_code = code;
}
static uint8_t FaultRecovery_CommandRequiresRunningConfirmation(CommandType command)
{ (void)command; return 0U; }
static int HostQuietPrint(const char *format, ...) { (void)format; return 0; }
#define printf(...) HostQuietPrint(__VA_ARGS__)
static uint32_t AoOutput_CheckMeasurementStart(void) { return NO_ERROR; }
static void SiProfile_HandleCancel(void)
{ ++host_cancel_calls; g_measurement.si_profile_runtime.phase = SI_PROFILE_PHASE_IDLE; }
static void SiProfile_HandleFailure(void) { ++host_failures; }
static void FaultManager_ClearAsyncError(uint32_t source)
{ (void)source; ++host_startup_clears; }
static void Encoder_BeginNewProcess(void) { }
static uint32_t PowerMonitor_BeginNewProcess(void) { return NO_ERROR; }
static int MeasureStart(void) { ++host_start_calls; return (int)NO_ERROR; }
static uint8_t SensorService_IsDetectionValid(void) { return 1U; }
static uint32_t SensorService_Detect(void) { return NO_ERROR; }
uint32_t RestoreFactoryParamsConfig(void) { return NO_ERROR; }
static void PartDiagnostics_HandleCommand(void) { ++host_dispatches; }
static uint32_t WirelessPairing_RunByRssiWithValidator(uint32_t (*validator)(void))
{ (void)validator; return NO_ERROR; }
#define SET_ERROR(value) do { g_measurement.device_status.error_code = (uint32_t)(value); } while (0)
static void FaultRecovery_UpdateAfterCommand(CommandType command)
{ (void)command; ++host_recovery_updates; }
static void FaultRecovery_Cancel(const char *reason)
{ (void)reason; ++host_recovery_cancels; }
void process_device_params_deferred_tasks(void) { }
SafetyOutputAccessResult SafetyOutputAccess_CheckOrdinaryActivity(SafetyOutputActivityLease activity)
{ (void)activity; return SAFETY_OUTPUT_ACCESS_GRANTED; }
static void HostDispatch(void)
{
    ++host_dispatches;
    host_observed_command = g_measurement.device_status.current_command;
    host_observed_argument = DeviceCommandArguments_Get(DEVICE_COMMAND_ARG_CALIBRATE_OIL_LEVEL);
}
'''

CLOCK_PORT = r'''
/* 以单调软件时刻注入独立反馈和请求；不直接更改运行核或分派结果。 */
static void HAL_Delay(uint32_t milliseconds)
{
    HOST_CHECK(host_irq == 0U && host_ipsr == 0U);
    ++host_delay_calls;
    host_now += milliseconds;
    host_elapsed += milliseconds;
    if (host_elapsed >= host_argument_after) {
        g_deviceParams.calibrateOilLevel = 9999U;
        ++g_command_argument_generations[DEVICE_COMMAND_ARG_CALIBRATE_OIL_LEVEL];
        host_argument_after = UINT32_MAX;
    }
    if (host_elapsed >= host_command_after) {
        HOST_CHECK(DeviceCommand_Queue(host_new_command));
        host_command_after = UINT32_MAX;
    }
    if (host_elapsed >= host_ready_after) {
        relay_feedback_snapshot.confirmed_mask = 1U;
        relay_feedback_snapshot.sample_tick = host_now;
    }
    if (host_elapsed >= host_fault_after) { relay_feedback_fault_mask = 1U; }
}
'''

TESTS = r'''
/* 每项均从真实队列和参数捕获进入，不把已请求当成实际分派。 */
static void HostReset(void)
{
    (void)HAL_Delay; (void)__get_IPSR; (void)__get_BASEPRI; (void)__get_FAULTMASK;
    memset((void *)&g_deviceParams, 0, sizeof(g_deviceParams));
    memset((void *)&g_measurement, 0, sizeof(g_measurement));
    memset((void *)&g_pending_command_arguments, 0, sizeof(g_pending_command_arguments));
    memset(&g_active_command_arguments, 0, sizeof(g_active_command_arguments));
    memset((void *)g_command_argument_generations, 0, sizeof(g_command_argument_generations));
    memset(&relay_feedback_snapshot, 0, sizeof(relay_feedback_snapshot));
    memset(&s_fault_recovery, 0, sizeof(s_fault_recovery));
    host_now = host_elapsed = host_delay_calls = 0U;
    host_ready_after = host_fault_after = host_argument_after = host_command_after = UINT32_MAX;
    host_irq = host_ipsr = host_basepri = host_faultmask = 0U;
    host_dispatches = host_start_calls = host_cancel_calls = host_failures = 0U;
    host_recovery_updates = host_recovery_cancels = host_observed_argument = 0U;
    host_startup_clears = host_async_fault = 0U;
    host_new_command = host_observed_command = CMD_NONE;
    new_command_ready = 0U;
    relay_feedback_fault_mask = 0U;
    relay_output_initialized = 1U;
    host_board_revision = CPU2_BOARD_RELAY_EXPANSION;
    relay_feedback_snapshot.monitored_mask = 1U;
    g_deviceParams.relayAlarm[0].operating_mode = 1U;
    g_deviceParams.calibrateOilLevel = 1234U;
}

/* 进入本轮正式命令；参数必须由产品pending快照提升为active。 */
static CommandType HostTake(CommandType command)
{
    CommandType selected = CMD_UNKNOWN;
    HOST_CHECK(DeviceCommand_Queue(command));
    HOST_CHECK(DeviceCommand_TakePending(&selected));
    HOST_CHECK(selected == command && g_deviceParams.command == CMD_NONE);
    return selected;
}

/* 等待稳定后原命令仅分派一次，期间全局改值不得替换原请求参数。 */
static void TestStableAndArguments(void)
{
    HostReset();
    host_ready_after = 500U;
    host_argument_after = 20U;
    App_ExecuteMeasureCommand(HostTake(CMD_CALIBRATE_OIL), (SafetyOutputActivityLease){0});
    HOST_CHECK(host_dispatches == 1U && host_observed_command == CMD_CALIBRATE_OIL);
    HOST_CHECK(host_start_calls == 1U && host_elapsed == 500U);
    HOST_CHECK(host_observed_argument == 1234U && g_deviceParams.calibrateOilLevel == 9999U);
    HOST_CHECK(g_deviceParams.command == CMD_NONE && g_measurement.device_status.current_command == CMD_NONE);
    HOST_CHECK(host_recovery_updates == 1U && host_recovery_cancels == 0U);
    puts("stable-original-command: elapsed=500ms dispatch=1 argument=1234 global=9999 PASS");
}

/* 新STOP或其它正式命令保留邮箱，等待中的旧命令不得执行动作。 */
static void TestCommandPreemption(CommandType next)
{
    HostReset();
    host_command_after = 25U;
    host_new_command = next;
    host_ready_after = 500U;
    App_ExecuteMeasureCommand(HostTake(CMD_CALIBRATE_OIL), (SafetyOutputActivityLease){0});
    HOST_CHECK(host_elapsed == 25U && host_dispatches == 0U && host_start_calls == 0U);
    HOST_CHECK(g_deviceParams.command == next);
    HOST_CHECK(g_measurement.device_status.current_command == CMD_NONE);
    HOST_CHECK(host_cancel_calls == 1U && host_recovery_cancels == 1U);
    fprintf(stdout, "new-command-preemption: next=%u elapsed=25ms old-dispatch=0 pending-preserved PASS\n", (unsigned)next);
}

/* 实际反馈故障与本地等待上限均回到原错误处理，不假定输出已恢复。 */
static void TestFaultAndTimeout(void)
{
    HostReset();
    host_fault_after = 120U;
    App_ExecuteMeasureCommand(HostTake(CMD_CALIBRATE_OIL), (SafetyOutputActivityLease){0});
    HOST_CHECK(host_elapsed == 120U && host_dispatches == 0U);
    HOST_CHECK(g_measurement.device_status.error_code == RELAY_CONTACT_FEEDBACK_ERROR);
    HOST_CHECK(host_failures == 1U && host_start_calls == 0U);
    puts("feedback-fault: elapsed=120ms dispatch=0 original-error PASS");
    HostReset();
    App_ExecuteMeasureCommand(HostTake(CMD_CALIBRATE_OIL), (SafetyOutputActivityLease){0});
    HOST_CHECK(host_elapsed == 750U && host_dispatches == 0U);
    HOST_CHECK(g_measurement.device_status.error_code == RELAY_CONTACT_FEEDBACK_ERROR);
    puts("feedback-wait-timeout: elapsed=750ms dispatch=0 PASS");
}

/* SI回液位暂时等反馈时保留已有候选，不制造一轮取消。 */
static void TestSiReturnCandidate(void)
{
    HostReset();
    host_ready_after = 250U;
    g_measurement.si_profile_runtime.phase = SI_PROFILE_PHASE_RETURNING_LEVEL;
    App_ExecuteMeasureCommand(HostTake(CMD_FIND_OIL), (SafetyOutputActivityLease){0});
    HOST_CHECK(host_dispatches == 1U && host_observed_command == CMD_FIND_OIL);
    HOST_CHECK(host_cancel_calls == 0U && host_elapsed == 250U);
    HOST_CHECK(g_measurement.si_profile_runtime.phase == SI_PROFILE_PHASE_RETURNING_LEVEL);
    puts("si-return-candidate: elapsed=250ms candidate-retained PASS");
}

/* 执行真实恢复提交和App分派；等待不能转成新正式命令或清空原计数。 */
static void TestRecoveryOwnership(void)
{
    CommandType selected = CMD_NONE;
    HostReset();
    (void)HostTake(CMD_CALIBRATE_OIL);
    g_measurement.device_status.current_command = CMD_NONE;
    s_fault_recovery.active = 1U;
    s_fault_recovery.command = CMD_CALIBRATE_OIL;
    s_fault_recovery.command_retry_count = 2U;
    host_irq = 1U;
    HOST_CHECK(!DeviceCommand_PrepareRecoveryExecutionLocked(CMD_CALIBRATE_OIL, &selected));
    HOST_CHECK(selected == CMD_CALIBRATE_OIL);
    HOST_CHECK(FaultRecovery_CommitRetryDispatchLocked(selected));
    host_irq = 0U;
    host_ready_after = 500U;
    App_ExecuteMeasureCommand(selected, (SafetyOutputActivityLease){0});
    HOST_CHECK(host_recovery_updates == 1U && host_recovery_cancels == 0U);
    HOST_CHECK(s_fault_recovery.command_retry_count == 3U && s_fault_recovery.awaiting_retry_result == 1U);
    HOST_CHECK(g_deviceParams.command == CMD_NONE && host_dispatches == 1U);
    puts("recovery-owner: elapsed=500ms retry-count=3 original-update=1 no-requeue PASS");
}

#if HOST_HAS_WAIT
/* V1 启用继电器输出时只依赖初始化就绪，无需触点确认。 */
static void TestV1WithoutFeedback(void)
{
    HostReset();
    host_board_revision = CPU2_BOARD_LEGACY;
    relay_feedback_snapshot.monitored_mask = 0U;
    relay_output_initialized = 0U;
    HOST_CHECK(RelayOutput_CheckMeasurementStart() == STATE_SWITCH);

    relay_output_initialized = 1U;
    HOST_CHECK(RelayOutput_CheckMeasurementStart() == NO_ERROR);
    App_ExecuteMeasureCommand(HostTake(CMD_FIND_OIL), (SafetyOutputActivityLease){0});
    HOST_CHECK(host_delay_calls == 0U && host_dispatches == 1U);
    HOST_CHECK(g_measurement.device_status.error_code == NO_ERROR);
    puts("v1-relay-output: initialized, no feedback wait, ordinary dispatch PASS");
}

/* 直接核对无等待快路径、无效调用域及滴答回绕，不复制等待算法。 */
static void TestWaitEdges(void)
{
    HostReset();
    relay_feedback_snapshot.confirmed_mask = 1U;
    HOST_CHECK(RelayOutput_WaitMeasurementStart() == NO_ERROR && host_delay_calls == 0U);
    HostReset();
    relay_feedback_fault_mask = 1U;
    HOST_CHECK(RelayOutput_WaitMeasurementStart() == RELAY_CONTACT_FEEDBACK_ERROR && host_delay_calls == 0U);
    for (uint32_t invalid = 0U; invalid < 4U; ++invalid) {
        HostReset();
        if (invalid == 0U) { host_ipsr = 1U; }
        if (invalid == 1U) { host_irq = 1U; }
        if (invalid == 2U) { host_basepri = 1U; }
        if (invalid == 3U) { host_faultmask = 1U; }
        HOST_CHECK(RelayOutput_WaitMeasurementStart() == SYSTEM_CALL_CONDITION_ERROR);
        HOST_CHECK(host_delay_calls == 0U);
    }
    HostReset();
    host_now = UINT32_MAX - 5U;
    relay_feedback_snapshot.sample_tick = host_now;
    host_ready_after = 10U;
    HOST_CHECK(RelayOutput_WaitMeasurementStart() == NO_ERROR && host_elapsed == 10U);
    HostReset();
    host_async_fault = ENCODER_PARITY_ERROR;
    host_ready_after = 10U;
    HOST_CHECK(RelayOutput_WaitMeasurementStart() == NO_ERROR && host_elapsed == 10U);
    puts("wait-edges: ready/fault immediate; invalid-context refused; tick-wrap; old-encoder-owner retained PASS");
}
#endif

/* 逐项运行软件事实；结果不代表实际触点、电机或目标板时序。 */
int main(void)
{
    TestStableAndArguments();
    TestCommandPreemption(CMD_CANCEL_MEASUREMENT);
    TestCommandPreemption(CMD_FIND_WATER);
    TestFaultAndTimeout();
    TestSiReturnCandidate();
    TestRecoveryOwnership();
#if HOST_HAS_WAIT
    TestV1WithoutFeedback();
    TestWaitEdges();
#endif
    puts("ORDINARY_MEASUREMENT_RELAY_WAIT=PASS; actual-source host regression; hardware not tested");
    return 0;
}
'''


if __name__ == "__main__":
    raise SystemExit(main())
