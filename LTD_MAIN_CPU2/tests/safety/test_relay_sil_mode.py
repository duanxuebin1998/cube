"""Exercise relay and AO work-mode contracts with product sources and both headers."""
from __future__ import annotations

import argparse
from pathlib import Path
import re
import shutil

from test_ordinary_measurement_relay_wait import (
    CPU2, ROOT, definition, load_extractor, read_source, run_logged,
)

CPU3 = ROOT / "LTD_DISPLAY_CPU3"
RELAY = CPU2 / "Services/Relay"
SAFETY = CPU2 / "Services/Safety"
CANDIDATE = CPU2 / "tests/safety/candidate"
SENSOR_SAFE = CPU2 / "Services/Sensor/Protocols/SensorSafe"
LTD = ROOT / "docs/01_协议与寄存器/LTD共享Modbus协议"
LH = CPU3 / "Communication/external/lh_modbus"
LTD_COMM = CPU3 / "Communication/external/ltd_modbus"

REGISTER_TEST = r'''
#include "system_parameter.h"
#include "stateformodbus.h"

_Static_assert(DEVICE_PROTOCOL_VERSION == 48U, "selected safety relay levels contract version");
_Static_assert(REG_AO_OUTPUT_RUNTIME_APPLY_STATE == 0x141EU, "AO apply state");
_Static_assert(REG_AO_OUTPUT_RUNTIME_REQUESTED_GENERATION == 0x1420U, "AO request generation");
_Static_assert(REG_AO_OUTPUT_RUNTIME_APPLIED_GENERATION == 0x1422U, "AO confirmation generation");
_Static_assert(REG_AO_OUTPUT_RUNTIME_CURRENT_VALID == 0x1424U, "AO current validity");
_Static_assert(REG_AO_OUTPUT_RUNTIME_BLOCK_END == 0x1426U, "AO snapshot bound");
_Static_assert(HOLDREGISTER_DEVICEPARAM_AO_WORK_MODE == 0x0600U, "AO work mode address");
_Static_assert(HOLDREGISTER_DEVICEPARAM_AO_OUTPUT_SOURCE == 0x0604U, "AO process source address");
_Static_assert(HOLDREGISTER_AO_SIMULATION_ENABLE == 0x061AU, "AO volatile switch address");
_Static_assert(AO_WORK_MODE_SAFETY_OUTPUT == 3U, "AO safety work mode");
_Static_assert(AO_WORK_MODE_HART_SLAVE_OUTPUT == 2U, "HART is a separate work mode");
_Static_assert(REG_PARAMETER_SAVE_REQUESTED_GENERATION == 0x0024U, "save requested address");
_Static_assert(REG_PARAMETER_SAVE_COMPLETED_GENERATION == 0x0026U, "save completed address");
_Static_assert(REG_PARAMETER_SAVE_STATE == 0x0028U, "save status address");
_Static_assert(REG_RELAY_OUTPUT_PRESENTATION == 0x002AU, "relay presentation address");
_Static_assert(REG_RELAY_OUTPUT_BOARD_VERSION == 0x002CU, "board version address");
_Static_assert(REG_RELAY_CONTACT_FEEDBACK_CHANNEL1_RESERVED == 0x0034U, "old reserved address");
_Static_assert(REG_RELAY_CONTACT_FEEDBACK_CHANNEL4_RESERVED == 0x003AU, "old reserved address");
_Static_assert(REG_STRIDE == 2U, "relay operating-mode width");
_Static_assert(RELAY_ALARM_OPERATING_DISABLED == 0U, "disabled");
_Static_assert(RELAY_ALARM_OPERATING_OUTPUT_PASSIVE == 1U, "ordinary output");
_Static_assert(RELAY_ALARM_OPERATING_OUTPUT_SIL == 2U, "safety output");

/* 确认四个旧操作地址继续承载同一枚举。 */
static int check_addresses(void)
{
    const uint32_t expected[] = {0x0700U, 0x071AU, 0x0734U, 0x074EU};
    for (uint32_t channel = 0; channel < 4U; ++channel) {
        if (HOLDREGISTER_DEVICEPARAM_RELAY_OPERATING_MODE(channel) != expected[channel] ||
            !LtdModbus_HoldingWriteRangeIsValid((uint16_t)expected[channel],
                HOLDREGISTER_RELAY_ALARM_CHANNEL_REG_COUNT)) {
            return 1;
        }
    }
    return 0;
}
'''

CPU3_SAVE_PORTS = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

enum {VERIFY_SAVE, PENDING_SAVE, FAIL_SAVE, OTHER_CONFIG, CHANGED_GENERATION, REJECT_WRITE, BUSY_WRITE};
static uint32_t test_case, write_count, reads_after_write, refresh_count;
static uint32_t fields[HOLDREGISTER_RELAY_ALARM_FIELD_COUNT];
static const char *message;
static uint32_t ao_state, ao_requested, ao_applied, ao_current_valid;
static bool s_cpu2_has_protocol_snapshot;
static uint32_t s_cpu2_protocol_version;

static uint32_t CPU2_CommGetSnapshotGeneration(void) { return 1U; }
static void HAL_Delay(uint32_t ms) { (void)ms; }
static uint8_t CPU2_CommGetLastModbusException(void)
{
    if (test_case == REJECT_WRITE) {
        return CPU2_MODBUS_EX_ILLEGAL_VALUE;
    }
    return test_case == BUSY_WRITE ? CPU2_MODBUS_EX_SLAVE_DEVICE_BUSY : 0U;
}
static void CPU2_CommRequestParameterRefresh(void) { ++refresh_count; }
static void display_cpu2_comm_failure(void) { assert(false); }
static void display_cpu2_modbus_exception(uint8_t ex)
{
    assert(test_case == BUSY_WRITE && ex == CPU2_MODBUS_EX_SLAVE_DEVICE_BUSY);
    message = "CPU2 Busy";
}
static void RelaySetup_Message(uint8_t *cn, uint8_t *en) { (void)cn; message = (const char *)en; }

static bool CPU2_CombinatePackage_Send(uint8_t function, uint16_t address,
                                      uint16_t count, uint32_t *words)
{
    if (function == FUNCTIONCODE_WRITE_MULREGISTER) {
        assert(address == 0x0700U && count == HOLDREGISTER_RELAY_ALARM_CHANNEL_REG_COUNT && words);
        ++write_count;
        if (test_case == REJECT_WRITE) {
            return false;
        }
        memcpy(fields, words, sizeof(fields));
        if (test_case == BUSY_WRITE) {
            /* CPU2 可以先更新 RAM，再因保存登记失败返回忙。 */
            return false;
        }
        if (test_case == OTHER_CONFIG) {
            fields[6] ^= 1U;
        }
    }
    return true;
}

static void pack_word(uint16_t *out, uint32_t word)
{
    out[0] = (uint16_t)(word >> 16U);
    out[1] = (uint16_t)word;
}

static bool CPU2_CommReadHoldingSnapshot(uint16_t address, uint16_t count, uint16_t *out)
{
    assert(address == 0x0700U && count == HOLDREGISTER_RELAY_ALARM_CHANNEL_REG_COUNT);
    for (uint32_t field = 0U; field < HOLDREGISTER_RELAY_ALARM_FIELD_COUNT; ++field) {
        pack_word(&out[field * REG_STRIDE], fields[field]);
    }
    return true;
}

static bool CPU2_CommReadInputSnapshot(uint16_t address, uint16_t count, uint16_t *out)
{
    if (address == REG_AO_OUTPUT_RUNTIME_BASE) {
        assert(count == REG_AO_OUTPUT_RUNTIME_BLOCK_END - REG_AO_OUTPUT_RUNTIME_BASE);
        memset(out, 0, count * sizeof(*out));
        pack_word(out + REG_AO_OUTPUT_RUNTIME_APPLY_STATE - address, ao_state);
        pack_word(out + REG_AO_OUTPUT_RUNTIME_REQUESTED_GENERATION - address, ao_requested);
        pack_word(out + REG_AO_OUTPUT_RUNTIME_APPLIED_GENERATION - address, ao_applied);
        pack_word(out + REG_AO_OUTPUT_RUNTIME_CURRENT_VALID - address, ao_current_valid);
        return true;
    }
    assert(address == REG_PARAMETER_SAVE_REQUESTED_GENERATION && count == 6U);
    uint32_t requested = 10U;
    uint32_t completed = 10U;
    uint32_t status = PARAMETER_SAVE_VERIFIED;

    if (write_count != 0U) {
        ++reads_after_write;
        requested = 11U;
        completed = 11U;
        if (test_case == PENDING_SAVE) {
            completed = 10U;
            status = PARAMETER_SAVE_PENDING;
        } else if (test_case == FAIL_SAVE) {
            completed = 10U;
            status = PARAMETER_SAVE_FAILED;
        } else if ((test_case == CHANGED_GENERATION) && (reads_after_write > 1U)) {
            requested = 12U;
            status = PARAMETER_SAVE_PENDING;
        }
    }
    pack_word(out, requested);
    pack_word(out + 2U, completed);
    pack_word(out + 4U, status);
    return true;
}
'''

CPU3_TESTS = r'''
static void check_save_readback(void)
{
    const char *expected[] = {"Saved", "Save unconfirmed", "Save failed",
                             "Save unconfirmed", "Save unconfirmed"};
    uint32_t original[HOLDREGISTER_RELAY_ALARM_FIELD_COUNT] = {0};
    uint32_t desired[HOLDREGISTER_RELAY_ALARM_FIELD_COUNT] = {2U, 1U, 1U, 1U, 5U, 5U, 0x42B40000U};

    for (test_case = 0U; test_case < sizeof(expected) / sizeof(expected[0]); ++test_case) {
        write_count = reads_after_write = refresh_count = 0U;
        memset(fields, 0, sizeof(fields));
        assert(RelaySetup_Save(0x0700U, 0U, HOLDREGISTER_RELAY_ALARM_CHANNEL_REG_COUNT, desired, original));
        assert(write_count == 1U);
        assert(message != NULL && strcmp(message, expected[test_case]) == 0);
        assert(refresh_count == ((test_case == VERIFY_SAVE) ? 0U : 1U));
    }
    memset(fields, 0, sizeof(fields));
    write_count = reads_after_write = refresh_count = 0U;
    test_case = REJECT_WRITE;
    assert(!RelaySetup_Save(0x0700U, 0U, HOLDREGISTER_RELAY_ALARM_CHANNEL_REG_COUNT, desired, original));
    assert(strcmp(message, "Not accepted") == 0 && refresh_count == 0U && write_count == 1U);
    assert(memcmp(fields, original, sizeof(fields)) == 0);

    write_count = reads_after_write = 0U;
    test_case = BUSY_WRITE;
    assert(RelaySetup_Save(0x0700U, 0U, HOLDREGISTER_RELAY_ALARM_CHANNEL_REG_COUNT, desired, original));
    assert(strcmp(message, "CPU2 Busy") == 0 && refresh_count == 1U && write_count == 1U);
    assert(memcmp(fields, desired, sizeof(fields)) == 0);
}

static uint32_t raw_number(float value)
{
    uint32_t raw;
    memcpy(&raw, &value, sizeof(raw));
    return raw;
}

static void check_setup_draft(void)
{
    const uint32_t tank = 11000U;
    const uint32_t blind = 1000U;
    uint8_t field;
    uint32_t draft[HOLDREGISTER_RELAY_ALARM_FIELD_COUNT] = {
        [RELAY_FIELD_MODE] = RELAY_ALARM_OPERATING_OUTPUT_SIL,
        [RELAY_FIELD_SOURCE] = RELAY_ALARM_SOURCE_SAFE_INTERFACE
    };

    assert(RelaySetup_CheckDraft(draft, tank, blind, &field) == RELAY_SETUP_COMBINATION);
    assert(field == RELAY_FIELD_COMBINATION);
    draft[RELAY_FIELD_COMBINATION] = RELAY_ALARM_DIGITAL_H;
    assert(RelaySetup_CheckDraft(draft, tank, blind, &field) == RELAY_SETUP_LIMIT);
    assert(field == RELAY_FIELD_H);
    draft[RELAY_FIELD_H] = raw_number(800.0f);
    assert(RelaySetup_CheckDraft(draft, tank, blind, &field) == RELAY_SETUP_OK);
    draft[RELAY_FIELD_COMBINATION] = RELAY_ALARM_DIGITAL_H_OR_HH;
    draft[RELAY_FIELD_HH] = raw_number(799.99f);
    assert(RelaySetup_CheckDraft(draft, tank, blind, &field) == RELAY_SETUP_ORDER);
    assert(field == RELAY_FIELD_HH);
    draft[RELAY_FIELD_HH] = raw_number(900.0f);
    assert(RelaySetup_CheckDraft(draft, tank, blind, &field) == RELAY_SETUP_OK);
    draft[RELAY_FIELD_COMBINATION] = RELAY_ALARM_DIGITAL_H;

    draft[RELAY_FIELD_HYSTERESIS] = raw_number(700.0f);
    assert(RelaySetup_CheckDraft(draft, tank, blind, &field) == RELAY_SETUP_RELEASE);
    assert(field == RELAY_FIELD_HYSTERESIS);
    draft[RELAY_FIELD_HYSTERESIS] = raw_number(699.9f);
    assert(RelaySetup_CheckDraft(draft, tank, blind, &field) == RELAY_SETUP_OK);
    assert(RelaySetup_CheckDraft(draft, tank, tank - RELAY_SETUP_TOP_GUARD_01MM, &field) == RELAY_SETUP_SPAN);
    assert(field == RELAY_FIELD_MODE);

    draft[RELAY_FIELD_COMBINATION] = RELAY_ALARM_DIGITAL_L;
    draft[RELAY_FIELD_L] = raw_number(300.0f);
    assert(RelaySetup_CheckDraft(draft, tank, blind, &field) == RELAY_SETUP_OK);
    draft[RELAY_FIELD_HYSTERESIS] = raw_number(700.0f);
    assert(RelaySetup_CheckDraft(draft, tank, blind, &field) == RELAY_SETUP_RELEASE);
    assert(field == RELAY_FIELD_HYSTERESIS);
    draft[RELAY_FIELD_HYSTERESIS] = raw_number(-0.01f);
    assert(RelaySetup_CheckDraft(draft, tank, blind, &field) == RELAY_SETUP_HYSTERESIS);
    draft[RELAY_FIELD_HYSTERESIS] = raw_number(1.0f);
    draft[RELAY_FIELD_LL] = raw_number(NAN);
    assert(RelaySetup_CheckDraft(draft, tank, blind, &field) == RELAY_SETUP_OK);
    draft[RELAY_FIELD_COMBINATION] = RELAY_ALARM_DIGITAL_L_OR_LL;
    assert(RelaySetup_CheckDraft(draft, tank, blind, &field) == RELAY_SETUP_NUMBER);
    assert(field == RELAY_FIELD_LL);

    draft[RELAY_FIELD_MODE] = RELAY_ALARM_OPERATING_OUTPUT_PASSIVE;
    assert(RelaySetup_CheckDraft(draft, tank, blind, &field) == RELAY_SETUP_SOURCE);
    assert(field == RELAY_FIELD_SOURCE);
    draft[RELAY_FIELD_MODE] = RELAY_ALARM_OPERATING_DISABLED;
    assert(RelaySetup_CheckDraft(draft, tank, blind, &field) == RELAY_SETUP_OK);
}

static void check_ao_apply_readback(void)
{
    uint32_t generation, state;
    s_cpu2_protocol_version = 44U;
    s_cpu2_has_protocol_snapshot = true;
    assert(!CPU2_CommIsProtocolCompatible());
    s_cpu2_protocol_version = 45U;
    assert(!CPU2_CommIsProtocolCompatible());
    s_cpu2_protocol_version = 46U;
    assert(!CPU2_CommIsProtocolCompatible());
    s_cpu2_protocol_version = 47U;
    assert(!CPU2_CommIsProtocolCompatible());
    s_cpu2_protocol_version = 48U;
    assert(CPU2_CommIsProtocolCompatible());
    s_cpu2_has_protocol_snapshot = false;
    assert(!CPU2_CommIsProtocolCompatible());

    ao_state = AO_APPLY_STANDBY;
    ao_requested = 3U;
    ao_applied = 2U;
    ao_current_valid = 1U;
    assert(AoSetup_ReadApply(&generation, &state) && generation == 3U && state == AO_APPLY_PENDING);
    ao_applied = ao_requested;
    ao_current_valid = 0U;
    assert(AoSetup_ReadApply(&generation, &state) && state == AO_APPLY_PENDING);
    ao_current_valid = 1U;
    assert(AoSetup_ReadApply(&generation, &state) && state == AO_APPLY_STANDBY);
    ao_state = AO_APPLY_FAULT;
    ao_applied = 0U;
    assert(AoSetup_ReadApply(&generation, &state) && state == AO_APPLY_FAULT);
    puts("AO_CPU3_APPLY=PASS (strict protocol and current-generation confirmation)");
}

int main(void)
{
    const uint16_t lh_addresses[] = {
        LH_HR_RELAY_K1_BASE, LH_HR_RELAY_K2_BASE, LH_HR_RELAY_K3_BASE,
    };
    if (check_addresses() != 0) {
        return 1;
    }
    for (unsigned i = 0; i < sizeof(lh_addresses) / sizeof(lh_addresses[0]); ++i) {
        for (uint32_t mode = 0U; mode <= 2U; ++mode) {
            if (!lh_relay_field_value_is_valid(lh_addresses[i], mode)) {
                return 2;
            }
        }
        if (lh_relay_field_value_is_valid(lh_addresses[i], 3U)) {
            return 3;
        }
    }
    check_save_readback();
    check_setup_draft();
    check_ao_apply_readback();
    puts("RELAY_CPU3_SETUP=PASS (draft checks and save readback)");
    return 0;
}
'''

CPU3_AO_FRESHNESS_PORTS = r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "ltd_modbus_slave.h"

static bool s_cpu2_has_ao_snapshot, s_cpu2_has_protocol_snapshot = true;
static bool s_cpu2_has_status_snapshot = true, s_cpu2_comm_fault_active;
static uint32_t s_cpu2_ao_snapshot_tick, s_cpu2_ao_last_full_read_tick;
static uint32_t s_cpu2_protocol_version = DEVICE_PROTOCOL_VERSION;
static uint32_t tick;
static uint16_t InputRegisterArray[INPUTREGISTER_AMOUNT];

static uint32_t HAL_GetTick(void) { return tick; }
static bool CPU2_CommHasFixedPointSnapshot(void) { return true; }
static bool CPU2_CommReadHoldingSnapshot(uint16_t start, uint16_t count, uint16_t *out)
{ (void)start; (void)count; (void)out; assert(false); return false; }
static bool ltd_read_cpu3_holding(uint16_t start, uint16_t count, uint16_t *out)
{ (void)start; (void)count; (void)out; assert(false); return false; }
static uint16_t CRC16_Calculate(uint8_t *tx, uint16_t count)
{ (void)tx; (void)count; return 0U; }
"""

CPU3_AO_POLL_PORTS = r"""
static bool s_cpu2_snapshot_resync_requested, s_cpu2_parameter_refresh_requested;
static bool s_cpu2_factory_restore_refresh_pending, s_cpu2_has_parameter_snapshot;
static uint32_t s_cpu2_confirmed_command_argument_mask;
static uint16_t g_holding_regs[HOLDREGISTER_AMOUNT];
static unsigned ao_attempts, status_reads, level_reads, relay_reads;
static bool ao_responds;
static uint32_t ao_latency;
typedef uint32_t Cpu2ProfileSnapshotKey;
enum { CPU2_PROFILE_SYNC_IDLE };
static struct { uint32_t stage; Cpu2ProfileSnapshotKey target_key; } s_cpu2_profile_sync;
volatile MeasurementResult g_measurement;

#define CPU3_LOG_INFO(...) ((void)0)
static void CPU2_ResetFixedPointSnapshotHandshake(bool invalidated) { (void)invalidated; }
static bool CPU2_PollFixedPointSnapshotHandshake(void) { return true; }
static bool CPU2_ProfileSyncPoll(void) { return false; }
static void CPU2_ProfileStart(const Cpu2ProfileSnapshotKey *key) { (void)key; }
static void DeviceParams_StoreToRegisters(uint16_t *regs) { assert(regs == g_holding_regs); }

static bool CPU2_CombinatePackage_SendWire(uint8_t fn, uint16_t start, uint16_t count, uint32_t *data)
{
    (void)fn;
    (void)data;
    if (start == REG_AO_OUTPUT_RUNTIME_BASE) {
        ++ao_attempts;
        CPU2_CommBeginAoInputRead(start, count);
        tick += ao_latency;
        if (!ao_responds) { return false; }
        CPU2_CommPublishAoInputSnapshot(start, count);
    } else if (start == REG_DEVICE_STATUS_WORK_MODE) {
        ++status_reads;
    } else if (start == REG_OIL_MEASUREMENT_OIL_LEVEL) {
        ++level_reads;
    } else if (start == REG_RELAY_ALARM_RUNTIME_BASE) {
        ++relay_reads;
    }
    return true;
}

static bool CPU2_CombinatePackage_Send(uint8_t fn, uint16_t start, uint16_t count, uint32_t *data)
{
    return CPU2_CombinatePackage_SendWire(fn, start, count, data);
}
"""

CPU3_AO_FRESHNESS_TEST = r"""
static void check_ao_status(bool available)
{
    uint16_t words[REG_STRIDE] = {UINT16_MAX, UINT16_MAX};
    uint8_t frame[9];
    uint16_t frame_len;
    assert(CPU2_CommReadInputSnapshot(REG_AO_OUTPUT_RUNTIME_APPLY_STATE, REG_STRIDE,
                                     words) == available);
    assert(words[REG_STRIDE - 1U] == (available ? AO_APPLY_STANDBY : UINT16_MAX));
    ltd_handle_read(1U, LTD_MODBUS_FUNC_READ_INPUT_REGS, REG_AO_OUTPUT_RUNTIME_APPLY_STATE,
                    REG_STRIDE, frame, &frame_len);
    assert(frame[0] == 1U);
    if (available) {
        assert(frame_len == 9U && frame[1] == 0x04U && frame[2] == 4U);
        assert(frame[6] == AO_APPLY_STANDBY);
    } else {
        assert(frame_len == 5U && frame[1] == 0x84U && frame[2] == 0x06U);
    }
}

static void check_ao_polling(void)
{
    tick = 300000U;
    s_cpu2_ao_last_full_read_tick = 0U;
    s_cpu2_has_parameter_snapshot = false;
    ao_latency = 3000U;
    ao_responds = false;

    /* 上电阶段的 AO 单项持续失败，模拟请求超过补读间隔，仍须完成全部必读状态。 */
    for (unsigned i = 0; i < 100U; ++i) {
        tick += 200U;
        const unsigned before = ao_attempts;
        PollingInputData();
        if (ao_attempts != before) {
            PollingInputData();
            assert(ao_attempts == before + 1U);
        }
    }
    assert(s_cpu2_has_parameter_snapshot && ao_attempts > 1U);
    assert(status_reads > 1U && level_reads > 1U && relay_reads > 1U);
    check_ao_status(false);

    /* 运行期持续收到无效回复，AO 单项重试不能拖住液位/继电器。 */
    const unsigned levels_before = level_reads, relays_before = relay_reads, ao_before = ao_attempts;
    ao_latency = 0U;
    for (unsigned i = 0; i < 100U; ++i) {
        tick += 100U;
        PollingInputData();
    }
    assert(level_reads > levels_before && relay_reads > relays_before && ao_attempts > ao_before);
    check_ao_status(false);

    ao_responds = true;
    tick += 2000U;
    PollingInputData();
    check_ao_status(true);

    /* 整体链路故障仍走设备状态优先恢复入口。 */
    const unsigned old_ao = ao_attempts, old_status = status_reads;
    s_cpu2_comm_fault_active = true;
    tick += 2000U;
    PollingInputData();
    assert(status_reads == old_status + 1U && ao_attempts == old_ao);
    check_ao_status(false);
    puts("AO_CPU3_POLL_ISOLATION=PASS (mandatory startup, repeated exceptions/timeouts, recovery priority)");
}

int main(void)
{
    const uint16_t base = REG_AO_OUTPUT_RUNTIME_BASE;
    const uint16_t count = REG_AO_OUTPUT_RUNTIME_BLOCK_END - base;
    uint16_t words[2];

    assert(check_addresses() == 0);
    check_ao_status(false);
    InputRegisterArray[REG_AO_OUTPUT_RUNTIME_APPLY_STATE + 1U] = AO_APPLY_STANDBY;

    tick = UINT32_MAX - 500U;
    CPU2_CommBeginAoInputRead(base, count);
    assert(s_cpu2_ao_last_full_read_tick == tick);
    CPU2_CommPublishAoInputSnapshot(base, count);
    tick += 2999U;
    check_ao_status(true);
    tick++;
    check_ao_status(false);
    assert(CPU2_CommReadInputSnapshot(REG_PARAMETER_SAVE_STATE, REG_STRIDE, words));

    CPU2_CommBeginAoInputRead(base, count);
    CPU2_CommPublishAoInputSnapshot(base, count);
    check_ao_status(true);
    CPU2_CommBeginAoInputRead(base - 1U, 1U);
    CPU2_CommBeginAoInputRead(base + count, 1U);
    check_ao_status(true);
    CPU2_CommBeginAoInputRead(base, count);
    check_ao_status(false); /* 请求无有效回复时，旧确认不能继续使用。 */
    CPU2_CommPublishAoInputSnapshot(base, count);
    check_ao_status(true);
    const uint32_t full_read_tick = s_cpu2_ao_last_full_read_tick;
    tick++;
    CPU2_CommBeginAoInputRead(base - 1U, 2U);
    CPU2_CommPublishAoInputSnapshot(base - 1U, 2U);
    assert(s_cpu2_ao_last_full_read_tick == full_read_tick);
    check_ao_status(false);
    CPU2_CommPublishAoInputSnapshot(base, count);
    check_ao_status(true);

    s_cpu2_comm_fault_active = true;
    check_ao_status(false);
    puts("AO_CPU3_FRESHNESS=PASS (3000 ms, tick rollover, failed and partial reads, LTD busy and recovery)");
    s_cpu2_comm_fault_active = false;
    check_ao_polling();
    return 0;
}
"""


PORTS = r'''
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "relay_alarm_config.h"
#include "relay_output.h"
#include "cpu2_board.h"
#define CPU2_INTERFACE_LEVEL_ENGINEERING 1
#include "safety_board_output_io_internal.h"
#include "safety_config_source_integrity.h"
#include "safety_output_config_candidate.h"
#include "safety_output_targets.h"

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "line %d: %s\n", __LINE__, #condition); exit(1); \
} } while (0)

typedef struct { float_t value; } RelayOutputMeasurementSnapshot;
volatile DeviceParameters g_deviceParams;
static RelayAlarmRuntimeState runtime;
static unsigned ordinary_reads, clear_requests;
static uint8_t relay_feedback_fault_mask, relay_output_state_mask, gpio_mask;
static uint8_t relay_ordinary_command_valid, relay_ordinary_enabled_mask, relay_ordinary_invalid_mask;
static uint8_t relay_output_initialized = 1U, relay_output_updating;
static RelayOutputFeedbackSnapshot relay_feedback_snapshot;
static uint32_t tick = 1U;
static Cpu2BoardRevision board = CPU2_BOARD_LEGACY;
static SafetyOutputAccessResult admission = SAFETY_OUTPUT_ACCESS_GRANTED;
enum {APP_INTERFACE_BOARD_COORDINATOR_RUNNING = 1, APP_INTERFACE_BOARD_COORDINATOR_FAULT = 2,
    APP_INTERFACE_BOARD_COORDINATOR_FENCED = 3};
enum {APP_INTERFACE_OWNER_ACTIVE = 1, APP_INTERFACE_OWNER_FAULT_LOCKED = 2};
typedef int AppInterfaceBoardCoordinatorPhase;
static AppInterfaceBoardCoordinatorPhase phase;
volatile MeasurementResult g_measurement;

static uint32_t RelayOutput_EnterCritical(void) { return 0U; }
static void RelayOutput_ExitCritical(uint32_t previous) { (void)previous; }
SafetyOutputAccessResult SafetyOutputAccess_CheckOrdinaryAdmission(void) { return admission; }
static AppInterfaceBoardCoordinatorPhase AppInterfaceBoardCoordinator_GetPhase(void) { return phase; }
Cpu2BoardRevision Cpu2Board_GetRevision(void) { return board; }
bool DeviceParams_IsReloadInProgress(void) { return false; }

static uint32_t g_device_params_save_requested_generation;
static uint32_t g_device_params_save_completed_generation;
static uint8_t g_device_params_save_pending, g_device_params_save_attempt_in_progress;
static uint8_t g_device_params_reload_in_progress, g_device_params_factory_restore_in_progress;
static uint8_t g_device_params_save_generation_exhausted, g_device_params_last_save_ok;
static uint8_t g_device_params_redundancy_ok;
static uint32_t __get_PRIMASK(void) { return 0U; }
static void __disable_irq(void) {}
static void __set_PRIMASK(uint32_t previous) { (void)previous; }
#define RELAY_FEEDBACK_MAX_AGE_MS 500U


static void RelayOutput_CopyConfigSnapshot(uint32_t ch, RelayAlarmConfig *config)
{ *config = g_deviceParams.relayAlarm[ch]; }
static void RelayOutput_CopyRuntimeSnapshot(uint32_t ch, RelayAlarmRuntimeState *state)
{ (void)ch; *state = runtime; }
static float_t RelayOutput_GetInvalidAlarmValue(uint32_t source)
{ (void)source; return 0.0f; }
static void RelayOutput_CommitRuntimeState(uint32_t ch, const RelayAlarmRuntimeState *state)
{ (void)ch; runtime = *state; }
static void RelayOutput_ConsumeClearCommand(uint32_t ch, const RelayAlarmConfig *cfg, RelayAlarmRuntimeState *state)
{ (void)ch; (void)cfg; (void)state; ++clear_requests; }
static uint8_t RelayOutput_GetAlarmSourceValue(const RelayAlarmConfig *cfg,
    const RelayOutputMeasurementSnapshot *measurement, float_t *value)
{ (void)cfg; ++ordinary_reads; *value = measurement->value; return 1U; }
static void RelayOutput_ApplyValidState(const RelayAlarmConfig *cfg, RelayAlarmRuntimeState *state, float_t value)
{ (void)cfg; state->H_alarm = value >= 10.0f ? RELAY_ALARM_STATE_ACTIVE : RELAY_ALARM_STATE_INACTIVE; }
static void RelayOutput_ApplyInvalidState(const RelayAlarmConfig *cfg, RelayAlarmRuntimeState *state)
{ (void)cfg; (void)state; exit(2); }
static uint32_t RelayOutput_SelectDigitalState(const RelayAlarmConfig *cfg, const RelayAlarmRuntimeState *state)
{ (void)cfg; return state->H_alarm; }
static uint32_t HAL_GetTick(void) { return tick; }
void Cpu2Board_WriteRelay(uint32_t channel, uint8_t energize)
{
    const uint8_t bit = (uint8_t)(1U << channel);
    if (energize != 0U) { gpio_mask |= bit; }
    else { gpio_mask &= (uint8_t)~bit; }
}
static void RelayOutput_TrackCommand(uint8_t mask, uint32_t tick)
{ CHECK(mask == gpio_mask && tick != 0U); relay_feedback_snapshot.command_mask = mask; }
'''

AO_PORTS = r'''

#include "AoOutput/ao_output.h"

static uint8_t ao_filter_initialized;
static uint32_t ao_simulation_enabled;
static uint8_t ao_last_process_valid;
static uint32_t ao_last_process_base_current_mA_x100;
static uint8_t force_ordinary_fault;
static uint8_t AoOutput_ShouldUseFaultCurrent(void) { return force_ordinary_fault; }
static void AoOutput_FreezeFilter(uint32_t now) { (void)now; }
static uint32_t AoOutput_SelectFaultCurrent(const AoOutputConfig *config, int32_t *value,
                                            int32_t *percent, uint32_t *valid)
{
    (void)value; (void)percent; (void)valid;
    return config->fault_current_mA_x100;
}
uint32_t AoOutput_ReadProcessSample(AoProcessSource source, AoProcessSample *sample)
{
    (void)source;
    sample->valid = 1U;
    sample->value_01mm = 32500;
    return (uint32_t)NO_ERROR;
}
static uint8_t AoOutput_IsSelectedProcessFollowing(const AoOutputConfig *config) { (void)config; return 1U; }
static int32_t AoOutput_FilterProcess(const AoOutputConfig *config, int32_t value, uint32_t now)
{
    (void)config; (void)now;
    return value;
}
static void AoOutput_UseLastProcess(int32_t *value, int32_t *percent, uint32_t *valid)
{
    (void)value; (void)percent; (void)valid;
}
static uint32_t AoOutput_MapProcessToCurrent(const AoOutputConfig *config, int32_t value, int32_t *percent)
{
    (void)config;
    CHECK(value == 32500);
    *percent = 5000;
    return 1200U;
}
'''

AO_APPLY_PORTS = r'''
#define AO_OUTPUT_REFRESH_INTERVAL_MS 1000U
#define AO_OUTPUT_RECOVERY_VERIFY_DELAY_MS 1000U
static AoOutputRuntime ao_output_runtime;
static uint32_t ao_output_config_generation = 1U, ao_output_last_write_attempt_generation;
static uint32_t ao_output_runtime_fault_code;
static uint8_t ao_output_business_refresh_pending, ao_output_initialized = 1U;
static uint8_t ao_output_recovery_release_pending, ao_output_recovery_verify_pending;
static uint8_t ao_output_driver_ready, ao_output_diag_valid, ao_output_recover_valid;
static uint8_t ao_output_write_attempt_valid, ao_output_direct_test_rewrite_pending;
static uint8_t ao_output_update_busy, ao_output_diag_fault_active, ao_config_snapshot_valid;
static uint8_t ao_output_protection_pending;
static uint32_t ao_output_diag_active_error_code;
static AoOutputConfig ao_last_config_snapshot;
static uint32_t ao_output_recovery_verify_tick, ao_output_recovery_verify_error_code;
static uint32_t ao_output_last_diag_tick, ao_output_last_diag_error, ao_output_last_recover_tick;
static uint32_t ao_output_last_write_attempt_tick, ao_output_last_write_attempt_mA_x1000;
static uint32_t ao_output_last_recover_target_mA_x1000;
static int32_t ao_last_process_value_01mm, ao_last_process_percent_x100;
static uint32_t driver_written, driver_write_error, driver_read_error;
static unsigned write_calls, read_calls, apply_requests;

typedef enum {
    APP_INTERFACE_OWNER_OK, APP_INTERFACE_OWNER_PENDING, APP_INTERFACE_OWNER_NOT_READY,
    APP_INTERFACE_OWNER_FAILED
} AppInterfaceOwnerResult;
enum { APP_INTERFACE_BOARD_JOURNAL_CLOSED = 1, COORDINATOR_FAULT = 99 };
typedef struct {
    uint64_t generation, boot_incarnation_id, previous_journal_sequence;
    uint32_t previous_journal_crc32c;
    uint8_t open;
} AppInterfaceBoardBootMarker;
typedef struct {
    uint32_t phase;
    uint64_t boot_incarnation_id, durable_sequence;
} AppInterfaceBoardJournalView;
typedef struct {
    uint32_t fault_latched, first_fault, reset_required, persisted_obligations, cleanup_mask, live_acquired_mask;
} AppInterfaceBoardOrdinarySnapshot;
typedef struct {
    uint8_t initialized, boot_initialized, recovery_required, write_uncertain;
    uint8_t marker_previous_read, previous_journal_read, previous_journal_valid;
    uint64_t boot_incarnation_id, previous_journal_sequence;
    uint32_t previous_journal_crc32c;
    AppInterfaceBoardBootMarker previous_marker, current_marker;
    struct {
        AppInterfaceOwnerResult (*CheckBootFinalizeFence)(void *);
        void *fence_context;
    } config;
} AppInterfaceBoardPersistence;

typedef struct {
    AppInterfaceBoardCoordinatorPhase phase;
    uint32_t first_error;
    uint8_t promoted, output_held, handover_cancel_requested;
    uint8_t boot_ready, boot_open_confirmed, boot_fence_prepared;
    AppInterfaceBoardPersistence persistence;
    AppInterfaceBoardOrdinarySnapshot snapshot;
    struct { uint8_t entry_image[8]; } gate;
    struct { uint32_t phase, first_fault_code; uint8_t cleanup_required; } owner;
    struct {
        uint8_t held;
        struct { uint32_t first_error; uint8_t fault_latched; } maintenance;
    } output;
} BoardCoordinator;
static BoardCoordinator s_coordinator;
static uint32_t boot_relay_error, boot_inhibited;
static unsigned boot_allocations, boot_opens, boot_close_attempts;
static bool boot_lose_feedback_on_open, boot_close_uncertain;

#define RESET 0U
#define RCC_FLAG_IWDGRST 1U
#define RCC_FLAG_WWDGRST 2U
#define __HAL_RCC_GET_FLAG(flag) ((void)(flag), RESET)

static uint8_t Coordinator_IndependentInhibit(void) { return (uint8_t)boot_inhibited; }
uint32_t RelayOutput_CheckMeasurementStart(void) { return boot_relay_error; }
static AppInterfaceOwnerResult Coordinator_Fail(BoardCoordinator *context, uint32_t error)
{
    context->first_error = error;
    return APP_INTERFACE_OWNER_FAILED;
}
static AppInterfaceOwnerResult AppInterfaceBoardPersistence_ReadPreviousMarker(
    AppInterfaceBoardPersistence *p, AppInterfaceBoardBootMarker *out)
{
    if (p->boot_initialized != 0U) { return APP_INTERFACE_OWNER_NOT_READY; }
    p->marker_previous_read = 1U;
    *out = p->previous_marker;
    return APP_INTERFACE_OWNER_OK;
}
static AppInterfaceOwnerResult AppInterfaceBoardPersistence_ReadPreviousJournal(
    AppInterfaceBoardPersistence *p, uint8_t *raw, size_t capacity, size_t *length,
    AppInterfaceBoardJournalView *out, AppInterfaceBoardOrdinarySnapshot *snapshot)
{
    (void)raw; (void)capacity; (void)length; (void)snapshot;
    p->previous_journal_read = 1U;
    p->previous_journal_valid = 1U;
    out->phase = APP_INTERFACE_BOARD_JOURNAL_CLOSED;
    out->boot_incarnation_id = p->previous_marker.boot_incarnation_id;
    return APP_INTERFACE_OWNER_OK;
}
static AppInterfaceOwnerResult Persist_Allocate(AppInterfaceBoardPersistence *p, uint8_t local)
{
    CHECK(local == 0U && p->boot_initialized == 0U);
    ++boot_allocations;
    p->boot_initialized = 1U;
    p->boot_incarnation_id = p->previous_marker.boot_incarnation_id + 1U;
    return APP_INTERFACE_OWNER_OK;
}
static AppInterfaceOwnerResult Persist_WriteMarker(AppInterfaceBoardPersistence *p,
    const AppInterfaceBoardBootMarker *marker)
{
    if (marker->open != 0U) {
        ++boot_opens;
        if (boot_lose_feedback_on_open) { boot_relay_error = STATE_SWITCH; }
    } else {
        ++boot_close_attempts;
        if (boot_close_uncertain) {
            p->write_uncertain = 1U;
            return APP_INTERFACE_OWNER_FAILED;
        }
    }
    p->current_marker = *marker;
    return APP_INTERFACE_OWNER_OK;
}
typedef struct { uint32_t fault_max_mA_x100; } AoCurrentModeLimits;
static AoCurrentModeLimits AoOutput_GetModeLimits(uint32_t mode)
{ (void)mode; return (AoCurrentModeLimits){2200U}; }
static void AoOutput_QueueDriverError(uint32_t error) { CHECK(error != NO_ERROR); }
static void AoOutput_HandleConfigTransition(const AoOutputConfig *config) { (void)config; }
static uint32_t AoOutput_StopCommunicationProtection(const AoOutputConfig *config, uint32_t now)
{ (void)config; (void)now; return NO_ERROR; }
static void AoOutput_EnterDisabledState(uint32_t now, uint32_t target, uint32_t generation)
{
    ao_output_runtime = (AoOutputRuntime){.source = AO_OUTPUT_SOURCE_DISABLED,
        .target_mA_x1000 = target, .last_update_tick = now, .applied_generation = generation};
}
static uint32_t AoOutput_EnsureDriverReady(uint32_t now, uint8_t allow, uint32_t current)
{ (void)now; (void)allow; (void)current; return NO_ERROR; }
static uint8_t AoOutput_IsOvertemperatureError(uint32_t error) { (void)error; return 0U; }
static uint8_t AoOutput_IsDiagnosticRecoveryAllowed(uint32_t error) { (void)error; return 0U; }
static uint8_t AoOutput_ShouldRecover(uint32_t now) { (void)now; return 0U; }
static uint32_t AD5421_InitProtectedCurrentX1000(uint32_t current) { (void)current; return NO_ERROR; }
static uint32_t AoOutput_PollDiagnosticsThrottled(uint32_t now) { (void)now; return NO_ERROR; }
static uint32_t AD5421_PollDiagnostics(void) { return NO_ERROR; }
static uint32_t AD5421_GetFaultFlags(void) { return (driver_read_error != 0U) ? 4U : 0U; }
static uint16_t AD5421_GetFaultRegister(void) { return 0U; }
static uint32_t AD5421_SetCurrentX1000(uint32_t current)
{
    ++write_calls;
    if (driver_write_error == NO_ERROR) { driver_written = current; }
    return driver_write_error;
}
static uint32_t AD5421_VerifyDacCurrentX1000(uint32_t current)
{ ++read_calls; CHECK(current == driver_written); return driver_read_error; }
static void AoOutput_QueueSourceTransition(uint32_t previous, const AoOutputRuntime *runtime,
    const AoOutputConfig *config, uint32_t base)
{ (void)previous; (void)runtime; (void)config; (void)base; }
void AoOutput_RequestTimerRefreshFromTim4Isr(void) { ++apply_requests; }
'''

CALIBRATION_PORTS = r"""
static bool calibration_mutation_active;
static bool calibration_switch_requested, calibration_bottom_valid;
static uint32_t calibration_argument, calibration_motion_result, calibration_error;
static int32_t calibration_bottom_length;
static unsigned calibration_probes, calibration_searches, calibration_follows;
static unsigned calibration_clears, calibration_saves, calibration_syncs, calibration_releases;

SafetyOutputAccessLease DeviceParams_BeginMutation(void)
{
    CHECK(!calibration_mutation_active);
    calibration_mutation_active = true;
    return (SafetyOutputAccessLease){SAFETY_OUTPUT_ACCESS_GRANTED,
                                   SAFETY_OUTPUT_ACCESS_PARAM_WRITE, 1U};
}

bool DeviceParams_IsMutationActive(SafetyOutputAccessLease mutation)
{
    return calibration_mutation_active && mutation.result == SAFETY_OUTPUT_ACCESS_GRANTED &&
           mutation.resource == SAFETY_OUTPUT_ACCESS_PARAM_WRITE && mutation.ticket == 1U;
}

SafetyOutputAccessResult DeviceParams_EndMutation(SafetyOutputAccessLease mutation)
{
    CHECK(DeviceParams_IsMutationActive(mutation));
    calibration_mutation_active = false;
    ++calibration_releases;
    return SAFETY_OUTPUT_ACCESS_RELEASED;
}

uint32_t DeviceCommandArguments_Get(DeviceCommandArgumentField field)
{
    CHECK(field == DEVICE_COMMAND_ARG_CALIBRATE_OIL_LEVEL ||
          field == DEVICE_COMMAND_ARG_CALIBRATE_WATER_LEVEL ||
          field == DEVICE_COMMAND_ARG_CALIBRATE_TANK_HEIGHT);
    return calibration_argument;
}

uint32_t DeviceCommandArguments_ClearIfUnchanged(DeviceCommandArgumentField field,
                                                SafetyOutputAccessLease mutation)
{
    (void)DeviceCommandArguments_Get(field);
    CHECK(DeviceParams_IsMutationActive(mutation));
    ++calibration_clears;
    return NO_ERROR;
}

uint32_t DeviceParams_SaveInMutation(SafetyOutputAccessLease mutation)
{
    CHECK(DeviceParams_IsMutationActive(mutation));
    ++calibration_saves;
    return NO_ERROR;
}

bool HasEffectiveCommandSwitchRequest(void) { return calibration_switch_requested; }

static uint32_t SearchBottomInternal(bool allow_encoder_correction)
{
    CHECK(!allow_encoder_correction && !calibration_mutation_active);
    ++calibration_probes;
    g_measurement.height_measurement.bottom_reference_valid = calibration_bottom_valid ? 1U : 0U;
    return calibration_motion_result;
}

static int32_t TankHeight_GetBottomCableLength01mm(void) { return calibration_bottom_length; }
static uint32_t SearchAndFollowOilLevel(void)
{
    CHECK(!calibration_mutation_active && g_measurement.device_status.device_state == STATE_FINDOIL);
    ++calibration_searches;
    return NO_ERROR;
}

static uint32_t FollowOilLevel(void) { ++calibration_follows; return NO_ERROR; }
static void MotorCtrl_RefreshPositionFromActiveSource(void)
{
    g_measurement.debug_data.sensor_position =
        DeviceParams_PositionFromCableLength01mm(g_measurement.debug_data.cable_length);
}

static int32_t encoder_cable;
static unsigned encoder_writes;
static int32_t encoder_get_cable_length_01mm(void) { return encoder_cable; }
static uint32_t encoder_set_cable_length_01mm(int32_t length)
{
    encoder_cable = length;
    ++encoder_writes;
    return NO_ERROR;
}
static void OilLevel_SyncCurrentPositionToResult(const char *reason)
{ CHECK(reason != NULL); ++calibration_syncs; }
static void WaterLevel_SyncFromCable(void) { ++calibration_syncs; }

typedef struct {
    uint32_t air_frequency, oil_frequency, target_frequency;
} OilLevelRefreshCandidate;
static unsigned oil_sample_count, oil_sample_invalid;
static int32_t last_oil_sample;
static bool OilLevelReferenceRefresh_IsHolding(void) { return false; }
uint32_t AoOutput_Update(void) { return NO_ERROR; }
void AoOutput_InvalidateProcessSample(AoProcessSource source)
{ CHECK(source == AO_PROCESS_SOURCE_TANK_LEVEL); ++oil_sample_invalid; }
void AoOutput_PublishProcessSample(AoProcessSource source, int32_t sample, uint8_t valid)
{
    CHECK(source == AO_PROCESS_SOURCE_TANK_LEVEL && valid == 1U);
    last_oil_sample = sample;
    ++oil_sample_count;
}
static const char *GetShortFilename(const char *file) { return file; }
static uint32_t FaultManager_HandleReturnError(uint32_t code, const char *file,
                                               uint32_t line, const char *func)
{ (void)file; (void)line; (void)func; return code; }

static void FaultManager_SetErrorState(uint32_t code, const char *file, uint32_t line, const char *func)
{ (void)file; (void)line; (void)func; calibration_error = code; }

#define SET_ERROR(value) do { \
    const uint32_t code = (value); \
    if (code != NO_ERROR && code != STATE_SWITCH) { \
        FaultManager_SetErrorState(code, __FILE__, __LINE__, __func__); return; \
    } \
} while (0)
"""


TESTS = r'''
/* 同一通道依次检查启用、加载、非法枚举及整路约束。 */
static void check_config_writes(void)
{
    DeviceParameters params = {0};
    uint32_t invalid;
    for (uint32_t ch = 0U; ch < RELAY_ALARM_CHANNEL_COUNT; ++ch) {
        RelayAlarmConfig *cfg = &params.relayAlarm[ch];
        const uint16_t start = (uint16_t)HOLDREGISTER_DEVICEPARAM_RELAY_OPERATING_MODE(ch);
        for (uint32_t mode = 0U; mode <= 2U; ++mode) {
            cfg->operating_mode = mode;
            cfg->alarm_source = mode == RELAY_ALARM_OPERATING_OUTPUT_SIL ?
                RELAY_ALARM_SOURCE_SAFE_INTERFACE : RELAY_ALARM_SOURCE_TANK_LEVEL;
            CHECK(RelayAlarmConfig_WriteCandidateIsValid(&params, start, REG_STRIDE));
            CHECK(RelayAlarmConfig_Normalize(&params, &invalid) == 0U);
            CHECK(invalid == 0U && cfg->operating_mode == mode);
        }
        cfg->HH_alarm_value = 0x7FC00000U;
        cfg->digital_source = RELAY_ALARM_DIGITAL_HH;
        CHECK(!RelayAlarmConfig_WriteCandidateIsValid(&params, start, REG_STRIDE));
        CHECK(RelayAlarmConfig_Normalize(&params, &invalid) == (1U << ch));
        CHECK(invalid == (1U << ch) && cfg->operating_mode == RELAY_ALARM_OPERATING_INVALID);
        CHECK(!RelayAlarmConfig_WriteCandidateIsValid(&params, start, REG_STRIDE));
        CHECK(RelayAlarmConfig_Normalize(&params, &invalid) == 0U);
        CHECK(invalid == (1U << ch) && cfg->operating_mode == RELAY_ALARM_OPERATING_INVALID);
        cfg->operating_mode = RELAY_ALARM_OPERATING_DISABLED;
    }
}

static uint32_t raw_float(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

static void check_grouped_writes(void)
{
    DeviceParameters current = {.tankHeight = 11000U, .blindZone = 1000U};
    DeviceParameters candidate = current;
    const uint16_t mode = (uint16_t)HOLDREGISTER_DEVICEPARAM_RELAY_OPERATING_MODE(0U);
    const uint16_t count = HOLDREGISTER_RELAY_ALARM_CHANNEL_REG_COUNT;
    const uint16_t h = (uint16_t)HOLDREGISTER_DEVICEPARAM_RELAY_H_ALARM_VALUE(0U);
    RelayAlarmConfig *cfg = &candidate.relayAlarm[0];

    current.relayAlarm[0].operating_mode = RELAY_ALARM_OPERATING_OUTPUT_PASSIVE;
    current.relayAlarm[0].alarm_source = RELAY_ALARM_SOURCE_SAFE_INTERFACE;
    *cfg = (RelayAlarmConfig){
        .operating_mode = RELAY_ALARM_OPERATING_OUTPUT_SIL,
        .alarm_source = RELAY_ALARM_SOURCE_SAFE_INTERFACE,
        .contact_type = RELAY_ALARM_CONTACT_NORMALLY_CLOSED,
        .alarm_mode = RELAY_ALARM_MODE_ON,
        .error_value = RELAY_ALARM_ERROR_ALL_ALARMS,
        .digital_source = RELAY_ALARM_DIGITAL_H,
        .HH_alarm_value = raw_float(1200.0f),
        .H_alarm_value = raw_float(1000.0f),
        .L_alarm_value = raw_float(100.0f),
        .LL_alarm_value = raw_float(90.0f),
        .alarm_hysteresis = raw_float(899.9f),
    };
    CHECK(RelayAlarmConfig_WriteCandidateIsValid(&candidate, mode, count));
    CHECK(RelayAlarmConfig_WriteTransitionIsValid(&current, &candidate, mode, count, true));
    CHECK(!RelayAlarmConfig_WriteTransitionIsValid(&current, &candidate, mode, REG_STRIDE, true));
    CHECK(!RelayAlarmConfig_WriteTransitionIsValid(&current, &candidate, mode, count - REG_STRIDE, true));
    CHECK(!RelayAlarmConfig_WriteTransitionIsValid(&current, &candidate, mode, count, false));
    current.relayAlarm[0] = *cfg;
    CHECK(RelayAlarmConfig_WriteTransitionIsValid(&current, &candidate, h, REG_STRIDE, true));
    cfg->H_alarm_value = raw_float(1000.1f);
    CHECK(!RelayAlarmConfig_WriteTransitionIsValid(&current, &candidate, h, REG_STRIDE, true));
    cfg->H_alarm_value = raw_float(1000.0f);
    cfg->alarm_hysteresis = raw_float(900.0f);
    CHECK(!RelayAlarmConfig_WriteTransitionIsValid(&current, &candidate, mode, count, true));
    cfg->alarm_hysteresis = raw_float(899.9f);
    cfg->digital_source = RELAY_ALARM_DIGITAL_HH;
    CHECK(!RelayAlarmConfig_WriteTransitionIsValid(&current, &candidate, mode, count, true));
    cfg->digital_source = RELAY_ALARM_DIGITAL_L;
    CHECK(RelayAlarmConfig_WriteTransitionIsValid(&current, &candidate, mode, count, true));
    cfg->alarm_hysteresis = raw_float(900.0f);
    CHECK(!RelayAlarmConfig_WriteTransitionIsValid(&current, &candidate, mode, count, true));
    cfg->L_alarm_value = raw_float(99.9f);
    cfg->alarm_hysteresis = raw_float(100.0f);
    CHECK(!RelayAlarmConfig_WriteTransitionIsValid(&current, &candidate, mode, count, true));
    *cfg = current.relayAlarm[0];
    cfg->contact_type = RELAY_ALARM_CONTACT_NORMALLY_OPEN;
    CHECK(!RelayAlarmConfig_WriteTransitionIsValid(&current, &candidate, mode, count, true));
    *cfg = current.relayAlarm[0];
    cfg->operating_mode = RELAY_ALARM_OPERATING_DISABLED;
    CHECK(RelayAlarmConfig_WriteTransitionIsValid(&current, &candidate, mode, REG_STRIDE, false));
    cfg->operating_mode = RELAY_ALARM_OPERATING_OUTPUT_PASSIVE;
    cfg->alarm_source = RELAY_ALARM_SOURCE_DISPLACER_POS;
    CHECK(!RelayAlarmConfig_WriteTransitionIsValid(&current, &candidate, mode, REG_STRIDE, true));
    CHECK(RelayAlarmConfig_WriteTransitionIsValid(&current, &candidate, mode, count, true));
}

/* 普通通道仍使用普通值，SIL通道忽略普通值、维护抑制和直接置位。 */
static void check_ordinary_output(void)
{
    const RelayOutputMeasurementSnapshot measurement = {20.0f};
    uint8_t logical = 0U;
    g_deviceParams.relayAlarm[0].operating_mode = RELAY_ALARM_OPERATING_OUTPUT_PASSIVE;
    g_deviceParams.relayAlarm[0].alarm_source = RELAY_ALARM_SOURCE_TANK_LEVEL;
    CHECK(RelayOutput_UpdateChannel(0U, &measurement, 0U, &logical) == 1U);
    CHECK(logical == 1U && ordinary_reads == 1U && clear_requests == 1U);

    g_deviceParams.relayAlarm[1] = g_deviceParams.relayAlarm[0];
    g_deviceParams.relayAlarm[1].operating_mode = RELAY_ALARM_OPERATING_OUTPUT_SIL;
    logical = 0U;
    CHECK(RelayOutput_UpdateChannel(1U, &measurement, 1U, &logical) == 0U);
    CHECK(logical == 1U && runtime.any_error == RELAY_ALARM_STATE_ACTIVE);
    CHECK(ordinary_reads == 1U && clear_requests == 1U);
    RelayOutput_WriteMask(3U);
    CHECK(gpio_mask == 1U && relay_output_state_mask == 1U);

    relay_feedback_fault_mask = 2U;
    CHECK(RelayOutput_FaultAlarmMask() == 1U);
    RelayOutput_WriteMask(3U);
    CHECK(gpio_mask == 1U && relay_output_state_mask == 1U);

    g_deviceParams.relayAlarm[2].alarm_source = RELAY_ALARM_SOURCE_SAFE_INTERFACE;
    g_deviceParams.relayAlarm[2].operating_mode = RELAY_ALARM_OPERATING_DISABLED;
    CHECK(RelayOutput_UpdateChannel(2U, &measurement, 0U, &logical) == 0U);
    CHECK(logical == 0U && runtime.any_error == RELAY_ALARM_STATE_INACTIVE && ordinary_reads == 1U);
    relay_feedback_fault_mask = 0U;
    RelayOutput_WriteMask(7U);
    CHECK(gpio_mask == 1U);
}

/* 已封印的输入用真构造入口，覆盖每个通道的三种工作模式组合。 */
static SafetyOutputConfigCandidateResult build_output_config(SafetyConfigSourceSnapshot *source,
    SafetyOutputConfigCandidate *outputs)
{
    const SafetyConfigSourceIntegrityPayload integrity = {
        .oil_level_frequency_hz = source->oil_level_frequency_hz,
        .oil_level_hysteresis_threshold_hz_x10 = source->oil_level_hysteresis_threshold_hz_x10,
        .max_motor_speed_m_min_x100 = source->max_motor_speed_m_min_x100,
        .tank_height_01mm = source->tank_height_01mm,
        .blind_zone_01mm = source->blind_zone_01mm,
        .requested_generation = source->commit.requested_generation,
        .completed_generation = source->commit.completed_generation,
        .persisted_crc = source->commit.persisted_crc,
        .redundancy_ok = source->commit.redundancy_ok,
        .output = source->output,
    };
    SafetyConfigSnapshot measurement;
    source->source_integrity_crc32c = SafetyConfigSourceIntegrity_Calculate(&integrity);
    source->source_integrity_crc32c_inverse = ~source->source_integrity_crc32c;
    CHECK(SafetyConfigSnapshot_Build(source, &measurement) == SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    const SafetyOutputConfigCandidateResult result = SafetyOutputConfigCandidate_Build(source, &measurement, outputs);
    if (result.code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK) {
        CHECK(SafetyOutputConfigCandidate_IsValidForMeasurement(outputs, &measurement));
    }
    return result;
}

static void check_start_range(void)
{
    SafetyConfigSourceSnapshot source = {
        .oil_level_frequency_hz = 500U,
        .oil_level_hysteresis_threshold_hz_x10 = 10U,
        .max_motor_speed_m_min_x100 = 100U,
        .tank_height_01mm = 11000U,
        .blind_zone_01mm = 1000U,
        .commit = {.requested_generation = 1U, .completed_generation = 1U,
                   .persisted_crc = 123U, .last_save_ok = 1U, .redundancy_ok = 1U},
    };
    SafetyOutputConfigCandidate outputs;
    SafetyRelayConfigSourceValues *relay = &source.output.relay[2];
    *relay = (SafetyRelayConfigSourceValues){
        .operating_mode = RELAY_ALARM_OPERATING_OUTPUT_SIL,
        .digital_source = RELAY_ALARM_DIGITAL_H,
        .contact_type = RELAY_ALARM_CONTACT_NORMALLY_CLOSED,
        .alarm_mode = RELAY_ALARM_MODE_ON,
        .error_value = RELAY_ALARM_ERROR_ALL_ALARMS,
        .alarm_source = RELAY_ALARM_SOURCE_SAFE_INTERFACE,
        .HH_alarm_value = raw_float(1200.0f), .H_alarm_value = raw_float(1000.0f),
        .L_alarm_value = raw_float(100.0f), .LL_alarm_value = raw_float(90.0f),
        .alarm_hysteresis = raw_float(899.9f),
    };
    CHECK(build_output_config(&source, &outputs).code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
    source.tank_height_01mm = 10999U;
    SafetyOutputConfigCandidateResult result = build_output_config(&source, &outputs);
    CHECK(result.code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_VALUE_INVALID &&
          result.relay_channel == 3U && result.field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_H);
    source.tank_height_01mm = 11000U;
    source.blind_zone_01mm = 1001U;
    CHECK(build_output_config(&source, &outputs).field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_H);
    source.blind_zone_01mm = 1000U;
    relay->digital_source = RELAY_ALARM_DIGITAL_L;
    CHECK(build_output_config(&source, &outputs).code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
    relay->alarm_hysteresis = raw_float(900.0f);
    CHECK(build_output_config(&source, &outputs).field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_L);
    relay->operating_mode = RELAY_ALARM_OPERATING_DISABLED;
    CHECK(build_output_config(&source, &outputs).code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
}

/* 只写工作模式停用，重载后 FC03 寄存器镜像仍保留原始草稿。 */
static void check_disabled_safety_draft(const DeviceParameters *enabled)
{
    DeviceParameters disabled = *enabled;
    const uint16_t base = HOLDREGISTER_DEVICEPARAM_RELAY_OPERATING_MODE(0U);
    const uint16_t count = HOLDREGISTER_RELAY_ALARM_CHANNEL_REG_COUNT;
    uint16_t before[HOLDREGISTER_AMOUNT] = {0}, after[HOLDREGISTER_AMOUNT] = {0};
    uint32_t invalid;
    write_relay_alarm_config_to_regs(before, 0U, &enabled->relayAlarm[0]);
    disabled.relayAlarm[0].operating_mode = RELAY_ALARM_OPERATING_DISABLED;
    CHECK(RelayAlarmConfig_WriteCandidateIsValid(&disabled, base, REG_STRIDE));
    CHECK(RelayAlarmConfig_WriteTransitionIsValid(enabled, &disabled, base, REG_STRIDE, true));
    CHECK(RelayAlarmConfig_Normalize(&disabled, &invalid) == 0U && invalid == 0U);
    write_relay_alarm_config_to_regs(after, 0U, &disabled.relayAlarm[0]);
    CHECK(after[base] == 0U && after[base + 1U] == RELAY_ALARM_OPERATING_DISABLED);
    CHECK(memcmp(before + base + REG_STRIDE, after + base + REG_STRIDE,
                 (count - REG_STRIDE) * sizeof(*after)) == 0);
    DeviceParameters resume = disabled;
    resume.relayAlarm[0].operating_mode = RELAY_ALARM_OPERATING_OUTPUT_SIL;
    CHECK(RelayAlarmConfig_WriteCandidateIsValid(&resume, base, count));
    CHECK(RelayAlarmConfig_WriteTransitionIsValid(&disabled, &resume, base, count, true));
    CHECK(memcmp(&resume.relayAlarm[0], &enabled->relayAlarm[0], sizeof(RelayAlarmConfig)) == 0);
}

/* 从整组写入、参数加载、快照冻结到实际报警计算，核对七种组合。 */
static void check_selected_relay_levels(void)
{
    const uint16_t base = HOLDREGISTER_DEVICEPARAM_RELAY_OPERATING_MODE(0U);
    const uint16_t count = HOLDREGISTER_RELAY_ALARM_CHANNEL_REG_COUNT;
    const DeviceParameters current = {.tankHeight = 80000U, .blindZone = 3000U};
    DeviceParameters params = current;
    RelayAlarmConfig *cfg = &params.relayAlarm[0];
    SafetyConfigSourceSnapshot source = {
        .tank_height_01mm = current.tankHeight, .blind_zone_01mm = current.blindZone,
        .oil_level_frequency_hz = 500U, .oil_level_hysteresis_threshold_hz_x10 = 10U,
        .max_motor_speed_m_min_x100 = 100U,
        .commit = {.requested_generation = 1U, .completed_generation = 1U,
                   .persisted_crc = 123U, .last_save_ok = 1U, .redundancy_ok = 1U},
    };
    const uint32_t selected[] = {0U, 2U, 1U, 3U, 4U, 8U, 12U, 15U};
    SafetyOutputConfigCandidate outputs;
    uint32_t invalid;
    *cfg = (RelayAlarmConfig){
        .operating_mode = RELAY_ALARM_OPERATING_OUTPUT_SIL,
        .alarm_source = RELAY_ALARM_SOURCE_SAFE_INTERFACE,
        .contact_type = RELAY_ALARM_CONTACT_NORMALLY_CLOSED,
        .alarm_mode = RELAY_ALARM_MODE_ON, .error_value = RELAY_ALARM_ERROR_ALL_ALARMS,
        .alarm_hysteresis = raw_float(50.0f),
    };
    for (unsigned combination = 1U; combination <= RELAY_ALARM_DIGITAL_ANY; ++combination) {
        const uint32_t mask = selected[combination];
        cfg->digital_source = combination;
        cfg->HH_alarm_value = (mask & 1U) ? raw_float(7000.0f) : 0U;
        cfg->H_alarm_value = (mask & 2U) ? raw_float(6500.0f) : raw_float(NAN);
        cfg->L_alarm_value = (mask & 4U) ? raw_float(2000.0f) : raw_float(INFINITY);
        cfg->LL_alarm_value = (mask & 8U) ? raw_float(1000.0f) : raw_float(1e30f);
        const RelayAlarmConfig original = *cfg;
        CHECK(RelayAlarmConfig_WriteCandidateIsValid(&params, base, count));
        CHECK(RelayAlarmConfig_WriteTransitionIsValid(&current, &params, base, count, true));
        CHECK(RelayAlarmConfig_Normalize(&params, &invalid) == 0U && invalid == 0U);
        CHECK(memcmp(cfg, &original, sizeof(original)) == 0);
        device_params_capture_output_source_values(&params, &source.output);
        CHECK(build_output_config(&source, &outputs).code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
        CHECK(outputs.relay[0].hh_threshold_01mm == ((mask & 1U) ? 70000 : 0));
        CHECK(outputs.relay[0].h_threshold_01mm  == ((mask & 2U) ? 65000 : 0));
        CHECK(outputs.relay[0].l_threshold_01mm  == ((mask & 4U) ? 20000 : 0));
        CHECK(outputs.relay[0].ll_threshold_01mm == ((mask & 8U) ? 10000 : 0));

        /* 7000 mm 触发两种高报，1000 mm 触发两种低报，4000 mm 解除全部。 */
        const int32_t positions[] = {70000, 10000, 40000};
        const uint32_t active[] = {mask & 3U, mask & 12U, 0U};
        SafetyRelayOutputValue value = {0};
        for (size_t step = 0U; step < 3U; ++step) {
            CHECK(SafetyRelayOutput_Evaluate(&outputs.relay[0], positions[step], value.active_mask, &value)
                  == SAFETY_RELAY_OUTPUT_RESULT_OK);
            CHECK(value.active_mask == active[step]);
            CHECK(value.target == (active[step] ? SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM :
                                                   SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM));
        }
        if (combination == RELAY_ALARM_DIGITAL_H) {
            check_disabled_safety_draft(&params);
            CHECK(SafetyRelayOutput_Evaluate(&outputs.relay[0], 65000, 0U, &value) == SAFETY_RELAY_OUTPUT_RESULT_OK);
            CHECK(value.active_mask == SAFETY_RELAY_OUTPUT_H_MASK);
            CHECK(SafetyRelayOutput_Evaluate(&outputs.relay[0], 64500, value.active_mask, &value) == SAFETY_RELAY_OUTPUT_RESULT_OK);
            CHECK(value.active_mask == SAFETY_RELAY_OUTPUT_H_MASK);
            CHECK(SafetyRelayOutput_Evaluate(&outputs.relay[0], 64499, value.active_mask, &value) == SAFETY_RELAY_OUTPUT_RESULT_OK);
            CHECK(value.active_mask == 0U);
        }
    }
    cfg->digital_source = RELAY_ALARM_DIGITAL_H_OR_HH;
    const uint32_t invalid_hh[] = {raw_float(NAN), raw_float(INFINITY), raw_float(1e30f),
        raw_float(6499.99f), raw_float(7900.1f)};
    for (size_t i = 0U; i < sizeof(invalid_hh) / sizeof(invalid_hh[0]); ++i) {
        cfg->HH_alarm_value = invalid_hh[i];
        CHECK(!RelayAlarmConfig_WriteTransitionIsValid(&current, &params, base, count, true));
        device_params_capture_output_source_values(&params, &source.output);
        CHECK(build_output_config(&source, &outputs).code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_VALUE_INVALID);
    }
    cfg->operating_mode = RELAY_ALARM_OPERATING_OUTPUT_PASSIVE;
    cfg->alarm_source = RELAY_ALARM_SOURCE_TANK_LEVEL;
    cfg->digital_source = RELAY_ALARM_DIGITAL_H;
    cfg->HH_alarm_value = 0U;
    CHECK(!RelayAlarmConfig_WriteCandidateIsValid(&params, base, count));
    puts("RELAY_SELECTED_LEVELS=PASS (7 combinations, grouped writes, reload, freeze, trip/release, active masks)");
}

static void check_participation(void)
{
    SafetyConfigSourceSnapshot source = {
        .oil_level_frequency_hz = 500U,
        .oil_level_hysteresis_threshold_hz_x10 = 10U,
        .max_motor_speed_m_min_x100 = 100U,
        .tank_height_01mm = 100000U,
        .commit = {.requested_generation = 1U, .completed_generation = 1U,
                   .persisted_crc = 123U, .last_save_ok = 1U, .redundancy_ok = 1U},
    };
    const SafetyRelayConfigSourceValues relay = {
        .digital_source = RELAY_ALARM_DIGITAL_H,
        .contact_type = RELAY_ALARM_CONTACT_NORMALLY_CLOSED,
        .alarm_mode = RELAY_ALARM_MODE_ON,
        .error_value = RELAY_ALARM_ERROR_ALL_ALARMS,
        .alarm_source = RELAY_ALARM_SOURCE_SAFE_INTERFACE,
        .HH_alarm_value = 0x42B40000U, .H_alarm_value = 0x42A00000U,
        .L_alarm_value = 0x41A00000U, .LL_alarm_value = 0x41200000U,
    };
    SafetyOutputConfigCandidate outputs;
    for (uint32_t pattern = 0U; pattern < 81U; ++pattern) {
        uint32_t remaining = pattern, first_ordinary = 0U, expected_mask = 0U;
        for (uint32_t ch = 0U; ch < RELAY_ALARM_CHANNEL_COUNT; ++ch) {
            uint32_t mode = remaining % 3U;
            remaining /= 3U;
            source.output.relay[ch] = relay;
            source.output.relay[ch].operating_mode = mode;
            if (mode == RELAY_ALARM_OPERATING_OUTPUT_PASSIVE && first_ordinary == 0U) {
                first_ordinary = ch + 1U;
            }
            if (mode == RELAY_ALARM_OPERATING_OUTPUT_SIL) {
                expected_mask |= 1U << ch;
            }
        }
        const SafetyOutputConfigCandidateResult result = build_output_config(&source, &outputs);
        if (first_ordinary != 0U) {
            CHECK(result.code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_RELAY_INCOMPATIBLE);
            CHECK(result.field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_WORK_MODE);
            CHECK(result.relay_channel == first_ordinary);
            continue;
        }
        CHECK(result.code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
        SafetyOutputTargetsInput input = {.mode = SAFETY_OUTPUT_TARGETS_MODE_UNREADY,
            .ao_participation = outputs.ao_participation, .value_01mm = 500};
        memcpy(input.relay, outputs.relay, sizeof(input.relay));
        SafetyOutputTargets targets;
        CHECK(SafetyOutputTargets_Build(&input, &targets).code == SAFETY_OUTPUT_TARGETS_RESULT_OK);
        CHECK(SafetyOutputTargets_RelayMask(&targets) == expected_mask);
        CHECK(SafetyOutputTargets_CheckRelayFeedback(&targets, expected_mask, 0U, expected_mask).code ==
            SAFETY_OUTPUT_RELAY_FEEDBACK_MATCH);
        if (expected_mask != 0U) {
            CHECK(SafetyOutputTargets_CheckRelayFeedback(&targets, 0U, 0U, 0U).code ==
                SAFETY_OUTPUT_RELAY_FEEDBACK_UNAVAILABLE);
            CHECK(SafetyOutputTargets_CheckRelayFeedback(&targets, 0U, expected_mask, expected_mask).code ==
                SAFETY_OUTPUT_RELAY_FEEDBACK_MISMATCH);
        }
        input.mode = SAFETY_OUTPUT_TARGETS_MODE_PROCESS;
        CHECK(SafetyOutputTargets_Build(&input, &targets).code == SAFETY_OUTPUT_TARGETS_RESULT_OK);
        CHECK(SafetyOutputTargets_RelayMask(&targets) == expected_mask);
        CHECK(SafetyOutputTargets_CheckRelayFeedback(&targets, 0U, expected_mask, expected_mask).code ==
            SAFETY_OUTPUT_RELAY_FEEDBACK_MATCH);
        input.mode = SAFETY_OUTPUT_TARGETS_MODE_FAULT;
        CHECK(SafetyOutputTargets_Build(&input, &targets).code == SAFETY_OUTPUT_TARGETS_RESULT_OK);
        CHECK(SafetyOutputTargets_CheckRelayFeedback(&targets, expected_mask, 0U, expected_mask).code ==
            SAFETY_OUTPUT_RELAY_FEEDBACK_MATCH);
    }
    source.output.relay[0].operating_mode = RELAY_ALARM_OPERATING_OUTPUT_SIL;
    source.output.relay[0].alarm_source = RELAY_ALARM_SOURCE_TANK_LEVEL;
    CHECK(build_output_config(&source, &outputs).field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_SOURCE);
    source.output.relay[0].operating_mode = RELAY_ALARM_OPERATING_INVALID;
    CHECK(build_output_config(&source, &outputs).field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_WORK_MODE);
    for (uint32_t ch = 0U; ch < RELAY_ALARM_CHANNEL_COUNT; ++ch) {
        source.output.relay[ch].operating_mode = RELAY_ALARM_OPERATING_DISABLED;
    }
    source.output.ao = (SafetyAoConfigSourceValues){
        .work_mode = AO_WORK_MODE_SAFETY_OUTPUT, .current_mode = AO_CURRENT_MODE_NORMAL,
        .output_source = AO_PROCESS_SOURCE_SAFE_INTERFACE, .range_100_01mm = 100000,
        .power_on_current_mA_x100 = 2200U, .fault_current_mA_x100 = 2200U,
    };
    CHECK(build_output_config(&source, &outputs).code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
    CHECK(outputs.ao_participation == SAFETY_AO_PARTICIPATION_ENABLED);
    for (uint32_t ao_mode = AO_WORK_MODE_CURRENT_OUTPUT; ao_mode <= AO_WORK_MODE_HART_SLAVE_OUTPUT; ++ao_mode) {
        source.output.ao.work_mode = ao_mode;
        CHECK(build_output_config(&source, &outputs).field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_WORK_MODE);
    }
    source.output.ao.work_mode = AO_WORK_MODE_SAFETY_OUTPUT;
    source.output.ao.current_mode = AO_CURRENT_MODE_FIXED;
    CHECK(build_output_config(&source, &outputs).field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_CURRENT_MODE);
    source.output.ao.current_mode = AO_CURRENT_MODE_NORMAL;
    source.output.ao.output_source = AO_PROCESS_SOURCE_TANK_LEVEL;
    CHECK(build_output_config(&source, &outputs).field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_SOURCE);
    source.output.ao.output_source = AO_PROCESS_SOURCE_SAFE_INTERFACE;
    source.output.ao.power_on_current_mA_x100 = 400U;
    CHECK(build_output_config(&source, &outputs).field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_INITIAL_CURRENT);
    source.output.ao.power_on_current_mA_x100 = 2200U;
    source.output.ao.range_100_01mm = 100001;
    CHECK(build_output_config(&source, &outputs).field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_RANGE);
    source.output.ao.work_mode = AO_WORK_MODE_DISABLED;
    CHECK(build_output_config(&source, &outputs).code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
    CHECK(outputs.ao_participation == SAFETY_AO_PARTICIPATION_DISABLED);
    puts("participation: all 81 work-mode combinations; 16 allowed masks including zero");
}

/* 同一安全值算法负责合规定值和未就绪报警。 */
static void check_ao_writes(void)
{
    DeviceParameters previous = {.protocolVersion = DEVICE_PROTOCOL_VERSION, .tankHeight = 80000U};
    ao_load_default_config(&previous, &previous.ao_output);
    previous.ao_output.work_mode = AO_WORK_MODE_CURRENT_OUTPUT;
    DeviceParameters next = previous;
    const uint16_t base = HOLDREGISTER_DEVICEPARAM_AO_WORK_MODE;
    const uint16_t complete = HOLDREGISTER_AO_SIMULATION_ENABLE - base;
    const uint16_t range_start = HOLDREGISTER_DEVICEPARAM_AO_RANGE_0_01MM;
    const uint16_t source_start = HOLDREGISTER_DEVICEPARAM_AO_OUTPUT_SOURCE;
    CHECK(LtdModbus_HoldingWriteRangeIsValid(base, complete + REG_STRIDE));
    next.ao_output.work_mode = AO_WORK_MODE_SAFETY_OUTPUT;
    next.ao_output.current_mode = AO_CURRENT_MODE_NORMAL;
    next.ao_output.output_source = AO_PROCESS_SOURCE_SAFE_INTERFACE;
    next.ao_output.fault_current_mA_x100 = AO_SAFETY_ALARM_CURRENT_MA_X100;
    next.ao_output.power_on_current_mA_x100 = AO_SAFETY_ALARM_CURRENT_MA_X100;
    next.ao_output.range_0_01mm = 10000;
    next.ao_output.range_100_01mm = 55000;
    CHECK(prepare_ao_params_for_write(&previous, &next, base, REG_STRIDE) != 0);
    CHECK(prepare_ao_params_for_write(&previous, &next, base, complete) == 0);
    CHECK(next.ao_output.range_0_01mm == 10000 && next.ao_output.range_100_01mm == 55000);
    DeviceParameters safety = next;
    next.ao_output.current_correction_mA_x1000 = 200;
    CHECK(prepare_ao_params_for_write(&previous, &next, base, complete) != 0);
    next = safety;
    next.ao_output.damping_x10_s = 20U;
    CHECK(prepare_ao_params_for_write(&previous, &next, base, complete) != 0);
    next.protocolVersion = 44U;
    CHECK(normalize_ao_params_runtime(&next) == 0);
    CHECK(next.ao_output.work_mode == AO_WORK_MODE_SAFETY_OUTPUT && next.ao_output.damping_x10_s == 20U);
    next = safety;
    next.ao_output.current_mode = AO_CURRENT_MODE_FIXED;
    CHECK(prepare_ao_params_for_write(&previous, &next, base, complete) != 0);
    next = safety;
    next.ao_output.range_0_01mm = 20000;
    CHECK(prepare_ao_params_for_write(&safety, &next, range_start, REG_STRIDE) != 0);
    CHECK(prepare_ao_params_for_write(&safety, &next, range_start, REG_STRIDE * 2U) == 0);
    next = safety;
    next.tankHeight = 30000U;
    CHECK(prepare_ao_params_for_write(&safety, &next, HOLDREGISTER_DEVICEPARAM_TANKHEIGHT, REG_STRIDE) != 0);
    CHECK(next.ao_output.range_100_01mm == 55000);
    next.ao_output.work_mode = AO_WORK_MODE_DISABLED;
    CHECK(prepare_ao_params_for_write(&safety, &next, base, REG_STRIDE) == 0);

    next = safety;
    next.ao_output.work_mode = AO_WORK_MODE_HART_SLAVE_OUTPUT;
    CHECK(prepare_ao_params_for_write(&safety, &next, base, complete) != 0);
    next.ao_output.output_source = AO_PROCESS_SOURCE_SENSOR_POSITION;
    CHECK(prepare_ao_params_for_write(&safety, &next, base, REG_STRIDE) != 0);
    CHECK(prepare_ao_params_for_write(&safety, &next, base, complete) == 0);
    CHECK(next.ao_output.range_100_01mm == 55000);
    next = previous;
    next.ao_output.output_source = AO_PROCESS_SOURCE_SENSOR_POSITION;
    CHECK(prepare_ao_params_for_write(&previous, &next, source_start, REG_STRIDE) == 0);
    CHECK(next.ao_output.range_0_01mm == 0 && next.ao_output.range_100_01mm == 80000);

    next = safety;
    next.protocolVersion = 43U;
    next.ao_output.work_mode = AO_WORK_MODE_HART_SLAVE_OUTPUT;
    CHECK(normalize_ao_params_runtime(&next) == 0);
    CHECK(next.ao_output.work_mode == AO_WORK_MODE_HART_SLAVE_OUTPUT);
    CHECK(next.ao_output.output_source == AO_PROCESS_SOURCE_SAFE_INTERFACE);
    const DeviceParameters legacy = next;
    CHECK(prepare_ao_params_for_write(&legacy, &next, HOLDREGISTER_DEVICEPARAM_MOTOR_CURRENT, REG_STRIDE) == 0);
    CHECK(prepare_ao_params_for_write(&legacy, &next, source_start, REG_STRIDE) != 0);
}

static void check_ao_runtime(void)
{
    AoOutputConfig config = {
        .work_mode = AO_WORK_MODE_CURRENT_OUTPUT, .current_mode = AO_CURRENT_MODE_FIXED,
        .output_source = AO_PROCESS_SOURCE_TANK_LEVEL,
        .power_on_current_mA_x100 = 400U, .fault_current_mA_x100 = 350U,
        .current_correction_mA_x1000 = 750, .fixed_current_mA_x100 = 1100U,
        .simulation_current_mA_x100 = 1250U,
    };
    AoOutputSource source;
    uint32_t base, valid;
    int32_t position, percent;
    ao_simulation_enabled = 1U;
    CHECK(AoOutput_SelectTarget(&config, 100U, &source, &base, &position, &percent, &valid) == NO_ERROR);
    CHECK(source == AO_OUTPUT_SOURCE_SIMULATION && base == 1250U);
    CHECK(AoOutput_ApplyCurrentCorrection(&config, source, base) == 13250U);
    force_ordinary_fault = 1U;
    CHECK(AoOutput_SelectTarget(&config, 100U, &source, &base, &position, &percent, &valid) == NO_ERROR);
    CHECK(source == AO_OUTPUT_SOURCE_FAULT && base == 350U);

    config.work_mode = AO_WORK_MODE_SAFETY_OUTPUT;
    CHECK(AoOutput_GetInitialSource(&config) == AO_OUTPUT_SOURCE_CONFIG_INVALID);
    CHECK(AoOutput_SelectTarget(&config, 100U, &source, &base, &position, &percent, &valid) == NO_ERROR);
    CHECK(source == AO_OUTPUT_SOURCE_CONFIG_INVALID && valid == 0U);
    CHECK(AoOutput_ApplyCurrentCorrection(&config, source, base) == 22000U);
    config.current_mode = AO_CURRENT_MODE_NORMAL;
    config.output_source = AO_PROCESS_SOURCE_SAFE_INTERFACE;
    config.current_correction_mA_x1000 = 0;
    config.fault_current_mA_x100 = AO_SAFETY_ALARM_CURRENT_MA_X100;
    config.power_on_current_mA_x100 = AO_SAFETY_ALARM_CURRENT_MA_X100;
    CHECK(AoOutput_GetInitialSource(&config) == AO_OUTPUT_SOURCE_SAFETY_STANDBY);
    CHECK(AoOutput_GetInitialBaseCurrent(&config) == AO_SAFETY_ALARM_CURRENT_MA_X100);
    CHECK(AoOutput_SelectTarget(&config, 100U, &source, &base, &position, &percent, &valid) == NO_ERROR);
    CHECK(source == AO_OUTPUT_SOURCE_SAFETY_STANDBY && valid == 0U && position == 0 && percent == 0);
    CHECK(AoOutput_ApplyCurrentCorrection(&config, source, base) == SAFETY_AO_OUTPUT_FAULT_CURRENT_MA_X1000);
    config.work_mode = AO_WORK_MODE_HART_SLAVE_OUTPUT;
    config.output_source = AO_PROCESS_SOURCE_SAFE_INTERFACE;
    CHECK(AoOutput_GetInitialSource(&config) == AO_OUTPUT_SOURCE_CONFIG_INVALID);
    CHECK(AoOutput_SelectTarget(&config, 100U, &source, &base, &position, &percent, &valid) == NO_ERROR);
    CHECK(source == AO_OUTPUT_SOURCE_CONFIG_INVALID && valid == 0U);
    CHECK(AoOutput_ApplyCurrentCorrection(&config, source, base) == 22000U);
    config.work_mode = AO_WORK_MODE_DISABLED;
    CHECK(AoOutput_SelectTarget(&config, 100U, &source, &base, &position, &percent, &valid) == NO_ERROR);
    CHECK(source == AO_OUTPUT_SOURCE_DISABLED && base == AO_DISABLED_CURRENT_MA_X100);

    SafetyOutputTargetsInput input = {
        .mode = SAFETY_OUTPUT_TARGETS_MODE_PROCESS, .ao_participation = SAFETY_AO_PARTICIPATION_ENABLED,
        .ao = {.range_0_01mm = 10000, .range_100_01mm = 55000}, .value_01mm = 32500
    };
    for (size_t channel = 0; channel < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++channel) {
        input.relay[channel].digital_source = SAFETY_RELAY_OUTPUT_SOURCE_DISABLED;
    }
    SafetyOutputTargets targets;
    CHECK(SafetyOutputTargets_Build(&input, &targets).code == SAFETY_OUTPUT_TARGETS_RESULT_OK);
    CHECK(targets.current_mA_x1000 == 12000U);
    input.mode = SAFETY_OUTPUT_TARGETS_MODE_UNREADY;
    CHECK(SafetyOutputTargets_Build(&input, &targets).code == SAFETY_OUTPUT_TARGETS_RESULT_OK);
    CHECK(targets.current_mA_x1000 == 22000U);
    input.mode = SAFETY_OUTPUT_TARGETS_MODE_FAULT;
    CHECK(SafetyOutputTargets_Build(&input, &targets).code == SAFETY_OUTPUT_TARGETS_RESULT_OK);
    CHECK(targets.current_mA_x1000 == 22000U);
    puts("AO_SAFETY_MODE=PASS (mode transitions, held ranges, standby and engineering targets)");
}

/* 准入前必须真实调用业务下发与回读；更换代次、失败或快速改回均使旧确认失效。 */
static void check_ao_apply(void)
{
    AoOutputRuntime status;
    DeviceParameters p = {.tankHeight = 80000U};
    ao_load_default_config(&p, &p.ao_output);
    p.ao_output.work_mode = AO_WORK_MODE_CURRENT_OUTPUT;
    p.ao_output.current_mode = AO_CURRENT_MODE_FIXED;
    p.ao_output.fixed_current_mA_x100 = 1200U;
    const AoOutputConfig ordinary = p.ao_output;
    AoOutputConfig safe = ordinary;
    safe.work_mode = AO_WORK_MODE_SAFETY_OUTPUT;
    safe.current_mode = AO_CURRENT_MODE_NORMAL;
    safe.output_source = AO_PROCESS_SOURCE_SAFE_INTERFACE;
    safe.power_on_current_mA_x100 = AO_SAFETY_ALARM_CURRENT_MA_X100;
    ao_simulation_enabled = 0U;
    force_ordinary_fault = 0U;
    tick = 100U;
    g_deviceParams.ao_output = ordinary;
    CHECK(AoOutput_UpdateInternal(1U) == NO_ERROR);
    CHECK(driver_written == 12000U && write_calls == 1U && read_calls == 0U);

    g_deviceParams.ao_output = safe;
    AoOutput_RequestConfigApply();
    AoOutput_GetRuntimeSnapshot(&status);
    CHECK(status.apply_state == AO_APPLY_PENDING && status.current_valid == 0U);
    CHECK(ao_output_business_refresh_pending != 0U && apply_requests == 1U);
    CHECK(AoOutput_UpdateInternal(1U) == NO_ERROR);
    AoOutput_GetRuntimeSnapshot(&status);
    CHECK(status.apply_state == AO_APPLY_STANDBY && status.current_valid != 0U);
    CHECK(driver_written == 22000U && write_calls == 2U && read_calls == 1U);
    const uint32_t first_standby = Coordinator_AoStandbyGeneration(&status);
    CHECK(first_standby != 0U && first_standby == status.requested_generation);

    g_deviceParams.ao_output = ordinary;
    AoOutput_RequestConfigApply();
    g_deviceParams.ao_output = safe;
    AoOutput_RequestConfigApply();
    AoOutput_GetRuntimeSnapshot(&status);
    CHECK(Coordinator_AoStandbyGeneration(&status) == 0U && status.current_valid == 0U);
    CHECK(AoOutput_UpdateInternal(1U) == NO_ERROR);
    AoOutput_GetRuntimeSnapshot(&status);
    CHECK(Coordinator_AoStandbyGeneration(&status) == first_standby + 2U);
    CHECK(driver_written == 22000U && write_calls == 3U && read_calls == 2U);

    g_deviceParams.ao_output = safe;
    AoOutput_RequestConfigApply();
    driver_read_error = AD5421_READBACK_ERROR;
    CHECK(AoOutput_UpdateInternal(1U) == NO_ERROR);
    AoOutput_GetRuntimeSnapshot(&status);
    CHECK(status.apply_state == AO_APPLY_FAULT && status.last_error_code == AD5421_READBACK_ERROR);
    CHECK(status.current_valid == 0U && status.applied_generation == 0U);
    CHECK(status.target_mA_x1000 == 22000U && status.driver_fault_flags == 4U);
    CHECK(AoOutput_UpdateInternal(1U) == NO_ERROR);
    AoOutput_GetRuntimeSnapshot(&status);
    CHECK(status.apply_state == AO_APPLY_FAULT && write_calls == 4U);
    driver_read_error = NO_ERROR;
    driver_write_error = AD5421_SPI_TRANSFER_ERROR;
    tick += 1000U;
    CHECK(AoOutput_UpdateInternal(1U) == NO_ERROR);
    AoOutput_GetRuntimeSnapshot(&status);
    CHECK(status.last_error_code == AD5421_SPI_TRANSFER_ERROR && read_calls == 3U);
    CHECK(Coordinator_AoStandbyGeneration(&status) == 0U);

    driver_write_error = NO_ERROR;
    tick += 1000U;
    CHECK(AoOutput_UpdateInternal(1U) == NO_ERROR);
    AoOutput_GetRuntimeSnapshot(&status);
    CHECK(Coordinator_AoStandbyGeneration(&status) == status.requested_generation);
    CHECK(status.last_error_code == NO_ERROR && status.current_valid == 1U);
    puts("AO_APPLY=PASS (event request, same current rewrite, generations, DAC faults and retry)");
}

static void setup_boot(BoardCoordinator *context, bool previous_open)
{
    *context = (BoardCoordinator){0};
    context->persistence.initialized = 1U;
    context->persistence.previous_marker.generation = 5U;
    context->persistence.previous_marker.boot_incarnation_id = 7U;
    context->persistence.previous_marker.open = previous_open ? 1U : 0U;
    context->persistence.config.fence_context = context;
    context->persistence.config.CheckBootFinalizeFence = Coordinator_BootFence;
    boot_allocations = boot_opens = boot_close_attempts = 0U;
    boot_relay_error = boot_inhibited = 0U;
    boot_lose_feedback_on_open = boot_close_uncertain = false;
}

static void check_boot_and_disabled_ao(void)
{
    BoardCoordinator context;
    g_deviceParams.ao_output.work_mode = AO_WORK_MODE_DISABLED;
    ao_output_runtime_fault_code = NO_ERROR;
    ao_output_protection_pending = 0U;
    CHECK(Coordinator_CheckDisabledAo() == NO_ERROR);
    ao_output_protection_pending = 1U;
    CHECK(Coordinator_CheckDisabledAo() == AD5421_INIT_ERROR);
    ao_output_runtime.last_error_code = AD5421_READBACK_ERROR;
    CHECK(Coordinator_CheckDisabledAo() == AD5421_READBACK_ERROR);
    ao_output_runtime.last_error_code = NO_ERROR;
    ao_output_protection_pending = 0U;
    CHECK(Coordinator_CheckDisabledAo() == NO_ERROR);
    g_deviceParams.ao_output.work_mode = AO_WORK_MODE_SAFETY_OUTPUT;
    CHECK(Coordinator_CheckDisabledAo() == STATE_SWITCH);
    g_deviceParams.ao_output.work_mode = AO_WORK_MODE_DISABLED;

    setup_boot(&context, false);
    boot_relay_error = STATE_SWITCH;
    CHECK(Coordinator_Boot(&context) == APP_INTERFACE_OWNER_NOT_READY);
    CHECK(boot_allocations == 0U && boot_opens == 0U && context.boot_open_confirmed == 0U);
    boot_relay_error = NO_ERROR;
    ao_output_protection_pending = 1U;
    CHECK(Coordinator_Boot(&context) == APP_INTERFACE_OWNER_NOT_READY);
    CHECK(boot_allocations == 0U && boot_opens == 0U);
    ao_output_protection_pending = 0U;

    boot_lose_feedback_on_open = true;
    CHECK(Coordinator_Boot(&context) == APP_INTERFACE_OWNER_NOT_READY);
    CHECK(boot_allocations == 1U && boot_opens == 1U && boot_close_attempts == 0U);
    CHECK(context.boot_open_confirmed == 1U && context.persistence.current_marker.open == 1U);
    const uint64_t boot_id = context.persistence.current_marker.boot_incarnation_id;
    boot_relay_error = NO_ERROR;
    CHECK(Coordinator_Boot(&context) == APP_INTERFACE_OWNER_OK);
    CHECK(boot_allocations == 1U && boot_opens == 1U && boot_close_attempts == 1U);
    CHECK(context.boot_ready == 1U && context.boot_open_confirmed == 0U && context.boot_fence_prepared == 0U);
    CHECK(context.persistence.current_marker.open == 0U && context.persistence.current_marker.boot_incarnation_id == boot_id);

    setup_boot(&context, true);
    boot_relay_error = STATE_SWITCH;
    CHECK(Coordinator_Boot(&context) == APP_INTERFACE_OWNER_FAILED);
    CHECK(context.owner.cleanup_required == 1U && boot_allocations == 0U && boot_opens == 0U && boot_close_attempts == 0U);

    setup_boot(&context, false);
    boot_close_uncertain = true;
    CHECK(Coordinator_Boot(&context) == APP_INTERFACE_OWNER_FAILED);
    CHECK(context.persistence.write_uncertain != 0U && context.boot_ready == 0U && context.boot_fence_prepared == 0U);
    CHECK(Coordinator_Boot(&context) == APP_INTERFACE_OWNER_NOT_READY);
    CHECK(boot_allocations == 1U && boot_opens == 1U && boot_close_attempts == 1U);
    puts("ENGINEERING_BOOT_AO_GATE=PASS (preflight, same-boot retry, historical OPEN, uncertain write, AO closure)");
}

static void check_ao_owner_presentation(void)
{
    uint32_t error = NO_ERROR;
    s_coordinator.output_held = 1U;
    CHECK(AppInterfaceBoardCoordinator_ReadAoApplyState(&error) == AO_APPLY_HANDOVER);
    s_coordinator.phase = APP_INTERFACE_BOARD_COORDINATOR_RUNNING;
    s_coordinator.owner.phase = APP_INTERFACE_OWNER_ACTIVE;
    s_coordinator.promoted = 1U;
    s_coordinator.output.held = 1U;
    CHECK(AppInterfaceBoardCoordinator_ReadAoApplyState(&error) == AO_APPLY_SAFETY_OWNED);
    s_coordinator.handover_cancel_requested = 1U;
    CHECK(AppInterfaceBoardCoordinator_ReadAoApplyState(&error) == AO_APPLY_HANDOVER);
    s_coordinator.output.maintenance.fault_latched = 1U;
    s_coordinator.output.maintenance.first_error = AD5421_SPI_TRANSFER_ERROR;
    CHECK(AppInterfaceBoardCoordinator_ReadAoApplyState(&error) == AO_APPLY_FAULT);
    CHECK(error == AD5421_SPI_TRANSFER_ERROR);
    puts("AO_OWNER_PRESENTATION=PASS (handover, active ownership, cancellation and fault)");
}

static void check_safe_output(void)
{
    const SafetyRelayOutputConfig threshold = {
        .digital_source = RELAY_ALARM_DIGITAL_H,
        .hh_threshold_01mm = 900, .h_threshold_01mm = 800,
        .l_threshold_01mm = 200, .ll_threshold_01mm = 100,
        .hysteresis_01mm = 10,
    };
    SafetyRelayOutputValue value;
    SafetyRelayOutputTarget target;
    CHECK(SafetyRelayOutput_Evaluate(&threshold, 500, 0U, &value) == SAFETY_RELAY_OUTPUT_RESULT_OK);
    CHECK(value.target == SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM);
    const SafetyRelayOutputMode alarm_modes[] = {
        SAFETY_RELAY_OUTPUT_MODE_ORDINARY, SAFETY_RELAY_OUTPUT_MODE_UNREADY, SAFETY_RELAY_OUTPUT_MODE_FAULT,
    };
    for (unsigned i = 0; i < sizeof(alarm_modes) / sizeof(alarm_modes[0]); ++i) {
        CHECK(SafetyRelayOutput_SelectTarget(alarm_modes[i], value.target, &target) == SAFETY_RELAY_OUTPUT_RESULT_OK);
        CHECK(target == SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM);
    }
    CHECK(SafetyRelayOutput_Evaluate(&threshold, 850, value.active_mask, &value) == SAFETY_RELAY_OUTPUT_RESULT_OK);
    CHECK(value.target == SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM);
}

static void check_presentation(void)
{
    RelayOutputPresentation output;
    g_deviceParams.relayAlarm[0].operating_mode = RELAY_ALARM_OPERATING_OUTPUT_PASSIVE;
    g_deviceParams.relayAlarm[0].alarm_source = RELAY_ALARM_SOURCE_TANK_LEVEL;
    g_deviceParams.relayAlarm[1].operating_mode = RELAY_ALARM_OPERATING_OUTPUT_SIL;
    g_deviceParams.relayAlarm[2].operating_mode = RELAY_ALARM_OPERATING_DISABLED;
    g_deviceParams.relayAlarm[3].operating_mode = RELAY_ALARM_OPERATING_INVALID;
    RelayOutput_WriteMask(1U);
    RelayOutput_ReadPresentation(&output);
    uint32_t word = relay_presentation_word(&output);
    CHECK((word & 0xFFU) == (RELAY_STATUS_ORDINARY | RELAY_STATUS_COMMAND_KNOWN |
                            RELAY_STATUS_COMMAND_ENERGIZED));
    CHECK(((word >> 16U) & RELAY_STATUS_OWNER_MASK) == RELAY_STATUS_DISABLED);
    CHECK(((word >> 24U) & RELAY_STATUS_CONFIG_INVALID) != 0U);

    board = CPU2_BOARD_RELAY_EXPANSION;
    relay_feedback_snapshot.confirmed_mask = 1U;
    relay_feedback_snapshot.sample_tick = tick;
    RelayOutput_ReadPresentation(&output);
    CHECK((relay_presentation_word(&output) & RELAY_STATUS_FEEDBACK_MASK) == RELAY_STATUS_FEEDBACK_CONFIRMED);
    tick += 501U;
    RelayOutput_ReadPresentation(&output);
    CHECK((relay_presentation_word(&output) & RELAY_STATUS_FEEDBACK_MASK) == RELAY_STATUS_FEEDBACK_PENDING);
    relay_feedback_snapshot.fault_mask = 1U;
    RelayOutput_ReadPresentation(&output);
    CHECK((relay_presentation_word(&output) & RELAY_STATUS_FEEDBACK_MASK) == RELAY_STATUS_FEEDBACK_FAULT);
    relay_feedback_snapshot.fault_mask = 0U;

    admission = SAFETY_OUTPUT_ACCESS_CLOSED;
    RelayOutput_ReadPresentation(&output);
    CHECK(relay_presentation_word(&output) == 0U && output.alarm_mask == 2U);
    phase = APP_INTERFACE_BOARD_COORDINATOR_RUNNING;
    g_deviceParams.relayAlarm[0].operating_mode = RELAY_ALARM_OPERATING_DISABLED;
    relay_safety_presentation = (RelaySafetyPresentation){
        .command_known_mask = 2U, .command_mask = 2U, .participating_mask = 2U,
        .issued_tick = tick, .budget_ms = 750U,
    };
    const SafetyBoardRelayObservation matching = {.no_high_mask = 2U};
    RelayOutput_SafetyPresentFeedback(&matching);
    RelayOutput_ReadPresentation(&output);
    CHECK(((relay_presentation_word(&output) >> 8U) & RELAY_STATUS_FEEDBACK_MASK) == RELAY_STATUS_FEEDBACK_PENDING);
    tick += 250U;
    RelayOutput_SafetyPresentFeedback(&matching);
    RelayOutput_ReadPresentation(&output);
    const uint32_t safe = (relay_presentation_word(&output) >> 8U) & 0xFFU;
    CHECK(safe == (RELAY_STATUS_SAFETY | RELAY_STATUS_COMMAND_KNOWN |
                   RELAY_STATUS_COMMAND_ENERGIZED | RELAY_STATUS_FEEDBACK_CONFIRMED));
    CHECK(output.alarm_mask == 0U);
    const SafetyBoardRelayObservation mismatch = {.nc_high_mask = 2U};
    tick += 250U;
    RelayOutput_SafetyPresentFeedback(&mismatch);
    RelayOutput_ReadPresentation(&output);
    CHECK(((relay_presentation_word(&output) >> 8U) & RELAY_STATUS_FEEDBACK_MASK) == RELAY_STATUS_FEEDBACK_PENDING);
    tick += 250U;
    RelayOutput_ReadPresentation(&output);
    CHECK(((relay_presentation_word(&output) >> 8U) & RELAY_STATUS_FEEDBACK_MASK) == RELAY_STATUS_FEEDBACK_FAULT);
    phase = 0;
    RelayOutput_ReadPresentation(&output);
    CHECK(relay_presentation_word(&output) == 0U && output.alarm_mask == 2U);
}

static void check_save_state(void)
{
    DeviceParameterSaveSnapshot save;
    DeviceParams_GetSaveSnapshot(&save);
    CHECK(!save.pending && !save.verified && !save.failed);
    g_device_params_save_requested_generation = 7U;
    g_device_params_save_completed_generation = 6U;
    g_device_params_save_pending = 1U;
    DeviceParams_GetSaveSnapshot(&save);
    CHECK(save.pending && !save.verified && save.requested_generation == 7U &&
          save.completed_generation == 6U);
    g_device_params_save_pending = 0U;
    g_device_params_save_completed_generation = 7U;
    g_device_params_last_save_ok = 1U;
    DeviceParams_GetSaveSnapshot(&save);
    CHECK(save.failed && !save.verified);
    g_device_params_redundancy_ok = 1U;
    DeviceParams_GetSaveSnapshot(&save);
    CHECK(save.verified && !save.failed);
    g_device_params_save_generation_exhausted = 1U;
    DeviceParams_GetSaveSnapshot(&save);
    CHECK(save.failed && !save.verified);
}

static void check_ao_calibration(void)
{
    DeviceParameters params = {.protocolVersion = DEVICE_PROTOCOL_VERSION,
                              .tankHeight = 80000U, .water_tank_height = 30000U};
    ao_load_default_config(&params, &params.ao_output);
    params.ao_output.work_mode = AO_WORK_MODE_SAFETY_OUTPUT;
    params.ao_output.current_mode = AO_CURRENT_MODE_NORMAL;
    params.ao_output.output_source = AO_PROCESS_SOURCE_SAFE_INTERFACE;
    params.ao_output.power_on_current_mA_x100 = AO_SAFETY_ALARM_CURRENT_MA_X100;
    params.ao_output.fault_current_mA_x100 = AO_SAFETY_ALARM_CURRENT_MA_X100;

    const int32_t limits[][2] = {{10000, 55000}, {55000, 10000}, {10000, 10000}, {-1, 10000}};
    const unsigned apply_count = apply_requests;
    for (unsigned i = 0; i < sizeof(limits) / sizeof(limits[0]); ++i) {
        params.ao_output.range_0_01mm = limits[i][0];
        params.ao_output.range_100_01mm = limits[i][1];
        g_deviceParams = params;
        DeviceParameters new_height = params;
        new_height.tankHeight = 50000U;

        CHECK(prepare_ao_params_for_write(&params, &new_height, HOLDREGISTER_DEVICEPARAM_TANKHEIGHT,
                                          REG_STRIDE) != 0);
        new_height = params;
        CHECK(prepare_calibrated_tank_height(&new_height, false, 50000U) == PARAM_RANGE_ERROR);
        SafetyOutputAccessLease attempt = DeviceParams_BeginMutation();
        CHECK(DeviceParams_ApplyBottomCalibrationInMutation(attempt, 50000U, 50000U) == PARAM_RANGE_ERROR);
        CHECK(DeviceParams_EndMutation(attempt) == SAFETY_OUTPUT_ACCESS_RELEASED);
        CHECK(g_deviceParams.tankHeight == 80000U && g_deviceParams.water_tank_height == 30000U);
        CHECK(g_deviceParams.ao_output.range_0_01mm == limits[i][0] &&
              g_deviceParams.ao_output.range_100_01mm == limits[i][1]);
        CHECK(calibration_saves == 0U && calibration_clears == 0U && calibration_syncs == 0U);
        CHECK(calibration_releases == i + 1U && !calibration_mutation_active);
        CHECK(apply_requests == apply_count);
    }

    params.ao_output.range_0_01mm = 55000;
    params.ao_output.range_100_01mm = 10000;
    g_deviceParams = params;
    DeviceParameters allowed_height = params;
    CHECK(prepare_calibrated_tank_height(&allowed_height, false, 55000U) == NO_ERROR);
    CHECK(g_deviceParams.tankHeight == 80000U);
    g_deviceParams.ao_output.range_0_01mm = 55001; /* 模拟探底抬升期间的合法独立改参。 */
    SafetyOutputAccessLease mutation = DeviceParams_BeginMutation();
    CHECK(DeviceParams_ApplyBottomCalibrationInMutation(mutation, 55000U, 55000U) == PARAM_RANGE_ERROR);
    CHECK(DeviceParams_EndMutation(mutation) == SAFETY_OUTPUT_ACCESS_RELEASED);
    CHECK(g_deviceParams.tankHeight == 80000U && g_deviceParams.ao_output.range_0_01mm == 55001);
    CHECK(DeviceParams_ApplyCalibratedTankHeightInMutation(mutation, false, 60000U) ==
          SYSTEM_CALL_CONDITION_ERROR);
    CHECK(g_deviceParams.tankHeight == 80000U);

    g_deviceParams = params;
    g_measurement.debug_data.cable_length = 50000;
    mutation = DeviceParams_BeginMutation();
    CHECK(DeviceParams_ApplyBottomCalibrationInMutation(mutation, 55000U, 55000U) == NO_ERROR);
    CHECK(DeviceParams_EndMutation(mutation) == SAFETY_OUTPUT_ACCESS_RELEASED);
    CHECK(g_deviceParams.tankHeight == 55000U);
    CHECK(g_deviceParams.ao_output.range_0_01mm == 55000 &&
          g_deviceParams.ao_output.range_100_01mm == 10000 && apply_requests == apply_count);

    g_measurement.debug_data.cable_length = 12000;
    calibration_argument = 5000U;
    CHECK(CorrectWaterTankHeightProcess() == NO_ERROR);
    CHECK(g_deviceParams.tankHeight == 55000U && g_deviceParams.water_tank_height == 17000U);
    CHECK(apply_requests == apply_count);
    CHECK(calibration_saves == 1U && calibration_clears == 1U && calibration_syncs == 1U);

    g_deviceParams = params;
    g_deviceParams.ao_output.work_mode = AO_WORK_MODE_CURRENT_OUTPUT;
    g_deviceParams.ao_output.output_source = AO_PROCESS_SOURCE_WATER_LEVEL;
    g_deviceParams.ao_output.range_0_01mm = 1000;
    g_deviceParams.ao_output.range_100_01mm = 15000;
    CHECK(CorrectWaterTankHeightProcess() == NO_ERROR);
    CHECK(g_deviceParams.ao_output.range_0_01mm == 1000 &&
          g_deviceParams.ao_output.range_100_01mm == 15000 && apply_requests == apply_count);

    g_measurement.debug_data.cable_length = 8000;
    CHECK(CorrectWaterTankHeightProcess() == NO_ERROR);
    CHECK(g_deviceParams.water_tank_height == 13000U);
    CHECK(g_deviceParams.ao_output.range_0_01mm == 0 &&
          g_deviceParams.ao_output.range_100_01mm == 13000 && apply_requests == apply_count + 1U);
    puts("AO_CALIBRATED_HEIGHT=PASS (endpoints, reversed range, no save on rejection, repeat validation, ordinary fallback)");
}

static void check_bottom_calibration(void)
{
    DeviceParameters initial = {.tankHeight = 79000U, .initialTankHeight = 76500U,
                               .currentTankHeight = 77000U,
                               .bottom_encoder_correction_tank_height = 78000U,
                               .maxTankHeightDeviation = 1000U,
                               .liquid_sensor_distance_diff = 200U};
    g_deviceParams = initial;
    calibration_argument = 80000U;
    calibration_bottom_length = 78800;
    calibration_bottom_valid = true;
    calibration_motion_result = NO_ERROR;
    const unsigned saves_before = calibration_saves;
    const unsigned releases_before = calibration_releases;
    CHECK(ApplyRealHeightCalibration(79000U) == 79500U);

    CMD_CalibrateTankHeight();
    CHECK(calibration_error == NO_ERROR && calibration_probes == 1U);
    CHECK(g_measurement.device_status.device_state == STATE_CALIBRATE_TANKHEIGHT_OVER);
    CHECK(g_deviceParams.tankHeight == 80000U && g_deviceParams.currentTankHeight == 80000U &&
          g_deviceParams.bottom_encoder_correction_tank_height == 79000U);
    CHECK(g_deviceParams.initialTankHeight == 79000U && g_deviceParams.cableCoordinateOffset01mm == 1000);
    CHECK(g_measurement.height_measurement.current_real_height == 79000U);
    CHECK(ApplyRealHeightCalibration(79000U) == 80000U);
    CHECK(DeviceParams_PositionFromCableLength01mm(49000) == 30000);
    CHECK(DeviceParams_PositionFromCableLength01mm(78800) == 200);
    CHECK(encoder_writes == 0U);

    g_deviceParams.bottom_encoder_correction_enable = BOTTOM_ENCODER_CORRECTION_ENABLE;
    g_measurement.debug_data.cable_length = 79100;
    encoder_cable = 79100;
    ApplyBottomEncoderCorrection(78800);
    CHECK(encoder_writes == 0U);

    g_measurement.debug_data.cable_length = 79000;
    encoder_cable = 79000;
    ApplyBottomEncoderCorrection(78700);
    CHECK(encoder_writes == 1U && encoder_cable == 79100);

    g_measurement.debug_data.cable_length = 77700;
    encoder_cable = 77700;
    ApplyBottomEncoderCorrection(77700);
    CHECK(encoder_writes == 1U && encoder_cable == 77700);
    CHECK(calibration_saves == saves_before + 1U && calibration_releases == releases_before + 1U);

    calibration_argument = 80001U;
    CMD_CalibrateTankHeight();
    CHECK(calibration_error == PARAM_RANGE_ERROR && calibration_probes == 2U);
    CHECK(g_deviceParams.tankHeight == 80000U && g_deviceParams.initialTankHeight == 79000U &&
          g_deviceParams.currentTankHeight == 80000U &&
          g_deviceParams.bottom_encoder_correction_tank_height == 79000U &&
          g_deviceParams.cableCoordinateOffset01mm == 1000);
    CHECK(calibration_saves == saves_before + 1U && calibration_releases == releases_before + 2U);

    calibration_argument = 0U;
    g_measurement.device_status.device_state = STATE_FLOWOIL;
    calibration_switch_requested = true;
    calibration_error = NO_ERROR;
    CMD_CalibrateOilLevel();
    CHECK(calibration_error == NO_ERROR && calibration_probes == 3U && calibration_searches == 0U);
    CHECK(g_deviceParams.tankHeight == 80000U && calibration_saves == saves_before + 1U);
    calibration_switch_requested = false;

    calibration_motion_result = MEASUREMENT_BOTTOM_RELEASE_FAIL;
    const unsigned releases_on_error = calibration_releases;
    CMD_CalibrateOilLevel();
    CHECK(calibration_error == MEASUREMENT_BOTTOM_RELEASE_FAIL && calibration_searches == 0U);
    CHECK(g_deviceParams.tankHeight == 80000U && calibration_saves == saves_before + 1U);
    CHECK(calibration_releases == releases_on_error);

    calibration_motion_result = NO_ERROR;
    calibration_bottom_length = -1;
    CMD_CalibrateOilLevel();
    CHECK(calibration_error == MEASUREMENT_TANK_HEIGHT_RESULT_INVALID && calibration_searches == 0U);
    CHECK(g_deviceParams.tankHeight == 80000U && calibration_saves == saves_before + 1U);

    calibration_bottom_length = 78800;
    calibration_error = NO_ERROR;
    g_measurement.device_status.device_state = STATE_FLOWOIL;
    CMD_CalibrateOilLevel();
    CHECK(calibration_error == NO_ERROR && calibration_probes == 6U && calibration_searches == 1U);
    CHECK(g_deviceParams.tankHeight == 79000U && g_deviceParams.initialTankHeight == 79000U &&
          g_deviceParams.currentTankHeight == 79000U && g_deviceParams.bottom_encoder_correction_tank_height == 79000U);
    CHECK(calibration_saves == saves_before + 2U && !calibration_mutation_active);
    CHECK(g_deviceParams.cableCoordinateOffset01mm == 0 && encoder_writes == 1U);

    g_measurement.device_status.device_state = STATE_FLOWOIL;
    g_measurement.debug_data.cable_length = 50000;
    calibration_argument = 15000U;
    CMD_CalibrateOilLevel();
    CHECK(calibration_error == NO_ERROR && calibration_probes == 6U && calibration_follows == 1U);
    CHECK(g_deviceParams.tankHeight == 79000U && g_deviceParams.currentTankHeight == 79000U &&
          g_deviceParams.bottom_encoder_correction_tank_height == 79000U);
    CHECK(g_deviceParams.oilLevelCorrection01mm == -14000);
    CHECK(calibration_saves == saves_before + 3U && !calibration_mutation_active);

    CHECK(CorrectOilLevelProcess() == NO_ERROR && g_deviceParams.oilLevelCorrection01mm == -14000);
    calibration_argument = UINT32_MAX;
    CHECK(CorrectOilLevelProcess() == PARAM_RANGE_ERROR);
    g_measurement.debug_data.cable_length = 90000;
    calibration_argument = 15000U;
    CHECK(CorrectOilLevelProcess() == PARAM_RANGE_ERROR);
    CHECK(g_deviceParams.oilLevelCorrection01mm == -14000);
    CHECK(calibration_saves == saves_before + 4U && !calibration_mutation_active);

    g_deviceParams = initial;
    g_deviceParams.relayAlarm[0] = (RelayAlarmConfig){
        .operating_mode = RELAY_ALARM_OPERATING_OUTPUT_PASSIVE,
        .alarm_source = RELAY_ALARM_SOURCE_TANK_LEVEL,
        .HH_alarm_value = raw_float(7850.0f),
        .H_alarm_value = raw_float(7820.0f),
    };
    DeviceParameters before = g_deviceParams;
    CHECK(RelayAlarmConfig_WriteCandidateIsValid(&before, HOLDREGISTER_DEVICEPARAM_TANKHEIGHT, REG_STRIDE));
    SafetyOutputAccessLease mutation = DeviceParams_BeginMutation();
    CHECK(DeviceParams_ApplyBottomCalibrationInMutation(mutation, 78000U, 78000U) == PARAM_RANGE_ERROR);
    CHECK(DeviceParams_ApplyBottomCalibrationInMutation(mutation, 100U, 100U) == PARAM_RANGE_ERROR);
    CHECK(DeviceParams_ApplyBottomCalibrationInMutation(mutation, 79000U, UINT32_MAX) == PARAM_RANGE_ERROR);
    CHECK(DeviceParams_EndMutation(mutation) == SAFETY_OUTPUT_ACCESS_RELEASED);
    CHECK(g_deviceParams.tankHeight == before.tankHeight &&
          g_deviceParams.initialTankHeight == before.initialTankHeight &&
          g_deviceParams.currentTankHeight == before.currentTankHeight &&
          g_deviceParams.bottom_encoder_correction_tank_height == before.bottom_encoder_correction_tank_height);
    puts("BOTTOM_CALIBRATION=PASS (7900/8000 mapping, drift, paired publication, liquid-only offset and refusal)");
}

static void check_water_calibration_limits(void)
{
    g_deviceParams = (DeviceParameters){.tankHeight = 80000U, .water_tank_height = 80000U};
    g_deviceParams.relayAlarm[1] = (RelayAlarmConfig){
        .operating_mode = RELAY_ALARM_OPERATING_OUTPUT_PASSIVE,
        .alarm_source = RELAY_ALARM_SOURCE_WATER_LEVEL,
        .HH_alarm_value = raw_float(5500.0f),
        .H_alarm_value = raw_float(5200.0f),
    };
    const unsigned saves = calibration_saves;
    const unsigned clears = calibration_clears;
    g_measurement.debug_data.cable_length = 10000;
    calibration_argument = UINT32_MAX;
    CHECK(CorrectWaterTankHeightProcess() == MEASUREMENT_WATER_CALC_OUT_OF_RANGE);

    g_measurement.debug_data.cable_length = 30000;
    calibration_argument = 20000U;
    CHECK(CorrectWaterTankHeightProcess() == PARAM_RANGE_ERROR);
    CHECK(g_deviceParams.water_tank_height == 80000U && calibration_saves == saves);
    CHECK(calibration_clears == clears && !calibration_mutation_active);

    calibration_argument = 25000U;
    CHECK(CorrectWaterTankHeightProcess() == NO_ERROR);
    CHECK(g_deviceParams.water_tank_height == 55000U && calibration_saves == saves + 1U);
    puts("WATER_CALIBRATION=PASS (unsigned overflow rejected, relay range, valid edge)");
}

static void check_oil_level_publication(void)
{
    g_deviceParams = (DeviceParameters){.tankHeight = 80000U,
        .cableCoordinateOffset01mm = 1000, .oilLevelCorrection01mm = -200};
    OilLevelRuntime_CommitConfigured(DeviceParams_PositionFromCableLength01mm(49000), "test", NULL);
    CHECK(g_measurement.oil_measurement.oil_level == 29800U);
    CHECK(g_measurement.density_distribution.Density_oil_level == 30000U);
    CHECK(oil_sample_count == 1U && last_oil_sample == 29800);

    OilLevelRuntime_CommitConfigured(100, "test lower", NULL);
    CHECK(g_measurement.oil_measurement.oil_level == 0U && last_oil_sample == 0);
    g_deviceParams.oilLevelCorrection01mm = 1000;
    OilLevelRuntime_CommitConfigured(79950, "test upper", NULL);
    CHECK(g_measurement.oil_measurement.oil_level == 80000U && last_oil_sample == 80000);
    OilLevelRuntime_CommitConfigured((int32_t)UNVALID_LEVEL, "test invalid", NULL);
    CHECK(g_measurement.oil_measurement.oil_level == UNVALID_LEVEL && oil_sample_invalid == 1U);
    puts("OIL_LEVEL_PUBLICATION=PASS (single ordinary correction, signed range, invalid and density coordinates)");
}

static void check_calibration_storage_migration(void)
{
    DeviceParameters saved = {.protocolVersion = 46U, .tankHeight = 80000U,
        .initialTankHeight = 79000U, .currentTankHeight = 80000U,
        .bottom_encoder_correction_tank_height = 80000U,
        .reserved18 = UINT32_MAX, .reserved19 = UINT32_C(0x40000000)};
    CHECK(apply_protocol_version_runtime(&saved) != 0);
    CHECK(saved.protocolVersion == DEVICE_PROTOCOL_VERSION &&
          saved.cableCoordinateOffset01mm == 0 && saved.oilLevelCorrection01mm == 0);
    CHECK(saved.tankHeight == 80000U && saved.initialTankHeight == 79000U &&
          saved.currentTankHeight == 80000U && saved.bottom_encoder_correction_tank_height == 80000U);
    saved.protocolVersion = 47U;
    saved.cableCoordinateOffset01mm = -1200;
    saved.oilLevelCorrection01mm = 750;
    CHECK(apply_protocol_version_runtime(&saved) != 0 && saved.protocolVersion == DEVICE_PROTOCOL_VERSION);
    CHECK(saved.cableCoordinateOffset01mm == -1200 && saved.oilLevelCorrection01mm == 750);
    saved.protocolVersion = DEVICE_PROTOCOL_VERSION + 1U;
    CHECK(apply_protocol_version_runtime(&saved) != 0 && saved.protocolVersion == DEVICE_PROTOCOL_VERSION);
    CHECK(saved.cableCoordinateOffset01mm == 0 && saved.oilLevelCorrection01mm == 0);
    puts("CALIBRATION_STORAGE=PASS (old parameter geometry and FRAM slot layout)");
}

int main(void)
{
    CHECK(check_addresses() == 0);
    check_config_writes();
    check_grouped_writes();
    check_start_range();
    check_selected_relay_levels();
    check_ordinary_output();
    check_participation();
    check_ao_writes();
    check_ao_runtime();
    check_ao_apply();
    check_ao_owner_presentation();
    check_boot_and_disabled_ao();
    check_safe_output();
    check_presentation();
    check_save_state();
    check_ao_calibration();
    check_bottom_calibration();
    check_water_calibration_limits();
    check_oil_level_publication();
    check_calibration_storage_migration();
    puts("RELAY_SIL_MODE=PASS (host sources and protocol; no target-board I/O)");
    return 0;
}
'''


def check_cpu3_and_docs() -> None:
    """核对正式菜单的选择项、字库及两份共享寄存器资料。"""
    cpu2_params = read_source(CPU2 / "Services/ParamStorage/system_parameter.h")
    cpu3_params = (CPU3 / "Application/system_param/system_parameter.h").read_text(encoding="utf-8")
    version = r"^#define DEVICE_PROTOCOL_VERSION (\d+)u"
    assert re.findall(version, cpu2_params, re.M) == re.findall(version, cpu3_params, re.M)
    display = CPU3 / "Application/display"
    ui = (display / "display_tankopera.c").read_text(encoding="utf-8")
    options = ui.split("arr_relay_operating[][2] = {", 1)[1].split("};", 1)[0]
    assert re.findall(r'\(uint8_t\*\)"([^"]+)"', options)[::2] == [
        "禁用", "普通输出", "安全输出", "非法配置",
    ]
    meta = (CPU3 / "Application/system_param/system_parameter.c").read_text(encoding="utf-8")
    assert re.search(r"COM_NUM_DEVICEPARAM_AO_WORK_MODE,\s*HOLDREGISTER_DEVICEPARAM_AO_WORK_MODE,\s*"
                     r"2,\s*true,\s*AO_WORK_MODE_DISABLED,\s*AO_WORK_MODE_SAFETY_OUTPUT,", meta)
    assert "AoSetup_OpenForMode((uint32_t)now_Para_CT.val)" in ui
    assert "ao_setup.draft[AO_SETUP_SIMULATION] = 0U;" in ui
    for channel in range(1, 5):
        assert re.search(
            rf"\bCOM_NUM_DEVICEPARAM_RELAY{channel}_OPERATING_MODE,\s*"
            rf"HOLDREGISTER_DEVICEPARAM_RELAY_OPERATING_MODE\({channel - 1}U\),\s*"
            r"2,\s*true,\s*RELAY_ALARM_OPERATING_DISABLED,\s*RELAY_ALARM_OPERATING_OUTPUT_SIL,",
            meta,
        ), f"K{channel} OLED range must accept safety mode"
    glyphs = (display / "display.c").read_text(encoding="utf-8").split(
        "StockMap[] =", 1)[1].split(";", 1)[0]
    phrases = ("普通安全输出", "线圈命令接点反馈", "通电失电待确认故障",
               "切换中无监测配置异常", "已保存未确认写入失败",
               "上下切换确定修改保存配置未用", "安全输出需要待确认",
               "罐高盲区无效定值顺序错误定值超范围", "回差过大回差无效",
               "需要报警组合报警源无效设置未接受确定下一位确认禁用",
               "安全待机安全中配置无效需普通源量程无效输出待确认安全接管输出故障需确认参数改为")
    assert all(char in glyphs for phrase in phrases for char in phrase)
    for name in ("LTD标准Modbus全量寄存器表.md", "LTD共享Modbus协议卷.md"):
        doc = (LTD / name).read_text(encoding="utf-8")
        for addr in ("141E", "1420", "1422", "1424"):
            assert len([row for row in doc.splitlines() if row.startswith(f"| `0x{addr}` |")]) == 1
        for addr in ("0700", "071A", "0734", "074E"):
            rows = [row for row in doc.splitlines() if row.startswith(f"| `0x{addr}` |")]
            assert len(rows) == 1 and "1=普通输出（无源）；2=安全输出（SIL）" in rows[0]


def main() -> int:
    """只在指定任务目录编译主机探针，保留命令和输出。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--cc", default="gcc")
    args = parser.parse_args()
    output = args.output_root.resolve()
    if not output.is_relative_to(ROOT / "tmp"):
        raise ValueError("host artifacts must stay under repository tmp/task")
    output.mkdir(parents=True, exist_ok=True)
    compiler = shutil.which(args.cc)
    if compiler is None:
        raise ValueError("host compiler not found: " + args.cc)
    check_cpu3_and_docs()

    reader = load_extractor()
    relay = read_source(RELAY / "relay_output.c")
    end = relay.index("} RelaySafetyPresentation;") + len("} RelaySafetyPresentation;")
    safety_state = relay[relay.rindex("typedef struct {", 0, end):end]
    functions = [safety_state, "static RelaySafetyPresentation relay_safety_presentation;"]
    functions += [definition(reader, relay, name) for name in (
        "RelayOutput_EnabledMask", "RelayOutput_FaultAlarmMask", "RelayOutput_WriteMask",
        "RelayOutput_ResetRuntimeState", "RelayOutput_UpdateChannel",
        "RelayOutput_ReadPresentation", "RelayOutput_SafetyPresentFeedback",
    )]
    functions += [definition(reader, read_source(path), name) for path, name in (
        (CPU2 / "Services/Modbus/dataanalysis_modbus.c", "relay_presentation_word"),
        (CPU2 / "Services/ParamStorage/system_parameter.c", "DeviceParams_GetSaveSnapshot"),
    )]
    storage = read_source(CPU2 / "Services/ParamStorage/system_parameter.c")
    data_map = read_source(CPU2 / "Services/Modbus/dataanalysis_modbus.c")
    functions += [definition(reader, data_map, name) for name in (
        "write_u32_to_regs", "write_relay_alarm_config_to_regs",
    )]
    functions += [definition(reader, storage, name) for name in (
        "ao_source_range_max_01mm", "ao_load_default_range", "ao_load_default_config",
        "ao_range_is_valid", "ao_config_is_valid", "normalize_ao_params_runtime",
        "ao_write_range_touches_config", "prepare_ao_params_for_write", "device_params_capture_output_source_values",
    )]
    ao = read_source(CPU2 / "Services/AoOutput/ao_output.c")
    functions += re.findall(r"^#define AO_OUTPUT_HARDWARE_(?:MIN|MAX)_MA_X1000 .*?$", ao, re.M)
    functions += [definition(reader, ao, name) for name in (
        "AoOutput_RequiresSafetyAlarm", "AoOutput_SafetyAlarmSource", "AoOutput_ApplyCurrentCorrection",
        "AoOutput_GetInitialBaseCurrent", "AoOutput_GetInitialSource", "AoOutput_SelectTarget",
        "AoOutput_ClampHardwareCurrent", "AoOutput_CommitRuntime", "AoOutput_GetRuntimeSnapshot",
        "AoOutput_GetConfigSnapshot", "AoOutput_ShouldWriteCurrent", "AoOutput_RequestConfigApply",
        "AoOutput_RecordRuntimeDriverError", "AoOutput_UpdateInternal", "AoOutput_CheckMeasurementStart",
    )]
    functions += [definition(reader, storage, name) for name in (
        "apply_protocol_version_runtime", "DeviceParams_GetCableCoordinateHeight01mm",
        "DeviceParams_PositionFromCableLength01mm",
        "prepare_calibrated_tank_height", "apply_calibrated_height_in_mutation",
        "DeviceParams_ApplyCalibratedTankHeightInMutation", "DeviceParams_ApplyBottomCalibrationInMutation",
    )]
    measurement = CPU2 / "Application/Src/measurement"
    functions += [definition(reader, read_source(measurement / path), name) for path, name in (
        ("oil_level/oil_level_calibration.c", "CorrectOilLevelProcess"),
        ("oil_level/oil_level_runtime.c", "OilLevelRuntime_CommitConfigured"),
        ("water_level/water_level_calibration.c", "CorrectWaterTankHeightProcess"),
        ("tank_height/measure_tank_height.c", "TankHeight_FromBottomCableLength01mm"),
        ("tank_height/measure_tank_height.c", "GetRealHeightCalibrationOffset"),
        ("tank_height/measure_tank_height.c", "ApplyRealHeightCalibration"),
        ("tank_height/measure_tank_height.c", "GetBottomEncoderCorrectionTankHeight"),
        ("tank_height/measure_tank_height.c", "CalcAbsU32Diff"),
        ("tank_height/measure_tank_height.c", "ApplyBottomEncoderCorrection"),
        ("tank_height/measure_tank_height.c", "SearchBottomForCalibration"),
        ("measure_level_commands.c", "SaveBottomCalibration"),
        ("measure_level_commands.c", "CMD_CalibrateTankHeight"),
        ("measure_level_commands.c", "CMD_CalibrateOilLevel"),
    )]
    interface_level = CPU2 / "Application/Src/app/interface_level"
    persistence = (interface_level / "app_interface_board_persistence.c").read_text(encoding="utf-8")
    functions += [definition(reader, persistence, name) for name in (
        "AppInterfaceBoardPersistence_StartBoot", "AppInterfaceBoardPersistence_OpenBootMarker",
        "AppInterfaceBoardPersistence_CloseBootMarker",
    )]
    coordinator = (interface_level / "app_interface_board_coordinator.c").read_text(encoding="utf-8")
    functions += [definition(reader, coordinator, name) for name in (
        "Coordinator_AoStandbyGeneration", "AppInterfaceBoardCoordinator_ReadAoApplyState",
        "Coordinator_CheckDisabledAo", "Coordinator_BootFence", "Coordinator_BootOutputsReady",
        "Coordinator_HasPreviousDebt", "Coordinator_OpenBoot", "Coordinator_Boot",
    )]
    probe = output / "relay_sil_host.c"
    probe.write_text("\n".join([
        REGISTER_TEST, PORTS, AO_PORTS, AO_APPLY_PORTS, CALIBRATION_PORTS, *functions, TESTS,
    ]), encoding="utf-8")
    cpu3_probe = output / "relay_sil_cpu3_contract.c"
    lh_slave = (LH / "lh_modbus_slave.c").read_text(encoding="utf-8")
    lh_functions = [definition(reader, lh_slave, name) for name in (
        "lh_float_raw_is_finite", "lh_float_raw_is_nonnegative", "lh_relay_field_value_is_valid",
    )]
    # CPU3的共享参数头只需要板级main.h中的u32别名。
    (output / "main.h").write_text("#include <stdint.h>\n#define u32 uint32_t\n", encoding="utf-8")
    menu = (CPU3 / "Application/display/display_tankopera.c").read_text(encoding="utf-8")
    save_type_end = menu.index("} RelaySaveStatus;") + len("} RelaySaveStatus;")
    save_type = menu[menu.rindex("typedef struct {", 0, save_type_end):save_type_end]
    relay_fields = menu[menu.rindex("enum {", 0, menu.index("    RELAY_FIELD_MODE = 0,")):
                        menu.index("\ntypedef struct {\n    bool active;\n    int mode_operation;")]
    cpu2_comm = (CPU3 / "Communication/internal/main_board_modbus/cpu2_communicate.h").read_text(encoding="utf-8")
    exceptions = re.findall(r"^#define CPU2_MODBUS_EX_(?:ILLEGAL_VALUE|SLAVE_DEVICE_BUSY)\b.*$", cpu2_comm, re.M)
    assert len(exceptions) == 2
    menu_functions = [definition(reader, menu, name) for name in (
        "RelaySetup_Unpack", "RelaySetup_ReadGroup", "RelaySetup_ReadSave",
        "RelaySetup_GroupMatches", "RelaySetup_Save", "AoSetup_ReadApply", "RelaySetup_AlarmMask",
        "RelaySetup_RawNumber", "RelaySetup_ToTenths", "RelaySetup_CheckDraft",
    )]
    comm = (CPU3 / "Communication/internal/main_board_modbus/cpu2_communicate.c").read_text(encoding="utf-8")
    menu_functions.append(definition(reader, comm, "CPU2_CommIsProtocolCompatible"))
    cpu3_probe.write_text("\n".join([
        REGISTER_TEST, '#include "lh_register_map.h"', *lh_functions,
        relay_fields, *exceptions, CPU3_SAVE_PORTS, save_type, *menu_functions, CPU3_TESTS,
    ]), encoding="utf-8")

    cpu3_freshness_probe = output / "cpu3_ao_freshness.c"
    comm_functions = [definition(reader, comm, name) for name in (
        "CPU2_CommIsProtocolCompatible", "CPU2_CommHasRuntimeSnapshot",
        "CPU2_CommInputRangeTouchesFixedPoint", "CPU2_CommInputRangeTouchesAo",
        "CPU2_CommBeginAoInputRead", "CPU2_CommPublishAoInputSnapshot",
        "CPU2_CommHasFreshAoSnapshot", "CPU2_CommReadInputSnapshot",
    )]
    ao_intervals = re.findall(r"^#define CPU2_AO_(?:SNAPSHOT_MAX_AGE|REFRESH_INTERVAL)_MS .*$", comm, re.M)
    assert len(ao_intervals) == 2
    poll_tables_start = comm.rindex("typedef struct {", 0, comm.index("} PollGroup;"))
    poll_tables_end = comm.index("\n", comm.index("#define REFRESH_HOLD_GROUP_COUNT"))
    poll_tables = comm[poll_tables_start:poll_tables_end]
    polling = definition(reader, comm, "PollingInputData")
    ltd_slave = (LTD_COMM / "ltd_modbus_slave.c").read_text(encoding="utf-8")
    ltd_functions = [definition(reader, ltd_slave, name) for name in (
        "ltd_write_be16", "ltd_append_crc", "ltd_build_exception", "ltd_handle_read",
    )]
    cpu3_freshness_probe.write_text("\n".join([
        REGISTER_TEST, CPU3_AO_FRESHNESS_PORTS, *ao_intervals, *comm_functions, *ltd_functions,
        CPU3_AO_POLL_PORTS, poll_tables, polling, CPU3_AO_FRESHNESS_TEST,
    ]), encoding="utf-8")

    flags = [compiler, "-std=c11", "-Wall", "-Wextra", "-Werror"]
    for name, source, includes, modules in (
        ("cpu2", probe, [RELAY, CPU2 / "Services", CPU2 / "Services/Modbus", CPU2 / "Services/ParamStorage",
                        SAFETY / "Public", SAFETY / "Internal/Port", CANDIDATE, SENSOR_SAFE,
                        CPU2 / "BSP/Peripherals/inc"],
         [RELAY / "relay_alarm_config.c", SAFETY / "Output/safety_relay_output.c",
          SAFETY / "Output/safety_output_targets.c", SAFETY / "Output/safety_ao_output.c",
          SAFETY / "Config/safety_config_snapshot.c", CANDIDATE / "safety_output_config_candidate.c",
          SENSOR_SAFE / "Core/sensor_safe_crc32c.c"]),
        ("cpu3", cpu3_probe, [CPU3 / "Application/system_param", LH, output], []),
        ("cpu3-ao-freshness", cpu3_freshness_probe,
         [CPU3 / "Application/system_param", LTD_COMM, output], []),
    ):
        executable = output / (name + ".exe")
        compiled = run_logged(output, name + "-compile", [
            *flags, *[flag for path in includes for flag in ("-I", str(path))],
            str(source), *map(str, modules), "-lm", "-o", str(executable),
        ])
        if compiled.returncode:
            return compiled.returncode
        result = run_logged(output, name + "-behavior", [str(executable)])
        if result.returncode:
            return result.returncode
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
