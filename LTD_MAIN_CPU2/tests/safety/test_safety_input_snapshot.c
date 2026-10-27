/*
 * 测试职责：验证候选复合输入对三路身份、双读、年龄、偏斜、停稳后屏障和内容损坏失败关闭。
 * 执行边界：仅使用内存值向量，不访问 SensorSafe、编码器、电机、时钟或 MCU 外设。
 */
#include "safety_input_snapshot_internal.h"
#include "safety_test_input_fixture.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef struct {
    uint64_t prefix;
    SafetyInputAssembly value;
} TestSafetyInputShiftedAssembly;

typedef struct {
    uint64_t prefix;
    SafetyInputSnapshot value;
} TestSafetyInputShiftedSnapshot;

typedef struct {
    uint64_t prefix[(sizeof(SafetyInputAssembly) / sizeof(uint64_t)) - 1UL];
    SafetyInputSnapshot value;
} TestSafetyInputTailShiftedSnapshot;

typedef struct {
    uint64_t prefix[(sizeof(SafetyInputSnapshot) / sizeof(uint64_t)) - 1UL];
    SafetyInputAssembly value;
} TestSafetyInputTailShiftedAssembly;

typedef struct {
    SafetyInputAssembly assembly;
    SafetyInputSnapshot snapshot;
} TestSafetyInputAdjacentArena;

typedef struct {
    SafetyInputSnapshot snapshot;
    SafetyInputAssembly assembly;
} TestSafetyInputReverseAdjacentArena;

/* host-only 重叠布局使用 union，形成 MISRA C:2012 Rule 19.2 偏离候选。 */
typedef union {
    SafetyInputAssembly assembly;
    SafetyInputSnapshot snapshot;
    TestSafetyInputShiftedAssembly shifted_assembly;
    TestSafetyInputShiftedSnapshot shifted_snapshot;
    TestSafetyInputTailShiftedAssembly tail_shifted_assembly;
    TestSafetyInputTailShiftedSnapshot tail_shifted_snapshot;
} TestSafetyInputOverlapArena;

_Static_assert(offsetof(TestSafetyInputShiftedAssembly, value) == 8UL,
               "input overlap shifted assembly offset changed");
_Static_assert(offsetof(TestSafetyInputShiftedSnapshot, value) == 8UL,
               "input overlap shifted snapshot offset changed");
_Static_assert((sizeof(SafetyInputAssembly) % sizeof(uint64_t)) == 0UL,
               "input assembly size must preserve aligned tail overlap");
_Static_assert((sizeof(SafetyInputSnapshot) % sizeof(uint64_t)) == 0UL,
               "input snapshot size must preserve aligned tail overlap");
_Static_assert(offsetof(TestSafetyInputTailShiftedSnapshot, value) ==
                   (sizeof(SafetyInputAssembly) - sizeof(uint64_t)),
               "input tail-shifted snapshot offset changed");
_Static_assert(offsetof(TestSafetyInputTailShiftedAssembly, value) ==
                   (sizeof(SafetyInputSnapshot) - sizeof(uint64_t)),
               "input tail-shifted assembly offset changed");
_Static_assert(offsetof(TestSafetyInputShiftedAssembly, value) <
                   sizeof(SafetyInputSnapshot),
               "input shifted assembly must partially overlap snapshot");
_Static_assert(offsetof(TestSafetyInputShiftedSnapshot, value) <
                   sizeof(SafetyInputAssembly),
               "input shifted snapshot must partially overlap assembly");
_Static_assert(offsetof(TestSafetyInputAdjacentArena, snapshot) ==
                   sizeof(SafetyInputAssembly),
               "input adjacent objects must not overlap");
_Static_assert(offsetof(TestSafetyInputReverseAdjacentArena, assembly) ==
                   sizeof(SafetyInputSnapshot),
               "input reverse adjacent objects must not overlap");

/* 独立 216 字节规范化向量的 CRC32C known-answer，同时冻结 host 候选 ABI。 */
#define TEST_SAFETY_INPUT_VALID_CRC32C 0xBB4AC071UL

/* 返回失败源码行，便于无测试框架环境定位。 */
#define TEST_CHECK(condition_)             \
    do {                                   \
        if (!(condition_)) {               \
            return (uint32_t)__LINE__;     \
        }                                  \
    } while (0)

/* 验证有效输入的采样时刻、三路年龄、字段冻结和内容封印。 */
static uint32_t TestSafetyInput_ValidBuild(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot;

    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(snapshot.sensor_sample_time_ms == UINT64_C(990));
    TEST_CHECK(snapshot.sensor_effective_age_ms == 110U);
    TEST_CHECK(snapshot.position_age_ms == 105U);
    TEST_CHECK(snapshot.motion_age_ms == 98U);
    TEST_CHECK(snapshot.frequency_unit_contract_id ==
               SAFETY_INPUT_FREQUENCY_UNIT_HZ_X1000);
    TEST_CHECK(snapshot.position_raw_count == 5000);
    TEST_CHECK(snapshot.struct_size == 240U);
    TEST_CHECK(snapshot.content_crc32c ==
               TEST_SAFETY_INPUT_VALID_CRC32C);
    TEST_CHECK(snapshot.content_crc32c_inverse ==
               (~snapshot.content_crc32c));
    TEST_CHECK(SafetyInputSnapshot_IsValid(&snapshot));
    return 0U;
}

/* 验证空指针和失败路径均不留下可误用的部分输出。 */
static uint32_t TestSafetyInput_InvalidArgumentAndClear(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot;
    const uint8_t *bytes = (const uint8_t *)&snapshot;
    size_t index;

    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(SafetyInputSnapshot_Build(NULL, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_INVALID_ARGUMENT);
    for (index = 0U; index < sizeof(snapshot); index++) {
        TEST_CHECK(bytes[index] == 0U);
    }
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, NULL) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_INVALID_ARGUMENT);

    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    assembly.sensor.quality_ok = 0U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_VALUE_ERROR);
    for (index = 0U; index < sizeof(snapshot); index++) {
        TEST_CHECK(bytes[index] == 0U);
    }
    return 0U;
}

/* 验证构造入口在任何内容访问前拒绝精确及双向部分重叠。 */
static uint32_t TestSafetyInput_BuildOverlapGate(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputAssembly assembly_before;
    SafetyInputSnapshot snapshot;
    TestSafetyInputAdjacentArena adjacent;
    TestSafetyInputReverseAdjacentArena reverse_adjacent;
    TestSafetyInputOverlapArena arena;
    TestSafetyInputOverlapArena arena_before;

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.assembly, &assembly, sizeof(assembly));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetyInputSnapshot_Build(
                   &arena.assembly, &arena.snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    (void)memset(&arena, 0x5A, sizeof(arena));
    (void)memcpy(&arena.assembly, &assembly, sizeof(assembly));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetyInputSnapshot_Build(
                   &arena.assembly, &arena.shifted_snapshot.value) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    (void)memset(&arena, 0x3C, sizeof(arena));
    (void)memcpy(
        &arena.shifted_assembly.value, &assembly, sizeof(assembly));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetyInputSnapshot_Build(
                   &arena.shifted_assembly.value, &arena.snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    (void)memset(&arena, 0xC3, sizeof(arena));
    (void)memcpy(&arena.assembly, &assembly, sizeof(assembly));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetyInputSnapshot_Build(
                   &arena.assembly,
                   &arena.tail_shifted_snapshot.value) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    (void)memset(&arena, 0x3C, sizeof(arena));
    (void)memcpy(
        &arena.tail_shifted_assembly.value,
        &assembly,
        sizeof(assembly));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetyInputSnapshot_Build(
                   &arena.tail_shifted_assembly.value,
                   &arena.snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    adjacent.assembly = assembly;
    (void)memset(&adjacent.snapshot, 0xA5, sizeof(adjacent.snapshot));
    TEST_CHECK(SafetyInputSnapshot_Build(
                   &adjacent.assembly, &adjacent.snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyInputSnapshot_IsValid(&adjacent.snapshot));

    reverse_adjacent.assembly = assembly;
    (void)memset(
        &reverse_adjacent.snapshot,
        0xA5,
        sizeof(reverse_adjacent.snapshot));
    TEST_CHECK(SafetyInputSnapshot_Build(
                   &reverse_adjacent.assembly,
                   &reverse_adjacent.snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyInputSnapshot_IsValid(&reverse_adjacent.snapshot));

    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(SafetyInputSnapshot_Build(NULL, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(snapshot.schema_version == 0U);

    (void)memcpy(&assembly_before, &assembly, sizeof(assembly));
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, NULL) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(
                   &assembly,
                   &assembly_before,
                   sizeof(assembly)) == 0);
    return 0U;
}

/* 验证任一路 boot/session/time-domain 错配及身份终值均整体拒绝。 */
static uint32_t TestSafetyInput_IdentityGate(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot;

    assembly.sensor.time_domain_id++;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_IDENTITY_ERROR);
    assembly = SafetyTest_MakeInputAssembly();
    assembly.position.capture_epoch_id++;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_IDENTITY_ERROR);
    assembly = SafetyTest_MakeInputAssembly();
    assembly.motion.boot_incarnation_id++;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_IDENTITY_ERROR);
    assembly = SafetyTest_MakeInputAssembly();
    assembly.context.config_generation = UINT32_MAX;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_IDENTITY_ERROR);
    assembly = SafetyTest_MakeInputAssembly();
    assembly.context.safety_session_epoch_id = UINT64_MAX;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_IDENTITY_ERROR);
    return 0U;
}

/* 验证三路任一双读撕裂、零代次或耗尽代次均拒绝。 */
static uint32_t TestSafetyInput_GenerationGate(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot;

    assembly.sensor.generation_after++;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_SOURCE_TORN);
    assembly = SafetyTest_MakeInputAssembly();
    assembly.position.generation_before = 0U;
    assembly.position.generation_after = 0U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_SOURCE_TORN);
    assembly = SafetyTest_MakeInputAssembly();
    assembly.sensor.generation_before = UINT32_MAX - 1U;
    assembly.sensor.generation_after = UINT32_MAX - 1U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_SOURCE_TORN);
    assembly = SafetyTest_MakeInputAssembly();
    assembly.motion.generation_before = UINT32_MAX;
    assembly.motion.generation_after = UINT32_MAX;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_SOURCE_TORN);
    assembly = SafetyTest_MakeInputAssembly();
    assembly.sensor.sample_counter = UINT32_MAX - 1U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    return 0U;
}

/* 验证固定单位、receipt、位置和实际运动事实均按规范化值域验收。 */
static uint32_t TestSafetyInput_ValueGate(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot;

    assembly.sensor.frequency_unit_contract_id++;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_VALUE_ERROR);
    assembly = SafetyTest_MakeInputAssembly();
    assembly.sensor.value_receipt_tag = 0U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_VALUE_ERROR);
    assembly = SafetyTest_MakeInputAssembly();
    assembly.position.position_raw_count = 10001;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_VALUE_ERROR);
    assembly = SafetyTest_MakeInputAssembly();
    assembly.motion.actual_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_UP;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_VALUE_ERROR);
    assembly.motion.actual_speed_x100 = 201U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_VALUE_ERROR);
    assembly.motion.actual_speed_x100 = 200U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    return 0U;
}

/* 验证采样时刻下溢、帧时间倒退和组合早于任一来源均拒绝。 */
static uint32_t TestSafetyInput_TimeGate(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot;

    assembly.sensor.data_age_ms = 1001U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_TIME_ERROR);
    assembly = SafetyTest_MakeInputAssembly();
    assembly.sensor.rx_complete_time_ms = 999U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_TIME_ERROR);
    assembly = SafetyTest_MakeInputAssembly();
    assembly.context.assembled_at_ms = 1001U;
    assembly.motion.capture_time_ms = 1002U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_TIME_ERROR);
    return 0U;
}

/* 验证三路各自年龄边界采用包含上限并在超出一个单位时失败。 */
static uint32_t TestSafetyInput_AgeGate(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot;

    assembly.context.sensor_input_max_age_ms = 110U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    assembly.context.sensor_input_max_age_ms = 109U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_STALE);
    assembly = SafetyTest_MakeInputAssembly();
    assembly.context.position_max_age_ms = 104U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_STALE);
    assembly = SafetyTest_MakeInputAssembly();
    assembly.context.motion_max_age_ms = 97U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_STALE);
    return 0U;
}

/* 验证 sensor-position、sensor-motion 和 position-motion 三组偏斜都单独受限。 */
static uint32_t TestSafetyInput_AllPairSkewGate(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot;

    assembly.context.max_input_skew_ms = 4U;
    assembly.context.assembled_at_ms = UINT64_C(1090);
    assembly.motion.capture_time_ms = 992U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_SKEW);

    assembly = SafetyTest_MakeInputAssembly();
    assembly.context.max_input_skew_ms = 11U;
    assembly.position.capture_time_ms = 991U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_SKEW);

    assembly = SafetyTest_MakeInputAssembly();
    assembly.context.max_input_skew_ms = 6U;
    assembly.sensor.data_age_ms = 1U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_SKEW);
    return 0U;
}

/* 验证停稳后 PRESENT/ABSENT 两分支、严格后继时刻和半开截止时间。 */
static uint32_t TestSafetyInput_PostStopBarrier(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot;

    assembly.context.post_stop.required = 1U;
    assembly.context.post_stop.counter_present = 1U;
    assembly.context.post_stop.barrier_sample_counter = 40U;
    assembly.context.post_stop.stop_receipt_tag = 106U;
    assembly.context.post_stop.stop_confirmed_at_ms = UINT64_C(980);
    assembly.context.post_stop.input_deadline_ms = UINT64_C(1101);
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);

    assembly.context.post_stop.barrier_sample_counter = 41U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_POST_STOP_REJECTED);
    assembly = SafetyTest_MakeInputAssembly();
    assembly.context.post_stop.required = 1U;
    assembly.context.post_stop.counter_present = 0U;
    assembly.context.post_stop.barrier_sample_counter = 0U;
    assembly.context.post_stop.stop_receipt_tag = 106U;
    assembly.context.post_stop.stop_confirmed_at_ms = UINT64_C(980);
    assembly.context.post_stop.input_deadline_ms = UINT64_C(1101);
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);

    assembly.context.post_stop.barrier_sample_counter = 1U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_POST_STOP_REJECTED);
    assembly = SafetyTest_MakeInputAssembly();
    assembly.context.post_stop.required = 1U;
    assembly.context.post_stop.stop_receipt_tag = 106U;
    assembly.context.post_stop.stop_confirmed_at_ms = UINT64_C(990);
    assembly.context.post_stop.input_deadline_ms = UINT64_C(1101);
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_POST_STOP_REJECTED);
    assembly.context.post_stop.stop_confirmed_at_ms = UINT64_C(980);
    assembly.context.post_stop.input_deadline_ms = UINT64_C(1100);
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_POST_STOP_REJECTED);
    return 0U;
}

/* 验证未启用屏障的陈旧字段、CRC反码和任一冻结字段损坏均不可接受。 */
static uint32_t TestSafetyInput_CanonicalAndIntegrity(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot;

    assembly.context.post_stop.stop_receipt_tag = 1U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_POST_STOP_REJECTED);
    assembly = SafetyTest_MakeInputAssembly();
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    snapshot.position_raw_count++;
    TEST_CHECK(!SafetyInputSnapshot_IsValid(&snapshot));
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    snapshot.content_crc32c_inverse ^= 1UL;
    TEST_CHECK(!SafetyInputSnapshot_IsValid(&snapshot));
    TEST_CHECK(!SafetyInputSnapshot_IsValid(NULL));
    return 0U;
}

/* 依次执行全部纯函数用例；返回首个失败源码行。 */
int main(void)
{
    uint32_t result;

    result = TestSafetyInput_ValidBuild();
    if (result == 0U) {
        result = TestSafetyInput_InvalidArgumentAndClear();
    }
    if (result == 0U) {
        result = TestSafetyInput_BuildOverlapGate();
    }
    if (result == 0U) {
        result = TestSafetyInput_IdentityGate();
    }
    if (result == 0U) {
        result = TestSafetyInput_GenerationGate();
    }
    if (result == 0U) {
        result = TestSafetyInput_ValueGate();
    }
    if (result == 0U) {
        result = TestSafetyInput_TimeGate();
    }
    if (result == 0U) {
        result = TestSafetyInput_AgeGate();
    }
    if (result == 0U) {
        result = TestSafetyInput_AllPairSkewGate();
    }
    if (result == 0U) {
        result = TestSafetyInput_PostStopBarrier();
    }
    if (result == 0U) {
        result = TestSafetyInput_CanonicalAndIntegrity();
    }

    return (result == 0U) ? 0 : (int)result;
}
