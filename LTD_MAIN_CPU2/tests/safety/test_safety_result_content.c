/*
 * 测试职责：验证候选结果内容完整复制复合输入、双层封印、失败清零和无发布语义。
 * 执行边界：仅使用内存值向量，不接运行核、普通测量、seqlock、result gate 或 MCU 外设。
 */
#include "safety_test_value_helpers.h"
#include "safety_result_content_internal.h"
#include "safety_test_input_fixture.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* SRCC 固定序列的 CRC32C known-answer，同时冻结候选 host ABI。 */
#define TEST_SAFETY_RESULT_CONTENT_VALID_CRC32C 0x193E6B7CUL
#define TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH 7UL

/* 返回失败源码行，便于无测试框架环境定位。 */
#define TEST_CHECK(condition_)             \
    do {                                   \
        if (!(condition_)) {               \
            return (uint32_t)__LINE__;     \
        }                                  \
    } while (0)

/* 检查失败输出是否完整清零。 */
static bool TestSafetyResultContent_IsZero(
    const SafetyResultContent *candidate)
{
    return SafetyTest_AreBytesZero((const unsigned char *)candidate, sizeof(*candidate));
}

/* 验证完整字节复制、固定 CRC、别名输入和构造后独立性。 */
static uint32_t TestSafetyResultContent_ValidBuild(void)
{
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input;
    SafetyResultContent candidate;

    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH,
                   &candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    TEST_CHECK(candidate.schema_version ==
               SAFETY_RESULT_CONTENT_SCHEMA_VERSION);
    TEST_CHECK(candidate.struct_size ==
               SAFETY_RESULT_CONTENT_STRUCT_SIZE);
    TEST_CHECK(sizeof(candidate) ==
               SAFETY_RESULT_CONTENT_STRUCT_SIZE);
    TEST_CHECK(candidate.closed_gate_epoch ==
               TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH);
    TEST_CHECK(candidate.reserved_zero == 0U);
    TEST_CHECK(memcmp(
                   &candidate.source_input,
                   &source_input,
                   sizeof(source_input)) == 0);
    TEST_CHECK(candidate.content_crc32c ==
               TEST_SAFETY_RESULT_CONTENT_VALID_CRC32C);
    TEST_CHECK(candidate.content_crc32c_inverse ==
               (~candidate.content_crc32c));
    TEST_CHECK(SafetyResultContent_IsValid(&candidate));

    source_input.position_raw_count++;
    TEST_CHECK(SafetyResultContent_IsValid(&candidate));
    TEST_CHECK(candidate.source_input.position_raw_count == 5000);

    TEST_CHECK(SafetyResultContent_Build(
                   &candidate.source_input,
                   candidate.closed_gate_epoch,
                   &candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    TEST_CHECK(SafetyResultContent_IsValid(&candidate));
    TEST_CHECK(candidate.source_input.position_raw_count == 5000);
    return 0U;
}

/* 验证空指针和无效复合输入均被拒绝且不留下部分候选。 */
static uint32_t TestSafetyResultContent_InvalidSourceAndClear(void)
{
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input;
    SafetyResultContent candidate;

    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH,
                   NULL) ==
               SAFETY_RESULT_CONTENT_RESULT_INVALID_ARGUMENT);

    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetyResultContent_Build(
                   NULL,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH,
                   &candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultContent_IsZero(&candidate));

    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   0U,
                   &candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_SOURCE_INVALID);
    TEST_CHECK(TestSafetyResultContent_IsZero(&candidate));

    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   SAFETY_RESULT_CLOSED_GATE_EPOCH_MAX_NORMAL + 1U,
                   &candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_SOURCE_INVALID);
    TEST_CHECK(TestSafetyResultContent_IsZero(&candidate));

    source_input.frequency_hz_x1000++;
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH,
                   &candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_SOURCE_INVALID);
    TEST_CHECK(TestSafetyResultContent_IsZero(&candidate));
    return 0U;
}

/* 验证外层元数据、外层封印和任一内嵌内容损坏均不可接受。 */
static uint32_t TestSafetyResultContent_Integrity(void)
{
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input;
    SafetyResultContent candidate;

    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH,
                   &candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    candidate.closed_gate_epoch++;
    TEST_CHECK(!SafetyResultContent_IsValid(&candidate));

    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH,
                   &candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    candidate.reserved_zero = 1U;
    TEST_CHECK(!SafetyResultContent_IsValid(&candidate));

    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH,
                   &candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    candidate.schema_version++;
    TEST_CHECK(!SafetyResultContent_IsValid(&candidate));

    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH,
                   &candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    candidate.struct_size--;
    TEST_CHECK(!SafetyResultContent_IsValid(&candidate));

    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH,
                   &candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    candidate.content_crc32c_inverse ^= 1UL;
    TEST_CHECK(!SafetyResultContent_IsValid(&candidate));

    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH,
                   &candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    candidate.content_crc32c ^= 1UL;
    candidate.content_crc32c_inverse = ~candidate.content_crc32c;
    TEST_CHECK(!SafetyResultContent_IsValid(&candidate));

    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH,
                   &candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    candidate.source_input.position_raw_count++;
    TEST_CHECK(!SafetyResultContent_IsValid(&candidate));

    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH,
                   &candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    candidate.source_input.content_crc32c ^= 1UL;
    TEST_CHECK(!SafetyResultContent_IsValid(&candidate));
    TEST_CHECK(!SafetyResultContent_IsValid(NULL));
    return 0U;
}

/*
 * 验证 moving 输入仍只是可封装内容，防止把该 API 误写成稳定性或发布准入判断。
 */
static uint32_t TestSafetyResultContent_NoStabilityClaim(void)
{
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input;
    SafetyResultContent candidate;

    assembly.motion.actual_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_UP;
    assembly.motion.actual_speed_x100 = 100U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH,
                   &candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    TEST_CHECK(candidate.source_input.motion_direction ==
               (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_UP);
    TEST_CHECK(SafetyResultContent_IsValid(&candidate));
    return 0U;
}

/* 验证完整 int32 原始计数原样保留，不执行缩放、钳位或工程量转换。 */
static uint32_t TestSafetyResultContent_RawPositionExtremes(void)
{
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input;
    SafetyResultContent candidate;

    assembly.context.position_min_raw_count = INT32_MIN;
    assembly.context.position_max_raw_count = INT32_MAX;
    assembly.position.position_raw_count = INT32_MIN;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH,
                   &candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    TEST_CHECK(candidate.source_input.position_raw_count == INT32_MIN);

    assembly.position.position_raw_count = INT32_MAX;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH,
                   &candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    TEST_CHECK(candidate.source_input.position_raw_count == INT32_MAX);
    TEST_CHECK(SafetyResultContent_IsValid(&candidate));
    return 0U;
}

/* 验证不同会话、配置和样本身份字段完整保留，不发生字段混合。 */
static uint32_t TestSafetyResultContent_IdentityFieldsPreserved(void)
{
    SafetyInputAssembly first =
        SafetyTest_MakeInputAssembly();
    SafetyInputAssembly second = first;
    SafetyInputSnapshot first_input;
    SafetyInputSnapshot second_input;
    SafetyResultContent first_candidate;
    SafetyResultContent second_candidate;

    second.context.safety_session_epoch_id++;
    second.context.config_generation++;
    second.sensor.capture_epoch_id = second.context.safety_session_epoch_id;
    second.sensor.sample_counter++;
    second.position.capture_epoch_id = second.context.safety_session_epoch_id;
    second.motion.capture_epoch_id = second.context.safety_session_epoch_id;

    TEST_CHECK(SafetyInputSnapshot_Build(&first, &first_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyInputSnapshot_Build(&second, &second_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyResultContent_Build(
                   &first_input,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH,
                   &first_candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    TEST_CHECK(SafetyResultContent_Build(
                   &second_input,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH,
                   &second_candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    TEST_CHECK(first_candidate.source_input.safety_session_epoch_id ==
               first.context.safety_session_epoch_id);
    TEST_CHECK(second_candidate.source_input.safety_session_epoch_id ==
               second.context.safety_session_epoch_id);
    TEST_CHECK(first_candidate.source_input.config_generation ==
               first.context.config_generation);
    TEST_CHECK(second_candidate.source_input.config_generation ==
               second.context.config_generation);
    TEST_CHECK(first_candidate.source_input.sensor_sample_counter ==
               first.sensor.sample_counter);
    TEST_CHECK(second_candidate.source_input.sensor_sample_counter ==
               second.sensor.sample_counter);
    TEST_CHECK(memcmp(
                   &first_candidate,
                   &second_candidate,
                   sizeof(first_candidate)) != 0);
    TEST_CHECK(SafetyResultContent_IsValid(&first_candidate));
    TEST_CHECK(SafetyResultContent_IsValid(&second_candidate));
    return 0U;
}

/* 验证相同来源在不同关闭门代次下得到不同封印，且普通最大代次仍可构造。 */
static uint32_t TestSafetyResultContent_ClosedGateEpochBinding(void)
{
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input;
    SafetyResultContent first_candidate;
    SafetyResultContent second_candidate;

    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH,
                   &first_candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH + 1U,
                   &second_candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    TEST_CHECK(memcmp(
                   &first_candidate.source_input,
                   &second_candidate.source_input,
                   sizeof(source_input)) == 0);
    TEST_CHECK(first_candidate.closed_gate_epoch !=
               second_candidate.closed_gate_epoch);
    TEST_CHECK(first_candidate.content_crc32c !=
               second_candidate.content_crc32c);
    TEST_CHECK(memcmp(
                   &first_candidate,
                   &second_candidate,
                   sizeof(first_candidate)) != 0);

    TEST_CHECK(SafetyResultContent_Build(
                   &source_input,
                   SAFETY_RESULT_CLOSED_GATE_EPOCH_MAX_NORMAL,
                   &second_candidate) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    TEST_CHECK(second_candidate.closed_gate_epoch ==
               SAFETY_RESULT_CLOSED_GATE_EPOCH_MAX_NORMAL);
    TEST_CHECK(SafetyResultContent_IsValid(&first_candidate));
    TEST_CHECK(SafetyResultContent_IsValid(&second_candidate));
    return 0U;
}

/* 依次执行全部候选内容用例；返回首个失败源码行。 */
int main(void)
{
    uint32_t result;

    result = TestSafetyResultContent_ValidBuild();
    if (result == 0U) {
        result = TestSafetyResultContent_InvalidSourceAndClear();
    }
    if (result == 0U) {
        result = TestSafetyResultContent_Integrity();
    }
    if (result == 0U) {
        result = TestSafetyResultContent_NoStabilityClaim();
    }
    if (result == 0U) {
        result = TestSafetyResultContent_RawPositionExtremes();
    }
    if (result == 0U) {
        result = TestSafetyResultContent_IdentityFieldsPreserved();
    }
    if (result == 0U) {
        result = TestSafetyResultContent_ClosedGateEpochBinding();
    }

    return (result == 0U) ? 0 : (int)result;
}
