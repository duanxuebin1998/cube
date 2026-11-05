/**
 * @file service_debug_storage.c
 * @brief CPU2 参数与编码器 FRAM 双备份维护测试。
 */

#include "service_debug_internal.h"
#include "encoder.h"
#include "error_log.h"
#include "system_parameter.h"
#include <mb85rs2m.h>

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
/* 维护提示尽力输出；输出返回值不参与动作或故障判断。 */

#define TEST_ENCODER_SLOT_SIZE  (0x40u) /* 测试编码器参数 A/B 分区占用的 FRAM 字节数。 */
#define TEST_ENCODER_A_ADDRESS   FRAM_ANGLE_ADDRESS /* 测试编码器参数 A 分区 FRAM 起始地址。 */
#define TEST_ENCODER_B_ADDRESS   (TEST_ENCODER_A_ADDRESS + TEST_ENCODER_SLOT_SIZE) /* 测试编码器参数 B 分区 FRAM 起始地址。 */

/*
 * 函数用途：确认维护事务及归还结果，避免在恢复或归还失败后报告整次完成。
 * 调用场景：两个复合存储测试的统一出口；所有备份恢复先于本函数。
 * 关键约束：只补充尚为空的业务错误，保持原PRIMASK；日志在临界区外打印。
 */
static bool DebugStorage_EndMutation(SafetyOutputAccessLease mutation, uint32_t operation_result)
{
    const SafetyOutputAccessResult released = DeviceParams_EndMutation(mutation);
    uint32_t primask;

    if ((released == SAFETY_OUTPUT_ACCESS_RELEASED) && (operation_result == (uint32_t)NO_ERROR)) {
        (void)printf("存储维护\t原参数恢复及事务收尾已完成，校验结论见各分项记录\r\n");
        return true;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    if (g_measurement.device_status.error_code == (uint32_t)NO_ERROR) {
        g_measurement.device_status.error_code =
            (operation_result != (uint32_t)NO_ERROR) ? operation_result : (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    __set_PRIMASK(primask);
    (void)printf("存储维护收尾\t操作返回=0x%08lX\t事务归还返回=%lu\r\n",
        (uint32_t)operation_result, (uint32_t)released);
    (void)printf("错误\t阶段：错误报警\t模块：参数\t操作：参数维护收尾\t原因：参数维护未完成或事务归还未确认\t错误码：0x%08lX\t后续：保持原故障处理\r\n",
        (uint32_t)g_measurement.device_status.error_code);
    return false;
}

/**
 * @brief 写入测试罐高并回读校验设备参数存储，最后恢复原始参数。
 *
 * @note 该维护测试会真实写入 FRAM 参数区两次；仅允许在受控测试环境执行，中途掉电可能使测试值保留到下次启动。
 */
void Test_Params_Storage(void) {
	/* 备份原始参数 */
	DeviceParameters original;
	uint32_t operation_result = (uint32_t)NO_ERROR;
	SafetyOutputAccessLease mutation = DeviceParams_BeginMutation();

    if (mutation.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        (void)printf("参数存储维护当前不可用\t登记返回=%lu\r\n", (uint32_t)mutation.result);
        return;
    }
    original = g_deviceParams;

	/* 测试写读校验 */
	g_deviceParams.tankHeight = 1234; /* 测试数据 */
    operation_result = DeviceParams_SaveInMutation(mutation);
    /* 首次保存成功才回读；恢复、再次保存与归还始终按原顺序执行。 */
    if (operation_result == (uint32_t)NO_ERROR) {
        DeviceParamLoadResult load_result = DeviceParams_LoadInMutation(mutation);
        if (load_result == DEVICE_PARAM_LOAD_SUCCESS) {
            if (g_deviceParams.tankHeight != 1234U) {
                /* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("数据加载失败");
                /* 数据验证失败处理 */
            } else {
                (void)printf("数据加载成功: tankHeight = %lu", g_deviceParams.tankHeight);
            }
        } else if (load_result == DEVICE_PARAM_LOAD_BUSY) {
            (void)printf("参数装载仲裁忙，请稍后重试");
        } else {
            (void)printf("CRC校验失败");
        }
    }

	/* 恢复原始参数 */
	g_deviceParams = original;
    if (DeviceParams_SaveInMutation(mutation) != (uint32_t)NO_ERROR) {
        operation_result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    (void)DebugStorage_EndMutation(mutation, operation_result);
}

/**
 * @brief 验证参数区和编码器位置区的 FRAM A/B 双备份回退与全损坏报错逻辑。
 *
 * 测试开始时完整备份参数 A/B 分区、编码器 A/B 测试分区以及当前 g_deviceParams，随后通过破坏 magic 字段模拟单分区和双分区损坏。
 * 参数区分别验证 A 损坏时能回退到 B，以及 A/B 均损坏时必须返回 PARAM_UNINITIALIZED；编码器区分别验证 A 损坏时能从 B 恢复，以及 A/B 均损坏时必须发布
 * ENCODER_POWERON_FAIL。
 * 参数测试后恢复两个原始分区并重新保存当前参数，编码器测试后恢复两个原始分区并重新初始化编码器；每个用例只通过打印报告结果，不返回汇总状态。
 *
 * @note 该测试会真实改写 FRAM；若测试在恢复步骤前掉电或被复位，参数区或编码器位置区可能保持故意制造的损坏状态，只能在可恢复的维护环境执行。
 */
void Test_ParamEncoder_AB_Backup(void)
{
    DeviceParameters param_backup;
    SafetyOutputAccessLease mutation = DeviceParams_BeginMutation();
    uint32_t operation_result = (uint32_t)NO_ERROR;
    bool param_changed = false;
    bool encoder_changed = false;
    DeviceParamLoadResult load_result;
    bool load_failed_uninitialized = false;
    int_fast32_t continue_param_tests = 1;
    /* FRAM 参数区与编码器测试区 A/B 双分区的原始备份缓冲；故障注入结束后按原字节恢复，避免测试破坏现场持久数据。 */
    uint8_t param_a_raw[sizeof(DeviceParameters)] = {0};
    uint8_t param_b_raw[sizeof(DeviceParameters)] = {0};

    uint8_t encoder_a_raw[TEST_ENCODER_SLOT_SIZE] = {0};
    uint8_t encoder_b_raw[TEST_ENCODER_SLOT_SIZE] = {0};

    const uint32_t param_magic_offset = (uint32_t)offsetof(DeviceParameters, magic);

    if (mutation.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        (void)printf("双备份维护当前不可用\t登记返回=%lu\r\n", (uint32_t)mutation.result);
        return;
    }
    param_backup = g_deviceParams;

    ReadMultiData(param_a_raw, (int32_t)FRAM_PARAM_A_ADDRESS, sizeof(param_a_raw));
    ReadMultiData(param_b_raw, (int32_t)FRAM_PARAM_B_ADDRESS, sizeof(param_b_raw));
    ReadMultiData(encoder_a_raw, (int32_t)TEST_ENCODER_A_ADDRESS, TEST_ENCODER_SLOT_SIZE);
    ReadMultiData(encoder_b_raw, (int32_t)TEST_ENCODER_B_ADDRESS, TEST_ENCODER_SLOT_SIZE);

    (void)printf("\r\n===== AB双备份回退测试开始 =====\r\n");

    if (!DeviceParams_IsMutationActive(mutation)) {
        operation_result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    /* 租约失效只停止后续故障注入，原始备份恢复仍在门控外执行。 */
    if (operation_result == (uint32_t)NO_ERROR) {
        param_changed = true;
        /* Case-1: 参数A损坏，读取应回退到B */
        g_measurement.device_status.error_code = (uint32_t)NO_ERROR;
        WriteSingleData(0u, FRAM_PARAM_A_ADDRESS + param_magic_offset);

        load_result = DeviceParams_LoadInMutation(mutation);
        if (load_result == DEVICE_PARAM_LOAD_SUCCESS) {
            (void)printf("[通过] 参数区: A损坏后已回退到B\r\n");
        } else if (load_result == DEVICE_PARAM_LOAD_BUSY) {
            (void)printf("[中止] 参数区: 装载仲裁忙，停止后续故障注入并恢复备份\r\n");
            continue_param_tests = 0;
        } else {
            (void)printf("[失败] 参数区: A损坏后未能回退到B\r\n");
        }

        /* Case-2: 参数A/B魔术字都损坏，读取应判定为参数未初始化 */
        if (!DeviceParams_IsMutationActive(mutation)) {
            operation_result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
        }
    }

    if ((operation_result == (uint32_t)NO_ERROR) && (continue_param_tests != 0)) {
        g_measurement.device_status.error_code = (uint32_t)NO_ERROR;
        WriteSingleData(0u, FRAM_PARAM_A_ADDRESS + param_magic_offset);
        if (!DeviceParams_IsMutationActive(mutation)) {
            operation_result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
        } else {
            WriteSingleData(0u, FRAM_PARAM_B_ADDRESS + param_magic_offset);

            load_result = DeviceParams_LoadInMutation(mutation);
            if (load_result == DEVICE_PARAM_LOAD_FAILED) {
                load_failed_uninitialized =
                    (g_measurement.device_status.error_code == (uint32_t)PARAM_UNINITIALIZED);
            }
            if (load_failed_uninitialized) {
                (void)printf("[通过] 参数区: A/B魔术字都损坏时已报错 PARAM_UNINITIALIZED\r\n");
            } else if (load_result == DEVICE_PARAM_LOAD_BUSY) {
                (void)printf("[中止] 参数区: 装载仲裁忙，立即恢复备份\r\n");
            } else {
                (void)printf("[失败] 参数区: A/B都损坏时报错不符合预期, 错误码：0x%08lX\r\n",
                       (uint32_t)g_measurement.device_status.error_code);
            }
        }
    }

    /* 仅恢复已经开始故障注入的区域，未修改的备份不回写。 */
    if (param_changed) {
        WriteMultiData(param_a_raw, (int32_t)FRAM_PARAM_A_ADDRESS, sizeof(param_a_raw));
        WriteMultiData(param_b_raw, (int32_t)FRAM_PARAM_B_ADDRESS, sizeof(param_b_raw));
        g_deviceParams = param_backup;
        if (DeviceParams_SaveInMutation(mutation) != (uint32_t)NO_ERROR) {
            operation_result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
        }
    }
    if (operation_result == (uint32_t)NO_ERROR) {
        if (!DeviceParams_IsMutationActive(mutation)) {
            operation_result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
        }
    }
    if (operation_result != (uint32_t)NO_ERROR) {
        operation_result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    } else {
        encoder_changed = true;
        /* Case-3: 编码A损坏，初始化应回退到B */
        g_measurement.device_status.error_code = (uint32_t)NO_ERROR;
        WriteSingleData(0u, TEST_ENCODER_A_ADDRESS);
        (void)Initialize_Encoder();

        if (g_measurement.device_status.error_code != (uint32_t)ENCODER_POWERON_FAIL) {
            (void)printf("[通过] 编码区: A损坏后已回退到B\r\n");
        } else {
            (void)printf("[失败] 编码区: A损坏后未能回退到B\r\n");
        }

        if (!DeviceParams_IsMutationActive(mutation)) {
            operation_result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
        } else {
            /* Case-4: 编码A/B都损坏，应报错 */
            g_measurement.device_status.error_code = (uint32_t)NO_ERROR;
            WriteSingleData(0u, TEST_ENCODER_A_ADDRESS);
            if (!DeviceParams_IsMutationActive(mutation)) {
                operation_result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
            } else {
                WriteSingleData(0u, TEST_ENCODER_B_ADDRESS);
                (void)Initialize_Encoder();

                if (g_measurement.device_status.error_code == (uint32_t)ENCODER_POWERON_FAIL) {
                    (void)printf("[通过] 编码区: A/B都损坏时已报错 ENCODER_POWERON_FAIL\r\n");
                } else {
                    (void)printf("[失败] 编码区: A/B都损坏时报错不符合预期, 错误码：0x%08lX\r\n",
                           (uint32_t)g_measurement.device_status.error_code);
                }
            }
        }
    }

    /* 只恢复已注入的编码区域，归还后才允许报告整段结束。 */
    if (encoder_changed) {
        WriteMultiData(encoder_a_raw, (int32_t)TEST_ENCODER_A_ADDRESS, TEST_ENCODER_SLOT_SIZE);
        WriteMultiData(encoder_b_raw, (int32_t)TEST_ENCODER_B_ADDRESS, TEST_ENCODER_SLOT_SIZE);
        (void)Initialize_Encoder();
    }
    if (!DebugStorage_EndMutation(mutation, operation_result)) {
        return;
    }

    (void)printf("===== AB双备份回退测试结束 =====\r\n\r\n");
}
