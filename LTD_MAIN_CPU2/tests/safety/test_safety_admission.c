/*
 * 测试职责：从真实 SensorSafe Profile 注册表读取编译后的生产准入值。
 * 执行边界：只链接纯 Profile 与 CRC 源码，不访问 MCU 外设或产品运行入口。
 * 失败策略：任一内置契约非零准入或可通过生产校验时立即返回失败。
 */
#include "Profiles/sensor_safe_profile.h"

#include <stddef.h>
#include <stdint.h>

#define TEST_SAFETY_ADMISSION_EXPECTED_CONTRACTS 2U

/*
 * 函数用途：枚举真实注册表并证明全部候选契约保持生产关闭。
 * 调用场景：候选核心主机门禁编译并运行本文件。
 * 关键约束：检查编译后的结构字段，不依赖源文本拼写或注释内容。
 */
int main(void)
{
    const SensorSafeProfileContract *contracts;
    size_t contract_count = 0U;
    size_t index;

    contracts = SensorSafeProfile_GetRegistry(&contract_count);
    if ((contracts == NULL) ||
        (contract_count != TEST_SAFETY_ADMISSION_EXPECTED_CONTRACTS)) {
        return 1;
    }

    for (index = 0U; index < contract_count; index++) {
        if ((contracts[index].production_admitted != 0U) ||
            (SensorSafeProfile_ValidateContract(&contracts[index], 1U) !=
             SENSOR_SAFE_PROFILE_NOT_ADMITTED)) {
            return 1;
        }
    }

    return 0;
}
