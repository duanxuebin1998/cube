/*
 * 测试职责：验证界位安全测量运行核的正常控制、退出和失败关闭时序。
 * 执行边界：本文件是纯主机测试，不访问 HAL、协议端口、存储或真实电机。
 */
#include "safety_test_runtime_fixture.h"
#include "safety_runtime_internal.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* 验证共享运行配置校验器覆盖全部纯值不变量和两个闭区间边界。 */
static uint32_t TestSafetyRuntime_ConfigValidator(void)
{
    SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();

    if (SafetyRuntime_IsConfigValid(&config) == 0U) {
        return 1U;
    }

    config = SafetyTest_MakeRuntimeConfig();
    config.fixed_frequency.target_frequency_hz_x1000 = 0U;
    if (SafetyRuntime_IsConfigValid(&config) != 0U) {
        return 1U;
    }
    config = SafetyTest_MakeRuntimeConfig();
    config.action_timeout_ms = 0U;
    if (SafetyRuntime_IsConfigValid(&config) != 0U) {
        return 1U;
    }
    config = SafetyTest_MakeRuntimeConfig();
    config.sample_timeout_ms = 0U;
    if (SafetyRuntime_IsConfigValid(&config) != 0U) {
        return 1U;
    }
    config = SafetyTest_MakeRuntimeConfig();
    config.result_timeout_ms = 0U;
    if (SafetyRuntime_IsConfigValid(&config) != 0U) {
        return 1U;
    }
    config = SafetyTest_MakeRuntimeConfig();
    config.maximum_sample_age_ms = 0U;
    if (SafetyRuntime_IsConfigValid(&config) != 0U) {
        return 1U;
    }
    config = SafetyTest_MakeRuntimeConfig();
    config.maximum_sample_counter_delta = 0U;
    if (SafetyRuntime_IsConfigValid(&config) != 0U) {
        return 1U;
    }
    config = SafetyTest_MakeRuntimeConfig();
    config.maximum_sample_age_ms = config.sample_timeout_ms + 1U;
    if (SafetyRuntime_IsConfigValid(&config) != 0U) {
        return 1U;
    }
    config = SafetyTest_MakeRuntimeConfig();
    config.maximum_position_01mm = config.minimum_position_01mm;
    if (SafetyRuntime_IsConfigValid(&config) != 0U) {
        return 1U;
    }
    config = SafetyTest_MakeRuntimeConfig();
    config.minimum_position_01mm = config.maximum_position_01mm + 1;
    if (SafetyRuntime_IsConfigValid(&config) != 0U) {
        return 1U;
    }

    config = SafetyTest_MakeRuntimeConfig();
    config.maximum_sample_age_ms = config.sample_timeout_ms;
    if (SafetyRuntime_IsConfigValid(&config) == 0U) {
        return 1U;
    }
    config = SafetyTest_MakeRuntimeConfig();
    config.maximum_position_01mm = config.minimum_position_01mm + 1;
    if (SafetyRuntime_IsConfigValid(&config) == 0U) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：构造字段归零且带类型和时刻的单一测试事件。
 * 调用场景：各测试按时序补充样本或回执字段前调用。
 * 关键约束：未使用字段保持零，避免旧事件载荷污染当前断言。
 */
static SafetyRuntimeEvent TestSafetyRuntime_MakeEvent(
    SafetyRuntimeEventType type,
    uint64_t now_ms)
{
    SafetyRuntimeEvent event = {0};

    event.type = type;
    event.now_ms = now_ms;
    return event;
}

/* 为部分重叠测试提供保持目标类型自然对齐的正偏移运行对象。 */
typedef struct {
    uint64_t prefix;
    SafetyRuntime value;
} TestRuntimeShiftedRuntime;

/* 为部分重叠测试提供保持目标类型自然对齐的正偏移事件对象。 */
typedef struct {
    uint64_t prefix;
    SafetyRuntimeEvent value;
} TestRuntimeShiftedEvent;

/* 为部分重叠测试提供保持目标类型自然对齐的正偏移动作对象。 */
typedef struct {
    uint64_t prefix;
    SafetyRuntimeAction value;
} TestRuntimeShiftedAction;

/* 为部分重叠测试提供保持目标类型自然对齐的正偏移观测对象。 */
typedef struct {
    uint64_t prefix;
    SafetyRuntimeTickObservation value;
} TestRuntimeShiftedObservation;

/*
 * 四参数重叠测试共用的带类型存储；函数不得读取被拒绝布局的成员值。
 * MISRA C:2012 Rule 19.2 偏离候选：union 仅用于主机测试构造重叠对象，
 * 不进入产品编译；正式合规声明前仍须纳入项目偏离审批。
 */
typedef union {
    SafetyRuntime runtime;
    SafetyRuntimeEvent event;
    SafetyRuntimeAction action;
    SafetyRuntimeTickObservation observation;
    TestRuntimeShiftedRuntime shifted_runtime;
    TestRuntimeShiftedEvent shifted_event;
    TestRuntimeShiftedAction shifted_action;
    TestRuntimeShiftedObservation shifted_observation;
    uint64_t alignment;
} TestRuntimeAliasArena;

/* 保存重叠存储和其余独立参数，便于逐字节验证事务前置拒绝。 */
typedef struct {
    SafetyRuntime current_runtime;
    SafetyRuntimeEvent event;
    SafetyRuntime next_runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeTickObservation observation;
    TestRuntimeAliasArena alias_arena;
} TestRuntimeAliasContext;

/* Tick 四参数形成的六个无序对象对。 */
typedef enum {
    TEST_RUNTIME_ALIAS_CURRENT_EVENT = 0,
    TEST_RUNTIME_ALIAS_CURRENT_NEXT,
    TEST_RUNTIME_ALIAS_CURRENT_ACTION,
    TEST_RUNTIME_ALIAS_EVENT_NEXT,
    TEST_RUNTIME_ALIAS_EVENT_ACTION,
    TEST_RUNTIME_ALIAS_NEXT_ACTION
} TestRuntimeAliasPair;

/* 每个对象对的精确重叠和两个有向部分重叠布局。 */
typedef enum {
    TEST_RUNTIME_ALIAS_EXACT = 0,
    TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST,
    TEST_RUNTIME_ALIAS_FIRST_STARTS_INSIDE_SECOND
} TestRuntimeAliasLayout;

typedef struct {
    TestRuntimeAliasPair pair;
    TestRuntimeAliasLayout layout;
} TestRuntimeAliasCase;

/* 五参数入口中观测对象与其余四个对象形成的四个无序对象对。 */
typedef enum {
    TEST_RUNTIME_OBS_ALIAS_CURRENT = 0,
    TEST_RUNTIME_OBS_ALIAS_EVENT,
    TEST_RUNTIME_OBS_ALIAS_NEXT,
    TEST_RUNTIME_OBS_ALIAS_ACTION
} TestRuntimeObservationAliasPair;

typedef struct {
    TestRuntimeObservationAliasPair pair;
    TestRuntimeAliasLayout layout;
} TestRuntimeObservationAliasCase;

#define TEST_RUNTIME_ALIAS_PAIR_COUNT (6U)
#define TEST_RUNTIME_ALIAS_LAYOUT_COUNT (3U)
#define TEST_RUNTIME_ALIAS_REJECTED_CASE_COUNT (17U)
#define TEST_RUNTIME_ALIAS_REJECTED_LAYOUT_MASK (0x0003FFF7UL)

_Static_assert(
    (offsetof(TestRuntimeShiftedRuntime, value) > 0U) &&
        (offsetof(TestRuntimeShiftedRuntime, value) <
         sizeof(SafetyRuntime)) &&
        (offsetof(TestRuntimeShiftedRuntime, value) <
         sizeof(SafetyRuntimeEvent)) &&
        (offsetof(TestRuntimeShiftedRuntime, value) <
         sizeof(SafetyRuntimeAction)),
    "shifted runtime must start inside runtime, event and action objects");
_Static_assert(
    (offsetof(TestRuntimeShiftedEvent, value) > 0U) &&
        (offsetof(TestRuntimeShiftedEvent, value) <
         sizeof(SafetyRuntime)) &&
        (offsetof(TestRuntimeShiftedEvent, value) <
         sizeof(SafetyRuntimeAction)),
    "shifted event must start inside runtime and action objects");
_Static_assert(
    (offsetof(TestRuntimeShiftedAction, value) > 0U) &&
        (offsetof(TestRuntimeShiftedAction, value) <
         sizeof(SafetyRuntime)) &&
        (offsetof(TestRuntimeShiftedAction, value) <
         sizeof(SafetyRuntimeEvent)),
    "shifted action must start inside runtime and event objects");
_Static_assert(
    (offsetof(TestRuntimeShiftedObservation, value) > 0U) &&
        (offsetof(TestRuntimeShiftedObservation, value) <
         sizeof(SafetyRuntime)) &&
        (offsetof(TestRuntimeShiftedObservation, value) <
         sizeof(SafetyRuntimeEvent)) &&
        (offsetof(TestRuntimeShiftedObservation, value) <
         sizeof(SafetyRuntimeAction)),
    "shifted observation must start inside runtime, event and action objects");

/*
 * 函数用途：逐字节比较两个对象表示是否完全一致。
 * 调用场景：禁止重叠布局返回后验证整个测试上下文保持不变。
 * 关键约束：只通过unsigned char读取对象表示，不解释结构体成员或填充字节。
 */
static uint8_t TestSafetyRuntime_ObjectRepresentationsEqual(
    const unsigned char *first_object,
    const unsigned char *second_object,
    size_t object_size)
{
    size_t index;
    uint8_t equal = 1U;

    for (index = 0U; index < object_size; index++) {
        if (first_object[index] != second_object[index]) {
            equal = 0U;
        }
    }

    return equal;
}

/* 逐字段比较两份定频转换，避免结构体填充参与观测值断言。 */
static uint8_t TestSafetyRuntime_TransitionsMatch(
    const SafetyFixedFrequencyTransition *first,
    const SafetyFixedFrequencyTransition *second)
{
    return ((first->current_state.last_sample_counter ==
             second->current_state.last_sample_counter) &&
            (first->current_state.stable_sample_count ==
             second->current_state.stable_sample_count) &&
            (first->current_state.sample_seen ==
             second->current_state.sample_seen) &&
            (first->current_state.result_valid ==
             second->current_state.result_valid) &&
            (first->input.current_frequency_hz_x1000 ==
             second->input.current_frequency_hz_x1000) &&
            (first->input.sample_counter == second->input.sample_counter) &&
            (first->input.active_direction ==
             second->input.active_direction) &&
            (first->next_state.last_sample_counter ==
             second->next_state.last_sample_counter) &&
            (first->next_state.stable_sample_count ==
             second->next_state.stable_sample_count) &&
            (first->next_state.sample_seen ==
             second->next_state.sample_seen) &&
            (first->next_state.result_valid ==
             second->next_state.result_valid) &&
            (first->control.action == second->control.action) &&
            (first->control.desired_direction ==
             second->control.desired_direction) &&
            (first->control.requested_speed_x100 ==
             second->control.requested_speed_x100) &&
            (first->control.frequency_error_hz_x1000 ==
             second->control.frequency_error_hz_x1000) &&
            (first->control.stable_sample_count ==
             second->control.stable_sample_count) &&
            (first->control.inside_deadband ==
             second->control.inside_deadband) &&
            (first->control.result_valid ==
             second->control.result_valid)) ? 1U : 0U;
}

/* 验证观测对象的整个表示均为零，包含保留字节和结构体填充。 */
static uint8_t TestSafetyRuntime_ObservationIsZero(
    const SafetyRuntimeTickObservation *observation)
{
    const unsigned char *bytes =
        (const unsigned char *)observation;
    size_t index;
    uint8_t is_zero = 1U;

    for (index = 0U; index < sizeof(*observation); index++) {
        if (bytes[index] != 0U) {
            is_zero = 0U;
        }
    }

    return is_zero;
}

/*
 * 函数用途：执行一个禁止的对象重叠布局并验证全部参数存储保持不变。
 * 调用场景：别名合同主机用例遍历五个禁止精确布局和六对双向部分重叠。
 * 关键约束：被拒绝布局只允许比较地址；返回前不得读取其结构值或写任一对象。
 */
static uint32_t TestSafetyRuntime_RunRejectedAliasCase(
    TestRuntimeAliasPair pair,
    TestRuntimeAliasLayout layout)
{
    TestRuntimeAliasContext context;
    TestRuntimeAliasContext before;
    const SafetyRuntime *current_runtime;
    const SafetyRuntimeEvent *event;
    SafetyRuntime *next_runtime;
    SafetyRuntimeAction *action;

    (void)memset(&context, 0xA5, sizeof(context));
    if (SafetyRuntime_Init(&context.current_runtime) !=
        SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    context.event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        0ULL);
    current_runtime = &context.current_runtime;
    event = &context.event;
    next_runtime = &context.next_runtime;
    action = &context.action;

    switch (pair) {
        case TEST_RUNTIME_ALIAS_CURRENT_EVENT:
            current_runtime =
                (layout == TEST_RUNTIME_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_runtime.value :
                    &context.alias_arena.runtime;
            event =
                (layout ==
                 TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_event.value :
                    &context.alias_arena.event;
            break;

        case TEST_RUNTIME_ALIAS_CURRENT_NEXT:
            if (layout == TEST_RUNTIME_ALIAS_EXACT) {
                return 1U;
            }
            current_runtime =
                (layout == TEST_RUNTIME_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_runtime.value :
                    &context.alias_arena.runtime;
            next_runtime =
                (layout ==
                 TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_runtime.value :
                    &context.alias_arena.runtime;
            break;

        case TEST_RUNTIME_ALIAS_CURRENT_ACTION:
            current_runtime =
                (layout == TEST_RUNTIME_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_runtime.value :
                    &context.alias_arena.runtime;
            action =
                (layout ==
                 TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_action.value :
                    &context.alias_arena.action;
            break;

        case TEST_RUNTIME_ALIAS_EVENT_NEXT:
            event =
                (layout == TEST_RUNTIME_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_event.value :
                    &context.alias_arena.event;
            next_runtime =
                (layout ==
                 TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_runtime.value :
                    &context.alias_arena.runtime;
            break;

        case TEST_RUNTIME_ALIAS_EVENT_ACTION:
            event =
                (layout == TEST_RUNTIME_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_event.value :
                    &context.alias_arena.event;
            action =
                (layout ==
                 TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_action.value :
                    &context.alias_arena.action;
            break;

        case TEST_RUNTIME_ALIAS_NEXT_ACTION:
            next_runtime =
                (layout == TEST_RUNTIME_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_runtime.value :
                    &context.alias_arena.runtime;
            action =
                (layout ==
                 TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_action.value :
                    &context.alias_arena.action;
            break;

        default:
            return 1U;
    }

    (void)memcpy(&before, &context, sizeof(before));
    if (SafetyRuntime_Tick(
            current_runtime,
            event,
            next_runtime,
            action) != SAFETY_RUNTIME_RESULT_INVALID_ARGUMENT) {
        return 1U;
    }
    if (TestSafetyRuntime_ObjectRepresentationsEqual(
            (const unsigned char *)&context,
            (const unsigned char *)&before,
            sizeof(context)) == 0U) {
        return 1U;
    }
    return 0U;
}

/* 验证唯一允许的原地状态更新和其余十七个禁止重叠布局。 */
static uint32_t TestSafetyRuntime_AliasGuard(void)
{
    static const TestRuntimeAliasCase rejected_cases[] = {
        {TEST_RUNTIME_ALIAS_CURRENT_EVENT, TEST_RUNTIME_ALIAS_EXACT},
        {TEST_RUNTIME_ALIAS_CURRENT_EVENT,
         TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST},
        {TEST_RUNTIME_ALIAS_CURRENT_EVENT,
         TEST_RUNTIME_ALIAS_FIRST_STARTS_INSIDE_SECOND},
        {TEST_RUNTIME_ALIAS_CURRENT_NEXT,
         TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST},
        {TEST_RUNTIME_ALIAS_CURRENT_NEXT,
         TEST_RUNTIME_ALIAS_FIRST_STARTS_INSIDE_SECOND},
        {TEST_RUNTIME_ALIAS_CURRENT_ACTION, TEST_RUNTIME_ALIAS_EXACT},
        {TEST_RUNTIME_ALIAS_CURRENT_ACTION,
         TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST},
        {TEST_RUNTIME_ALIAS_CURRENT_ACTION,
         TEST_RUNTIME_ALIAS_FIRST_STARTS_INSIDE_SECOND},
        {TEST_RUNTIME_ALIAS_EVENT_NEXT, TEST_RUNTIME_ALIAS_EXACT},
        {TEST_RUNTIME_ALIAS_EVENT_NEXT,
         TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST},
        {TEST_RUNTIME_ALIAS_EVENT_NEXT,
         TEST_RUNTIME_ALIAS_FIRST_STARTS_INSIDE_SECOND},
        {TEST_RUNTIME_ALIAS_EVENT_ACTION, TEST_RUNTIME_ALIAS_EXACT},
        {TEST_RUNTIME_ALIAS_EVENT_ACTION,
         TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST},
        {TEST_RUNTIME_ALIAS_EVENT_ACTION,
         TEST_RUNTIME_ALIAS_FIRST_STARTS_INSIDE_SECOND},
        {TEST_RUNTIME_ALIAS_NEXT_ACTION, TEST_RUNTIME_ALIAS_EXACT},
        {TEST_RUNTIME_ALIAS_NEXT_ACTION,
         TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST},
        {TEST_RUNTIME_ALIAS_NEXT_ACTION,
         TEST_RUNTIME_ALIAS_FIRST_STARTS_INSIDE_SECOND}
    };
    _Static_assert(
        (sizeof(rejected_cases) / sizeof(rejected_cases[0])) ==
            TEST_RUNTIME_ALIAS_REJECTED_CASE_COUNT,
        "runtime alias rejected-case count must remain seventeen");
    SafetyRuntime runtime;
    SafetyRuntimeEvent event;
    SafetyRuntimeAction action;
    size_t case_index;
    uint32_t rejected_layout_mask = 0U;
    uint32_t case_bit;

    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        0ULL);
    (void)memset(&action, 0xA5, sizeof(action));
    if ((SafetyRuntime_Tick(&runtime, &event, &runtime, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (runtime.state != SAFETY_RUNTIME_STATE_IDLE) ||
        (runtime.time_initialized != 1U) ||
        (runtime.last_now_ms != 0ULL) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE) ||
        (action.action_id != 0U) ||
        (action.fault_reason != SAFETY_RUNTIME_FAULT_NONE)) {
        return 1U;
    }

    for (case_index = 0U;
         case_index < (sizeof(rejected_cases) / sizeof(rejected_cases[0]));
         case_index++) {
        if (((uint32_t)rejected_cases[case_index].pair >=
             TEST_RUNTIME_ALIAS_PAIR_COUNT) ||
            ((uint32_t)rejected_cases[case_index].layout >=
             TEST_RUNTIME_ALIAS_LAYOUT_COUNT)) {
            return 18U;
        }
        case_bit = 1UL <<
            ((((uint32_t)rejected_cases[case_index].pair) *
              TEST_RUNTIME_ALIAS_LAYOUT_COUNT) +
             (uint32_t)rejected_cases[case_index].layout);
        if ((rejected_layout_mask & case_bit) != 0U) {
            return 18U;
        }
        rejected_layout_mask |= case_bit;
        if (TestSafetyRuntime_RunRejectedAliasCase(
                rejected_cases[case_index].pair,
                rejected_cases[case_index].layout) != 0U) {
            return (uint32_t)(case_index + 1U);
        }
    }
    if (rejected_layout_mask != TEST_RUNTIME_ALIAS_REJECTED_LAYOUT_MASK) {
        return 18U;
    }
    return 0U;
}

/*
 * 函数用途：执行一个观测对象与既有对象重叠的禁止布局并验证全部存储保持。
 * 调用场景：五参数入口别名合同测试遍历四对对象的精确和双向部分重叠。
 * 关键约束：被拒绝布局不得读取无效结构值，也不得预先清空观测或动作对象。
 */
static uint32_t TestSafetyRuntime_RunRejectedObservationAliasCase(
    TestRuntimeObservationAliasPair pair,
    TestRuntimeAliasLayout layout)
{
    TestRuntimeAliasContext context;
    TestRuntimeAliasContext before;
    const SafetyRuntime *current_runtime;
    const SafetyRuntimeEvent *event;
    SafetyRuntime *next_runtime;
    SafetyRuntimeAction *action;
    SafetyRuntimeTickObservation *observation;

    (void)memset(&context, 0xA5, sizeof(context));
    if (SafetyRuntime_Init(&context.current_runtime) !=
        SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    context.event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        0ULL);
    current_runtime = &context.current_runtime;
    event = &context.event;
    next_runtime = &context.next_runtime;
    action = &context.action;
    observation = &context.observation;

    switch (pair) {
        case TEST_RUNTIME_OBS_ALIAS_CURRENT:
            if (layout == TEST_RUNTIME_ALIAS_EXACT) {
                current_runtime = &context.alias_arena.runtime;
                observation = (SafetyRuntimeTickObservation *)
                    &context.alias_arena.runtime;
            } else if (layout ==
                       TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST) {
                current_runtime = &context.alias_arena.runtime;
                observation = &context.alias_arena.shifted_observation.value;
            } else {
                current_runtime = &context.alias_arena.shifted_runtime.value;
                observation = &context.alias_arena.observation;
            }
            break;

        case TEST_RUNTIME_OBS_ALIAS_EVENT:
            if (layout == TEST_RUNTIME_ALIAS_EXACT) {
                event = &context.alias_arena.event;
                observation = (SafetyRuntimeTickObservation *)
                    &context.alias_arena.event;
            } else if (layout ==
                       TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST) {
                event = &context.alias_arena.event;
                observation = &context.alias_arena.shifted_observation.value;
            } else {
                event = &context.alias_arena.shifted_event.value;
                observation = &context.alias_arena.observation;
            }
            break;

        case TEST_RUNTIME_OBS_ALIAS_NEXT:
            if (layout == TEST_RUNTIME_ALIAS_EXACT) {
                next_runtime = &context.alias_arena.runtime;
                observation = (SafetyRuntimeTickObservation *)
                    &context.alias_arena.runtime;
            } else if (layout ==
                       TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST) {
                next_runtime = &context.alias_arena.runtime;
                observation = &context.alias_arena.shifted_observation.value;
            } else {
                next_runtime = &context.alias_arena.shifted_runtime.value;
                observation = &context.alias_arena.observation;
            }
            break;

        case TEST_RUNTIME_OBS_ALIAS_ACTION:
            if (layout == TEST_RUNTIME_ALIAS_EXACT) {
                action = &context.alias_arena.action;
                observation = (SafetyRuntimeTickObservation *)
                    &context.alias_arena.action;
            } else if (layout ==
                       TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST) {
                action = &context.alias_arena.action;
                observation = &context.alias_arena.shifted_observation.value;
            } else {
                action = &context.alias_arena.shifted_action.value;
                observation = &context.alias_arena.observation;
            }
            break;

        default:
            return 1U;
    }

    (void)memcpy(&before, &context, sizeof(before));
    if (SafetyRuntime_TickObserved(
            current_runtime,
            event,
            next_runtime,
            action,
            observation) != SAFETY_RUNTIME_RESULT_INVALID_ARGUMENT) {
        return 1U;
    }
    if (TestSafetyRuntime_ObjectRepresentationsEqual(
            (const unsigned char *)&context,
            (const unsigned char *)&before,
            sizeof(context)) == 0U) {
        return 1U;
    }

    return 0U;
}

/* 验证空观测指针及观测对象全部十二种重叠布局均事务前置拒绝。 */
static uint32_t TestSafetyRuntime_ObservedAliasGuard(void)
{
    static const TestRuntimeObservationAliasCase rejected_cases[] = {
        {TEST_RUNTIME_OBS_ALIAS_CURRENT, TEST_RUNTIME_ALIAS_EXACT},
        {TEST_RUNTIME_OBS_ALIAS_CURRENT,
         TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST},
        {TEST_RUNTIME_OBS_ALIAS_CURRENT,
         TEST_RUNTIME_ALIAS_FIRST_STARTS_INSIDE_SECOND},
        {TEST_RUNTIME_OBS_ALIAS_EVENT, TEST_RUNTIME_ALIAS_EXACT},
        {TEST_RUNTIME_OBS_ALIAS_EVENT,
         TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST},
        {TEST_RUNTIME_OBS_ALIAS_EVENT,
         TEST_RUNTIME_ALIAS_FIRST_STARTS_INSIDE_SECOND},
        {TEST_RUNTIME_OBS_ALIAS_NEXT, TEST_RUNTIME_ALIAS_EXACT},
        {TEST_RUNTIME_OBS_ALIAS_NEXT,
         TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST},
        {TEST_RUNTIME_OBS_ALIAS_NEXT,
         TEST_RUNTIME_ALIAS_FIRST_STARTS_INSIDE_SECOND},
        {TEST_RUNTIME_OBS_ALIAS_ACTION, TEST_RUNTIME_ALIAS_EXACT},
        {TEST_RUNTIME_OBS_ALIAS_ACTION,
         TEST_RUNTIME_ALIAS_SECOND_STARTS_INSIDE_FIRST},
        {TEST_RUNTIME_OBS_ALIAS_ACTION,
         TEST_RUNTIME_ALIAS_FIRST_STARTS_INSIDE_SECOND}
    };
    TestRuntimeAliasContext context;
    TestRuntimeAliasContext before;
    size_t case_index;

    (void)memset(&context, 0xA5, sizeof(context));
    if (SafetyRuntime_Init(&context.current_runtime) !=
        SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    context.event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        0ULL);
    (void)memcpy(&before, &context, sizeof(before));
    if (SafetyRuntime_TickObserved(
            &context.current_runtime,
            &context.event,
            &context.next_runtime,
            &context.action,
            NULL) != SAFETY_RUNTIME_RESULT_INVALID_ARGUMENT) {
        return 1U;
    }
    if (TestSafetyRuntime_ObjectRepresentationsEqual(
            (const unsigned char *)&context,
            (const unsigned char *)&before,
            sizeof(context)) == 0U) {
        return 1U;
    }

    for (case_index = 0U;
         case_index < (sizeof(rejected_cases) / sizeof(rejected_cases[0]));
         case_index++) {
        if (TestSafetyRuntime_RunRejectedObservationAliasCase(
                rejected_cases[case_index].pair,
                rejected_cases[case_index].layout) != 0U) {
            return (uint32_t)(case_index + 2U);
        }
    }

    return 0U;
}

/*
 * 函数用途：原地执行一次运行核 Tick，便于测试顺序描述状态转换。
 * 调用场景：全部主机测试向同一局部运行对象提交事件时调用。
 * 关键约束：仅使用接口明确允许的 current 与 next 状态别名方式。
 */
static SafetyRuntimeResult TestSafetyRuntime_Tick(
    SafetyRuntime *runtime,
    const SafetyRuntimeEvent *event,
    SafetyRuntimeAction *action)
{
    return SafetyRuntime_Tick(runtime, event, runtime, action);
}

/*
 * 函数用途：为当前待决动作生成指定端口状态的同编号同类型回执。
 * 调用场景：测试正常动作完成或端口失败分支时调用。
 * 关键约束：运动回执模拟先应用动作、后采集物理事实；调用时刻须至少晚两毫秒。
 */
static SafetyRuntimeResult TestSafetyRuntime_CompletePending(
    SafetyRuntime *runtime,
    uint64_t now_ms,
    SafetyRuntimePortStatus port_status,
    SafetyRuntimeAction *action)
{
    SafetyRuntimeEvent event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        now_ms);

    event.action_id = runtime->pending_action_id;
    event.action_type = runtime->pending_action;
    event.port_status = port_status;
    if (runtime->pending_action == SAFETY_RUNTIME_ACTION_MOTION_MOVE) {
        event.motion_action_applied_valid = 1U;
        event.motion_action_applied_at_ms =
            runtime->pending_started_ms + 1ULL;
        event.motion_fact_valid = 1U;
        event.confirmed_motion_direction = runtime->pending_direction;
        event.confirmed_motion_speed_x100 = runtime->pending_speed_x100;
        event.motion_fact_captured_at_ms = now_ms;
    } else if (runtime->pending_action ==
               SAFETY_RUNTIME_ACTION_MOTION_STOP) {
        event.motion_action_applied_valid = 1U;
        event.motion_action_applied_at_ms =
            runtime->pending_started_ms + 1ULL;
        event.motion_fact_valid = 1U;
        event.confirmed_motion_direction =
            SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
        event.confirmed_motion_speed_x100 = 0U;
        event.motion_fact_captured_at_ms = now_ms;
    } else {
        /* 非运动回执保持运动事实字段为零。 */
    }
    return TestSafetyRuntime_Tick(runtime, &event, action);
}

/*
 * 函数用途：提交一个质量有效、零年龄且位置合法的新频率样本。
 * 调用场景：控制、稳定和离带测试推进组合快照时调用。
 * 关键约束：样本计数器由测试显式传入，重复和倒序不会被帮助函数修正。
 */
static SafetyRuntimeResult TestSafetyRuntime_SubmitSample(
    SafetyRuntime *runtime,
    uint64_t now_ms,
    uint32_t sample_counter,
    uint32_t frequency_hz_x1000,
    int32_t position_01mm,
    SafetyRuntimeAction *action)
{
    SafetyRuntimeEvent event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY,
        now_ms);

    event.sample.frequency_hz_x1000 = frequency_hz_x1000;
    event.sample.sample_counter = sample_counter;
    event.sample.data_age_ms = 0U;
    event.sample.position_01mm = position_01mm;
    event.sample.quality_ok = 1U;
    return TestSafetyRuntime_Tick(runtime, &event, action);
}

/*
 * 函数用途：从空闲态启动会话并成功确认首个 SENSOR_START 动作。
 * 调用场景：需要从搜索态开始的各独立测试调用。
 * 关键约束：验证 START_ACCEPTED 后第一个且唯一的动作必须是传感器启动。
 */
static uint32_t TestSafetyRuntime_StartActive(
    SafetyRuntime *runtime,
    uint64_t *now_ms,
    SafetyRuntimeAction *action)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    SafetyRuntimeEvent event;

    if (SafetyRuntime_Init(runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }

    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        *now_ms);
    event.start_config = config;
    if ((TestSafetyRuntime_Tick(runtime, &event, action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action->type != SAFETY_RUNTIME_ACTION_SENSOR_START) ||
        (action->action_id == 0U) ||
        (runtime->state != SAFETY_RUNTIME_STATE_ENTERING) ||
        (runtime->pending_deadline_ms !=
         (*now_ms + (uint64_t)config.action_timeout_ms))) {
        return 1U;
    }

    *now_ms += 1ULL;
    if ((TestSafetyRuntime_CompletePending(
             runtime,
             *now_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action->type != SAFETY_RUNTIME_ACTION_NONE) ||
        (runtime->state != SAFETY_RUNTIME_STATE_SEARCHING) ||
        (runtime->sensor_active == 0U) ||
        (runtime->pending_deadline_ms != 0ULL) ||
        (runtime->sample_deadline_ms !=
         (*now_ms + (uint64_t)config.sample_timeout_ms)) ||
        (runtime->result_deadline_ms !=
         (*now_ms + (uint64_t)config.result_timeout_ms))) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：从新会话推进到一个待确认的下行 MOVE 动作。
 * 调用场景：运动事实缺失、矛盾和采集时刻测试复用前置时序。
 * 关键约束：只生成待决动作，不自动补充或确认任何运动事实。
 */
static uint32_t TestSafetyRuntime_StartPendingMove(
    SafetyRuntime *runtime,
    uint64_t *now_ms,
    SafetyRuntimeAction *action)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();

    if (TestSafetyRuntime_StartActive(runtime, now_ms, action) != 0U) {
        return 1U;
    }

    *now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             runtime,
             *now_ms,
             1U,
             config.fixed_frequency.target_frequency_hz_x1000 +
                 config.fixed_frequency.deadband_hz_x1000 + 1U,
             50000,
             action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action->type != SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
        (action->direction != SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN) ||
        (action->speed_x100 == 0U)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：断言人工破坏的运行对象在本 Tick 立即净化并进入 INVALID_STATE TRIP。
 * 调用场景：状态矩阵、元数据封印和样本屏障故障注入用例复用。
 * 关键约束：故障对象不得保留配置、活动资源、普通动作编号或公开结果。
 */
static uint32_t TestSafetyRuntime_ExpectInvalidStateTrip(
    SafetyRuntime *runtime,
    uint64_t now_ms,
    SafetyRuntimeAction *action)
{
    SafetyRuntimeEvent event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        now_ms);

    if ((TestSafetyRuntime_Tick(runtime, &event, action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action->type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime->state != SAFETY_RUNTIME_STATE_FAULT_LOCKED) ||
        (runtime->fault_reason != SAFETY_RUNTIME_FAULT_INVALID_STATE) ||
        (runtime->pending_action != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime->pending_action_id != UINT32_MAX) ||
        (runtime->config_valid != 0U) ||
        (runtime->sensor_active != 0U) ||
        (runtime->motion_direction !=
         SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
        (runtime->result_published != 0U) ||
        (runtime->result_invalidation_required != 0U) ||
        (runtime->last_action_id != 0U) ||
        (runtime->last_action_id_inverse != UINT32_MAX)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：断言非规范事件不接受其时刻且立即产生 INVALID_EVENT TRIP。
 * 调用场景：事件类型载荷污染和缺失显式端口状态的负向用例复用。
 * 关键约束：故障时刻只能沿用此前可信时刻，禁止脏事件把时基向前推进。
 */
static uint32_t TestSafetyRuntime_ExpectInvalidCanonicalEvent(
    SafetyRuntime *runtime,
    const SafetyRuntimeEvent *event,
    SafetyRuntimeAction *action)
{
    uint64_t trusted_now_ms = 0ULL;

    if (runtime->time_initialized != 0U) {
        trusted_now_ms = runtime->last_now_ms;
    }

    if ((TestSafetyRuntime_Tick(runtime, event, action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action->type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime->state != SAFETY_RUNTIME_STATE_FAULT_LOCKED) ||
        (runtime->fault_reason != SAFETY_RUNTIME_FAULT_INVALID_EVENT) ||
        (runtime->last_now_ms != trusted_now_ms) ||
        (runtime->pending_action != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime->pending_action_id != UINT32_MAX) ||
        (runtime->pending_started_ms != trusted_now_ms)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：推进到取消清场中的待确认 MOTION_STOP 状态。
 * 调用场景：退出动作矩阵和待决动作丢失故障注入测试复用。
 * 关键约束：取消前先确认 MOVE 已真实执行，返回时传感器和运动仍为活动态。
 */
static uint32_t TestSafetyRuntime_ReachExitingStop(
    SafetyRuntime *runtime,
    uint64_t *now_ms,
    SafetyRuntimeAction *action)
{
    SafetyRuntimeEvent event;

    if (TestSafetyRuntime_StartPendingMove(runtime, now_ms, action) != 0U) {
        return 1U;
    }

    *now_ms += 2ULL;
    if ((TestSafetyRuntime_CompletePending(
             runtime,
             *now_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             action) != SAFETY_RUNTIME_RESULT_OK) ||
        (runtime->motion_direction ==
         SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED)) {
        return 1U;
    }

    *now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_CANCEL,
        *now_ms);
    if ((TestSafetyRuntime_Tick(runtime, &event, action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (runtime->state != SAFETY_RUNTIME_STATE_EXITING) ||
        (runtime->pending_action !=
         SAFETY_RUNTIME_ACTION_MOTION_STOP) ||
        (runtime->stop_purpose !=
         SAFETY_RUNTIME_STOP_PURPOSE_CANCEL)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：驱动一次上侧搜索、停稳和三样本稳定发布到 TRACKING。
 * 调用场景：正常发布、离带和已发布取消测试复用同一已验证前置时序。
 * 关键约束：进入死区时先完成停机，停稳后的三个新样本才允许发布结果。
 */
static uint32_t TestSafetyRuntime_ReachPublished(
    SafetyRuntime *runtime,
    uint64_t *now_ms,
    uint32_t *next_sample_counter,
    SafetyRuntimeAction *action)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    uint32_t sample_counter = 1U;

    if (TestSafetyRuntime_StartActive(runtime, now_ms, action) != 0U) {
        return 1U;
    }

    *now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             runtime,
             *now_ms,
             sample_counter,
             config.fixed_frequency.target_frequency_hz_x1000 +
                 config.fixed_frequency.deadband_hz_x1000 + 1000U,
             40000,
             action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action->type != SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
        (action->direction != SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN)) {
        return 1U;
    }

    *now_ms += 2ULL;
    if ((TestSafetyRuntime_CompletePending(
             runtime,
             *now_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             action) != SAFETY_RUNTIME_RESULT_OK) ||
        (runtime->motion_direction !=
         SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN)) {
        return 1U;
    }

    sample_counter++;
    *now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             runtime,
             *now_ms,
             sample_counter,
             config.fixed_frequency.target_frequency_hz_x1000,
             40010,
             action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action->type != SAFETY_RUNTIME_ACTION_MOTION_STOP) ||
        (runtime->state !=
         SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY) ||
        (runtime->stop_purpose !=
         SAFETY_RUNTIME_STOP_PURPOSE_CONTROL_STABILITY)) {
        return 1U;
    }

    *now_ms += 2ULL;
    if ((TestSafetyRuntime_CompletePending(
             runtime,
             *now_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             action) != SAFETY_RUNTIME_RESULT_OK) ||
        (runtime->state != SAFETY_RUNTIME_STATE_SEARCHING) ||
        (runtime->stop_purpose != SAFETY_RUNTIME_STOP_PURPOSE_NONE) ||
        (runtime->motion_direction !=
         SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED)) {
        return 1U;
    }

    sample_counter++;
    *now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             runtime,
             *now_ms,
             sample_counter,
             config.fixed_frequency.target_frequency_hz_x1000,
             40020,
             action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action->type != SAFETY_RUNTIME_ACTION_NONE)) {
        return 1U;
    }

    sample_counter++;
    *now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             runtime,
             *now_ms,
             sample_counter,
             config.fixed_frequency.target_frequency_hz_x1000,
             40030,
             action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action->type != SAFETY_RUNTIME_ACTION_NONE)) {
        return 1U;
    }

    sample_counter++;
    *now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             runtime,
             *now_ms,
             sample_counter,
             config.fixed_frequency.target_frequency_hz_x1000,
             40040,
             action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action->type != SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) ||
        (action->frequency_hz_x1000 !=
         config.fixed_frequency.target_frequency_hz_x1000) ||
        (action->sample_counter != sample_counter) ||
        (action->position_01mm != 40040)) {
        return 1U;
    }

    *now_ms += 1ULL;
    if ((TestSafetyRuntime_CompletePending(
             runtime,
             *now_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action->type != SAFETY_RUNTIME_ACTION_NONE) ||
        (runtime->state != SAFETY_RUNTIME_STATE_TRACKING) ||
        (runtime->result_published == 0U) ||
        (runtime->result_invalidation_required == 0U)) {
        return 1U;
    }

    *next_sample_counter = sample_counter + 1U;
    return 0U;
}

/*
 * 函数用途：验证正常搜索、运动停稳、连续新样本和结果发布完整路径。
 * 调用场景：主机测试入口的主成功场景。
 * 关键约束：测试结束必须保持传感器活动、运动停止和 TRACKING 状态。
 */
static uint32_t TestSafetyRuntime_NormalStablePublish(void)
{
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    uint64_t now_ms = 10ULL;
    uint32_t next_sample_counter = 0U;

    if (TestSafetyRuntime_ReachPublished(
            &runtime,
            &now_ms,
            &next_sample_counter,
            &action) != 0U) {
        return 1U;
    }

    if ((next_sample_counter != 6U) ||
        (runtime.sensor_active == 0U) ||
        (runtime.motion_direction !=
         SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
        (runtime.fixed_frequency_state.stable_sample_count != 3U)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证方向翻转必须先停稳，并由停稳后的新样本重新计算方向。
 * 调用场景：主机测试入口的运动互锁场景。
 * 关键约束：停机前样本不得在停机回执后直接触发反向运动。
 */
static uint32_t TestSafetyRuntime_ReversalBarrier(void)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    uint64_t now_ms = 20ULL;

    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             1U,
             config.fixed_frequency.target_frequency_hz_x1000 +
                 config.fixed_frequency.deadband_hz_x1000 + 1U,
             30000,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
        (action.direction != SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN)) {
        return 1U;
    }
    now_ms += 2ULL;
    if (TestSafetyRuntime_CompletePending(
            &runtime,
            now_ms,
            SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
            &action) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             2U,
             config.fixed_frequency.target_frequency_hz_x1000 -
                 config.fixed_frequency.deadband_hz_x1000 - 1U,
             29990,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_MOTION_STOP) ||
        (runtime.state !=
         SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL) ||
        (runtime.stop_purpose !=
         SAFETY_RUNTIME_STOP_PURPOSE_CONTROL_REVERSAL)) {
        return 1U;
    }
    now_ms += 2ULL;
    if ((TestSafetyRuntime_CompletePending(
             &runtime,
             now_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (runtime.state != SAFETY_RUNTIME_STATE_SEARCHING) ||
        (runtime.stop_purpose != SAFETY_RUNTIME_STOP_PURPOSE_NONE) ||
        (runtime.motion_direction !=
         SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED)) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             2U,
             config.fixed_frequency.target_frequency_hz_x1000 -
                 config.fixed_frequency.deadband_hz_x1000 - 1U,
             29990,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE)) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             3U,
             config.fixed_frequency.target_frequency_hz_x1000 -
                 config.fixed_frequency.deadband_hz_x1000 - 1U,
             29980,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
        (action.direction != SAFETY_FIXED_FREQUENCY_DIRECTION_UP)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证指定控制停稳状态的取消接管、完整退出和异常回执。
 * 调用场景：反向或稳定前停稳动作已签发但尚未确认实际零速时调用。
 * 关键约束：取消不重发 STOP、不延长期限；失败、未知或到期均锁存故障。
 */
static uint32_t TestSafetyRuntime_CancelControlStopCase(
    SafetyRuntimeState expected_stop_state,
    uint32_t stop_frequency_hz_x1000)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    const SafetyRuntimePortStatus failed_statuses[] = {
        SAFETY_RUNTIME_PORT_STATUS_FAILED,
        SAFETY_RUNTIME_PORT_STATUS_UNKNOWN
    };
    const SafetyRuntimeFaultReason failed_reasons[] = {
        SAFETY_RUNTIME_FAULT_PORT_FAILED,
        SAFETY_RUNTIME_FAULT_PORT_UNKNOWN
    };
    SafetyRuntime runtime;
    SafetyRuntime stopping_runtime;
    SafetyRuntime cancelled_runtime;
    SafetyRuntime fault_runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    uint64_t now_ms = 25ULL;
    uint64_t stop_started_ms;
    uint64_t stop_deadline_ms;
    uint32_t stop_action_id;
    uint32_t restore_action_id;
    size_t case_index;

    _Static_assert(
        sizeof(failed_statuses) / sizeof(failed_statuses[0]) ==
            sizeof(failed_reasons) / sizeof(failed_reasons[0]),
        "control stop failure vectors must have paired reasons");

    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             1U,
             config.fixed_frequency.target_frequency_hz_x1000 +
                 config.fixed_frequency.deadband_hz_x1000 + 1U,
             30000,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_MOTION_MOVE)) {
        return 1U;
    }
    now_ms += 2ULL;
    if (TestSafetyRuntime_CompletePending(
            &runtime,
            now_ms,
            SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
            &action) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             2U,
             stop_frequency_hz_x1000,
             29990,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_MOTION_STOP) ||
        (runtime.state != expected_stop_state)) {
        return 1U;
    }
    stop_action_id = runtime.pending_action_id;
    stop_started_ms = runtime.pending_started_ms;
    stop_deadline_ms = runtime.pending_deadline_ms;
    stopping_runtime = runtime;

    /* 连续流在停车期间仍可上报；新样本只更新观察，不再次推进控制算法。 */
    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             3U,
             config.fixed_frequency.target_frequency_hz_x1000,
             29980,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE) ||
        (runtime.state != expected_stop_state) ||
        (runtime.pending_action != SAFETY_RUNTIME_ACTION_MOTION_STOP) ||
        (runtime.pending_action_id != stop_action_id) ||
        (runtime.pending_started_ms != stop_started_ms) ||
        (runtime.pending_deadline_ms != stop_deadline_ms) ||
        (runtime.last_observed_sample_counter != 3U) ||
        (runtime.fixed_frequency_state.last_sample_counter != 2U) ||
        (runtime.fixed_frequency_state.stable_sample_count != 0U) ||
        (runtime.fixed_frequency_state.result_valid != 0U)) {
        return 1U;
    }

    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_CANCEL,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE) ||
        (runtime.state != SAFETY_RUNTIME_STATE_EXITING) ||
        (runtime.pending_action != SAFETY_RUNTIME_ACTION_MOTION_STOP) ||
        (runtime.pending_action_id != stop_action_id) ||
        (runtime.pending_started_ms != stop_started_ms) ||
        (runtime.pending_deadline_ms != stop_deadline_ms) ||
        (runtime.stop_purpose != SAFETY_RUNTIME_STOP_PURPOSE_CANCEL) ||
        (runtime.sample_deadline_ms != 0ULL) ||
        (runtime.result_deadline_ms != 0ULL)) {
        return 1U;
    }

    /* 重复取消不能通过重签动作或移动 deadline 延长停车等待。 */
    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_CANCEL,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE) ||
        (runtime.state != SAFETY_RUNTIME_STATE_EXITING) ||
        (runtime.pending_action != SAFETY_RUNTIME_ACTION_MOTION_STOP) ||
        (runtime.pending_action_id != stop_action_id) ||
        (runtime.pending_started_ms != stop_started_ms) ||
        (runtime.pending_deadline_ms != stop_deadline_ms) ||
        (runtime.stop_purpose != SAFETY_RUNTIME_STOP_PURPOSE_CANCEL)) {
        return 1U;
    }
    cancelled_runtime = runtime;

    now_ms += 1ULL;
    if ((TestSafetyRuntime_CompletePending(
             &runtime,
             now_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_SENSOR_STOP) ||
        (runtime.state != SAFETY_RUNTIME_STATE_EXITING) ||
        (runtime.motion_direction !=
         SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
        (runtime.stop_purpose != SAFETY_RUNTIME_STOP_PURPOSE_NONE)) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_CompletePending(
             &runtime,
             now_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_RESTORE_READY) ||
        (runtime.state != SAFETY_RUNTIME_STATE_EXITING) ||
        (runtime.sensor_active != 0U)) {
        return 1U;
    }
    restore_action_id = action.action_id;

    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED,
        now_ms);
    event.action_id = restore_action_id;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE) ||
        (runtime.state != SAFETY_RUNTIME_STATE_IDLE) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_NONE)) {
        return 1U;
    }

    /* 失败和未知回执必须规范归零运动载荷，避免把格式错误当成端口错误。 */
    for (case_index = 0U;
         case_index < sizeof(failed_statuses) / sizeof(failed_statuses[0]);
         ++case_index) {
        fault_runtime = cancelled_runtime;
        event = TestSafetyRuntime_MakeEvent(
            SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
            fault_runtime.last_now_ms + 1ULL);
        event.action_id = stop_action_id;
        event.action_type = SAFETY_RUNTIME_ACTION_MOTION_STOP;
        event.port_status = failed_statuses[case_index];
        if ((TestSafetyRuntime_Tick(&fault_runtime, &event, &action) !=
             SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
            (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
            (fault_runtime.state != SAFETY_RUNTIME_STATE_FAULT_LOCKED) ||
            (fault_runtime.fault_reason != failed_reasons[case_index])) {
            return 1U;
        }
    }

    /* 恰好到期的成功回执和取消请求都不能越过原 STOP 的半开期限。 */
    fault_runtime = cancelled_runtime;
    if ((TestSafetyRuntime_CompletePending(
             &fault_runtime,
             stop_deadline_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             &action) != SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (fault_runtime.fault_reason != SAFETY_RUNTIME_FAULT_ACTION_TIMEOUT)) {
        return 1U;
    }
    fault_runtime = cancelled_runtime;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_CANCEL,
        stop_deadline_ms);
    if ((TestSafetyRuntime_Tick(&fault_runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (fault_runtime.fault_reason != SAFETY_RUNTIME_FAULT_ACTION_TIMEOUT)) {
        return 1U;
    }

    /* 两类控制停车在 deadline 同时到期时仍应优先保存明确的外部首故障。 */
    fault_runtime = stopping_runtime;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT,
        stop_deadline_ms);
    event.external_fault_code = 77U;
    if ((TestSafetyRuntime_Tick(&fault_runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (fault_runtime.fault_reason != SAFETY_RUNTIME_FAULT_EXTERNAL) ||
        (fault_runtime.external_fault_code != 77U)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：在同一顶层用例覆盖反向停车和稳定前停车的取消合同。
 * 调用场景：主机运行核测试的第 31 组入口。
 * 关键约束：每个分支从独立会话开始，不能用修改状态值伪造另一停车状态。
 */
static uint32_t TestSafetyRuntime_CancelDuringControlStop(void)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();

    if (TestSafetyRuntime_CancelControlStopCase(
            SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL,
            config.fixed_frequency.target_frequency_hz_x1000 -
                config.fixed_frequency.deadband_hz_x1000 - 1U) != 0U) {
        return 1U;
    }
    if (TestSafetyRuntime_CancelControlStopCase(
            SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY,
            config.fixed_frequency.target_frequency_hz_x1000) != 0U) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证已发布结果离带时先失效，下一新样本才允许运动。
 * 调用场景：主机测试入口的持续跟踪失效场景。
 * 关键约束：离带样本不得在同一 Tick 同时产生失效和运动动作。
 */
static uint32_t TestSafetyRuntime_LeavingBandInvalidatesFirst(void)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    uint64_t now_ms = 30ULL;
    uint32_t sample_counter = 0U;

    if (TestSafetyRuntime_ReachPublished(
            &runtime,
            &now_ms,
            &sample_counter,
            &action) != 0U) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             sample_counter,
             config.fixed_frequency.target_frequency_hz_x1000 +
                 config.fixed_frequency.deadband_hz_x1000 + 1U,
             40100,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE) ||
        (action.speed_x100 != 0U) ||
        (runtime.result_published != 0U) ||
        (runtime.fixed_frequency_state.result_valid != 0U) ||
        (runtime.fixed_frequency_state.stable_sample_count != 0U) ||
        (runtime.result_invalidation_required == 0U)) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_CompletePending(
             &runtime,
             now_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (runtime.state != SAFETY_RUNTIME_STATE_SEARCHING) ||
        (runtime.result_published != 0U) ||
        (runtime.result_invalidation_required != 0U)) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             sample_counter,
             config.fixed_frequency.target_frequency_hz_x1000 +
                 config.fixed_frequency.deadband_hz_x1000 + 1U,
             40100,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE)) {
        return 1U;
    }

    sample_counter++;
    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             sample_counter,
             config.fixed_frequency.target_frequency_hz_x1000 +
                 config.fixed_frequency.deadband_hz_x1000 + 1U,
             40110,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
        (action.direction != SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证运动中取消按停机、停传感器、恢复就绪顺序执行。
 * 调用场景：主机测试入口的无已发布结果取消场景。
 * 关键约束：只有匹配 RESTORE_COMMITTED 才能最终返回 IDLE。
 */
static uint32_t TestSafetyRuntime_CancelMovingSequence(void)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    uint64_t now_ms = 40ULL;
    uint32_t restore_action_id;

    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             1U,
             config.fixed_frequency.target_frequency_hz_x1000 +
                 config.fixed_frequency.deadband_hz_x1000 + 1U,
             20000,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_MOTION_MOVE)) {
        return 1U;
    }
    now_ms += 2ULL;
    if (TestSafetyRuntime_CompletePending(
            &runtime,
            now_ms,
            SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
            &action) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }

    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_CANCEL,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_MOTION_STOP) ||
        (runtime.state != SAFETY_RUNTIME_STATE_EXITING)) {
        return 1U;
    }

    now_ms += 2ULL;
    if ((TestSafetyRuntime_CompletePending(
             &runtime,
             now_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_SENSOR_STOP)) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_CompletePending(
             &runtime,
             now_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_RESTORE_READY)) {
        return 1U;
    }
    restore_action_id = action.action_id;

    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (runtime.state != SAFETY_RUNTIME_STATE_EXITING)) {
        return 1U;
    }

    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED,
        now_ms);
    event.action_id = restore_action_id;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE) ||
        (runtime.state != SAFETY_RUNTIME_STATE_IDLE)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证已有发布结果的取消必须先撤销结果再关闭传感器。
 * 调用场景：主机测试入口的 TRACKING 取消场景。
 * 关键约束：结果失效回执前不得越过到 SENSOR_STOP。
 */
static uint32_t TestSafetyRuntime_CancelPublishedSequence(void)
{
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    uint64_t now_ms = 50ULL;
    uint32_t sample_counter = 0U;

    if (TestSafetyRuntime_ReachPublished(
            &runtime,
            &now_ms,
            &sample_counter,
            &action) != 0U) {
        return 1U;
    }

    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_CANCEL,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE) ||
        (runtime.result_published != 0U) ||
        (runtime.fixed_frequency_state.result_valid != 0U) ||
        (runtime.fixed_frequency_state.stable_sample_count != 0U) ||
        (runtime.result_invalidation_required == 0U)) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_CompletePending(
             &runtime,
             now_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_SENSOR_STOP) ||
        (runtime.result_published != 0U) ||
        (runtime.result_invalidation_required != 0U)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证待决动作、样本流和结果搜索超时均锁定故障并只输出 TRIP。
 * 调用场景：主机测试入口的时间预算场景。
 * 关键约束：故障后的取消事件不得产生恢复或停机等非 TRIP 动作。
 */
static uint32_t TestSafetyRuntime_TimeoutsTrip(void)
{
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    SafetyRuntimeConfig config;
    uint64_t now_ms = 100ULL;

    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        now_ms);
    event.start_config = SafetyTest_MakeRuntimeConfig();
    if (TestSafetyRuntime_Tick(&runtime, &event, &action) !=
        SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }

    now_ms = runtime.pending_deadline_ms - 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE) ||
        (runtime.pending_action !=
         SAFETY_RUNTIME_ACTION_SENSOR_START)) {
        return 1U;
    }

    now_ms = runtime.pending_deadline_ms;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_ACTION_TIMEOUT)) {
        return 1U;
    }

    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_CANCEL,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE)) {
        return 1U;
    }

    now_ms = 300ULL;
    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    now_ms = runtime.sample_deadline_ms - 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE)) {
        return 1U;
    }

    now_ms = runtime.sample_deadline_ms;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_SAMPLE_TIMEOUT)) {
        return 1U;
    }

    now_ms = 800ULL;
    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    config = SafetyTest_MakeRuntimeConfig();
    config.result_timeout_ms = 200U;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        now_ms);
    event.start_config = config;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_SENSOR_START)) {
        return 1U;
    }
    now_ms += 1ULL;
    if (TestSafetyRuntime_CompletePending(
            &runtime,
            now_ms,
            SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
            &action) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    now_ms = runtime.result_deadline_ms - 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE)) {
        return 1U;
    }

    now_ms = runtime.result_deadline_ms;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_RESULT_TIMEOUT)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证重复样本既不推进稳定计数，也不刷新样本流看门狗。
 * 调用场景：主机测试入口持续提交同一计数器直到冻结样本时限。
 * 关键约束：时限边界必须按 SAMPLE_TIMEOUT 失败关闭，不能被重复帧续命。
 */
static uint32_t TestSafetyRuntime_DuplicateSampleWatchdog(void)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    uint64_t now_ms = 900ULL;
    uint64_t result_deadline_ms;
    uint64_t sample_deadline_ms;
    uint64_t sample_origin_ms;

    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    result_deadline_ms = runtime.result_deadline_ms;
    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             1U,
             config.fixed_frequency.target_frequency_hz_x1000,
             50000,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (runtime.fixed_frequency_state.stable_sample_count != 1U) ||
        (runtime.result_deadline_ms != result_deadline_ms)) {
        return 1U;
    }
    sample_origin_ms = runtime.last_sample_origin_ms;
    sample_deadline_ms = runtime.sample_deadline_ms;

    now_ms = sample_deadline_ms - 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             1U,
             config.fixed_frequency.target_frequency_hz_x1000,
             50000,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE) ||
        (runtime.last_sample_origin_ms != sample_origin_ms) ||
        (runtime.sample_deadline_ms != sample_deadline_ms) ||
        (runtime.result_deadline_ms != result_deadline_ms) ||
        (runtime.fixed_frequency_state.stable_sample_count != 1U)) {
        return 1U;
    }

    now_ms = sample_deadline_ms;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             1U,
             config.fixed_frequency.target_frequency_hz_x1000,
             50000,
             &action) != SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_SAMPLE_TIMEOUT)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证错误动作编号、类型或被篡改的签发状态不能完成待决动作。
 * 调用场景：主机测试入口的异步回执关联场景。
 * 关键约束：错配后立即锁定并以 ACTION_MISMATCH 原因输出 TRIP。
 */
static uint32_t TestSafetyRuntime_ActionMismatchTrips(void)
{
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    uint64_t now_ms = 400ULL;

    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        now_ms);
    event.start_config = SafetyTest_MakeRuntimeConfig();
    if (TestSafetyRuntime_Tick(&runtime, &event, &action) !=
        SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }

    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        now_ms);
    event.action_id = runtime.pending_action_id + 1U;
    event.action_type = runtime.pending_action;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_ACTION_MISMATCH)) {
        return 1U;
    }

    now_ms = 500ULL;
    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        now_ms);
    event.start_config = SafetyTest_MakeRuntimeConfig();
    if (TestSafetyRuntime_Tick(&runtime, &event, &action) !=
        SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }

    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        now_ms);
    event.action_id = runtime.pending_action_id;
    event.action_type = SAFETY_RUNTIME_ACTION_MOTION_STOP;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_ACTION_MISMATCH)) {
        return 1U;
    }

    now_ms = 550ULL;
    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        now_ms);
    event.start_config = SafetyTest_MakeRuntimeConfig();
    if (TestSafetyRuntime_Tick(&runtime, &event, &action) !=
        SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }

    runtime.pending_action_id++;
    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        now_ms);
    event.action_id = runtime.pending_action_id;
    event.action_type = runtime.pending_action;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_INVALID_STATE)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证端口明确失败和未知完成状态均立即进入故障锁定。
 * 调用场景：主机测试入口的端口回执异常场景。
 * 关键约束：两种异常均只输出 TRIP，并保留各自最具体原因。
 */
static uint32_t TestSafetyRuntime_PortFailureTrips(void)
{
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    uint64_t now_ms = 600ULL;

    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        now_ms);
    event.start_config = SafetyTest_MakeRuntimeConfig();
    if (TestSafetyRuntime_Tick(&runtime, &event, &action) !=
        SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    now_ms += 1ULL;
    if ((TestSafetyRuntime_CompletePending(
             &runtime,
             now_ms,
             SAFETY_RUNTIME_PORT_STATUS_FAILED,
             &action) != SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_PORT_FAILED)) {
        return 1U;
    }

    now_ms = 700ULL;
    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        now_ms);
    event.start_config = SafetyTest_MakeRuntimeConfig();
    if (TestSafetyRuntime_Tick(&runtime, &event, &action) !=
        SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    now_ms += 1ULL;
    if ((TestSafetyRuntime_CompletePending(
             &runtime,
             now_ms,
             SAFETY_RUNTIME_PORT_STATUS_UNKNOWN,
             &action) != SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_PORT_UNKNOWN)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证每种事件只接受自身定义的规范载荷组合。
 * 调用场景：输入完整性用例覆盖未用字段污染、漏填状态和未知枚举。
 * 关键约束：脏事件不得推进时基或状态；故障锁定后仍须保持首故障证据。
 */
static uint32_t TestSafetyRuntime_EventCanonicalization(void)
{
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    uint32_t restore_action_id;
    uint64_t trusted_now_ms;
    uint64_t now_ms;

    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        1000ULL);
    event.sample.frequency_hz_x1000 = 1U;
    if (TestSafetyRuntime_ExpectInvalidCanonicalEvent(
            &runtime,
            &event,
            &action) != 0U) {
        return 1U;
    }

    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        1010ULL);
    event.start_config = SafetyTest_MakeRuntimeConfig();
    event.action_id = 1U;
    if (TestSafetyRuntime_ExpectInvalidCanonicalEvent(
            &runtime,
            &event,
            &action) != 0U) {
        return 1U;
    }

    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_CANCEL,
        1020ULL);
    event.external_fault_code = 1U;
    if (TestSafetyRuntime_ExpectInvalidCanonicalEvent(
            &runtime,
            &event,
            &action) != 0U) {
        return 1U;
    }

    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT,
        1030ULL);
    event.external_fault_code = 0x1234U;
    event.sample.frequency_hz_x1000 = 1U;
    if (TestSafetyRuntime_ExpectInvalidCanonicalEvent(
            &runtime,
            &event,
            &action) != 0U) {
        return 1U;
    }

    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        (SafetyRuntimeEventType)255,
        1040ULL);
    if (TestSafetyRuntime_ExpectInvalidCanonicalEvent(
            &runtime,
            &event,
            &action) != 0U) {
        return 1U;
    }

    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        1100ULL);
    event.start_config = SafetyTest_MakeRuntimeConfig();
    if (TestSafetyRuntime_Tick(&runtime, &event, &action) !=
        SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        1101ULL);
    event.action_id = runtime.pending_action_id;
    event.action_type = runtime.pending_action;
    if (TestSafetyRuntime_ExpectInvalidCanonicalEvent(
            &runtime,
            &event,
            &action) != 0U) {
        return 1U;
    }

    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        1120ULL);
    event.start_config = SafetyTest_MakeRuntimeConfig();
    if (TestSafetyRuntime_Tick(&runtime, &event, &action) !=
        SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        1121ULL);
    event.action_id = runtime.pending_action_id;
    event.action_type = runtime.pending_action;
    event.port_status = (SafetyRuntimePortStatus)99;
    if (TestSafetyRuntime_ExpectInvalidCanonicalEvent(
            &runtime,
            &event,
            &action) != 0U) {
        return 1U;
    }

    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        1140ULL);
    event.start_config = SafetyTest_MakeRuntimeConfig();
    if (TestSafetyRuntime_Tick(&runtime, &event, &action) !=
        SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        1141ULL);
    event.action_id = runtime.pending_action_id;
    event.action_type = runtime.pending_action;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    event.motion_fact_valid = 1U;
    if (TestSafetyRuntime_ExpectInvalidCanonicalEvent(
            &runtime,
            &event,
            &action) != 0U) {
        return 1U;
    }

    now_ms = 1200ULL;
    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY,
        now_ms);
    event.sample.frequency_hz_x1000 = 5200000U;
    event.sample.sample_counter = 1U;
    event.sample.position_01mm = 1000;
    event.sample.quality_ok = 1U;
    event.external_fault_code = 1U;
    if (TestSafetyRuntime_ExpectInvalidCanonicalEvent(
            &runtime,
            &event,
            &action) != 0U) {
        return 1U;
    }

    now_ms = 1300ULL;
    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_CANCEL,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_SENSOR_STOP)) {
        return 1U;
    }
    now_ms += 1ULL;
    if ((TestSafetyRuntime_CompletePending(
             &runtime,
             now_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_RESTORE_READY)) {
        return 1U;
    }
    restore_action_id = runtime.pending_action_id;
    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED,
        now_ms);
    event.action_id = restore_action_id;
    event.action_type = SAFETY_RUNTIME_ACTION_RESTORE_READY;
    if (TestSafetyRuntime_ExpectInvalidCanonicalEvent(
            &runtime,
            &event,
            &action) != 0U) {
        return 1U;
    }

    now_ms = 1400ULL;
    if (TestSafetyRuntime_StartPendingMove(
            &runtime,
            &now_ms,
            &action) != 0U) {
        return 1U;
    }
    now_ms += 2ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        now_ms);
    event.action_id = runtime.pending_action_id;
    event.action_type = runtime.pending_action;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_FAILED;
    event.confirmed_motion_direction = runtime.pending_direction;
    event.confirmed_motion_speed_x100 = runtime.pending_speed_x100;
    event.motion_action_applied_at_ms =
        runtime.pending_started_ms + 1ULL;
    event.motion_fact_captured_at_ms = now_ms;
    event.motion_action_applied_valid = 1U;
    event.motion_fact_valid = 1U;
    if (TestSafetyRuntime_ExpectInvalidCanonicalEvent(
            &runtime,
            &event,
            &action) != 0U) {
        return 1U;
    }

    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT,
        1500ULL);
    event.external_fault_code = 0xA55AU;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_EXTERNAL)) {
        return 1U;
    }
    trusted_now_ms = runtime.last_now_ms;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        1600ULL);
    event.sample.frequency_hz_x1000 = 1U;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_EXTERNAL) ||
        (runtime.external_fault_code != 0xA55AU) ||
        (runtime.last_now_ms != trusted_now_ms) ||
        (runtime.pending_started_ms != trusted_now_ms)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证单调时基、非法样本和非规范事件载荷均失败关闭。
 * 调用场景：主机测试入口的输入完整性场景。
 * 关键约束：异常 Tick 不得保留此前 SENSOR_START 或控制动作作为输出。
 */
static uint32_t TestSafetyRuntime_TimeAndSampleIntegrity(void)
{
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    uint64_t now_ms = 800ULL;

    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        now_ms);
    event.start_config = SafetyTest_MakeRuntimeConfig();
    if (TestSafetyRuntime_Tick(&runtime, &event, &action) !=
        SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        now_ms - 1ULL);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_TIME_ROLLBACK)) {
        return 1U;
    }

    now_ms = 900ULL;
    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY,
        now_ms);
    event.sample.frequency_hz_x1000 = 5200000U;
    event.sample.sample_counter = 1U;
    event.sample.position_01mm = 1000;
    event.sample.quality_ok = 0U;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_INVALID_SAMPLE)) {
        return 1U;
    }

    if (TestSafetyRuntime_EventCanonicalization() != 0U) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证首个样本使用保留计数器值时立即失败关闭。
 * 调用场景：样本计数规则测试分别传入零和 UINT32_MAX。
 * 关键约束：保留值不得作为新会话的合法起点。
 */
static uint32_t TestSafetyRuntime_FirstCounterFault(
    uint32_t sample_counter,
    uint64_t now_ms)
{
    SafetyRuntime runtime;
    SafetyRuntimeAction action;

    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             sample_counter,
             5200000U,
             1000,
             &action) != SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_INVALID_SAMPLE)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证样本计数器禁止零值、最大值、倒序和回绕。
 * 调用场景：主机测试入口的样本序列完整性场景。
 * 关键约束：相同计数只视为重复，严格减小值必须进入 TRIP。
 */
static uint32_t TestSafetyRuntime_CounterRules(void)
{
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    uint64_t now_ms = 1000ULL;

    if ((TestSafetyRuntime_FirstCounterFault(0U, now_ms) != 0U) ||
        (TestSafetyRuntime_FirstCounterFault(UINT32_MAX, 1100ULL) != 0U)) {
        return 1U;
    }

    now_ms = 1200ULL;
    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             2U,
             5200000U,
             1000,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE)) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             1U,
             5200000U,
             1000,
             &action) != SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_INVALID_SAMPLE)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证停机动作完成前采集的快照不能越过停稳时间屏障。
 * 调用场景：主机测试入口的动作后样本新鲜度场景。
 * 关键约束：即使计数器更新，样本源时刻等于屏障时刻仍必须 TRIP。
 */
static uint32_t TestSafetyRuntime_ActionTimeBarrier(void)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    uint64_t now_ms = 1300ULL;

    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             1U,
             config.fixed_frequency.target_frequency_hz_x1000 +
                 config.fixed_frequency.deadband_hz_x1000 + 1U,
             50000,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_MOTION_MOVE)) {
        return 1U;
    }
    now_ms += 2ULL;
    if (TestSafetyRuntime_CompletePending(
            &runtime,
            now_ms,
            SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
            &action) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             2U,
             config.fixed_frequency.target_frequency_hz_x1000,
             50010,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_MOTION_STOP)) {
        return 1U;
    }
    now_ms += 2ULL;
    if (TestSafetyRuntime_CompletePending(
            &runtime,
            now_ms,
            SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
            &action) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }

    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY,
        now_ms);
    event.sample.frequency_hz_x1000 =
        config.fixed_frequency.target_frequency_hz_x1000;
    event.sample.sample_counter = 3U;
    event.sample.data_age_ms = 1U;
    event.sample.position_01mm = 50020;
    event.sample.quality_ok = 1U;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_INVALID_SAMPLE)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证算法请求越过上下位置边界时不下发运动而直接 TRIP。
 * 调用场景：主机测试入口的安全运动边界场景。
 * 关键约束：上限禁止继续上行，下限禁止继续下行，边界点本身仍可停机。
 */
static uint32_t TestSafetyRuntime_PositionDirectionLimits(void)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    uint64_t now_ms = 1400ULL;

    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             1U,
             config.fixed_frequency.target_frequency_hz_x1000 -
                 config.fixed_frequency.deadband_hz_x1000 - 1U,
             config.maximum_position_01mm,
             &action) != SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_POSITION_LIMIT)) {
        return 1U;
    }

    now_ms = 1500ULL;
    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             1U,
             config.fixed_frequency.target_frequency_hz_x1000 +
                 config.fixed_frequency.deadband_hz_x1000 + 1U,
             config.minimum_position_01mm,
             &action) != SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_POSITION_LIMIT)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证外部故障直达 TRIP，并验证活动态冻结配置每轮复核。
 * 调用场景：主机测试入口的端口故障注入和内存破坏场景。
 * 关键约束：外部故障码原样随 TRIP 输出，合法字段篡改也必须当轮失效锁定。
 */
static uint32_t TestSafetyRuntime_ExternalFaultAndFrozenConfig(void)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    SafetyRuntimeConfig result_deadline_config;
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    uint64_t now_ms = 1600ULL;

    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT,
        now_ms);
    event.external_fault_code = 0x12345678U;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (action.action_id != UINT32_MAX) ||
        (action.external_fault_code != 0x12345678U) ||
        (runtime.external_fault_code != 0x12345678U) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_EXTERNAL)) {
        return 1U;
    }

    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT,
        now_ms + 1ULL);
    event.external_fault_code = 0x87654321U;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (action.action_id != UINT32_MAX) ||
        (action.external_fault_code != 0x12345678U) ||
        (runtime.external_fault_code != 0x12345678U) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_EXTERNAL) ||
        (runtime.pending_timeout_ms != 1000U)) {
        return 1U;
    }

    /* 外部故障与待决动作期限同 Tick 到达时必须优先归类为外部故障。 */
    now_ms = 1650ULL;
    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        now_ms);
    event.start_config = config;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_SENSOR_START)) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT,
        runtime.pending_deadline_ms);
    event.external_fault_code = 0x11112222U;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (action.external_fault_code != 0x11112222U) ||
        (runtime.external_fault_code != 0x11112222U) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_EXTERNAL)) {
        return 1U;
    }

    /* 外部故障与样本期限同 Tick 到达时不得先报告样本超时。 */
    now_ms = 1670ULL;
    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT,
        runtime.sample_deadline_ms);
    event.external_fault_code = 0x33334444U;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (action.external_fault_code != 0x33334444U) ||
        (runtime.external_fault_code != 0x33334444U) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_EXTERNAL)) {
        return 1U;
    }

    /* 结果期限先于样本期限时，外部故障仍必须保持最高预分派优先级。 */
    now_ms = 1680ULL;
    result_deadline_config = config;
    result_deadline_config.sample_timeout_ms = 6000U;
    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        now_ms);
    event.start_config = result_deadline_config;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_SENSOR_START)) {
        return 1U;
    }
    now_ms += 1ULL;
    if ((TestSafetyRuntime_CompletePending(
             &runtime,
             now_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (runtime.result_deadline_ms >= runtime.sample_deadline_ms)) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT,
        runtime.result_deadline_ms);
    event.external_fault_code = 0x44445555U;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (action.external_fault_code != 0x44445555U) ||
        (runtime.external_fault_code != 0x44445555U) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_EXTERNAL)) {
        return 1U;
    }

    /* 外部故障与冻结配置损坏同 Tick 到达时不得覆盖外部故障来源。 */
    now_ms = 1690ULL;
    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    runtime.config.fixed_frequency.target_frequency_hz_x1000 += 1U;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT,
        now_ms + 1ULL);
    event.external_fault_code = 0x55556666U;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (action.external_fault_code != 0x55556666U) ||
        (runtime.external_fault_code != 0x55556666U) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_EXTERNAL)) {
        return 1U;
    }

    now_ms = 1700ULL;
    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    runtime.config.fixed_frequency.target_frequency_hz_x1000 += 1U;
    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_INVALID_CONFIG)) {
        return 1U;
    }

    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT,
        now_ms + 1ULL);
    event.external_fault_code = 0xA5A55A5AU;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (action.action_id != UINT32_MAX) ||
        (action.external_fault_code != 0U) ||
        (runtime.external_fault_code != 0U) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_INVALID_CONFIG) ||
        (runtime.pending_timeout_ms != 1000U)) {
        return 1U;
    }

    now_ms = 1750ULL;
    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        now_ms);
    event.start_config = SafetyTest_MakeRuntimeConfig();
    event.start_config.maximum_position_01mm =
        event.start_config.minimum_position_01mm;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_INVALID_CONFIG)) {
        return 1U;
    }

    now_ms = 1800ULL;
    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    /* 只放宽已冻结的位置上限，不调用验证重封印钩子。 */
    runtime.config.maximum_position_01mm += 1;
    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (action.action_id != UINT32_MAX) ||
        (action.fault_reason !=
         SAFETY_RUNTIME_FAULT_INVALID_CONFIG) ||
        (runtime.state != SAFETY_RUNTIME_STATE_FAULT_LOCKED) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_INVALID_CONFIG)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证普通动作编号耗尽后不回绕并改用保留 TRIP 编号。
 * 调用场景：主机测试入口的动作关联极限场景。
 * 关键约束：UINT32_MAX-1 是最后普通编号，TRIP 重试始终复用 UINT32_MAX。
 */
static uint32_t TestSafetyRuntime_ActionIdExhaustion(void)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    uint64_t now_ms = 1800ULL;

    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    runtime.last_action_id = UINT32_MAX - 2U;
    runtime.last_action_id_inverse = ~(UINT32_MAX - 2U);
    SafetyRuntime_ValidationSeal(&runtime);
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        now_ms);
    event.start_config = config;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_SENSOR_START) ||
        (action.action_id != (UINT32_MAX - 1U))) {
        return 1U;
    }

    now_ms += 1ULL;
    if (TestSafetyRuntime_CompletePending(
            &runtime,
            now_ms,
            SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
            &action) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             1U,
             config.fixed_frequency.target_frequency_hz_x1000 +
                 config.fixed_frequency.deadband_hz_x1000 + 1U,
             50000,
             &action) != SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (action.action_id != UINT32_MAX) ||
        (runtime.last_action_id != (UINT32_MAX - 1U)) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_ACTION_ID_EXHAUSTED)) {
        return 1U;
    }

    now_ms += (uint64_t)runtime.pending_timeout_ms;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (action.action_id != UINT32_MAX) ||
        (runtime.last_action_id != (UINT32_MAX - 1U))) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证重复样本可忽略、过大计数跳变失败关闭且跳变上限受 CRC 保护。
 * 调用场景：主机测试入口的样本计数连续性场景。
 * 关键约束：重复计数不产生动作；严格前向但超过冻结上限的计数仍属非法。
 */
static uint32_t TestSafetyRuntime_CounterDeltaLimit(void)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    uint64_t now_ms = 1900ULL;

    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             10U,
             config.fixed_frequency.target_frequency_hz_x1000,
             1000,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE)) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             10U,
             config.fixed_frequency.target_frequency_hz_x1000,
             1000,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE)) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             10U + config.maximum_sample_counter_delta + 1U,
             config.fixed_frequency.target_frequency_hz_x1000,
             1000,
             &action) != SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_INVALID_SAMPLE)) {
        return 1U;
    }

    now_ms = 1950ULL;
    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    runtime.config.maximum_sample_counter_delta += 1U;
    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_INVALID_CONFIG)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证 TRACKING 内每个新死区样本都会刷新发布载荷和有效期。
 * 调用场景：主机测试入口的连续安全测量场景。
 * 关键约束：严格更新样本产生 RESULT_PUBLISH，重复快照仍保持无动作。
 */
static uint32_t TestSafetyRuntime_TrackingRefreshPublish(void)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    uint64_t now_ms = 2000ULL;
    uint32_t sample_counter = 0U;

    if (TestSafetyRuntime_ReachPublished(
            &runtime,
            &now_ms,
            &sample_counter,
            &action) != 0U) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             sample_counter,
             config.fixed_frequency.target_frequency_hz_x1000,
             40100,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) ||
        (action.sample_counter != sample_counter) ||
        (action.position_01mm != 40100)) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_CompletePending(
             &runtime,
             now_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE) ||
        (runtime.state != SAFETY_RUNTIME_STATE_TRACKING) ||
        (runtime.result_published == 0U)) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             sample_counter,
             config.fixed_frequency.target_frequency_hz_x1000,
             40100,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证发布回执待决期间只容忍重复快照，严格新样本立即失败关闭。
 * 调用场景：主机测试入口覆盖 TRACKING 刷新发布与样本并发到达顺序。
 * 关键约束：新样本不得被待决发布吞掉，也不得在发布回执后越过重算屏障。
 */
static uint32_t TestSafetyRuntime_PublishPendingNewSampleTrips(void)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    uint64_t now_ms = 2050ULL;
    uint32_t sample_counter = 0U;

    if (TestSafetyRuntime_ReachPublished(
            &runtime,
            &now_ms,
            &sample_counter,
            &action) != 0U) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             sample_counter,
             config.fixed_frequency.target_frequency_hz_x1000,
             40100,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) ||
        (runtime.result_invalidation_required == 0U)) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             sample_counter,
             config.fixed_frequency.target_frequency_hz_x1000,
             40100,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE) ||
        (runtime.pending_action !=
         SAFETY_RUNTIME_ACTION_RESULT_PUBLISH)) {
        return 1U;
    }

    sample_counter++;
    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             sample_counter,
             config.fixed_frequency.target_frequency_hz_x1000 +
                 config.fixed_frequency.deadband_hz_x1000 + 1U,
             40110,
             &action) != SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_INVALID_EVENT) ||
        (runtime.result_published != 0U) ||
        (runtime.fixed_frequency_state.result_valid != 0U) ||
        (runtime.fixed_frequency_state.stable_sample_count != 0U) ||
        (runtime.result_invalidation_required != 0U)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证进入故障锁定时同步撤销公开结果和定频算法内部有效态。
 * 调用场景：主机测试入口在已有有效结果后注入外部故障。
 * 关键约束：当前 Tick 唯一外部动作仍为 TRIP，不另发 RESULT_INVALIDATE。
 */
static uint32_t TestSafetyRuntime_FaultRevokesResult(void)
{
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    uint64_t now_ms = 2100ULL;
    uint32_t sample_counter = 0U;

    if (TestSafetyRuntime_ReachPublished(
            &runtime,
            &now_ms,
            &sample_counter,
            &action) != 0U) {
        return 1U;
    }
    if ((runtime.result_published == 0U) ||
        (runtime.fixed_frequency_state.result_valid == 0U) ||
        (runtime.result_invalidation_required == 0U)) {
        return 1U;
    }

    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT,
        now_ms);
    event.external_fault_code = 0x55AAU;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.result_published != 0U) ||
        (runtime.fixed_frequency_state.result_valid != 0U) ||
        (runtime.fixed_frequency_state.stable_sample_count != 0U) ||
        (runtime.result_invalidation_required != 0U)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证已发布结果依赖的算法状态被破坏后不能继续保持有效。
 * 调用场景：主机测试入口分别注入稳定计数和样本观察标志损坏。
 * 关键约束：即使本轮无新样本，也必须立即以 INVALID_STATE 进入 TRIP。
 */
static uint32_t TestSafetyRuntime_PublishedStateIntegrity(void)
{
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    uint64_t now_ms = 2150ULL;
    uint32_t sample_counter = 0U;

    if (TestSafetyRuntime_ReachPublished(
            &runtime,
            &now_ms,
            &sample_counter,
            &action) != 0U) {
        return 1U;
    }
    runtime.fixed_frequency_state.stable_sample_count = 0U;
    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(SAFETY_RUNTIME_EVENT_NONE, now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_INVALID_STATE) ||
        (runtime.result_published != 0U)) {
        return 1U;
    }

    now_ms = 2175ULL;
    sample_counter = 0U;
    if (TestSafetyRuntime_ReachPublished(
            &runtime,
            &now_ms,
            &sample_counter,
            &action) != 0U) {
        return 1U;
    }
    runtime.fixed_frequency_state.sample_seen = 2U;
    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(SAFETY_RUNTIME_EVENT_NONE, now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_INVALID_STATE) ||
        (runtime.result_published != 0U)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证取消等待中的 RESULT_PUBLISH 成功后同 Tick 安排结果失效。
 * 调用场景：主机测试入口覆盖发布动作与取消事件并发到达顺序。
 * 关键约束：成功发布不得在取消态短暂遗漏后续 RESULT_INVALIDATE。
 */
static uint32_t TestSafetyRuntime_CancelPendingPublish(void)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    uint64_t now_ms = 2200ULL;
    uint32_t sample_counter = 0U;

    if (TestSafetyRuntime_ReachPublished(
            &runtime,
            &now_ms,
            &sample_counter,
            &action) != 0U) {
        return 1U;
    }
    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             sample_counter,
             config.fixed_frequency.target_frequency_hz_x1000,
             40200,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_RESULT_PUBLISH)) {
        return 1U;
    }

    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_CANCEL,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE) ||
        (runtime.state != SAFETY_RUNTIME_STATE_EXITING) ||
        (runtime.pending_action !=
         SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) ||
        (runtime.result_published != 0U) ||
        (runtime.fixed_frequency_state.result_valid != 0U) ||
        (runtime.fixed_frequency_state.stable_sample_count != 0U) ||
        (runtime.result_invalidation_required == 0U)) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_CompletePending(
             &runtime,
             now_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE) ||
        (runtime.state != SAFETY_RUNTIME_STATE_EXITING) ||
        (runtime.pending_action !=
         SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE) ||
        (runtime.result_published != 0U) ||
        (runtime.fixed_frequency_state.result_valid != 0U) ||
        (runtime.fixed_frequency_state.stable_sample_count != 0U) ||
        (runtime.result_invalidation_required == 0U)) {
        return 1U;
    }

    now_ms += 1ULL;
    if ((TestSafetyRuntime_CompletePending(
             &runtime,
             now_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_SENSOR_STOP) ||
        (runtime.result_invalidation_required != 0U) ||
        (runtime.result_published != 0U) ||
        (runtime.fixed_frequency_state.result_valid != 0U)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证 MOVE 和 STOP 成功回执必须携带动作应用证据和后续物理事实。
 * 调用场景：主机测试入口覆盖应用证据缺失、陈旧、事实矛盾和合法确认。
 * 关键约束：动作应用须晚于下发，物理事实须晚于应用且不晚于当前时刻。
 */
static uint32_t TestSafetyRuntime_MotionFacts(void)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    uint64_t now_ms = 2300ULL;

    if (TestSafetyRuntime_StartPendingMove(
            &runtime,
            &now_ms,
            &action) != 0U) {
        return 1U;
    }
    now_ms += 2ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        now_ms);
    event.action_id = runtime.pending_action_id;
    event.action_type = runtime.pending_action;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    event.motion_fact_valid = 1U;
    event.confirmed_motion_direction = runtime.pending_direction;
    event.confirmed_motion_speed_x100 = runtime.pending_speed_x100;
    event.motion_fact_captured_at_ms = now_ms;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_MOTION_FACT_INVALID)) {
        return 1U;
    }

    now_ms = 2325ULL;
    if (TestSafetyRuntime_StartPendingMove(
            &runtime,
            &now_ms,
            &action) != 0U) {
        return 1U;
    }
    now_ms += 2ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        now_ms);
    event.action_id = runtime.pending_action_id;
    event.action_type = runtime.pending_action;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    event.motion_action_applied_valid = 1U;
    event.motion_action_applied_at_ms = runtime.pending_started_ms + 1ULL;
    event.confirmed_motion_direction = runtime.pending_direction;
    event.confirmed_motion_speed_x100 = runtime.pending_speed_x100;
    event.motion_fact_captured_at_ms = now_ms;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_MOTION_FACT_INVALID)) {
        return 1U;
    }

    now_ms = 2350ULL;
    if (TestSafetyRuntime_StartPendingMove(
            &runtime,
            &now_ms,
            &action) != 0U) {
        return 1U;
    }
    now_ms += 2ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        now_ms);
    event.action_id = runtime.pending_action_id;
    event.action_type = runtime.pending_action;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    event.motion_action_applied_valid = 1U;
    event.motion_action_applied_at_ms = runtime.pending_started_ms;
    event.motion_fact_valid = 1U;
    event.confirmed_motion_direction = runtime.pending_direction;
    event.confirmed_motion_speed_x100 = runtime.pending_speed_x100;
    event.motion_fact_captured_at_ms = now_ms;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_MOTION_FACT_INVALID)) {
        return 1U;
    }

    now_ms = 2400ULL;
    if (TestSafetyRuntime_StartPendingMove(
            &runtime,
            &now_ms,
            &action) != 0U) {
        return 1U;
    }
    now_ms += 2ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        now_ms);
    event.action_id = runtime.pending_action_id;
    event.action_type = runtime.pending_action;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    event.motion_action_applied_valid = 1U;
    event.motion_action_applied_at_ms = runtime.pending_started_ms + 1ULL;
    event.motion_fact_valid = 1U;
    event.confirmed_motion_direction = runtime.pending_direction;
    event.confirmed_motion_speed_x100 =
        runtime.pending_speed_x100 + 1U;
    event.motion_fact_captured_at_ms = now_ms;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_MOTION_FACT_INVALID)) {
        return 1U;
    }

    now_ms = 2450ULL;
    if (TestSafetyRuntime_StartPendingMove(
            &runtime,
            &now_ms,
            &action) != 0U) {
        return 1U;
    }
    now_ms += 2ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        now_ms);
    event.action_id = runtime.pending_action_id;
    event.action_type = runtime.pending_action;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    event.motion_action_applied_valid = 1U;
    event.motion_action_applied_at_ms = runtime.pending_started_ms + 1ULL;
    event.motion_fact_valid = 1U;
    event.confirmed_motion_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_UP;
    event.confirmed_motion_speed_x100 = runtime.pending_speed_x100;
    event.motion_fact_captured_at_ms = now_ms;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_MOTION_FACT_INVALID)) {
        return 1U;
    }

    now_ms = 2500ULL;
    if (TestSafetyRuntime_StartPendingMove(
            &runtime,
            &now_ms,
            &action) != 0U) {
        return 1U;
    }
    now_ms += 2ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        now_ms);
    event.action_id = runtime.pending_action_id;
    event.action_type = runtime.pending_action;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    event.motion_action_applied_valid = 1U;
    event.motion_action_applied_at_ms = runtime.pending_started_ms + 1ULL;
    event.motion_fact_valid = 1U;
    event.confirmed_motion_direction = runtime.pending_direction;
    event.confirmed_motion_speed_x100 = runtime.pending_speed_x100;
    event.motion_fact_captured_at_ms = event.motion_action_applied_at_ms;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_MOTION_FACT_INVALID)) {
        return 1U;
    }

    now_ms = 2550ULL;
    if (TestSafetyRuntime_StartPendingMove(
            &runtime,
            &now_ms,
            &action) != 0U) {
        return 1U;
    }
    now_ms += 2ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        now_ms);
    event.action_id = runtime.pending_action_id;
    event.action_type = runtime.pending_action;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    event.motion_action_applied_valid = 1U;
    event.motion_action_applied_at_ms = runtime.pending_started_ms + 1ULL;
    event.motion_fact_valid = 1U;
    event.confirmed_motion_direction = runtime.pending_direction;
    event.confirmed_motion_speed_x100 = runtime.pending_speed_x100;
    event.motion_fact_captured_at_ms = now_ms + 1ULL;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_MOTION_FACT_INVALID)) {
        return 1U;
    }

    now_ms = 2600ULL;
    if (TestSafetyRuntime_StartPendingMove(
            &runtime,
            &now_ms,
            &action) != 0U) {
        return 1U;
    }
    now_ms += 2ULL;
    if (TestSafetyRuntime_CompletePending(
            &runtime,
            now_ms,
            SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
            &action) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             2U,
             config.fixed_frequency.target_frequency_hz_x1000,
             50010,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_MOTION_STOP)) {
        return 1U;
    }
    now_ms += 2ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        now_ms);
    event.action_id = runtime.pending_action_id;
    event.action_type = runtime.pending_action;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    event.motion_action_applied_valid = 1U;
    event.motion_action_applied_at_ms = runtime.pending_started_ms + 1ULL;
    event.motion_fact_valid = 1U;
    event.confirmed_motion_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    event.confirmed_motion_speed_x100 = 1U;
    event.motion_fact_captured_at_ms = now_ms;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_MOTION_FACT_INVALID)) {
        return 1U;
    }

    now_ms = 2700ULL;
    if (TestSafetyRuntime_StartPendingMove(
            &runtime,
            &now_ms,
            &action) != 0U) {
        return 1U;
    }
    now_ms += 3ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        now_ms);
    event.action_id = runtime.pending_action_id;
    event.action_type = runtime.pending_action;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    event.motion_action_applied_valid = 1U;
    event.motion_action_applied_at_ms = runtime.pending_started_ms + 1ULL;
    event.motion_fact_valid = 1U;
    event.confirmed_motion_direction = runtime.pending_direction;
    event.confirmed_motion_speed_x100 = runtime.pending_speed_x100;
    event.motion_fact_captured_at_ms = runtime.pending_started_ms + 2ULL;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE)) {
        return 1U;
    }

    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY,
        now_ms);
    event.sample.frequency_hz_x1000 =
        config.fixed_frequency.target_frequency_hz_x1000;
    event.sample.sample_counter = 2U;
    event.sample.data_age_ms = 1U;
    event.sample.position_01mm = 50010;
    event.sample.quality_ok = 1U;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_MOTION_STOP)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证状态、动作和资源事实矩阵拒绝人工封印的不可达组合。
 * 调用场景：候选运行核的入口语义故障注入测试。
 * 关键约束：重新计算 CRC 只能绕过完整性层，不能绕过独立语义矩阵。
 */
static uint32_t TestSafetyRuntime_StateActionMatrix(void)
{
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    uint64_t now_ms = 3000ULL;
    uint32_t sample_counter = 0U;

    if (TestSafetyRuntime_StartPendingMove(
            &runtime,
            &now_ms,
            &action) != 0U) {
        return 1U;
    }
    now_ms += 2ULL;
    if (TestSafetyRuntime_CompletePending(
            &runtime,
            now_ms,
            SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
            &action) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    runtime.state = SAFETY_RUNTIME_STATE_ENTERING;
    SafetyRuntime_ValidationSeal(&runtime);
    now_ms += 1ULL;
    if (TestSafetyRuntime_ExpectInvalidStateTrip(
            &runtime,
            now_ms,
            &action) != 0U) {
        return 1U;
    }

    now_ms = 3100ULL;
    if (TestSafetyRuntime_ReachPublished(
            &runtime,
            &now_ms,
            &sample_counter,
            &action) != 0U) {
        return 1U;
    }
    runtime.state = SAFETY_RUNTIME_STATE_FAULT_LOCKED;
    SafetyRuntime_ValidationSeal(&runtime);
    now_ms += 1ULL;
    if (TestSafetyRuntime_ExpectInvalidStateTrip(
            &runtime,
            now_ms,
            &action) != 0U) {
        return 1U;
    }

    now_ms = 3200ULL;
    sample_counter = 0U;
    if (TestSafetyRuntime_ReachPublished(
            &runtime,
            &now_ms,
            &sample_counter,
            &action) != 0U) {
        return 1U;
    }
    runtime.motion_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_UP;
    SafetyRuntime_ValidationSeal(&runtime);
    now_ms += 1ULL;
    if (TestSafetyRuntime_ExpectInvalidStateTrip(
            &runtime,
            now_ms,
            &action) != 0U) {
        return 1U;
    }

    now_ms = 3300ULL;
    if (TestSafetyRuntime_ReachExitingStop(
            &runtime,
            &now_ms,
            &action) != 0U) {
        return 1U;
    }
    runtime.pending_action = SAFETY_RUNTIME_ACTION_RESTORE_READY;
    runtime.stop_purpose = SAFETY_RUNTIME_STOP_PURPOSE_NONE;
    SafetyRuntime_ValidationSeal(&runtime);
    now_ms += 1ULL;
    if (TestSafetyRuntime_ExpectInvalidStateTrip(
            &runtime,
            now_ms,
            &action) != 0U) {
        return 1U;
    }

    now_ms = 3400ULL;
    if (TestSafetyRuntime_ReachExitingStop(
            &runtime,
            &now_ms,
            &action) != 0U) {
        return 1U;
    }
    runtime.pending_action = SAFETY_RUNTIME_ACTION_NONE;
    runtime.pending_action_id = 0U;
    runtime.pending_started_ms = 0ULL;
    runtime.pending_timeout_ms = 0U;
    runtime.stop_purpose = SAFETY_RUNTIME_STOP_PURPOSE_NONE;
    SafetyRuntime_ValidationSeal(&runtime);
    now_ms += 1ULL;
    return TestSafetyRuntime_ExpectInvalidStateTrip(
        &runtime,
        now_ms,
        &action);
}

/*
 * 函数用途：验证动作编号、时限起点和待决元数据的完整性与语义冗余。
 * 调用场景：候选运行核的运行对象损坏故障注入测试。
 * 关键约束：单字段损坏由 CRC/反码捕获，重封印后的非法关系由矩阵捕获。
 */
static uint32_t TestSafetyRuntime_MetadataIntegrity(void)
{
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    uint64_t now_ms = 3500ULL;

    /* 先由正常 Tick 建立并封印空闲态时间水位。 */
    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE) ||
        (runtime.state != SAFETY_RUNTIME_STATE_IDLE) ||
        (runtime.time_initialized == 0U) ||
        (runtime.last_now_ms != now_ms)) {
        return 1U;
    }

    /* 只回退已封印的水位，不调用验证重封印钩子。 */
    runtime.last_now_ms = now_ms - 2ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        now_ms - 1ULL);
    event.start_config = SafetyTest_MakeRuntimeConfig();
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (action.fault_reason != SAFETY_RUNTIME_FAULT_INVALID_STATE) ||
        (runtime.state != SAFETY_RUNTIME_STATE_FAULT_LOCKED) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_INVALID_STATE) ||
        (runtime.pending_action != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.pending_action_id != UINT32_MAX) ||
        (runtime.config_valid != 0U)) {
        return 1U;
    }

    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    runtime.last_action_id = 0U;
    runtime.last_action_id_inverse = UINT32_MAX;
    now_ms += 1ULL;
    if (TestSafetyRuntime_ExpectInvalidStateTrip(
            &runtime,
            now_ms,
            &action) != 0U) {
        return 1U;
    }

    now_ms = 3600ULL;
    if (TestSafetyRuntime_StartPendingMove(
            &runtime,
            &now_ms,
            &action) != 0U) {
        return 1U;
    }
    runtime.pending_timeout_ms += 1U;
    SafetyRuntime_ValidationSeal(&runtime);
    now_ms += 1ULL;
    if (TestSafetyRuntime_ExpectInvalidStateTrip(
            &runtime,
            now_ms,
            &action) != 0U) {
        return 1U;
    }

    now_ms = 3700ULL;
    if (TestSafetyRuntime_StartPendingMove(
            &runtime,
            &now_ms,
            &action) != 0U) {
        return 1U;
    }
    runtime.pending_action = SAFETY_RUNTIME_ACTION_NONE;
    runtime.pending_action_id = 0U;
    SafetyRuntime_ValidationSeal(&runtime);
    now_ms += 1ULL;
    if (TestSafetyRuntime_ExpectInvalidStateTrip(
            &runtime,
            now_ms,
            &action) != 0U) {
        return 1U;
    }

    now_ms = 3800ULL;
    if (TestSafetyRuntime_StartPendingMove(
            &runtime,
            &now_ms,
            &action) != 0U) {
        return 1U;
    }
    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (runtime.pending_action != SAFETY_RUNTIME_ACTION_MOTION_MOVE)) {
        return 1U;
    }
    runtime.pending_started_ms = runtime.last_now_ms;
    now_ms += 1ULL;
    if (TestSafetyRuntime_ExpectInvalidStateTrip(
            &runtime,
            now_ms,
            &action) != 0U) {
        return 1U;
    }

    now_ms = 3900ULL;
    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    runtime.sample_wait_started_ms = runtime.last_now_ms + 1ULL;
    now_ms += 1ULL;
    return TestSafetyRuntime_ExpectInvalidStateTrip(
        &runtime,
        now_ms,
        &action);
}

/*
 * 函数用途：验证样本观察与动作后屏障的反向关系不能被清标志绕过。
 * 调用场景：样本重放、倒序和动作前陈旧样本故障注入测试。
 * 关键约束：用验证钩子重封印后仍必须由语义关系在同 Tick 拒绝。
 */
static uint32_t TestSafetyRuntime_SampleBarrierIntegrity(void)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    uint64_t now_ms = 4000ULL;
    uint32_t sample_counter = 0U;

    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    now_ms += 1ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             10U,
             config.fixed_frequency.target_frequency_hz_x1000,
             50000,
             &action) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE)) {
        return 1U;
    }
    runtime.sample_observed = 0U;
    SafetyRuntime_ValidationSeal(&runtime);
    now_ms += 1ULL;
    if (TestSafetyRuntime_ExpectInvalidStateTrip(
            &runtime,
            now_ms,
            &action) != 0U) {
        return 1U;
    }

    now_ms = 4100ULL;
    if (TestSafetyRuntime_ReachPublished(
            &runtime,
            &now_ms,
            &sample_counter,
            &action) != 0U) {
        return 1U;
    }
    if (runtime.sample_barrier_valid == 0U) {
        return 1U;
    }
    runtime.sample_barrier_valid = 0U;
    SafetyRuntime_ValidationSeal(&runtime);
    now_ms += 1ULL;
    return TestSafetyRuntime_ExpectInvalidStateTrip(
        &runtime,
        now_ms,
        &action);
}

/*
 * 函数用途：验证绝对截止时间的保留上界、溢出失败关闭和 TRIP 重试标记。
 * 调用场景：候选运行核的 UINT64 边界与受检加法故障注入测试。
 * 关键约束：UINT64_MAX 不是合法截止时间；普通期限命中保留值或溢出不得部分签发动作，TRIP 零标记只允许匹配成功回执终止重试。
 */
static uint32_t TestSafetyRuntime_DeadlineArithmetic(void)
{
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeConfig config;
    SafetyRuntimeEvent event;
    uint64_t now_ms;
    uint32_t next_sample_counter = 0U;

    config = SafetyTest_MakeRuntimeConfig();
    now_ms = UINT64_MAX - (uint64_t)config.action_timeout_ms;
    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        now_ms);
    event.start_config = config;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_DEADLINE_OVERFLOW) ||
        (runtime.last_action_id != 0U) ||
        (runtime.pending_deadline_ms != UINT64_C(0))) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        now_ms + UINT64_C(1));
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_DEADLINE_OVERFLOW) ||
        (runtime.pending_deadline_ms != UINT64_C(0))) {
        return 1U;
    }
    if ((TestSafetyRuntime_CompletePending(
             &runtime,
             now_ms + UINT64_C(2),
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             &action) != SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE) ||
        (runtime.pending_action != SAFETY_RUNTIME_ACTION_NONE) ||
        (runtime.pending_deadline_ms != 0ULL) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_DEADLINE_OVERFLOW)) {
        return 1U;
    }

    now_ms = UINT64_MAX -
             (uint64_t)config.action_timeout_ms + 1ULL;
    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        now_ms);
    event.start_config = config;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_DEADLINE_OVERFLOW) ||
        (runtime.last_action_id != 0U) ||
        (runtime.pending_deadline_ms != 0ULL)) {
        return 1U;
    }

    config = SafetyTest_MakeRuntimeConfig();
    config.action_timeout_ms = 10U;
    config.sample_timeout_ms = 5U;
    config.maximum_sample_age_ms = 5U;
    config.result_timeout_ms = 100U;
    now_ms = UINT64_MAX - 20ULL;
    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        now_ms);
    event.start_config = config;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (runtime.pending_deadline_ms != (UINT64_MAX - 10ULL))) {
        return 1U;
    }
    now_ms += 1ULL;
    if ((TestSafetyRuntime_CompletePending(
             &runtime,
             now_ms,
             SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
             &action) != SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_DEADLINE_OVERFLOW) ||
        (runtime.pending_deadline_ms != 0ULL)) {
        return 1U;
    }

    now_ms = 4300ULL;
    if (TestSafetyRuntime_ReachPublished(
            &runtime,
            &now_ms,
            &next_sample_counter,
            &action) != 0U) {
        return 1U;
    }
    runtime.last_sample_origin_ms =
        UINT64_MAX -
        (uint64_t)runtime.config.sample_timeout_ms - 5ULL;
    runtime.sample_deadline_ms = UINT64_MAX - 5ULL;
    runtime.last_now_ms = runtime.last_sample_origin_ms;
    SafetyRuntime_ValidationSeal(&runtime);
    now_ms = UINT64_MAX - 6ULL;
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             next_sample_counter,
             runtime.config.fixed_frequency.target_frequency_hz_x1000,
             50000,
             &action) != SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_DEADLINE_OVERFLOW) ||
        (runtime.pending_deadline_ms != 0ULL)) {
        return 1U;
    }

    config = SafetyTest_MakeRuntimeConfig();
    now_ms = 4600ULL;
    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    now_ms += 8ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY,
        now_ms);
    event.sample.frequency_hz_x1000 =
        config.fixed_frequency.target_frequency_hz_x1000;
    event.sample.sample_counter = 1U;
    event.sample.data_age_ms = 7U;
    event.sample.position_01mm = 50000;
    event.sample.quality_ok = 1U;
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE) ||
        (runtime.last_sample_origin_ms != (now_ms - 7ULL)) ||
        (runtime.sample_deadline_ms !=
         ((now_ms - 7ULL) + (uint64_t)config.sample_timeout_ms))) {
        return 1U;
    }

    now_ms = 4700ULL;
    if (TestSafetyRuntime_ReachPublished(
            &runtime,
            &now_ms,
            &next_sample_counter,
            &action) != 0U) {
        return 1U;
    }
    now_ms = UINT64_MAX - (uint64_t)config.sample_timeout_ms;
    runtime.last_now_ms = now_ms - 1ULL;
    runtime.last_sample_origin_ms = now_ms - 1ULL;
    runtime.sample_deadline_ms =
        runtime.last_sample_origin_ms +
        (uint64_t)runtime.config.sample_timeout_ms;
    SafetyRuntime_ValidationSeal(&runtime);
    if ((TestSafetyRuntime_SubmitSample(
             &runtime,
             now_ms,
             next_sample_counter,
             config.fixed_frequency.target_frequency_hz_x1000 +
                 config.fixed_frequency.deadband_hz_x1000 + 1U,
             50000,
             &action) != SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason !=
         SAFETY_RUNTIME_FAULT_DEADLINE_OVERFLOW) ||
        (runtime.pending_deadline_ms != 0ULL)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证三个绝对截止字段的语义冗余不能被重新封印绕过。
 * 调用场景：候选运行对象的 deadline 元数据故障注入测试。
 * 关键约束：CRC 更新只能证明内容一致，不能使错误 deadline 获得合法性。
 */
static uint32_t TestSafetyRuntime_DeadlineMetadataIntegrity(void)
{
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    uint64_t now_ms = 4400ULL;

    if (SafetyRuntime_Init(&runtime) != SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        now_ms);
    event.start_config = SafetyTest_MakeRuntimeConfig();
    if (TestSafetyRuntime_Tick(&runtime, &event, &action) !=
        SAFETY_RUNTIME_RESULT_OK) {
        return 1U;
    }
    runtime.pending_deadline_ms += 1ULL;
    SafetyRuntime_ValidationSeal(&runtime);
    now_ms += 1ULL;
    if (TestSafetyRuntime_ExpectInvalidStateTrip(
            &runtime,
            now_ms,
            &action) != 0U) {
        return 1U;
    }

    now_ms = 4500ULL;
    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    runtime.sample_deadline_ms += 1ULL;
    SafetyRuntime_ValidationSeal(&runtime);
    now_ms += 1ULL;
    if (TestSafetyRuntime_ExpectInvalidStateTrip(
            &runtime,
            now_ms,
            &action) != 0U) {
        return 1U;
    }

    now_ms = 4600ULL;
    if (TestSafetyRuntime_StartActive(&runtime, &now_ms, &action) != 0U) {
        return 1U;
    }
    runtime.result_deadline_ms += 1ULL;
    SafetyRuntime_ValidationSeal(&runtime);
    now_ms += 1ULL;
    return TestSafetyRuntime_ExpectInvalidStateTrip(
        &runtime,
        now_ms,
        &action);
}

/*
 * 函数用途：验证坏配置故障净化和独立固定 TRIP 重试时限。
 * 调用场景：冻结配置损坏后的失败关闭时序测试。
 * 关键约束：损坏的 action_timeout 不得进入故障对象或延后 TRIP 重试。
 */
static uint32_t TestSafetyRuntime_CorruptConfigTripTimeout(void)
{
    SafetyRuntime runtime;
    SafetyRuntimeAction action;
    SafetyRuntimeEvent event;
    uint64_t now_ms = 4200ULL;
    uint64_t fault_started_ms;

    if (TestSafetyRuntime_StartActive(
            &runtime,
            &now_ms,
            &action) != 0U) {
        return 1U;
    }
    runtime.config.action_timeout_ms = UINT32_MAX;
    now_ms += 1ULL;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        now_ms);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_INVALID_CONFIG) ||
        (runtime.config_valid != 0U) ||
        (runtime.pending_timeout_ms != 1000U) ||
        (runtime.pending_deadline_ms !=
         (runtime.pending_started_ms + 1000ULL)) ||
        (runtime.last_action_id != 0U) ||
        (runtime.last_action_id_inverse != UINT32_MAX)) {
        return 1U;
    }

    fault_started_ms = runtime.pending_started_ms;
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        fault_started_ms + 999ULL);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE)) {
        return 1U;
    }

    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        fault_started_ms + 1000ULL);
    if ((TestSafetyRuntime_Tick(&runtime, &event, &action) !=
         SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (runtime.pending_started_ms != fault_started_ms + 1000ULL) ||
        (runtime.pending_timeout_ms != 1000U) ||
        (runtime.pending_deadline_ms != fault_started_ms + 2000ULL)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证兼容 Tick 与观测 Tick 的状态动作等价及真实转换逐字段绑定。
 * 调用场景：新增内部观测入口的正常算法提交路径测试。
 * 关键约束：期望转换由输入和前后态显式构造，不额外调用定频 Step 伪造来源。
 */
static uint32_t TestSafetyRuntime_ObservedTransition(void)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    SafetyRuntime initial_runtime;
    SafetyRuntime plain_runtime;
    SafetyRuntime observed_runtime;
    SafetyRuntimeEvent event;
    SafetyRuntimeAction setup_action;
    SafetyRuntimeAction plain_action;
    SafetyRuntimeAction observed_action;
    SafetyRuntimeTickObservation observation;
    SafetyFixedFrequencyTransition expected_transition = {0};
    SafetyRuntimeResult plain_result;
    SafetyRuntimeResult observed_result;
    uint64_t now_ms = 5000ULL;

    if (TestSafetyRuntime_StartActive(
            &initial_runtime,
            &now_ms,
            &setup_action) != 0U) {
        return 1U;
    }

    (void)memcpy(
        &plain_runtime,
        &initial_runtime,
        sizeof(plain_runtime));
    (void)memcpy(
        &observed_runtime,
        &initial_runtime,
        sizeof(observed_runtime));
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY,
        now_ms + 1ULL);
    event.sample.frequency_hz_x1000 =
        config.fixed_frequency.target_frequency_hz_x1000 +
        config.fixed_frequency.deadband_hz_x1000 +
        config.fixed_frequency.error_full_scale_hz_x1000;
    event.sample.sample_counter = 1U;
    event.sample.position_01mm = 50000;
    event.sample.quality_ok = 1U;
    (void)memset(&plain_action, 0xA5, sizeof(plain_action));
    (void)memset(&observed_action, 0xA5, sizeof(observed_action));
    (void)memset(&observation, 0xA5, sizeof(observation));

    plain_result = SafetyRuntime_Tick(
        &plain_runtime,
        &event,
        &plain_runtime,
        &plain_action);
    observed_result = SafetyRuntime_TickObserved(
        &observed_runtime,
        &event,
        &observed_runtime,
        &observed_action,
        &observation);
    if ((plain_result != SAFETY_RUNTIME_RESULT_OK) ||
        (observed_result != plain_result) ||
        (TestSafetyRuntime_ObjectRepresentationsEqual(
             (const unsigned char *)&plain_runtime,
             (const unsigned char *)&observed_runtime,
             sizeof(plain_runtime)) == 0U) ||
        (TestSafetyRuntime_ObjectRepresentationsEqual(
             (const unsigned char *)&plain_action,
             (const unsigned char *)&observed_action,
             sizeof(plain_action)) == 0U)) {
        return 1U;
    }

    expected_transition.current_state =
        initial_runtime.fixed_frequency_state;
    expected_transition.input.current_frequency_hz_x1000 =
        event.sample.frequency_hz_x1000;
    expected_transition.input.sample_counter = event.sample.sample_counter;
    expected_transition.input.active_direction =
        initial_runtime.motion_direction;
    expected_transition.next_state.last_sample_counter = 1U;
    expected_transition.next_state.stable_sample_count = 0U;
    expected_transition.next_state.sample_seen = 1U;
    expected_transition.next_state.result_valid = 0U;
    expected_transition.control.action =
        SAFETY_FIXED_FREQUENCY_ACTION_MOVE;
    expected_transition.control.desired_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
    expected_transition.control.requested_speed_x100 =
        config.fixed_frequency.max_speed_x100;
    expected_transition.control.frequency_error_hz_x1000 =
        (int64_t)config.fixed_frequency.deadband_hz_x1000 +
        (int64_t)config.fixed_frequency.error_full_scale_hz_x1000;
    expected_transition.control.stable_sample_count = 0U;
    expected_transition.control.inside_deadband = 0U;
    expected_transition.control.result_valid = 0U;

    if ((observation.transition_valid != 1U) ||
        (observation.reserved_zero != 0U) ||
        (TestSafetyRuntime_TransitionsMatch(
             &observation.transition,
             &expected_transition) == 0U) ||
        (SafetyFixedFrequency_TransitionIsCanonical(
             &config.fixed_frequency,
             &observation.transition) == 0U) ||
        (observed_action.type != SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
        (observed_action.direction !=
         observation.transition.control.desired_direction) ||
        (observed_action.speed_x100 !=
         observation.transition.control.requested_speed_x100)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证无 Step、重复样本和 Step 后故障路径只返回全零观测。
 * 调用场景：观测有效位和失败净化语义的定向回归测试。
 * 关键约束：故障向量必须先成功计算控制转换，再由位置保护拒绝最终提交。
 */
static uint32_t TestSafetyRuntime_ObservedZeroPaths(void)
{
    const SafetyRuntimeConfig config = SafetyTest_MakeRuntimeConfig();
    SafetyRuntime initial_runtime;
    SafetyRuntime runtime;
    SafetyRuntimeEvent event;
    SafetyRuntimeAction action;
    SafetyRuntimeTickObservation observation;
    uint64_t now_ms = 5100ULL;

    if (TestSafetyRuntime_StartActive(
            &initial_runtime,
            &now_ms,
            &action) != 0U) {
        return 1U;
    }

    (void)memcpy(&runtime, &initial_runtime, sizeof(runtime));
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        now_ms + 1ULL);
    (void)memset(&observation, 0xA5, sizeof(observation));
    if ((SafetyRuntime_TickObserved(
             &runtime,
             &event,
             &runtime,
             &action,
             &observation) != SAFETY_RUNTIME_RESULT_OK) ||
        (TestSafetyRuntime_ObservationIsZero(&observation) == 0U)) {
        return 1U;
    }

    (void)memcpy(&runtime, &initial_runtime, sizeof(runtime));
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY,
        now_ms + 1ULL);
    event.sample.frequency_hz_x1000 =
        config.fixed_frequency.target_frequency_hz_x1000 +
        config.fixed_frequency.error_full_scale_hz_x1000;
    event.sample.sample_counter = 1U;
    event.sample.position_01mm = 50000;
    event.sample.quality_ok = 1U;
    if ((SafetyRuntime_TickObserved(
             &runtime,
             &event,
             &runtime,
             &action,
             &observation) != SAFETY_RUNTIME_RESULT_OK) ||
        (observation.transition_valid != 1U)) {
        return 1U;
    }
    event.now_ms += 1ULL;
    (void)memset(&observation, 0xA5, sizeof(observation));
    if ((SafetyRuntime_TickObserved(
             &runtime,
             &event,
             &runtime,
             &action,
             &observation) != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE) ||
        (TestSafetyRuntime_ObservationIsZero(&observation) == 0U)) {
        return 1U;
    }

    (void)memcpy(&runtime, &initial_runtime, sizeof(runtime));
    event = TestSafetyRuntime_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY,
        now_ms + 1ULL);
    event.sample.frequency_hz_x1000 =
        config.fixed_frequency.target_frequency_hz_x1000 +
        config.fixed_frequency.error_full_scale_hz_x1000;
    event.sample.sample_counter = 1U;
    event.sample.position_01mm = config.minimum_position_01mm;
    event.sample.quality_ok = 1U;
    (void)memset(&observation, 0xA5, sizeof(observation));
    if ((SafetyRuntime_TickObserved(
             &runtime,
             &event,
             &runtime,
             &action,
             &observation) != SAFETY_RUNTIME_RESULT_FAULT_LOCKED) ||
        (runtime.fault_reason != SAFETY_RUNTIME_FAULT_POSITION_LIMIT) ||
        (action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (TestSafetyRuntime_ObservationIsZero(&observation) == 0U)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：顺序执行安全运行核全部独立主机用例并返回首个失败序号。
 * 调用场景：由 MinGW 主机编译器生成的测试程序入口调用。
 * 关键约束：零表示全部通过，非零序号可定位首个失败用例，不依赖标准输出。
 */
int main(void)
{
    static uint32_t (*const tests[])(void) = {
        TestSafetyRuntime_NormalStablePublish,
        TestSafetyRuntime_ReversalBarrier,
        TestSafetyRuntime_LeavingBandInvalidatesFirst,
        TestSafetyRuntime_CancelMovingSequence,
        TestSafetyRuntime_CancelPublishedSequence,
        TestSafetyRuntime_TimeoutsTrip,
        TestSafetyRuntime_DuplicateSampleWatchdog,
        TestSafetyRuntime_ActionMismatchTrips,
        TestSafetyRuntime_PortFailureTrips,
        TestSafetyRuntime_TimeAndSampleIntegrity,
        TestSafetyRuntime_CounterRules,
        TestSafetyRuntime_ActionTimeBarrier,
        TestSafetyRuntime_PositionDirectionLimits,
        TestSafetyRuntime_ExternalFaultAndFrozenConfig,
        TestSafetyRuntime_ActionIdExhaustion,
        TestSafetyRuntime_CounterDeltaLimit,
        TestSafetyRuntime_TrackingRefreshPublish,
        TestSafetyRuntime_PublishPendingNewSampleTrips,
        TestSafetyRuntime_FaultRevokesResult,
        TestSafetyRuntime_PublishedStateIntegrity,
        TestSafetyRuntime_CancelPendingPublish,
        TestSafetyRuntime_MotionFacts,
        TestSafetyRuntime_StateActionMatrix,
        TestSafetyRuntime_MetadataIntegrity,
        TestSafetyRuntime_SampleBarrierIntegrity,
        TestSafetyRuntime_DeadlineArithmetic,
        TestSafetyRuntime_DeadlineMetadataIntegrity,
        TestSafetyRuntime_CorruptConfigTripTimeout,
        TestSafetyRuntime_AliasGuard,
        TestSafetyRuntime_ObservedAliasGuard,
        TestSafetyRuntime_ObservedTransition,
        TestSafetyRuntime_ObservedZeroPaths,
        TestSafetyRuntime_ConfigValidator,
        TestSafetyRuntime_CancelDuringControlStop
    };
    size_t test_index;

    for (test_index = 0U;
         test_index < (sizeof(tests) / sizeof(tests[0]));
         test_index++) {
        if (tests[test_index]() != 0U) {
            return (int)test_index + 1;
        }
    }

    return 0;
}
