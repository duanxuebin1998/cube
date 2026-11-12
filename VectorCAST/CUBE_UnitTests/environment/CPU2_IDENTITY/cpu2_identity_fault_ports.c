#include "cpu2_identity_fault_ports.h"

#include <string.h>

static Cpu2IdentityFaultPlan g_fault_plan;
static Cpu2IdentityFaultObservation g_fault_observation;
static uint32_t g_fault_read_count;
static uint32_t g_fault_write_count;

/* Record port traffic without deciding whether a test passed. */
static void Cpu2IdentityFault_Record(uint8_t operation, uint32_t address,
                                    size_t length, uint8_t result)
{
    uint32_t index = g_fault_observation.io_count;
    if (index < CPU2_IDENTITY_VCAST_MAX_IO) {
        g_fault_observation.io[index].operation = operation;
        g_fault_observation.io[index].address = address;
        g_fault_observation.io[index].length = length;
        g_fault_observation.io[index].result = result;
    } else {
        g_fault_observation.io_overflow = 1U;
    }
    g_fault_observation.io_count++;
}

uint8_t Cpu2IdentityFault_Read(uint32_t address, uint8_t *data, size_t length)
{
    const uint8_t *source;
    g_fault_read_count++;
    if (g_fault_read_count == g_fault_plan.fail_read_call) {
        Cpu2IdentityFault_Record(CPU2_IDENTITY_VCAST_READ, address, length, 0U);
        return 0U;
    }
    if (address == SENSOR_SAFE_IDENTITY_SLOT_A_ADDRESS) {
        source = g_fault_plan.slot_a;
    } else if (address == SENSOR_SAFE_IDENTITY_SLOT_B_ADDRESS) {
        source = g_fault_plan.slot_b;
    } else {
        Cpu2IdentityFault_Record(CPU2_IDENTITY_VCAST_READ, address, length, 0U);
        return 0U;
    }
    if (length > SENSOR_SAFE_IDENTITY_SLOT_SIZE) {
        Cpu2IdentityFault_Record(CPU2_IDENTITY_VCAST_READ, address, length, 0U);
        return 0U;
    }
    if (g_fault_read_count == g_fault_plan.replace_read_call) {
        source = g_fault_plan.replacement;
    }
    (void)memcpy(data, source, length);
    Cpu2IdentityFault_Record(CPU2_IDENTITY_VCAST_READ, address, length, 1U);
    return 1U;
}

uint8_t Cpu2IdentityFault_Write(uint32_t address, const uint8_t *data, size_t length)
{
    uint8_t *destination;
    g_fault_write_count++;
    if (g_fault_write_count == g_fault_plan.fail_write_call) {
        Cpu2IdentityFault_Record(CPU2_IDENTITY_VCAST_WRITE, address, length, 0U);
        return 0U;
    }
    if (address == SENSOR_SAFE_IDENTITY_SLOT_A_ADDRESS) {
        destination = g_fault_plan.slot_a;
    } else if (address == SENSOR_SAFE_IDENTITY_SLOT_B_ADDRESS) {
        destination = g_fault_plan.slot_b;
    } else {
        Cpu2IdentityFault_Record(CPU2_IDENTITY_VCAST_WRITE, address, length, 0U);
        return 0U;
    }
    if (length > SENSOR_SAFE_IDENTITY_SLOT_SIZE) {
        Cpu2IdentityFault_Record(CPU2_IDENTITY_VCAST_WRITE, address, length, 0U);
        return 0U;
    }
    (void)memcpy(destination, data, length);
    Cpu2IdentityFault_Record(CPU2_IDENTITY_VCAST_WRITE, address, length, 1U);
    return 1U;
}

static void Cpu2IdentityFault_Reset(Cpu2IdentityFaultPlan plan)
{
    g_fault_plan = plan;
    (void)memset(&g_fault_observation, 0, sizeof(g_fault_observation));
    g_fault_read_count = 0U;
    g_fault_write_count = 0U;
}

static Cpu2IdentityFaultObservation Cpu2IdentityFault_Capture(
    const SensorSafeIdentityContext *context)
{
    g_fault_observation.generation = context->generation;
    g_fault_observation.next_nonce = context->next_nonce;
    g_fault_observation.reserved_high_water = context->reserved_high_water;
    g_fault_observation.initialized = context->initialized;
    return g_fault_observation;
}

Cpu2IdentityFaultObservation Cpu2IdentityFault_Initialize(Cpu2IdentityFaultPlan plan)
{
    SensorSafeIdentityContext context;
    const SensorSafeIdentityOps ops = {Cpu2IdentityFault_Read, Cpu2IdentityFault_Write};
    Cpu2IdentityFault_Reset(plan);
    (void)memset(&context, 0, sizeof(context));
    g_fault_observation.result = SensorSafeIdentity_Initialize(&context, &ops);
    return Cpu2IdentityFault_Capture(&context);
}

SensorSafeIdentityResult Cpu2IdentityFault_InvalidOps(
    uint8_t read_present, uint8_t write_present)
{
    SensorSafeIdentityContext context;
    SensorSafeIdentityOps ops;
    ops.read = (read_present != 0U) ? Cpu2IdentityFault_Read : NULL;
    ops.write = (write_present != 0U) ? Cpu2IdentityFault_Write : NULL;
    return SensorSafeIdentity_Initialize(&context, &ops);
}

Cpu2IdentityFaultObservation Cpu2IdentityFault_Next(
    Cpu2IdentityFaultPlan plan,
    uint32_t generation,
    uint32_t next_nonce,
    uint32_t reserved_high_water,
    uint8_t initialized,
    uint32_t initial_nonce)
{
    SensorSafeIdentityContext context;
    Cpu2IdentityFault_Reset(plan);
    (void)memset(&context, 0, sizeof(context));
    context.ops.read = Cpu2IdentityFault_Read;
    context.ops.write = Cpu2IdentityFault_Write;
    context.generation = generation;
    context.next_nonce = next_nonce;
    context.reserved_high_water = reserved_high_water;
    context.initialized = initialized;
    g_fault_observation.nonce = initial_nonce;
    g_fault_observation.result = SensorSafeIdentity_NextHostNonce(
        &context, &g_fault_observation.nonce);
    return Cpu2IdentityFault_Capture(&context);
}
