/*
 * RAM storage ports and sequence adapters for the four legacy identity cases.
 * Adapters contain no expected-value comparisons or pass/fail decisions.
 * VectorCAST evaluates return fields and I/O observations from the test script.
 */
#include "cpu2_identity_vcast_ports.h"

#include <string.h>

#define CPU2_IDENTITY_VCAST_STORE_SIZE (2U * SENSOR_SAFE_IDENTITY_SLOT_SIZE)

static uint8_t g_identity_store[CPU2_IDENTITY_VCAST_STORE_SIZE];
static uint8_t g_identity_fail_write;
static Cpu2IdentityVcastObservation g_identity_observation;

static void Cpu2IdentityPort_RecordIo(uint8_t operation,
                                     uint32_t address,
                                     size_t length,
                                     uint8_t result)
{
    uint32_t index = g_identity_observation.io_count;

    if (index < CPU2_IDENTITY_VCAST_MAX_IO) {
        g_identity_observation.io[index].operation = operation;
        g_identity_observation.io[index].address = address;
        g_identity_observation.io[index].length = length;
        g_identity_observation.io[index].result = result;
    } else {
        g_identity_observation.io_overflow = 1U;
    }
    g_identity_observation.io_count++;
}

/* Match the original two-address, at-most-one-slot read callback. */
static uint8_t Cpu2IdentityPort_Read(uint32_t address,
                                    uint8_t *data,
                                    size_t length)
{
    size_t offset;

    if (address == SENSOR_SAFE_IDENTITY_SLOT_A_ADDRESS) {
        offset = 0U;
    } else if (address == SENSOR_SAFE_IDENTITY_SLOT_B_ADDRESS) {
        offset = SENSOR_SAFE_IDENTITY_SLOT_SIZE;
    } else {
        Cpu2IdentityPort_RecordIo(CPU2_IDENTITY_VCAST_READ, address, length, 0U);
        return 0U;
    }
    if (length > SENSOR_SAFE_IDENTITY_SLOT_SIZE) {
        Cpu2IdentityPort_RecordIo(CPU2_IDENTITY_VCAST_READ, address, length, 0U);
        return 0U;
    }
    (void)memcpy(data, &g_identity_store[offset], length);
    Cpu2IdentityPort_RecordIo(CPU2_IDENTITY_VCAST_READ, address, length, 1U);
    return 1U;
}

/* Match the original global write-failure switch and storage update behavior. */
static uint8_t Cpu2IdentityPort_Write(uint32_t address,
                                     const uint8_t *data,
                                     size_t length)
{
    size_t offset;

    if (g_identity_fail_write != 0U) {
        Cpu2IdentityPort_RecordIo(CPU2_IDENTITY_VCAST_WRITE, address, length, 0U);
        return 0U;
    }
    if (address == SENSOR_SAFE_IDENTITY_SLOT_A_ADDRESS) {
        offset = 0U;
    } else if (address == SENSOR_SAFE_IDENTITY_SLOT_B_ADDRESS) {
        offset = SENSOR_SAFE_IDENTITY_SLOT_SIZE;
    } else {
        Cpu2IdentityPort_RecordIo(CPU2_IDENTITY_VCAST_WRITE, address, length, 0U);
        return 0U;
    }
    if (length > SENSOR_SAFE_IDENTITY_SLOT_SIZE) {
        Cpu2IdentityPort_RecordIo(CPU2_IDENTITY_VCAST_WRITE, address, length, 0U);
        return 0U;
    }
    (void)memcpy(&g_identity_store[offset], data, length);
    Cpu2IdentityPort_RecordIo(CPU2_IDENTITY_VCAST_WRITE, address, length, 1U);
    return 1U;
}

static void Cpu2IdentityPort_Reset(void)
{
    (void)memset(g_identity_store, 0xFF, sizeof(g_identity_store));
    (void)memset(&g_identity_observation, 0, sizeof(g_identity_observation));
    g_identity_fail_write = 0U;
}

Cpu2IdentityVcastObservation Cpu2IdentityLegacy_BlankAndReboot(void)
{
    SensorSafeIdentityContext first;
    SensorSafeIdentityContext rebooted;
    SensorSafeIdentityOps ops = {Cpu2IdentityPort_Read, Cpu2IdentityPort_Write};

    Cpu2IdentityPort_Reset();
    g_identity_observation.initialize_first =
        SensorSafeIdentity_Initialize(&first, &ops);
    g_identity_observation.next_first =
        SensorSafeIdentity_NextHostNonce(&first, &g_identity_observation.nonce_first);
    g_identity_observation.initialize_reboot =
        SensorSafeIdentity_Initialize(&rebooted, &ops);
    g_identity_observation.next_reboot =
        SensorSafeIdentity_NextHostNonce(&rebooted, &g_identity_observation.nonce_reboot);
    return g_identity_observation;
}

Cpu2IdentityVcastObservation Cpu2IdentityLegacy_WriteFailure(void)
{
    SensorSafeIdentityContext context;
    SensorSafeIdentityOps ops = {Cpu2IdentityPort_Read, Cpu2IdentityPort_Write};

    Cpu2IdentityPort_Reset();
    g_identity_fail_write = 1U;
    g_identity_observation.initialize_first =
        SensorSafeIdentity_Initialize(&context, &ops);
    return g_identity_observation;
}

Cpu2IdentityVcastObservation Cpu2IdentityLegacy_CorruptedStore(void)
{
    SensorSafeIdentityContext context;
    SensorSafeIdentityOps ops = {Cpu2IdentityPort_Read, Cpu2IdentityPort_Write};

    Cpu2IdentityPort_Reset();
    g_identity_store[3] = 0x11U;
    g_identity_store[SENSOR_SAFE_IDENTITY_SLOT_SIZE + 7U] = 0x22U;
    g_identity_observation.initialize_first =
        SensorSafeIdentity_Initialize(&context, &ops);
    return g_identity_observation;
}

Cpu2IdentityVcastObservation Cpu2IdentityLegacy_SingleValidSlot(void)
{
    SensorSafeIdentityContext first;
    SensorSafeIdentityContext rebooted;
    SensorSafeIdentityOps ops = {Cpu2IdentityPort_Read, Cpu2IdentityPort_Write};

    Cpu2IdentityPort_Reset();
    g_identity_observation.initialize_first =
        SensorSafeIdentity_Initialize(&first, &ops);
    (void)memset(&g_identity_store[SENSOR_SAFE_IDENTITY_SLOT_SIZE],
                 0xFF,
                 SENSOR_SAFE_IDENTITY_SLOT_SIZE);
    g_identity_observation.initialize_reboot =
        SensorSafeIdentity_Initialize(&rebooted, &ops);
    return g_identity_observation;
}
