#ifndef CPU2_IDENTITY_FAULT_PORTS_H
#define CPU2_IDENTITY_FAULT_PORTS_H

#include "cpu2_identity_vcast_ports.h"

typedef struct {
    uint8_t slot_a[SENSOR_SAFE_IDENTITY_SLOT_SIZE];
    uint8_t slot_b[SENSOR_SAFE_IDENTITY_SLOT_SIZE];
    uint32_t fail_read_call;
    uint32_t fail_write_call;
    uint32_t replace_read_call;
    uint8_t replacement[SENSOR_SAFE_IDENTITY_SLOT_SIZE];
} Cpu2IdentityFaultPlan;

typedef struct {
    SensorSafeIdentityResult result;
    uint32_t nonce;
    uint32_t generation;
    uint32_t next_nonce;
    uint32_t reserved_high_water;
    uint8_t initialized;
    uint32_t io_count;
    uint8_t io_overflow;
    Cpu2IdentityVcastIo io[CPU2_IDENTITY_VCAST_MAX_IO];
} Cpu2IdentityFaultObservation;

/* RAM ports expose injected I/O responses and actual product observations. */
uint8_t Cpu2IdentityFault_Read(uint32_t address, uint8_t *data, size_t length);
uint8_t Cpu2IdentityFault_Write(uint32_t address, const uint8_t *data, size_t length);
Cpu2IdentityFaultObservation Cpu2IdentityFault_Initialize(Cpu2IdentityFaultPlan plan);
SensorSafeIdentityResult Cpu2IdentityFault_InvalidOps(
    uint8_t read_present, uint8_t write_present);
Cpu2IdentityFaultObservation Cpu2IdentityFault_Next(
    Cpu2IdentityFaultPlan plan,
    uint32_t generation,
    uint32_t next_nonce,
    uint32_t reserved_high_water,
    uint8_t initialized,
    uint32_t initial_nonce);

#endif
