#ifndef CPU2_IDENTITY_VCAST_PORTS_H
#define CPU2_IDENTITY_VCAST_PORTS_H

#include <stddef.h>
#include <stdint.h>

#include "Identity/sensor_safe_identity.h"

#define CPU2_IDENTITY_VCAST_MAX_IO 16U
#define CPU2_IDENTITY_VCAST_READ 1U
#define CPU2_IDENTITY_VCAST_WRITE 2U

typedef struct {
    uint8_t operation;
    uint32_t address;
    size_t length;
    uint8_t result;
} Cpu2IdentityVcastIo;

typedef struct {
    SensorSafeIdentityResult initialize_first;
    SensorSafeIdentityResult next_first;
    SensorSafeIdentityResult initialize_reboot;
    SensorSafeIdentityResult next_reboot;
    uint32_t nonce_first;
    uint32_t nonce_reboot;
    uint32_t io_count;
    uint8_t io_overflow;
    Cpu2IdentityVcastIo io[CPU2_IDENTITY_VCAST_MAX_IO];
} Cpu2IdentityVcastObservation;

/* Sequence adapters expose observations for native VectorCAST expectations. */
Cpu2IdentityVcastObservation Cpu2IdentityLegacy_BlankAndReboot(void);
Cpu2IdentityVcastObservation Cpu2IdentityLegacy_WriteFailure(void);
Cpu2IdentityVcastObservation Cpu2IdentityLegacy_CorruptedStore(void);
Cpu2IdentityVcastObservation Cpu2IdentityLegacy_SingleValidSlot(void);

#endif /* CPU2_IDENTITY_VCAST_PORTS_H */
