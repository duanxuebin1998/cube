#ifndef CPU2_REGISTRY_PROVIDER_H_
#define CPU2_REGISTRY_PROVIDER_H_

#include <stddef.h>
#include <stdint.h>
#include "Profiles/sensor_safe_profile.h"

#define CPU2_REGISTRY_CAPACITY 17U

/* Value-only representation of an external registry contract. */
typedef struct {
    SensorSafeProfileKey key;
    uint8_t payload_len;
    uint16_t required_field_mask;
    SensorSafeProfileTiming timing;
    uint32_t max_sample_counter_delta;
    uint32_t profile_contract_crc32;
    uint32_t profile_config_crc32;
    uint16_t whole_frame_reject_diag_mask;
    uint16_t safety_param_manifest_version;
    uint32_t admission_evidence;
    uint8_t production_admitted;
    uint8_t name_present;
} Cpu2RegistryEntry;

typedef struct {
    size_t count;
    uint8_t empty_pointer_null;
    Cpu2RegistryEntry entries[CPU2_REGISTRY_CAPACITY];
} Cpu2RegistryPlan;

typedef struct {
    uint8_t setup_valid;
    uint32_t provider_calls;
    SensorSafeResult result;
    uint8_t pointer_present;
    uint8_t pointer_in_registry;
    uint8_t pointer_equals_initial;
    uint32_t match_index;
    SensorSafeProfileKey matched_key;
    uint32_t matched_config_crc;
} Cpu2RegistryLookupObservation;

typedef struct {
    uint8_t setup_valid;
    uint32_t provider_calls;
    SensorSafeResult result;
    uint32_t catalog_crc;
    uint16_t catalog_count;
} Cpu2RegistryCatalogObservation;

typedef struct {
    uint8_t setup_valid;
    uint32_t provider_calls;
    uint64_t reported_count;
    uint8_t pointer_present;
    uint8_t pointer_is_provider;
} Cpu2RegistryEnumerationObservation;

Cpu2RegistryLookupObservation Cpu2Registry_ObserveLookup(
    const Cpu2RegistryPlan *plan, SensorSafeProfileKey key,
    uint8_t require_production_admission);
Cpu2RegistryCatalogObservation Cpu2Registry_ObserveCatalog(
    const Cpu2RegistryPlan *plan, uint8_t sensor_type,
    uint8_t crc_pointer_present, uint8_t count_pointer_present);
Cpu2RegistryEnumerationObservation Cpu2Registry_ObserveEnumeration(
    const Cpu2RegistryPlan *plan, uint8_t count_pointer_present);

#endif /* CPU2_REGISTRY_PROVIDER_H_ */
