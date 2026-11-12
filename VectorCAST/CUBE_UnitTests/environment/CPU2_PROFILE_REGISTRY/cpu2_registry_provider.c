#include "cpu2_registry_provider.h"

#include <stdint.h>
#include <string.h>
#include "Profiles/sensor_safe_profile_dm4.h"

static SensorSafeProfileContract g_registry[CPU2_REGISTRY_CAPACITY];
static size_t g_registry_count;
static uint8_t g_empty_pointer_null;
static uint32_t g_provider_calls;
static const char g_registry_fixture_name[] = "registry fixture";

/* Construct bounded external input. No product result is judged here. */
static uint8_t Cpu2Registry_Prepare(const Cpu2RegistryPlan *plan)
{
    size_t index;
    (void)memset(g_registry, 0, sizeof(g_registry));
    g_registry_count = 0U;
    g_empty_pointer_null = 0U;
    g_provider_calls = 0U;
    if ((plan == NULL) || (plan->count > CPU2_REGISTRY_CAPACITY)) {
        return 0U;
    }
    g_registry_count = plan->count;
    g_empty_pointer_null = plan->empty_pointer_null;
    for (index = 0U; index < g_registry_count; index++) {
        const Cpu2RegistryEntry *input = &plan->entries[index];
        SensorSafeProfileContract *output = &g_registry[index];
        output->key = input->key;
        output->payload_len = input->payload_len;
        output->required_field_mask = input->required_field_mask;
        output->timing = input->timing;
        output->max_sample_counter_delta = input->max_sample_counter_delta;
        output->profile_contract_crc32 = input->profile_contract_crc32;
        output->profile_config_crc32 = input->profile_config_crc32;
        output->whole_frame_reject_diag_mask = input->whole_frame_reject_diag_mask;
        output->safety_param_manifest_version = input->safety_param_manifest_version;
        output->admission_evidence = input->admission_evidence;
        output->production_admitted = input->production_admitted;
        output->name = (input->name_present != 0U) ? g_registry_fixture_name : NULL;
    }
    return 1U;
}

/* External dependency substitute. NULL is returned only for an empty table. */
const SensorSafeProfileContract *SensorSafeProfileDm4_GetContracts(size_t *entry_count)
{
    g_provider_calls++;
    if (entry_count != NULL) {
        *entry_count = g_registry_count;
    }
    if ((g_registry_count == 0U) && (g_empty_pointer_null != 0U)) {
        return NULL;
    }
    return g_registry;
}

Cpu2RegistryLookupObservation Cpu2Registry_ObserveLookup(
    const Cpu2RegistryPlan *plan, SensorSafeProfileKey key,
    uint8_t require_production_admission)
{
    Cpu2RegistryLookupObservation actual = {0};
    const SensorSafeProfileContract *initial = &g_registry[CPU2_REGISTRY_CAPACITY - 1U];
    const SensorSafeProfileContract *selected = initial;
    size_t index;
    actual.result = SENSOR_SAFE_STATE_ERROR;
    actual.match_index = UINT32_MAX;
    actual.setup_valid = Cpu2Registry_Prepare(plan);
    if (actual.setup_valid == 0U) {
        return actual;
    }
    actual.result = SensorSafeProfile_Lookup(&key, require_production_admission, &selected);
    actual.provider_calls = g_provider_calls;
    actual.pointer_present = (selected != NULL) ? 1U : 0U;
    actual.pointer_equals_initial = (selected == initial) ? 1U : 0U;
    /* Equality with an owned slot is checked before any result dereference. */
    for (index = 0U; index < g_registry_count; index++) {
        if (selected == &g_registry[index]) {
            actual.pointer_in_registry = 1U;
            actual.match_index = (uint32_t)index;
            actual.matched_key = selected->key;
            actual.matched_config_crc = selected->profile_config_crc32;
            break;
        }
    }
    return actual;
}

Cpu2RegistryCatalogObservation Cpu2Registry_ObserveCatalog(
    const Cpu2RegistryPlan *plan, uint8_t sensor_type,
    uint8_t crc_pointer_present, uint8_t count_pointer_present)
{
    Cpu2RegistryCatalogObservation actual = {0};
    actual.result = SENSOR_SAFE_STATE_ERROR;
    actual.catalog_crc = UINT32_C(0xDEADBEEF);
    actual.catalog_count = UINT16_C(0xA55A);
    actual.setup_valid = Cpu2Registry_Prepare(plan);
    if (actual.setup_valid == 0U) {
        return actual;
    }
    actual.result = SensorSafeProfile_CalculateCatalogCrc(
        sensor_type,
        (crc_pointer_present != 0U) ? &actual.catalog_crc : NULL,
        (count_pointer_present != 0U) ? &actual.catalog_count : NULL);
    actual.provider_calls = g_provider_calls;
    return actual;
}

Cpu2RegistryEnumerationObservation Cpu2Registry_ObserveEnumeration(
    const Cpu2RegistryPlan *plan, uint8_t count_pointer_present)
{
    Cpu2RegistryEnumerationObservation actual = {0};
    const SensorSafeProfileContract *returned;
    size_t count = 42405U;
    actual.setup_valid = Cpu2Registry_Prepare(plan);
    actual.reported_count = (uint64_t)count;
    if (actual.setup_valid == 0U) {
        return actual;
    }
    returned = SensorSafeProfile_GetRegistry((count_pointer_present != 0U) ? &count : NULL);
    actual.provider_calls = g_provider_calls;
    actual.reported_count = (uint64_t)count;
    actual.pointer_present = (returned != NULL) ? 1U : 0U;
    actual.pointer_is_provider = (returned == g_registry) ? 1U : 0U;
    return actual;
}
