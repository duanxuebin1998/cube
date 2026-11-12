/* Observations and call sequencing only. VectorCAST owns every expectation. */
#include "profile_observer.h"

VCastProfileRegistryObservation VCastProfile_ObserveRegistry(void)
{
    VCastProfileRegistryObservation actual = {0};
    const SensorSafeProfileContract *registry =
        SensorSafeProfile_GetRegistry(&actual.count);
    actual.address = (uint64_t)(uintptr_t)registry;
    if ((registry != NULL) && (actual.count >= 1U)) {
        actual.first = registry[0];
    }
    if ((registry != NULL) && (actual.count >= 2U)) {
        actual.second = registry[1];
    }
    return actual;
}

VCastProfileLookupObservation VCastProfile_LookupSnapshot(SensorSafeProfileKey key)
{
    VCastProfileLookupObservation actual = {0};
    const SensorSafeProfileContract *contract = NULL;
    actual.result = SensorSafeProfile_Lookup(&key, 0U, &contract);
    actual.address = (uint64_t)(uintptr_t)contract;
    if (contract != NULL) {
        actual.contract = *contract;
    }
    return actual;
}

VCastProfileLookupResultObservation VCastProfile_LookupResult(
    SensorSafeProfileKey key, uint8_t require_production_admission)
{
    VCastProfileLookupResultObservation actual = {0};
    const SensorSafeProfileContract *contract = SensorSafeProfile_GetRegistry(NULL);
    actual.result = SensorSafeProfile_Lookup(
        &key, require_production_admission, &contract);
    actual.address = (uint64_t)(uintptr_t)contract;
    return actual;
}

VCastProfileEncodeObservation VCastProfile_EncodePayload(SensorSafeDm4Payload payload)
{
    VCastProfileEncodeObservation actual = {0};
    actual.result = SensorSafeProfileDm4_EncodePayload(&payload, actual.wire);
    return actual;
}

VCastProfileRoundTripObservation VCastProfile_RoundTrip(
    SensorSafeDm4Payload payload, SensorSafeRuntimeReportFields fields)
{
    VCastProfileRoundTripObservation actual = {0};
    SensorSafeRuntimeReport decoded_frame = {0};
    const SensorSafeProfileContract *contract = NULL;
    actual.lookup_result = SensorSafeProfile_Lookup(&fields.profile_key, 0U, &contract);
    actual.required_candidate_result = SensorSafeProfileDm4_CheckRequiredFields(contract, &payload, 0U);
    actual.required_production_result = SensorSafeProfileDm4_CheckRequiredFields(contract, &payload, 1U);
    actual.config_result = SensorSafeProfile_CalculateConfigCrc(contract, &actual.config_crc);
    actual.encode_payload_result = SensorSafeProfileDm4_EncodePayload(&payload, actual.payload_wire);
    actual.decode_payload_result = SensorSafeProfileDm4_DecodePayload(
        actual.payload_wire, SENSOR_SAFE_DM4_PAYLOAD_LEN, &actual.decoded_payload);
    fields.profile_config_crc32 = actual.config_crc;
    fields.profile_payload = actual.payload_wire;
    fields.profile_payload_len = SENSOR_SAFE_DM4_PAYLOAD_LEN;
    actual.encode_frame_result = SensorSafeFrame_EncodeRuntimeReport(
        &fields, actual.frame_wire, sizeof(actual.frame_wire), &actual.frame_len);
    if (actual.frame_len > sizeof(actual.frame_wire)) {
        return actual;
    }
    actual.decode_frame_result = SensorSafeFrame_DecodeRuntimeReport(
        actual.frame_wire, actual.frame_len, &decoded_frame);
    actual.decoded_frame_payload_len = decoded_frame.fields.profile_payload_len;
    actual.decoded_frame_len = decoded_frame.frame_len;
    actual.decoded_frame_crc = decoded_frame.received_crc32c;
    actual.decode_frame_payload_result = SensorSafeProfileDm4_DecodePayload(
        decoded_frame.fields.profile_payload, decoded_frame.fields.profile_payload_len,
        &actual.decoded_frame_payload);
    return actual;
}

/* Preserve an explicit pointer parameter for the native NULL-buffer scenario. */
SensorSafeResult VCastProfile_EncodePayloadWithBuffer(
    const SensorSafeDm4Payload *payload, uint8_t *buffer)
{
    return SensorSafeProfileDm4_EncodePayload(payload, buffer);
}
