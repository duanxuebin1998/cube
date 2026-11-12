#ifndef VCAST_PROFILE_OBSERVER_H_
#define VCAST_PROFILE_OBSERVER_H_

#include <stdint.h>
#include "Profiles/sensor_safe_profile.h"
#include "Profiles/sensor_safe_profile_dm4.h"
#include "Core/sensor_safe_frame.h"

typedef struct {
    size_t count;
    uint64_t address;
    SensorSafeProfileContract first;
    SensorSafeProfileContract second;
} VCastProfileRegistryObservation;

typedef struct {
    SensorSafeResult result;
    uint64_t address;
    SensorSafeProfileContract contract;
} VCastProfileLookupObservation;

typedef struct {
    SensorSafeResult result;
    uint64_t address;
} VCastProfileLookupResultObservation;

typedef struct {
    SensorSafeResult result;
    uint8_t wire[SENSOR_SAFE_DM4_PAYLOAD_LEN];
} VCastProfileEncodeObservation;

typedef struct {
    SensorSafeResult lookup_result;
    SensorSafeResult required_candidate_result;
    SensorSafeResult required_production_result;
    SensorSafeResult config_result;
    uint32_t config_crc;
    SensorSafeResult encode_payload_result;
    SensorSafeResult decode_payload_result;
    SensorSafeResult encode_frame_result;
    SensorSafeResult decode_frame_result;
    SensorSafeResult decode_frame_payload_result;
    size_t frame_len;
    uint8_t payload_wire[SENSOR_SAFE_DM4_PAYLOAD_LEN];
    uint8_t frame_wire[SENSOR_SAFE_DM4_FRAME_LEN];
    SensorSafeDm4Payload decoded_payload;
    uint8_t decoded_frame_payload_len;
    uint8_t decoded_frame_len;
    uint32_t decoded_frame_crc;
    SensorSafeDm4Payload decoded_frame_payload;
} VCastProfileRoundTripObservation;

VCastProfileRegistryObservation VCastProfile_ObserveRegistry(void);
VCastProfileLookupObservation VCastProfile_LookupSnapshot(SensorSafeProfileKey key);
VCastProfileLookupResultObservation VCastProfile_LookupResult(
    SensorSafeProfileKey key, uint8_t require_production_admission);
VCastProfileEncodeObservation VCastProfile_EncodePayload(SensorSafeDm4Payload payload);
VCastProfileRoundTripObservation VCastProfile_RoundTrip(
    SensorSafeDm4Payload payload, SensorSafeRuntimeReportFields fields);

SensorSafeResult VCastProfile_EncodePayloadWithBuffer(
    const SensorSafeDm4Payload *payload, uint8_t *buffer);

#endif /* VCAST_PROFILE_OBSERVER_H_ */
