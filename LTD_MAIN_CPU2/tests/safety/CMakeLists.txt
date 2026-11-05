# Safety host C programs: compile/link only; no test or Python execution.
cmake_minimum_required(VERSION 3.20)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(CPU2_SAFETY_HOST_TESTS C)
endif()

get_filename_component(CPU2_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
set(SAFETY_ROOT "${CPU2_ROOT}/Services/Safety")
set(SENSOR_SAFE_ROOT "${CPU2_ROOT}/Services/Sensor/Protocols/SensorSafe")
set(SAFETY_HOST_ROOT "${CMAKE_CURRENT_LIST_DIR}")
set(SAFETY_CANDIDATE_ROOT "${CMAKE_CURRENT_LIST_DIR}/candidate")

# Keep each program's existing production/candidate closure explicit.
# test_safety_fram_arbiter.c remains outside this build: its separate entry
# supplies the HAL model headers. No HAL model is generated here.
function(cpu2_add_safety_host name test_source)
    cmake_parse_arguments(SAFETY_TEST "" "" "PRODUCTION;CANDIDATE" ${ARGN})
    set(sources "${SAFETY_HOST_ROOT}/${test_source}")
    foreach(source IN LISTS SAFETY_TEST_PRODUCTION)
        list(APPEND sources "${SAFETY_ROOT}/${source}")
    endforeach()
    foreach(source IN LISTS SAFETY_TEST_CANDIDATE)
        list(APPEND sources "${SAFETY_CANDIDATE_ROOT}/${source}")
    endforeach()

    set(target "test_safety_${name}")
    add_executable(${target} ${sources})
    set_target_properties(${target} PROPERTIES
        C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
    target_compile_definitions(${target} PRIVATE SAFETY_RUNTIME_VALIDATION_HOOKS=1)
    target_include_directories(${target} PRIVATE
        "${CPU2_ROOT}/Services/Utilities"
        "${SAFETY_CANDIDATE_ROOT}"
        "${SAFETY_ROOT}/Public"
        "${SAFETY_ROOT}/Internal/Core"
        "${SAFETY_ROOT}/Internal/Config"
        "${SAFETY_ROOT}/Internal/Input"
        "${SAFETY_ROOT}/Internal/Measure"
        "${SAFETY_ROOT}/Internal/Result"
        "${SAFETY_ROOT}/Core"
        "${SAFETY_ROOT}/Config"
        "${SAFETY_ROOT}/Input"
        "${SAFETY_ROOT}/Measure/InterfaceLevel"
        "${CPU2_ROOT}/Services/ParamStorage"
        "${SENSOR_SAFE_ROOT}")
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /WX)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Werror)
    endif()
endfunction()

# Shared source lists preserve each target's explicit closure and separate compile definitions.
set(SAFETY_HOST_DM4_PROFILE_SOURCES
    ../Sensor/Protocols/SensorSafe/Profiles/sensor_safe_profile.c
    ../Sensor/Protocols/SensorSafe/Profiles/sensor_safe_profile_dm4.c
    ../Sensor/Protocols/SensorSafe/Core/sensor_safe_crc32c.c
)
set(SAFETY_HOST_RESOLVED_CONFIG_SOURCES
    Config/safety_resolved_timing.c
    Config/safety_config_snapshot.c
)
set(SAFETY_HOST_RUNTIME_SOURCES
    Measure/InterfaceLevel/safety_fixed_frequency.c
    Core/safety_deadline.c
    Core/safety_runtime.c
)

cpu2_add_safety_host(
    dm4_profile2
    test_sensor_safe_dm4_profile2.c
    PRODUCTION
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
        ../Sensor/Protocols/SensorSafe/Core/sensor_safe_frame.c
)
set(SAFETY_HOST_SESSION_CANDIDATE_SOURCES
    safety_config_generation_candidate.c
    safety_resolved_timing_envelope_candidate.c
    safety_resolved_timing_constraints_candidate.c
    safety_session_config_candidate.c
    safety_output_config_candidate.c
)

cpu2_add_safety_host(
    deadline
    test_safety_deadline.c
    PRODUCTION
        Core/safety_deadline.c
)

cpu2_add_safety_host(
    fixed_frequency
    test_safety_fixed_frequency.c
    PRODUCTION
        Measure/InterfaceLevel/safety_fixed_frequency.c
)

cpu2_add_safety_host(
    motion_protection
    test_safety_motion_protection.c
    PRODUCTION
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
        Measure/InterfaceLevel/safety_motion_protection.c
)

cpu2_add_safety_host(
    config_snapshot
    test_safety_config_snapshot.c
    PRODUCTION
        Config/safety_config_snapshot.c
        Config/safety_config_source.c
        ../Sensor/Protocols/SensorSafe/Core/sensor_safe_crc32c.c
    CANDIDATE
        safety_config_generation_candidate.c
)

cpu2_add_safety_host(
    resolved_timing
    test_safety_resolved_timing.c
    PRODUCTION
        ${SAFETY_HOST_RESOLVED_CONFIG_SOURCES}
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
)

cpu2_add_safety_host(
    resolved_timing_envelope
    test_safety_resolved_timing_envelope.c
    PRODUCTION
        ${SAFETY_HOST_RESOLVED_CONFIG_SOURCES}
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
    CANDIDATE
        safety_resolved_timing_envelope_candidate.c
)

cpu2_add_safety_host(
    resolved_timing_constraints
    test_safety_resolved_timing_constraints.c
    PRODUCTION
        ${SAFETY_HOST_RESOLVED_CONFIG_SOURCES}
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
    CANDIDATE
        safety_resolved_timing_envelope_candidate.c
        safety_resolved_timing_constraints_candidate.c
)

cpu2_add_safety_host(
    session_config
    test_safety_session_config.c
    PRODUCTION
        ${SAFETY_HOST_RESOLVED_CONFIG_SOURCES}
        Config/safety_fixed_frequency_config.c
        Measure/InterfaceLevel/safety_fixed_frequency.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
    CANDIDATE
        ${SAFETY_HOST_SESSION_CANDIDATE_SOURCES}
)

cpu2_add_safety_host(
    interface_pipeline
    test_safety_interface_pipeline.c
    PRODUCTION
        Output/safety_ao_output.c
        Output/safety_relay_output.c
        Output/safety_output_targets.c
        ${SAFETY_HOST_RESOLVED_CONFIG_SOURCES}
        Config/safety_fixed_frequency_config.c
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
        Result/safety_result_content.c
        Input/safety_fixed_frequency_input.c
        Input/safety_position_coordinate.c
        Measure/InterfaceLevel/safety_fixed_frequency.c
        Measure/InterfaceLevel/safety_motion_protection.c
        Core/safety_deadline.c
        Core/safety_runtime.c
    CANDIDATE
        safety_config_generation_candidate.c
        safety_motion_input_source_candidate.c
        safety_output_binding_candidate.c
        safety_resolved_timing_envelope_candidate.c
        safety_resolved_timing_constraints_candidate.c
        safety_session_config_candidate.c
        safety_output_config_candidate.c
        safety_position_coordinate_candidate.c
        safety_position_input_binding_candidate.c
        safety_position_input_source_candidate.c
        safety_result_gate_candidate.c
        safety_result_invalidate_candidate.c
        safety_result_payload_seqlock_candidate.c
        safety_result_publish_candidate.c
        safety_result_update_publish_candidate.c
        safety_result_snapshot_candidate.c
        safety_runtime_fault_handoff_candidate.c
        safety_runtime_fault_result_close_candidate.c
        safety_runtime_ingress_candidate.c
        safety_runtime_owner_candidate.c
        safety_runtime_projection_candidate.c
        safety_runtime_result_binding_candidate.c
        safety_runtime_result_port_candidate.c
        safety_sensor_input_source_candidate.c
        safety_stable_result_candidate.c
)

cpu2_add_safety_host(
    runtime
    test_safety_runtime.c
    PRODUCTION
        ${SAFETY_HOST_RUNTIME_SOURCES}
        ../Sensor/Protocols/SensorSafe/Core/sensor_safe_crc32c.c
)

cpu2_add_safety_host(
    runtime_owner
    test_safety_runtime_owner.c
    PRODUCTION
        ${SAFETY_HOST_RUNTIME_SOURCES}
        ../Sensor/Protocols/SensorSafe/Core/sensor_safe_crc32c.c
    CANDIDATE
        safety_runtime_owner_candidate.c
)

cpu2_add_safety_host(
    runtime_result_port
    test_safety_runtime_result_port.c
    PRODUCTION
        ${SAFETY_HOST_RESOLVED_CONFIG_SOURCES}
        Config/safety_fixed_frequency_config.c
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
        Result/safety_result_content.c
        Input/safety_fixed_frequency_input.c
        Input/safety_position_coordinate.c
        Measure/InterfaceLevel/safety_fixed_frequency.c
        Measure/InterfaceLevel/safety_motion_protection.c
        Core/safety_deadline.c
        Core/safety_runtime.c
    CANDIDATE
        ${SAFETY_HOST_SESSION_CANDIDATE_SOURCES}
        safety_position_coordinate_candidate.c
        safety_position_input_binding_candidate.c
        safety_runtime_owner_candidate.c
        safety_runtime_projection_candidate.c
        safety_runtime_result_binding_candidate.c
        safety_runtime_result_port_candidate.c
)

cpu2_add_safety_host(
    result_publish
    test_safety_result_publish.c
    PRODUCTION
        ${SAFETY_HOST_RESOLVED_CONFIG_SOURCES}
        Config/safety_fixed_frequency_config.c
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
        Result/safety_result_content.c
        Input/safety_fixed_frequency_input.c
        Input/safety_position_coordinate.c
        Measure/InterfaceLevel/safety_fixed_frequency.c
        Measure/InterfaceLevel/safety_motion_protection.c
        Core/safety_deadline.c
        Core/safety_runtime.c
    CANDIDATE
        ${SAFETY_HOST_SESSION_CANDIDATE_SOURCES}
        safety_position_coordinate_candidate.c
        safety_position_input_binding_candidate.c
        safety_result_gate_candidate.c
        safety_result_payload_seqlock_candidate.c
        safety_result_publish_candidate.c
        safety_result_snapshot_candidate.c
        safety_runtime_owner_candidate.c
        safety_runtime_projection_candidate.c
        safety_runtime_result_binding_candidate.c
        safety_runtime_result_port_candidate.c
        safety_stable_result_candidate.c
)

cpu2_add_safety_host(
    result_update_publish
    test_safety_result_update_publish.c
    PRODUCTION
        ${SAFETY_HOST_RESOLVED_CONFIG_SOURCES}
        Config/safety_fixed_frequency_config.c
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
        Result/safety_result_content.c
        Input/safety_fixed_frequency_input.c
        Input/safety_position_coordinate.c
        Measure/InterfaceLevel/safety_fixed_frequency.c
        Measure/InterfaceLevel/safety_motion_protection.c
        Core/safety_deadline.c
        Core/safety_runtime.c
    CANDIDATE
        ${SAFETY_HOST_SESSION_CANDIDATE_SOURCES}
        safety_position_coordinate_candidate.c
        safety_position_input_binding_candidate.c
        safety_result_gate_candidate.c
        safety_result_payload_seqlock_candidate.c
        safety_result_publish_candidate.c
        safety_result_update_publish_candidate.c
        safety_result_snapshot_candidate.c
        safety_runtime_owner_candidate.c
        safety_runtime_projection_candidate.c
        safety_runtime_result_binding_candidate.c
        safety_runtime_result_port_candidate.c
        safety_stable_result_candidate.c
)

cpu2_add_safety_host(
    input_snapshot
    test_safety_input_snapshot.c
    PRODUCTION
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
)

cpu2_add_safety_host(
    result_content
    test_safety_result_content.c
    PRODUCTION
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
        Result/safety_result_content.c
)

cpu2_add_safety_host(
    stable_result
    test_safety_stable_result.c
    PRODUCTION
        Config/safety_config_snapshot.c
        Config/safety_fixed_frequency_config.c
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
        Result/safety_result_content.c
        Input/safety_fixed_frequency_input.c
        Measure/InterfaceLevel/safety_fixed_frequency.c
        Core/safety_deadline.c
    CANDIDATE
        safety_stable_result_candidate.c
)

cpu2_add_safety_host(
    result_gate
    test_safety_result_gate.c
    PRODUCTION
        Config/safety_config_snapshot.c
        Config/safety_fixed_frequency_config.c
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
        Result/safety_result_content.c
        Input/safety_fixed_frequency_input.c
        Measure/InterfaceLevel/safety_fixed_frequency.c
        Core/safety_deadline.c
    CANDIDATE
        safety_stable_result_candidate.c
        safety_result_gate_candidate.c
        safety_runtime_fault_handoff_candidate.c
        safety_runtime_fault_result_close_candidate.c
)

cpu2_add_safety_host(
    result_invalidate
    test_safety_result_invalidate.c
    PRODUCTION
        Config/safety_config_snapshot.c
        Config/safety_fixed_frequency_config.c
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
        Result/safety_result_content.c
        Input/safety_fixed_frequency_input.c
        ${SAFETY_HOST_RUNTIME_SOURCES}
    CANDIDATE
        safety_stable_result_candidate.c
        safety_result_gate_candidate.c
        safety_runtime_owner_candidate.c
        safety_result_invalidate_candidate.c
)

cpu2_add_safety_host(
    result_payload_seqlock
    test_safety_result_payload_seqlock.c
    PRODUCTION
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
        Result/safety_result_content.c
    CANDIDATE
        safety_result_payload_seqlock_candidate.c
)

cpu2_add_safety_host(
    result_snapshot
    test_safety_result_snapshot.c
    PRODUCTION
        Config/safety_config_snapshot.c
        Config/safety_fixed_frequency_config.c
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
        Result/safety_result_content.c
        Input/safety_fixed_frequency_input.c
        Measure/InterfaceLevel/safety_fixed_frequency.c
        Core/safety_deadline.c
    CANDIDATE
        safety_stable_result_candidate.c
        safety_result_gate_candidate.c
        safety_result_payload_seqlock_candidate.c
        safety_result_snapshot_candidate.c
)

cpu2_add_safety_host(
    fixed_frequency_input
    test_safety_fixed_frequency_input.c
    PRODUCTION
        Config/safety_config_snapshot.c
        Config/safety_fixed_frequency_config.c
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
        Input/safety_fixed_frequency_input.c
        Measure/InterfaceLevel/safety_fixed_frequency.c
        Core/safety_deadline.c
)

cpu2_add_safety_host(
    motion_clearance
    test_safety_motion_clearance.c
    PRODUCTION
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
        Measure/InterfaceLevel/safety_motion_protection.c
)

cpu2_add_safety_host(
    position_coordinate
    test_safety_position_coordinate.c
    PRODUCTION
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
        Input/safety_position_coordinate.c
    CANDIDATE
        safety_position_coordinate_candidate.c
)

cpu2_add_safety_host(
    position_input_binding
    test_safety_position_input_binding.c
    PRODUCTION
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
        Input/safety_position_coordinate.c
    CANDIDATE
        safety_position_coordinate_candidate.c
        safety_position_input_binding_candidate.c
)

cpu2_add_safety_host(
    resource_ledger
    test_safety_resource_ledger.c
    PRODUCTION
        ../Sensor/Protocols/SensorSafe/Core/sensor_safe_crc32c.c
    CANDIDATE
        safety_resource_ledger_candidate.c
)

cpu2_add_safety_host(
    preemption_admission
    test_safety_preemption_admission.c
    PRODUCTION
        ../Sensor/Protocols/SensorSafe/Core/sensor_safe_crc32c.c
    CANDIDATE
        safety_preemption_admission_candidate.c
)

cpu2_add_safety_host(
    admission
    test_safety_admission.c
    PRODUCTION
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
)

cpu2_add_safety_host(
    sensor_safe_transaction_sequence
    test_sensor_safe_transaction_sequence.c
    PRODUCTION
        ../Sensor/Protocols/SensorSafe/Core/sensor_safe_crc32c.c
        ../Sensor/Protocols/SensorSafe/Core/sensor_safe_frame.c
        ../Sensor/Protocols/SensorSafe/Core/sensor_safe_endpoint.c
        ../Sensor/Protocols/SensorSafe/Core/sensor_safe_bus.c
        ../Sensor/Protocols/SensorSafe/Profiles/sensor_safe_profile.c
        ../Sensor/Protocols/SensorSafe/Profiles/sensor_safe_profile_dm4.c
        ../Sensor/Protocols/SensorSafe/Runtime/sensor_safe_monitor.c
        ../Sensor/Protocols/SensorSafe/Runtime/sensor_safe_transport.c
        ../Sensor/Protocols/SensorSafe/Runtime/sensor_safe_client.c
        ../Sensor/Protocols/SensorSafe/Runtime/sensor_safe_service.c
)

cpu2_add_safety_host(
    sensor_input_source
    test_safety_sensor_input_source.c
    PRODUCTION
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
    CANDIDATE
        safety_sensor_input_source_candidate.c
)

cpu2_add_safety_host(
    position_input_source
    test_safety_position_input_source.c
    PRODUCTION
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
    CANDIDATE
        safety_position_input_source_candidate.c
)

cpu2_add_safety_host(
    motion_input_source
    test_safety_motion_input_source.c
    PRODUCTION
        Input/safety_input_snapshot.c
        ${SAFETY_HOST_DM4_PROFILE_SOURCES}
    CANDIDATE
        safety_motion_input_source_candidate.c
)

cpu2_add_safety_host(
    ao_output
    test_safety_ao_output.c
    PRODUCTION
        Output/safety_ao_output.c
)

cpu2_add_safety_host(
    output_access
    test_safety_output_access.c
    PRODUCTION
        Output/safety_output_access.c
)

cpu2_add_safety_host(
    output_config
    test_safety_output_config.c
    PRODUCTION
        Config/safety_config_snapshot.c
        Config/safety_config_source.c
        Output/safety_relay_output.c
        Output/safety_ao_output.c
        Output/safety_output_targets.c
        ../Sensor/Protocols/SensorSafe/Core/sensor_safe_crc32c.c
    CANDIDATE
        safety_output_config_candidate.c
)

cpu2_add_safety_host(
    relay_output
    test_safety_relay_output.c
    PRODUCTION
        Output/safety_relay_output.c
)

cpu2_add_safety_host(
    output_targets
    test_safety_output_targets.c
    PRODUCTION
        Output/safety_ao_output.c
        Output/safety_relay_output.c
        Output/safety_output_targets.c
)

# Pure RAM development executable. It is never run as part of a build.
set(SAFETY_SIMULATION_ROOT
    "${CMAKE_CURRENT_LIST_DIR}/TemporaryDebug/SafetyInterfaceLevel")
add_executable(safety_interface_simulation EXCLUDE_FROM_ALL
    "${SAFETY_SIMULATION_ROOT}/app_interface_simulation_cli.c"
    "${SAFETY_SIMULATION_ROOT}/app_interface_simulation.c"
    "${SENSOR_SAFE_ROOT}/Runtime/sensor_safe_service.c"
    "${SENSOR_SAFE_ROOT}/Runtime/sensor_safe_client.c"
    "${SENSOR_SAFE_ROOT}/Runtime/sensor_safe_monitor.c"
    "${SENSOR_SAFE_ROOT}/Core/sensor_safe_bus.c"
    "${SENSOR_SAFE_ROOT}/Core/sensor_safe_endpoint.c"
    "${SENSOR_SAFE_ROOT}/Runtime/sensor_safe_transport.c"
    "${SAFETY_SIMULATION_ROOT}/app_interface_simulation_peer.c"
    "${SAFETY_SIMULATION_ROOT}/app_interface_owner.c"
    "${CPU2_ROOT}/Application/Src/commands/serial_command_parser.c"
    "${SAFETY_ROOT}/Core/safety_runtime.c"
    "${SAFETY_ROOT}/Core/safety_deadline.c"
    "${SAFETY_ROOT}/Measure/InterfaceLevel/safety_fixed_frequency.c"
    "${SENSOR_SAFE_ROOT}/Core/sensor_safe_frame.c"
    "${SENSOR_SAFE_ROOT}/Core/sensor_safe_crc32c.c"
    "${SENSOR_SAFE_ROOT}/Profiles/sensor_safe_profile.c"
    "${SENSOR_SAFE_ROOT}/Profiles/sensor_safe_profile_dm4.c")
set_target_properties(safety_interface_simulation PROPERTIES
    C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
target_compile_definitions(safety_interface_simulation PRIVATE
    CPU2_INTERFACE_LEVEL_SIMULATION=1)
target_include_directories(safety_interface_simulation PRIVATE
    "${CPU2_ROOT}/Services"
    "${CPU2_ROOT}/Application/Inc"
    "${CPU2_ROOT}/Services/Sensor"
    "${SAFETY_ROOT}/Public"
    "${SENSOR_SAFE_ROOT}"
    "${SAFETY_SIMULATION_ROOT}")
if(MSVC)
    target_compile_options(safety_interface_simulation PRIVATE /W4 /WX)
else()
    target_compile_options(safety_interface_simulation PRIVATE
        -Wall -Wextra -Werror)
endif()

# Reuse the simulation source closure and ports; replace only its CLI entry.
get_target_property(SAFETY_PUBLISH_WAIT_SOURCES safety_interface_simulation SOURCES)
list(FILTER SAFETY_PUBLISH_WAIT_SOURCES EXCLUDE REGEX "app_interface_simulation_cli\\.c$")
add_executable(test_safety_simulation_publish_wait EXCLUDE_FROM_ALL
    "${SAFETY_HOST_ROOT}/test_app_interface_simulation_publish_wait.c"
    ${SAFETY_PUBLISH_WAIT_SOURCES})
set_target_properties(test_safety_simulation_publish_wait PROPERTIES
    C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
foreach(PROPERTY INCLUDE_DIRECTORIES COMPILE_DEFINITIONS COMPILE_OPTIONS)
    get_target_property(VALUE safety_interface_simulation ${PROPERTY})
    set_property(TARGET test_safety_simulation_publish_wait PROPERTY ${PROPERTY} ${VALUE})
endforeach()
