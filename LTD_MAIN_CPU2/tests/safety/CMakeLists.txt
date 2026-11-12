# CPU2 development support. Unit tests are maintained in VectorCAST/.
cmake_minimum_required(VERSION 3.20)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(CPU2_SAFETY_HOST_TESTS C)
endif()

get_filename_component(CPU2_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
set(SAFETY_ROOT "${CPU2_ROOT}/Services/Safety")
set(SENSOR_SAFE_ROOT "${CPU2_ROOT}/Services/Sensor/Protocols/SensorSafe")
set(SAFETY_HOST_ROOT "${CMAKE_CURRENT_LIST_DIR}")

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
    "${CPU2_ROOT}/Services/Utilities"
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
