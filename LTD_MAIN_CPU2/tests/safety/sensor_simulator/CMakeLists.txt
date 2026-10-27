cmake_minimum_required(VERSION 3.20)
project(SensorSafePcSimulator C)

get_filename_component(CPU2_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
set(SENSOR_ROOT "${CPU2_ROOT}/Services/Sensor")
set(SAFE_ROOT "${SENSOR_ROOT}/Protocols/SensorSafe")
set(PEER_ROOT "${CMAKE_CURRENT_LIST_DIR}/../TemporaryDebug/SafetyInterfaceLevel")

# Standalone host library only; this directory is not added to firmware targets.
add_library(sensor_safe_peer SHARED
    simulator_bridge.c
    "${PEER_ROOT}/app_interface_simulation_peer.c"
    "${SAFE_ROOT}/Core/sensor_safe_frame.c"
    "${SAFE_ROOT}/Core/sensor_safe_crc32c.c"
    "${SAFE_ROOT}/Profiles/sensor_safe_profile.c"
    "${SAFE_ROOT}/Profiles/sensor_safe_profile_dm4.c")
set_target_properties(sensor_safe_peer PROPERTIES
    C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF PREFIX "")
target_compile_definitions(sensor_safe_peer PRIVATE CPU2_INTERFACE_LEVEL_SIMULATION=1)
target_include_directories(sensor_safe_peer PRIVATE "${SENSOR_ROOT}" "${SAFE_ROOT}" "${PEER_ROOT}")
if(MSVC)
    target_compile_options(sensor_safe_peer PRIVATE /W4)
else()
    target_compile_options(sensor_safe_peer PRIVATE -Wall -Wextra -Werror)
    if(MINGW)
        target_link_options(sensor_safe_peer PRIVATE -static-libgcc)
    endif()
endif()
