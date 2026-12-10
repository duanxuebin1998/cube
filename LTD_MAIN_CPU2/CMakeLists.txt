cmake_minimum_required(VERSION 3.20)

project(LTD_MAIN_CPU2 C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(TARGET ${PROJECT_NAME}.elf)

set(LINKER_SCRIPT ${CMAKE_CURRENT_LIST_DIR}/STM32F429ZGTX_FLASH.ld)
set(APP_VERSION_HEADER ${CMAKE_CURRENT_LIST_DIR}/Application/Inc/app_version.h)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${APP_VERSION_HEADER})

file(STRINGS
    ${APP_VERSION_HEADER}
    CPU2_VERSION_STRING_LINE
    REGEX "^#define[ \t]+CPU2_APP_VERSION_STRING[ \t]+\"V[^\"]+\""
)
string(REGEX REPLACE ".*\"([^\"]+)\".*" "\\1" CPU2_FIRMWARE_VERSION "${CPU2_VERSION_STRING_LINE}")
message(STATUS "CPU2 firmware version: ${CPU2_FIRMWARE_VERSION}")
set(CPU2_BUILD_VARIANT "debug" CACHE STRING "CPU2 build variant: debug or release")
set_property(CACHE CPU2_BUILD_VARIANT PROPERTY STRINGS debug release)
string(TOLOWER "${CPU2_BUILD_VARIANT}" CPU2_BUILD_VARIANT_LOWER)
if(CPU2_BUILD_VARIANT_LOWER STREQUAL "debug")
    set(CPU2_VARIANT_SUFFIX "DEBUG")
elseif(CPU2_BUILD_VARIANT_LOWER STREQUAL "release")
    set(CPU2_VARIANT_SUFFIX "RELEASE")
else()
    message(FATAL_ERROR "CPU2_BUILD_VARIANT must be debug or release")
endif()
set(CPU2_VERSIONED_HEX_NAME ${PROJECT_NAME}_${CPU2_FIRMWARE_VERSION}_${CPU2_VARIANT_SUFFIX}.hex)
set(CPU2_HEX ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}_${CPU2_VARIANT_SUFFIX}.hex)
set(CPU2_VERSIONED_HEX ${CMAKE_CURRENT_BINARY_DIR}/${CPU2_VERSIONED_HEX_NAME})
set(CPU2_BIN ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}_${CPU2_VARIANT_SUFFIX}.bin)

file(GLOB CORE_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_LIST_DIR}/Core/Src/*.c
)

set(INTERFACE_LEVEL_SOURCES
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_engineering.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_sensor_port.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_motion_port.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_input_port.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_output_port.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_restore_port.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_trip_port.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_platform.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_owner.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_board_journal.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_board_output.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_board_owner_gate.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_board_persistence.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_board_coordinator.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_dm4_pair.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/safety_output_config_candidate.c
)

set(APP_SOURCES
    ${INTERFACE_LEVEL_SOURCES}
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/app_main.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/commands/serial_command.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/commands/serial_command_parser.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/diagnostics/fault_manager.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/diagnostics/fault_recovery.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/diagnostics/part_diagnostics.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/measure.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/measure_composite_commands.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/measure_level_commands.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/measure_maintenance_commands.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/density/measure_density.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/density/measure_density_acquisition.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/density/measure_density_commands.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/density/measure_density_si.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/density/measure_density_single_point.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/density/wartsila_density_measurement.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/oil_level/oil_level_calibration.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/oil_level/oil_level_common.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/oil_level/oil_level_density.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/oil_level/oil_level_follow.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/oil_level/oil_level_frequency.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/oil_level/oil_level_refresh_policy.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/oil_level/oil_level_reference_refresh.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/oil_level/oil_level_position.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/oil_level/oil_level_runtime.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/oil_level/oil_level_search.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/oil_level/oil_level_step_search.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/oil_level/oil_level_strategy.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/tank_height/measure_tank_height.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/water_level/water_level_calibration.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/water_level/water_level_common.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/water_level/water_level_fast_search.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/water_level/water_level_follow.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/water_level/water_level_search.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/measurement/zero/measure_zero.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/service_debug/service_debug_command.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/service_debug/service_debug_demo.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/service_debug/service_debug_fixed_frequency.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/service_debug/service_debug_motor.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/service_debug/service_debug_sensor_protocol.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/service_debug/service_debug_storage.c
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/service_debug/service_debug_water_profile.c
)

file(GLOB_RECURSE SERVICE_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_LIST_DIR}/Services/*.c
)

file(GLOB HAL_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_LIST_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/*.c
)

file(GLOB BSP_PERIPHERAL_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_LIST_DIR}/BSP/Peripherals/src/*.c
)

# 保留源码原编码；这些UTF-8源中的执行字符串统一为调试串口既有GBK。
# 旧CP936源沿用原字节，避免批量转码；本清单同时作用于默认与独立工程目标。
if(CMAKE_C_COMPILER_ID STREQUAL "GNU")
    set(CPU2_UTF8_STRING_SOURCES
        ${CMAKE_CURRENT_LIST_DIR}/tests/safety/TemporaryDebug/SafetyInterfaceLevel/app_sensor_safe_bench.c
        ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_dm4_pair.c
        ${CMAKE_CURRENT_LIST_DIR}/Core/Src/tim.c
        ${CMAKE_CURRENT_LIST_DIR}/Services/Utilities/my_crc.c
        ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_board_coordinator.c
        ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_board_persistence.c
        ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_engineering.c
        ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level/app_interface_trip_port.c
    )
    set_property(SOURCE ${CPU2_UTF8_STRING_SOURCES} APPEND PROPERTY COMPILE_OPTIONS -fexec-charset=GBK)
endif()

set(STARTUP_SOURCE
    ${CMAKE_CURRENT_LIST_DIR}/Core/Startup/startup_stm32f429zgtx.s
)

add_executable(${TARGET}
    ${CORE_SOURCES}
    ${APP_SOURCES}
    ${SERVICE_SOURCES}
    ${HAL_SOURCES}
    ${BSP_PERIPHERAL_SOURCES}
    ${STARTUP_SOURCE}
)

target_compile_definitions(${TARGET} PRIVATE
    CPU2_INTERFACE_LEVEL_HOST=1
    USE_HAL_DRIVER
    STM32F429xx
    $<$<STREQUAL:${CPU2_BUILD_VARIANT_LOWER},debug>:DEBUG>
)

target_include_directories(${TARGET} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/Core/Inc
    ${CMAKE_CURRENT_LIST_DIR}/Application/Inc
    ${CMAKE_CURRENT_LIST_DIR}/Application/Src/app/interface_level
    ${CMAKE_CURRENT_LIST_DIR}/Services/Safety/Public
    ${CMAKE_CURRENT_LIST_DIR}/Drivers/STM32F4xx_HAL_Driver/Inc
    ${CMAKE_CURRENT_LIST_DIR}/Drivers/STM32F4xx_HAL_Driver/Inc/Legacy
    ${CMAKE_CURRENT_LIST_DIR}/Drivers/CMSIS/Device/ST/STM32F4xx/Include
    ${CMAKE_CURRENT_LIST_DIR}/Drivers/CMSIS/Include
    ${CMAKE_CURRENT_LIST_DIR}/BSP/Peripherals/inc
    ${CMAKE_CURRENT_LIST_DIR}/Services
    ${CMAKE_CURRENT_LIST_DIR}/Services/Encoder
    ${CMAKE_CURRENT_LIST_DIR}/Services/Hart
    ${CMAKE_CURRENT_LIST_DIR}/Services/Modbus
    ${CMAKE_CURRENT_LIST_DIR}/Services/MotorControl
    ${CMAKE_CURRENT_LIST_DIR}/Services/ParamStorage
    ${CMAKE_CURRENT_LIST_DIR}/Services/Sensor
    ${CMAKE_CURRENT_LIST_DIR}/Services/Sensor/Protocols/SensorSafe
    ${CMAKE_CURRENT_LIST_DIR}/Services/Utilities
    ${CMAKE_CURRENT_LIST_DIR}/Services/Weight
)

target_compile_options(${TARGET} PRIVATE
    -Wall
    -ffunction-sections
    -fdata-sections
    $<$<CONFIG:Debug>:-Og -g3>
    $<$<CONFIG:Release>:-Os -g0>
)

target_link_options(${TARGET} PRIVATE
    -T${LINKER_SCRIPT}
    -Wl,--gc-sections
    -Wl,-Map=${PROJECT_NAME}.map
)

if(CMAKE_C_COMPILER_ID STREQUAL "GNU")
    target_link_options(${TARGET} PRIVATE --specs=nosys.specs)
    target_link_libraries(${TARGET} PRIVATE c m nosys)
else()
    target_link_libraries(${TARGET} PRIVATE c m)
endif()

set(POST_BUILD_COMMANDS
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${TARGET}> ${CPU2_HEX}
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${TARGET}> ${CPU2_VERSIONED_HEX}
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${TARGET}> ${CPU2_BIN}
)

if(CMAKE_SIZE)
    list(PREPEND POST_BUILD_COMMANDS COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${TARGET}>)
endif()

add_custom_command(TARGET ${TARGET} POST_BUILD
    ${POST_BUILD_COMMANDS}
    BYPRODUCTS
        ${CPU2_HEX}
        ${CPU2_VERSIONED_HEX}
        ${CPU2_BIN}
    COMMENT "Generating ${PROJECT_NAME}_${CPU2_VARIANT_SUFFIX}.hex, ${CPU2_VERSIONED_HEX_NAME}, and ${PROJECT_NAME}_${CPU2_VARIANT_SUFFIX}.bin"
    VERBATIM
)

# 独立工程额外包含台架串口命令和模拟端点。实板测量调度由两种目标共享。
if(CPU2_BUILD_VARIANT_LOWER STREQUAL "debug")
    set(INTERFACE_LEVEL_ENGINEERING_TARGET LTD_MAIN_CPU2_INTERFACE_LEVEL_ENGINEERING.elf)
    add_executable(${INTERFACE_LEVEL_ENGINEERING_TARGET} EXCLUDE_FROM_ALL
        ${CMAKE_CURRENT_LIST_DIR}/tests/safety/TemporaryDebug/SafetyInterfaceLevel/app_sensor_safe_bench.c
        ${CORE_SOURCES}
        ${APP_SOURCES}
        ${SERVICE_SOURCES}
        ${BSP_PERIPHERAL_SOURCES}
        ${HAL_SOURCES}
        ${STARTUP_SOURCE}
        ${CMAKE_CURRENT_LIST_DIR}/tests/safety/TemporaryDebug/SafetyInterfaceLevel/app_interface_simulation_peer.c
    )
    get_target_property(INTERFACE_LEVEL_ENGINEERING_INCLUDES ${TARGET} INCLUDE_DIRECTORIES)
    get_target_property(INTERFACE_LEVEL_ENGINEERING_DEFINITIONS ${TARGET} COMPILE_DEFINITIONS)
    list(REMOVE_ITEM INTERFACE_LEVEL_ENGINEERING_DEFINITIONS CPU2_INTERFACE_LEVEL_HOST=1)
    get_target_property(INTERFACE_LEVEL_ENGINEERING_OPTIONS ${TARGET} COMPILE_OPTIONS)
    get_target_property(INTERFACE_LEVEL_ENGINEERING_LINK_OPTIONS ${TARGET} LINK_OPTIONS)
    list(FILTER INTERFACE_LEVEL_ENGINEERING_LINK_OPTIONS EXCLUDE REGEX "^-Wl,-Map=")
    target_include_directories(${INTERFACE_LEVEL_ENGINEERING_TARGET} PRIVATE
        ${INTERFACE_LEVEL_ENGINEERING_INCLUDES}
        ${CMAKE_CURRENT_LIST_DIR}/tests/safety/TemporaryDebug/SafetyInterfaceLevel
        ${CMAKE_CURRENT_LIST_DIR}/Services/Safety/Public
    )
    target_compile_definitions(${INTERFACE_LEVEL_ENGINEERING_TARGET} PRIVATE
        ${INTERFACE_LEVEL_ENGINEERING_DEFINITIONS}
        CPU2_INTERFACE_LEVEL_ENGINEERING=1
    )
    target_compile_options(${INTERFACE_LEVEL_ENGINEERING_TARGET} PRIVATE
        ${INTERFACE_LEVEL_ENGINEERING_OPTIONS}
    )
    target_link_options(${INTERFACE_LEVEL_ENGINEERING_TARGET} PRIVATE
        ${INTERFACE_LEVEL_ENGINEERING_LINK_OPTIONS}
        -Wl,-Map=LTD_MAIN_CPU2_INTERFACE_LEVEL_ENGINEERING.map
    )
    if(CMAKE_C_COMPILER_ID STREQUAL "GNU")
        target_link_libraries(${INTERFACE_LEVEL_ENGINEERING_TARGET} PRIVATE c m nosys)
    else()
        target_link_libraries(${INTERFACE_LEVEL_ENGINEERING_TARGET} PRIVATE c m)
    endif()
    add_custom_command(TARGET ${INTERFACE_LEVEL_ENGINEERING_TARGET} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O ihex
            $<TARGET_FILE:${INTERFACE_LEVEL_ENGINEERING_TARGET}>
            ${CMAKE_CURRENT_BINARY_DIR}/LTD_MAIN_CPU2_INTERFACE_LEVEL_ENGINEERING.hex
        COMMAND ${CMAKE_OBJCOPY} -O binary
            $<TARGET_FILE:${INTERFACE_LEVEL_ENGINEERING_TARGET}>
            ${CMAKE_CURRENT_BINARY_DIR}/LTD_MAIN_CPU2_INTERFACE_LEVEL_ENGINEERING.bin
        VERBATIM
    )
endif()
