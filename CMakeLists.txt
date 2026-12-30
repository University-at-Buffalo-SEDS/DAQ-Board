cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME DAQ-Board)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
option(ENABLE_TELEMETRY "Enable the telemetry subsystem" ON)
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)
option(DAQ_SD_PROFILE "Bench only: DWT cycle profile of the SD writer (g_sd_profile)" OFF)
if(DAQ_SD_PROFILE)
    add_compile_definitions(DAQ_SD_PROFILE=1)
endif()
option(SEDS_FIRMWARE_SIM_TEST "Enable simulator-only network observability" OFF)
if(SEDS_FIRMWARE_SIM_TEST)
    add_compile_definitions(SEDS_FIRMWARE_SIM_TEST=1)
endif()

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})
if(SEDS_FIRMWARE_SIM_TEST)
    # Valid acquisition callers can make the invalid-offer branch unreachable.
    # Keep its zero-valued diagnostic for the simulator's unchanged failure gate.
    target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
        "LINKER:--undefined=g_daq_network_invalid")
endif()
include(cmake/packet_store.cmake)
option(SEDSNET_COMPACT_PACKET_STORE "Use bounded SEDSnet packet stores" ON)
include(cmake/tlsf_allocator.cmake)
set(DAQ_NETWORK_RATE_HZ "" CACHE STRING "Optional aggregate sensor packet rate override; empty uses daq_network_config.h")
if(NOT DAQ_NETWORK_RATE_HZ STREQUAL "")
    if(NOT DAQ_NETWORK_RATE_HZ MATCHES "^[1-9][0-9]*$" OR DAQ_NETWORK_RATE_HZ GREATER 1000)
        message(FATAL_ERROR "DAQ_NETWORK_RATE_HZ must be from 1 to 1000")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE DAQ_NETWORK_RATE_HZ=${DAQ_NETWORK_RATE_HZ}U)
endif()
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -T "${CMAKE_SOURCE_DIR}/STM32U585xx_FLASH.ld")

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)
# Use the scheduler's built-in idle wait; peripheral clocks stay running.
# The Cortex-M4 assembly does not include tx_user.h, so set this on ThreadX.
target_compile_definitions(ThreadX PRIVATE TX_ENABLE_WFI)
# Context-switch hooks for the thread CPU load (Core/Src/board_cpu_load.c):
# the notify variant leaves TX_THREAD unchanged.
target_compile_definitions(ThreadX PRIVATE TX_ENABLE_EXECUTION_CHANGE_NOTIFY)

# Keep SD status waits bounded without modifying CubeMX's vendor sources.
target_compile_options(STM32_Drivers PRIVATE
    "$<$<COMPILE_LANGUAGE:C>:-include${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc/sd_hal_limits.h>")

# FileX provides a real FAT filesystem for high-rate DAQ logging. Fetch the
# released source at configure time, matching the dependency model used for
# SEDSNet and LaunchCore while keeping generated/vendor trees out of this repo.
include(FetchContent)
if(NOT TARGET azrtos::threadx)
    add_library(azrtos::threadx ALIAS ThreadX)
endif()
set(THREADX_ARCH cortex_m33 CACHE STRING "" FORCE)
set(THREADX_TOOLCHAIN gnu CACHE STRING "" FORCE)
set(FX_USER_FILE "${CMAKE_SOURCE_DIR}/Core/Inc/fx_user.h" CACHE FILEPATH "" FORCE)
FetchContent_Declare(
    filex
    GIT_REPOSITORY https://github.com/eclipse-threadx/filex.git
    GIT_TAG b93ac4ae77ee12196f15f341cffb0a9810d2484f
    GIT_SHALLOW FALSE)
FetchContent_MakeAvailable(filex)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    # STM32CubeMX generated application sources
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/can_bus.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/can_tx_queue.c
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/board_link_uart.c>"
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/telemetry_thread.c>"
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/telemetry.c>"
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/board_crc32.c>"
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/flight_state_cache.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/persistent_store.c
    Core/Src/board_commissioning.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/daq_calibration.c
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/daq_log_clock.c>"
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/telemetry_hooks.c>"
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/sd_card.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/sd_storage_io.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/sd_file_stream.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/daq_adc1.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/daq_adc4.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/daq_board.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/daq_dac.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/daq_dac_control.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/daq_dac_wave.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/daq_bench_proto.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/daq_bench_link.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/daq_thread.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/mcp3564r.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/sd_writer_thread.c
)
include(cmake/firmware_revision.cmake)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # The application vector table follows the LaunchCore image header.  Keep
    # early HAL interrupts on the application table before ThreadX relocates
    # VTOR in tx_initialize_low_level.  The STM32U585 table has 142 entries,
    # so VTOR needs it 0x400-aligned: the image header is 0x400 bytes.
    VECT_TAB_OFFSET=0x00008400UL
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    azrtos::filex

    # Add user defined libraries
)

# SEDSNet v4
set(SEDSNET_DEVICE_IDENTIFIER "DAQ" CACHE STRING "" FORCE)
set(SEDSNET_MAX_STACK_PAYLOAD "128" CACHE STRING "" FORCE)
# Bootstrap discovery and the first ADC publications overlap. The 12 KiB
# ceiling rejected auxiliary reports at 12,133 retained bytes despite >96 KiB
# of allocator headroom. Keep this bounded, with room for that startup burst.
# Fair dispatch drains the steady workload; retain the bounded discovery/CAN
# bootstrap burst with the new250Hz valve SD stream. Keep allocator reserves
# and source rates unchanged (qualification records the failed16KiB control).
set(SEDSNET_MAX_QUEUE_BUDGET "24576" CACHE STRING "" FORCE)
set(SEDSNET_MAX_RECENT_RX_IDS "16" CACHE STRING "" FORCE)
# SEDSnet 10 per-source anti-replay window for a leaf board's sources
# (256: about 32 frames/s per source for 6 s, 72 B per source).
set(SEDSNET_ENV_RX_REPLAY_WINDOW "256" CACHE STRING "" FORCE)
set(SEDSNET_ENV_STARTING_QUEUE_SIZE "1024" CACHE STRING "" FORCE)
set(SEDSNET_ENV_QUEUE_GROW_STEP "1.25" CACHE STRING "" FORCE)
set(SEDSNET_ENV_PAYLOAD_COMPRESS_THRESHOLD "30" CACHE STRING "" FORCE)
set(SEDSNET_TARGET "thumbv8m.main-none-eabihf" CACHE STRING "" FORCE)
# The firmware links only SEDSnet's C static archive. Also building the rlib
# makes Cargo skip the release-embedded LTO, which costs 24-47 KB of flash.
set(SEDSNET_CRATE_TYPE "staticlib" CACHE STRING "C-only embedded SDK artifact" FORCE)
# SEDSnet compresses only at zstd level 1, without long-distance matching or a
# target block size. Let the SDK leave that unreachable zstd code out; frames
# are byte-identical. SDKs older than 6.0.2 ignore the setting.
set(SEDSNET_ZSTD_LEAN ON CACHE BOOL
    "Omit zstd LDM/target-block-size code SEDSnet never uses" FORCE)
# The SDK compiles zstd as fat LTO objects with this firmware's GCC. The
# release link has no -flto, but GCC's linker plugin still optimises those
# objects together at link time; frames are unchanged. SDKs older than 6.0.2
# ignore the setting.
set(SEDSNET_ZSTD_LTO ON CACHE BOOL
    "Compile SEDSnet's zstd for link-time optimisation" FORCE)
if(ENABLE_TELEMETRY)
    include(cmake/sedsnet_fetch.cmake)
endif()

# Option defaults to ON
option(ENABLE_TELEMETRY_CAN_BUS "Use CAN as the telemetry transport" ON)
option(ENABLE_TELEMETRY_BOARD_LINK_UART "Use USART1 DMA as the telemetry transport" OFF)
set(TELEMETRY_TIMESYNC_MASTER_PRIO "-1" CACHE STRING
    "Timesync source priority. Values < 0 make this board a consumer; values >= 0 make it a source with that priority.")

if(ENABLE_TELEMETRY)
    if(ENABLE_TELEMETRY_CAN_BUS AND ENABLE_TELEMETRY_BOARD_LINK_UART)
        message(FATAL_ERROR "Telemetry transports are mutually exclusive: enable CAN or board-link UART, not both.")
    endif()
    if(NOT ENABLE_TELEMETRY_CAN_BUS AND NOT ENABLE_TELEMETRY_BOARD_LINK_UART)
        message(FATAL_ERROR "Telemetry is enabled but no transport is selected. Enable CAN or board-link UART.")
    endif()
endif()

# Print its state for debugging
message(STATUS "Telemetry enabled: ${ENABLE_TELEMETRY}")
message(STATUS "Telemetry CAN bus enabled: ${ENABLE_TELEMETRY_CAN_BUS}")
message(STATUS "Telemetry board-link UART enabled: ${ENABLE_TELEMETRY_BOARD_LINK_UART}")
message(STATUS "Telemetry timesync master priority: ${TELEMETRY_TIMESYNC_MASTER_PRIO}")

# Define or undefine the macro globally
if(ENABLE_TELEMETRY)
    add_compile_definitions(
        TELEMETRY_ENABLED
        TELEMETRY_TIMESYNC_MASTER_PRIO=${TELEMETRY_TIMESYNC_MASTER_PRIO}
    )
else()
    # Not defined → disabled
endif()

if(ENABLE_TELEMETRY AND ENABLE_TELEMETRY_CAN_BUS)
    add_compile_definitions(TELEMETRY_CAN_BUS)
endif()

if(ENABLE_TELEMETRY AND ENABLE_TELEMETRY_BOARD_LINK_UART)
    add_compile_definitions(TELEMETRY_BOARD_LINK_UART)
endif()

# SEDS CoreLib v0.1.1, pinned by commit (docs/corelib.md). After SEDSnet and
# the TELEMETRY_ENABLED definition, so CoreLib builds with the same flags.
include(cmake/seds_corelib_fetch.cmake)

# ST-Link bench link on USART1 (the STLINK-V3 virtual COM port, see
# docs/stlink-bench.md). USART1 belongs to the board-link UART transport
# when that is built, so the bench link is left out then.
option(ENABLE_DAQ_BENCH_LINK "ST-Link virtual COM port bench link (read channels, set the DAC)" ON)
if(ENABLE_DAQ_BENCH_LINK AND NOT (ENABLE_TELEMETRY AND ENABLE_TELEMETRY_BOARD_LINK_UART))
    add_compile_definitions(DAQ_BENCH_LINK)
    set(DAQ_BENCH_LINK_BUILT ON)
else()
    set(DAQ_BENCH_LINK_BUILT OFF)
endif()
message(STATUS "ST-Link bench link: ${DAQ_BENCH_LINK_BUILT}")

# DAC output gain: P10 connector volts = gain x DAC-pin volts. The output
# limit (0.10-2.00 V) is AT THE CONNECTOR; the pin window and the DAC code
# window derive from this gain (Core/Inc/daq_dac_wave.h).
# The DAQ hardware is unreworked: U19 is not a x2 buffer, so the default is 1
# (connector = pin). Build gain 2 ONLY for a board that has had the x2 U19
# rework: gain 1 on such a board lets P10 reach 4.00 V and can damage
# whatever analog input the output is looped into.
set(DAQ_DAC_OUTPUT_GAIN 1 CACHE STRING "DAC output gain, connector volts per pin volt (1 = unreworked hardware; 2 only for a x2 U19 rework; see README 'DAC output limit')")
if(NOT DAQ_DAC_OUTPUT_GAIN MATCHES "^[1-4]$")
    message(FATAL_ERROR "DAQ_DAC_OUTPUT_GAIN must be an integer 1..4, got '${DAQ_DAC_OUTPUT_GAIN}'")
endif()
if(NOT DAQ_DAC_OUTPUT_GAIN EQUAL 1)
    message(WARNING "DAQ_DAC_OUTPUT_GAIN=${DAQ_DAC_OUTPUT_GAIN}, not 1: this is only for a board that has had the x2 U19 rework. The DAC pin window becomes 0.10-2.00 V / ${DAQ_DAC_OUTPUT_GAIN}, so an unreworked board's P10 would sit at 1/${DAQ_DAC_OUTPUT_GAIN} of every requested level. GroundStation must use the same gain.")
endif()
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE DAQ_DAC_OUTPUT_GAIN=${DAQ_DAC_OUTPUT_GAIN})
message(STATUS "DAC output gain (connector/pin): ${DAQ_DAC_OUTPUT_GAIN}")

set(LAUNCHCORE_DEVICE_DEFINE STM32U585xx)
set(LAUNCHCORE_CMSIS_DEVICE_DIR "${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Device/ST/STM32U5xx/Include")
set(LAUNCHCORE_HAL_INCLUDE_DIR "${CMAKE_SOURCE_DIR}/Drivers/STM32U5xx_HAL_Driver/Inc")
set(LAUNCHCORE_SYSTEM_SOURCE "${CMAKE_SOURCE_DIR}/Core/Src/system_stm32u5xx.c")
set(LAUNCHCORE_STARTUP_SOURCE "${CMAKE_SOURCE_DIR}/startup_stm32u585xx.s")
set(LAUNCHCORE_FLASH_SOURCES
    "${CMAKE_SOURCE_DIR}/Drivers/STM32U5xx_HAL_Driver/Src/stm32u5xx_hal_icache.c"
    "${CMAKE_SOURCE_DIR}/Drivers/STM32U5xx_HAL_Driver/Src/stm32u5xx_hal_flash.c"
    "${CMAKE_SOURCE_DIR}/Drivers/STM32U5xx_HAL_Driver/Src/stm32u5xx_hal_flash_ex.c"
    "${CMAKE_SOURCE_DIR}/Drivers/STM32U5xx_HAL_Driver/Src/stm32u5xx_hal_hash.c"
    "${CMAKE_SOURCE_DIR}/Drivers/STM32U5xx_HAL_Driver/Src/stm32u5xx_hal_hash_ex.c")
# LaunchCore's STM32 HASH-peripheral SHA-256 (sha256_stm32_hal.c) replaces the
# software sha256.c in the bootloader and the application; the application's
# lock hooks are in Core/Src/launchcore_sha256_lock.c.
set(LAUNCHCORE_HARDWARE_SHA256 ON)
set(LAUNCHCORE_APP_SLOT_BASE 0x08008000)
set(LAUNCHCORE_APP_VECTOR_TABLE 0x08008400)
set(LAUNCHCORE_METADATA0_BASE 0x081F8000)
set(LAUNCHCORE_DELTA_SIZE 0x00020000)
include(cmake/launchcore_stm32.cmake)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_SOURCE_DIR}/Core/Src/sedsnet_hardware_crypto.c>"
    "${LAUNCHCORE_HARDWARE_SHA256_SOURCE}"
    "${CMAKE_SOURCE_DIR}/Core/Src/launchcore_sha256_lock.c"
    "${CMAKE_SOURCE_DIR}/Drivers/STM32U5xx_HAL_Driver/Src/stm32u5xx_hal_hash.c"
    "${CMAKE_SOURCE_DIR}/Drivers/STM32U5xx_HAL_Driver/Src/stm32u5xx_hal_hash_ex.c")

# SD transfer service v2 on SEDSnet P2P port 4511 (sd_file_stream.c and the
# writer turn in sd_card.c; GroundStation26 docs/backend/sd-transfer.md).
# The station reaches the DAQ over the fill network (CAN FD -> gateway), so
# DATA messages may be up to 1 KiB, with 128 SDX token contexts: the borrowed
# area (block, transfer state, workspace, read handle) is 6168 bytes of the
# TLSF heap, taken only while a station session exists. The HASH answer uses
# LaunchCore's software SHA-256 under private names: the application's
# launchcore_sha256_* is the shared HASH peripheral (sd_file_sha256.h).
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE SD_XFER_MSG_MAX=1024U SDX_CTX_ENTRIES=128U)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_SOURCE_DIR}/Core/Src/sd_xfer.c>"
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_SOURCE_DIR}/Core/Src/sd_xfer_codec.c>"
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_SOURCE_DIR}/Core/Src/sd_file_sha256.c>")
set_source_files_properties("${CMAKE_SOURCE_DIR}/Core/Src/sd_file_sha256.c" PROPERTIES
    INCLUDE_DIRECTORIES "${sedslaunchcore_SOURCE_DIR}/bootloader/src")

# Board-owned progress watchdog; deliberately independent of SEDSnet.
option(ENABLE_BOARD_WATCHDOG "Enable independent hardware watchdog with task progress gating" ON)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_SOURCE_DIR}/Core/Src/board_watchdog.c)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_SOURCE_DIR}/Core/Src/board_cpu_load.c)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_SOURCE_DIR}/Core/Src/board_health.c>")
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE BOARD_WATCHDOG_ENABLE=$<BOOL:${ENABLE_BOARD_WATCHDOG}>)

# Low-rate internal die temperature; no separate telemetry stream.
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_SOURCE_DIR}/Core/Src/board_temperature.c)

# Application state query and explicit verified Startup cache reset.
# This owner never resets power rails, acquisition or physical outputs.
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/Core/Src/board_recovery_query.c
    ${CMAKE_SOURCE_DIR}/Core/Src/board_recovery_wire.c
    ${CMAKE_SOURCE_DIR}/Core/Src/board_recovery_boot.c
    ${CMAKE_SOURCE_DIR}/Core/Src/board_recovery_floor.c
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_SOURCE_DIR}/Core/Src/board_recovery_transport.c>")
