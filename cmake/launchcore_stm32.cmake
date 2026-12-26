include(FetchContent)
if(POLICY CMP0169)
    cmake_policy(SET CMP0169 OLD)
endif()
find_package(Python3 COMPONENTS Interpreter REQUIRED)

foreach(required_var IN ITEMS
        LAUNCHCORE_DEVICE_DEFINE LAUNCHCORE_CMSIS_DEVICE_DIR
        LAUNCHCORE_HAL_INCLUDE_DIR LAUNCHCORE_SYSTEM_SOURCE
        LAUNCHCORE_STARTUP_SOURCE LAUNCHCORE_APP_SLOT_BASE
        LAUNCHCORE_APP_VECTOR_TABLE LAUNCHCORE_METADATA0_BASE)
    if(NOT DEFINED ${required_var})
        message(FATAL_ERROR "${required_var} must be set before including launchcore_stm32.cmake")
    endif()
endforeach()

# LaunchCore (bootloader) stays pinned to one commit. Its source is cached in
# .deps/ at the repository root (outside build/, so it survives `build.py
# clean`): with that commit already there, no network is needed.
if(NOT DEFINED SEDS_DEPS_DIR)
    set(SEDS_DEPS_DIR "${CMAKE_SOURCE_DIR}/.deps" CACHE PATH
        "Persistent cache of fetched dependency sources (SEDSnet, LaunchCore)")
endif()
set(_launchcore_tag 69fe9be82cec8ddd6e66264106b77365d0d78ae1)
set(_launchcore_cache "${SEDS_DEPS_DIR}/launchcore-${_launchcore_tag}")
if(NOT FETCHCONTENT_SOURCE_DIR_SEDSLAUNCHCORE AND EXISTS "${_launchcore_cache}/cmake/launchcore_stm32.cmake")
    set(FETCHCONTENT_SOURCE_DIR_SEDSLAUNCHCORE "${_launchcore_cache}")
endif()
FetchContent_Declare(
    sedslaunchcore
    GIT_REPOSITORY https://github.com/University-at-Buffalo-SEDS/SEDSLaunchCore.git
    GIT_TAG 69fe9be82cec8ddd6e66264106b77365d0d78ae1
    SOURCE_DIR "${_launchcore_cache}"
    GIT_SHALLOW FALSE
)
FetchContent_GetProperties(sedslaunchcore)
if(NOT sedslaunchcore_POPULATED)
    FetchContent_Populate(sedslaunchcore)
endif()
# build.py and the tools read this to find LaunchCore (signing keys, mkdelta).
set(SEDS_LAUNCHCORE_SOURCE_DIR "${sedslaunchcore_SOURCE_DIR}" CACHE INTERNAL "LaunchCore source in use")
include("${CMAKE_SOURCE_DIR}/cmake/launchcore_strict_api.cmake")
launchcore_require_strict_api("${sedslaunchcore_SOURCE_DIR}")
include("${sedslaunchcore_SOURCE_DIR}/cmake/launchcore_stm32.cmake")
include("${sedslaunchcore_SOURCE_DIR}/cmake/launchcore_crypto.cmake")
if(LAUNCHCORE_HARDWARE_SHA256)
    set(LAUNCHCORE_HARDWARE_SHA256_SOURCE "${LAUNCHCORE_SHA256_STM32_HAL_SOURCE}")
endif()

# LaunchCore 3.0 security model (docs/security_model.md in LaunchCore).
#   ON  (flight): the bootloader verifies an Ed25519 signature on every image it
#       installs or boots and trusts only LAUNCHCORE_SIGNING_PUBLIC_KEYS (the
#       team key, keys/seds-signing.pub). build.py signs the packaged image.
#   OFF (bench): the bootloader checks no signatures and runs signed (flight)
#       and unsigned images alike; images are packaged with --no-sign.
# Bootloader and application must agree, so this is one switch for both.
option(LAUNCHCORE_SIGNING "Signing bootloader (OFF: no-sign bench bootloader)" ON)
set(LAUNCHCORE_SIGNING_PUBLIC_KEYS "${CMAKE_SOURCE_DIR}/keys/seds-signing.pub" CACHE STRING
    "Public keys (.pub, newest first) the signing bootloader trusts; the team key unless a test overrides it")
set(LAUNCHCORE_ED25519_BACKEND "monocypher" CACHE STRING
    "Ed25519 verifier of the signing bootloader: monocypher (fast) or compact (small, ~0.6 s per check)")
set_property(CACHE LAUNCHCORE_ED25519_BACKEND PROPERTY STRINGS monocypher compact)
option(LAUNCHCORE_SIGNING_TEST_KEY
    "Simulator builds: trust a throwaway key created in the build tree instead of the team key" OFF)
if(LAUNCHCORE_SIGNING)
    set(_launchcore_signing_value 1)
    set(_launchcore_trusted_keys ${LAUNCHCORE_SIGNING_PUBLIC_KEYS})
    if(LAUNCHCORE_SIGNING_TEST_KEY)
        if(NOT SEDS_FIRMWARE_SIM_TEST)
            message(FATAL_ERROR "LAUNCHCORE_SIGNING_TEST_KEY is for simulator builds only "
                                "(SEDS_FIRMWARE_SIM_TEST=ON)")
        endif()
        execute_process(
            COMMAND "${Python3_EXECUTABLE}" "${CMAKE_SOURCE_DIR}/cmake/launchcore_signing.py"
                    make-test-key --launchcore "${sedslaunchcore_SOURCE_DIR}"
                    --build-dir "${CMAKE_BINARY_DIR}"
            OUTPUT_VARIABLE _launchcore_test_pub
            OUTPUT_STRIP_TRAILING_WHITESPACE
            RESULT_VARIABLE _launchcore_test_key_result)
        if(NOT _launchcore_test_key_result EQUAL 0)
            message(FATAL_ERROR "Could not create the simulator test signing key")
        endif()
        set(_launchcore_trusted_keys "${_launchcore_test_pub}")
    endif()
    foreach(_launchcore_key IN LISTS _launchcore_trusted_keys)
        if(NOT _launchcore_key STREQUAL "${CMAKE_SOURCE_DIR}/keys/seds-signing.pub")
            message(STATUS "LaunchCore: the bootloader trusts ${_launchcore_key}, NOT the team key "
                           "keys/seds-signing.pub (test/simulator build; never flash it on a vehicle)")
        endif()
    endforeach()
else()
    set(_launchcore_signing_value 0)
    launchcore_report_no_sign("${CMAKE_PROJECT_NAME}Bootloader")
endif()

# Hashing hardware (LaunchCore migration step 7): the U585 CRC unit computes
# the image CRC-32 in the bootloader, and its HASH peripheral the SHA-256
# (LAUNCHCORE_HARDWARE_SHA256) in the bootloader and the application.
launchcore_select_crc32_backend(OUT _launchcore_crc32_backend
    FAMILY STM32U5
    INCLUDE_DIRS "${LAUNCHCORE_CMSIS_DEVICE_DIR}" "${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Include"
    DEFINITIONS ${LAUNCHCORE_DEVICE_DEFINE}
    SOURCE_VAR _launchcore_crc32_source)

set(_launchcore_bsp_config "${CMAKE_SOURCE_DIR}/Bootloader/board_config.h")
_launchcore_read_layout_define(
    "${_launchcore_bsp_config}" LAUNCHCORE_INTERNAL_FLASH_SIZE _launchcore_total_flash)
_launchcore_read_layout_define(
    "${_launchcore_bsp_config}" LAUNCHCORE_INTERNAL_SRAM_SIZE _launchcore_total_ram)
_launchcore_read_layout_define(
    "${_launchcore_bsp_config}" LAUNCHCORE_BOOTLOADER_SIZE _launchcore_boot_capacity)
_launchcore_read_layout_define(
    "${_launchcore_bsp_config}" BOARD_SLOT_A_BASE _launchcore_slot_base)
_launchcore_read_layout_define(
    "${_launchcore_bsp_config}" BOARD_SLOT_A_SIZE _launchcore_slot_size)
_launchcore_read_layout_define(
    "${_launchcore_bsp_config}" BOARD_VECTOR_TABLE _launchcore_vector_table)
_launchcore_read_layout_define(
    "${_launchcore_bsp_config}" BOARD_METADATA0_BASE _launchcore_metadata0_base)
_launchcore_read_layout_define(
    "${_launchcore_bsp_config}" BOARD_METADATA1_BASE _launchcore_metadata1_base)
_launchcore_read_layout_define(
    "${_launchcore_bsp_config}" LAUNCHCORE_FLASH_ERASE_SIZE _launchcore_metadata_size)
math(EXPR _launchcore_cmake_metadata0 "${LAUNCHCORE_METADATA0_BASE}")
if(NOT _launchcore_cmake_metadata0 EQUAL _launchcore_metadata0_base)
    message(FATAL_ERROR "LAUNCHCORE_METADATA0_BASE disagrees with Bootloader/board_config.h")
endif()
math(EXPR _launchcore_firmware_capacity
    "${_launchcore_slot_size} - (${_launchcore_vector_table} - ${_launchcore_slot_base})")
# The CMake addresses, VECT_TAB_OFFSET and the application linker script must
# describe the slot in Bootloader/board_config.h.
math(EXPR _launchcore_cmake_slot "${LAUNCHCORE_APP_SLOT_BASE}")
math(EXPR _launchcore_cmake_vector "${LAUNCHCORE_APP_VECTOR_TABLE}")
if(NOT _launchcore_cmake_slot EQUAL _launchcore_slot_base OR
   NOT _launchcore_cmake_vector EQUAL _launchcore_vector_table)
    message(FATAL_ERROR "LAUNCHCORE_APP_SLOT_BASE/LAUNCHCORE_APP_VECTOR_TABLE disagree with "
                        "Bootloader/board_config.h")
endif()

if(DEFINED LAUNCHCORE_DELTA_SIZE)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_SOURCE_DIR}/Core/Src/ota_stream.c>"
        "${CMAKE_SOURCE_DIR}/Core/Src/launchcore_delta_format.c"
        # The application keeps the software CRC-32: it checks only metadata
        # and persistent records, and LaunchCore's CRC-unit backend masks
        # interrupts while it borrows the unit board_crc32.c uses for SEDSnet
        # frames (in the full-bay simulation that cost Valve CAN TX slots).
        "${LAUNCHCORE_CRC32_SOFTWARE_SOURCE}"
        "${sedslaunchcore_SOURCE_DIR}/bootloader/src/metadata.c"
        "${sedslaunchcore_SOURCE_DIR}/bootloader/src/persist.c"
        "${sedslaunchcore_SOURCE_DIR}/update_lib/src/delta_update.c"
        "${sedslaunchcore_SOURCE_DIR}/update_lib/src/confirm_boot.c"
        "${sedslaunchcore_SOURCE_DIR}/update_lib/src/update_status.c"
        "${sedslaunchcore_SOURCE_DIR}/bootloader/src/storage.c"
        "${CMAKE_SOURCE_DIR}/Bootloader/storage_internal_flash.c")
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        "${CMAKE_SOURCE_DIR}/Bootloader"
        "${sedslaunchcore_SOURCE_DIR}/bootloader/include"
        "${sedslaunchcore_SOURCE_DIR}/update_lib/include")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        LAUNCHCORE_SIGNING=${_launchcore_signing_value}
        "LAUNCHCORE_CONFIG_FILE=\"board_launchcore_config.h\""
        # Store reads with the flash ECC check (Bootloader/storage_internal_flash.c):
        # the application only; the bootloader never reads the store.
        BOARD_STORE_ECC_READS=1)
endif()

set(_launchcore_core_sources
    app_install.c
    boot_select.c
    bootloader_update.c
    bundle.c
    delta.c
    image_validate.c
    metadata.c
    persist.c
    recovery.c
    recovery_install.c
    sha256.c
    signing_auth.c
    signing_policy.c
)
list(TRANSFORM _launchcore_core_sources
     PREPEND "${sedslaunchcore_SOURCE_DIR}/bootloader/src/")
# The firmware simulator models no HASH peripheral, and a signing bootloader
# hashes the whole image on every boot. Simulator builds (SEDS_FIRMWARE_SIM_TEST,
# never flashed) therefore give the bootloader the software SHA-256; flight and
# bench bootloaders use the HASH peripheral.
set(_launchcore_bootloader_sha256_source ${LAUNCHCORE_HARDWARE_SHA256_SOURCE})
if(SEDS_FIRMWARE_SIM_TEST)
    set(_launchcore_bootloader_sha256_source)
    message(STATUS "LaunchCore: simulator build, bootloader SHA-256 in software (no HASH model)")
endif()
if(_launchcore_bootloader_sha256_source)
    list(REMOVE_ITEM _launchcore_core_sources
        "${sedslaunchcore_SOURCE_DIR}/bootloader/src/sha256.c")
endif()

set(LAUNCHCORE_BOOTLOADER_TARGET "${CMAKE_PROJECT_NAME}Bootloader")
add_executable(${LAUNCHCORE_BOOTLOADER_TARGET}
    ${_launchcore_core_sources}
    "${_launchcore_crc32_source}"
    ${_launchcore_bootloader_sha256_source}
    "${sedslaunchcore_SOURCE_DIR}/bootloader/src/main.c"
    "${sedslaunchcore_SOURCE_DIR}/bootloader/src/boot_jump.c"
    # HAL_GetTick() (Bootloader/platform.c): a real millisecond clock.
    "${sedslaunchcore_SOURCE_DIR}/bootloader/drivers/cortex_m/dwt_tick.c"
    "${CMAKE_SOURCE_DIR}/Bootloader/platform.c"
    "${sedslaunchcore_SOURCE_DIR}/bootloader/src/storage.c"
    "${CMAKE_SOURCE_DIR}/Bootloader/storage_internal_flash.c"
    "${LAUNCHCORE_SYSTEM_SOURCE}"
    ${LAUNCHCORE_FLASH_SOURCES}
    "${LAUNCHCORE_STARTUP_SOURCE}"
)
target_include_directories(${LAUNCHCORE_BOOTLOADER_TARGET} PRIVATE
    "${CMAKE_SOURCE_DIR}/Bootloader"
    "${CMAKE_SOURCE_DIR}/Core/Inc"
    "${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Include"
    "${LAUNCHCORE_CMSIS_DEVICE_DIR}"
    "${LAUNCHCORE_HAL_INCLUDE_DIR}"
    "${sedslaunchcore_SOURCE_DIR}/bootloader/include"
)
# Bootloader/board_launchcore_config.h: the LaunchCore options the bootloader
# and the application share (bootloader version, single bootloader copy).
target_compile_definitions(${LAUNCHCORE_BOOTLOADER_TARGET} PRIVATE
    USE_HAL_DRIVER
    ${LAUNCHCORE_DEVICE_DEFINE}
    "LAUNCHCORE_CONFIG_FILE=\"board_launchcore_config.h\""
)
if(LAUNCHCORE_SIGNING)
    launchcore_enable_signing(TARGET ${LAUNCHCORE_BOOTLOADER_TARGET}
        KEYS ${_launchcore_trusted_keys}
        BACKEND ${LAUNCHCORE_ED25519_BACKEND})
else()
    target_compile_definitions(${LAUNCHCORE_BOOTLOADER_TARGET} PRIVATE LAUNCHCORE_SIGNING=0)
endif()
target_link_options(${LAUNCHCORE_BOOTLOADER_TARGET} PRIVATE
    -T "${CMAKE_SOURCE_DIR}/Bootloader/linker_bootloader.ld"
    -Wl,-Map=${LAUNCHCORE_BOOTLOADER_TARGET}.map
    -Wl,--gc-sections
    -Wl,--print-memory-usage
    # Keep the signing-mode marker ("LAUNCHCORE-SIGNING-ED25519" or
    # "LAUNCHCORE-NO-SIGN-BENCH-BUILD") so `strings` on the binary tells them apart.
    -Wl,--undefined=launchcore_signing_marker
)
target_link_libraries(${LAUNCHCORE_BOOTLOADER_TARGET} m)
# The bootloader must fit its fixed 32 KiB region in every configuration:
# at -O0 (Debug) the Ed25519 verifier alone would not.
target_compile_options(${LAUNCHCORE_BOOTLOADER_TARGET} PRIVATE $<$<COMPILE_LANGUAGE:C>:-Os>)

set(LAUNCHCORE_APP_VERSION "1.0.0" CACHE STRING
    "Version stored in the packaged LaunchCore application image")
set(_app_bin "${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin")
set(_app_image "${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.launchcore.img")
set(_bootloader_bin "${CMAKE_CURRENT_BINARY_DIR}/${LAUNCHCORE_BOOTLOADER_TARGET}.bin")
set(_factory_image "${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.factory.bin")
# The image header fills the slot up to the vector table. VTOR needs the table
# aligned to its size rounded up to a power of two (0x400 for the U585's 142
# entries); mkimage fails the build if the layout ever breaks that.
math(EXPR _launchcore_app_header_size
    "${LAUNCHCORE_APP_VECTOR_TABLE} - ${LAUNCHCORE_APP_SLOT_BASE}" OUTPUT_FORMAT HEXADECIMAL)
# Signing builds package the image unsigned ("not yet signed"); build.py signs
# it with the key tools and rebuilds factory-image, which then picks up the
# signed image. No-sign builds label the image as unsigned on purpose.
if(LAUNCHCORE_SIGNING)
    set(_launchcore_image_sign_args)
else()
    set(_launchcore_image_sign_args --no-sign)
endif()

add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> "${_app_bin}"
    COMMAND "${Python3_EXECUTABLE}" "${sedslaunchcore_SOURCE_DIR}/tools/mkimage.py"
            --input "${_app_bin}"
            --output "${_app_image}"
            --elf $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            --slot-base "${LAUNCHCORE_APP_SLOT_BASE}"
            --vector-table "${LAUNCHCORE_APP_VECTOR_TABLE}"
            --header-size "${_launchcore_app_header_size}"
            --check-vectors error
            --version "${LAUNCHCORE_APP_VERSION}"
            --xip
            ${_launchcore_image_sign_args}
    BYPRODUCTS "${_app_bin}" "${_app_image}"
    VERBATIM
)
add_custom_command(TARGET ${LAUNCHCORE_BOOTLOADER_TARGET} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${LAUNCHCORE_BOOTLOADER_TARGET}>
            "${_bootloader_bin}"
    BYPRODUCTS "${_bootloader_bin}"
    VERBATIM
)
add_custom_command(
    OUTPUT "${_factory_image}"
    COMMAND "${Python3_EXECUTABLE}" "${sedslaunchcore_SOURCE_DIR}/tools/mkfactory.py"
            --bootloader "${_bootloader_bin}"
            --bootloader-base 0x08000000
            --app "${_app_image}"
            --app-base "${LAUNCHCORE_APP_SLOT_BASE}"
            --metadata-base "${LAUNCHCORE_METADATA0_BASE}"
            # Both metadata pages in full (metadata1 erased): flashing the
            # factory image clears an older record in either page.
            --metadata1-base "${_launchcore_metadata1_base}"
            --metadata-size "${_launchcore_metadata_size}"
            --output "${_factory_image}"
    DEPENDS ${CMAKE_PROJECT_NAME} ${LAUNCHCORE_BOOTLOADER_TARGET}
            "${_app_image}" "${_bootloader_bin}"
    VERBATIM
)
add_custom_target(factory-image ALL DEPENDS "${_factory_image}")
launchcore_add_memory_report(
    NAME launchcore-memory-report
    BOOTLOADER_TARGET ${LAUNCHCORE_BOOTLOADER_TARGET}
    APPLICATION_TARGET ${CMAKE_PROJECT_NAME}
    BOOTLOADER_BINARY "${_bootloader_bin}"
    FIRMWARE_BINARY "${_app_bin}"
    BOOTLOADER_CAPACITY "${_launchcore_boot_capacity}"
    FIRMWARE_CAPACITY "${_launchcore_firmware_capacity}"
    TOTAL_FLASH_SIZE "${_launchcore_total_flash}"
    RAM_CAPACITY "${_launchcore_total_ram}")
add_dependencies(factory-image launchcore-memory-report)
