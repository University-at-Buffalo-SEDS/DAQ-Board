include(FetchContent)

set(SEDSNET_SCHEMA_FILE "${CMAKE_SOURCE_DIR}/config/sedsnet.json")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
             "${SEDSNET_SCHEMA_FILE}"
             "${CMAKE_SOURCE_DIR}/third_party/embedded-crc32fast/Cargo.toml"
             "${CMAKE_SOURCE_DIR}/third_party/embedded-crc32fast/src/lib.rs")

include("${CMAKE_CURRENT_LIST_DIR}/sedsnet_profile.cmake")
set(SEDSNET_EMBEDDED_BUILD ON CACHE BOOL "Build SEDSNet for an embedded target" FORCE)
# SEDSnet 9 multipath scheduling learns each side's one-way latency, drain
# rate, loss and RX liveness (about 3.5 KB of flash). The sides' links are
# also declared (seds_router_set_side_link_estimate) where they are created.
set(SEDSNET_PATH_ESTIMATION ON CACHE BOOL
    "Measure link latency/rate/loss/liveness for SEDSnet multipath scheduling" FORCE)
# No packet FEC on this CAN-only board (the embedded default): the CAN link
# rarely loses frames. Repairs a peer sends are dropped.
set(SEDSNET_FEC OFF CACHE BOOL "" FORCE)
set(SEDSNET_FEC_XOR OFF CACHE BOOL "" FORCE)
set(SEDSNET_FEC_DECODE_XOR OFF CACHE BOOL "" FORCE)
# The U585 has room to optimize the router for throughput instead of code size.
set(SEDSNET_ENV_CARGO_PROFILE_RELEASE_EMBEDDED_OPT_LEVEL "3" CACHE STRING "" FORCE)
set(SEDSNET_ENABLE_CRYPTOGRAPHY ON CACHE BOOL
    "Enable the board HASH-backed SEDSNet cryptography provider" FORCE)

# SEDSnet 11 delta batching and the zstd workspace stay out of this board's
# build; telemetry.c also sets batch_max_delay_ms = 0 (off). Without
# honest-codec-caps (implied only by those features) the link capability
# bits are those of SEDSnet 10.0.x.
set(SEDSNET_BATCH_DELTA OFF CACHE BOOL "" FORCE)
set(SEDSNET_BATCH_ZSTD OFF CACHE BOOL "" FORCE)
set(SEDSNET_ZSTD_WORKSPACE OFF CACHE BOOL "" FORCE)

include("${CMAKE_SOURCE_DIR}/cmake/sedsnet_source.cmake")

if(SEDSNET_COMPACT_PACKET_STORE AND NOT EXISTS "${SEDSNET_DIR}/src/packet_store.rs")
    message(FATAL_ERROR "Selected SEDSnet lacks the packet arena; fetch dev or supply a current dev checkout")
endif()

FetchContent_Declare(
    sedsnet
    GIT_REPOSITORY https://github.com/Rylan-Meilutis/SEDSnet.git
    GIT_TAG ${SEDSNET_GIT_REF}
    GIT_SHALLOW FALSE
    PATCH_COMMAND ${CMAKE_COMMAND}
                  -DSEDSNET_SOURCE_DIR=<SOURCE_DIR>
                  -DSEDSNET_SCHEMA_FILE=${SEDSNET_SCHEMA_FILE}
                  -DSEDSNET_CRC32_DIR=${CMAKE_SOURCE_DIR}/third_party/embedded-crc32fast
                  -P ${CMAKE_SOURCE_DIR}/cmake/prepare_sedsnet.cmake
)
FetchContent_MakeAvailable(sedsnet)

# Copy the board schema during configure, before Ninja calculates whether the
# Rust archive is stale. Deleting/touching files from a build-time dependency
# races Ninja's initial dirty check and can remove the archive immediately
# before the firmware link step.
configure_file("${SEDSNET_SCHEMA_FILE}"
               "${sedsnet_SOURCE_DIR}/telemetry_config.json" COPYONLY)
# build.rs reads the schema and SEDSNET_* settings; touching it makes Cargo
# rerun it and rebuild SEDSnet. Only when those inputs (or the selected
# source) changed since this build directory last built it, not every configure.
file(SHA256 "${SEDSNET_SCHEMA_FILE}" _sedsnet_schema_sha)
get_cmake_property(_sedsnet_all_vars VARIABLES)
set(_sedsnet_inputs "${sedsnet_SOURCE_DIR}|${_sedsnet_schema_sha}")
foreach(_v IN LISTS _sedsnet_all_vars)
    if(_v MATCHES "^SEDSNET_" AND NOT _v STREQUAL "SEDSNET_DIR")
        string(APPEND _sedsnet_inputs "|${_v}=${${_v}}")
    endif()
endforeach()
string(SHA256 _sedsnet_inputs_sha "${_sedsnet_inputs}")
set(_sedsnet_stamp "${CMAKE_BINARY_DIR}/sedsnet-inputs.sha256")
set(_sedsnet_stamp_old "")
if(EXISTS "${_sedsnet_stamp}")
    file(READ "${_sedsnet_stamp}" _sedsnet_stamp_old)
endif()
if(NOT _sedsnet_stamp_old STREQUAL _sedsnet_inputs_sha)
    file(TOUCH "${sedsnet_SOURCE_DIR}/build.rs")
    file(WRITE "${_sedsnet_stamp}" "${_sedsnet_inputs_sha}")
endif()
target_link_libraries(${CMAKE_PROJECT_NAME} sedsnet::sedsnet)
add_dependencies(${CMAKE_PROJECT_NAME} sedsnet_build)
