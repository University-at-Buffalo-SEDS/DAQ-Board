# SEDS CoreLib (shared board application code), pinned to one release commit
# like LaunchCore. Its source is cached in .deps/ at the repository root
# (outside build/, so it survives `build.py clean`): with that commit already
# there, no network is needed. A cached checkout at another commit is never
# used. FETCHCONTENT_SOURCE_DIR_SEDS_CORELIB points at a local checkout while
# developing CoreLib itself. tests/corelib_src.py reads the pin below.
#
# Modules this board uses (docs/corelib.md): HEALTH and the STAMP accessors
# (header only), LOG bound to the board at build time through
# Core/Inc/board_corelib_port.h. SAFETY is always built but not called yet.
# ROUTER, CRC32 and PERSIST stay in the board (docs/corelib.md says why).
include(FetchContent)
if(POLICY CMP0169)
    cmake_policy(SET CMP0169 OLD)
endif()

set(SEDS_CORELIB_GIT_COMMIT "19e854fc985ec19355682ad91b678d36b40530c6")  # v0.1.1
if(NOT DEFINED SEDS_DEPS_DIR)
    set(SEDS_DEPS_DIR "${CMAKE_SOURCE_DIR}/.deps" CACHE PATH
        "Persistent cache of fetched dependency sources (SEDSnet, LaunchCore, CoreLib)")
endif()
set(_seds_corelib_cache "${SEDS_DEPS_DIR}/seds-corelib-${SEDS_CORELIB_GIT_COMMIT}")

if(NOT FETCHCONTENT_SOURCE_DIR_SEDS_CORELIB AND EXISTS "${_seds_corelib_cache}")
    set(_seds_corelib_head "")
    set(_seds_corelib_rc 1)
    if(EXISTS "${_seds_corelib_cache}/.git")
        execute_process(COMMAND git -C "${_seds_corelib_cache}" rev-parse HEAD
                        OUTPUT_VARIABLE _seds_corelib_head OUTPUT_STRIP_TRAILING_WHITESPACE
                        RESULT_VARIABLE _seds_corelib_rc ERROR_QUIET)
    endif()
    if(_seds_corelib_rc EQUAL 0 AND _seds_corelib_head STREQUAL SEDS_CORELIB_GIT_COMMIT)
        set(FETCHCONTENT_SOURCE_DIR_SEDS_CORELIB "${_seds_corelib_cache}")
    else()
        message(STATUS "seds-corelib: cached checkout is not ${SEDS_CORELIB_GIT_COMMIT}; fetching again")
        file(REMOVE_RECURSE "${_seds_corelib_cache}")
    endif()
endif()

FetchContent_Declare(
    seds_corelib
    GIT_REPOSITORY https://github.com/University-at-Buffalo-SEDS/seds-corelib.git
    GIT_TAG ${SEDS_CORELIB_GIT_COMMIT}
    GIT_SHALLOW FALSE
    SOURCE_DIR "${_seds_corelib_cache}")
FetchContent_GetProperties(seds_corelib)
if(NOT seds_corelib_POPULATED)
    FetchContent_Populate(seds_corelib)
endif()

if(TARGET sedsnet::sedsnet)
    # Only what this board uses is built; the rest come later.
    set(SEDS_CORE_WITH_STAMP ON)
    set(SEDS_CORE_WITH_HEALTH ON)
    set(SEDS_CORE_WITH_LOG ON)
    set(SEDS_CORE_WITH_CRC32 OFF)
    set(SEDS_CORE_WITH_PERSIST OFF)
    set(SEDS_CORE_WITH_ROUTER OFF)
    # The returned status is the whole failure report (no text tables).
    set(SEDS_CORE_FAIL_REPORT OFF)
    # LOG uses the board's router getter, mutex, stdout and error type.
    set(SEDS_CORE_PORT_HEADER "${CMAKE_SOURCE_DIR}/Core/Inc/board_corelib_port.h")
    add_subdirectory("${seds_corelib_SOURCE_DIR}" "${seds_corelib_BINARY_DIR}")
    # This board's release link is not LTO: CoreLib is an ordinary static
    # library compiled with the board's flags (-ffunction-sections, so the
    # link keeps only what is called).
    target_link_libraries(${CMAKE_PROJECT_NAME} seds::corelib)
else()
    # No SEDSnet (ENABLE_TELEMETRY=OFF): only the header-only modules are
    # used (STAMP and HEALTH, through board_stamp.h and
    # board_temperature_math.h), so only the include path is needed.
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE "${seds_corelib_SOURCE_DIR}/include")
endif()
