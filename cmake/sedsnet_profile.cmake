# SEDSnet build profile, applied before the SDK is configured.
#
# Every firmware build, Debug included, links the SDK built with Cargo's
# release-embedded profile (fat LTO, one codegen unit, panic=abort) and the
# board's zstd options. A Debug-profile SDK does not fit in flash, so only the
# board's own C sources follow CMAKE_BUILD_TYPE.
set(SEDSNET_FORCE_RELEASE ON CACHE BOOL
    "Build SEDSnet in release mode even for Debug firmware builds" FORCE)

# Debug builds keep SEDSnet's Rust debug info so it can be stepped through.
# DWARF is never loaded into flash. Release leaves the SDK profile untouched:
# an empty value is not forwarded to Cargo.
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    set(_sedsnet_debug_info "full")
else()
    set(_sedsnet_debug_info "")
endif()
set(SEDSNET_ENV_CARGO_PROFILE_RELEASE_EMBEDDED_DEBUG "${_sedsnet_debug_info}" CACHE STRING
    "SEDSnet Rust debug info; set for Debug firmware builds only" FORCE)
unset(_sedsnet_debug_info)
