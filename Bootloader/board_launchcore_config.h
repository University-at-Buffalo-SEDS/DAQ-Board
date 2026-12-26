#pragma once

/*
 * LaunchCore configuration for the DAQ board (LAUNCHCORE_CONFIG_FILE, included
 * first by launchcore/config.h). The bootloader and the application are both
 * built with it, so they agree on every value here.
 */

/* Bootloader version. Raise it with every bootloader release so a bundle
 * carrying the new bootloader is installed (LaunchCore compares it with the
 * running one). Boards built before LaunchCore 4 ran the default, 1. */
/* 2 was LaunchCore 4.0.0; 3 is 4.1.0 (flash ECC handling in the bootloader). */
#define LAUNCHCORE_BOOTLOADER_VERSION 3u

/* One bootloader, no first stage (LaunchCore 4 makes two copies the default,
 * docs/two_bootloader_copies.md there). The STM32U585 would have the flash
 * and SRAM for two copies, but the layout has none: slot A starts right after
 * the 32 KiB bootloader region, so a first stage and two copies would move
 * slot A and need a wired re-flash of every board. The application also has
 * the delta receiver only (Core/Src/ota_stream.c), which never carries a
 * bootloader, so a second copy could not be updated over the air anyway.
 * See docs/launchcore-security.md. */
#define LAUNCHCORE_BOOTLOADER_COPIES 0
