#ifndef BOARD_BOOT_ENTROPY_H
#define BOARD_BOOT_ENTROPY_H
/* Boot entropy for SEDSnet 9 (seds_set_boot_entropy).
 *
 * Every reliable frame a router originates carries its boot epoch; receivers
 * keep a per-source anti-replay window and treat a new epoch as a restart.
 * An embedded router's epoch is otherwise derived from its creation time and
 * stack address, both identical on every boot, so a restarted board would
 * reuse its previous epoch and peers would suppress its new frames as
 * replays until its origin sequence passed the old one.
 *
 * Source: the recovery boot generation, a counter kept in the LaunchCore
 * persistent store and incremented (and read back) on every boot by
 * board_recovery_boot_generation() before ThreadX starts, so every boot has a
 * new value, including in the firmware simulator. The SysTick phase is mixed
 * in as well; it is all there is if the store could not be written (the
 * generation is then 0).
 *
 * Call once, after board_recovery_boot_generation() and before any router is
 * created (seds_set_boot_entropy XORs into the seed). */
#include <stdint.h>
#include "main.h"

static inline uint32_t board_boot_entropy_mix(uint32_t h, uint32_t v)
{
  h ^= v;
  h *= 0x9E3779B1U;
  return h ^ (h >> 15);
}

static inline uint32_t board_boot_entropy(uint64_t boot_generation)
{
  uint32_t h = 0x811C9DC5U;
  h = board_boot_entropy_mix(h, (uint32_t)boot_generation);
  h = board_boot_entropy_mix(h, (uint32_t)(boot_generation >> 32));
  return board_boot_entropy_mix(h, SysTick->VAL);
}

#endif
