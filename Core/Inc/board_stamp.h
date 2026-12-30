#ifndef BOARD_STAMP_H
#define BOARD_STAMP_H
#include <stdint.h>
/* A SEDSnet network stamp (time_epoch, timestamp_ms) as one ordered 64-bit
 * key: the epoch in the top 16 bits, the Unix milliseconds in the low 48.
 * Keys order exactly like seds_stamp_cmp(), so a stored ordering mark (the
 * persisted recovery floor, commissioning history, attempted stamps) keeps its
 * 64-bit layout and plain comparisons while it carries the epoch; a record
 * written before epochs existed reads as epoch 0. 0 means no usable stamp.
 *
 * The epoch and millisecond accessors are CoreLib STAMP (seds/core/stamp.h,
 * docs/corelib.md); these are this board's names for them. board_stamp_key()
 * stays here: it refuses ms = 2^48 - 1 as well, one value earlier than
 * CoreLib's seds_core_stamp_key(), so it is not the same function (CoreLib
 * docs/migration.md, drift 7). */
#include "seds/core/stamp.h"
#define BOARD_STAMP_MS_LIMIT (UINT64_C(1) << 48)
static inline uint64_t board_stamp_key(uint16_t epoch, uint64_t ms)
{
  return ms == 0U || ms >= BOARD_STAMP_MS_LIMIT - 1U ? 0U : ((uint64_t)epoch << 48) | ms;
}
#define board_stamp_epoch seds_core_stamp_epoch
#define board_stamp_ms seds_core_stamp_ms
#endif
