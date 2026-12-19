#ifndef BOARD_HEALTH_H
#define BOARD_HEALTH_H
#include "sedsnet_config.h"
/* Low-priority, unreliable 96-byte report every five seconds; DAQ adds a
 * separate 32-byte SD status report (DAQ_SD_HEALTH) and a 140-byte SD write
 * statistics report (DAQ_SD_WRITE_STATS, sd_write_stats.h) so existing v1
 * schemas remain compatible. No polling API or heap walk; bounded refusal
 * accounting, no retry storm. */
void board_health_poll(SedsRouter *router);
#endif
