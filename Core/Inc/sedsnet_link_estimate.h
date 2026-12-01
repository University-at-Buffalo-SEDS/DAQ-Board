#ifndef SEDSNET_LINK_ESTIMATE_H
#define SEDSNET_LINK_ESTIMATE_H
/* Declared link estimates for SEDSnet 9 path scheduling
 * (seds_router_set_side_link_estimate: serialization rate in bytes/s and
 * one-way latency in microseconds beyond serialization). Among redundant
 * paths to a node each frame goes where it is expected to arrive first;
 * path estimation (SEDSNET_PATH_ESTIMATION) keeps refining both values from
 * hop ACK and time-sync round trips. Declare the physical link here, not a
 * measured average. */
#include <stdint.h>

/* CAN FD without bit-rate switch: a full 64-byte frame takes about 600 bit
 * times at the nominal rate (22 arbitration/control bits, 512 data bits, the
 * 4-bit stuff count, the 21-bit CRC with its ~7 fixed stuff bits, 13 bits of
 * delimiters/ACK/EOF/intermission, and ~20 dynamic stuff bits). */
#define SEDSNET_LINK_CAN_FD_BITS_PER_64B_FRAME 600U
#define SEDSNET_LINK_CAN_FD_RATE_BPS(nominal_bit_rate) \
  ((uint64_t)(nominal_bit_rate) * 64U / SEDSNET_LINK_CAN_FD_BITS_PER_64B_FRAME)
/* Beyond serialization a CAN frame waits for the receiver's RX interrupt and
 * one pass of its telemetry worker, which drains the CAN ring about every
 * millisecond. */
#define SEDSNET_LINK_CAN_LATENCY_US 1000U

/* UART 8N1: ten bit times per byte. */
#define SEDSNET_LINK_UART_RATE_BPS(baud) ((uint64_t)(baud) / 10U)
/* Beyond serialization: the receiver's idle-line/DMA event and one worker
 * pass. */
#define SEDSNET_LINK_UART_LATENCY_US 1000U

#endif
