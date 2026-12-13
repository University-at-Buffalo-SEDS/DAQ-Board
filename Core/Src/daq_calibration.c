#include "daq_calibration.h"

#include "main.h"
#include "mcp3564r.h"
#include "mcp3564r_board_config.h"
#include "persistent_store.h"
#include "sd_card.h"
#include "sedsnet_config.h"
#ifdef TELEMETRY_ENABLED
#include "board_recovery_transport.h"
#endif

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

extern volatile uint32_t g_telemetry_discovery_seen;

#define DAQ_CALIBRATION_PERSIST_KEY 0x44414341u
#define DAQ_KG50_INPUT_PERSIST_KEY 0x4441494Eu
#define DAQ_KG1000_INPUT_PERSIST_KEY 0x4441494Bu /* "KIAD": 0 AMP1, 1 P5 differential */
#define DAQ_MCP_VREF_PERSIST_KEY 0x44415652u /* "DAVR": MCP3564R reference, float volts */
#define DAQ_CALIBRATION_RETRY_MS 500U
/* Trails a calibration stored in ADC-pin volts. Records without it (4, 11,
 * 15 or 17 floats) predate volts and use the legacy raw scale. */
#define DAQ_CALIBRATION_VOLTS_MARK 0x56544C56u

typedef struct
{
  daq_calibration_t calibration;
  uint32_t units;
} daq_calibration_record_t;

static daq_calibration_t g_calibration = {1.0f, 0.0f, 1.0f, 0.0f, {0.0f, 1.0f}, {0}, {0}};
static bool g_restore_attempted;
static bool g_vref_restored;
static bool g_vref_network_value_seen;
/* The reference in flash (nominal when none): written only when it differs. */
static float g_vref_stored = MCP3564R_NOMINAL_VREF_V;
static bool g_persist_ready;
#ifdef TELEMETRY_ENABLED
/* daq_acq_schedule.h: P6. Repeated for host harnesses. */
#ifndef DAQ_KG50_INPUT_DEFAULT
#define DAQ_KG50_INPUT_DEFAULT 1U
#endif
static uint8_t g_kg50_input_stored = DAQ_KG50_INPUT_DEFAULT;
static bool g_network_value_seen;
static bool g_kg50_network_value_seen;
static bool g_thermal_network_value_seen;
static bool g_filter_network_value_seen;
static bool g_input_network_value_seen;
static bool g_kg50_input_restored;
static uint8_t g_kg50_input_applied = DAQ_KG50_INPUT_DEFAULT;
static bool g_kg50_input_bench;
/* daq_acq_schedule.h: P5 (AMP1 is defective). Repeated for host harnesses. */
#ifndef DAQ_KG1000_INPUT_DEFAULT
#define DAQ_KG1000_INPUT_DEFAULT 1U
#endif
static uint8_t g_kg1000_input_stored = DAQ_KG1000_INPUT_DEFAULT;
static uint8_t g_kg1000_input_applied = DAQ_KG1000_INPUT_DEFAULT;
static bool g_kg1000_input_restored;
static bool g_kg1000_network_value_seen;
/* Nonzero while the applied calibration is not durable. The 500 ms poll
 * counts it 1, 2: the retry runs on every second tick (once per second). */
static uint8_t g_calibration_persist_pending;
static uint32_t g_last_refresh_ms;
#endif

volatile uint32_t g_daq_calibration_updates __attribute__((used, externally_visible));
volatile uint32_t g_daq_calibration_restores __attribute__((used, externally_visible));
volatile uint32_t g_daq_calibration_persist_writes __attribute__((used, externally_visible));
volatile uint32_t g_daq_calibration_errors __attribute__((used, externally_visible));
volatile uint32_t g_daq_kg50_input_restores __attribute__((used, externally_visible));
volatile uint32_t g_daq_kg50_input_persist_writes __attribute__((used, externally_visible));
volatile uint32_t g_daq_calibration_migrations __attribute__((used, externally_visible));
volatile uint32_t g_daq_kg1000_input_restores __attribute__((used, externally_visible));
volatile uint32_t g_daq_kg1000_input_persist_writes __attribute__((used, externally_visible));

static bool calibration_valid(const daq_calibration_t *value)
{
  if (value == NULL) return false;
  for (unsigned i = 0; i < 2; ++i)
    if (!isfinite(value->filter_tau_ms[i]) || value->filter_tau_ms[i] < 0.0f || value->filter_tau_ms[i] > 2000.0f) return false;
  for (unsigned i = 0; i < 4; ++i)
    if (!isfinite(value->thermal[i])) return false;
  for (unsigned i = 0; i < 7; ++i)
    if (!isfinite(value->kg50[i])) return false;
  if (value->thermal[0] < -40.0f || value->thermal[0] > 125.0f ||
      value->thermal[2] < -40.0f || value->thermal[2] > 125.0f) return false;
  return isfinite(value->kg1000_slope) &&
         isfinite(value->kg1000_intercept) && isfinite(value->iadc_slope) &&
         isfinite(value->iadc_intercept);
}

/* Local copy of the GroundStation's selection, so a reboot without the network
 * keeps scanning the same physical input. GroundStation's value still wins as
 * soon as it arrives; this board never publishes the variable. */
static void kg50_input_restore(void)
{
#ifdef TELEMETRY_ENABLED
  uint8_t stored = 0U;
  size_t size = sizeof(stored);
  const launchcore_persist_status_t status = persistent_store_get(
      DAQ_KG50_INPUT_PERSIST_KEY, &stored, &size);
  if (status == LAUNCHCORE_PERSIST_NOT_FOUND) return;
  if (status != LAUNCHCORE_PERSIST_OK || size != sizeof(stored) || stored > 1U)
  {
    g_daq_calibration_errors++;
    return;
  }
  g_kg50_input_stored = stored;
  g_kg50_input_applied = stored;
  g_kg50_input_restored = true;
  mcp3564r_request_kg50_input(stored);
  g_daq_kg50_input_restores++;
#endif
}

/* The KG1000 input (0 AMP1/CH0, 1 P5 differential CH4-CH5), kept like the
 * KG50 input: a reboot without the network converts the same physical input;
 * GroundStation's managed DAQ_KG1000_INPUT still wins once it arrives. */
static void kg1000_input_restore(void)
{
#ifdef TELEMETRY_ENABLED
  uint8_t stored = 0U;
  size_t size = sizeof(stored);
  const launchcore_persist_status_t status = persistent_store_get(
      DAQ_KG1000_INPUT_PERSIST_KEY, &stored, &size);
  if (status == LAUNCHCORE_PERSIST_NOT_FOUND) return;
  if (status != LAUNCHCORE_PERSIST_OK || size != sizeof(stored) || stored > 1U)
  {
    g_daq_calibration_errors++;
    return;
  }
  g_kg1000_input_stored = stored;
  g_kg1000_input_applied = stored;
  g_kg1000_input_restored = true;
  mcp3564r_request_kg1000_input(stored);
  g_daq_kg1000_input_restores++;
#endif
}

static bool vref_valid(float volts)
{
  return isfinite(volts) && volts >= MCP3564R_VREF_MIN_V && volts <= MCP3564R_VREF_MAX_V;
}

float daq_calibration_mcp_vref(uint32_t *source)
{
  if (source != NULL)
    *source = (g_vref_network_value_seen ? DAQ_MCP_VREF_FROM_STATION : 0U) |
              (g_vref_restored ? DAQ_MCP_VREF_RESTORED : 0U);
  return mcp3564r_vref_v();
}

void daq_calibration_from_legacy_raw(daq_calibration_t *calibration)
{
  daq_calibration_scale_input(calibration, MCP3564R_LEGACY_RAW_TO_VOLTS);
}

void daq_calibration_scale_input(daq_calibration_t *calibration, double k)
{
  /* kg = f(old) and new = old * k, so every coefficient of the input moves
   * by k while kg for the same ADC code stays the same. */
  calibration->kg1000_slope = (float)((double)calibration->kg1000_slope / k);
  double scale = 1.0;
  for (unsigned i = 1U; i <= 4U; ++i)
  {
    scale *= k;
    calibration->kg50[i] = (float)((double)calibration->kg50[i] / scale);
  }
  calibration->kg50[5] = (float)((double)calibration->kg50[5] * k); /* x0 */
  calibration->thermal[1] = (float)((double)calibration->thermal[1] * k);
  calibration->thermal[3] = (float)((double)calibration->thermal[3] * k);
}

static bool persist_record(const daq_calibration_t *calibration)
{
  const daq_calibration_record_t record = {*calibration, DAQ_CALIBRATION_VOLTS_MARK};
  return persistent_store_set(DAQ_CALIBRATION_PERSIST_KEY, &record, sizeof(record)) ==
         LAUNCHCORE_PERSIST_OK;
}

void daq_calibration_restore(void)
{
  if (g_restore_attempted) return;
  g_restore_attempted = true;
  if (persistent_store_init() != LAUNCHCORE_PERSIST_OK)
  {
    g_daq_calibration_errors++;
    return;
  }
  g_persist_ready = true;
  kg50_input_restore();
  kg1000_input_restore();
  float vref = 0.0f;
  size_t vref_size = sizeof(vref);
  const launchcore_persist_status_t vref_status = persistent_store_get(DAQ_MCP_VREF_PERSIST_KEY, &vref, &vref_size);
  if (vref_status == LAUNCHCORE_PERSIST_OK && vref_size == sizeof(vref) && vref_valid(vref))
  {
    g_mcp3564r_vref_v = vref;
    g_vref_stored = vref;
    g_vref_restored = true;
  }
  else if (vref_status != LAUNCHCORE_PERSIST_NOT_FOUND) g_daq_calibration_errors++;
  daq_calibration_record_t record = {g_calibration, 0U};
  size_t size = sizeof(record);
  const launchcore_persist_status_t status = persistent_store_get(
      DAQ_CALIBRATION_PERSIST_KEY, &record, &size);
  if (status == LAUNCHCORE_PERSIST_NOT_FOUND) return;
  const bool volts = size == sizeof(record) && record.units == DAQ_CALIBRATION_VOLTS_MARK;
  const bool legacy = size == sizeof(daq_calibration_t) || size == 4U * sizeof(float) ||
                      size == 11U * sizeof(float) || size == 15U * sizeof(float);
  if (status != LAUNCHCORE_PERSIST_OK || (!volts && !legacy))
  {
    g_daq_calibration_errors++;
    return;
  }
  /* One-time migration: a record from raw-scale firmware is converted and
   * stored again in volts. Until that write succeeds the legacy record stays
   * and is converted again at the next boot. */
  if (legacy) daq_calibration_from_legacy_raw(&record.calibration);
  if (!calibration_valid(&record.calibration))
  {
    g_daq_calibration_errors++;
    return;
  }
  g_calibration = record.calibration;
  g_daq_calibration_restores++;
  if (legacy)
  {
    if (persist_record(&g_calibration)) g_daq_calibration_migrations++;
    else g_daq_calibration_errors++;
  }
}

#ifdef TELEMETRY_ENABLED
/* A value this board refuses can never succeed on retransmit. Retire the SDK's
 * cached observation (user is the router) and acknowledge it without effect. */
static SedsResult refuse_calibration(const SedsPacketView *packet, void *user)
{
  if (packet != NULL)
    (void)seds_router_invalidate_network_variable_cache((SedsRouter *)user, packet->ty, NULL);
  g_daq_calibration_errors++;
  ++g_reliable_refusal_count;
  return SEDS_OK;
}

static void persist_calibration(void)
{
  if (!g_persist_ready) g_persist_ready = persistent_store_init() == LAUNCHCORE_PERSIST_OK;
  const daq_calibration_t current = daq_calibration_current();
  const float vref = mcp3564r_vref_v();
  if (!g_persist_ready || !persist_record(&current) ||
      (vref != g_vref_stored &&
       persistent_store_set(DAQ_MCP_VREF_PERSIST_KEY, &vref, sizeof(vref)) != LAUNCHCORE_PERSIST_OK))
  {
    g_daq_calibration_errors++;
    return;
  }
  g_vref_stored = vref;
  g_calibration_persist_pending = 0U;
  g_daq_calibration_persist_writes++;
}

static SedsResult apply_calibration(const SedsPacketView *packet, void *user)
{
  const bool filter = packet != NULL && packet->ty == SEDS_DT_DAQ_FILTER_CALIBRATION;
  const bool thermal = packet != NULL && packet->ty == SEDS_DT_DAQ_THERMAL_CALIBRATION;
  const bool kg50 = packet != NULL && packet->ty == SEDS_DT_DAQ_KG50_CALIBRATION;
  if (packet == NULL || (!filter && !thermal && !kg50 && packet->ty != SEDS_DT_DAQ_LOADCELL_CALIBRATION) ||
      packet->payload == NULL || packet->payload_len != (filter ? 2U : kg50 ? 7U : 4U) * sizeof(float))
  {
    return refuse_calibration(packet, user);
  }
  daq_calibration_t next = daq_calibration_current();
  memcpy(filter ? (void *)next.filter_tau_ms : thermal ? (void *)next.thermal : kg50 ? (void *)next.kg50 : (void *)&next,
         packet->payload, packet->payload_len);
  if (!calibration_valid(&next)) return refuse_calibration(packet, user);
  const bool changed = memcmp(&next, &g_calibration, sizeof(next)) != 0;
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  g_calibration = next;
  if (primask == 0U) __enable_irq();
  if (filter) g_filter_network_value_seen = true;
  else if (thermal) g_thermal_network_value_seen = true;
  else if (kg50) g_kg50_network_value_seen = true;
  else g_network_value_seen = true;
  g_daq_calibration_updates++;
  if (changed) sd_card_set_calibration(&next);
  if (changed || g_calibration_persist_pending)
  {
    /* Applied: acknowledge it whatever flash does. An error withholds the
     * receipt and stalls the station's ordered calibration stream behind
     * this write; durability is retried from the poll instead. */
    g_calibration_persist_pending = 1U;
    persist_calibration();
  }
  return SEDS_OK;
}

/* DAQ_MCP_REFERENCE: the MCP3564R reference in volts. Every MCP3564R volt
 * scales with it, so the on-board calibration (kg per volt) is converted in
 * the same step and kg for a given code does not move; the station converts
 * its own calibrations by the same rule and re-sends them. */
static SedsResult apply_mcp_reference(const SedsPacketView *packet, void *user)
{
  float vref;
  if (packet == NULL || packet->payload == NULL || packet->payload_len != sizeof(vref))
    return refuse_calibration(packet, user);
  memcpy(&vref, packet->payload, sizeof(vref));
  if (!vref_valid(vref)) return refuse_calibration(packet, user);
  const float old = mcp3564r_vref_v();
  if (vref != old)
  {
    daq_calibration_t next = daq_calibration_current();
    daq_calibration_scale_input(&next, (double)vref / (double)old);
    const bool keep = calibration_valid(&next);
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (keep) g_calibration = next;
    g_mcp3564r_vref_v = vref;
    if (primask == 0U) __enable_irq();
    if (!keep) g_daq_calibration_errors++;
    sd_card_set_calibration(&g_calibration);
    g_calibration_persist_pending = 1U;
    persist_calibration();
  }
  g_vref_network_value_seen = true;
  return SEDS_OK;
}

/* Applies and persists a KG50 input selection: the station's managed
 * variable and the ST-Link bench share it. Returns whether flash now holds
 * `input`. A failed write must not hold back the selection: only the next
 * reboot without GroundStation would see the older value. */
static bool select_kg50_input(uint8_t input)
{
  bool durable = input == g_kg50_input_stored;
  if (!durable)
  {
    if (g_persist_ready &&
        persistent_store_set(DAQ_KG50_INPUT_PERSIST_KEY, &input, sizeof(input)) == LAUNCHCORE_PERSIST_OK)
    {
      g_kg50_input_stored = input;
      g_daq_kg50_input_persist_writes++;
      durable = true;
    }
    else
    {
      g_daq_calibration_errors++;
    }
  }
  mcp3564r_request_kg50_input(input);
  g_kg50_input_applied = input;
  return durable;
}

static SedsResult apply_kg50_input(const SedsPacketView *packet, void *user)
{
  if (packet == NULL || packet->payload == NULL || packet->payload_len != 1U || ((const uint8_t *)packet->payload)[0] > 1U)
    return refuse_calibration(packet, user);
  const uint8_t input = ((const uint8_t *)packet->payload)[0];
  (void)select_kg50_input(input);
  g_input_network_value_seen = true;
  /* The station owns this selection and re-sends it while this board reports
   * another input. Its revision stamps are per calibration file (one per
   * station mode) and follow the station clock, so the SDK's same-sender
   * timestamp order would silently drop, yet acknowledge, a later selection
   * stamped older than the cached one. Keep no cached observation: the next
   * delivered selection always runs this callback. */
  if (user != NULL)
    (void)seds_router_invalidate_network_variable_cache((SedsRouter *)user, packet->ty, NULL);
  return SEDS_OK;
}

/* DAQ_KG1000_INPUT: the station's KG1000 input selection, applied at the next
 * frame and kept in flash. A failed write never holds back the selection. */
static SedsResult apply_kg1000_input(const SedsPacketView *packet, void *user)
{
  if (packet == NULL || packet->payload == NULL || packet->payload_len != 1U || ((const uint8_t *)packet->payload)[0] > 1U)
    return refuse_calibration(packet, user);
  const uint8_t input = ((const uint8_t *)packet->payload)[0];
  if (input != g_kg1000_input_stored)
  {
    if (g_persist_ready &&
        persistent_store_set(DAQ_KG1000_INPUT_PERSIST_KEY, &input, sizeof(input)) == LAUNCHCORE_PERSIST_OK)
    {
      g_kg1000_input_stored = input;
      g_daq_kg1000_input_persist_writes++;
    }
    else
    {
      g_daq_calibration_errors++;
    }
  }
  mcp3564r_request_kg1000_input(input);
  g_kg1000_input_applied = input;
  g_kg1000_network_value_seen = true;
  /* Same reason as the KG50 input: never keep a cached observation, so a
   * later selection stamped older by another station mode still applies. */
  if (user != NULL)
    (void)seds_router_invalidate_network_variable_cache((SedsRouter *)user, packet->ty, NULL);
  return SEDS_OK;
}

/* The bench's selection (daq_calibration.h). The bench gate (network down)
 * keeps it off the router thread's turn: a station selection arrives only
 * with the network up. */
#ifndef DAQ_KG50_SOURCE_RESTORED
#define DAQ_KG50_SOURCE_RESTORED 0x1U
#define DAQ_KG50_SOURCE_STATION 0x2U
#define DAQ_KG50_SOURCE_BENCH 0x4U
#endif
uint8_t daq_calibration_select_kg50_input_bench(uint8_t input, uint8_t *durable)
{
  if (input > 1U) return 0U;
  const bool stored = select_kg50_input(input);
  g_kg50_input_bench = true;
  if (durable != NULL) *durable = stored ? 1U : 0U;
  return 1U;
}

uint8_t daq_calibration_kg50_source(void)
{
  return (uint8_t)((g_kg50_input_restored ? DAQ_KG50_SOURCE_RESTORED : 0U) |
                   (g_input_network_value_seen ? DAQ_KG50_SOURCE_STATION : 0U) |
                   (g_kg50_input_bench ? DAQ_KG50_SOURCE_BENCH : 0U));
}

/* BOARD_HEALTH word 15 bits (daq_calibration.h). Here, not in the header:
 * host tests build this file against their own stub header. */
#define DAQ_CONFIG_FROM_STATION_LOADCELL 0x01U
#define DAQ_CONFIG_FROM_STATION_KG50 0x02U
#define DAQ_CONFIG_FROM_STATION_THERMAL 0x04U
#define DAQ_CONFIG_FROM_STATION_FILTER 0x08U
#define DAQ_CONFIG_FROM_STATION_INPUT 0x10U
#define DAQ_CONFIG_RESTORED 0x20U
#define DAQ_CONFIG_NOT_DURABLE 0x40U
#define DAQ_CONFIG_INPUT_RESTORED 0x80U
#define DAQ_CONFIG_INPUT_SHIFT 8U
#define DAQ_CONFIG_VREF_FROM_STATION 0x200U
#define DAQ_CONFIG_VREF_RESTORED 0x400U
#define DAQ_CONFIG_KG1000_INPUT_SHIFT 11U
#define DAQ_CONFIG_KG1000_FROM_STATION 0x1000U
#define DAQ_CONFIG_KG1000_RESTORED 0x2000U

/* IEEE CRC-32 (launchcore_crc32), bitwise: the identity is computed once per
 * 5 s health report over 68 bytes. */
static uint32_t identity_crc(uint32_t crc, const void *data, size_t len)
{
  const uint8_t *bytes = (const uint8_t *)data;
  crc = ~crc;
  while (len--)
  {
    crc ^= *bytes++;
    for (unsigned bit = 0; bit < 8U; ++bit) crc = (crc >> 1) ^ (0xEDB88320u & (0U - (crc & 1U)));
  }
  return ~crc;
}

uint32_t daq_calibration_identity(uint32_t *flags)
{
  const daq_calibration_t c = daq_calibration_current();
  /* Station payload order, field by field: the station hashes the bytes it
   * sends, so the identity does not depend on units or struct padding. */
  uint32_t crc = identity_crc(0U, &c.kg1000_slope, sizeof c.kg1000_slope);
  crc = identity_crc(crc, &c.kg1000_intercept, sizeof c.kg1000_intercept);
  crc = identity_crc(crc, &c.iadc_slope, sizeof c.iadc_slope);
  crc = identity_crc(crc, &c.iadc_intercept, sizeof c.iadc_intercept);
  crc = identity_crc(crc, c.kg50, sizeof c.kg50);
  crc = identity_crc(crc, c.thermal, sizeof c.thermal);
  crc = identity_crc(crc, c.filter_tau_ms, sizeof c.filter_tau_ms);
  const float vref = mcp3564r_vref_v();
  crc = identity_crc(crc, &vref, sizeof vref);
  if (flags != NULL)
  {
    *flags = (g_network_value_seen ? DAQ_CONFIG_FROM_STATION_LOADCELL : 0U) |
             (g_kg50_network_value_seen ? DAQ_CONFIG_FROM_STATION_KG50 : 0U) |
             (g_thermal_network_value_seen ? DAQ_CONFIG_FROM_STATION_THERMAL : 0U) |
             (g_filter_network_value_seen ? DAQ_CONFIG_FROM_STATION_FILTER : 0U) |
             (g_input_network_value_seen ? DAQ_CONFIG_FROM_STATION_INPUT : 0U) |
             (g_daq_calibration_restores != 0U ? DAQ_CONFIG_RESTORED : 0U) |
             (g_calibration_persist_pending != 0U ? DAQ_CONFIG_NOT_DURABLE : 0U) |
             (g_kg50_input_restored ? DAQ_CONFIG_INPUT_RESTORED : 0U) |
             ((uint32_t)(g_kg50_input_applied & 1U) << DAQ_CONFIG_INPUT_SHIFT) |
             (g_vref_network_value_seen ? DAQ_CONFIG_VREF_FROM_STATION : 0U) |
             (g_vref_restored ? DAQ_CONFIG_VREF_RESTORED : 0U) |
             ((uint32_t)(g_kg1000_input_applied & 1U) << DAQ_CONFIG_KG1000_INPUT_SHIFT) |
             (g_kg1000_network_value_seen ? DAQ_CONFIG_KG1000_FROM_STATION : 0U) |
             (g_kg1000_input_restored ? DAQ_CONFIG_KG1000_RESTORED : 0U);
  }
  return crc;
}

SedsResult daq_calibration_init(SedsRouter *router)
{
  if (router == NULL) return SEDS_BAD_ARG;
  daq_calibration_restore();
  sd_card_set_calibration(&g_calibration);
  SedsResult result = seds_router_enable_network_variable(
      router, SEDS_DT_DAQ_LOADCELL_CALIBRATION, true, false);
  if (result != SEDS_OK) return result;
  result = seds_router_on_network_variable_update(
      router, SEDS_DT_DAQ_LOADCELL_CALIBRATION, apply_calibration, router);
  if (result != SEDS_OK) return result;
  result = seds_router_enable_network_variable(router, SEDS_DT_DAQ_KG50_CALIBRATION, true, false);
  if (result != SEDS_OK) return result;
  result = seds_router_on_network_variable_update(router, SEDS_DT_DAQ_KG50_CALIBRATION,
                                                  apply_calibration, router);
  if (result != SEDS_OK) return result;
  result = seds_router_enable_network_variable(router, SEDS_DT_DAQ_THERMAL_CALIBRATION, true, false);
  if (result != SEDS_OK) return result;
  result = seds_router_on_network_variable_update(router, SEDS_DT_DAQ_THERMAL_CALIBRATION,
                                                  apply_calibration, router);
  if (result != SEDS_OK) return result;
  result = seds_router_enable_network_variable(router, SEDS_DT_DAQ_FILTER_CALIBRATION, true, false);
  if (result != SEDS_OK) return result;
  result = seds_router_on_network_variable_update(router, SEDS_DT_DAQ_FILTER_CALIBRATION, apply_calibration, router);
  if (result != SEDS_OK) return result;
  result = seds_router_enable_network_variable(router, SEDS_DT_DAQ_KG50_INPUT, true, false);
  if (result != SEDS_OK) return result;
  result = seds_router_on_network_variable_update(router, SEDS_DT_DAQ_KG50_INPUT, apply_kg50_input, router);
  if (result != SEDS_OK) return result;
  result = seds_router_enable_network_variable(router, SEDS_DT_DAQ_KG1000_INPUT, true, false);
  if (result != SEDS_OK) return result;
  result = seds_router_on_network_variable_update(router, SEDS_DT_DAQ_KG1000_INPUT, apply_kg1000_input, router);
  if (result != SEDS_OK) return result;
  result = seds_router_enable_network_variable(router, SEDS_DT_DAQ_MCP_REFERENCE, true, false);
  if (result != SEDS_OK) return result;
  result = seds_router_on_network_variable_update(router, SEDS_DT_DAQ_MCP_REFERENCE, apply_mcp_reference, router);
  g_last_refresh_ms = HAL_GetTick();
  return result;
}

SedsResult daq_calibration_poll(SedsRouter *router)
{
  if (router == NULL) return SEDS_BAD_ARG;
  const bool all_seen = g_network_value_seen && g_kg50_network_value_seen && g_thermal_network_value_seen &&
                        g_filter_network_value_seen && g_input_network_value_seen && g_vref_network_value_seen &&
                        g_kg1000_network_value_seen;
  if ((all_seen && !g_calibration_persist_pending) || g_telemetry_discovery_seen == 0U) return SEDS_OK;
  const uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - g_last_refresh_ms) < DAQ_CALIBRATION_RETRY_MS) return SEDS_OK;
  g_last_refresh_ms = now;
  if (g_calibration_persist_pending && ++g_calibration_persist_pending > 2U)
  {
    g_calibration_persist_pending = 1U;
    persist_calibration();
  }
  if (all_seen) return SEDS_OK;
  SedsResult result = SEDS_OK;
  if (!g_network_value_seen)
    result = seds_router_request_managed_variable(router, SEDS_DT_DAQ_LOADCELL_CALIBRATION);
  if (result == SEDS_OK && !g_kg50_network_value_seen)
    result = seds_router_request_managed_variable(router, SEDS_DT_DAQ_KG50_CALIBRATION);
  if (result == SEDS_OK && !g_thermal_network_value_seen)
    result = seds_router_request_managed_variable(router, SEDS_DT_DAQ_THERMAL_CALIBRATION);
  if (result == SEDS_OK && !g_filter_network_value_seen)
    result = seds_router_request_managed_variable(router, SEDS_DT_DAQ_FILTER_CALIBRATION);
  if (result == SEDS_OK && !g_input_network_value_seen)
    result = seds_router_request_managed_variable(router, SEDS_DT_DAQ_KG50_INPUT);
  if (result == SEDS_OK && !g_vref_network_value_seen)
    result = seds_router_request_managed_variable(router, SEDS_DT_DAQ_MCP_REFERENCE);
  if (result == SEDS_OK && !g_kg1000_network_value_seen)
    result = seds_router_request_managed_variable(router, SEDS_DT_DAQ_KG1000_INPUT);
  return result;
}

#endif

daq_calibration_t daq_calibration_current(void)
{
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const daq_calibration_t result = g_calibration;
  if (primask == 0U) __enable_irq();
  return result;
}

float daq_calibration_apply_kg1000(float raw_value)
{
  return g_calibration.kg1000_slope * raw_value + g_calibration.kg1000_intercept;
}

float daq_calibration_apply_kg50(const daq_calibration_t *calibration, float raw_value)
{
  const float *c = calibration->kg50;
  const float x = raw_value - c[5];
  return ((((c[4] * x + c[3]) * x + c[2]) * x + c[1]) * x + c[0]) - c[6];
}

float daq_calibration_temperature_raw(const daq_calibration_t *calibration,
                                      unsigned channel, float raw, float temperature_c)
{
  if (channel > 1U) return NAN;
  const float *t = &calibration->thermal[channel * 2U];
  if (t[1] == 0.0f) return raw;
  if (!isfinite(temperature_c) || temperature_c < -40.0f || temperature_c > 125.0f) return NAN;
  return raw - t[1] * (temperature_c - t[0]);
}

