#ifndef DAQ_BENCH_PROTO_H
#define DAQ_BENCH_PROTO_H

/* ST-Link bench link protocol (docs/stlink-bench.md is the normative text;
 * tools/daq_bench/protocol.py is the host implementation). Framing, CRC,
 * payload layouts and request handling, with no HAL, RTOS or SEDSnet
 * dependency, so host tests compile it directly.
 *
 * Frame (little endian):
 *   0xA5 0x5A | version | type | seq | len (u16) | payload[len] | crc32 (u32)
 * The CRC is CRC-32/IEEE (zlib.crc32) over version..payload. */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "daq_dac_control.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DAQ_BENCH_SYNC0 0xA5U
#define DAQ_BENCH_SYNC1 0x5AU
/* 2: DAC levels are P10 connector volts and INFO reports the output gain. */
#define DAQ_BENCH_VERSION 2U
/* Minor revision, carried in the payloads it extended (a host accepts the
 * shorter version-2.0 payloads of older firmware):
 *   1: INFO + bench waveform limits; STATUS + acquisition health and each
 *      DAC channel's applied waveform; SAMPLE + per-channel invalid reason
 *      and commanded DAC levels; SET_WAVE. */
#define DAQ_BENCH_MINOR 3U
/*   2: STATUS + KG50 input (and who set it), thread CPU load and the
 *      acquisition cycle time/overruns; SAMPLE + the KG50 input; entry
 *      reason 6 (not selected); SET_KG50.
 *   3: no layout change. DAC channel c is BOARD output OUTc+1
 *      (daq_dac_map.h: 0 = OUT1 = P10 pin 5/PA5, 1 = OUT2 = P10 pin 2/PA4)
 *      in SET_DAC, SET_WAVE, DAC_RESULT, STATUS and SAMPLE; before, c was
 *      MCU channel DAC1 OUTc+1. Hosts must not drive the DAC of an older
 *      board. */
#define DAQ_BENCH_HEADER_BYTES 7U
#define DAQ_BENCH_CRC_BYTES 4U
#define DAQ_BENCH_PAYLOAD_MAX 320U
#define DAQ_BENCH_FRAME_MAX (DAQ_BENCH_HEADER_BYTES + DAQ_BENCH_PAYLOAD_MAX + DAQ_BENCH_CRC_BYTES)

/* Requests (host -> board) and their replies (type | 0x80). */
#define DAQ_BENCH_HELLO 0x01U       /* -> INFO */
#define DAQ_BENCH_GET_STATUS 0x02U  /* -> STATUS */
#define DAQ_BENCH_READ 0x03U        /* -> SAMPLE */
#define DAQ_BENCH_STREAM 0x04U      /* u16 rate_hz (0 = stop) -> STREAM_ACK, then SAMPLEs */
#define DAQ_BENCH_SET_DAC 0x05U     /* -> DAC_RESULT */
#define DAQ_BENCH_SET_WAVE 0x06U    /* -> DAC_RESULT (minor 1) */
#define DAQ_BENCH_SET_KG50 0x07U    /* -> KG50_RESULT (minor 2) */
#define DAQ_BENCH_REPLY 0x80U
#define DAQ_BENCH_INFO (DAQ_BENCH_HELLO | DAQ_BENCH_REPLY)
#define DAQ_BENCH_STATUS (DAQ_BENCH_GET_STATUS | DAQ_BENCH_REPLY)
#define DAQ_BENCH_SAMPLE (DAQ_BENCH_READ | DAQ_BENCH_REPLY)
#define DAQ_BENCH_STREAM_ACK (DAQ_BENCH_STREAM | DAQ_BENCH_REPLY)
#define DAQ_BENCH_DAC_RESULT (DAQ_BENCH_SET_DAC | DAQ_BENCH_REPLY)
#define DAQ_BENCH_KG50_RESULT (DAQ_BENCH_SET_KG50 | DAQ_BENCH_REPLY)
#define DAQ_BENCH_ERROR 0xFFU       /* u8 code, u8 request type, u8 board version */

typedef enum {
  DAQ_BENCH_ERR_VERSION = 1,     /* Frame version differs: payload byte 2 is ours. */
  DAQ_BENCH_ERR_UNKNOWN_TYPE = 2,
  DAQ_BENCH_ERR_BAD_LENGTH = 3,
  DAQ_BENCH_ERR_BAD_VALUE = 4,
  DAQ_BENCH_ERR_BUSY = 5         /* A SET_DAC is still being applied. */
} daq_bench_error_t;

#define DAQ_BENCH_STREAM_MAX_HZ 20U
#define DAQ_BENCH_SESSION_TIMEOUT_MS 5000U
#define DAQ_BENCH_DAC_REPLY_TIMEOUT_MS 500U
/* A partial frame idle this long is discarded (a whole frame at 115200 baud
 * takes under 30 ms). */
#define DAQ_BENCH_STALE_MS 50U

/* DAC_RESULT result byte: daq_dac_result_t values, plus these. */
#define DAQ_BENCH_DAC_UNAVAILABLE 0xF0U /* Firmware built without DAC control. */
#define DAQ_BENCH_DAC_TIMEOUT 0xF1U     /* The DAC service did not answer. */

/* SAMPLE contents. */
#define DAQ_BENCH_MCP_CHANNELS 9U   /* MCP3564R CH0..CH7 and CH9 (P6 differential). */
#define DAQ_BENCH_ANALOG_VALUES 17U
#define DAQ_BENCH_MCP_VALID 0x01U
#define DAQ_BENCH_MCP_OVER_HIGH 0x02U
#define DAQ_BENCH_MCP_OVER_LOW 0x04U
/* Why an MCP3564R entry has no current value (SAMPLE entry byte 3, minor 1;
 * 0 on older firmware). */
typedef enum {
  DAQ_BENCH_REASON_NONE = 0,         /* Valid and current. */
  DAQ_BENCH_REASON_NOT_STARTED = 1,  /* Acquisition not initialised yet. */
  DAQ_BENCH_REASON_MCP_FAULT = 2,    /* MCP3564R bring-up failed; retrying (STATUS says why). */
  DAQ_BENCH_REASON_MCP_RECOVERING = 3, /* Frame engine fault; device being re-initialised. */
  DAQ_BENCH_REASON_NO_SAMPLE = 4,    /* Running, but no conversion of this channel yet. */
  DAQ_BENCH_REASON_STALE = 5,        /* Last conversion older than 65.5 s. */
  DAQ_BENCH_REASON_NOT_SELECTED = 6  /* CH9 (P6 differential) while the KG50 input is P8 (CH1): not scanned. */
} daq_bench_reason_t;
/* Acquisition parts (STATUS ready/tried, SAMPLE acq byte). */
#define DAQ_BENCH_PART_ADC 0x01U
#define DAQ_BENCH_PART_MCP 0x02U
/* kg50_input: 0 AMP2/P8 (CH1), 1 P6 differential (CH9), 0xFF unknown. */
uint8_t daq_bench_mcp_reason(uint8_t channel, uint8_t kg50_input, uint8_t ready, uint8_t tried,
                             uint8_t recovery_needed, uint8_t flags,
                             uint16_t age_ms);

typedef enum { DAQ_BENCH_UNIT_V = 0, DAQ_BENCH_UNIT_KG = 1, DAQ_BENCH_UNIT_PSI = 2 } daq_bench_unit_t;

typedef struct {
  uint8_t channel;
  uint8_t flags;
  uint8_t unit;         /* Of `calibrated`. */
  uint8_t reason;       /* daq_bench_reason_t */
  uint16_t age_ms;      /* Since the conversion; 65535 = older or never. */
  int32_t code;
  float pin_v;          /* ADC-pin volts. */
  float value;          /* As the SD raw record: KG inputs raw, others connector volts. */
  float calibrated;     /* As the SD raw record's calibrated value. */
} daq_bench_mcp_t;

typedef struct {
  uint32_t uptime_ms;
  uint32_t counter;     /* Increments with every SAMPLE the board builds. */
  float mcp_temp_c;
  float vdda_v;
  daq_bench_mcp_t mcp[DAQ_BENCH_MCP_CHANNELS];
  /* SAR_IN1..8 (V), ISENSE1/2 (V), ISENSE1/2 (A), VMON/IMON pin (V),
   * input voltage (V), input current (A), ADC1 aux (V). */
  float analog[DAQ_BENCH_ANALOG_VALUES];
  float dac_output_v[2];
  float dac_readback_v[2];
  /* Minor 1. */
  uint8_t acq_ready;        /* DAQ_BENCH_PART_* running */
  uint8_t kg50_input;       /* Minor 2: 0 P8/CH1, 1 P6/CH9 */
  uint8_t dac_active;       /* bit c: DAC channel c on */
  float dac_setpoint_v[2];  /* Commanded DC/offset, connector volts; NaN off */
} daq_bench_sample_t;

typedef struct {
  /* Output limit at the P10 connector, and the same window at the DAC pin
   * (connector / gain). Every bench level is in connector volts. */
  float dac_connector_min_v, dac_connector_max_v, dac_vref_nominal_v;
  float dac_gain; /* Connector volts per DAC-pin volt (DAQ_DAC_OUTPUT_GAIN). */
  float dac_pin_min_v, dac_pin_max_v;
  uint16_t dac_code_lo, dac_code_hi;
  uint16_t lease_min_ms, lease_max_ms, lease_default_ms;
  uint8_t dac_control; /* 1 when this build can drive the DAC from the bench. */
} daq_bench_limits_t;

/* Applied waveform of an active DAC channel (STATUS, minor 1). Levels are
 * connector volts; all zero while the channel is off. */
typedef struct {
  uint8_t waveform;     /* daq_dac_waveform_t */
  uint8_t flags;        /* DAQ_DAC_FLAG_* */
  uint8_t clamp_flags;  /* DAQ_DAC_CLAMP_*: timing values the board clamped */
  uint16_t steps, phase_q16, duty_q16, lease_ms;
  float amplitude_v, offset_v;
  float frequency_hz, frequency_stop_hz, actual_frequency_hz;
  uint32_t dwell_ms, sweep_ms;
} daq_bench_wave_t;

/* Acquisition health (STATUS, minor 1); see daq_acq_health.h. */
typedef struct {
  uint8_t ready, tried;          /* DAQ_BENCH_PART_* */
  uint8_t mcp_state;             /* frame engine state, 0 = stopped */
  uint8_t mcp_dma_busy, mcp_recovery_needed;
  uint32_t board_init_status, mcp_init_status, en12v_readback, mcp_last_status, sample_status;
  uint32_t init_attempts, init_failures, sample_ok, sample_fail, retry_in_ms;
  uint32_t mcp_sample_age_ms, analog_sample_age_ms; /* UINT32_MAX: never */
  uint32_t mcp_frames, mcp_scans_timed_out, mcp_status_faults, mcp_recoveries;
  uint32_t mcp_recovery_failures, mcp_dma_timeouts;
} daq_bench_acq_t;

typedef struct {
  uint32_t uptime_ms;
  uint8_t network_up;
  uint8_t has_flight_state;
  uint8_t flight_state;
  uint8_t bench_gate;   /* daq_dac_result_t a bench SET_DAC would meet now. */
  float vdda_v;
  uint16_t guard_lo, guard_hi;
  uint32_t guard_clamps;
  uint32_t frames_ok, frames_bad;
  struct {
    uint8_t active, owner, off_reason, bench_result;
    uint32_t bench_sequence;
    float setpoint_v;            /* Connector volts. */
    float output_v, readback_v;  /* Pin volts. */
    uint16_t code;
  } dac[2];
  daq_bench_acq_t acq;           /* Minor 1. */
  daq_bench_wave_t wave[2];      /* Minor 1. */
  /* Minor 2. */
  uint8_t kg50_input;            /* 0 AMP2/P8 (CH1), 1 P6 differential (CH9) */
  uint8_t kg50_source;           /* DAQ_KG50_SOURCE_* bits: flash, station, bench */
  uint16_t cpu_load_permille;    /* threads busy, last window; 0xFFFF none yet */
  uint16_t cpu_window_ms;
  uint16_t acq_cycle_ms, acq_cycle_max_ms; /* acquisition cycle, last / worst (period 2 ms) */
  uint32_t acq_overruns;         /* cycles that took longer than the period */
} daq_bench_status_t;

/* Version 2.0 lengths, then the minor-1 lengths this firmware sends. */
#define DAQ_BENCH_INFO_BASE_BYTES 44U
#define DAQ_BENCH_STATUS_BASE_BYTES (32U + 2U * 24U)
#define DAQ_BENCH_SAMPLE_BASE_BYTES (16U + 1U + DAQ_BENCH_MCP_CHANNELS * 22U + 1U + 4U * DAQ_BENCH_ANALOG_VALUES + 1U + 16U)
#define DAQ_BENCH_INFO_BYTES (DAQ_BENCH_INFO_BASE_BYTES + 44U)
#define DAQ_BENCH_STATUS_ACQ_BYTES 64U
#define DAQ_BENCH_STATUS_WAVE_BYTES 40U
#define DAQ_BENCH_STATUS_MINOR2_BYTES 16U
#define DAQ_BENCH_STATUS_BYTES (DAQ_BENCH_STATUS_BASE_BYTES + DAQ_BENCH_STATUS_ACQ_BYTES + \
                                2U * DAQ_BENCH_STATUS_WAVE_BYTES + DAQ_BENCH_STATUS_MINOR2_BYTES)
#define DAQ_BENCH_SAMPLE_BYTES (DAQ_BENCH_SAMPLE_BASE_BYTES + 12U)
#define DAQ_BENCH_SET_DAC_BYTES 12U
#define DAQ_BENCH_SET_WAVE_BYTES 40U
#define DAQ_BENCH_SET_KG50_BYTES 4U
#define DAQ_BENCH_KG50_RESULT_BYTES 4U
#define DAQ_BENCH_DAC_RESULT_BYTES 20U
#define DAQ_BENCH_STREAM_BYTES 2U
#define DAQ_BENCH_ERROR_BYTES 3U

uint32_t daq_bench_crc32(const uint8_t *bytes, size_t len);

/* Writes one frame; returns its length, or 0 if it does not fit. */
size_t daq_bench_frame(uint8_t type, uint8_t seq, const uint8_t *payload, uint16_t len,
                       uint8_t *out, size_t cap);

/* Byte-at-a-time decoder: resynchronises on the sync pair after any bad
 * length or CRC, so line noise or a foreign talker costs only its bytes. */
typedef struct {
  uint8_t buf[DAQ_BENCH_HEADER_BYTES + DAQ_BENCH_PAYLOAD_MAX + DAQ_BENCH_CRC_BYTES];
  uint16_t have;
  uint16_t consumed;
  uint32_t frames_ok;
  uint32_t frames_bad; /* CRC or length failures. */
} daq_bench_decoder_t;

typedef struct {
  uint8_t version;
  uint8_t type;
  uint8_t seq;
  uint16_t len;
  const uint8_t *payload; /* Points into the decoder; valid until the next push. */
} daq_bench_frame_t;

void daq_bench_decoder_init(daq_bench_decoder_t *d);
/* Returns true when `byte` completed a CRC-valid frame (any version). After
 * a resynchronisation the buffer can already hold a further whole frame:
 * call daq_bench_decoder_poll until it returns false. */
bool daq_bench_decoder_push(daq_bench_decoder_t *d, uint8_t byte, daq_bench_frame_t *frame);
bool daq_bench_decoder_poll(daq_bench_decoder_t *d, daq_bench_frame_t *frame);
/* Drops one buffered byte (counted as bad) and rescans: used to discard a
 * partial frame that stopped arriving. */
bool daq_bench_decoder_skip(daq_bench_decoder_t *d, daq_bench_frame_t *frame);

/* Payload encoders: each writes exactly its *_BYTES. */
void daq_bench_encode_info(const daq_bench_limits_t *limits, uint8_t *out);
void daq_bench_encode_status(const daq_bench_status_t *status, uint8_t *out);
void daq_bench_encode_sample(const daq_bench_sample_t *sample, uint8_t *out);
void daq_bench_encode_dac_result(uint8_t channel, uint8_t result, uint8_t enable, float requested_v,
                                 float applied_v, uint32_t request_id, uint16_t code, uint8_t *out);

typedef struct {
  uint8_t channel;
  uint8_t enable;
  uint16_t lease_ms;
  float volts;          /* P10 connector volts. */
  uint32_t request_id;
} daq_bench_set_dac_t;

/* 0 or a daq_bench_error_t. Rejects a non-finite level or bad channel as
 * BAD_VALUE; the range itself is the DAC's decision (and its reply). */
int daq_bench_decode_set_dac(const uint8_t *payload, uint16_t len, daq_bench_set_dac_t *out);
int daq_bench_decode_stream(const uint8_t *payload, uint16_t len, uint16_t *rate_hz);

/* SET_WAVE (minor 1): any built-in waveform the station can play, levels in
 * P10 connector volts, the same parameters as the station's DAC command. */
typedef struct {
  uint8_t channel, enable, waveform, flags;
  uint16_t lease_ms, steps, phase_q16, duty_q16;
  float amplitude_v;      /* Peak, connector volts. */
  float offset_v;         /* Connector volts (the DC level for DC). */
  float frequency_hz;     /* Periodic/chirp start; noise sample rate. */
  float frequency_stop_hz; /* Chirp. */
  uint32_t dwell_ms;      /* Staircase. */
  uint32_t sweep_ms;      /* Chirp. */
  uint32_t request_id;
} daq_bench_set_wave_t;
/* 0 or a daq_bench_error_t: bad channel/enable/flags, an arbitrary or
 * unknown waveform, or a non-finite value is BAD_VALUE; the range is the
 * DAC's decision (DAC_RESULT out of range). */
int daq_bench_decode_set_wave(const uint8_t *payload, uint16_t len, daq_bench_set_wave_t *out);
/* The pin-volt DAC command of a SET_WAVE (sequence = request id). */
void daq_bench_wave_command(const daq_bench_set_wave_t *wave, daq_dac_command_t *out);

/* Request handling, independent of the UART: the glue feeds received bytes
 * and, whenever its transmitter is idle, asks for the next frame to send.
 * The board never transmits before it has received a valid frame, and a
 * session ends (stream stopped, bench DAC outputs turned off) after
 * DAQ_BENCH_SESSION_TIMEOUT_MS without one. */
typedef struct {
  void (*limits)(void *user, daq_bench_limits_t *out);
  void (*status)(void *user, daq_bench_status_t *out);
  void (*sample)(void *user, daq_bench_sample_t *out);
  /* Queues an accepted (range-checked) bench DAC request. */
  void (*set_dac)(void *user, const daq_bench_set_dac_t *request);
  /* True once the DAC service has applied request_id on that channel. */
  bool (*dac_done)(void *user, uint8_t channel, uint32_t request_id, uint8_t *result,
                   float *applied_v, uint16_t *code);
  /* Session over: stop every bench DAC output. */
  void (*session_end)(void *user);
  void *user;
  /* Queues an accepted (range-checked) SET_WAVE; NULL: not supported. */
  void (*set_wave)(void *user, const daq_bench_set_wave_t *request);
  /* Applies a KG50 input selection now (minor 2; NULL: not supported).
   * Returns a daq_dac_result_t-style result (0 ok, 1/2 flight state, 8
   * network up); *durable: flash holds the selection. */
  uint8_t (*set_kg50)(void *user, uint8_t input, uint8_t *durable);
} daq_bench_ops_t;

#define DAQ_BENCH_REQUEST_QUEUE 4U
#define DAQ_BENCH_REQUEST_PAYLOAD_MAX DAQ_BENCH_SET_WAVE_BYTES

typedef struct {
  daq_bench_decoder_t decoder;
  daq_bench_ops_t ops;
  struct {
    uint8_t version, type, seq;
    uint16_t len;
    uint8_t payload[DAQ_BENCH_REQUEST_PAYLOAD_MAX];
  } queue[DAQ_BENCH_REQUEST_QUEUE];
  uint8_t queue_head, queue_count;
  uint8_t active;
  uint8_t dac_used;       /* A bench SET_DAC was queued this session. */
  uint32_t last_rx_ms;
  uint32_t last_byte_ms;
  uint16_t stream_hz;
  uint8_t stream_seq;
  uint32_t next_stream_ms;
  uint8_t dac_pending;
  uint8_t dac_seq;
  uint32_t dac_started_ms;
  daq_bench_set_dac_t dac_request;
  uint32_t sample_counter;
  uint32_t requests_dropped;
  uint32_t samples_sent;
} daq_bench_server_t;

void daq_bench_server_init(daq_bench_server_t *srv, const daq_bench_ops_t *ops);
void daq_bench_server_rx(daq_bench_server_t *srv, const uint8_t *bytes, size_t n, uint32_t now_ms);
/* The next frame to transmit (0 when there is none). Call only when the
 * transmitter can take a frame; at most one frame per call. */
size_t daq_bench_server_poll(daq_bench_server_t *srv, uint32_t now_ms, uint8_t *out, size_t cap);
bool daq_bench_server_active(const daq_bench_server_t *srv);

#ifdef __cplusplus
}
#endif

#endif /* DAQ_BENCH_PROTO_H */
