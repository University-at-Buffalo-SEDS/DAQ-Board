#include "daq_bench_proto.h"

#include "daq_dac_control.h"
#include "daq_dac_wave.h"

#include <math.h>
#include <string.h>

static void wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8U); }
static void wr32(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8U); p[2] = (uint8_t)(v >> 16U); p[3] = (uint8_t)(v >> 24U);
}
static void wrf(uint8_t *p, float f) { uint32_t w; memcpy(&w, &f, 4U); wr32(p, w); }
static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8U)); }
static uint32_t rd32(const uint8_t *p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8U) | ((uint32_t)p[2] << 16U) | ((uint32_t)p[3] << 24U);
}
static float rdf(const uint8_t *p) { const uint32_t w = rd32(p); float f; memcpy(&f, &w, 4U); return f; }

uint32_t daq_bench_crc32(const uint8_t *bytes, size_t len)
{
  /* The DAC table CRC: CRC-32/IEEE, the same as Python's zlib.crc32. */
  return daq_dac_crc32_update(0U, bytes, len);
}

size_t daq_bench_frame(uint8_t type, uint8_t seq, const uint8_t *payload, uint16_t len,
                       uint8_t *out, size_t cap)
{
  const size_t total = DAQ_BENCH_HEADER_BYTES + (size_t)len + DAQ_BENCH_CRC_BYTES;
  if (!out || len > DAQ_BENCH_PAYLOAD_MAX || total > cap || (len && !payload)) return 0U;
  out[0] = DAQ_BENCH_SYNC0;
  out[1] = DAQ_BENCH_SYNC1;
  out[2] = DAQ_BENCH_VERSION;
  out[3] = type;
  out[4] = seq;
  wr16(out + 5, len);
  if (len) memcpy(out + DAQ_BENCH_HEADER_BYTES, payload, len);
  wr32(out + DAQ_BENCH_HEADER_BYTES + len, daq_bench_crc32(out + 2, 5U + (size_t)len));
  return total;
}

void daq_bench_decoder_init(daq_bench_decoder_t *d)
{
  memset(d, 0, sizeof(*d));
}

static void drop_front(daq_bench_decoder_t *d, uint16_t n)
{
  if (n >= d->have) { d->have = 0U; return; }
  memmove(d->buf, d->buf + n, (size_t)(d->have - n));
  d->have = (uint16_t)(d->have - n);
}

/* Iterative: after a bad length or CRC it drops one byte and looks for the
 * next sync pair in what it already holds, so a sync pair inside a bad
 * frame is still found and no input is examined twice per byte dropped. */
static bool scan(daq_bench_decoder_t *d, daq_bench_frame_t *frame)
{
  if (d->consumed) { drop_front(d, d->consumed); d->consumed = 0U; }
  for (;;) {
    uint16_t k = 0U;
    while (k < d->have && !(d->buf[k] == DAQ_BENCH_SYNC0 &&
                            (k + 1U == d->have || d->buf[k + 1U] == DAQ_BENCH_SYNC1)))
      ++k;
    drop_front(d, k);
    if (d->have < DAQ_BENCH_HEADER_BYTES) return false;
    const uint16_t len = rd16(d->buf + 5);
    if (len > DAQ_BENCH_PAYLOAD_MAX) { ++d->frames_bad; drop_front(d, 1U); continue; }
    const uint16_t need = (uint16_t)(DAQ_BENCH_HEADER_BYTES + len + DAQ_BENCH_CRC_BYTES);
    if (d->have < need) return false;
    if (rd32(d->buf + DAQ_BENCH_HEADER_BYTES + len) != daq_bench_crc32(d->buf + 2, 5U + (size_t)len)) {
      ++d->frames_bad;
      drop_front(d, 1U);
      continue;
    }
    ++d->frames_ok;
    if (frame) {
      frame->version = d->buf[2];
      frame->type = d->buf[3];
      frame->seq = d->buf[4];
      frame->len = len;
      frame->payload = d->buf + DAQ_BENCH_HEADER_BYTES;
    }
    d->consumed = need; /* Dropped at the next call: the payload stays valid. */
    return true;
  }
}

bool daq_bench_decoder_push(daq_bench_decoder_t *d, uint8_t byte, daq_bench_frame_t *frame)
{
  if (d->consumed) { drop_front(d, d->consumed); d->consumed = 0U; }
  if (d->have >= sizeof(d->buf)) drop_front(d, 1U); /* Cannot happen: scan bounds it. */
  d->buf[d->have++] = byte;
  return scan(d, frame);
}

bool daq_bench_decoder_poll(daq_bench_decoder_t *d, daq_bench_frame_t *frame)
{
  return scan(d, frame);
}

bool daq_bench_decoder_skip(daq_bench_decoder_t *d, daq_bench_frame_t *frame)
{
  if (d->consumed) { drop_front(d, d->consumed); d->consumed = 0U; }
  if (d->have == 0U) return false;
  ++d->frames_bad;
  drop_front(d, 1U);
  return scan(d, frame);
}

void daq_bench_encode_info(const daq_bench_limits_t *l, uint8_t *out)
{
  memset(out, 0, DAQ_BENCH_INFO_BYTES);
  out[0] = DAQ_BENCH_VERSION;
  out[1] = 1U; /* Board kind: DAQ. */
  out[2] = 2U; /* DAC channels. */
  out[3] = DAQ_BENCH_MCP_CHANNELS;
  wrf(out + 4, l->dac_connector_min_v);
  wrf(out + 8, l->dac_connector_max_v);
  wrf(out + 12, l->dac_vref_nominal_v);
  wr16(out + 16, l->dac_code_lo);
  wr16(out + 18, l->dac_code_hi);
  wr16(out + 20, l->lease_min_ms);
  wr16(out + 22, l->lease_max_ms);
  wr16(out + 24, l->lease_default_ms);
  wr16(out + 26, DAQ_BENCH_STREAM_MAX_HZ);
  out[28] = l->dac_control ? 1U : 0U;
  out[29] = DAQ_BENCH_ANALOG_VALUES;
  wr16(out + 30, DAQ_BENCH_PAYLOAD_MAX);
  wrf(out + 32, l->dac_gain);
  wrf(out + 36, l->dac_pin_min_v);
  wrf(out + 40, l->dac_pin_max_v);
}

void daq_bench_encode_status(const daq_bench_status_t *s, uint8_t *out)
{
  memset(out, 0, DAQ_BENCH_STATUS_BYTES);
  wr32(out, s->uptime_ms);
  out[4] = s->network_up;
  out[5] = s->has_flight_state;
  out[6] = s->flight_state;
  out[7] = s->bench_gate;
  wrf(out + 8, s->vdda_v);
  wr16(out + 12, s->guard_lo);
  wr16(out + 14, s->guard_hi);
  wr32(out + 16, s->guard_clamps);
  wr32(out + 20, s->frames_ok);
  wr32(out + 24, s->frames_bad);
  for (unsigned c = 0U; c < 2U; ++c) {
    uint8_t *p = out + 32U + 24U * c;
    p[0] = s->dac[c].active;
    p[1] = s->dac[c].owner;
    p[2] = s->dac[c].off_reason;
    p[3] = s->dac[c].bench_result;
    wr32(p + 4, s->dac[c].bench_sequence);
    wrf(p + 8, s->dac[c].setpoint_v);
    wrf(p + 12, s->dac[c].output_v);
    wrf(p + 16, s->dac[c].readback_v);
    wr16(p + 20, s->dac[c].code);
  }
}

void daq_bench_encode_sample(const daq_bench_sample_t *s, uint8_t *out)
{
  memset(out, 0, DAQ_BENCH_SAMPLE_BYTES);
  wr32(out, s->uptime_ms);
  wr32(out + 4, s->counter);
  wrf(out + 8, s->mcp_temp_c);
  wrf(out + 12, s->vdda_v);
  uint8_t *p = out + 16;
  *p++ = DAQ_BENCH_MCP_CHANNELS;
  for (unsigned i = 0U; i < DAQ_BENCH_MCP_CHANNELS; ++i, p += 22) {
    const daq_bench_mcp_t *m = &s->mcp[i];
    p[0] = m->channel;
    p[1] = m->flags;
    p[2] = m->unit;
    wr16(p + 4, m->age_ms);
    wr32(p + 6, (uint32_t)m->code);
    wrf(p + 10, m->pin_v);
    wrf(p + 14, m->value);
    wrf(p + 18, m->calibrated);
  }
  *p++ = DAQ_BENCH_ANALOG_VALUES;
  for (unsigned i = 0U; i < DAQ_BENCH_ANALOG_VALUES; ++i, p += 4) wrf(p, s->analog[i]);
  *p++ = 2U;
  for (unsigned c = 0U; c < 2U; ++c, p += 8) {
    wrf(p, s->dac_output_v[c]);
    wrf(p + 4, s->dac_readback_v[c]);
  }
}

void daq_bench_encode_dac_result(uint8_t channel, uint8_t result, uint8_t enable, float requested_v,
                                 float applied_v, uint32_t request_id, uint16_t code, uint8_t *out)
{
  memset(out, 0, DAQ_BENCH_DAC_RESULT_BYTES);
  out[0] = channel;
  out[1] = result;
  out[2] = enable;
  wrf(out + 4, requested_v);
  wrf(out + 8, applied_v);
  wr32(out + 12, request_id);
  wr16(out + 16, code);
}

int daq_bench_decode_set_dac(const uint8_t *p, uint16_t len, daq_bench_set_dac_t *out)
{
  if (!p || !out || len != DAQ_BENCH_SET_DAC_BYTES) return DAQ_BENCH_ERR_BAD_LENGTH;
  out->channel = p[0];
  out->enable = p[1];
  out->lease_ms = rd16(p + 2);
  out->volts = rdf(p + 4);
  out->request_id = rd32(p + 8);
  if (out->channel >= 2U || out->enable > 1U || (out->enable && !isfinite(out->volts)))
    return DAQ_BENCH_ERR_BAD_VALUE;
  return 0;
}

int daq_bench_decode_stream(const uint8_t *p, uint16_t len, uint16_t *rate_hz)
{
  if (!p || !rate_hz || len != DAQ_BENCH_STREAM_BYTES) return DAQ_BENCH_ERR_BAD_LENGTH;
  *rate_hz = rd16(p);
  return *rate_hz > DAQ_BENCH_STREAM_MAX_HZ ? DAQ_BENCH_ERR_BAD_VALUE : 0;
}

void daq_bench_server_init(daq_bench_server_t *srv, const daq_bench_ops_t *ops)
{
  memset(srv, 0, sizeof(*srv));
  daq_bench_decoder_init(&srv->decoder);
  if (ops) srv->ops = *ops;
}

bool daq_bench_server_active(const daq_bench_server_t *srv) { return srv && srv->active; }

static void enqueue(daq_bench_server_t *srv, const daq_bench_frame_t *f)
{
  if (srv->queue_count >= DAQ_BENCH_REQUEST_QUEUE) { ++srv->requests_dropped; return; }
  const unsigned at = (srv->queue_head + srv->queue_count) % DAQ_BENCH_REQUEST_QUEUE;
  srv->queue[at].version = f->version;
  srv->queue[at].type = f->type;
  srv->queue[at].seq = f->seq;
  /* Every request payload is small; a longer one is answered BAD_LENGTH. */
  srv->queue[at].len = f->len;
  memcpy(srv->queue[at].payload, f->payload,
         f->len < DAQ_BENCH_REQUEST_PAYLOAD_MAX ? f->len : DAQ_BENCH_REQUEST_PAYLOAD_MAX);
  ++srv->queue_count;
}

static void accept_frames(daq_bench_server_t *srv, bool got, daq_bench_frame_t *f, uint32_t now_ms)
{
  while (got) {
    /* Our own reply types echoed back (a loopback cable) are not requests. */
    if ((f->type & DAQ_BENCH_REPLY) == 0U) {
      srv->active = 1U;
      srv->last_rx_ms = now_ms;
      enqueue(srv, f);
    }
    got = daq_bench_decoder_poll(&srv->decoder, f);
  }
}

void daq_bench_server_rx(daq_bench_server_t *srv, const uint8_t *bytes, size_t n, uint32_t now_ms)
{
  daq_bench_frame_t f;
  if (n) srv->last_byte_ms = now_ms;
  for (size_t i = 0U; i < n; ++i)
    accept_frames(srv, daq_bench_decoder_push(&srv->decoder, bytes[i], &f), &f, now_ms);
}

/* A partial frame that stops growing is noise (or a header whose garbage
 * length would otherwise swallow the next real request): after a quiet gap,
 * discard it byte by byte, keeping any whole frame found behind it. */
static void flush_stale(daq_bench_server_t *srv, uint32_t now_ms)
{
  if (srv->decoder.have == 0U || (uint32_t)(now_ms - srv->last_byte_ms) < DAQ_BENCH_STALE_MS) return;
  daq_bench_frame_t f;
  while (srv->decoder.have != 0U && srv->decoder.consumed == 0U)
    accept_frames(srv, daq_bench_decoder_skip(&srv->decoder, &f), &f, srv->last_byte_ms);
}

static size_t error_frame(uint8_t code, uint8_t type, uint8_t seq, uint8_t *out, size_t cap)
{
  const uint8_t p[DAQ_BENCH_ERROR_BYTES] = {code, type, DAQ_BENCH_VERSION};
  return daq_bench_frame(DAQ_BENCH_ERROR, seq, p, sizeof(p), out, cap);
}

static size_t dac_result_frame(daq_bench_server_t *srv, const daq_bench_set_dac_t *r, uint8_t seq,
                               uint8_t result, float applied, uint16_t code, uint8_t *out, size_t cap)
{
  (void)srv;
  uint8_t p[DAQ_BENCH_DAC_RESULT_BYTES];
  daq_bench_encode_dac_result(r->channel, result, r->enable, r->volts, applied, r->request_id, code, p);
  return daq_bench_frame(DAQ_BENCH_DAC_RESULT, seq, p, sizeof(p), out, cap);
}

static size_t handle(daq_bench_server_t *srv, uint8_t version, uint8_t type, uint8_t seq,
                     const uint8_t *payload, uint16_t len, uint32_t now_ms, uint8_t *out, size_t cap)
{
  if (version != DAQ_BENCH_VERSION) return error_frame(DAQ_BENCH_ERR_VERSION, type, seq, out, cap);
  if (len > DAQ_BENCH_REQUEST_PAYLOAD_MAX) return error_frame(DAQ_BENCH_ERR_BAD_LENGTH, type, seq, out, cap);
  static uint8_t body[DAQ_BENCH_PAYLOAD_MAX];
  switch (type) {
    case DAQ_BENCH_HELLO: {
      daq_bench_limits_t limits = {0};
      if (srv->ops.limits) srv->ops.limits(srv->ops.user, &limits);
      daq_bench_encode_info(&limits, body);
      return daq_bench_frame(DAQ_BENCH_INFO, seq, body, DAQ_BENCH_INFO_BYTES, out, cap);
    }
    case DAQ_BENCH_GET_STATUS: {
      daq_bench_status_t status = {0};
      if (srv->ops.status) srv->ops.status(srv->ops.user, &status);
      status.frames_ok = srv->decoder.frames_ok;
      status.frames_bad = srv->decoder.frames_bad;
      daq_bench_encode_status(&status, body);
      return daq_bench_frame(DAQ_BENCH_STATUS, seq, body, DAQ_BENCH_STATUS_BYTES, out, cap);
    }
    case DAQ_BENCH_READ: {
      daq_bench_sample_t sample;
      memset(&sample, 0, sizeof(sample));
      if (srv->ops.sample) srv->ops.sample(srv->ops.user, &sample);
      sample.counter = ++srv->sample_counter;
      daq_bench_encode_sample(&sample, body);
      return daq_bench_frame(DAQ_BENCH_SAMPLE, seq, body, DAQ_BENCH_SAMPLE_BYTES, out, cap);
    }
    case DAQ_BENCH_STREAM: {
      uint16_t rate = 0U;
      const int err = daq_bench_decode_stream(payload, len, &rate);
      if (err) return error_frame((uint8_t)err, type, seq, out, cap);
      srv->stream_hz = rate;
      srv->stream_seq = seq;
      srv->next_stream_ms = now_ms;
      uint8_t ack[DAQ_BENCH_STREAM_BYTES] = {(uint8_t)rate, (uint8_t)(rate >> 8U)};
      return daq_bench_frame(DAQ_BENCH_STREAM_ACK, seq, ack, sizeof(ack), out, cap);
    }
    case DAQ_BENCH_SET_DAC: {
      daq_bench_set_dac_t r;
      const int err = daq_bench_decode_set_dac(payload, len, &r);
      if (err) return error_frame((uint8_t)err, type, seq, out, cap);
      if (srv->dac_pending) return error_frame(DAQ_BENCH_ERR_BUSY, type, seq, out, cap);
      daq_bench_limits_t limits = {0};
      if (srv->ops.limits) srv->ops.limits(srv->ops.user, &limits);
      if (!limits.dac_control || !srv->ops.set_dac || !srv->ops.dac_done)
        return dac_result_frame(srv, &r, seq, DAQ_BENCH_DAC_UNAVAILABLE, NAN, 0U, out, cap);
      if (r.enable) {
        /* Refused here, before anything is queued: the output is unchanged.
         * r.volts is connector volts; the check takes the pin command. */
        const daq_dac_command_t probe = {.channel = r.channel, .enable = 1U,
                                         .waveform = DAQ_DAC_WAVE_DC,
                                         .offset_v = daq_dac_connector_to_pin(r.volts)};
        const daq_dac_result_t range = daq_dac_check_range(&probe);
        if (range != DAQ_DAC_RESULT_OK)
          return dac_result_frame(srv, &r, seq, (uint8_t)range, NAN, 0U, out, cap);
      }
      srv->ops.set_dac(srv->ops.user, &r);
      srv->dac_used = 1U;
      srv->dac_pending = 1U;
      srv->dac_seq = seq;
      srv->dac_request = r;
      srv->dac_started_ms = now_ms;
      return 0U; /* DAC_RESULT follows once the service has applied it. */
    }
    default:
      return error_frame(DAQ_BENCH_ERR_UNKNOWN_TYPE, type, seq, out, cap);
  }
}

size_t daq_bench_server_poll(daq_bench_server_t *srv, uint32_t now_ms, uint8_t *out, size_t cap)
{
  flush_stale(srv, now_ms);
  if (!srv->active) return 0U;
  if ((uint32_t)(now_ms - srv->last_rx_ms) >= DAQ_BENCH_SESSION_TIMEOUT_MS) {
    /* The host went away: go quiet and leave nothing driven. */
    srv->active = 0U;
    srv->stream_hz = 0U;
    srv->queue_count = 0U;
    srv->dac_pending = 0U;
    if (srv->dac_used && srv->ops.session_end) srv->ops.session_end(srv->ops.user);
    srv->dac_used = 0U;
    return 0U;
  }
  if (srv->dac_pending) {
    uint8_t result = 0U;
    float applied = NAN;
    uint16_t code = 0U;
    const daq_bench_set_dac_t *r = &srv->dac_request;
    if (srv->ops.dac_done(srv->ops.user, r->channel, r->request_id, &result, &applied, &code)) {
      srv->dac_pending = 0U;
      return dac_result_frame(srv, r, srv->dac_seq, result, applied, code, out, cap);
    }
    if ((uint32_t)(now_ms - srv->dac_started_ms) >= DAQ_BENCH_DAC_REPLY_TIMEOUT_MS) {
      srv->dac_pending = 0U;
      return dac_result_frame(srv, r, srv->dac_seq, DAQ_BENCH_DAC_TIMEOUT, NAN, 0U, out, cap);
    }
  }
  while (srv->queue_count) {
    const unsigned at = srv->queue_head;
    srv->queue_head = (uint8_t)((srv->queue_head + 1U) % DAQ_BENCH_REQUEST_QUEUE);
    --srv->queue_count;
    const size_t n = handle(srv, srv->queue[at].version, srv->queue[at].type, srv->queue[at].seq,
                            srv->queue[at].payload, srv->queue[at].len, now_ms, out, cap);
    if (n) return n;
  }
  if (srv->stream_hz && (int32_t)(now_ms - srv->next_stream_ms) >= 0) {
    const uint32_t period = 1000U / srv->stream_hz;
    srv->next_stream_ms += period;
    /* Never build a backlog: a late sample restarts the cadence. */
    if ((int32_t)(now_ms - srv->next_stream_ms) >= 0) srv->next_stream_ms = now_ms + period;
    ++srv->samples_sent;
    return handle(srv, DAQ_BENCH_VERSION, DAQ_BENCH_READ, srv->stream_seq, NULL, 0U, now_ms, out, cap);
  }
  return 0U;
}
