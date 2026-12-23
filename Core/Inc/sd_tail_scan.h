#ifndef SD_TAIL_SCAN_H
#define SD_TAIL_SCAN_H
/* Tail recovery of a DAQ log after a power loss (docs/sd-write-path.md,
 * "Power loss").
 *
 * The writer reserves clusters ahead of the data (fx_file_allocate) and makes
 * the FAT chain durable before any data goes into them, so the rows written
 * after the last sync are on the card inside the file's own chain; only the
 * directory entry's size is old. At the next mount the writer reads the chain
 * past that size and keeps the rows that continue the file. Those clusters
 * may also hold older bytes (a released reserve, a reused cluster), so a row
 * is kept only while it parses and continues what came before it:
 *
 * - it is a whole 13-column row ending in CRLF, printable ASCII, with
 *   uptime_ticks / (uptime_frequency_hz / 1000) == monotonic_ms, and
 *   timestamp_ms == monotonic_ms for local rows or a plausible UTC for
 *   network rows;
 * - DAQ rows: monotonic_ms within SD_TAIL_MONO_WINDOW_MS of the newest DAQ
 *   row, and timestamp_ms - monotonic_ms (the network offset) within
 *   SD_TAIL_OFFSET_TOL_MS of the newest network row;
 * - raw ADC rows: record_sequence is the previous raw row's + 1 .. +
 *   SD_TAIL_RAW_GAP_MAX (a gap is shed or lost records, never a reorder)
 *   and monotonic_ms does not go back by more than SD_TAIL_RAW_BACK_MS;
 * - VB pressure rows (VB clock) and # calibration lines are kept only when a
 *   DAQ row after them passes too.
 *
 * The scan stops at the first line that does not pass; the recovered size is
 * the end of the last DAQ row that passed, never less than the recorded size.
 * Pure C, no FileX: the host tests run it unchanged. */
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define SD_TAIL_LINE_MAX 1024U
#define SD_TAIL_MONO_WINDOW_MS 10000U
#define SD_TAIL_OFFSET_TOL_MS 2000
#define SD_TAIL_RAW_GAP_MAX 65536U
#define SD_TAIL_RAW_BACK_MS 250U
#define SD_TAIL_SEQ_WINDOW 65536U
#define SD_TAIL_NAME_WINDOW_MS 30000U
#define SD_TAIL_VB_WINDOW_MS 30000
#define SD_TAIL_MIN_UTC_MS UINT64_C(1577836800000) /* 2020-01-01 */

enum { SD_TAIL_REJECT = 0, SD_TAIL_ANCHOR = 1, SD_TAIL_PENDING = 2 };
enum { SD_TAIL_KIND_RAW = 1, SD_TAIL_KIND_DAQ, SD_TAIL_KIND_VB, SD_TAIL_KIND_COMMENT };

typedef struct {
  uint64_t mono, raw_mono, scalar_seq, vb_mono, net_ref;
  int64_t offset, vb_offset;
  uint32_t raw_seq;
  uint8_t have_mono, have_offset, have_net_ref, have_raw, have_scalar, have_vb, have_vb_offset;
} sd_tail_state_t;

typedef struct {
  uint64_t ts, mono, seq;
  uint8_t network, kind;
} sd_tail_row_t;

static inline int sd_tail_u64(const char *s, size_t n, uint64_t *out)
{
  uint64_t value = 0U;
  if (n == 0U || n > 20U) return 0;
  for (size_t i = 0U; i < n; ++i) {
    if (s[i] < '0' || s[i] > '9') return 0;
    const uint64_t digit = (uint64_t)(s[i] - '0');
    if (value > (UINT64_MAX - digit) / 10U) return 0;
    value = value * 10U + digit;
  }
  *out = value;
  return 1;
}

static inline int sd_tail_is(const char *s, size_t n, const char *text)
{
  return strlen(text) == n && memcmp(s, text, n) == 0;
}

/* Raw ADC sensors share one acquisition record_sequence (sd-record-format.md). */
static inline int sd_tail_raw_sensor(const char *s, size_t n)
{
  static const char *const names[] = {
    "kg1000_v", "kg50_v", "kg50_p6_v", "kg1000_p5_v", "chamber_pressure_v", "excitation_v",
    "mcp3564r_ch2_v", "mcp3564r_ch3_v", "mcp3564r_ch4_v", "mcp3564r_ch5_v", "mcp3564r_ch6_v",
    "mcp3564r_ch7_v", "input_voltage_v", "input_current_a", "vdda_v", "invalid_adc_channel"};
  for (size_t i = 0U; i < sizeof(names) / sizeof(names[0]); ++i)
    if (sd_tail_is(s, n, names[i])) return 1;
  return 0;
}

/* One line including its CRLF. Returns 1 and fills row for a well-formed data
 * row or # calibration line, else 0. */
static inline int sd_tail_parse(const char *s, size_t n, sd_tail_row_t *row)
{
  if (n < 3U || n > SD_TAIL_LINE_MAX || s[n - 2U] != '\r' || s[n - 1U] != '\n') return 0;
  n -= 2U;
  for (size_t i = 0U; i < n; ++i)
    if ((unsigned char)s[i] < 0x20U || (unsigned char)s[i] > 0x7EU) return 0;
  memset(row, 0, sizeof(*row));
  if (s[0] == '#') {
    row->kind = SD_TAIL_KIND_COMMENT;
    return n > sizeof("# calibration,") - 1U && memcmp(s, "# calibration,", sizeof("# calibration,") - 1U) == 0;
  }
  const char *field[13];
  size_t length[13], count = 0U, at = 0U;
  while (count < 13U) {
    const size_t start = at;
    if (at < n && s[at] == '"') {
      ++at;
      for (;;) {
        if (at >= n) return 0;
        if (s[at] == '"') {
          if (at + 1U < n && s[at + 1U] == '"') { at += 2U; continue; }
          ++at;
          break;
        }
        ++at;
      }
      if (at < n && s[at] != ',') return 0;
    } else {
      while (at < n && s[at] != ',') {
        if (s[at] == '"') return 0;
        ++at;
      }
    }
    field[count] = s + start; length[count] = at - start; ++count;
    if (at == n) break;
    ++at; /* comma */
  }
  uint64_t ticks, frequency;
  if (count != 13U || at != n) return 0;
  if (!sd_tail_u64(field[0], length[0], &row->ts) || !sd_tail_u64(field[1], length[1], &row->mono) ||
      !sd_tail_u64(field[10], length[10], &ticks) || !sd_tail_u64(field[11], length[11], &frequency) ||
      !sd_tail_u64(field[12], length[12], &row->seq))
    return 0;
  if (length[2] == 0U || length[2] > 40U) return 0;
  for (size_t i = 0U; i < length[2]; ++i) {
    const char c = field[2][i];
    if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_')) return 0;
  }
  if (sd_tail_is(field[7], length[7], "network")) row->network = 1U;
  else if (!sd_tail_is(field[7], length[7], "local")) return 0;
  if (frequency != 1000U && frequency != 1000000U) return 0;
  if (ticks / (frequency / 1000U) != row->mono) return 0;
  if (row->network ? row->ts < SD_TAIL_MIN_UTC_MS : row->ts != row->mono) return 0;
  row->kind = sd_tail_raw_sensor(field[2], length[2]) ? SD_TAIL_KIND_RAW
      : sd_tail_is(field[2], length[2], "valve_pressure_psi") ? SD_TAIL_KIND_VB : SD_TAIL_KIND_DAQ;
  if (row->kind == SD_TAIL_KIND_RAW && row->seq > UINT32_MAX) return 0;
  return 1;
}

static inline uint64_t sd_tail_distance(uint64_t a, uint64_t b) { return a > b ? a - b : b - a; }

static inline void sd_tail_note(sd_tail_state_t *st, const sd_tail_row_t *row)
{
  if (row->kind == SD_TAIL_KIND_VB) {
    st->vb_mono = row->mono; st->have_vb = 1U;
    if (row->network) { st->vb_offset = (int64_t)(row->ts - row->mono); st->have_vb_offset = 1U; }
    return;
  }
  if (row->kind == SD_TAIL_KIND_COMMENT) return;
  if (!st->have_mono || row->mono > st->mono) st->mono = row->mono;
  st->have_mono = 1U;
  if (row->network) { st->offset = (int64_t)(row->ts - row->mono); st->have_offset = 1U; }
  if (row->kind == SD_TAIL_KIND_RAW) {
    st->raw_seq = (uint32_t)row->seq; st->raw_mono = row->mono; st->have_raw = 1U;
  } else if (!st->have_scalar || row->seq > st->scalar_seq) {
    st->scalar_seq = row->seq; st->have_scalar = 1U;
  }
}

/* Does an untrusted row continue the state? */
static inline int sd_tail_continues(const sd_tail_state_t *st, const sd_tail_row_t *row)
{
  if (row->kind == SD_TAIL_KIND_COMMENT) return SD_TAIL_PENDING;
  if (row->kind == SD_TAIL_KIND_VB) {
    if (st->have_vb && sd_tail_distance(row->mono, st->vb_mono) > SD_TAIL_MONO_WINDOW_MS) return SD_TAIL_REJECT;
    if (row->network && st->have_vb_offset &&
        sd_tail_distance(row->ts - row->mono, (uint64_t)st->vb_offset) > (uint64_t)SD_TAIL_OFFSET_TOL_MS)
      return SD_TAIL_REJECT;
    if (row->network && st->have_offset && st->have_mono &&
        sd_tail_distance(row->ts, st->mono + (uint64_t)st->offset) > (uint64_t)SD_TAIL_VB_WINDOW_MS)
      return SD_TAIL_REJECT;
    return SD_TAIL_PENDING;
  }
  /* A DAQ row needs a reference: earlier rows of the file, or its name. */
  if (!st->have_mono && !st->have_offset && !st->have_net_ref) return SD_TAIL_REJECT;
  if (st->have_mono && sd_tail_distance(row->mono, st->mono) > SD_TAIL_MONO_WINDOW_MS) return SD_TAIL_REJECT;
  if (row->network) {
    if (st->have_offset) {
      if (sd_tail_distance(row->ts - row->mono, (uint64_t)st->offset) > (uint64_t)SD_TAIL_OFFSET_TOL_MS)
        return SD_TAIL_REJECT;
    } else if (st->have_net_ref && sd_tail_distance(row->ts, st->net_ref) > SD_TAIL_NAME_WINDOW_MS) {
      return SD_TAIL_REJECT;
    }
  } else if (!st->have_mono) {
    return SD_TAIL_REJECT; /* local row, only a UTC reference */
  }
  if (row->kind == SD_TAIL_KIND_RAW) {
    if (st->have_raw) {
      const uint32_t step = (uint32_t)row->seq - st->raw_seq;
      if (step == 0U || step > SD_TAIL_RAW_GAP_MAX) return SD_TAIL_REJECT;
      if (row->mono + SD_TAIL_RAW_BACK_MS < st->raw_mono) return SD_TAIL_REJECT;
    }
  } else if (st->have_scalar && sd_tail_distance(row->seq, st->scalar_seq) > SD_TAIL_SEQ_WINDOW) {
    return SD_TAIL_REJECT;
  }
  return SD_TAIL_ANCHOR;
}

typedef struct {
  sd_tail_state_t st;
  uint64_t pos;    /* file offset of the next byte given to sd_tail_scan_feed */
  uint64_t size;   /* recorded size: lines that end at or before it are trusted */
  uint64_t commit; /* recovered size, never below size */
  uint64_t name_stamp;
  uint8_t skip, done, have_name, rows;
} sd_tail_scan_t;

/* start: file offset of the first byte fed (a sector before size, or size
 * itself); a line cut by start is skipped. name: the file's basename, whose
 * stamp (UTC ms, or uptime ms in /NO_UTC) is the reference when no row
 * before size gives one. */
static inline void sd_tail_scan_begin(sd_tail_scan_t *sc, uint64_t start, uint64_t size, const char *name)
{
  memset(sc, 0, sizeof(*sc));
  sc->pos = start; sc->size = size; sc->commit = size; sc->skip = start != 0U && start < size;
  if (name == NULL) return;
  if (strncmp(name, "DAQ_LAUNCH_", 11U) == 0) name += 11;
  else if (strncmp(name, "DAQ_", 4U) == 0) name += 4;
  else return;
  size_t digits = 0U;
  while (name[digits] >= '0' && name[digits] <= '9') ++digits;
  if (name[digits] == '_' && sd_tail_u64(name, digits, &sc->name_stamp)) sc->have_name = 1U;
}

/* Feed bytes that follow the previous call. Returns how many were consumed
 * (whole lines); keep the rest in front of the next call. done is set at the
 * first line that does not continue the file. */
static inline size_t sd_tail_scan_feed(sd_tail_scan_t *sc, const char *buf, size_t len)
{
  size_t at = 0U;
  while (!sc->done) {
    const char *newline = (const char *)memchr(buf + at, '\n', len - at);
    if (newline == NULL) {
      if (len - at >= SD_TAIL_LINE_MAX) sc->done = 1U;
      break;
    }
    const size_t n = (size_t)(newline - (buf + at)) + 1U;
    const uint64_t end = sc->pos + n;
    sd_tail_row_t row;
    if (sc->skip) {
      sc->skip = 0U;
      if (end > sc->size) { sc->done = 1U; break; }
    } else if (end <= sc->size) {
      if (sd_tail_parse(buf + at, n, &row)) sd_tail_note(&sc->st, &row);
    } else {
      if (!sc->rows && sc->have_name && !sc->st.have_mono && !sc->st.have_offset) {
        if (sc->name_stamp >= SD_TAIL_MIN_UTC_MS) { sc->st.net_ref = sc->name_stamp; sc->st.have_net_ref = 1U; }
        else { sc->st.mono = sc->name_stamp; sc->st.have_mono = 1U; }
      }
      sc->rows = 1U;
      const int verdict = sd_tail_parse(buf + at, n, &row) ? sd_tail_continues(&sc->st, &row) : SD_TAIL_REJECT;
      if (verdict == SD_TAIL_REJECT) { sc->done = 1U; break; }
      sd_tail_note(&sc->st, &row);
      if (verdict == SD_TAIL_ANCHOR) sc->commit = end;
    }
    at += n; sc->pos = end;
  }
  return at;
}
#endif
