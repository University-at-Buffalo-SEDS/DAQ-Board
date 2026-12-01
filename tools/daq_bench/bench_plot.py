"""Plot data for the desktop UI (numpy, no Qt): a column buffer of the
streamed rows and min/max-per-pixel decimation, so a 10-minute window costs
the same to draw as a 10-second one."""
from __future__ import annotations

import math

import numpy as np


class SampleBuffer:
    """The last `capacity` rows of every column, oldest first, as contiguous
    float64 arrays (None -> NaN). Storage is 2 x capacity so appends are
    amortised O(1): when full, the newest `capacity` rows move to the front."""

    def __init__(self, keys: list[str], capacity: int) -> None:
        self.keys = list(keys)
        self.index = {k: i for i, k in enumerate(self.keys)}
        self.capacity = max(16, int(capacity))
        self._data = np.full((len(self.keys), 2 * self.capacity), np.nan)
        self._t = np.zeros(2 * self.capacity)  # Board uptime, ms.
        self._n = np.zeros(2 * self.capacity, dtype=np.int64)  # Host row number.
        self._len = 0
        self.resets = 0  # Times the board's uptime went backwards (it restarted).

    def __len__(self) -> int:
        return self._len

    def clear(self) -> None:
        self._len = 0

    def append_rows(self, rows: list[dict]) -> None:
        for row in rows:
            t = row.get("uptime_ms")
            if t is None:
                continue
            if self._len and t < self._t[self._len - 1]:
                self.clear()  # A board restart: a new time base.
                self.resets += 1
            if self._len == 2 * self.capacity:
                keep = self.capacity
                self._data[:, :keep] = self._data[:, self._len - keep:self._len]
                self._t[:keep] = self._t[self._len - keep:self._len]
                self._n[:keep] = self._n[self._len - keep:self._len]
                self._len = keep
            i = self._len
            self._t[i] = t
            self._n[i] = row.get("n", 0)
            col = self._data[:, i]
            for k, j in self.index.items():
                v = row.get(k)
                col[j] = np.nan if v is None else v
            self._len += 1

    @property
    def t(self) -> np.ndarray:
        return self._t[:self._len]

    @property
    def n(self) -> np.ndarray:
        return self._n[:self._len]

    def column(self, key: str) -> np.ndarray:
        return self._data[self.index[key], :self._len]

    def last_time(self) -> float | None:
        return float(self._t[self._len - 1]) if self._len else None

    def window(self, t_end: float, seconds: float) -> slice:
        """Rows with uptime in (t_end - seconds, t_end]."""
        t = self.t
        lo = int(np.searchsorted(t, t_end - seconds * 1000.0, side="right"))
        hi = int(np.searchsorted(t, t_end, side="right"))
        return slice(lo, hi)


def decimate_minmax(t: np.ndarray, v: np.ndarray, t0: float, t1: float,
                    buckets: int) -> tuple[np.ndarray, np.ndarray]:
    """Min/max per bucket (one bucket per pixel column) over [t0, t1].

    Returns (x, y): with no more points than 2 x buckets the data is returned
    unchanged; otherwise each bucket that holds data contributes its min and
    max, in the order they occur, at their own times, so every peak survives
    and the line's shape is exact at that pixel width. A bucket with no finite
    value yields NaN, which breaks the drawn line (a gap in the stream or
    invalid samples). `t` must be ascending."""
    buckets = max(1, int(buckets))
    if len(t) <= 2 * buckets:
        return t.astype(float, copy=False), v.astype(float, copy=False)
    width = (t1 - t0) / buckets if t1 > t0 else 1.0
    b = np.clip(((t - t0) / width).astype(np.int64), 0, buckets - 1)
    starts = np.flatnonzero(np.r_[True, b[1:] != b[:-1]])
    ends = np.r_[starts[1:], len(t)]
    finite = np.isfinite(v)
    lo_v = np.where(finite, v, np.inf)
    hi_v = np.where(finite, v, -np.inf)
    mn = np.minimum.reduceat(lo_v, starts)
    mx = np.maximum.reduceat(hi_v, starts)
    # Position of the min and max inside each bucket (first occurrence).
    seg = np.repeat(np.arange(len(starts)), ends - starts)
    is_min = (lo_v == mn[seg])
    is_max = (hi_v == mx[seg])
    idx = np.arange(len(t))
    big = len(t)
    i_min = np.minimum.reduceat(np.where(is_min, idx, big), starts)
    i_max = np.minimum.reduceat(np.where(is_max, idx, big), starts)
    empty = ~np.isfinite(mn)
    first = np.minimum(i_min, i_max)
    second = np.maximum(i_min, i_max)
    first = np.where(empty, starts, first)
    second = np.where(empty, starts, second)
    x = np.empty(2 * len(starts))
    y = np.empty(2 * len(starts))
    x[0::2], x[1::2] = t[first], t[second]
    y[0::2], y[1::2] = v[first], v[second]
    y[0::2][empty] = np.nan
    y[1::2][empty] = np.nan
    return x, y


def window_stats(v: np.ndarray) -> tuple[float, float, float, int] | None:
    """(min, max, mean, finite count) of a window, None if nothing is finite."""
    f = v[np.isfinite(v)]
    if not len(f):
        return None
    return float(f.min()), float(f.max()), float(f.mean()), int(len(f))


def break_gaps(x: np.ndarray, y: np.ndarray, gap: float) -> tuple[np.ndarray, np.ndarray]:
    """Insert a NaN between points further apart than `gap` in x, so a stalled
    stream shows as a gap rather than a straight line across it."""
    if len(x) < 2:
        return x, y
    cut = np.flatnonzero(np.diff(x) > gap)
    if not len(cut):
        return x, y
    xs = np.insert(x, cut + 1, (x[cut] + x[cut + 1]) / 2.0)
    ys = np.insert(y, cut + 1, np.nan)
    return xs, ys


def nice_range(lo: float, hi: float, pad: float = 0.08) -> tuple[float, float]:
    """Auto Y range with a little headroom; a flat line gets a small band."""
    if not (math.isfinite(lo) and math.isfinite(hi)):
        return 0.0, 1.0
    if hi - lo < 1e-12:
        m = max(abs(hi) * 1e-3, 1e-6)
        return lo - m, hi + m
    p = (hi - lo) * pad
    return lo - p, hi + p


def value_digits(span: float, value: float = 0.0) -> int:
    """Decimals that resolve about a thousandth of the visible span."""
    ref = max(abs(span), abs(value) * 1e-4, 1e-9)
    return max(0, min(6, 3 - math.floor(math.log10(ref))))
