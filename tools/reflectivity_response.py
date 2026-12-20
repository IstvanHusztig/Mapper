"""How the recorded reflectivity answers to range and to the angle of incidence, measured on a recording itself: the
reference of change `reflectivity-fitted-response` (design D1-D6) for dMapper's `src/domain/reflectivity_response`.

  D1  the model: log(raw) = level(piece) + f(range bin) + g(angle). A piece is a 5 cm voxel of one output chunk: its
      points are one bit of surface seen from several places, so what differs between them is the response and noise.
      Used: points with an angle under 80 deg, a range of 0.3-60 m and a raw value above 0 and below the saturation
      value; pieces with at least 6 of them.
  D2  the bins: range 2.5 cm wide from 0.3 to 3 m (a jump is found wherever it lies), above each 10 % wider than the
      last, to 60 m; angle 2.5 deg wide to 80 deg. Between the bins' centres the logarithm of the factor is interpolated.
      For the range that is the lookup only: the fit takes one value per bin, so a jump costs one bin and nothing
      rings beside it, and beyond the first and the last centre the value is held. For the angle the fit itself is the
      line through the centres' values (continued straight to 0 and to 80 deg, held beyond 80): the angle's law is smooth
      and changes by a quarter within one bin near 75 deg, and a value per bin would leave that slope to the range bins
      wherever range and angle go together (a floor seen from a constant height). The bins were 5 deg wide at first:
      the line then cut the corner of a law that bends near grazing (the cosine), and on such a floor the range bins
      took the rest, 2 % at 7-9 m; with 2.5 deg the error is at the noise's level (measured 2026-12-19).
  D3  the estimator: least squares over all bins at once, the pieces' levels eliminated; 10 rounds (on the forest
      result the table still moved by 4.5 % in round 5, by 0.5 % in round 10), the first with equal weights, the others with Huber weights at 1.5 times the residuals' spread (1.4826 x the median absolute
      residual). A bin is *measured* with at least 2000 points of the fit and a standard error of at most 5 % against
      the block's anchor (the reference bin with the most points; without one the nearest bin with 2000 points); a bin
      no piece connects to the anchor has no standard error and is not measured. The others take the nearest measured
      bin's factor. The range factor is 1 on average over the measured bins within 2-2.5 m, the angle factor 1 at
      0-2.5 deg. The standard errors take the points as independent, which they are not: they sort bins, no more.
  D4  at most 20 million points enter: with more, whole pieces are drawn by a hash of their chunk and place, the share
      from the cloud's number of points, so the same pieces in every run and in any order of adding.
  D5  the written value: floor(raw / exp(f(range) + g(angle)) + 0.5), clipped to 0-65535; without an angle g = 0; a raw
      value at or above the saturation value is kept.
  D6  the fallback: with fewer than half of all points in measured range bins the response is not used (`use_cosine`).

Pure numpy and scipy, no files: `Samples` collects, `fit` measures, `Response` holds the table and applies it."""
import math

import numpy as np
from scipy import sparse

PIECE_M = 0.05
MIN_PIECE_POINTS = 6
RANGE_FROM_M, RANGE_FINE_TO_M, RANGE_FINE_BIN_M, RANGE_GROWTH, RANGE_TO_M = 0.3, 3.0, 0.025, 1.1, 60.0
ANGLE_BIN_DEG, ANGLE_TO_DEG = 2.5, 80.0
REFERENCE_RANGE_M = (2.0, 2.5)
ROUNDS = 10
HUBER = 1.5
MIN_BIN_POINTS = 2000
MAX_STANDARD_ERROR = 0.05
MAX_FIT_POINTS = 20_000_000
MIN_MEASURED_SHARE = 0.5
KEY_BITS = 21
KEY_HALF = 1 << (KEY_BITS - 1)
MASK64 = (1 << 64) - 1


def range_edges():
    fine = round((RANGE_FINE_TO_M - RANGE_FROM_M) / RANGE_FINE_BIN_M)
    e = [RANGE_FROM_M + RANGE_FINE_BIN_M * k for k in range(fine)] + [RANGE_FINE_TO_M]
    w = RANGE_FINE_BIN_M
    while e[-1] < RANGE_TO_M:
        w *= RANGE_GROWTH
        nxt = e[-1] + w
        e.append(RANGE_TO_M if nxt + 0.5 * w * RANGE_GROWTH >= RANGE_TO_M else nxt)   # no sliver as the last bin
    return np.array(e)


def angle_edges():
    return np.arange(0.0, ANGLE_TO_DEG + 0.5 * ANGLE_BIN_DEG, ANGLE_BIN_DEG)


RANGE_EDGES, ANGLE_EDGES = range_edges(), angle_edges()
NR, NA = len(RANGE_EDGES) - 1, len(ANGLE_EDGES) - 1


def bins_of(values, edges):
    """the bin of each value (edges[k] <= value < edges[k + 1]); -1 outside or not finite"""
    v = np.asarray(values, np.float64)
    b = np.searchsorted(edges, v, "right") - 1
    return np.where(np.isfinite(v) & (b >= 0) & (b < len(edges) - 1), b, -1)


def angle_knots(incidence_deg):
    """the two bin centres an angle lies between (the first of them) and its weight on the second; beyond the centres
    the line goes on to 0 and to 80 deg (weights outside 0-1), beyond those it is held"""
    u = (np.clip(np.asarray(incidence_deg, np.float64), 0.0, ANGLE_TO_DEG) - 0.5 * ANGLE_BIN_DEG) / ANGLE_BIN_DEG
    first = np.clip(np.floor(u), 0, NA - 2).astype(np.int64)
    return first, u - first


def piece_keys(xyz):
    q = np.floor(np.asarray(xyz, np.float64) / PIECE_M).astype(np.int64) + KEY_HALF
    if q.size and (q.min() < 0 or q.max() >= 1 << KEY_BITS):
        raise ValueError(f"coordinates beyond +-{KEY_HALF * PIECE_M:.0f} m")
    return (q[:, 0] << (2 * KEY_BITS)) | (q[:, 1] << KEY_BITS) | q[:, 2]


def _mix(z):
    """splitmix64's finalizer on uint64 arrays (wrapping arithmetic)"""
    z = (z ^ (z >> np.uint64(30))) * np.uint64(0xBF58476D1CE4E5B9)
    z = (z ^ (z >> np.uint64(27))) * np.uint64(0x94D049BB133111EB)
    return z ^ (z >> np.uint64(31))


def drawn(chunk, keys, share):
    """which pieces (chunk, key) enter at this share: a number in [0, 1) from the piece alone, below the share"""
    if share >= 1.0:
        return np.ones(len(keys), bool)
    c = (np.atleast_1d(np.asarray(chunk, np.int64)).astype(np.uint64) + np.uint64(1)) * np.uint64(0x9E3779B97F4A7C15)
    h = _mix(_mix(np.asarray(keys, np.int64).astype(np.uint64)) ^ c)
    return (h >> np.uint64(11)).astype(np.float64) * 2.0 ** -53 < share


class Samples:
    """the points of the fit, added block by block in any order; `total_points` is the whole cloud's number of points"""

    def __init__(self, total_points, saturation_value, cap=MAX_FIT_POINTS):
        self.share = min(1.0, cap / max(int(total_points), 1))
        self.saturation_value = float(saturation_value)
        self.parts = []
        self.points = 0
        self.range_points = np.zeros(NR, np.int64)      # of all points, for the share in measured bins
        self.angle_points = np.zeros(NA, np.int64)

    def add(self, chunk, xyz, raw, range_m, incidence_deg):
        raw = np.asarray(raw)
        n = len(raw)
        rb, ib = bins_of(range_m, RANGE_EDGES), bins_of(incidence_deg, ANGLE_EDGES)
        self.points += n
        self.range_points += np.bincount(rb[rb >= 0], minlength=NR)
        self.angle_points += np.bincount(ib[ib >= 0], minlength=NA)
        use = (rb >= 0) & (ib >= 0) & (raw > 0) & (raw < self.saturation_value)
        chunk = np.broadcast_to(np.asarray(chunk, np.int32), (n,))[use]
        keys = piece_keys(np.asarray(xyz)[use])
        keep = drawn(chunk, keys, self.share)
        self.parts.append((chunk[keep], keys[keep], raw[use][keep].astype(np.uint16), rb[use][keep].astype(np.int16),
                           np.asarray(incidence_deg, np.float32)[use][keep]))

    def finish(self):
        """the pieces with enough points: (piece number, log(raw), range bin, angle [deg]) per point, pieces in the
        order of chunk and place"""
        chunk, key, raw, rb, ib = (np.concatenate([p[k] for p in self.parts]) if self.parts else np.zeros(0, t)
                                   for k, t in enumerate((np.int32, np.int64, np.uint16, np.int16, np.float32)))
        self.parts = []
        o = np.lexsort((key, chunk))
        chunk, key, raw, rb, ib = chunk[o], key[o], raw[o], rb[o], ib[o]
        first = np.r_[True, (chunk[1:] != chunk[:-1]) | (key[1:] != key[:-1])] if len(key) else np.zeros(0, bool)
        piece = np.cumsum(first) - 1
        enough = (np.bincount(piece) >= MIN_PIECE_POINTS)[piece] if len(piece) else np.zeros(0, bool)
        piece, raw, rb, ib = piece[enough], raw[enough], rb[enough], ib[enough]
        if len(piece):
            piece = np.cumsum(np.r_[True, piece[1:] != piece[:-1]]) - 1
        return piece, np.log(raw.astype(np.float64)), rb.astype(np.int64), ib.astype(np.float64)


def _normal_equations(piece, y, terms, w, n_pieces, m):
    """N and b of the least squares in the table's unknowns, the pieces' levels eliminated. terms: per point's
    non-zero entry of its row, (column, coefficient)"""
    N = np.zeros(m * m)
    b = np.zeros(m)
    for ci, ai in terms:
        b += np.bincount(ci, w * ai * y, m)
        for cj, aj in terms:
            N += np.bincount(ci * m + cj, w * ai * aj, m * m)
    N = N.reshape(m, m)
    M = sum(sparse.csr_matrix((w * a, (c, piece)), shape=(m, n_pieces)) for c, a in terms)   # sum per unknown and piece
    d = np.bincount(piece, w, n_pieces)
    Md = M @ sparse.diags(1.0 / d)
    N -= (Md @ M.T).toarray()
    b -= Md @ np.bincount(piece, w * y, n_pieces)
    return N, b


def _solve(N, b):
    """the minimum-norm solution, the pseudo-inverse and the projector onto what the data do not determine"""
    lam, V = np.linalg.eigh((N + N.T) / 2.0)
    keep = lam > 1e-10 * max(lam[-1], 1e-300)
    Vk = V[:, keep]
    pinv = (Vk / lam[keep]) @ Vk.T
    return pinv @ b, pinv, np.eye(len(b)) - Vk @ Vk.T, int(keep.sum())


def _anchor(counts, preferred):
    ok = np.flatnonzero(counts >= MIN_BIN_POINTS)
    if not len(ok):
        return -1
    inside = np.intersect1d(ok, preferred)
    if len(inside):
        return int(inside[np.argmax(counts[inside])])
    return int(ok[np.argmin(np.minimum(np.abs(ok - preferred[0]), np.abs(ok - preferred[-1])))])


def _block(theta, pinv, free, sigma2, lo, n, counts, preferred):
    """one block's values against its anchor: (log factor, standard error, measured, anchor)"""
    a = _anchor(counts, preferred)
    value, se, measured = np.zeros(n), np.full(n, np.nan), np.zeros(n, bool)
    if a < 0:
        return value, se, measured, a
    k, A = lo + np.arange(n), lo + a
    undetermined = free[k, k] - 2.0 * free[k, A] + free[A, A]
    var = sigma2 * (pinv[k, k] - 2.0 * pinv[k, A] + pinv[A, A])
    estimable = undetermined < 1e-8
    se[estimable] = np.sqrt(np.maximum(var[estimable], 0.0))
    value = np.where(estimable, theta[k] - theta[A], 0.0)
    measured = estimable & (counts >= MIN_BIN_POINTS) & (se <= MAX_STANDARD_ERROR)
    return value, se, measured, a


def held(values, measured):
    """the bins not measured take the nearest measured bin's value (the lower one when two are as near)"""
    known = np.flatnonzero(measured)
    out = np.array(values, np.float64)
    if len(known):
        other = np.flatnonzero(~measured)
        out[other] = out[known[np.argmin(np.abs(known[None, :] - other[:, None]), axis=1)]]
    else:
        out[:] = 0.0
    return out


def within_scatter(piece, v):
    """one piece's values around their mean, pooled over the pieces (standard deviation)"""
    if not len(piece):
        return math.nan
    n = np.bincount(piece)
    res = v - (np.bincount(piece, v) / n)[piece]
    return float(np.sqrt(np.sum(res * res) / max(int(np.sum(n - 1)), 1)))


class Response:
    """the measured table (log factors, bins not measured already filled) and what the fit says about itself"""

    def __init__(self):
        self.f, self.g = np.zeros(NR), np.zeros(NA)
        self.f_se, self.g_se = np.full(NR, np.nan), np.full(NA, np.nan)
        self.range_measured, self.angle_measured = np.zeros(NR, bool), np.zeros(NA, bool)
        self.range_fit_points, self.angle_fit_points = np.zeros(NR, np.int64), np.zeros(NA, np.int64)
        self.range_points, self.angle_points = np.zeros(NR, np.int64), np.zeros(NA, np.int64)
        self.points = self.fit_points = self.pieces = 0
        self.share = 1.0
        self.measured_share = 0.0
        self.use_cosine, self.reason = True, "no points"
        self.range_reference = self.angle_reference = "none"
        self.scatter_recorded = self.scatter_corrected = self.spread = self.last_round_moved = math.nan

    def log_factor(self, range_m, incidence_deg):
        lf = np.interp(np.asarray(range_m, np.float64), (RANGE_EDGES[:-1] + RANGE_EDGES[1:]) / 2.0, self.f)
        inc = np.asarray(incidence_deg, np.float64)
        a = np.isfinite(inc)
        first, t = angle_knots(inc[a])
        lf[a] += (1.0 - t) * self.g[first] + t * self.g[first + 1]
        return lf

    def corrected(self, raw, range_m, incidence_deg, saturation_value):
        raw = np.asarray(raw).astype(np.float64)
        v = np.clip(np.floor(raw / np.exp(self.log_factor(range_m, incidence_deg)) + 0.5), 0, 65535)
        return np.where(raw >= saturation_value, raw, v).astype(np.uint16)

    def table(self):
        """rows (kind, from, to, points, fit points, factor, standard error or None, measured)"""
        rows = []
        for kind, e, v, se, ok, n, nf in (("range_m", RANGE_EDGES, self.f, self.f_se, self.range_measured, self.range_points,
                                           self.range_fit_points),
                                          ("incidence_deg", ANGLE_EDGES, self.g, self.g_se, self.angle_measured,
                                           self.angle_points, self.angle_fit_points)):
            for k in range(len(v)):
                rows.append((kind, float(e[k]), float(e[k + 1]), int(n[k]), int(nf[k]), float(np.exp(v[k])),
                             float(se[k]) if np.isfinite(se[k]) else None, bool(ok[k])))
        return rows

    def csv_lines(self):
        applied = "cosine" if self.use_cosine else "fitted"
        lines = ["kind,from,to,points,fit_points,factor,standard_error,measured,applied"]
        for kind, a, b, n, nf, factor, se, ok in self.table():
            lines.append(f"{kind},{a:.6g},{b:.6g},{n},{nf},{factor:.6f},{'' if se is None else f'{se:.6f}'},"
                         f"{'measured' if ok else 'nearest'},{applied}")
        return lines

    def summary(self):
        lines = [f"response: {self.fit_points} points in {self.pieces} pieces of {PIECE_M:g} m (of {self.points} points, "
                 f"share drawn {self.share:.3f}); measured {int(self.range_measured.sum())} of {NR} range bins, "
                 f"{int(self.angle_measured.sum())} of {NA} angle bins; {100.0 * self.measured_share:.1f} % of the points in "
                 f"measured range bins",
                 f"response: range factor 1 at {self.range_reference}, angle factor 1 at {self.angle_reference}; residual "
                 f"spread x{math.exp(self.spread):.3f}; the last round moved the table by at most "
                 f"{100.0 * self.last_round_moved:.2f} %"
                 if self.fit_points else "response: nothing to fit",
                 f"response: one piece's values scatter x{math.exp(self.scatter_recorded):.3f} as recorded, "
                 f"x{math.exp(self.scatter_corrected):.3f} corrected by the table (the fit's own points)"
                 if self.fit_points else "response: no scatter"]
        if self.use_cosine:
            lines.append(f"response NOT USED, the cosine instead: {self.reason}")
        return lines


def fit(samples, range_part=True):
    """the response of the samples collected. range_part=False leaves the range out of the model (the tests' planted
    fault: the range table then stays 1 and is not measured)"""
    r = Response()
    r.points, r.share = samples.points, samples.share
    r.range_points, r.angle_points = samples.range_points.copy(), samples.angle_points.copy()
    piece, y, rb, angle = samples.finish()
    r.fit_points = len(piece)
    if not len(piece):
        r.reason = "no piece of surface with enough points"
        return r
    n_pieces = int(piece[-1]) + 1
    r.pieces = n_pieces
    r.range_fit_points = np.bincount(rb, minlength=NR)
    r.angle_fit_points = np.bincount(bins_of(angle, ANGLE_EDGES), minlength=NA)
    m = NR + NA
    first, t = angle_knots(angle)
    terms = [(rb if range_part else np.zeros_like(rb), np.ones(len(y))), (NR + first, 1.0 - t), (NR + first + 1, t)]

    def table_of(theta):
        return sum(a * theta[c] for c, a in terms)
    w = np.ones(len(y))
    previous = None
    for _ in range(ROUNDS):
        N, b = _normal_equations(piece, y, terms, w, n_pieces, m)
        theta, pinv, free, rank = _solve(N, b)
        z = y - table_of(theta)
        res = z - (np.bincount(piece, w * z, n_pieces) / np.bincount(piece, w, n_pieces))[piece]
        sigma2 = float(np.sum(w * res * res) / max(len(y) - n_pieces - rank, 1))
        f, f_se, f_ok, f_anchor = _block(theta, pinv, free, sigma2, 0, NR, r.range_fit_points if range_part else np.zeros(NR), _reference_bins())
        g, g_se, g_ok, g_anchor = _block(theta, pinv, free, sigma2, NR, NA, r.angle_fit_points, np.array([0]))
        now = np.r_[f[f_ok], g[g_ok]], np.r_[f_ok, g_ok]
        if previous is not None and np.array_equal(now[1], previous[1]) and len(now[0]):
            r.last_round_moved = float(np.max(np.abs(now[0] - previous[0])))
        previous = now
        r.spread = 1.4826 * float(np.median(np.abs(res)))
        w = np.minimum(1.0, HUBER * r.spread / np.maximum(np.abs(res), 1e-300))
    ref = np.intersect1d(np.flatnonzero(f_ok), _reference_bins())
    if len(ref):
        f = f - np.mean(f[ref])
        r.range_reference = f"{REFERENCE_RANGE_M[0]:g}-{REFERENCE_RANGE_M[1]:g} m"
    elif f_anchor >= 0:
        r.range_reference = (f"{RANGE_EDGES[f_anchor]:.4g}-{RANGE_EDGES[f_anchor + 1]:.4g} m (no measured bin within "
                             f"{REFERENCE_RANGE_M[0]:g}-{REFERENCE_RANGE_M[1]:g} m)")
    if g_anchor >= 0:
        r.angle_reference = f"{ANGLE_EDGES[g_anchor]:g}-{ANGLE_EDGES[g_anchor + 1]:g} deg"
    r.f, r.f_se, r.range_measured = held(f, f_ok), f_se, f_ok
    r.g, r.g_se, r.angle_measured = held(g, g_ok), g_se, g_ok
    r.measured_share = float(r.range_points[f_ok].sum()) / max(r.points, 1)
    r.scatter_recorded = within_scatter(piece, y)
    r.scatter_corrected = within_scatter(piece, y - r.f[rb] - (1.0 - t) * r.g[first] - t * r.g[first + 1])
    r.use_cosine = r.measured_share < MIN_MEASURED_SHARE
    r.reason = (f"only {100.0 * r.measured_share:.1f} % of the points lie in measured range bins (at least "
                f"{100.0 * MIN_MEASURED_SHARE:.0f} % needed): too few surfaces were seen from two ranges") if r.use_cosine else ""
    return r


def _reference_bins():
    centres = (RANGE_EDGES[:-1] + RANGE_EDGES[1:]) / 2.0
    return np.flatnonzero((centres >= REFERENCE_RANGE_M[0]) & (centres < REFERENCE_RANGE_M[1]))
