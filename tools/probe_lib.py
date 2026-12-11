"""Shared pieces of the solve probes (OpenSpec change per-term-probes, design D1, D5, D6): the row form and its writer
and reader, the snapshot of one solve, the projection of a solve's unknowns onto the travel, and the one grouping into
stretches that every probe uses. Pure Python with numpy; no producer's code is imported here, so the probes can judge
the producers.

The row form (D6), one row per value, long format; a probe adds rows, never columns:
    producer, run, settings_hash, commit, stage, level, update, window, state, iteration, t0, t1,
    probe, source, item, unknown, quantity, value, unit
- `unknown` is one of UNKNOWNS or empty (a value that belongs to no unknown, such as a weight or a count).
- A value a solve does not have is no row: the reader reports it as NOT MEASURED, never as zero.
- Values summed over a stretch: a probe that reads per node writes, per stretch, the SUM over the stretch's nodes and a
  `nodes` row (quantity "nodes") with their number; the stretch's mean is sum / nodes (`Means`). Sums add up, so rows of
  a finer stretch length add up to the coarser rows (D5).
- A limit's factor (probe step_taken, quantity "factor") is summed over the stretch's nodes that have the unknown's
  columns only, and its own count is a `factor_nodes` row (source = the limit, unknown = the unknown): its mean is
  factor / factor_nodes, so a node without the column does not pull the mean below 1. Shares and moves keep the
  stretch's `nodes` (a missing column is a move of 0 there).
- Every file holds one `run_info` row per run (probe "run_info", quantity "recording", item = the recording's name), so
  that two runs of different recordings are told apart without a new column.

The snapshot (D1) is `Snapshot`: the linear problem of one solve split by source. See its docstring.
"""
import csv
import math
from dataclasses import dataclass, field, fields

import numpy as np

COLUMNS = ["producer", "run", "settings_hash", "commit", "stage", "level", "update", "window", "state", "iteration",
           "t0", "t1", "probe", "source", "item", "unknown", "quantity", "value", "unit"]
INT_COLUMNS = ("level", "update", "window", "iteration")
FLOAT_COLUMNS = ("t0", "t1", "value")
META_COLUMNS = ("producer", "run", "settings_hash", "commit")
SOLVE_COLUMNS = ("stage", "level", "update", "window", "state", "iteration")

TRANSLATION = ("along", "side", "up")
ROTATION = ("roll", "pitch", "yaw")
BIAS = ("bias_x", "bias_y", "bias_z")
OFFSET = ("offset_x", "offset_y", "offset_z")
# the odometry window's start and end velocity (world frame; per-term-probes task 4.2, P5)
VELOCITY = ("v_start_x", "v_start_y", "v_start_z", "v_end_x", "v_end_y", "v_end_z")
UNKNOWNS = TRANSLATION + ROTATION + BIAS + OFFSET + VELOCITY
NODE_UNKNOWNS = TRANSLATION + ROTATION          # read per node (knot) and grouped into stretches
SOLVE_UNKNOWNS = BIAS + OFFSET + VELOCITY       # one value per column, over the column's own time span

# the kinds of a snapshot's columns: world translation [m], world rotation vector [rad], gyro bias, accelerometer offset,
# velocity
NODE_KINDS = ("x", "y", "z", "rx", "ry", "rz")
SOLVE_KINDS = BIAS + OFFSET + VELOCITY
KINDS = NODE_KINDS + SOLVE_KINDS

# the step limits by name (D8): the cap, the per-knot cap, the reversal damping (revisit-joint-fit D29), the LM damping
LIMITS = ("cap", "knot_cap", "reversal_damping", "damping")

NOT_MEASURED = "NOT MEASURED"
MAX_ROWS_PER_SOLVE = 10_000
DEFAULT_STRETCH_S = 2.0
NON_ADDITIVE = {"fight", "nodes", "factor_nodes"}   # quantities that are no sum over a stretch's nodes
BIN_EPS = 1e-9                                  # [s]: a node this close below a stretch boundary is after it
HORIZONTAL_MIN = 1e-6                           # a travel with a shorter horizontal part has no along and side


class RowFormError(ValueError):
    pass


class UnknownName(ValueError):
    pass


class QueryRefused(ValueError):
    pass


# ---------------------------------------------------------------------------------------------------------------
# The row form
# ---------------------------------------------------------------------------------------------------------------

def make_row(**values):
    """A full row: every column, absent ones empty (None for the int columns)."""
    row = {c: "" for c in COLUMNS}
    for c in INT_COLUMNS:
        row[c] = None
    for k, v in values.items():
        if k not in row:
            raise RowFormError(f"no column {k!r}; the columns are {', '.join(COLUMNS)}")
        row[k] = v
    return row


def _text(column, v):
    if column in INT_COLUMNS:
        return "" if v is None or v == "" else str(int(v))
    if column in FLOAT_COLUMNS:
        if v is None or v == "":
            return ""
        return repr(float(v))
    return "" if v is None else str(v)


def check_row(row):
    for c in COLUMNS:
        if c not in row:
            raise RowFormError(f"row without column {c!r}")
    for c in ("settings_hash", "commit", "producer", "run"):
        if row[c] in ("", None):
            raise RowFormError(f"row of probe {row['probe']!r} without {c}: every file holds the settings hash and the "
                               f"commit (write 'not recorded' where an old file has none)")
    v = row["value"]
    if v is None or v == "" or not math.isfinite(float(v)):
        raise RowFormError(f"row of probe {row['probe']!r}, quantity {row['quantity']!r}: value {v!r}; an absent "
                           f"value is no row")
    if row["unknown"] not in UNKNOWNS and row["unknown"] != "":
        raise RowFormError(f"unknown {row['unknown']!r}; the unknowns are {', '.join(UNKNOWNS)}")


def write_rows(path, rows):
    """probe_rows.csv: the columns, then one line per row. Floats are written exactly (repr), so a reread row equals
    the written one."""
    with open(path, "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(COLUMNS)
        for r in rows:
            check_row(r)
            w.writerow([_text(c, r[c]) for c in COLUMNS])


def parse_row(raw):
    row = {}
    for c in COLUMNS:
        t = raw.get(c, "")
        if c in INT_COLUMNS:
            row[c] = int(t) if t not in ("", None) else None
        elif c in FLOAT_COLUMNS:
            row[c] = float(t) if t not in ("", None) else None
        else:
            row[c] = t if t is not None else ""
    return row


def read_rows(path):
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames != COLUMNS:
            raise RowFormError(f"{path}: not a probe rows file (columns {reader.fieldnames})")
        return [parse_row(r) for r in reader]


def solve_key(row):
    return (row["producer"], row["run"]) + tuple(row[c] for c in SOLVE_COLUMNS)


def solve_label(row):
    parts = [row["stage"]]
    if row["level"] is not None:
        parts.append(f"L{row['level']}")
    if row["update"] is not None:
        parts.append(f"u{row['update']}")
    if row["window"] is not None:
        parts.append(f"w{row['window']}")
    if row["state"]:
        parts.append(row["state"])
    if row["iteration"] is not None:
        parts.append(f"i{row['iteration']}")
    return " ".join(p for p in parts if p)


def solve_order(rows):
    """The solves of rows in processing order: stage in order of first appearance, then level, update, window,
    iteration. -> sorted list of solve keys"""
    stage_rank = {}
    for r in rows:
        stage_rank.setdefault((r["producer"], r["run"], r["stage"]), len(stage_rank))
    keys = {solve_key(r): r for r in rows}

    def order(k):
        r = keys[k]
        n = lambda v: -1 if v is None else v
        return (stage_rank[(r["producer"], r["run"], r["stage"])], n(r["level"]), n(r["update"]), n(r["window"]),
                r["state"], n(r["iteration"]))
    return sorted(keys, key=order)


def item_text(**parts):
    """A row identity (D6 `item`): 'key=value|key=value', in the order given. Values must not hold '|' or '='."""
    out = []
    for k, v in parts.items():
        s = str(v)
        if "|" in s or "=" in s:
            raise RowFormError(f"item part {k}={s!r} holds '|' or '='")
        out.append(f"{k}={s}")
    return "|".join(out)


def parse_item(text):
    if not text:
        return {}
    return dict(p.split("=", 1) for p in text.split("|"))


def run_info_row(producer, run, settings_hash, commit, recording):
    return make_row(producer=producer, run=run, settings_hash=settings_hash, commit=commit, probe="run_info",
                    item=item_text(recording=recording), quantity="recording", value=1.0, unit="")


def recordings(rows):
    """{(producer, run): recording name} from the run_info rows."""
    return {(r["producer"], r["run"]): parse_item(r["item"]).get("recording", "")
            for r in rows if r["probe"] == "run_info" and r["quantity"] == "recording"}


class Means:
    """Per-node means of summed rows: a row's value divided by the nodes row of its solve, probe and stretch (a factor
    row by its own factor_nodes row where there is one). Rows without a nodes row (one value per stretch, a solve-level
    unknown, an item, a converted per-window table) are their own mean."""

    def __init__(self, rows):
        self.count = {}
        self.factor_count = {}
        for r in rows:
            if r["quantity"] == "nodes":
                self.count[solve_key(r) + (r["probe"], r["t0"], r["t1"])] = r["value"]
            elif r["quantity"] == "factor_nodes":
                self.factor_count[solve_key(r) + (r["probe"], r["t0"], r["t1"], r["source"], r["unknown"])] = r["value"]

    def nodes(self, row):
        if row["quantity"] == "factor":
            k = solve_key(row) + (row["probe"], row["t0"], row["t1"], row["source"], row["unknown"])
            if k in self.factor_count:
                return self.factor_count[k]
        return self.count.get(solve_key(row) + (row["probe"], row["t0"], row["t1"]), 1.0)

    def __call__(self, row):
        if row["quantity"] in NON_ADDITIVE or row["item"] or row["unknown"] in SOLVE_UNKNOWNS:
            return row["value"]
        return row["value"] / self.nodes(row)


def in_range(t0, t1, t_range):
    """The one range rule of every query: whether a row's stretch is reached by the range [a, b] (None: everything).
    A stretch is half-open, [t0, t1), and is kept when t0 <= b and t1 > a; so a moment a = b keeps exactly the stretch
    that holds it (as `contains` does), and a range never reads the stretch that only ends where it starts. A row of
    one time (t0 = t1: a pair, a window) is kept when a <= t0 <= b."""
    if t_range is None:
        return True
    a, b = t_range
    if t0 == t1:
        return a <= t0 <= b
    return t0 <= b and t1 > a


def span_overlaps(t0, t1, t_range):
    """Whether a solve's span of node times, closed [t0, t1], meets the range (None: everything): which solves and
    solve-level columns a probe reads. Not the query rule (`in_range`): a span ends at its last node, not before it."""
    if t_range is None:
        return True
    return t1 >= t_range[0] and t0 <= t_range[1]


# ---------------------------------------------------------------------------------------------------------------
# The snapshot of one solve (D1)
# ---------------------------------------------------------------------------------------------------------------

def _frozen(a):
    if a is None:
        return None
    v = np.asarray(a, dtype=float).view()
    v.setflags(write=False)
    return v


@dataclass
class Item:
    """One row identity of a source (a pair, an edge, a join; D1): `gradient` its own part of the source's gradient
    (dense (n,), or (columns, values)), `node` the node it sits at, and what identifies it. `partner` is its counterpart
    (the surface it is matched to); `support` the result of its support check (None: not checked)."""
    id: str
    gradient: object
    node: int
    partner: str = ""
    weight: float = float("nan")
    visits: str = ""
    surfaces: str = ""
    support: object = None

    def dense(self, n):
        if isinstance(self.gradient, tuple):
            g = np.zeros(n)
            cols, vals = self.gradient
            np.add.at(g, np.asarray(cols, dtype=int), np.asarray(vals, dtype=float))
            return g
        return np.asarray(self.gradient, dtype=float)


@dataclass
class Source:
    """One source of a solve: its normal matrix `normal` (n, n) and gradient `gradient` (n,), or, where smaller, its
    weighted rows `jacobian` (m, n) and `residual` (m,) (normal = J^T J, gradient = J^T r). `items`: its row
    identities, optional."""
    name: str
    normal: object = None
    gradient: object = None
    jacobian: object = None
    residual: object = None
    items: list = field(default_factory=list)

    def __post_init__(self):
        self.normal = _frozen(self.normal)
        self.gradient = _frozen(self.gradient)
        self.jacobian = _frozen(self.jacobian)
        self.residual = _frozen(self.residual)
        if self.normal is None and self.jacobian is None:
            raise ValueError(f"source {self.name}: neither a normal matrix nor rows")

    def normal_matrix(self):
        return self.normal if self.normal is not None else self.jacobian.T @ self.jacobian

    def gradient_vector(self):
        return self.gradient if self.gradient is not None else self.jacobian.T @ self.residual


@dataclass
class Column:
    """What one unknown of the solve is: `kind` one of KINDS; `node` the node (knot) index for a node kind; for a
    solve-level kind (bias, offset) the time span it covers (None: the solve's)."""
    kind: str
    node: object = None
    t0: object = None
    t1: object = None


@dataclass
class Snapshot:
    """The linear problem of one solve, split by source (design D1). Filled by a producer (the revisit fit, the
    odometry's window, the loop closure, the consistency stage, the stations); every array is read-only here, so a
    probe that writes raises (D2), and none is copied.

    - producer, run, settings_hash, commit, recording: who solved, which run, with which settings and code, on what.
    - stage and solve: the stage's name and the solve's identity, keys of SOLVE_COLUMNS (level, update, window, state,
      iteration); absent keys are None.
    - times (T,): each node's time [s]; travel (T, 3): the travel direction per node, in the world frame. The probes
      read along as its horizontal part, normalised (a slope or stairs don't mix the vertical into along and side); a
      node whose travel has no horizontal part (at rest: zero, or vertical) has no along, side, roll or pitch: those
      read NOT MEASURED (no rows), never 0. Up and yaw are always read.
    - columns: list of Column, one per unknown (n): which node and which world component each column is. Rotations are
      rotation vectors [rad]; `units` names the bias, offset and velocity units.
    - sources: list of Source in the order they were added; the solve's N = sum of their normal matrices, its gradient
      the sum of theirs.
    - solved (n,): the solved step (N^-1 g); applied (n,): what was applied.
    - limits: list of (name, factors (n,)) in the order they were applied; applied = solved * product of the factors
      (names: LIMITS). Each limit is kept apart (the cap and the reversal damping are two entries, never one product).
    - normal, gradient: the solve's own N and g, for the completeness check (D7b); optional.
    - motions: optional, a producer's named directions over the unknowns, {name: (n,)}; the odometry's are the per-term
      table's twelve, "<motion>_<direction>" (shift, stretch, curve, turn; along, sideways, vertical), for window_pull.
    """
    producer: str
    run: str
    settings_hash: str
    commit: str
    stage: str
    times: object
    travel: object
    columns: list
    sources: list
    solved: object
    applied: object
    limits: list = field(default_factory=list)
    solve: dict = field(default_factory=dict)
    recording: str = ""
    normal: object = None
    gradient: object = None
    units: dict = field(default_factory=lambda: {"bias": "rad/s", "offset": "m/s2", "velocity": "m/s"})
    motions: dict = None

    def __post_init__(self):
        self.times = _frozen(self.times)
        self.travel = _frozen(np.asarray(self.travel, dtype=float).reshape(-1, 3))
        self.solved = _frozen(self.solved)
        self.applied = _frozen(self.applied)
        self.normal = _frozen(self.normal)
        self.gradient = _frozen(self.gradient)
        self.limits = [(name, _frozen(f)) for name, f in self.limits]
        if self.motions is not None:
            self.motions = {k: _frozen(v) for k, v in self.motions.items()}
        n = len(self.columns)
        T = len(self.times)
        if len(self.travel) != T:
            raise ValueError(f"{T} times but {len(self.travel)} travel directions")
        for arr, what in ((self.solved, "solved"), (self.applied, "applied")):
            if arr.shape != (n,):
                raise ValueError(f"{what} has shape {arr.shape}, the layout has {n} columns")
        for name, f in self.limits:
            if f.shape != (n,):
                raise ValueError(f"limit {name} has shape {f.shape}, the layout has {n} columns")
        self.index = {k: np.full(T, -1, dtype=int) for k in NODE_KINDS}
        self.solve_columns = []
        for j, c in enumerate(self.columns):
            if c.kind not in KINDS:
                raise ValueError(f"column {j}: kind {c.kind!r}; the kinds are {', '.join(KINDS)}")
            if c.kind in NODE_KINDS:
                self.index[c.kind][c.node] = j
            else:
                self.solve_columns.append(j)
        for k in SOLVE_COLUMNS[1:]:
            self.solve.setdefault(k, None)

    def replaced(self, **changes):
        """A copy with some fields changed (the arrays are shared, read-only)."""
        kw = {f.name: getattr(self, f.name) for f in fields(self)}
        kw.update(changes)
        return Snapshot(**kw)

    @property
    def n(self):
        return len(self.columns)

    @property
    def span(self):
        return float(np.min(self.times)), float(np.max(self.times))

    def meta(self):
        """The columns a probe's rows take from the solve."""
        return dict(producer=self.producer, run=self.run, settings_hash=self.settings_hash, commit=self.commit,
                    stage=self.stage, **{k: self.solve.get(k) for k in SOLVE_COLUMNS[1:]})

    def normal_sum(self):
        return sum(s.normal_matrix() for s in self.sources)

    def gradient_sum(self):
        return sum(s.gradient_vector() for s in self.sources)

    def take(self):
        """Per column, the product of the limits' factors (1 without limits)."""
        t = np.ones(self.n)
        for _, f in self.limits:
            t = t * f
        return t

    def column_name(self, j):
        c = self.columns[j]
        return f"{c.kind}@node{c.node}" if c.kind in NODE_KINDS else c.kind

    def solve_unit(self, kind):
        if kind in BIAS:
            return self.units["bias"]
        return self.units.get("velocity", "m/s") if kind in VELOCITY else self.units["offset"]

    def solve_span(self, j):
        c = self.columns[j]
        t0, t1 = self.span
        return (t0 if c.t0 is None else c.t0), (t1 if c.t1 is None else c.t1)


def with_meta(rows, snapshot, probe):
    """Partial rows of a probe (t0, t1, source, item, unknown, quantity, value, unit) as full rows of the solve."""
    meta = snapshot.meta()
    return [make_row(**{**meta, **r, "probe": probe}) for r in rows]


def completeness(snapshot, rtol=1e-9, atol=1e-12):
    """Design D7b: the sources' normal matrices and gradients must add up to the solve's own N and g. -> list of
    differences, each naming the largest gap and where (empty: complete). Needs snapshot.normal and .gradient."""
    out = []
    if snapshot.normal is None or snapshot.gradient is None:
        return ["the snapshot holds no solve N and g of its own: completeness NOT MEASURED"]
    for what, mine, own in (("normal matrix", snapshot.normal_sum(), snapshot.normal),
                            ("gradient", snapshot.gradient_sum(), snapshot.gradient)):
        d = np.abs(np.asarray(mine) - np.asarray(own))
        tol = atol + rtol * np.max(np.abs(own))
        if np.max(d) > tol:
            at = np.unravel_index(np.argmax(d), d.shape)
            where = ", ".join(snapshot.column_name(int(i)) for i in at)
            out.append(f"{what}: the sources add up to {np.asarray(mine)[at]:.6g} where the solve has "
                       f"{np.asarray(own)[at]:.6g} (at {where}; largest gap {np.max(d):.3g}, tolerance {tol:.3g})")
    return out


# ---------------------------------------------------------------------------------------------------------------
# Projection onto the travel and the grouping into stretches (D5)
# ---------------------------------------------------------------------------------------------------------------

def directions(snapshot):
    """Per node the along, side and up unit rows (side = up x along). Along is the travel's horizontal part, normalised;
    a node whose travel has no horizontal part (at rest, or vertical: a horizontal length up to HORIZONTAL_MIN) has
    along and side nan, so what is read along them (along, side, roll, pitch) is no row: NOT MEASURED, not 0. Up is
    always (0, 0, 1)."""
    up = np.array([0.0, 0.0, 1.0])
    travel = np.asarray(snapshot.travel, dtype=float)
    horizontal = travel * np.array([1.0, 1.0, 0.0])
    length = np.linalg.norm(horizontal, axis=1)
    has = length > HORIZONTAL_MIN
    along = np.full(travel.shape, np.nan)
    along[has] = horizontal[has] / length[has, None]
    side = np.cross(up, along)
    return along, side, np.tile(up, (len(along), 1))


def _node_vectors(snapshot, vec, kinds):
    T = len(snapshot.times)
    out = np.full((T, 3), np.nan)
    for i, k in enumerate(kinds):
        idx = snapshot.index[k]
        have = idx >= 0
        out[have, i] = vec[idx[have]]
    return out


def node_components(snapshot, vec):
    """vec (n,) as per-node unknowns: {unknown: (T,)}, translations [m] along / side / up, rotations [deg] roll (about
    the travel), pitch (about the side), yaw (about up). A node without that column gives nan (no row)."""
    vec = np.asarray(vec, dtype=float)
    along, side, up = directions(snapshot)
    out = {}
    for names, kinds, scale in ((TRANSLATION, ("x", "y", "z"), 1.0), (ROTATION, ("rx", "ry", "rz"), math.degrees(1.0))):
        v = _node_vectors(snapshot, vec, kinds)
        if np.all(np.isnan(v)):
            continue
        for name, axis in zip(names, (along, side, up)):
            out[name] = np.sum(v * axis, axis=1) * scale
    return out


def node_factor(snapshot, factors):
    """A limit's factor per node and unknown: the mean of the factors of the node's columns the unknown is read from."""
    out = {}
    for names, kinds in ((TRANSLATION, ("x", "y", "z")), (ROTATION, ("rx", "ry", "rz"))):
        v = _node_vectors(snapshot, np.asarray(factors, dtype=float), kinds)
        if np.all(np.isnan(v)):
            continue
        count = np.sum(~np.isnan(v), axis=1)
        lo = np.where(np.isnan(v), np.inf, v).min(axis=1)
        hi = np.where(np.isnan(v), -np.inf, v).max(axis=1)
        mean = np.nansum(v, axis=1) / np.maximum(count, 1)
        m = np.where(count == 0, np.nan, np.where(lo == hi, lo, mean))     # equal factors: exactly that factor
        for name in names:
            out[name] = m
    return out


def stretch_index(t, stretch_s):
    """The stretch [i s, (i + 1) s) that holds the time t: floor((t + BIN_EPS) / s), the nudge in seconds, so a node
    within BIN_EPS below a boundary falls after it at every stretch length, and finer stretches add up to coarser
    ones."""
    return math.floor((t + BIN_EPS) / stretch_s)


def stretch_bounds(i, stretch_s):
    return round(i * stretch_s, 9), round((i + 1) * stretch_s, 9)


def group_into_stretches(times, series, stretch_s=DEFAULT_STRETCH_S, t_range=None):
    """The one grouping every probe uses (D5). times (T,); series: list of (key, values (T,)), nan where a node has no
    value. Stretches are [i * stretch_s, (i + 1) * stretch_s) of the recording's time; only nodes inside the range
    count. -> (sums: list of (t0, t1, key, sum over the stretch's nodes), nodes: list of (t0, t1, count)). A stretch
    whose values are all nan gives no sum (absent, not zero). Sums are math.fsum (correctly rounded), so the sums of a
    finer stretch length add up to a coarser one's to rounding, exactly where the values are exact binary fractions."""
    times = np.asarray(times, dtype=float)
    keep = np.ones(len(times), dtype=bool)
    if t_range is not None:
        keep = (times >= t_range[0]) & (times <= t_range[1])
    bins = {}
    for j in np.flatnonzero(keep):
        bins.setdefault(stretch_index(float(times[j]), stretch_s), []).append(int(j))
    sums, nodes = [], []
    for b in sorted(bins):
        t0, t1 = stretch_bounds(b, stretch_s)
        m = bins[b]
        nodes.append((t0, t1, len(m)))
        for key, values in series:
            v = np.asarray(values, dtype=float)[m]
            v = v[~np.isnan(v)]
            if len(v):
                sums.append((t0, t1, key, math.fsum(v.tolist())))
    return sums, nodes


def stretch_rows(snapshot, wanted, series):
    """Partial rows per stretch for vectors over the solve's columns. series: list of (source, quantity, vec (n,),
    unit_override or None); each vec is read per node (node_components) and grouped, and each solve-level column
    (bias, offset) gives one row over its own span. Adds the `nodes` rows. Units: m and deg, the snapshot's units for
    bias and offset."""
    flat = []
    for source, quantity, vec, unit in series:
        for unknown, values in node_components(snapshot, vec).items():
            flat.append(((source, quantity, unknown, unit or ("m" if unknown in TRANSLATION else "deg")), values))
    return _grouped(snapshot, wanted, flat) + _solve_level(snapshot, wanted, [(s, q, v) for s, q, v, _ in series])


def factor_rows(snapshot, wanted, factors_by_name):
    """Per stretch and node unknown, each limit's factor summed over the stretch's nodes that have the unknown's
    columns, with their number as a factor_nodes row (mean = factor / factor_nodes), and the solve-level columns'
    factors as they are."""
    flat = []
    for name, f in factors_by_name:
        for unknown, values in node_factor(snapshot, f).items():
            flat.append(((name, "factor", unknown, "1"), values))
            flat.append(((name, "factor_nodes", unknown, "nodes"), np.where(np.isnan(values), np.nan, 1.0)))
    rows = _grouped(snapshot, wanted, flat, add_nodes=False)
    for name, f in factors_by_name:
        for j in snapshot.solve_columns:
            t0, t1 = snapshot.solve_span(j)
            if span_overlaps(t0, t1, wanted.t_range):
                rows.append(dict(t0=t0, t1=t1, source=name, item="", unknown=snapshot.columns[j].kind,
                                 quantity="factor", value=float(f[j]), unit="1"))
    return rows


def _grouped(snapshot, wanted, flat, add_nodes=True):
    sums, nodes = group_into_stretches(snapshot.times, flat, wanted.stretch_s, wanted.t_range)
    rows = []
    if add_nodes:
        rows += [dict(t0=t0, t1=t1, source="", item="", unknown="", quantity="nodes", value=float(c), unit="nodes")
                 for t0, t1, c in nodes]
    for t0, t1, (source, quantity, unknown, unit), v in sums:
        rows.append(dict(t0=t0, t1=t1, source=source, item="", unknown=unknown, quantity=quantity, value=v, unit=unit))
    return rows


def _solve_level(snapshot, wanted, series):
    rows = []
    for j in snapshot.solve_columns:
        t0, t1 = snapshot.solve_span(j)
        if not span_overlaps(t0, t1, wanted.t_range):
            continue
        kind = snapshot.columns[j].kind
        for source, quantity, vec in series:
            rows.append(dict(t0=t0, t1=t1, source=source, item="", unknown=kind, quantity=quantity,
                             value=float(np.asarray(vec)[j]), unit=snapshot.solve_unit(kind)))
    return rows


@dataclass
class Wanted:
    """What a probe is asked for: the range (None: the whole solve), the stretch length, and the rows of the probes it
    reads, for this solve."""
    t_range: object = None
    stretch_s: float = DEFAULT_STRETCH_S
    rows: dict = field(default_factory=dict)


def solve_shares(snapshot, vectors):
    """N^-1 times each column of vectors (n, k), N the sum of the sources' normal matrices."""
    return np.linalg.solve(np.asarray(snapshot.normal_sum()), np.asarray(vectors))


def unit_floor(unit):
    """The smallest mean per node a fight counts with (design D8: 1 mm for a move; 0.01 deg for a turn; others 1e-9)."""
    return {"m": 1e-3, "deg": 1e-2}.get(unit, 1e-9)


# ---------------------------------------------------------------------------------------------------------------
# The fight reading (probe fight, queries fights and warn)
# ---------------------------------------------------------------------------------------------------------------

def fight_rows(share_rows):
    """Partial fight rows from the share rows of one solve. Works the same on rows read back from a file."""
    means = Means(share_rows)
    groups = {}
    for r in share_rows:
        if r["quantity"] == "share" and not r["item"]:
            groups.setdefault((r["t0"], r["t1"], r["unknown"]), []).append(r)
    out, stretches = [], set()
    for (t0, t1, unknown), rows in groups.items():
        count = means.nodes(rows[0])
        unit = rows[0]["unit"]
        floor = unit_floor(unit) * count
        pos = max(rows, key=lambda r: r["value"])
        neg = min(rows, key=lambda r: r["value"])
        if not (pos["value"] > floor and neg["value"] < -floor):
            continue
        net = math.fsum(r["value"] for r in rows)
        if (t0, t1) not in stretches and unknown not in SOLVE_UNKNOWNS:
            stretches.add((t0, t1))
            out.append(dict(t0=t0, t1=t1, source="", item="", unknown="", quantity="nodes", value=float(count),
                            unit="nodes"))
        base = dict(t0=t0, t1=t1, item="", unknown=unknown)
        out.append(dict(base, source=pos["source"], quantity="largest_positive", value=pos["value"], unit=unit))
        out.append(dict(base, source=neg["source"], quantity="largest_negative", value=neg["value"], unit=unit))
        out.append(dict(base, source="", quantity="net", value=net, unit=unit))
        out.append(dict(base, source="", quantity="fight",
                        value=min(abs(pos["value"]), abs(neg["value"])) / max(abs(net), floor), unit="1"))
    return out


# ---------------------------------------------------------------------------------------------------------------
# Reading rows (the queries)
# ---------------------------------------------------------------------------------------------------------------

def flatten(inputs):
    """The rows of every input, one list."""
    return [r for rows in inputs for r in rows]


def select(rows, probe=None, quantity=None, t_range=None, unknown=None, source=None):
    out = []
    for r in rows:
        if probe is not None and r["probe"] != probe:
            continue
        if quantity is not None and r["quantity"] != quantity:
            continue
        if unknown is not None and r["unknown"] != unknown:
            continue
        if source is not None and r["source"] != source:
            continue
        if r["t0"] is None or not in_range(r["t0"], r["t1"], t_range):
            continue
        out.append(r)
    return out


def stage_key(row):
    return row["producer"], row["run"], row["stage"]


def by_solve(rows):
    """{solve key: rows}, in processing order."""
    order = solve_order(rows) if rows else []
    groups = {k: [] for k in order}
    for r in rows:
        groups[solve_key(r)].append(r)
    return groups


def unknowns_missing(rows, wanted=None):
    """The node unknowns without a row: what a reader reports NOT MEASURED."""
    have = {r["unknown"] for r in rows}
    return [u for u in (wanted or NODE_UNKNOWNS) if u not in have]


def contains(row, t):
    """Whether the row's stretch holds the moment t: t0 <= t < t1 (t0 <= t <= t1 for a stretch of one time)."""
    return row["t0"] <= t < row["t1"] or row["t0"] == row["t1"] == t


@dataclass
class Table:
    """What a query gives: a title, notes (coverage, what was NOT MEASURED), the columns and the rows (dicts)."""
    title: str
    columns: list
    rows: list = field(default_factory=list)
    notes: list = field(default_factory=list)
    sections: list = field(default_factory=list)   # further Tables, printed after this one


def fight_rows_of(rows, t_range=None):
    """Full fight rows: the inputs' own, and for solves without them, computed from their share rows."""
    own = select(rows, probe="fight", t_range=t_range)
    have = {solve_key(r) for r in own}
    computed = []
    share = [r for r in select(rows, probe="share", t_range=t_range) if solve_key(r) not in have]
    for key, solve_rows in by_solve(share).items():
        meta = {c: solve_rows[0][c] for c in META_COLUMNS + SOLVE_COLUMNS}
        computed += [make_row(**{**meta, **r, "probe": "fight"}) for r in fight_rows(solve_rows)]
    return own + computed


def fight_moments(rows, t_range=None, unknown=None):
    """One dict per (solve, stretch, unknown) with a fight: the two sources, their means per node, net and fight."""
    rows = fight_rows_of(rows, t_range)
    means = Means(rows)
    out = {}
    for r in rows:
        if r["quantity"] == "nodes" or (unknown and r["unknown"] != unknown):
            continue
        k = solve_key(r) + (r["t0"], r["t1"], r["unknown"])
        d = out.setdefault(k, dict(solve=solve_label(r), run=r["run"], t0=r["t0"], t1=r["t1"], unknown=r["unknown"],
                                   unit="", key=solve_key(r)))
        q = r["quantity"]
        if q == "largest_positive":
            d.update(pushes=r["source"], push=means(r), unit=r["unit"])
        elif q == "largest_negative":
            d.update(holds=r["source"], hold=means(r))
        elif q == "net":
            d["net"] = means(r)
        elif q == "fight":
            d["fight"] = r["value"]
    return list(out.values())
