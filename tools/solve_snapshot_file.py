"""The C++ stages' solve snapshot files (solve_snapshots.bin; OpenSpec change per-term-probes, design D4) as probe_lib
snapshots, for `term_probes.py run`.

The format is the writer's, src/infrastructure/solve_snapshot_file.h (format 1). Each record is one solve (the odometry:
a window at its guess or its result) with its sources in the probes' unknowns: per node the world translation [m] and the
world rotation vector [rad], then the extra unknowns (gyro bias [rad/s], acceleration offset [m/s2], start and end
velocity [m/s]). Its limits are the LM damping, one factor per column (applied = solved * factor). The odometry's records
also carry the per-term table's twelve motions (Snapshot.motions, read by the probe window_pull).

`read_snapshots(path)` yields the records one at a time (a window's sources are dense matrices here: a few hundred MB
for a long window, never more than one record at a time). `write_snapshots` writes the same format, for the tests.
"""
import struct
import sys
from pathlib import Path

import numpy as np

TOOLS = Path(__file__).resolve().parent
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import probe_lib as pl  # noqa: E402

MAGIC = b"DMSOLVE1"
FORMAT = 1
MOTIONS = ("shift", "stretch", "curve", "turn")
DIRECTIONS = ("along", "sideways", "vertical")
NOT_RECORDED = "not recorded"


class SnapshotFileError(ValueError):
    pass


class _Reader:
    """Reads from an open binary file as it goes: a file of many windows is never in memory as a whole."""

    def __init__(self, f):
        self.f = f
        self.pos = 0

    def take(self, n):
        b = self.f.read(n)
        if len(b) < n:
            raise SnapshotFileError(f"the file ends inside a record (byte {self.pos}, {n} more wanted)")
        self.pos += n
        return b

    def u8(self):
        return self.take(1)[0]

    def u32(self):
        return struct.unpack("<I", self.take(4))[0]

    def i32(self):
        return struct.unpack("<i", self.take(4))[0]

    def f64(self):
        return struct.unpack("<d", self.take(8))[0]

    def f64s(self, n):
        return np.frombuffer(self.take(8 * n), dtype="<f8").astype(float)

    def string(self):
        return self.take(self.u32()).decode("utf-8")

    def done(self):
        return self.f.peek(1)[:1] == b""


def _motion_names(count):
    names = [f"{m}_{d}" for m in MOTIONS for d in DIRECTIONS]
    if count != len(names):
        raise SnapshotFileError(f"{count} motions, the odometry writes {len(names)}")
    return names


def read_header(path):
    """(producer, run, settings_hash) of a snapshot file."""
    with open(path, "rb") as f:
        return _header(_Reader(f), path)


def _header(r, path):
    if r.take(8) != MAGIC:
        raise SnapshotFileError(f"{path}: not a solve snapshot file")
    fmt = r.u32()
    if fmt != FORMAT:
        raise SnapshotFileError(f"{path}: format {fmt}, this reader knows {FORMAT}")
    return r.string(), r.string(), r.string()


def read_snapshots(path, failures=None, recording=""):
    """The records of a snapshot file as pl.Snapshot, in the file's order. A record the stage could not compute (its
    failure text) is not a snapshot: it goes to `failures` (a list, when given) as (window, state, text)."""
    path = Path(path)
    with open(path, "rb") as f:
        yield from _records(_Reader(f), path, failures, recording)


def _records(r, path, failures, recording):
    producer, run, settings_hash = _header(r, path)
    run = run or path.stem
    while not r.done():
        stage = r.string()
        window = r.i32()
        state = r.string()
        time_s = r.f64()
        failure = r.string()
        if failure:
            if failures is not None:
                failures.append((window, state, failure))
            continue
        T = r.u32()
        times = r.f64s(T)
        along = r.f64s(3)
        n = r.u32()
        columns = []
        for _ in range(n):
            kind = r.string()
            node = r.i32()
            columns.append(pl.Column(kind=kind, node=node if node >= 0 else None))
        lm_factor = r.f64()
        r.u8()  # turn_defined: the turn motions are zero vectors where it is not
        sources = []
        for _ in range(r.u32()):
            name = r.string()
            nnz = r.u32()
            raw = np.frombuffer(r.take(16 * nnz), dtype=np.dtype([("row", "<i4"), ("col", "<i4"), ("value", "<f8")]))
            N = np.zeros((n, n))
            N[raw["row"], raw["col"]] = raw["value"]
            off = raw["row"] != raw["col"]
            N[raw["col"][off], raw["row"][off]] = raw["value"][off]
            sources.append(pl.Source(name=name, normal=N, gradient=r.f64s(n)))
        solved = r.f64s(n)
        applied = r.f64s(n)
        damping = r.f64s(n)
        count = r.u32()
        motions = {name: r.f64s(n) for name in _motion_names(count)} if count else None
        yield pl.Snapshot(producer=producer, run=run, settings_hash=settings_hash, commit=NOT_RECORDED, stage=stage,
                          times=times, travel=np.tile(along, (T, 1)), columns=columns, sources=sources, solved=solved,
                          applied=applied, limits=[("damping", damping)],
                          solve={"window": window, "state": state, "time_s": time_s, "lm_factor": lm_factor},
                          recording=recording, motions=motions)


def write_snapshots(path, records, producer="odometry", run="test", settings_hash="0" * 16):
    """Writes records in the C++ writer's format (for the tests). A record: dict with stage, window, state, time_s and
    either failure, or times, along, columns [(kind, node)], lm_factor, sources [(name, N (n, n), g (n,))], solved,
    applied, damping, motions [12 x (n,)]."""
    out = bytearray(MAGIC)

    def s(text):
        b = text.encode("utf-8")
        out.extend(struct.pack("<I", len(b)))
        out.extend(b)

    def f64s(v):
        out.extend(np.asarray(v, dtype="<f8").tobytes())

    out.extend(struct.pack("<I", FORMAT))
    s(producer)
    s(run)
    s(settings_hash)
    for rec in records:
        s(rec.get("stage", "odometry"))
        out.extend(struct.pack("<i", rec["window"]))
        s(rec["state"])
        out.extend(struct.pack("<d", rec["time_s"]))
        s(rec.get("failure", ""))
        if rec.get("failure"):
            continue
        out.extend(struct.pack("<I", len(rec["times"])))
        f64s(rec["times"])
        f64s(rec["along"])
        out.extend(struct.pack("<I", len(rec["columns"])))
        for kind, node in rec["columns"]:
            s(kind)
            out.extend(struct.pack("<i", node))
        out.extend(struct.pack("<d", rec.get("lm_factor", 0.0)))
        out.extend(struct.pack("<B", 1))
        out.extend(struct.pack("<I", len(rec["sources"])))
        for name, N, g in rec["sources"]:
            s(name)
            N = np.asarray(N, dtype=float)
            rows, cols = np.nonzero(np.triu(N))
            out.extend(struct.pack("<I", len(rows)))
            for i, j in zip(rows, cols):
                out.extend(struct.pack("<iid", int(i), int(j), float(N[i, j])))
            f64s(g)
        f64s(rec["solved"])
        f64s(rec["applied"])
        f64s(rec["damping"])
        out.extend(struct.pack("<I", len(rec.get("motions", []))))
        for m in rec.get("motions", []):
            f64s(m)
    Path(path).write_bytes(bytes(out))
