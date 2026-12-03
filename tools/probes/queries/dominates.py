"""dominates: the moments a chosen source dominates (design D9).

From the share probe's rows: per solve, stretch and unknown, the source dominates where its share is the largest in
size and at least --min (default 0.5) of the sum of all shares' sizes.
"""
import math

import probe_lib as pl

NAME = "dominates"


def add_arguments(parser):
    parser.add_argument("--source", required=True, help="the source's name, as in the rows")
    parser.add_argument("--min", type=float, default=0.5, help="its least part of the sum of sizes (default 0.5)")


def dominated(rows, source, least, t_range=None, unknown=None):
    share = [r for r in pl.select(rows, probe="share", quantity="share", t_range=t_range, unknown=unknown)
             if not r["item"]]
    means = pl.Means(rows)
    groups = {}
    for r in share:
        groups.setdefault(pl.solve_key(r) + (r["t0"], r["t1"], r["unknown"]), []).append(r)
    out = []
    for k, g in groups.items():
        mine = [r for r in g if r["source"] == source]
        if not mine:
            continue
        total = math.fsum(abs(r["value"]) for r in g)
        top = max(g, key=lambda r: abs(r["value"]))
        part = abs(mine[0]["value"]) / total if total else 0.0
        if top["source"] == source and part >= least:
            r = mine[0]
            out.append(dict(run=r["run"], solve=pl.solve_label(r), t0=r["t0"], t1=r["t1"], unknown=r["unknown"],
                            share=means(r), unit=r["unit"], part=part, net=math.fsum(x["value"] for x in g) / means.nodes(r)
                            if r["unknown"] not in pl.SOLVE_UNKNOWNS else math.fsum(x["value"] for x in g)))
    return out, sorted({r["source"] for r in share})


def query(inputs, options):
    rows = pl.flatten(inputs)
    out, sources = dominated(rows, options.source, options.min, options.range, options.unknown)
    notes = [f"part = |share| / sum of all shares' sizes; listed where {options.source} is the largest and part >= "
             f"{options.min:g}; shares are means per node"]
    if options.source not in sources:
        notes.append(f"source {options.source!r}: no rows (NOT MEASURED); the sources are: {', '.join(sources)}")
    return pl.Table(title=f"where {options.source} dominates", notes=notes, rows=out,
                    columns=["run", "solve", "t0", "t1", "unknown", "share", "net", "unit", "part"])
