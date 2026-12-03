"""taken: how much the step limits took, where and by which limit (design D9).

From the step_taken probe's rows: per solve, stretch and unknown where something was taken, the wanted and applied move,
what was taken in all and by each limit, and each limit's factor (means per node). Then per limit the sum of the sizes
it took.
"""
import math

import probe_lib as pl

NAME = "taken"
SMALLEST = 1e-12


def taken_moments(rows, t_range=None, unknown=None):
    """[{solve, t0, t1, unknown, wanted, applied, taken, taken:<limit>, factor:<limit>}], limits in order of first
    appearance."""
    rows = pl.select(rows, probe="step_taken", t_range=t_range, unknown=unknown)
    means = pl.Means(rows)
    out, limits = {}, []
    for r in rows:
        if r["quantity"] in ("nodes", "factor_nodes") or r["unknown"] == "":
            continue
        k = pl.solve_key(r) + (r["t0"], r["t1"], r["unknown"])
        d = out.setdefault(k, dict(run=r["run"], solve=pl.solve_label(r), t0=r["t0"], t1=r["t1"], unknown=r["unknown"],
                                   key=pl.solve_key(r)))
        if r["source"] and r["source"] not in limits:
            limits.append(r["source"])
        name = r["quantity"] if not r["source"] else f"{r['quantity']}:{r['source']}"
        d[name] = means(r)
        if r["quantity"] in ("wanted", "applied", "taken") and not r["source"]:
            d["unit"] = r["unit"]
    return list(out.values()), limits


def query(inputs, options):
    moments, limits = taken_moments(pl.flatten(inputs), options.range, options.unknown)
    listed = [d for d in moments if abs(d.get("taken", 0.0)) > SMALLEST]
    totals = []
    for name in limits:
        totals.append(dict(limit=name, took=math.fsum(abs(d.get(f"taken:{name}", 0.0)) for d in moments),
                           moments=sum(1 for d in moments if abs(d.get(f"taken:{name}", 0.0)) > SMALLEST)))
    title = "what the limits took" + (f" {options.range[0]:g}-{options.range[1]:g} s" if options.range else "")
    notes = ["means per node; 'taken:<limit>' is what that limit cut from the move the limits before it left"]
    if not moments:
        notes.append("no step_taken rows: NOT MEASURED")
    cols = ["run", "solve", "t0", "t1", "unknown", "wanted", "applied", "taken"] + \
           [f"taken:{n}" for n in limits] + [f"factor:{n}" for n in limits] + ["unit"]
    summary = pl.Table(title="per limit: the sum of the sizes it took (means per node)", columns=["limit", "took",
                       "moments"], rows=totals)
    return pl.Table(title=title, notes=notes, rows=listed, columns=cols, sections=[summary])
