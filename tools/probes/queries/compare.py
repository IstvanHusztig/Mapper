"""compare: two runs of the same recording at the same moments (design D9, P6).

term_probes.py compare A B [--range T0,T1]. Per solve (stage, level, update, window, state, iteration), stretch, source
and unknown, the shares of the applied move whose means per node differ; per pair (within one level and update: pair
identities are rebuilt per level), whether it was dropped, new or switched partner (kept pairs are counted, not
listed). Refused, with the cause, for two different recordings, a recording not stated, or no common stretch.
"""
import probe_lib as pl

NAME = "compare"
SAME_ABS = 1e-12
SAME_REL = 1e-9


def add_arguments(parser):
    parser.add_argument("--all-quantities", action="store_true", help="also share_wanted, not only share")


def _recording(rows, label):
    rec = set(pl.recordings(rows).values())
    if not rec or rec == {"not recorded"} or "" in rec:
        raise pl.QueryRefused(f"compare refused: the recording of {label} is not stated (no run_info row naming it; "
                              f"convert an old table with --recording)")
    if len(rec) > 1:
        raise pl.QueryRefused(f"compare refused: {label} holds several recordings: {', '.join(sorted(rec))}")
    return rec.pop()


def _share_key(r):
    return tuple(r[c] for c in pl.SOLVE_COLUMNS) + (r["t0"], r["t1"], r["source"], r["unknown"], r["quantity"])


def _pairs(rows, t_range):
    out = {}
    for r in pl.select(rows, probe="pairs", t_range=t_range):
        if r["quantity"] not in ("pull", "weight", "support"):
            continue
        item = pl.parse_item(r["item"])
        out[(r["stage"], r["level"], r["update"], r["window"], item.get("id", r["item"]))] = (item.get("partner", ""), r)
    return out


def compare(a_rows, b_rows, t_range=None, quantities=("share",)):
    rec_a, rec_b = _recording(a_rows, "A"), _recording(b_rows, "B")
    if rec_a != rec_b:
        raise pl.QueryRefused(f"compare refused: different recordings (A: {rec_a}, B: {rec_b})")
    qa = {_share_key(r): r for r in pl.select(a_rows, probe="share", t_range=t_range) if r["quantity"] in quantities}
    qb = {_share_key(r): r for r in pl.select(b_rows, probe="share", t_range=t_range) if r["quantity"] in quantities}
    stretches_a = {(r["t0"], r["t1"]) for r in qa.values()}
    stretches_b = {(r["t0"], r["t1"]) for r in qb.values()}
    pa, pb = _pairs(a_rows, t_range), _pairs(b_rows, t_range)
    if (qa or qb) and not (stretches_a & stretches_b):
        span = lambda s: f"{min(s)[0]:g}-{max(s)[1]:g} s" if s else "none"
        raise pl.QueryRefused(f"compare refused: different times, no common stretch (A: {span(stretches_a)}, "
                              f"B: {span(stretches_b)}; a different stretch length or time base)")
    ma, mb = pl.Means(a_rows), pl.Means(b_rows)
    out = []
    for k in sorted(set(qa) | set(qb), key=lambda k: tuple("" if x is None else x for x in k)):
        ra, rb = qa.get(k), qb.get(k)
        va = ma(ra) if ra else None
        vb = mb(rb) if rb else None
        ref = ra or rb
        if va is not None and vb is not None and abs(va - vb) <= SAME_ABS + SAME_REL * max(abs(va), abs(vb)):
            continue
        out.append(dict(kind=ref["quantity"], solve=pl.solve_label(ref), t0=ref["t0"], t1=ref["t1"],
                        source=ref["source"], unknown=ref["unknown"], A=va if va is not None else float("nan"),
                        B=vb if vb is not None else float("nan"),
                        diff=(vb - va) if va is not None and vb is not None else float("nan"), unit=ref["unit"]))
    kept = 0
    for k in sorted(set(pa) | set(pb), key=lambda k: tuple("" if x is None else x for x in k)):
        a, b = pa.get(k), pb.get(k)
        ref = (a or b)[1]
        if a and b and a[0] == b[0]:
            kept += 1
            continue
        status = "dropped" if not b else "new" if not a else "switched"
        out.append(dict(kind="pair", solve=pl.solve_label(ref), t0=ref["t0"], t1=ref["t1"], source=ref["source"],
                        pair=k[-1], status=status, partner_A=a[0] if a else "", partner_B=b[0] if b else ""))
    return out, kept, rec_a


def query(inputs, options):
    if len(inputs) != 2:
        raise pl.QueryRefused(f"compare takes two inputs, A and B; got {len(inputs)}")
    quantities = ("share", "share_wanted") if options.all_quantities else ("share",)
    out, kept, rec = compare(inputs[0], inputs[1], options.range, quantities)
    notes = [f"recording {rec}; shares are means per node; listed only where A and B differ",
             f"pairs kept (same partner): {kept}; pairs are matched within one level and update"]
    return pl.Table(title="compare A -> B", notes=notes, rows=out,
                    columns=["kind", "solve", "t0", "t1", "source", "unknown", "A", "B", "diff", "unit", "pair",
                             "status", "partner_A", "partner_B"])
