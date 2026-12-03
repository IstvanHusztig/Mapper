"""partner_switch: the pairs whose counterpart changed since the previous update of the same level (design D8).

Stateful: it keeps the previous update's partners per producer, run, stage and level; a new level starts afresh
(patches are rebuilt per level, so identities don't carry across levels). One row per switched pair, at its node's
time: item 'id=<pair>|from=<old counterpart>|to=<new counterpart>', source its class, quantity 'weight' (its weight
now; nan weights give quantity 'switched' with value 1). Many rows: give a range.
"""
import math

import probe_lib as pl

NAME = "partner_switch"
READS = ["snapshot"]
MANY_ROWS = True


class Probe:
    def __init__(self):
        self.previous = {}

    def probe(self, snapshot, wanted):
        key = (snapshot.producer, snapshot.run, snapshot.stage, snapshot.solve.get("level"))
        now = {}
        for s in snapshot.sources:
            for it in s.items:
                if it.partner:
                    now[it.id] = (it.partner, it.weight, s.name, it.node)
        before = self.previous.get(key)
        self.previous = {k: v for k, v in self.previous.items() if k[:3] != key[:3]}
        self.previous[key] = now
        if before is None:
            return []
        rows = []
        for pid, (partner, weight, source, node) in now.items():
            if pid not in before or before[pid][0] == partner:
                continue
            t = float(snapshot.times[node])
            if wanted.t_range is not None and not (wanted.t_range[0] <= t <= wanted.t_range[1]):
                continue
            item = pl.item_text(id=pid, **{"from": before[pid][0]}, to=partner)
            if math.isfinite(weight):
                rows.append(dict(t0=t, t1=t, source=source, item=item, unknown="", quantity="weight", value=float(weight),
                                 unit="1"))
            else:
                rows.append(dict(t0=t, t1=t, source=source, item=item, unknown="", quantity="switched", value=1.0,
                                 unit="1"))
        rows.sort(key=lambda r: (r["t0"], r["item"]))
        return rows
