"""fight: where sources pull a stretch in opposite directions (design D8), from the share probe's rows.

Per solve, stretch and unknown, from the shares of the applied move: the largest positive source and the largest
negative one with their shares, the net (all shares' sum, the applied move) and fight = min(|pos|, |neg|) / max(|net|,
floor), floor 1 mm for a move and 0.01 deg for a turn per node (probe_lib.unit_floor). A stretch is listed only where
both a positive and a negative share exceed the floor (per node): where the sources agree there is no row.
"""
import probe_lib as pl

NAME = "fight"
READS = ["share"]


def probe(snapshot, wanted):
    return pl.fight_rows(wanted.rows["share"])
