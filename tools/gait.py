"""Gait reading of a hand-held recording from its raw IMU file (prototype of change passage-stations-and-standing-hold).

  python tools/gait.py detect <recording folder> [--step 0.36] [--from T0 --to T1] [--table]
  python tools/gait.py calibrate <recording folder>::<loop_closure_capture.bin> ... [--min-ratio 0.45]
  python tools/gait.py answer <recording folder> --length 39 [--turn T]

detect: the state every --step seconds: walking (with its step rate), standing, or unknown. Two separate tests, each
on its own evidence (design D1):
  - walking: the vertical acceleration (specific force along the gravity direction, gravity removed) over a span of
    SPECTRUM_SPAN_S has its strongest peak in the step band, the peak stands clear of the spectrum (WALK_CLEAR_MIN), and
    the vertical motion over MOTION_SPAN_S is at least WALK_RMS_MIN;
  - standing: the vertical motion stays under STAND_RMS_MAX over MOTION_SPAN_S and no peak above STAND_CLEAR_MAX; nothing is
    asked of the rotation rate (the sensor may turn on the arm);
  - unknown: everything else.
calibrate: speed against step rate on the windows whose readings say the scans hold the travel (information ratio of
at least --min-ratio, not at rest), from the odometry poses of a loop closure capture; the step model
speed = rate * (L0 + slope * (rate - RATE_REF)) fitted by least squares, and its relative error per recording.
answer: the step model summed over the walking of the way out and of the way back against a known length.

Pure Python with numpy. Times are seconds from the IMU file's first sample unless --unix is given.
"""
import argparse
import sys
from pathlib import Path

import numpy as np

# the detector's constants (to be frozen in experiments/passages/gait/RULE.md)
GRAVITY_SPAN_S = 1.0      # mean of the accelerometer that gives the gravity direction in the body frame
SPECTRUM_SPAN_S = 4.0     # span of the step spectrum
MOTION_SPAN_S = 2.0       # span of the vertical motion's rms
STEP_BAND_HZ = (1.2, 2.6)
REFERENCE_BAND_HZ = (0.3, 6.0)
WALK_CLEAR_MIN = 6.0      # peak power over the mean power of the reference band, for walking
STAND_CLEAR_MAX = 10.0    # and the most a standing reading may show
WALK_RMS_MIN = 0.040      # [g]
STAND_RMS_MAX = 0.035     # [g]
RATE_REF = 1.8            # [Hz] the step model's reference rate
PAD = 2 ** 17             # zero-padded spectrum length (0.004 Hz at 500 Hz)


def load_imu(folder):
    files = sorted(Path(folder).glob("imu*.csv"))
    if not files:
        raise SystemExit(f"{folder}: no imu*.csv")
    d = np.concatenate([np.loadtxt(f, skiprows=1, usecols=(0, 1, 2, 3, 4, 5, 7, 8)) for f in files])
    return dict(t=(d[:, 6] - d[0, 6]) * 1e-9, unix_ns=d[:, 7], gyro=d[:, :3], acc=d[:, 3:6])


def moving_mean(x, n):
    n = max(1, int(n))
    k = np.ones(n) / n
    if x.ndim == 1:
        return np.convolve(x, k, mode="same")
    return np.column_stack([np.convolve(x[:, i], k, mode="same") for i in range(x.shape[1])])


def vertical_acceleration(acc, fs):
    """Specific force along the gravity direction minus 1 g [g]; the direction from a GRAVITY_SPAN_S mean."""
    g = moving_mean(acc, GRAVITY_SPAN_S * fs)
    g /= np.linalg.norm(g, axis=1, keepdims=True)
    return np.sum(acc * g, axis=1) - 1.0


def step_peak(x, fs, pad=PAD):
    """(frequency, clearness) of the strongest peak of x in STEP_BAND_HZ; clearness = its power over the mean power
    in REFERENCE_BAND_HZ."""
    p = np.abs(np.fft.rfft((x - x.mean()) * np.hanning(len(x)), pad)) ** 2
    f = np.fft.rfftfreq(pad, 1.0 / fs)
    band = (f >= STEP_BAND_HZ[0]) & (f <= STEP_BAND_HZ[1])
    ref = (f >= REFERENCE_BAND_HZ[0]) & (f <= REFERENCE_BAND_HZ[1])
    j = int(np.argmax(np.where(band, p, -1.0)))
    mean = p[ref].mean()
    # a true peak: higher than its neighbours and not the band's edge (a stronger motion below or above the band
    # leaks into its edge)
    if not (band[j - 1] and band[j + 1] and p[j] >= p[j - 1] and p[j] >= p[j + 1]):
        return float(f[j]), 0.0
    return float(f[j]), float(p[j] / mean) if mean > 0 else 0.0


def classify(clear, rms):
    if clear >= WALK_CLEAR_MIN and rms >= WALK_RMS_MIN:
        return "walking"
    if rms < STAND_RMS_MAX and clear < STAND_CLEAR_MAX:
        return "standing"
    return "unknown"


def detect(imu, step=0.36, t0=None, t1=None):
    t = imu["t"]
    fs = 1.0 / np.median(np.diff(t))
    av = vertical_acceleration(imu["acc"], fs)
    rate = np.degrees(np.linalg.norm(imu["gyro"], axis=1))
    ns, nm = int(round(SPECTRUM_SPAN_S * fs)), int(round(MOTION_SPAN_S * fs))
    lo = SPECTRUM_SPAN_S / 2 if t0 is None else max(t0, SPECTRUM_SPAN_S / 2)
    hi = t[-1] - SPECTRUM_SPAN_S / 2 if t1 is None else min(t1, t[-1] - SPECTRUM_SPAN_S / 2)
    rows = []
    for c in np.arange(lo, hi, step):
        i = np.searchsorted(t, c - SPECTRUM_SPAN_S / 2)
        j = np.searchsorted(t, c - MOTION_SPAN_S / 2)
        x = av[i:i + ns]
        if len(x) < ns:
            break
        f, clear = step_peak(x, fs)
        rms = float(av[j:j + nm].std())
        state = classify(clear, rms)
        rows.append(dict(t=float(c), unix_ns=float(np.interp(c, t, imu["unix_ns"])), state=state,
                         rate=f if state == "walking" else float("nan"), clear=clear, rms=rms,
                         turn=float(rate[j:j + nm].mean())))
    return rows


def stretches(rows):
    out = []
    for r in rows:
        if out and out[-1]["state"] == r["state"]:
            out[-1]["end"] = r["t"]
            out[-1]["rates"].append(r["rate"])
        else:
            out.append(dict(state=r["state"], begin=r["t"], end=r["t"], rates=[r["rate"]]))
    return out


def cmd_detect(a):
    rows = detect(load_imu(a.recording), a.step, a.t0, a.t1)
    if a.table:
        print("    t  state      rate   clear  rms[g]  turn[deg/s]")
        for r in rows:
            print(f"{r['t']:6.2f}  {r['state']:9s} {r['rate']:5.2f}  {r['clear']:5.1f}  {r['rms']:.4f}  {r['turn']:5.1f}")
    n = len(rows)
    counts = {s: sum(r["state"] == s for r in rows) for s in ("walking", "standing", "unknown")}
    print(f"{a.recording}: {n} readings every {a.step} s; " + ", ".join(f"{s} {c} ({100 * c / max(n, 1):.0f} %)"
                                                                        for s, c in counts.items()))
    print("stretches (begin-end s, state, mean step rate):")
    for s in stretches(rows):
        rates = [x for x in s["rates"] if x == x]
        extra = f" {np.mean(rates):.2f} Hz" if rates else ""
        print(f"  {s['begin']:6.1f}-{s['end']:6.1f}  {s['state']}{extra}")


def node_track(capture_path):
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import loop_graph
    cap = loop_graph.read_capture(capture_path)
    if cap.readings is None:
        raise SystemExit(f"{capture_path}: no window readings (format 1)")
    return cap


def calibration_pairs(recording, capture_path, min_ratio):
    """(step rate, speed) per window whose readings hold the travel and whose gait reading is walking."""
    imu = load_imu(recording)
    rows = detect(imu, 0.1)
    det_t = np.array([r["unix_ns"] for r in rows]) * 1e-9
    cap = node_track(capture_path)
    R = cap.readings
    pairs = []
    for w in range(R["W"]):
        if not R["present"][w] or R["rest"][w] or not (R["ratio"][w] >= min_ratio):
            continue
        a, b = cap.win_first_node[w], cap.win_first_node[w + 1] - 1
        if b <= a:
            continue
        ta, tb = cap.node_unix_ns[a] * 1e-9 if cap.node_unix_ns[a] > 1e12 else cap.node_unix_ns[a], None
        tb = cap.node_unix_ns[b] * 1e-9 if cap.node_unix_ns[b] > 1e12 else cap.node_unix_ns[b]
        dt = tb - ta
        if dt <= 0:
            continue
        move = cap.node_pose[b][:2, 3] - cap.node_pose[a][:2, 3]
        k = np.searchsorted(det_t, 0.5 * (ta + tb))
        if k <= 0 or k >= len(rows):
            continue
        r = rows[k]
        if r["state"] != "walking":
            continue
        pairs.append((r["rate"], float(np.linalg.norm(move) / dt), 0.5 * (ta + tb) - det_t[0] + rows[0]["t"]))
    return pairs


def fit_step_model(pairs):
    rate = np.array([p[0] for p in pairs])
    speed = np.array([p[1] for p in pairs])
    A = np.column_stack([rate, rate * (rate - RATE_REF)])
    (L0, slope), *_ = np.linalg.lstsq(A, speed, rcond=None)
    pred = A @ np.array([L0, slope])
    rel = (speed - pred) / pred
    return float(L0), float(slope), rel


def cmd_calibrate(a):
    allpairs = {}
    for item in a.pairs:
        rec, cap = item.split("::", 1)
        allpairs[item] = calibration_pairs(rec, cap, a.min_ratio)
    flat = [p for v in allpairs.values() for p in v]
    if len(flat) < 20:
        raise SystemExit(f"{len(flat)} windows: too few to fit")
    L0, slope, rel = fit_step_model(flat)
    print(f"step model: speed = rate * ({L0:.3f} + {slope:.3f} * (rate - {RATE_REF})); {len(flat)} windows")
    print(f"  relative error, all: rms {100 * np.sqrt(np.mean(rel ** 2)):.1f} %, median |.| {100 * np.median(np.abs(rel)):.1f} %")
    i = 0
    for item, v in allpairs.items():
        r = rel[i:i + len(v)]
        i += len(v)
        rates = np.array([p[0] for p in v]); speeds = np.array([p[1] for p in v])
        print(f"  {item}: {len(v)} windows, rate {np.median(rates):.2f} Hz (p10-p90 {np.percentile(rates, 10):.2f}-"
              f"{np.percentile(rates, 90):.2f}), speed {np.median(speeds):.2f} m/s, rms error {100 * np.sqrt(np.mean(r ** 2)):.1f} %, "
              f"bias {100 * np.mean(r):+.1f} %")
        # the error of the sum over 10 s stretches, which is what the term carries along a blind stretch
        if a.stretch_s:
            tt = np.array([p[2] for p in v]); errs = []
            for t0 in np.arange(tt.min(), tt.max(), a.stretch_s):
                m = (tt >= t0) & (tt < t0 + a.stretch_s)
                if m.sum() >= 10:
                    pred = (rates[m] * (L0 + slope * (rates[m] - RATE_REF))).sum()
                    errs.append((speeds[m].sum() - pred) / pred)
            if errs:
                errs = np.array(errs)
                print(f"     sum over {a.stretch_s:.0f} s stretches: {len(errs)} stretches, rms {100 * np.sqrt(np.mean(errs ** 2)):.1f} %,"
                      f" largest {100 * np.max(np.abs(errs)):.1f} %")


def cmd_answer(a):
    imu = load_imu(a.recording)
    rows = detect(imu, 0.1)
    walk = [r for r in rows if r["state"] == "walking"]
    if a.turn is None:
        raise SystemExit("--turn (the time of the turning point) is needed")
    for name, part in (("out", [r for r in walk if r["t"] < a.turn]), ("back", [r for r in walk if r["t"] >= a.turn])):
        rates = np.array([r["rate"] for r in part])
        dist = float(np.sum(rates * (a.L0 + a.slope * (rates - RATE_REF))) * 0.1)
        n_unknown = sum(r["state"] == "unknown" and ((r["t"] < a.turn) == (name == "out")) for r in rows)
        print(f"{name}: walking {0.1 * len(part):.1f} s, unknown {0.1 * n_unknown:.1f} s, step model {dist:.1f} m against "
              f"{a.length:.1f} m ({100 * (dist - a.length) / a.length:+.1f} %)")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    d = sub.add_parser("detect")
    d.add_argument("recording")
    d.add_argument("--step", type=float, default=0.36)
    d.add_argument("--from", dest="t0", type=float)
    d.add_argument("--to", dest="t1", type=float)
    d.add_argument("--table", action="store_true")
    c = sub.add_parser("calibrate")
    c.add_argument("pairs", nargs="+", help="<recording folder>::<loop_closure_capture.bin>")
    c.add_argument("--min-ratio", type=float, default=0.45)
    c.add_argument("--stretch-s", type=float, default=10.0)
    w = sub.add_parser("answer")
    w.add_argument("recording")
    w.add_argument("--length", type=float, required=True)
    w.add_argument("--turn", type=float)
    w.add_argument("--L0", type=float, required=True)
    w.add_argument("--slope", type=float, default=0.0)
    a = p.parse_args(argv)
    {"detect": cmd_detect, "calibrate": cmd_calibrate, "answer": cmd_answer}[a.cmd](a)


if __name__ == "__main__":
    main()
