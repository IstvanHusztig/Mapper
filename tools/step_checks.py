"""The checks of a refactor commit, as one command: does this worktree's code still give the same bits?

    python tools/step_checks.py            # run the checks, one line each; exit 0 only if all hold
    python tools/step_checks.py --record   # write the reference files from this commit (no uncommitted source changes)
    python tools/step_checks.py --build-only   # only the Release build of this worktree (dMapper and the tests)

In this order, one at a time: the Release build; the unit tests; the tool tests (the Python tests of tests/, `tool tests`; their output in <run folder>/tool_tests.txt);
the check register (checks/check_register.py: the test sources against checks/tests.register and the instruments' file;
additions only HOLD in a region's worktree and FAIL in the main working tree, any change fails everywhere; the full
listing is <run folder>/check_register.txt; the same line compares what the unit tests and the tool tests ran with the
register's totals, `executed`); the characterization guard and the loop guard against
their reference files (exact hexadecimal doubles); the replays of the captures of tools/local_paths.toml, every window
identical with its capture; the per-term table of the captures marked `terms`, against its reference; the loop closure captures (tools/loop_replay_check.py); and the recordings
marked `step_check` (44_short, livox8) against their manifest, with the count of windows that stopped at the time limit (a
difference with a count above zero depended on the machine's load). The replays go through the gate (tools/run_replay.py's), the full
run has the gate alone.

Whether a change "changes no number" is what this command says, not what its author says. It works on the worktree its
file lies in, so a region agent's branch is checked in its worktree and the main tree again after a merge. The reference
files are shared by all worktrees (<guards>/refs, with the commit they were recorded from)."""
import argparse
import csv
import datetime
import json
import json
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

import kit_lib as kit
import loop_replay_check

GUARDS = [("characterization", "scan-to-map characterization*", "LO_CHARACTERIZATION_OUT", "characterization.txt"),
          ("loop guard", "window loop guard*", "LO_LOOP_GUARD_OUT", "loop_guard.txt")]
failed = []


def say(text):
    print(text, flush=True)


def check(name, ok, detail=""):
    say(f"{name}: {detail}")
    if not ok:
        failed.append(name)


def in_main_tree():
    """True in the main working tree (git-dir equals git-common-dir), False in a linked worktree."""
    a = os.path.realpath(kit.git("rev-parse", "--absolute-git-dir"))
    c = os.path.realpath(os.path.join(str(kit.ROOT), kit.git("rev-parse", "--git-common-dir")))
    return os.path.normcase(a) == os.path.normcase(c)


def register_verdict(code, summary, main_tree, listing=None, message=""):
    """(ok, text) of the `check register` line from the register tool's exit code (design D5): 0 identical; 3 additions
    only, which hold in a region's worktree and fail in the main tree (an unrecorded addition must not linger there);
    1 a change, fails everywhere; 2 unreadable, or no register recorded ("no register: cannot compare"), fails with the
    tool's message (only the orchestrator's --record creates the register)."""
    where = f" (listing: {listing})" if listing else ""
    if code == 0:
        return True, summary
    if code == 3:
        if main_tree:
            return False, f"FAILED, {summary} (unrecorded in the main tree: the orchestrator records){where}"
        return True, f"HOLDS, {summary}{where}"
    if code == 1:
        return False, f"FAILED: {summary}{where}"
    if code == 2:
        if message.strip().startswith("no register"):
            return False, f"FAILED, {message.strip()}{where}"
        return False, f"FAILED, unreadable: {message.strip()}{where}"
    return False, f"FAILED, register tool exit {code}: {message.strip() or summary}{where}"


def parse_register_output(out):
    """(summary line, instruments summary or None) of the register tool's stdout."""
    lines = [l for l in out.splitlines() if l.strip()]
    summary = lines[-1].strip() if lines else ""
    inst = next((l.strip() for l in lines if re.match(r"instruments: (ok|\d+ faults?) \(", l)), None)
    if inst and summary.endswith(inst):
        inst = None
    return summary, inst


DOCTEST_SUMMARY = re.compile(r"test cases:\s*(\d+)\s*\|\s*(\d+)\s*passed\s*\|\s*(\d+)\s*failed\s*\|\s*(\d+)\s*skipped")


def executed_verdict(expected, doctest_text, unittest_text):
    """(ok, text) of the executed counts: what the unit tests and the tool tests actually ran, against the totals the
    register tool derives from the sources (`check_register.py --counts`). doctest's `test cases: N | .. | S skipped`:
    N + S must equal the register's C++ cases and S lie between the cases skipped always and those plus the ones skipped by
    a condition the register cannot evaluate (in Release `skip(loop_cases_skipped)` does not skip, so S is then the first
    number; the range is what the register can promise). unittest's `Ran N tests` must equal the register's Python tests
    and `skipped=K` lie in the same kind of range. A count that is missing is a mismatch. This sees a whole case that does
    not run, not an assertion inside a case."""
    problems, parts = [], []
    programs = DOCTEST_SUMMARY.findall(doctest_text or "")  # one summary per test program, added up
    if not programs:
        problems.append("no doctest 'test cases:' summary")
    else:
        n, skipped = sum(int(p[0]) for p in programs), sum(int(p[3]) for p in programs)
        lo, hi = expected["cpp_skip_always"], expected["cpp_skip_always"] + expected["cpp_skip_maybe"]
        parts.append(f"C++ {n} run + {skipped} skipped = {n + skipped} (register {expected['cpp_cases']}; skipped {lo}..{hi})")
        if n + skipped != expected["cpp_cases"]:
            problems.append(f"C++ cases run + skipped {n + skipped} != register {expected['cpp_cases']}")
        if not lo <= skipped <= hi:
            problems.append(f"C++ skipped {skipped} outside the register's {lo}..{hi}")
    ran = re.search(r"Ran (\d+) tests?", unittest_text or "")
    if ran is None:
        problems.append("no unittest 'Ran N tests' line")
    else:
        n = int(ran.group(1))
        k = re.search(r"skipped=(\d+)", unittest_text)
        k = int(k.group(1)) if k else 0
        lo, hi = expected["py_skip_always"], expected["py_skip_always"] + expected["py_skip_maybe"]
        parts.append(f"python {n} ran, {k} skipped (register {expected['py_runs']}; skipped {lo}..{hi})")
        if n != expected["py_runs"]:
            problems.append(f"python tests ran {n} != register {expected['py_runs']}")
        if not lo <= k <= hi:
            problems.append(f"python skipped {k} outside the register's {lo}..{hi}")
    if problems:
        return False, "executed MISMATCH: " + "; ".join(problems) + (" | " + "; ".join(parts) if parts else "")
    return True, "executed " + "; ".join(parts)


def executed_line(doctest_text, unittest_text):
    """(ok, text): the executed counts against the register tool's totals for this worktree's sources."""
    r = subprocess.run([sys.executable, "-B", str(kit.ROOT / "checks" / "check_register.py"), "--root", str(kit.ROOT), "--counts"],
                       capture_output=True, text=True)
    try:
        expected = json.loads(r.stdout)
    except ValueError:
        return False, "executed NOT MEASURED: the register tool gave no counts: " + (r.stderr.strip() or r.stdout.strip())[:200]
    return executed_verdict(expected, doctest_text, unittest_text)


def register_line(folder, executed=None):
    """Run the register tool in this worktree; (ok, the line's text). Its full listing goes to <folder>/check_register.txt.
    `executed` is (ok, text) of the executed counts, added to the line and failing it when the counts differ."""
    started = time.time()
    r = subprocess.run([sys.executable, "-B", str(kit.ROOT / "checks" / "check_register.py"), "--root", str(kit.ROOT)], capture_output=True, text=True)
    listing = folder / "check_register.txt"
    listing.write_text(r.stdout + ((chr(10) + r.stderr) if r.stderr else ""), encoding="utf-8")
    summary, inst = parse_register_output(r.stdout)
    ok, text = register_verdict(r.returncode, summary, in_main_tree(), None if r.returncode == 0 else listing, r.stderr)
    if executed is not None:
        ok = ok and executed[0]
        text += " | " + executed[1]
    return ok, text + (f" | {inst}" if inst else "") + f" ({time.time() - started:.1f} s)"


def short_run_detail(run_ok, compare_ok, tail, cost, time_limit):
    """The detail of a recording's line: the comparison's last lines, its cost and the windows stopped at the time limit."""
    limit = "time limit: not reported" if time_limit is None else f"time-limit windows {time_limit}"
    if not compare_ok and run_ok and time_limit:
        head = f"DIFFERENT ({time_limit} windows at the time limit: the result depended on the machine's load; run again)"
        return f"{head} | {tail} | {cost}"
    return f"{tail} | {cost} | {limit}"


def run_guard(pattern, variable, out):
    out.unlink(missing_ok=True)
    subprocess.run([str(kit.BIN / "lidar_odometry_tests.exe"), f"-tc={pattern}", "--no-skip"], capture_output=True, text=True, cwd=kit.BIN,
                   env=dict(os.environ, **{variable: str(out)}))
    return out.is_file()


def terms_settings(capture, folder):
    """The capture's settings with log_window_terms on, under a name of this worktree's own (the table files are named
    after it, next to the capture)."""
    text = capture["settings_path"].read_text()
    if "log_window_terms = false" in text:
        text = text.replace("log_window_terms = false", "log_window_terms = true")
    elif "log_window_terms" not in text:
        text = text.replace("[lidar_odometry_debug_info]", "[lidar_odometry_debug_info]\nlog_window_terms = true", 1)
    path = folder / f"{kit.WORKTREE}_terms.toml"
    path.write_text(text)
    return path


TABLE_KINDS = ("window_terms.csv", "window_features.csv")


def table_files(capture_file, settings_path):
    """{kind: the table file a replay with these settings writes next to the capture}."""
    return {kind: Path(capture_file).parent / f"{Path(settings_path).stem}_{kind}" for kind in TABLE_KINDS}


def clear_table_files(made):
    """Removes the tables an earlier replay left next to the capture, so that only this replay's can be compared."""
    for path in made.values():
        Path(path).unlink(missing_ok=True)


def table_windows(path):
    """The number of distinct windows in a table file; None when it is not a readable table with a window column."""
    try:
        with open(path, newline="") as f:
            reader = csv.DictReader(f)
            if not reader.fieldnames or "window" not in reader.fieldnames:
                return None
            return len({r["window"] for r in reader})
    except (OSError, UnicodeDecodeError, csv.Error):
        return None


def same_bytes(a, b):
    """True if the two files hold the same bytes. Not filecmp.cmp: its cache answers from the size and the modification
    time, so a file rewritten with as many bytes within one tick of the clock reads as unchanged."""
    return Path(a).read_bytes() == Path(b).read_bytes()


def term_table_results(replay_exit, made, refs, record, expected_windows):
    """[(kind, ok, text)] of the per-term table check: the replay must have succeeded, and each table must have been
    written by it and hold every window of the capture, before it is recorded or compared with its reference."""
    if replay_exit != 0:
        return [(kind, False, f"NOT CHECKED (replay exit {replay_exit})") for kind in made]
    results = []
    for kind, path in made.items():
        path, ref = Path(path), Path(refs[kind])
        if not path.is_file():
            results.append((kind, False, "NOT WRITTEN"))
            continue
        windows = table_windows(path)
        if windows != expected_windows:
            results.append((kind, False, f"INCOMPLETE ({windows} of {expected_windows} windows)"))
        elif record:
            shutil.copyfile(path, ref)
            results.append((kind, True, "recorded"))
        else:
            same = ref.is_file() and same_bytes(path, ref)
            results.append((kind, same, "IDENTICAL" if same else "DIFFERENT"))
    return results


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--record", action="store_true", help="write the reference files from this commit instead of comparing")
    ap.add_argument("--build-only", action="store_true", help="only build this worktree (Release: dMapper and the tests)")
    args = ap.parse_args()
    paths = kit.load_paths()
    folder, refs = kit.run_folder(paths), paths["guards"] / "refs"
    refs.mkdir(parents=True, exist_ok=True)
    commit = kit.git("rev-parse", "--short", "HEAD")
    dirty = kit.git("status", "--porcelain", "--", "src", "tests", "CMakeLists.txt")
    say(f"step checks: worktree {kit.ROOT}, commit {commit}{' with uncommitted source changes' if dirty else ''}")
    if args.record and dirty:
        sys.exit("--record needs a tree without uncommitted changes in src/, tests/ and CMakeLists.txt")
    recorded = refs / "recorded.json"
    if not args.record and not args.build_only:
        if not recorded.is_file():
            sys.exit(f"no reference files in {refs}: record them from a known-good commit with --record")
        say(f"references: {json.loads(recorded.read_text())}")
    for c in paths["capture"]:
        c["file_path"], c["settings_path"] = paths["guards"] / c["file"], paths["guards"] / c["settings"]

    ok, errors = kit.build(paths)
    check("build", ok, "ok" if ok else "FAILED " + " | ".join(errors))
    if not ok or args.build_only:
        sys.exit(0 if ok else 1)

    runs = [subprocess.run([str(kit.BIN / f"{name}.exe")], capture_output=True, text=True, cwd=kit.BIN) for name in ("lidar_odometry_tests", "gui_panel_tests")]
    doctest_text = "".join(r.stdout + r.stderr for r in runs)
    passed = all(r.returncode == 0 for r in runs)
    counts = " ".join(l.strip() for l in doctest_text.splitlines() if "test cases:" in l)
    check("tests", passed, ("passed " if passed else "FAILED ") + counts)

    started = time.time()
    r = subprocess.run([sys.executable, "-B", "-m", "unittest", "discover", "-s", "tests", "-p", "test_*.py"], capture_output=True, text=True, cwd=kit.ROOT)
    unittest_text = r.stdout + r.stderr
    ran = re.search(r"Ran (\d+) tests?", unittest_text)
    (folder / "tool_tests.txt").write_text(unittest_text, encoding="utf-8")  # a failure names its test there
    check("tool tests", r.returncode == 0 and ran is not None,
          ("passed " if r.returncode == 0 else "FAILED ") + (f"{ran.group(1)} tests" if ran else "no count") + f" ({time.time() - started:.0f} s)")

    ok_register, text = register_line(folder, executed_line(doctest_text, unittest_text))
    check("check register", ok_register, text)

    for name, pattern, variable, ref_name in GUARDS:
        out = folder / ref_name
        if not run_guard(pattern, variable, out):
            check(name, False, "NO OUTPUT")
        elif args.record:
            second = folder / ("second_" + ref_name)
            run_guard(pattern, variable, second)
            same = second.is_file() and same_bytes(out, second)
            if same:
                shutil.copyfile(out, refs / ref_name)
            check(name, same, "recorded (two runs identical)" if same else "NOT RECORDED: two runs differ")
        else:
            same = same_bytes(out, refs / ref_name)
            check(name, same, "IDENTICAL" if same else "DIFFERENT")

    for c in paths["capture"]:
        cost = kit.gated_replay(paths, c["file_path"], c["settings_path"], folder / f"replay_{c['file_path'].parent.name}.log",
                                f"{kit.WORKTREE}:step checks {c['name']}", say)
        line = next((l for l in cost["summary"] if "identical with the capture" in l), "no summary")
        check(f"replay {c['name']}", cost["exit"] == 0 and f"identical with the capture: {c['windows']} of {c['windows']}" in line,
              f"exit {cost['exit']} | {line} | {kit.cost_text(cost)}")
        if not c["terms"]:
            continue
        settings = terms_settings(c, folder)
        made = table_files(c["file_path"], settings)
        clear_table_files(made)
        table_cost = kit.gated_replay(paths, c["file_path"], settings, folder / f"replay_terms_{c['file_path'].parent.name}.log",
                                      f"{kit.WORKTREE}:step checks table {c['name']}", say)
        results = term_table_results(table_cost["exit"], made, {k: refs / f"{c['file_path'].parent.name}_{k}" for k in made},
                                     args.record, c["windows"])
        check(f"term table {c['name']}", all(r[1] for r in results), ", ".join(f"{k} {t}" for k, _, t in results))

    for name, ok_loop, text in loop_replay_check.run(paths, args.record, say):
        check(f"replay {name}", ok_loop, text)

    gate = kit.Gate(paths, say)
    for rec in (r for r in paths["recording"] if r["step_check"]):
        lock = gate.acquire("full", f"{kit.WORKTREE}:step checks {rec['name']}")
        try:
            out = folder / f"run_{rec['name']}"
            shutil.rmtree(out, ignore_errors=True)
            out.mkdir(parents=True)
            cost = kit.run_dmapper([paths["recordings"] / rec["folder"], kit.ROOT / rec["settings"], out / "result"], out / "run.log")
        finally:
            gate.release(lock)
        r = subprocess.run([sys.executable, str(kit.ROOT / "tools/compare_baseline.py"), str(out / "result"), str(kit.ROOT / rec["manifest"])],
                           capture_output=True, text=True)
        last = (r.stdout + r.stderr).strip().splitlines()[-2:]
        log = out / "run.log"
        limit = kit.time_limit_windows(log.read_text(errors="replace")) if log.is_file() else None
        detail = short_run_detail(cost["exit"] == 0, r.returncode == 0, f"exit {cost['exit']} | {' | '.join(last)}", kit.cost_text(cost), limit)
        check(rec["name"], cost["exit"] == 0 and r.returncode == 0, detail)

    if args.record and not failed:
        recorded.write_text(json.dumps({"commit": commit, "date": datetime.date.today().isoformat(), "worktree": str(kit.ROOT)}))
        say(f"references recorded from {commit} in {refs}")
    say("step checks: " + ("ALL HOLD" if not failed else "FAILED: " + ", ".join(failed)))
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
