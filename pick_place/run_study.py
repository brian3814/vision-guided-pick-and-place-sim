"""Run a study of the pick-and-place cell (study.py): every candidate of a spec headless, one Isaac
Sim process after another; then the report, ranked and compared with the study's previous run.

    .venv/Scripts/python.exe pick_place/run_study.py plan pick_place/studies/benchmark.toml   # what it would run
    .venv/Scripts/python.exe pick_place/run_study.py run pick_place/studies/benchmark.toml
    .venv/Scripts/python.exe pick_place/run_study.py run pick_place/studies/benchmark.toml --window   # to watch it
    .venv/Scripts/python.exe pick_place/run_study.py report 3 --baseline 2                   # again, from the database

The report goes to results/studies/<name>-<run>.html, and the same content as JSON next to it. The
baseline is the latest finished earlier run of the same study unless --baseline names one (or none).

Exit status: 0; 1 when a candidate, or all of them together, did worse than the baseline; 2 when a
candidate did not finish; 3 for a bad spec or arguments.
"""

import argparse
import datetime
import json
import os
import pathlib
import re
import statistics
import subprocess
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "pick_place"))
import study  # noqa: E402

FATAL = "[Fatal]"     # Kit's log level for an error it cannot go on from
FATAL_CHECK_S = 10    # how often a candidate's log is checked for one
FATAL_GRACE_S = 30    # how long Kit is given to exit by itself after one


def now() -> str:
    return datetime.datetime.now().isoformat(timespec="seconds")


def git_state() -> tuple[str | None, bool | None]:
    """The commit, and whether tracked files differ from it."""
    try:
        commit = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True, check=True).stdout.strip()
        status = subprocess.run(["git", "status", "--porcelain", "--untracked-files=no"], cwd=ROOT, capture_output=True,
                                text=True, check=True).stdout
        return commit, bool(status.strip())
    except (OSError, subprocess.CalledProcessError):
        return None, None


def cell_run_from_log(text: str) -> int | None:
    """run_cell.py's last line names its cell run: '[cell] done: {...} (cell run N)'. Isaac Sim's exit
    code is not reliable, so this line is what says the run finished."""
    found = re.findall(r"^\[cell\] done: .*\(cell run (\d+)\)\s*$", text, re.M)
    return int(found[-1]) if found else None


def run_candidate(candidate: dict, isaac_sim: pathlib.Path, db: str, log_path: pathlib.Path,
                  window: bool = False) -> int | None:
    """One candidate: run_cell.py in its own Isaac Sim process, headless unless the window is asked
    for. Returns its cell run."""
    cmd = ["cmd", "/c", str(isaac_sim / "python.bat"), str(ROOT / "pick_place/run_cell.py"),
           *study.cell_options(candidate), *([] if window else ["--headless"]), "--db", db]
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open("w", encoding="utf-8", errors="replace") as log:
        proc = subprocess.Popen(cmd, cwd=ROOT, env=dict(os.environ, OMNI_KIT_ACCEPT_EULA="YES"), stdout=log,
                                stderr=subprocess.STDOUT)
        while proc.poll() is None:
            time.sleep(FATAL_CHECK_S)
            if FATAL in log_path.read_text(encoding="utf-8", errors="replace"):
                # Kit logged a fatal error and does not always exit after one: once, the renderer ran
                # out of resource descriptors and Kit went on spinning for 25 minutes. End it, and its
                # planning process with it, so the study moves on (the candidate did not finish).
                time.sleep(FATAL_GRACE_S)
                if proc.poll() is None:
                    subprocess.run(["taskkill", "/T", "/F", "/PID", str(proc.pid)], capture_output=True)
                    proc.wait()
                    log.write(f"\n[study] Kit logged a fatal error and did not exit: stopped after {FATAL_GRACE_S} s\n")
    return cell_run_from_log(log_path.read_text(encoding="utf-8", errors="replace"))


def seconds_per_cycle(conn) -> float | None:
    """From the database's earlier batch runs: wall time per cycle, Isaac Sim's start-up included."""
    rates = []
    for started, finished, n in conn.execute("SELECT r.started, r.finished, count(*) FROM cell_runs r JOIN cell_cycles c "
                                             "USING (run_id) WHERE r.finished IS NOT NULL GROUP BY r.run_id"):
        try:
            span = (datetime.datetime.fromisoformat(finished) - datetime.datetime.fromisoformat(started)).total_seconds()
        except (TypeError, ValueError):
            continue
        if n >= 5 and span > 0:
            rates.append(span / n)
    return statistics.median(rates) if rates else None


def write_report(conn, study_run_id: int, baseline: str, out_dir: pathlib.Path) -> tuple[pathlib.Path, dict, str]:
    run = study.load_run(conn, study_run_id)
    base_id = study.resolve_baseline(conn, study_run_id, baseline)
    base = study.load_run(conn, base_id) if base_id is not None else None
    changes, overall = study.compare(run, base) if base is not None else ([], None)
    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / f"{run.spec.name}-{run.id}.html"
    path.write_text(study.render_html(run, base, changes, overall), encoding="utf-8")
    data = study.summary(run, base, changes, overall)
    path.with_suffix(".json").write_text(json.dumps(data, indent=1, ensure_ascii=False), encoding="utf-8")
    return path, data, study.text_summary(run, base, changes, overall)


def exit_status(data: dict) -> int:
    if any(c["status"] != "done" for c in data["candidates"]):
        return 2
    return 1 if data["regressed"] else 0


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):  # labels may be non-ASCII, and stdout is often a log
        sys.stdout.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--db", default="results/pick_place.sqlite")
    parser.add_argument("--out", default="results/studies", help="folder for the reports")
    sub = parser.add_subparsers(dest="command", required=True)
    p_plan = sub.add_parser("plan", help="list the candidates and run_cell.py's options for each; run nothing")
    p_plan.add_argument("spec")
    p_run = sub.add_parser("run", help="run every candidate, then report")
    p_run.add_argument("spec")
    p_run.add_argument("--isaac-sim", default=os.environ.get("ISAAC_SIM_DIR", r"C:\issacsim-6-2"))
    p_run.add_argument("--baseline", default="latest", help="'latest' (default), a study run id, or 'none'")
    p_run.add_argument("--window", action="store_true",
                       help="open Isaac Sim's window for each candidate, to watch it (windowed runs need not repeat headless ones)")
    p_report =sub.add_parser("report", help="write a study run's report again")
    p_report.add_argument("study_run", type=int)
    p_report.add_argument("--baseline", default="latest", help="'latest' (default), a study run id, or 'none'")
    args = parser.parse_args()
    conn = study.connect(ROOT / args.db)
    try:
        return command(args, conn)
    finally:
        conn.close()


def command(args, conn) -> int:
    out_dir = ROOT / args.out
    if args.command == "report":
        try:
            path, data, text = write_report(conn, args.study_run, args.baseline, out_dir)
        except ValueError as e:
            print(e, file=sys.stderr)
            return 3
        print(text)
        print(f"report: {path}")
        return exit_status(data)

    try:
        spec = study.load_spec(args.spec)
    except (OSError, study.SpecError) as e:
        print(f"spec: {e}", file=sys.stderr)
        return 3
    candidates = spec.candidates()
    keys = list(spec.variables)
    if args.command == "plan":
        cycles = sum(c["cycles"] for c in candidates)
        rate = seconds_per_cycle(conn)
        print(f"study {spec.name} (spec {spec.hash()}): {len(candidates)} candidates, {cycles} cycles"
              + (f", about {cycles * rate / 60:.0f} min at {rate:.0f} s a cycle (earlier runs)" if rate else ""))
        for i, c in enumerate(candidates, 1):
            print(f"  {i}. {study.label(c, keys)}\n     run_cell.py {' '.join(study.cell_options(c))}")
        return 0

    if args.baseline not in ("latest", "none") and not args.baseline.isdigit():
        print(f"--baseline {args.baseline!r}: 'latest', a study run id, or 'none'", file=sys.stderr)
        return 3
    commit, dirty = git_state()
    run_id = study.start_run(conn, spec, commit, dirty, now())
    print(f"study {spec.name}, run {run_id}: {len(candidates)} candidates"
          + (", with Isaac Sim's window" if args.window else "")
          + (" (tracked files differ from the commit)" if dirty else ""), flush=True)
    for i, c in enumerate(candidates, 1):
        log_path = ROOT / f"results/logs/study_{spec.name}_{run_id}_{i}.log"
        t0 = time.perf_counter()
        cell_run = run_candidate(c, pathlib.Path(args.isaac_sim), args.db, log_path, window=args.window)
        if cell_run is not None:
            row = conn.execute("SELECT gripper, object FROM cell_runs WHERE run_id=?", (cell_run,)).fetchone()
            if row is None or (row["gripper"], row["object"]) != (c["gripper"], c["object"]):
                print(f"  cell run {cell_run} is not this candidate's ({row and tuple(row)}); counted as not finished")
                cell_run = None
        wall = time.perf_counter() - t0
        study.record_item(conn, run_id, i, c, cell_run, str(log_path.relative_to(ROOT)), wall)
        result = "did not finish" if cell_run is None else (
            f"placed {conn.execute('SELECT count(*) FROM cell_cycles WHERE run_id=? AND outcome=?', (cell_run, 'placed')).fetchone()[0]}"
            f"/{conn.execute('SELECT count(*) FROM cell_cycles WHERE run_id=?', (cell_run,)).fetchone()[0]}")
        print(f"  [{i}/{len(candidates)}] {study.label(c, keys)}: {result} ({wall:.0f} s)", flush=True)
    study.finish_run(conn, run_id, now())

    path, data, text = write_report(conn, run_id, args.baseline, out_dir)
    print(text)
    print(f"report: {path}")
    return exit_status(data)


if __name__ == "__main__":
    sys.exit(main())
