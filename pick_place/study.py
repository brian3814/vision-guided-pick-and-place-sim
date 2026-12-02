"""Studies of the pick-and-place cell: a spec file names the settings to try, every combination of
them is one candidate, each candidate is one run of run_cell.py, and the results are ranked and
compared with an earlier run of the same study. run_study.py is the command line; this module is
the spec, the storage and the analysis, standard library only.

A spec is a TOML file:

    name = "benchmark"
    description = "..."          # optional
    [fixed]                      # the same for every candidate
    gripper = "robotiq_2f_140"
    seed = 1
    cycles = 10
    [variables]                  # every combination of these is a candidate
    object = ["toy_block_6MPL7NVFVU", "mug_A07RDPW843"]
    perception = ["truth", "camera"]

The keys are run_cell.py's options, spelt with underscores (OPTIONS). gripper, object, seed and
cycles must be given, in either table, so that a spec says everything that decides its results.

Each cycle's start pose is seeded by the seed and the cycle's index, so a later run of the study
meets the same start poses, and the comparison goes cycle by cycle (paired). With the pose from the
simulation, the same settings give the same outcome in every cycle; with the camera, a few cycles
in fifty come out differently from one run to the next (runs 7-11 and 22-26 in
results/pick_place.sqlite). So a cycle that changed is not by itself a regression: compare() calls
a candidate worse only when the changes lean one way more than chance would explain.

Tables, in the cell's results database next to cell_runs and cell_cycles:
  study_runs   one row per run of a study: the spec, its hash, the git commit, times
  study_items  one row per candidate: its settings, the cell run that ran them, whether it finished
"""

import dataclasses
import hashlib
import html
import itertools
import json
import math
import sqlite3
import statistics
import tomllib

import cell_db

# spec key: (run_cell.py option, type). A bool is a flag, given when the value is true, except
# slip_correction, whose flag turns it off.
OPTIONS = {
    "gripper": ("--gripper", str),
    "object": ("--object", str),
    "seed": ("--seed", int),
    "cycles": ("--cycles", int),
    "start_cycle": ("--start-cycle", int),
    "max_yaw_deg": ("--max-yaw-deg", float),
    "jitter_m": ("--jitter-m", float),
    "speed": ("--speed", float),
    "perception": ("--perception", str),
    "depth_noise": ("--depth-noise", str),
    "handeye": ("--handeye", str),
    "slip_correction": ("--no-slip-correction", bool),
    "look_first": ("--look-first", bool),
    "arm_window": ("--arm-window", str),  # forward (the default) or full: the planner's joint ranges
    "grasp_order": ("--grasp-order", str),  # planner (the default) or wrist: which robust grasp is taken
    "policy": ("--policy", str),  # planned, replay:<folder> or a policy server's url (policy.py)
    "record": ("--record", str),  # a folder for the cycles as episodes (recorder.py)
    "record_hz": ("--record-hz", float),
}
REQUIRED = ("gripper", "object", "seed", "cycles")
PERCEPTION = ("truth", "camera", "ros", "blind")

SCHEMA = """
CREATE TABLE IF NOT EXISTS study_runs (
    study_run_id INTEGER PRIMARY KEY AUTOINCREMENT,
    name TEXT NOT NULL, spec TEXT NOT NULL, spec_hash TEXT NOT NULL,
    git_commit TEXT, git_dirty INTEGER,
    started TEXT, finished TEXT
);
CREATE TABLE IF NOT EXISTS study_items (
    study_run_id INTEGER NOT NULL, item INTEGER NOT NULL,
    candidate TEXT NOT NULL, cell_run_id INTEGER, status TEXT NOT NULL, log TEXT, wall_s REAL,
    PRIMARY KEY (study_run_id, item)
);
"""

Z95 = 1.959964  # two-sided 95%
ALPHA = 0.05

# A camera estimate this far off (ADD-S: mean distance from each estimated model point to the nearest
# true one, so a symmetric object's indistinguishable poses count as right) is called wrong. Placed
# cycles of the camera batches up to 2026-11-28 were all within 1.4 mm, and the place tolerance is
# 20 mm; so 5 mm is well clear of both.
POSE_OFF_MM = 5.0

# Why a cycle failed, for the report: what the pose came from, and whether it was right.
CAUSES = {
    "not_found": "camera found no object",
    "pose_off": f"camera's pose off (ADD-S > {POSE_OFF_MM:g} mm)",
    "no_pose": "no pose (blind: nominal pose)",
    "after_good_pose": "after a right pose: the grasp, the hold or the motion",
}


class SpecError(ValueError):
    pass


# --- the spec ---------------------------------------------------------------------------------

@dataclasses.dataclass(frozen=True)
class Spec:
    name: str
    description: str
    fixed: dict
    variables: dict  # key -> list of values, in the file's order

    def candidates(self) -> list[dict]:
        """Every combination of the variables, each with the fixed settings; the first variable
        changes slowest."""
        keys = list(self.variables)
        return [dict(self.fixed, **dict(zip(keys, values)))
                for values in itertools.product(*(self.variables[k] for k in keys))]

    def as_dict(self) -> dict:
        return {"name": self.name, "description": self.description, "fixed": self.fixed, "variables": self.variables}

    def to_json(self) -> str:
        """As stored: in the file's order, which is the order of the candidates and their labels."""
        return json.dumps(self.as_dict(), ensure_ascii=False)

    def hash(self) -> str:
        """The same for the same settings, whatever order the file gives the keys in."""
        canonical = json.dumps(self.as_dict(), sort_keys=True, ensure_ascii=False)
        return hashlib.sha256(canonical.encode("utf-8")).hexdigest()[:12]


def load_spec(path) -> Spec:
    with open(path, "rb") as f:
        try:
            data = tomllib.load(f)
        except tomllib.TOMLDecodeError as e:
            raise SpecError(f"{path}: {e}") from None
    return parse_spec(data)


def parse_spec(data: dict) -> Spec:
    unknown = set(data) - {"name", "description", "fixed", "variables"}
    if unknown:
        raise SpecError(f"unknown top-level keys: {', '.join(sorted(unknown))}")
    name = data.get("name")
    if not isinstance(name, str) or not name.strip():
        raise SpecError("name: give the study a name")
    if not all(c.isalnum() or c in "-_" for c in name):
        raise SpecError(f"name {name!r}: letters, digits, - and _ only (it names the report's files)")
    description = data.get("description", "")
    if not isinstance(description, str):
        raise SpecError("description: a string")
    fixed = {k: _value(k, v) for k, v in _table(data, "fixed").items()}
    variables = {}
    for k, values in _table(data, "variables").items():
        if not isinstance(values, list) or not values:
            raise SpecError(f"variables.{k}: a non-empty list of values")
        if k in fixed:
            raise SpecError(f"{k}: in both fixed and variables")
        variables[k] = [_value(k, v) for v in values]
        if len(set(map(json.dumps, variables[k]))) != len(values):
            raise SpecError(f"variables.{k}: a value is given twice")
    missing = [k for k in REQUIRED if k not in fixed and k not in variables]
    if missing:
        raise SpecError(f"missing: {', '.join(missing)} (give each in fixed or variables)")
    return Spec(name, description, fixed, variables)


def _table(data: dict, key: str) -> dict:
    table = data.get(key, {})
    if not isinstance(table, dict):
        raise SpecError(f"{key}: a table, [{key}]")
    return table


def _value(key: str, value):
    if key not in OPTIONS:
        raise SpecError(f"{key}: not a setting; the settings are {', '.join(OPTIONS)}")
    kind = OPTIONS[key][1]
    if kind is bool:
        if not isinstance(value, bool):
            raise SpecError(f"{key}: true or false, not {value!r}")
        return value
    if isinstance(value, bool) or not isinstance(value, (str, int, float)):
        raise SpecError(f"{key}: {value!r} is not a {kind.__name__}")
    if kind is int and not isinstance(value, int):
        raise SpecError(f"{key}: {value!r} is not a whole number")
    if kind is float and isinstance(value, str):
        raise SpecError(f"{key}: {value!r} is not a number")
    value = kind(value)
    if key == "cycles" and value < 1:
        raise SpecError("cycles: at least 1")
    if key == "perception" and value not in PERCEPTION:
        raise SpecError(f"perception: one of {', '.join(PERCEPTION)}, not {value!r}")
    return value


def cell_options(candidate: dict) -> list[str]:
    """run_cell.py's options for a candidate (without --headless and --db)."""
    out = []
    for key, value in candidate.items():
        flag, kind = OPTIONS[key]
        if kind is bool:
            if value != (key == "slip_correction"):  # slip_correction: the flag is for false
                out.append(flag)
        else:
            out += [flag, str(value)]
    return out


def label(candidate: dict, keys) -> str:
    return ", ".join(f"{k}={candidate[k]}" for k in keys) or "(one candidate)"


def short_label(candidate: dict, keys) -> str:
    """The values only, for a column headed by the keys (column_title)."""
    return " · ".join(str(candidate[k]) for k in keys) or "(one candidate)"


def column_title(keys) -> str:
    return " · ".join(keys) or "Candidate"


def _cycles(n: int) -> str:
    return f"{n} cycle{'' if n == 1 else 's'}"


# --- storage ----------------------------------------------------------------------------------

def connect(path) -> sqlite3.Connection:
    conn = cell_db.connect(str(path))
    conn.executescript(SCHEMA)
    conn.commit()
    return conn


def start_run(conn, spec: Spec, git_commit: str | None, git_dirty: bool | None, now: str) -> int:
    cur = conn.execute("INSERT INTO study_runs (name, spec, spec_hash, git_commit, git_dirty, started) VALUES (?,?,?,?,?,?)",
                       (spec.name, spec.to_json(), spec.hash(), git_commit, None if git_dirty is None else int(git_dirty), now))
    conn.commit()
    return cur.lastrowid


def record_item(conn, study_run_id: int, item: int, candidate: dict, cell_run_id: int | None,
                log: str | None = None, wall_s: float | None = None) -> None:
    """A candidate's run: done when it gave a cell run, otherwise it did not finish."""
    conn.execute("INSERT OR REPLACE INTO study_items VALUES (?,?,?,?,?,?,?)",
                 (study_run_id, item, json.dumps(candidate, sort_keys=True), cell_run_id,
                  "done" if cell_run_id is not None else "did_not_finish", log, wall_s))
    conn.commit()


def finish_run(conn, study_run_id: int, now: str) -> None:
    conn.execute("UPDATE study_runs SET finished=? WHERE study_run_id=?", (now, study_run_id))
    conn.commit()


def resolve_baseline(conn, study_run_id: int, which: str) -> int | None:
    """'none', 'latest' (the latest finished earlier run of the same study, if any), or a run id."""
    if which == "none":
        return None
    if which == "latest":
        row = conn.execute("SELECT max(b.study_run_id) FROM study_runs b, study_runs r WHERE r.study_run_id=? "
                           "AND b.name=r.name AND b.study_run_id<r.study_run_id AND b.finished IS NOT NULL",
                           (study_run_id,)).fetchone()
        return row[0]
    if not which.isdigit() or conn.execute("SELECT 1 FROM study_runs WHERE study_run_id=?", (int(which),)).fetchone() is None:
        raise ValueError(f"baseline {which!r}: no such study run")
    return int(which)


# --- statistics -------------------------------------------------------------------------------

def wilson(successes: int, n: int, z: float = Z95) -> tuple[float, float]:
    """The Wilson score interval for a proportion; (0, 1) when there is nothing to go on."""
    if n == 0:
        return 0.0, 1.0
    p = successes / n
    denominator = 1 + z * z / n
    centre = (p + z * z / (2 * n)) / denominator
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / denominator
    return max(0.0, centre - half), min(1.0, centre + half)


def mcnemar_p(b: int, c: int) -> float:
    """Exact two-sided McNemar test: the chance of changes leaning at least this much one way, if
    either way were equally likely. b, c: the cycles that changed one way and the other."""
    n = b + c
    if n == 0:
        return 1.0
    tail = sum(math.comb(n, k) for k in range(min(b, c) + 1)) / 2 ** n
    return min(1.0, 2 * tail)


def _median(values) -> float | None:
    values = [v for v in values if v is not None]
    return statistics.median(values) if values else None


# --- analysis ---------------------------------------------------------------------------------

@dataclasses.dataclass
class Candidate:
    item: int
    settings: dict
    status: str
    cell_run_id: int | None
    log: str | None
    outcomes: dict  # cycle index -> outcome
    cycles: list  # cell_cycles rows

    @property
    def n(self) -> int:
        return len(self.outcomes)

    @property
    def placed(self) -> int:
        return sum(1 for o in self.outcomes.values() if o == "placed")

    @property
    def rate(self) -> float | None:
        return self.placed / self.n if self.n else None

    @property
    def interval(self) -> tuple[float, float]:
        return wilson(self.placed, self.n)

    def failures(self) -> dict[str, int]:
        counts: dict[str, int] = {}
        for o in self.outcomes.values():
            if o != "placed":
                counts[o] = counts.get(o, 0) + 1
        return dict(sorted(counts.items()))

    def median(self, column: str) -> float | None:
        return _median(c[column] for c in self.cycles if c["outcome"] == "placed")

    @property
    def perception(self) -> str:
        return self.settings.get("perception", "truth")

    @property
    def uses_camera(self) -> bool:
        return self.perception in ("camera", "ros")

    def vision(self) -> dict | None:
        """The camera's pose estimates over all cycles (placed or not), against the true pose at the
        moment of the image; None for candidates without the camera."""
        if not self.uses_camera:
            return None
        found = [c for c in self.cycles if c["est_centre_mm"] is not None]

        def stats(column: str) -> tuple[float | None, float | None]:
            values = [c[column] for c in found if c[column] is not None]
            return (statistics.median(values), max(values)) if values else (None, None)

        return {"cycles": self.n, "found": len(found), "centre_mm": stats("est_centre_mm"), "rotation_deg": stats("est_rot_deg"),
                "adds_mm": stats("est_adds_mm"), "look_s": stats("look_s")[0], "compute_s": stats("perception_wall_s")[0]}

    def causes(self) -> list[tuple[int, str, str]]:
        """Each failed cycle: (cycle, outcome, cause), the cause a key of CAUSES. Without the camera
        the pose was exact (from the simulation) or absent (blind)."""
        out = []
        for c in self.cycles:
            if c["outcome"] == "placed":
                continue
            if self.perception == "blind":
                cause = "no_pose"
            elif not self.uses_camera:
                cause = "after_good_pose"
            elif c["outcome"] == "not_found" or c["est_adds_mm"] is None:
                cause = "not_found"
            elif c["est_adds_mm"] > POSE_OFF_MM:
                cause = "pose_off"
            else:
                cause = "after_good_pose"
            out.append((c["cycle"], c["outcome"], cause))
        return out


@dataclasses.dataclass
class StudyRun:
    row: dict
    spec: Spec
    candidates: list[Candidate]
    isaac_sim_versions: list[str]

    @property
    def id(self) -> int:
        return self.row["study_run_id"]

    def key(self, candidate: Candidate) -> str:
        return json.dumps(candidate.settings, sort_keys=True)


def load_run(conn, study_run_id: int) -> StudyRun:
    row = conn.execute("SELECT * FROM study_runs WHERE study_run_id=?", (study_run_id,)).fetchone()
    if row is None:
        raise ValueError(f"no study run {study_run_id}")
    spec = parse_spec(json.loads(row["spec"]))
    candidates, versions = [], set()
    for it in conn.execute("SELECT * FROM study_items WHERE study_run_id=? ORDER BY item", (study_run_id,)):
        cycles = []
        if it["cell_run_id"] is not None:
            cycles = conn.execute("SELECT * FROM cell_cycles WHERE run_id=? ORDER BY cycle", (it["cell_run_id"],)).fetchall()
            v = conn.execute("SELECT isaac_sim_version FROM cell_runs WHERE run_id=?", (it["cell_run_id"],)).fetchone()
            if v and v[0]:
                versions.add(v[0])
        candidates.append(Candidate(it["item"], json.loads(it["candidate"]), it["status"], it["cell_run_id"], it["log"],
                                    {c["cycle"]: c["outcome"] for c in cycles}, cycles))
    return StudyRun(dict(row), spec, candidates, sorted(versions))


def rank(run: StudyRun) -> list[tuple[Candidate, str]]:
    """Finished candidates, best first: by the share placed, then by the median cycle time. Each
    with how it stands against the best: 'best', 'tied' (the intervals overlap: these runs cannot
    tell them apart) or 'lower'."""
    def order(c: Candidate) -> tuple:
        cycle_s = c.median("cycle_s")
        return -c.placed / c.n, math.inf if cycle_s is None else cycle_s, c.item

    done = sorted((c for c in run.candidates if c.n), key=order)
    if not done:
        return []
    best_low = done[0].interval[0]
    return [(c, "best" if i == 0 else "tied" if c.interval[1] >= best_low else "lower") for i, c in enumerate(done)]


@dataclasses.dataclass
class Change:
    settings: dict
    paired: int  # cycles in both runs
    worse: list  # (cycle, baseline outcome, new outcome): placed before, not now
    better: list  # not placed before, placed now
    other: list  # failed both times, differently
    p: float
    verdict: str  # 'worse', 'better', 'changed', 'same'
    cycle_s_delta: float | None  # median over placed cycles, new minus baseline


def _verdict(b: int, c: int, p: float) -> str:
    if b + c == 0:
        return "same"
    if p < ALPHA:
        return "worse" if b > c else "better"
    return "changed"


def compare(new: StudyRun, base: StudyRun) -> tuple[list[Change], Change | None]:
    """Each candidate of the new run that the baseline also ran, cycle by cycle; and all of them
    together. A verdict of worse or better needs the exact McNemar test at the 5% level; 'changed'
    means some cycles changed but not enough to say which way."""
    base_by_key = {base.key(c): c for c in base.candidates if c.n}
    changes = []
    for cand in new.candidates:
        old = base_by_key.get(new.key(cand))
        if old is None or not cand.n:
            continue
        both = sorted(set(cand.outcomes) & set(old.outcomes))
        worse = [(i, old.outcomes[i], cand.outcomes[i]) for i in both if old.outcomes[i] == "placed" != cand.outcomes[i]]
        better = [(i, old.outcomes[i], cand.outcomes[i]) for i in both if old.outcomes[i] != "placed" == cand.outcomes[i]]
        other = [(i, old.outcomes[i], cand.outcomes[i]) for i in both
                 if "placed" not in (old.outcomes[i], cand.outcomes[i]) and old.outcomes[i] != cand.outcomes[i]]
        p = mcnemar_p(len(worse), len(better))
        a, b = cand.median("cycle_s"), old.median("cycle_s")
        changes.append(Change(cand.settings, len(both), worse, better, other, p, _verdict(len(worse), len(better), p),
                              None if a is None or b is None else a - b))
    if not changes:
        return [], None
    w = sum(len(c.worse) for c in changes)
    b = sum(len(c.better) for c in changes)
    p = mcnemar_p(w, b)
    overall = Change({}, sum(c.paired for c in changes), [x for c in changes for x in c.worse],
                     [x for c in changes for x in c.better], [x for c in changes for x in c.other], p, _verdict(w, b, p), None)
    return changes, overall


def regressed(changes: list[Change], overall: Change | None) -> bool:
    return any(c.verdict == "worse" for c in changes) or (overall is not None and overall.verdict == "worse")


# --- reports ----------------------------------------------------------------------------------

def _pct(x: float | None) -> str:
    return "–" if x is None else f"{100 * x:.0f}%"


def _num(x: float | None, scale: float = 1.0, digits: int = 1, sign: bool = False) -> str:
    return "–" if x is None else f"{x * scale:{'+' if sign else ''}.{digits}f}"


def summary(run: StudyRun, base: StudyRun | None, changes: list[Change], overall: Change | None) -> dict:
    """The report's content as plain data (written next to the HTML as JSON)."""
    ranked = rank(run)
    return {
        "study_run": run.id, "name": run.spec.name, "spec_hash": run.row["spec_hash"],
        "git_commit": run.row["git_commit"], "git_dirty": None if run.row["git_dirty"] is None else bool(run.row["git_dirty"]),
        "started": run.row["started"], "finished": run.row["finished"], "isaac_sim": run.isaac_sim_versions,
        "candidates": [{"settings": c.settings, "cell_run": c.cell_run_id, "status": c.status, "cycles": c.n,
                        "placed": c.placed, "interval95": list(c.interval) if c.n else None, "failures": c.failures(),
                        "median_cycle_s": c.median("cycle_s"), "median_place_error_m": c.median("place_error_m"),
                        "standing": next((s for r, s in ranked if r is c), None), "vision": c.vision(),
                        "failed_cycles": [{"cycle": i, "outcome": o, "cause": cause} for i, o, cause in c.causes()]}
                       for c in run.candidates],
        "causes": cause_totals(run),
        "baseline": None if base is None else {
            "study_run": base.id, "spec_hash": base.row["spec_hash"], "git_commit": base.row["git_commit"],
            "overall": None if overall is None else {"verdict": overall.verdict, "paired": overall.paired,
                                                     "worse": len(overall.worse), "better": len(overall.better), "p": overall.p},
            "candidates": [{"settings": c.settings, "verdict": c.verdict, "paired": c.paired, "p": c.p,
                            "worse": c.worse, "better": c.better, "other": c.other, "median_cycle_s_delta": c.cycle_s_delta}
                           for c in changes]},
        "regressed": regressed(changes, overall),
    }


def cause_totals(run: StudyRun) -> dict[str, dict[str, int]]:
    """Failed cycles by pose source and cause: {perception: {cause: count}}."""
    totals: dict[str, dict[str, int]] = {}
    for c in run.candidates:
        for _, _, cause in c.causes():
            by = totals.setdefault(c.perception, {})
            by[cause] = by.get(cause, 0) + 1
    return totals


def text_summary(run: StudyRun, base: StudyRun | None, changes: list[Change], overall: Change | None) -> str:
    keys = list(run.spec.variables)
    lines = [f"study {run.spec.name}, run {run.id}: {sum(1 for c in run.candidates if c.status == 'done')}/"
             f"{len(run.candidates)} candidates finished"]
    for i, (c, standing) in enumerate(rank(run), 1):
        lo, hi = c.interval
        lines.append(f"  {i}. {label(c.settings, keys)}: placed {c.placed}/{c.n} ({_pct(c.rate)}, 95% {_pct(lo)}-{_pct(hi)})"
                     f"{'' if standing == 'best' else ', ' + standing}")
    for c in run.candidates:
        if c.status != "done":
            lines.append(f"  did not finish: {label(c.settings, keys)} (see {c.log})")
    for perception, by in cause_totals(run).items():
        lines.append(f"failed cycles, pose from {perception}: "
                     + ", ".join(f"{n} {CAUSES[cause]}" for cause, n in sorted(by.items(), key=lambda kv: -kv[1])))
    if base is None:
        lines.append("no baseline")
    elif overall is None:
        lines.append(f"baseline run {base.id}: no candidate in common")
    else:
        lines.append(f"against run {base.id}: {overall.verdict} ({_cycles(len(overall.worse))} worse, {len(overall.better)} better "
                     f"of {overall.paired}, p={overall.p:.2g})")
        lines += [f"  {c.verdict}: {label(c.settings, keys)} ({len(c.worse)} worse, {len(c.better)} better, p={c.p:.2g})"
                  for c in changes if c.verdict in ("worse", "better")]
    return "\n".join(lines)


_CSS = """
:root { --bg:#f6f7f7; --fg:#1b2221; --muted:#5d6a68; --line:#d7dedc; --surface:#fff; --bad:#b3261e; --good:#1d7a3e; --warn:#9a6700; --bar:#0d7a73; }
@media (prefers-color-scheme: dark) { :root { --bg:#121817; --fg:#e3ebe9; --muted:#9aaba8; --line:#2c3a38; --surface:#192322; --bad:#f2867e; --good:#68d391; --warn:#e0b252; --bar:#4fc7bd; } }
* { box-sizing: border-box; }
body { margin:0; background:var(--bg); color:var(--fg); font:14px/1.6 system-ui, -apple-system, "Segoe UI", "Noto Sans TC", sans-serif; }
main { max-width:1280px; margin:0 auto; padding:28px 16px 60px; }
h1 { font-size:24px; margin:0 0 4px; } h2 { font-size:18px; margin:32px 0 8px; }
.meta { color:var(--muted); font-size:13px; } code { font:12.5px ui-monospace, Consolas, monospace; }
.box { overflow-x:auto; background:var(--surface); border:1px solid var(--line); border-radius:8px; }
table { border-collapse:collapse; width:100%; } th, td { text-align:left; padding:7px 10px; border-bottom:1px solid var(--line); vertical-align:top; }
th { font-size:12px; color:var(--muted); font-weight:600; white-space:nowrap; } tr:last-child td { border-bottom:0; }
td.n { font-variant-numeric:tabular-nums; white-space:nowrap; }
.ci { position:relative; width:110px; height:10px; background:var(--line); border-radius:3px; }
.ci span { position:absolute; top:0; bottom:0; background:var(--bar); opacity:.45; border-radius:3px; }
.ci i { position:absolute; top:-2px; bottom:-2px; width:2px; background:var(--bar); }
.worse { color:var(--bad); font-weight:600; } .better { color:var(--good); font-weight:600; } .changed { color:var(--warn); } .lower { color:var(--muted); }
.verdict { font-size:16px; padding:10px 14px; border-left:4px solid currentColor; background:var(--surface); border-radius:0 8px 8px 0; }
pre { background:var(--surface); border:1px solid var(--line); border-radius:8px; padding:10px 12px; overflow-x:auto; }
"""


def render_html(run: StudyRun, base: StudyRun | None, changes: list[Change], overall: Change | None) -> str:
    e = html.escape
    keys = list(run.spec.variables)
    r = run.row
    out = [f"<!doctype html><html lang='en'><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
           f"<title>{e(run.spec.name)} · study run {run.id}</title><style>{_CSS}</style></head><body><main>",
           f"<h1>{e(run.spec.name)} <span class='meta'>study run {run.id}</span></h1>"]
    if run.spec.description:
        out.append(f"<p>{e(run.spec.description)}</p>")
    dirty = {None: "", 0: "", 1: " (with uncommitted changes)"}[r["git_dirty"]]
    out.append(f"<p class='meta'>spec <code>{e(r['spec_hash'])}</code> · commit <code>{e((r['git_commit'] or '?')[:10])}</code>{dirty}"
               f" · {e(r['started'] or '')} to {e(r['finished'] or 'not finished')} · Isaac Sim {e(', '.join(run.isaac_sim_versions) or '?')}"
               f"<br>the same for every candidate: {e(label(run.spec.fixed, run.spec.fixed))}</p>")

    if base is not None:
        if overall is None:
            out.append(f"<p class='verdict'>Baseline: study run {base.id}, no candidate in common.</p>")
        else:
            words = {"worse": "worse than", "better": "better than", "changed": "some cycles changed against", "same": "the same as"}
            out.append(f"<p class='verdict {overall.verdict}'>{e(words[overall.verdict])} study run {base.id}: "
                       f"{_cycles(len(overall.worse))} placed before and not now, {len(overall.better)} the other way, "
                       f"of {overall.paired} paired cycles (p = {overall.p:.2g})</p>")

    out += ["<h2>Candidates, best first</h2>",
            "<p class='meta'>Placed: the share of cycles that ended with the object on the place spot, with its 95% interval "
            "(Wilson). <i>Tied</i>: its interval overlaps the best one's, so these runs cannot tell the two apart. Medians are over "
            "placed cycles.</p>",
            f"<div class='box'><table><tr><th>#</th><th>{e(column_title(keys))}</th><th>Placed</th><th>95% interval</th><th></th><th>Failures</th>"
            "<th>Cycle s</th><th>Place error mm</th><th>Against the best</th>"
            + ("<th>Against the baseline</th>" if base is not None else "") + "</tr>"]
    change_by_key = {json.dumps(c.settings, sort_keys=True): c for c in changes}
    for i, (c, standing) in enumerate(rank(run), 1):
        lo, hi = c.interval
        ch = change_by_key.get(run.key(c))
        out.append(f"<tr><td class='n'>{i}</td><td>{e(short_label(c.settings, keys))}</td><td class='n'>{c.placed}/{c.n} ({_pct(c.rate)})</td>"
                   f"<td class='n'>{_pct(lo)}–{_pct(hi)}</td>"
                   f"<td><div class='ci' title='95% interval'><span style='left:{100 * lo:.1f}%;width:{100 * (hi - lo):.1f}%'></span>"
                   f"<i style='left:calc({100 * c.placed / c.n:.1f}% - 1px)'></i></div></td>"
                   f"<td>{e(', '.join(f'{k} {v}' for k, v in c.failures().items()) or '–')}</td>"
                   f"<td class='n'>{_num(c.median('cycle_s'))}</td><td class='n'>{_num(c.median('place_error_m'), 1000)}</td>"
                   f"<td class='{standing}'>{standing}</td>"
                   + (f"<td class='{ch.verdict if ch else ''}'>{e(ch.verdict if ch else 'not in the baseline')}</td>" if base is not None else "")
                   + "</tr>")
    out.append("</table></div>")

    unfinished = [c for c in run.candidates if c.status != "done"]
    if unfinished:
        out += [f"<h2 class='worse'>Did not finish</h2><div class='box'><table><tr><th>{e(column_title(keys))}</th><th>Log</th></tr>"]
        out += [f"<tr><td>{e(short_label(c.settings, keys))}</td><td><code>{e(c.log or '')}</code></td></tr>" for c in unfinished]
        out.append("</table></div>")

    for key in keys:
        if len(run.spec.variables[key]) < 2:
            continue
        out += [f"<h2>By {e(key)}</h2><div class='box'><table><tr><th>{e(key)}</th><th>Placed</th><th>95% interval</th></tr>"]
        for value in run.spec.variables[key]:
            group = [c for c in run.candidates if c.settings[key] == value and c.n]
            n, placed = sum(c.n for c in group), sum(c.placed for c in group)
            lo, hi = wilson(placed, n)
            out.append(f"<tr><td>{e(str(value))}</td><td class='n'>{placed}/{n} ({_pct(placed / n if n else None)})</td>"
                       f"<td class='n'>{_pct(lo)}–{_pct(hi)}</td></tr>")
        out.append("</table></div>")

    seeing = [c for c in run.candidates if c.vision() and c.n]
    if seeing:
        out += ["<h2>The camera's pose estimates</h2>",
                "<p class='meta'>Over every cycle, placed or not, against the true pose at the moment of the image. <i>Centre</i>: "
                "distance between the object model's centroid as estimated and as true. <i>ADD-S</i>: mean distance from each "
                "estimated model point to the nearest true one, so a symmetric object's look-alike poses count as right (its "
                "rotation can be far off and still right). <i>Look s</i>: simulated time from home to the image; <i>compute s</i>: "
                "wall time of the estimate.</p>",
                f"<div class='box'><table><tr><th>{e(column_title(keys))}</th><th>Found</th><th>Centre mm (median / max)</th>"
                "<th>Rotation deg (median / max)</th><th>ADD-S mm (median / max)</th><th>Look s</th><th>Compute s</th></tr>"]
        for c in seeing:
            v = c.vision()
            assert v is not None
            out.append(f"<tr><td>{e(short_label(c.settings, keys))}</td><td class='n'>{v['found']}/{v['cycles']}</td>"
                       f"<td class='n'>{_num(v['centre_mm'][0])} / {_num(v['centre_mm'][1])}</td>"
                       f"<td class='n'>{_num(v['rotation_deg'][0])} / {_num(v['rotation_deg'][1])}</td>"
                       f"<td class='n'>{_num(v['adds_mm'][0], digits=2)} / {_num(v['adds_mm'][1], digits=2)}</td>"
                       f"<td class='n'>{_num(v['look_s'])}</td><td class='n'>{_num(v['compute_s'], digits=2)}</td></tr>")
        out.append("</table></div>")

    totals = cause_totals(run)
    if totals:
        out += ["<h2>Why cycles failed</h2>",
                f"<p class='meta'>With the camera, a failure counts against the perception when it found no object or its pose was "
                f"off by more than {POSE_OFF_MM:g} mm ADD-S (placed cycles have been within 1.4 mm); otherwise it came after a right "
                "pose, from the grasp, the hold or the motion. With the pose from the simulation, the pose is exact.</p>",
                "<div class='box'><table><tr><th>Pose from</th><th>Cause</th><th>Cycles</th></tr>"]
        for perception, by in totals.items():
            for cause, n in sorted(by.items(), key=lambda kv: -kv[1]):
                out.append(f"<tr><td>{e(perception)}</td><td>{e(CAUSES[cause])}</td><td class='n'>{n}</td></tr>")
        out.append("</table></div>")
        out += [f"<div class='box' style='margin-top:10px'><table><tr><th>{e(column_title(keys))}</th><th>Cycle</th><th>Outcome</th>"
                "<th>Cause</th><th>ADD-S mm</th><th>Detail</th></tr>"]
        for c in run.candidates:
            rows = {r["cycle"]: r for r in c.cycles}
            for i, outcome, cause in c.causes():
                r = rows[i]
                out.append(f"<tr><td>{e(short_label(c.settings, keys))}</td><td class='n'>{i}</td><td>{e(outcome)}</td>"
                           f"<td>{e(CAUSES[cause])}</td><td class='n'>{_num(r['est_adds_mm'], digits=2)}</td>"
                           f"<td>{e(r['detail'] or '')}</td></tr>")
        out.append("</table></div>")

    if changes and base is not None:
        out += [f"<h2>Against study run {base.id}, cycle by cycle</h2>",
                "<p class='meta'>Each cycle index has the same start pose in both runs. <i>Worse</i>: placed in the baseline, not "
                "now. A candidate is called worse or better only when the exact McNemar test gives p &lt; 0.05; <i>changed</i>: "
                "some cycles changed, but no more than chance would explain (with the camera, a few cycles in fifty change "
                "between identical runs).</p>",
                f"<div class='box'><table><tr><th>{e(column_title(keys))}</th><th>Verdict</th><th>Paired</th><th>Worse</th><th>Better</th><th>p</th>"
                "<th>Cycles that changed</th><th>Cycle s change</th></tr>"]
        for c in changes:
            moved = c.worse + c.better + c.other
            out.append(f"<tr><td>{e(short_label(c.settings, keys))}</td><td class='{c.verdict}'>{c.verdict}</td><td class='n'>{c.paired}</td>"
                       f"<td class='n'>{len(c.worse)}</td><td class='n'>{len(c.better)}</td><td class='n'>{c.p:.2g}</td>"
                       f"<td>{e('; '.join(f'{i}: {a} → {b}' for i, a, b in sorted(moved)) or '–')}</td>"
                       f"<td class='n'>{_num(c.cycle_s_delta, sign=True, digits=2)}</td></tr>")
        out.append("</table></div>")

    out += ["<h2>Spec</h2>", f"<pre>{e(json.dumps(run.spec.as_dict(), indent=1, ensure_ascii=False))}</pre>",
            "</main></body></html>"]
    return "\n".join(out)
