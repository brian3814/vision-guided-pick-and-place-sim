"""study.py and run_study.py with made-up cell runs: no Isaac Sim needed.

    python -m unittest discover -s pick_place/tests
"""

import contextlib
import io
import json
import pathlib
import sys
import tempfile
import unittest
from unittest import mock

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import run_study  # noqa: E402
import study  # noqa: E402

SPEC = {
    "name": "bench",
    "fixed": {"gripper": "robotiq_2f_140", "seed": 1, "cycles": 4},
    "variables": {"perception": ["truth", "camera"], "object": ["block", "mug"]},
}


def add_cell_run(conn, candidate: dict, outcomes: list[str], cycle_s: float = 10.0, adds_mm: list | None = None) -> int:
    """A finished cell run with these outcomes, as run_cell.py would store it; adds_mm: the camera's
    pose error per cycle (None where it found nothing)."""
    cur = conn.execute("INSERT INTO cell_runs (gripper, object, settings, started, finished, isaac_sim_version) "
                       "VALUES (?,?,?,?,?,?)", (candidate["gripper"], candidate["object"], json.dumps(candidate),
                                                "2026-11-28T10:00:00", "2026-11-28T10:01:00", "6.2.0"))
    for i, outcome in enumerate(outcomes):
        adds = adds_mm[i] if adds_mm else None
        conn.execute("INSERT INTO cell_cycles (run_id, cycle, outcome, cycle_s, place_error_m, est_adds_mm, est_centre_mm, "
                     "est_rot_deg, perception_wall_s) VALUES (?,?,?,?,?,?,?,?,?)",
                     (cur.lastrowid, i, outcome, cycle_s if outcome == "placed" else None, 0.004, adds,
                      None if adds is None else adds * 0.8, None if adds is None else 1.0, None if adds is None else 0.3))
    conn.commit()
    return cur.lastrowid


def add_study_run(conn, spec: study.Spec, outcomes_by_object: dict, finished: bool = True, cycle_s: float = 10.0) -> int:
    run_id = study.start_run(conn, spec, "abc123", False, "2026-11-28T10:00:00")
    for i, c in enumerate(spec.candidates(), 1):
        outcomes = outcomes_by_object.get((c.get("perception"), c["object"]))
        cell_run = None if outcomes is None else add_cell_run(conn, c, outcomes, cycle_s)
        study.record_item(conn, run_id, i, c, cell_run, f"results/logs/x_{i}.log", 60.0)
    if finished:
        study.finish_run(conn, run_id, "2026-11-28T10:30:00")
    return run_id


P, D, M = "placed", "dropped_transport", "missed"


class SpecTest(unittest.TestCase):
    def test_candidates_are_every_combination_with_the_fixed_settings(self):
        spec = study.parse_spec(SPEC)
        self.assertEqual([(c["perception"], c["object"]) for c in spec.candidates()],
                         [("truth", "block"), ("truth", "mug"), ("camera", "block"), ("camera", "mug")])
        self.assertTrue(all(c["gripper"] == "robotiq_2f_140" and c["cycles"] == 4 for c in spec.candidates()))

    def test_cell_options_spell_run_cells_flags(self):
        options = study.cell_options({"gripper": "g", "object": "o", "seed": 1, "cycles": 4, "speed": 0.5,
                                      "look_first": True, "slip_correction": False})
        self.assertEqual(options, ["--gripper", "g", "--object", "o", "--seed", "1", "--cycles", "4", "--speed", "0.5",
                                   "--look-first", "--no-slip-correction"])
        self.assertEqual(study.cell_options({"look_first": False, "slip_correction": True}), [])

    def test_the_hash_does_not_depend_on_the_order_of_keys(self):
        reordered = {"variables": {"object": ["block", "mug"], "perception": ["truth", "camera"]},
                     "fixed": {"cycles": 4, "seed": 1, "gripper": "robotiq_2f_140"}, "name": "bench"}
        self.assertEqual(study.parse_spec(SPEC).hash(), study.parse_spec(reordered).hash())
        changed = dict(SPEC, fixed=dict(SPEC["fixed"], cycles=5))
        self.assertNotEqual(study.parse_spec(SPEC).hash(), study.parse_spec(changed).hash())

    def test_a_stored_spec_keeps_the_files_order(self):
        tmp = tempfile.TemporaryDirectory()
        try:
            conn = study.connect(pathlib.Path(tmp.name) / "cell.sqlite")
            run_id = study.start_run(conn, study.parse_spec(SPEC), None, None, "2026-11-28T10:00:00")
            self.assertEqual(list(study.load_run(conn, run_id).spec.variables), ["perception", "object"])
            conn.close()
        finally:
            tmp.cleanup()

    def test_bad_specs_say_what_is_wrong(self):
        cases = {
            "not a setting": dict(SPEC, fixed=dict(SPEC["fixed"], colour="red")),
            "missing: seed": dict(SPEC, fixed={"gripper": "g", "cycles": 4}),
            "perception: one of": dict(SPEC, variables={"object": ["a"], "perception": ["lidar"]}),
            "in both fixed and variables": dict(SPEC, variables={"object": ["a"], "seed": [1, 2]}),
            "non-empty list": dict(SPEC, variables={"object": []}),
            "given twice": dict(SPEC, variables={"object": ["a", "a"]}),
            "whole number": dict(SPEC, fixed=dict(SPEC["fixed"], cycles=2.5)),
            "true or false": dict(SPEC, fixed=dict(SPEC["fixed"], look_first="yes")),
            "is not a int": dict(SPEC, fixed=dict(SPEC["fixed"], seed=True)),
            "letters, digits": dict(SPEC, name="my bench"),
            "unknown top-level": dict(SPEC, cycles=3),
        }
        for message, data in cases.items():
            with self.subTest(message), self.assertRaises(study.SpecError) as caught:
                study.parse_spec(data)
            self.assertIn(message, str(caught.exception))

    def test_the_benchmark_spec_loads(self):
        spec = study.load_spec(pathlib.Path(__file__).resolve().parents[1] / "studies/benchmark.toml")
        self.assertEqual(len(spec.candidates()), 10)


class StatisticsTest(unittest.TestCase):
    def test_wilson(self):
        lo, hi = study.wilson(0, 10)
        self.assertAlmostEqual(lo, 0.0)
        self.assertAlmostEqual(hi, 3.8415 / 13.8415, places=4)  # z^2 / (n + z^2)
        lo, hi = study.wilson(47, 50)
        self.assertTrue(lo < 0.94 < hi)
        self.assertAlmostEqual(lo, 0.8378, places=3)
        self.assertEqual(study.wilson(0, 0), (0.0, 1.0))

    def test_mcnemar(self):
        self.assertEqual(study.mcnemar_p(0, 0), 1.0)
        self.assertAlmostEqual(study.mcnemar_p(5, 0), 2 / 32)
        self.assertAlmostEqual(study.mcnemar_p(0, 6), 2 / 64)
        self.assertAlmostEqual(study.mcnemar_p(3, 1), 2 * 5 / 16)


class StudyTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.db = pathlib.Path(self.tmp.name) / "cell.sqlite"
        self.conn = study.connect(self.db)
        self.spec = study.parse_spec(SPEC)

    def tearDown(self):
        self.conn.close()
        self.tmp.cleanup()

    def test_rank_orders_by_share_placed_then_cycle_time(self):
        run_id = add_study_run(self.conn, self.spec, {
            ("truth", "block"): [P, P, P, P], ("truth", "mug"): [P, P, P, D],
            ("camera", "block"): [P, M, M, M], ("camera", "mug"): [P, P, P, P]})
        ranked = study.rank(study.load_run(self.conn, run_id))
        self.assertEqual([(c.settings["perception"], c.settings["object"]) for c, _ in ranked][-1], ("camera", "block"))
        self.assertEqual(ranked[0][1], "best")
        self.assertEqual(ranked[1][1], "tied")  # 4/4 and 4/4: the same
        self.assertEqual(ranked[3][1], "tied")  # 1/4: four cycles cannot tell it from 4/4

    def test_lower_when_the_intervals_do_not_overlap(self):
        spec = study.parse_spec(dict(SPEC, fixed=dict(SPEC["fixed"], cycles=30)))
        run_id = add_study_run(self.conn, spec, {
            ("truth", "block"): [P] * 30, ("truth", "mug"): [P] * 10 + [D] * 20,
            ("camera", "block"): [P] * 29 + [M], ("camera", "mug"): [P] * 28 + [M] * 2})
        standings = {c.settings["object"] + "/" + c.settings["perception"]: s for c, s in study.rank(study.load_run(self.conn, run_id))}
        self.assertEqual(standings["mug/truth"], "lower")
        self.assertEqual(standings["mug/camera"], "tied")

    def test_baseline_is_the_latest_finished_earlier_run_of_the_same_study(self):
        first = add_study_run(self.conn, self.spec, {})
        unfinished = add_study_run(self.conn, self.spec, {}, finished=False)
        other = add_study_run(self.conn, study.parse_spec(dict(SPEC, name="other")), {})
        latest = add_study_run(self.conn, self.spec, {})
        self.assertEqual(study.resolve_baseline(self.conn, latest, "latest"), first)
        self.assertIsNone(study.resolve_baseline(self.conn, first, "latest"))
        self.assertIsNone(study.resolve_baseline(self.conn, latest, "none"))
        self.assertEqual(study.resolve_baseline(self.conn, latest, str(unfinished)), unfinished)
        self.assertEqual(study.resolve_baseline(self.conn, other, "latest"), None)
        with self.assertRaises(ValueError):
            study.resolve_baseline(self.conn, latest, "999")

    def test_a_few_changed_cycles_are_not_called_a_regression(self):
        same = [P, P, P, P]
        base = add_study_run(self.conn, self.spec, {k: same for k in [("truth", "block"), ("truth", "mug"), ("camera", "block"), ("camera", "mug")]})
        new = add_study_run(self.conn, self.spec, {("truth", "block"): same, ("truth", "mug"): same,
                                                   ("camera", "block"): [P, D, P, P], ("camera", "mug"): same})
        changes, overall = study.compare(study.load_run(self.conn, new), study.load_run(self.conn, base))
        assert overall is not None
        verdicts = {(c.settings["perception"], c.settings["object"]): c.verdict for c in changes}
        self.assertEqual(verdicts[("camera", "block")], "changed")
        self.assertEqual(verdicts[("truth", "block")], "same")
        self.assertEqual(overall.verdict, "changed")
        self.assertEqual(overall.worse, [(1, P, D)])
        self.assertFalse(study.regressed(changes, overall))

    def test_a_deliberately_worse_change_is_flagged(self):
        spec = study.parse_spec(dict(SPEC, fixed=dict(SPEC["fixed"], cycles=10)))
        good = {k: [P] * 10 for k in [("truth", "block"), ("truth", "mug"), ("camera", "block"), ("camera", "mug")]}
        base = add_study_run(self.conn, spec, good)
        bad = {**good, ("truth", "mug"): [P] * 4 + [D] * 6}
        new = add_study_run(self.conn, spec, bad, cycle_s=11.0)
        run, baseline = study.load_run(self.conn, new), study.load_run(self.conn, base)
        changes, overall = study.compare(run, baseline)
        assert overall is not None and changes[0].cycle_s_delta is not None
        worse = [c for c in changes if c.verdict == "worse"]
        self.assertEqual([(c.settings["perception"], c.settings["object"]) for c in worse], [("truth", "mug")])
        self.assertEqual(overall.verdict, "worse")
        self.assertAlmostEqual(changes[0].cycle_s_delta, 1.0)
        self.assertTrue(study.regressed(changes, overall))
        page = study.render_html(run, baseline, changes, overall)
        self.assertIn("worse than study run", page)
        self.assertIn("4: placed → dropped_transport", page)
        self.assertTrue(study.summary(run, baseline, changes, overall)["regressed"])

    def test_failures_are_put_down_to_the_camera_only_when_its_pose_was_off(self):
        spec = study.parse_spec(dict(SPEC, variables={"object": ["mug"], "perception": ["camera", "truth", "blind"]}))
        run_id = study.start_run(self.conn, spec, None, None, "2026-11-28T10:00:00")
        camera, truth, blind = spec.candidates()
        study.record_item(self.conn, run_id, 1, camera, add_cell_run(self.conn, camera, [P, D, M, "not_found"], adds_mm=[0.6, 0.8, 9.0, None]))
        study.record_item(self.conn, run_id, 2, truth, add_cell_run(self.conn, truth, [P, D, P, P]))
        study.record_item(self.conn, run_id, 3, blind, add_cell_run(self.conn, blind, [M, P, P, P]))
        run = study.load_run(self.conn, run_id)
        cands = {c.perception: c for c in run.candidates}
        self.assertEqual(cands["camera"].causes(), [(1, D, "after_good_pose"), (2, M, "pose_off"), (3, "not_found", "not_found")])
        self.assertEqual(cands["truth"].causes(), [(1, D, "after_good_pose")])
        self.assertEqual(cands["blind"].causes(), [(0, M, "no_pose")])
        self.assertEqual(study.cause_totals(run), {"camera": {"after_good_pose": 1, "pose_off": 1, "not_found": 1},
                                                   "truth": {"after_good_pose": 1}, "blind": {"no_pose": 1}})
        vision = cands["camera"].vision()
        assert vision is not None
        self.assertEqual((vision["found"], vision["cycles"]), (3, 4))
        self.assertAlmostEqual(vision["adds_mm"][1], 9.0)
        self.assertIsNone(cands["truth"].vision())
        page = study.render_html(run, None, [], None)
        self.assertIn("The camera's pose estimates", page)
        self.assertIn("camera&#x27;s pose off (ADD-S &gt; 5 mm)", page)
        self.assertIn("1 after a right pose", study.text_summary(run, None, [], None))

    def test_candidates_only_in_one_run_are_left_out_of_the_comparison(self):
        base = add_study_run(self.conn, self.spec, {("truth", "block"): [P, P, P, P]})
        new = add_study_run(self.conn, study.parse_spec(dict(SPEC, variables={"object": ["block", "jar"], "perception": ["truth"]})),
                            {("truth", "block"): [P, P, P, P], ("truth", "jar"): [P, P, P, P]})
        changes, overall = study.compare(study.load_run(self.conn, new), study.load_run(self.conn, base))
        assert overall is not None
        self.assertEqual([c.settings["object"] for c in changes], ["block"])
        self.assertEqual(overall.verdict, "same")


class RunStudyTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = pathlib.Path(self.tmp.name)
        self.spec_path = self.dir / "bench.toml"
        self.spec_path.write_text('name = "bench"\n[fixed]\ngripper = "robotiq_2f_140"\nseed = 1\ncycles = 4\n'
                                  '[variables]\nobject = ["block", "mug"]\n', encoding="utf-8")
        self.outcomes = {"block": [P, P, P, P], "mug": [P, P, D, P]}
        self.windows: list[bool] = []

    def tearDown(self):
        self.tmp.cleanup()

    def run_cli(self, *argv) -> tuple[int, str]:
        def fake_run_candidate(candidate, isaac_sim, db, log_path, window=False):
            self.windows.append(window)
            conn = study.connect(db)
            try:
                if candidate["object"] not in self.outcomes:
                    return None
                return add_cell_run(conn, candidate, self.outcomes[candidate["object"]])
            finally:
                conn.close()

        out = io.StringIO()
        db, reports = str(self.dir / "cell.sqlite"), str(self.dir / "studies")
        with mock.patch.object(run_study, "run_candidate", fake_run_candidate), \
                mock.patch.object(run_study, "git_state", lambda: ("abc123", False)), \
                mock.patch.object(run_study, "ROOT", self.dir), \
                mock.patch.object(sys, "argv", ["run_study.py", "--db", db, "--out", reports, *argv]), \
                contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
            status = run_study.main()
        return status, out.getvalue()

    def test_run_then_run_again_compares_with_the_first(self):
        status, text = self.run_cli("run", str(self.spec_path))
        self.assertEqual(status, 0, text)
        self.assertIn("no baseline", text)
        self.assertTrue((self.dir / "studies/bench-1.html").exists())
        data = json.loads((self.dir / "studies/bench-1.json").read_text(encoding="utf-8"))
        self.assertEqual([c["placed"] for c in data["candidates"]], [4, 3])

        status, text = self.run_cli("run", str(self.spec_path))
        self.assertEqual(status, 0, text)
        self.assertIn("against run 1: same", text)

    def test_a_worse_run_exits_with_1_and_an_unfinished_one_with_2(self):
        self.outcomes["block"] = [P] * 10
        self.spec_path.write_text(self.spec_path.read_text(encoding="utf-8").replace("cycles = 4", "cycles = 10"), encoding="utf-8")
        self.run_cli("run", str(self.spec_path))
        self.outcomes["block"] = [D] * 6 + [P] * 4
        status, text = self.run_cli("run", str(self.spec_path))
        self.assertEqual(status, 1, text)
        self.assertIn("worse: object=block", text)
        del self.outcomes["mug"]
        status, text = self.run_cli("run", str(self.spec_path), "--baseline", "none")
        self.assertEqual(status, 2, text)
        self.assertIn("did not finish: object=mug", text)

    def test_headless_unless_the_window_is_asked_for(self):
        status, text = self.run_cli("run", str(self.spec_path))
        self.assertEqual((status, self.windows), (0, [False, False]), text)
        self.assertNotIn("window", text)
        status, text = self.run_cli("run", str(self.spec_path), "--window")
        self.assertEqual((status, self.windows[2:]), (0, [True, True]), text)
        self.assertIn("run 2: 2 candidates, with Isaac Sim's window", text)

    def test_plan_runs_nothing_and_a_bad_spec_exits_with_3(self):
        status, text = self.run_cli("plan", str(self.spec_path))
        self.assertEqual(status, 0, text)
        self.assertIn("run_cell.py --gripper robotiq_2f_140 --seed 1 --cycles 4 --object mug", text)
        self.assertFalse((self.dir / "studies").exists())
        self.spec_path.write_text('name = "bench"\n[fixed]\ncycles = 4\n', encoding="utf-8")
        status, text = self.run_cli("plan", str(self.spec_path))
        self.assertEqual(status, 3)
        self.assertIn("missing: gripper, object, seed", text)

    def test_the_cell_run_comes_from_the_logs_last_done_line(self):
        log = "[cell] building\n[cell] done: {'placed': 9} (cell run 41)\n[cell] done: {'placed': 10} (cell run 42)\n"
        self.assertEqual(run_study.cell_run_from_log(log), 42)
        self.assertIsNone(run_study.cell_run_from_log("[cell] building\nTraceback ...\n"))


if __name__ == "__main__":
    unittest.main()
