"""cell_control.CellControl with a fake cell: no Isaac Sim needed.

    python -m unittest discover -s pick_place/tests
"""

import asyncio
import contextlib
import io
import json
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import cell_control  # noqa: E402
import cell_layout  # noqa: E402
from cell_control import BUSY, CellControl  # noqa: E402
from fake_cell import LABELS, MENU, FakeCell  # noqa: E402


class ControlTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.cell = FakeCell()
        self.control = CellControl(self.cell, MENU, LABELS, "camera")
        self.events: list[dict] = []
        self.control.subscribe(self.events.append)
        await self.control.start()
        self.events.clear()
        self.cell.calls.clear()

    def kinds(self):
        return [e["type"] for e in self.events if e["type"] != "state"]

    def last_state(self):
        return [e for e in self.events if e["type"] == "state"][-1]["state"]

    async def test_start_heads_the_results_and_shows_the_first_start(self):
        cell = FakeCell()
        control = CellControl(cell, MENU, LABELS, "camera", pose=3)
        events = []
        control.subscribe(events.append)
        await control.start()
        self.assertEqual(events[0], {"type": "heading", "gripper": "robotiq_2f_140", "object": "mug", "text": "2F-140 x mug"})
        self.assertEqual(cell.calls, [("show", 3)])
        self.assertEqual(control.status, "2F-140 x mug (12 robust grasps), start pose 3: turned +30 deg at (0.750, -0.350). Ready.")

    async def test_state_lists_the_choices_with_their_texts(self):
        self.cell.unusable["robotiq_hand_e"] = "no hand-eye calibration for robotiq_hand_e"
        state = self.control.state()
        self.assertEqual(state["grippers"][0], {"name": "robotiq_2f_140", "text": "2F-140   3 objects", "usable": True})
        self.assertEqual(state["grippers"][2], {"name": "robotiq_hand_e", "text": "HAND-E   1 objects   (no hand-eye calibration)",
                                                "usable": False})
        self.assertEqual([o["text"] for o in state["objects"]],
                         ["jar   3 grasps", "mug   12 grasps   (batch-tested)", "toy   40 grasps   (batch-tested)"])
        self.assertEqual(state["info"], "The object's pose from the wrist camera.")
        json.dumps(state)

    async def test_choosing_an_object_swaps_it_and_shows_its_start(self):
        self.assertIsNone(self.control.choose_object("toy"))
        await self.control.settled()
        self.assertEqual(self.cell.calls, [("load_object", "toy"), ("show", 0)])
        self.assertEqual(self.kinds(), ["heading"])
        self.assertEqual(self.last_state()["object"], "toy")

    async def test_choosing_the_same_object_does_nothing(self):
        self.control.choose_object("mug")
        await self.control.settled()
        self.assertEqual(self.cell.calls, [])

    async def test_an_object_not_offered_is_refused(self):
        self.assertEqual(self.control.choose_object("valve"), "valve is not offered with the 2F-140")

    async def test_a_new_gripper_keeps_the_object_it_has_grasps_for(self):
        self.control.choose_object("toy")
        await self.control.settled()
        self.cell.calls.clear()
        self.control.choose_gripper("onrobot_rg2")
        await self.control.settled()
        self.assertEqual(self.cell.calls, [("build", "onrobot_rg2", "toy"), ("show", 0)])

    async def test_a_new_gripper_without_grasps_for_the_object_takes_its_first(self):
        self.control.choose_gripper("onrobot_rg2")
        await self.control.settled()
        self.assertEqual(self.cell.calls[0], ("build", "onrobot_rg2", "toy"))
        self.assertEqual([o["name"] for o in self.last_state()["objects"]], ["toy", "valve"])
        statuses = [e["state"]["status"] for e in self.events if e["type"] == "state"]
        self.assertEqual(statuses[0], "Building the cell with the RG2...")
        busy = [e["state"]["busy"] for e in self.events if e["type"] == "state"]
        self.assertEqual(busy[:2], [True, False])

    async def test_a_gripper_without_calibration_is_refused_with_why(self):
        self.cell.unusable["robotiq_hand_e"] = "no hand-eye calibration for robotiq_hand_e"
        self.control.choose_gripper("robotiq_hand_e")
        await self.control.settled()
        self.assertEqual(self.cell.calls, [])
        self.assertEqual(self.last_state()["status"], "no hand-eye calibration for robotiq_hand_e")
        self.assertEqual(self.last_state()["gripper"], "robotiq_2f_140")

    async def test_with_ros_the_gripper_stays(self):
        control = CellControl(FakeCell(), MENU, LABELS, "ros")
        self.assertTrue(control.state()["fixed_gripper"])
        self.assertIn("stays as started", control.choose_gripper("onrobot_rg2"))
        self.assertIsNone(control.choose_gripper("robotiq_2f_140"))
        await control.settled()

    async def test_a_new_start_pose_is_shown_once(self):
        self.control.set_pose(4)
        self.control.set_pose(4)
        await self.control.settled()
        self.assertEqual(self.cell.calls, [("show", 4)])

    async def test_the_state_names_the_place_and_the_spots(self):
        state = self.control.state()
        self.assertEqual(state["place"], {"spot": "green", "xy": [0.75, 0.35], "text": "the green spot"})
        self.assertEqual(state["places"], [
            {"name": "green", "text": "green   (0.75, 0.35)", "xy": [0.75, 0.35], "colour": [0.2, 0.7, 0.3], "added": False},
            {"name": "blue", "text": "blue   (0.50, 0.55)", "xy": [0.5, 0.55], "colour": [0.2, 0.4, 0.85], "added": False},
            {"name": "red", "text": "red   (0.95, 0.05)", "xy": [0.95, 0.05], "colour": [0.8, 0.2, 0.2], "added": False}])

    async def test_another_spot_moves_the_marker_heads_the_results_and_shows_the_start(self):
        self.assertIsNone(self.control.choose_place(spot=" Blue"))
        self.assertEqual(self.last_state()["place"], {"spot": "blue", "xy": [0.5, 0.55], "text": "the blue spot"})
        await self.control.settled()
        self.assertEqual(self.cell.calls, [("set_place", "blue"), ("show", 0)])
        self.assertEqual([e["text"] for e in self.events if e["type"] == "heading"], ["2F-140 x mug, to the blue spot"])

    async def test_a_point_on_the_table(self):
        self.assertIsNone(self.control.choose_place(xy=(0.6, 0.0)))
        await self.control.settled()
        self.assertEqual(self.cell.place, cell_layout.Place((0.6, 0.0)))
        self.assertEqual(self.last_state()["place"], {"spot": None, "xy": [0.6, 0.0], "text": "(0.600, 0.000)"})
        self.assertEqual([e["text"] for e in self.events if e["type"] == "heading"], ["2F-140 x mug, to (0.600, 0.000)"])

    async def test_back_on_the_green_spot_the_heading_names_no_place(self):
        self.control.choose_place(spot="red")
        self.control.choose_place(spot="green")
        await self.control.settled()
        self.assertEqual(self.cell.calls, [("set_place", "red"), ("show", 0), ("set_place", "green"), ("show", 0)])
        self.assertEqual([e["text"] for e in self.events if e["type"] == "heading"],
                         ["2F-140 x mug, to the red spot", "2F-140 x mug"])

    async def test_the_same_place_does_nothing(self):
        self.assertIsNone(self.control.choose_place(spot="green"))
        await self.control.settled()
        self.assertEqual((self.cell.calls, self.events), ([], []))

    async def test_places_the_object_cannot_go_to_are_refused_with_why(self):
        for args, problem in (({"spot": "purple"}, "there is no spot 'purple'; the spots are green, blue, red"),
                              ({"xy": (1.2, 0.0)}, "(1.200, 0.000) is off the table or within 8 cm of its edge (x -0.27 to 1.17, "
                                                   "y -0.72 to 0.72)"),
                              ({"xy": (0.2, 0.1)}, "(0.200, 0.100) is within 0.3 m of the arm's base"),
                              ({"spot": "blue", "xy": (0.6, 0.0)}, "a place is a spot, or a point x, y"),
                              ({}, "a place is a spot, or a point x, y")):
            self.assertEqual(self.control.choose_place(**args), problem)
        await self.control.settled()
        self.assertEqual((self.cell.calls, self.events), ([], []))
        self.assertEqual(self.control.state()["place"]["spot"], "green")

    async def test_a_new_gripper_keeps_the_place(self):
        self.control.choose_place(spot="blue")
        self.control.choose_gripper("onrobot_rg2")
        await self.control.settled()
        self.assertEqual(self.cell.calls[2], ("build", "onrobot_rg2", "toy"))
        self.assertEqual([e["text"] for e in self.events if e["type"] == "heading"][-1], "RG2 x toy, to the blue spot")

    async def test_cycles_asked_for_at_once_go_to_the_new_place(self):
        self.control.choose_place(spot="red")
        self.control.run(1)
        await self.control.settled()
        self.assertEqual([c[0] for c in self.cell.calls], ["set_place", "show", "begin_run", "cycle", "show"])

    async def test_a_confirmed_move_chooses_the_object_and_the_place_then_runs_one_cycle(self):
        self.assertIsNone(self.control.carry_out([("toy", cell_layout.spot("blue"), False)]))
        self.assertTrue(self.control.state()["busy"])  # from the start: nothing can come between
        self.assertEqual(self.control.choose_place(spot="red"), BUSY)
        await self.control.settled()
        self.assertEqual(self.cell.calls, [("load_object", "toy"), ("set_place", "blue"), ("show", 0),
                                           ("begin_run",), ("cycle", 0, "start pose 0"), ("show", 1, "where it lies")])
        self.assertEqual([e["text"] for e in self.events if e["type"] == "heading"], ["2F-140 x toy, to the blue spot"])
        self.assertEqual(self.kinds(), ["heading", "result"])
        state = self.control.state()
        self.assertEqual((state["object"], state["place"]["spot"], state["busy"]), ("toy", "blue", False))

    async def test_a_confirmed_move_to_what_is_chosen_only_runs_the_cycle(self):
        self.control.carry_out([("mug", cell_layout.spot(cell_layout.DEFAULT), False)])
        await self.control.settled()
        self.assertEqual(self.cell.calls, [("begin_run",), ("cycle", 0, "start pose 0"), ("show", 1, "where it lies")])
        self.assertEqual(self.kinds(), ["result"])

    async def test_a_confirmed_move_that_cannot_be_carried_out_runs_nothing(self):
        self.assertEqual(self.control.carry_out([("valve", cell_layout.spot("blue"), False)]), "valve is not offered with the 2F-140")
        self.cell.unloadable = {"toy"}
        self.assertIsNone(self.control.carry_out([("toy", cell_layout.spot("blue"), False)]))
        await self.control.settled()
        self.assertEqual(self.cell.calls, [("load_object", "toy")])
        state = self.control.state()
        self.assertEqual((state["busy"], state["place"]["spot"], state["object"]), (False, "green", "mug"))
        self.assertEqual(state["status"], "toy could not be loaded (no robust grasps): nothing was run")
        self.cell.gate = asyncio.Event()
        self.control.run(1)
        await asyncio.sleep(0)
        self.assertEqual(self.control.carry_out([("toy", cell_layout.spot("blue"), False)]), BUSY)
        self.cell.gate.set()
        await self.control.settled()

    async def test_targets_added_are_spots_from_then_on_marked_in_their_colours(self):
        self.addCleanup(lambda: [cell_layout.remove_spot(n) for n in list(cell_layout.added_spots())])
        self.assertIsNone(self.control.add_targets([("T1", (0.6, -0.1), (1.0, 0.8, 0.0)), ("t2", (0.4, 0.4), (0.0, 1.0, 1.0))]))
        await self.control.settled()
        self.assertEqual(self.cell.calls, [("show_targets", "t1", "t2"), ("show", 0)])  # the arm back at home
        event = [e for e in self.events if e["type"] == "targets"][0]
        self.assertEqual(event["text"], "added targets: t1 0.60, -0.10, t2 0.40, 0.40")
        self.assertEqual(event["targets"][0], {"name": "t1", "xy": [0.6, -0.1], "colour": [1.0, 0.8, 0.0]})
        places = self.control.state()["places"]
        self.assertEqual([(p["name"], p["added"]) for p in places],
                         [("green", False), ("blue", False), ("red", False), ("t1", True), ("t2", True)])
        self.assertEqual(places[3]["colour"], [1.0, 0.8, 0.0])
        self.assertIsNone(self.control.choose_place(spot="T1"))  # and chosen as the three are
        await self.control.settled()
        self.assertEqual([e["text"] for e in self.events if e["type"] == "heading"][-1], "2F-140 x mug, to the t1 spot")

    async def test_targets_are_added_all_or_none_with_why(self):
        self.addCleanup(lambda: [cell_layout.remove_spot(n) for n in list(cell_layout.added_spots())])
        for targets, why in [([], "no targets to add"),
                             ([("t1", (0.6, -0.1), (1, 1, 0)), ("T1", (0.4, 0.4), (1, 1, 0))], "two targets are named 't1'"),
                             ([("t1", (0.6, -0.1), (1, 1, 0)), ("t2", (0.1, 0.1), (1, 1, 0))],
                              "t2: (0.100, 0.100) is within 0.3 m of the arm's base"),
                             ([("blue", (0.6, -0.1), (1, 1, 0))], "there is a spot 'blue' already")]:
            with self.subTest(why=why):
                self.assertEqual(self.control.add_targets(targets), why)
        self.assertEqual(cell_layout.added_spots(), {})
        self.assertEqual([e for e in self.events if e["type"] == "targets"], [])
        self.control.hold("Claude is reading")
        self.assertEqual(self.control.add_targets([("t1", (0.6, -0.1), (1, 1, 0))]), "Claude is reading")
        self.control.hold(None)

    async def test_the_state_says_for_whom_the_cell_is_busy(self):
        self.assertEqual((self.control.state()["by"], self.control.state()["held"]), (None, None))
        self.cell.gate = asyncio.Event()
        self.control.run(1)
        self.assertEqual(self.control.state()["by"], "controls")
        self.cell.gate.set()
        await self.control.settled()
        self.control.carry_out([("toy", cell_layout.spot("blue"), False)])
        self.assertEqual(self.control.state()["by"], "conversation")
        await self.control.settled()
        self.assertIsNone(self.control.state()["by"])
        self.control.choose_gripper("onrobot_rg2")
        await self.control.settled()
        building = [e["state"] for e in self.events if e["type"] == "state" and e["state"]["status"].startswith("Building")]
        self.assertEqual((building[0]["busy"], building[0]["by"]), (True, "controls"))
        self.assertIsNone(self.control.state()["by"])

    async def test_while_another_part_holds_the_controls_their_actions_are_refused_with_why(self):
        self.control.hold("Claude is reading")
        self.assertEqual(self.last_state()["held"], "Claude is reading")
        for problem in (self.control.run(1), self.control.choose_object("toy"), self.control.choose_gripper("onrobot_rg2"),
                        self.control.set_pose(9), self.control.choose_place(spot="blue"),
                        self.control.carry_out([("toy", cell_layout.spot("blue"), False)])):
            self.assertEqual(problem, "Claude is reading")
        self.control.hold(None)
        self.assertIsNone(self.last_state()["held"])
        self.assertIsNone(self.control.run(1))
        await self.control.settled()

    async def test_confirmed_moves_run_in_order_one_cycle_each(self):
        self.addCleanup(lambda: [cell_layout.remove_spot(n) for n in list(cell_layout.added_spots())])
        t1 = cell_layout.add_spot("t1", (0.6, -0.1), (1.0, 0.8, 0.0))
        self.assertIsNone(self.control.carry_out([("mug", t1, False), ("toy", cell_layout.spot("blue"), False), ("toy", cell_layout.spot("red"), False)]))
        await self.control.settled()
        self.assertEqual(self.cell.calls, [
            ("set_place", "t1"), ("show", 0), ("begin_run",), ("cycle", 0, "start pose 0 (move 1/3)"),
            ("load_object", "toy"), ("set_place", "blue"), ("show", 1), ("begin_run",), ("cycle", 1, "start pose 1 (move 2/3)"),
            ("set_place", "red"), ("show", 2), ("begin_run",), ("cycle", 2, "start pose 2 (move 3/3)"),
            ("show", 3, "where it lies")])  # left where it lies, for a move to go on from there
        self.assertEqual([e["text"] for e in self.events if e["type"] == "heading"],
                         ["2F-140 x mug, to the t1 spot", "2F-140 x toy, to the blue spot", "2F-140 x toy, to the red spot"])
        self.assertEqual(self.kinds().count("result"), 3)
        self.assertEqual((self.control.state()["busy"], self.control.state()["by"]), (False, None))

    async def test_a_move_goes_on_from_where_the_last_one_left_the_object(self):
        self.addCleanup(lambda: [cell_layout.remove_spot(n) for n in list(cell_layout.added_spots())])
        t1 = cell_layout.add_spot("t1", (0.6, -0.1), (1.0, 0.8, 0.0))
        t2 = cell_layout.add_spot("t2", (0.4, 0.4), (0.0, 1.0, 1.0))
        self.assertIsNone(self.control.carry_out([("mug", t1, False), ("mug", t2, True)]))
        await self.control.settled()
        self.assertEqual(self.cell.calls, [
            ("set_place", "t1"), ("show", 0), ("begin_run",), ("cycle", 0, "start pose 0 (move 1/2)"),
            ("set_place", "t2"), ("begin_run",), ("cycle", 1, "where it lies (move 2/2)"),  # not put back at a start
            ("show", 2, "where it lies")])
        state = self.control.state()
        self.assertEqual(state["object_at"], {"where": "where it lies", "xy": [0.4, 0.4],
                                              "text": "where the last move left it, on the t2 spot, at (0.400, 0.400)"})
        self.assertIsNone(state["lies_why"])
        self.cell.calls.clear()
        self.assertIsNone(self.control.carry_out([("mug", cell_layout.spot("blue"), True)]))  # and on, in another sentence
        await self.control.settled()
        self.assertEqual([c for c in self.cell.calls if c[0] == "cycle"], [("cycle", 2, "where it lies")])

    async def test_a_policys_cycle_shows_as_it_goes_and_its_result_says_what_the_policy_did(self):
        def progress(requests, gripper):
            return {"policy": "replay:demos", "instruction": "pick up the mug", "requests": requests, "last_ms": 120,
                    "mean_ms": 118, "actions": 10, "gripper": gripper, "tool": [0.8, -0.3, 0.2], "elapsed_s": 0.5 * requests,
                    "max_s": 40.0}
        trace = {"policy": "replay:demos", "instruction": "pick up the mug", "ask_every_s": 0.1, "max_s": 40.0,
                 "requests": [{"t": 0.0, "ms": 120, "actions": 10}], "gripper": [{"t": 3.2, "to": "close"}],
                 "end": "done", "cycle_s": 9.5}
        self.cell.policy = ([progress(1, "open"), progress(2, "open"), progress(3, "closed"), progress(4, "closed")], trace)
        now = iter([10.0, 10.1, 10.2, 10.6])
        self.control.clock = lambda: next(now)
        self.cell.gate = asyncio.Event()
        self.control.run(1)
        await asyncio.sleep(0)
        # the first, at once; the second, too soon after it; the third, the gripper turned; the fourth, time enough after
        live = [e["state"]["policy"] for e in self.events if e["type"] == "state" and e["state"]["policy"]]
        self.assertEqual([(p["requests"], p["gripper"]) for p in live if p is not None][-3:],
                         [(1, "open"), (3, "closed"), (4, "closed")])
        self.assertEqual(len({p["requests"] for p in live}), 3)
        self.cell.gate.set()
        await self.control.settled()
        self.assertIsNone(self.last_state()["policy"])
        self.assertEqual([e["policy"] for e in self.events if e["type"] == "result"], [trace])
        self.cell.policy = None
        self.control.run(1)
        await self.control.settled()
        self.assertIsNone([e for e in self.events if e["type"] == "result"][-1]["policy"])  # the planner's

    async def test_a_move_from_where_it_lies_is_refused_when_nothing_lies_there_to_take(self):
        state = self.control.state()
        self.assertEqual((state["object_at"]["where"], state["lies_why"]), ("start", "the object is at its start spot"))
        self.assertEqual(self.control.carry_out([("mug", cell_layout.spot("blue"), True)]),
                         "mug cannot be taken where it lies: the object is at its start spot")
        self.control.carry_out([("mug", cell_layout.spot("blue"), False)])
        await self.control.settled()
        self.assertEqual(self.control.carry_out([("toy", cell_layout.spot("red"), True)]),
                         "toy cannot be taken where it lies: the object there is mug")
        self.assertEqual(self.control.carry_out([("toy", cell_layout.spot("red"), False), ("mug", cell_layout.spot("red"), True)]),
                         "move 2: mug cannot be taken where it lies: the object there is toy")
        self.control.run(1)  # the controls' cycles: the next start pose shown again, as always
        await self.control.settled()
        self.assertEqual(self.control.state()["object_at"]["where"], "start")
        self.assertEqual(self.control.carry_out([("mug", cell_layout.spot("red"), True)]),
                         "mug cannot be taken where it lies: the object is at its start spot")

    async def test_a_move_from_where_it_lies_stops_the_moves_if_the_one_before_did_not_place(self):
        self.cell.outcomes = ["dropped_lift"]
        self.control.carry_out([("mug", cell_layout.spot("blue"), False), ("mug", cell_layout.spot("red"), True)])
        await self.control.settled()
        self.assertEqual([c for c in self.cell.calls if c[0] == "cycle"], [("cycle", 0, "start pose 0 (move 1/2)")])
        self.assertEqual(self.control.state()["status"],
                         "stopped before move 2 of 2: mug cannot be taken where it lies: the last cycle ended dropped_lift")

    async def test_confirmed_moves_stop_after_the_move_that_runs(self):
        self.cell.gate = asyncio.Event()
        self.control.carry_out([("toy", cell_layout.spot("blue"), False), ("toy", cell_layout.spot("red"), False)])
        await asyncio.sleep(0)
        self.assertIsNone(self.control.stop())
        self.cell.gate.set()
        await self.control.settled()
        self.assertEqual([c for c in self.cell.calls if c[0] == "cycle"], [("cycle", 0, "start pose 0 (move 1/2)")])
        self.assertEqual(self.control.state()["place"]["spot"], "blue")

    async def test_a_move_that_cannot_be_loaded_ends_the_moves_with_why(self):
        self.cell.unloadable = {"jar"}
        self.control.carry_out([("toy", cell_layout.spot("blue"), False), ("jar", cell_layout.spot("red"), False)])
        await self.control.settled()
        self.assertEqual([c for c in self.cell.calls if c[0] == "cycle"], [("cycle", 0, "start pose 0 (move 1/2)")])
        self.assertEqual(self.control.state()["status"], "jar could not be loaded (no robust grasps): stopped before move 2 of 2")
        self.assertFalse(self.control.state()["busy"])
        self.assertEqual(self.control.carry_out([]), "no moves to carry out")

    async def test_cycles_run_from_the_start_pose_on_and_are_reported(self):
        self.control.set_pose(2)
        await self.control.settled()
        self.cell.calls.clear()
        self.cell.outcomes = ["placed", "tracking"]
        self.assertIsNone(self.control.run(2))
        self.assertTrue(self.control.state()["busy"])
        await self.control.settled()
        self.assertEqual(self.cell.calls, [("begin_run",), ("cycle", 2, "start pose 2 (1/2)"), ("cycle", 3, "start pose 3 (2/2)"),
                                           ("show", 4)])
        results = [e for e in self.events if e["type"] == "result"]
        self.assertEqual([(r["pose"], r["outcome"], r["ok"]) for r in results], [(2, "placed", True), (3, "tracking", False)])
        self.assertEqual(results[0]["text"], "   2   placed, 4.2 mm from the target; found 0.6 mm / 0.8 deg off; grasp 116")
        self.assertEqual(results[1]["text"], "   3   tracking, 4.2 mm from the target; found 0.6 mm / 0.8 deg off; grasp 116"
                                             "  (approach: tool 7.0 mm off)")
        self.assertIs(type(results[0]["place_error_m"]), float)  # a plain number, not the cell's own type
        json.dumps(self.events)
        state = self.control.state()
        self.assertEqual((state["pose"], state["busy"]), (4, False))
        self.assertTrue(state["status"].endswith("Ready."))

    async def test_a_single_cycle_is_labelled_by_its_pose_alone(self):
        self.control.run(1)
        await self.control.settled()
        self.assertEqual(self.cell.calls[1], ("cycle", 0, "start pose 0"))

    async def test_the_cycle_log_becomes_the_status(self):
        self.control.run(1)
        await self.control.settled()
        statuses = [e["state"]["status"] for e in self.events if e["type"] == "state"]
        self.assertIn("cycle start pose 0: object turned", statuses)

    async def test_actions_are_refused_while_cycles_run(self):
        self.cell.gate = asyncio.Event()
        self.control.run(5)
        await asyncio.sleep(0)
        for problem in (self.control.run(1), self.control.choose_object("toy"), self.control.choose_gripper("onrobot_rg2"),
                        self.control.set_pose(9), self.control.choose_place(spot="blue")):
            self.assertEqual(problem, BUSY)
        self.cell.gate.set()
        await self.control.settled()

    async def test_stop_ends_the_run_after_the_cycle(self):
        self.cell.gate = asyncio.Event()
        self.control.run(5)
        await asyncio.sleep(0)
        self.assertIsNone(self.control.stop())
        self.assertTrue(self.control.status.endswith("(stopping after this cycle)"))
        self.cell.gate.set()
        await self.control.settled()
        self.assertEqual([c[0] for c in self.cell.calls], ["begin_run", "cycle", "show"])
        self.assertFalse(self.control.state()["stopping"])
        self.assertEqual(self.control.stop(), "nothing runs")

    async def test_a_failing_cycle_says_why_and_leaves_the_window_usable(self):
        self.cell.fail_cycle = RuntimeError("the simulation was stopped")
        with contextlib.redirect_stderr(io.StringIO()) as printed:  # the traceback, for the log
            self.control.run(3)
            await self.control.settled()
        self.assertIn("RuntimeError: the simulation was stopped", printed.getvalue())
        self.assertEqual([c[0] for c in self.cell.calls], ["begin_run", "cycle"])  # no show after an error
        state = self.control.state()
        self.assertEqual((state["status"], state["busy"]), ("error: the simulation was stopped", False))
        self.cell.fail_cycle = None
        self.assertIsNone(self.control.run(1))
        await self.control.settled()

    async def test_what_guard_put_back_comes_before_the_result(self):
        self.cell.warnings = ["the wrist camera had been moved in the stage (40.0 mm); put back on its mount"]
        self.control.run(1)
        await self.control.settled()
        self.assertEqual(self.kinds(), ["warning", "result"])

    async def test_a_view_that_fails_does_not_stop_the_others(self):
        def broken(_event):
            raise ValueError("a broken view")
        seen = []
        self.control.subscribe(broken)
        self.control.subscribe(seen.append)
        with contextlib.redirect_stderr(io.StringIO()):
            self.control.choose_object("toy")
            await self.control.settled()
        self.assertTrue(seen)

    async def test_unsubscribed_listeners_get_nothing(self):
        seen = []
        unsubscribe = self.control.subscribe(seen.append)
        unsubscribe()
        self.control.set_pose(1)
        await self.control.settled()
        self.assertEqual(seen, [])


class ResultTextTest(unittest.TestCase):
    def test_a_failure_before_placing_says_why(self):
        self.assertEqual(cell_control.result_text(12, {"outcome": "placed"}, where_it_lies=True), "lies   placed")
        self.assertEqual(cell_control.result_text(12, {"outcome": "dropped_lift", "detail": "object rose 0 mm"}),
                         "  12   dropped_lift  (object rose 0 mm)")


if __name__ == "__main__":
    unittest.main()
