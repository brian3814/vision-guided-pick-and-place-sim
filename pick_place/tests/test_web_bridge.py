"""web_bridge.WebBridge with the real controller, a fake cell and a fake viewport: no Isaac Sim needed.

    python -m unittest discover -s pick_place/tests
"""

import asyncio
import json
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import cell_layout  # noqa: E402
import web_bridge  # noqa: E402
from cell_control import BUSY, CellControl  # noqa: E402
from fake_cell import LABELS, MENU, FakeCell  # noqa: E402
from conversation import NO_SERVICE, Conversation  # noqa: E402
from fake_viewport import WRIST_CAMERA, FakeViewport, pinhole_down  # noqa: E402
from test_conversation import FakeService, place  # noqa: E402
from viewport_cameras import PERSPECTIVE, ViewportCameras  # noqa: E402
from web_bridge import EVENT, NO_VIEW, PROTOCOL, STATE, WebBridge  # noqa: E402


class BridgeTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.cell = FakeCell()
        self.control = CellControl(self.cell, MENU, LABELS, "camera")
        self.sent: list[tuple[str, dict]] = []
        self.clock = iter(range(1000, 100000))
        self.viewport = FakeViewport()
        self.bridge = WebBridge(self.control, lambda kind, payload: self.sent.append((kind, payload)),
                                clock=lambda: float(next(self.clock)), view=ViewportCameras(self.viewport))
        await self.control.start()

    def of(self, kind):
        return [payload for k, payload in self.sent if k == kind]

    async def test_hello_answers_with_the_events_so_far_and_the_state(self):
        answer = self.bridge.handle("hello", {"request_id": "r1"})
        self.assertEqual((answer["ok"], answer["protocol"], answer["request_id"]), (True, PROTOCOL, "r1"))
        self.assertEqual(answer["log"], [{"type": "heading", "gripper": "robotiq_2f_140", "object": "mug",
                                          "text": "2F-140 x mug", "at": 1000.0}])
        self.assertTrue(answer["state"]["status"].endswith("Ready."))

    async def test_events_go_to_the_page_stamped_and_are_kept_for_the_next_hello(self):
        self.cell.outcomes = ["placed", "dropped_lift"]
        self.assertTrue(self.bridge.handle("run", {"n": 2})["ok"])
        await self.control.settled()
        events = [p["event"] for p in self.of(EVENT)]
        self.assertEqual([(e["type"], e.get("pose")) for e in events], [("heading", None), ("result", 0), ("result", 1)])
        self.assertTrue(all("at" in e for e in events))
        self.assertEqual(self.bridge.handle("hello")["log"], events)

    async def test_state_goes_to_the_page_only_when_it_changed(self):
        states = [p["state"] for p in self.of(STATE)]
        self.assertTrue(states)
        self.assertTrue(all(a != b for a, b in zip(states, states[1:])))
        self.control._changed()  # the same state again
        self.assertEqual(len(self.of(STATE)), len(states))

    async def test_state_is_not_kept_in_the_log(self):
        self.bridge.handle("pose", {"pose": 3})
        await self.control.settled()
        self.assertEqual([e["type"] for e in self.bridge.handle("hello")["log"]], ["heading"])

    async def test_each_action_reaches_the_controller(self):
        self.assertTrue(self.bridge.handle("object", {"name": "toy"})["ok"])
        await self.control.settled()
        self.assertTrue(self.bridge.handle("gripper", {"name": "onrobot_rg2"})["ok"])
        await self.control.settled()
        self.assertTrue(self.bridge.handle("pose", {"pose": "5"})["ok"])
        await self.control.settled()
        self.cell.gate = asyncio.Event()
        self.assertTrue(self.bridge.handle("run", {"n": 3})["ok"])
        await asyncio.sleep(0)
        answer = self.bridge.handle("stop")
        self.assertTrue(answer["ok"])
        self.assertTrue(answer["state"]["stopping"])
        self.cell.gate.set()
        await self.control.settled()
        self.assertEqual([c for c in self.cell.calls if c[0] != "show"],
                         [("load_object", "toy"), ("build", "onrobot_rg2", "toy"), ("begin_run",),
                          ("cycle", 5, "start pose 5 (1/3)")])

    async def test_the_place_action_takes_a_spot_or_a_point(self):
        answer = self.bridge.handle("place", {"spot": "blue"})
        self.assertEqual((answer["ok"], answer["state"]["place"]["spot"]), (True, "blue"))
        await self.control.settled()
        answer = self.bridge.handle("place", {"x": "0.6", "y": 0})
        self.assertEqual((answer["ok"], answer["state"]["place"]),
                         (True, {"spot": None, "xy": [0.6, 0.0], "text": "(0.600, 0.000)"}))
        await self.control.settled()
        self.assertEqual([c for c in self.cell.calls if c[0] == "set_place"],
                         [("set_place", "blue"), ("set_place", "(0.600, 0.000)")])
        self.assertEqual([p["event"]["text"] for p in self.of(EVENT)][-2:], ["2F-140 x mug, to the blue spot",
                                                                              "2F-140 x mug, to (0.600, 0.000)"])

    async def test_a_place_the_object_cannot_go_to_is_refused_with_why(self):
        for args, error in [({"x": 0.6}, "a point needs both x and y"),
                            ({"spot": "blue", "x": 0.6, "y": 0.0}, "a place is a spot, or a point x, y"),
                            ({"x": 1.5, "y": 0.0}, "(1.500, 0.000) is off the table"),
                            ({"spot": "purple"}, "there is no spot 'purple'"),
                            ({"x": "left", "y": 0}, "place: ")]:
            answer = self.bridge.handle("place", args)
            self.assertFalse(answer["ok"], args)
            self.assertTrue(answer["error"].startswith(error), answer["error"])
            self.assertEqual(answer["state"]["place"]["spot"], "green")

    async def test_a_click_in_the_view_puts_the_object_down_on_the_table_there(self):
        answer = self.bridge.handle("place_at", {"u": 0.6, "v": "0.3"})  # the fake viewport looks straight down
        self.assertEqual((answer["ok"], answer["state"]["place"]),
                         (True, {"spot": None, "xy": [0.7, 0.3], "text": "(0.700, 0.300)"}))
        await self.control.settled()
        self.assertEqual([c for c in self.cell.calls if c[0] == "set_place"], [("set_place", "(0.700, 0.300)")])
        self.assertEqual(self.of(EVENT)[-1]["event"]["text"], "2F-140 x mug, to (0.700, 0.300)")

    async def test_a_click_that_is_no_place_on_the_table_is_refused_with_why(self):
        for args, error in [({"u": 1.0, "v": 0.5}, "(1.500, 0.000) is off the table"),
                            ({"u": 1.2, "v": 0.5}, "(1.200, 0.500) is not in the view"),
                            ({"u": 0.5}, "place_at: "),
                            ({"u": "left", "v": 0.5}, "place_at: ")]:
            answer = self.bridge.handle("place_at", args)
            self.assertFalse(answer["ok"], args)
            self.assertTrue(answer["error"].startswith(error), answer["error"])
            self.assertEqual(answer["state"]["place"]["spot"], "green")
        self.viewport.matrix = pinhole_down(at=(0.5, 0.0, -1.0))  # under the table
        self.assertEqual(self.bridge.handle("place_at", {"u": 0.5, "v": 0.5})["error"],
                         "the view does not look down on the table's top there")
        bridge = WebBridge(self.control)
        self.assertEqual(bridge.handle("place_at", {"u": 0.5, "v": 0.5})["error"], "no viewport to point in")
        bridge.close()

    async def test_an_action_refused_says_why_with_the_state(self):
        self.cell.gate = asyncio.Event()
        self.bridge.handle("run", {"n": 1})
        answer = self.bridge.handle("object", {"name": "toy"})
        self.assertEqual((answer["ok"], answer["error"]), (False, BUSY))
        self.assertTrue(answer["state"]["busy"])
        self.cell.gate.set()
        await self.control.settled()

    async def test_a_request_handed_over_twice_runs_once(self):
        first = self.bridge.handle("run", {"n": 1, "request_id": "abc"})
        again = self.bridge.handle("run", {"n": 1, "request_id": "abc"})
        await self.control.settled()
        self.assertIs(first, again)
        self.assertTrue(first["ok"])
        self.assertEqual([c[0] for c in self.cell.calls].count("cycle"), 1)

    async def test_only_the_last_answers_are_kept(self):
        for k in range(web_bridge.ANSWERS_KEPT + 5):
            self.bridge.handle("hello", {"request_id": f"r{k}"})
        self.assertEqual(len(self.bridge._answered), web_bridge.ANSWERS_KEPT)
        self.assertNotIn("r0", self.bridge._answered)

    async def test_the_state_carries_the_viewports_cameras(self):
        for state in [p["state"] for p in self.of(STATE)] + [self.bridge.handle("hello")["state"]]:
            self.assertEqual(state["view"]["camera"], PERSPECTIVE)
            self.assertEqual([c["name"] for c in state["view"]["cameras"]],
                             ["Perspective", "Top", "Front", "Right", "WristCamera"])
            self.assertEqual(state["view"]["unit"], "m")

    async def test_the_camera_action_switches_the_viewports_camera(self):
        answer = self.bridge.handle("camera", {"path": WRIST_CAMERA})
        self.assertEqual((answer["ok"], answer["state"]["view"]["camera"]), (True, WRIST_CAMERA))
        self.assertEqual(self.viewport.told, [WRIST_CAMERA])
        answer = self.bridge.handle("camera", {"path": "/World/nothing"})
        self.assertEqual((answer["ok"], answer["error"]), (False, "the stage has no camera /World/nothing"))
        self.assertEqual(answer["state"]["view"]["camera"], WRIST_CAMERA)

    async def test_the_grid_is_turned_on_and_off_at_any_time(self):
        self.cell.gate = asyncio.Event()
        self.bridge.handle("run", {"n": 1})
        answer = self.bridge.handle("grid", {"on": True})
        self.assertEqual((answer["ok"], answer["state"]["view"]["grid"], answer["state"]["busy"]), (True, True, True))
        self.cell.gate.set()
        await self.control.settled()
        self.assertFalse(self.bridge.handle("grid", {"on": False})["state"]["view"]["grid"])
        bridge = WebBridge(self.control)
        self.assertEqual(bridge.handle("grid", {"on": True})["error"], "no viewport to draw a grid in")
        bridge.close()

    async def test_the_camera_can_be_switched_while_cycles_run(self):
        self.cell.gate = asyncio.Event()
        self.bridge.handle("run", {"n": 1})
        answer = self.bridge.handle("camera", {"path": WRIST_CAMERA})
        self.assertTrue(answer["ok"])
        self.assertTrue(answer["state"]["busy"])
        self.cell.gate.set()
        await self.control.settled()

    async def test_a_state_sent_after_another_stage_opened_shows_its_cameras(self):
        self.bridge.handle("camera", {"path": WRIST_CAMERA})
        self.viewport.new_stage(extra=())  # the cell built again, on a stage without the wrist camera
        self.control.set_pose(4)
        await self.control.settled()
        view = self.of(STATE)[-1]["state"]["view"]
        self.assertEqual((view["camera"], len(view["cameras"])), (PERSPECTIVE, 4))

    async def test_without_a_viewport_there_are_no_cameras_to_switch(self):
        bridge = WebBridge(self.control)
        self.assertEqual(bridge.handle("hello")["state"]["view"], NO_VIEW)
        answer = bridge.handle("camera", {"path": PERSPECTIVE})
        self.assertEqual((answer["ok"], answer["error"]), (False, "no viewport to switch the camera of"))
        bridge.close()

    async def test_the_page_talks_to_the_cell_through_the_conversation(self):
        service = FakeService({"reply": "I'll put the toy on the blue spot.", "action": place("toy", spot="blue")})
        self.bridge.close()  # the page's bridge is this one
        self.sent.clear()
        bridge = WebBridge(self.control, lambda kind, payload: self.sent.append((kind, payload)),
                           clock=lambda: float(next(self.clock)), talk=Conversation(self.control, service))
        answer = bridge.handle("say", {"text": "toy to blue", "language": "en-GB"})
        conversation = answer["state"]["conversation"]
        self.assertEqual((answer["ok"], conversation["waiting"], conversation["proposal"]), (True, True, None))
        self.assertEqual(conversation["scene"]["current"]["object"], "mug")
        await self.control.settled()
        self.assertEqual(service.bodies[0]["language"], "en-GB")
        self.assertEqual([p["event"]["type"] for p in self.of(EVENT)], ["said", "reply"])
        proposal = self.of(STATE)[-1]["state"]["conversation"]["proposal"]
        self.assertEqual(proposal["text"], "toy to the blue spot")
        answer = bridge.handle("confirm")
        self.assertTrue(answer["ok"])
        self.assertTrue(answer["state"]["busy"])
        self.assertIsNone(answer["state"]["conversation"]["proposal"])
        await self.control.settled()
        self.assertEqual([p["event"]["type"] for p in self.of(EVENT)], ["said", "reply", "confirmed", "heading", "result"])
        self.assertEqual([e["type"] for e in bridge.handle("hello")["log"]][-5:], ["said", "reply", "confirmed", "heading", "result"])
        self.assertEqual(bridge.handle("dismiss")["error"], "nothing to dismiss")
        bridge.close()

    async def test_targets_clicked_in_the_view_are_checked_then_added(self):
        self.addCleanup(lambda: [cell_layout.remove_spot(n) for n in list(cell_layout.added_spots())])
        self.assertEqual({k: v for k, v in self.bridge.handle("table_point", {"u": 0.6, "v": 0.3}).items() if k != "state"},
                         {"ok": True, "point": [0.7, 0.3]})
        answer = self.bridge.handle("add_targets", {"targets": [{"name": "T1", "x": 0.7, "y": 0.3, "colour": "#ff8000"}]})
        self.assertTrue(answer["ok"])
        self.assertEqual([(p["name"], p["colour"]) for p in answer["state"]["places"]][-1], ("t1", [1.0, 0.502, 0.0]))
        await self.control.settled()
        for args, error in [({"targets": [{"name": "t2", "x": 0.4, "y": 0.4, "colour": "orange"}]},
                             "add_targets: 'orange' is not a colour #rrggbb"),
                            ({"targets": [{"name": "t2", "x": 0.4}]}, "add_targets: 'y'"),
                            ({"targets": [{"name": "t1", "x": 0.4, "y": 0.4, "colour": "#ffffff"}]}, "there is a spot 't1' already")]:
            self.assertEqual(self.bridge.handle("add_targets", args)["error"], error)
        self.assertEqual(list(cell_layout.added_spots()), ["t1"])

    async def test_without_an_instruction_service_there_is_no_conversation(self):
        self.assertIsNone(self.bridge.handle("hello")["state"]["conversation"])
        for action, args in (("say", {"text": "hi"}), ("confirm", {}), ("dismiss", {})):
            answer = self.bridge.handle(action, args)
            self.assertEqual((answer["ok"], answer["error"]), (False, NO_SERVICE), action)

    async def test_requests_that_do_not_fit_are_answered_with_an_error(self):
        for action, args, error in [("fly", {}, "unknown action: 'fly'"),
                                    ("camera", {}, "camera: "),
                                    ("run", {}, "run: "),
                                    ("run", {"n": 1, "extra": 2}, "run: "),
                                    ("pose", {"pose": "three"}, "pose: ")]:
            answer = self.bridge.handle(action, args)
            self.assertFalse(answer["ok"], action)
            self.assertTrue(answer["error"].startswith(error), answer["error"])
            self.assertIn("state", answer)
        await self.control.settled()
        self.assertEqual([c for c in self.cell.calls if c[0] == "cycle"], [])

    async def test_everything_sent_is_json(self):
        self.bridge.handle("run", {"n": 1})
        await self.control.settled()
        for kind, payload in self.sent:
            json.dumps(payload)
        json.dumps(self.bridge.handle("hello"))

    async def test_after_close_nothing_is_sent(self):
        self.bridge.close()
        self.sent.clear()
        self.control.set_pose(7)
        await self.control.settled()
        self.assertEqual(self.sent, [])

    async def test_a_page_that_connects_late_gets_the_last_events(self):
        for k in range(web_bridge.LOG_KEPT + 3):
            self.bridge._on_event({"type": "warning", "text": str(k)})
        log = self.bridge.handle("hello")["log"]
        self.assertEqual(len(log), web_bridge.LOG_KEPT)
        self.assertEqual(log[-1]["text"], str(web_bridge.LOG_KEPT + 2))


if __name__ == "__main__":
    unittest.main()
