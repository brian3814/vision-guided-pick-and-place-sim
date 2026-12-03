"""conversation.Conversation with the real controller, a fake cell and a fake instruction service: no
Isaac Sim, no Claude.

    python -m unittest discover -s pick_place/tests
"""

import asyncio
import json
import pathlib
import sys
import threading
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import cell_layout  # noqa: E402
from cell_control import BUSY, CellControl  # noqa: E402
from conversation import READING, Conversation, HttpService, free_area, kind  # noqa: E402
from fake_cell import LABELS, MENU, FakeCell  # noqa: E402


def place(obj, source="start", **target):
    return {"kind": "place", "object": obj, "target": target, "from": source}


class FakeService:
    """The instruction service: gives the answers it is handed (an exception is raised), keeps each body."""

    def __init__(self, *answers):
        self.answers, self.bodies, self.forgotten = list(answers), [], []
        self.gate: threading.Event | None = None  # an answer waits for it

    def interpret(self, body):
        self.bodies.append(body)
        if self.gate is not None:
            self.gate.wait(5)
        answer = self.answers.pop(0)
        if isinstance(answer, Exception):
            raise answer
        return answer

    def forget(self, session):
        self.forgotten.append(session)


class ConversationTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.cell = FakeCell()
        self.control = CellControl(self.cell, MENU, LABELS, "truth")
        self.service = FakeService()
        self.talk = Conversation(self.control, self.service)
        self.events: list[dict] = []
        self.control.subscribe(self.events.append)
        await self.control.start()
        self.events.clear()
        self.cell.calls.clear()

    def said(self):
        return [(e["type"], e["text"]) for e in self.events if e["type"] in ("said", "reply")]

    async def say(self, text, *answers, language=None):
        self.service.answers += answers
        problem = self.talk.say(text, language)
        await self.control.settled()
        return problem

    async def test_what_is_said_goes_to_the_service_with_the_scene_as_it_is_now(self):
        await self.say("把杯子放到藍色標記上", {"reply": "好的", "action": None}, language="zh-TW")
        body = self.service.bodies[0]
        self.assertEqual((body["session"], body["text"], body["language"]), ("cell", "把杯子放到藍色標記上", "zh-TW"))
        scene = body["scene"]
        self.assertEqual(scene["objects"], [{"name": "jar", "kind": "jar"}, {"name": "mug", "kind": "mug"},
                                            {"name": "toy", "kind": "toy"}])
        self.assertEqual([s["name"] for s in scene["spots"]], ["green", "blue", "red"])
        self.assertEqual(scene["table"], {"x": [-0.27, 1.17], "y": [-0.72, 0.72]})
        self.assertIn("forward from the arm's base", scene["frame"])
        self.assertEqual({k: scene["current"][k] for k in ("gripper", "object", "place", "can_take_where_it_lies")},
                         {"gripper": "2F-140", "object": "mug", "place": "the green spot", "can_take_where_it_lies": False})
        json.dumps(body)

    async def test_a_move_is_proposed_and_said_in_the_results(self):
        self.assertIsNone(await self.say("put the toy on the blue marker",
                                         {"reply": "I'll put the toy on the blue spot.", "action": place("toy", spot="blue")}))
        self.assertEqual(self.said(), [("said", "you: put the toy on the blue marker"),
                                       ("reply", "Claude: I'll put the toy on the blue spot.")])
        self.assertEqual(self.events[0]["said"], "put the toy on the blue marker")
        reply = self.events[-2]
        self.assertEqual((reply["moves"][0], reply["problem"]),
                         ({"object": "toy", "kind": "toy", "place": {"spot": "blue", "xy": [0.5, 0.55]},
                           "where": "the blue spot", "from": "start", "text": "toy to the blue spot"}, None))
        state = self.talk.state()
        self.assertEqual((state["waiting"], state["proposal"]), (False, {"moves": reply["moves"], "text": "toy to the blue spot"}))
        self.assertEqual(self.cell.calls, [])  # nothing is done until it is confirmed

    async def test_the_services_details_go_with_the_reply(self):
        details = {"model": "m", "seconds": 1.5, "tries": [{"stop": "end_turn", "action": place("toy", spot="blue")}]}
        await self.say("toy to blue", {"reply": "ok", "action": place("toy", spot="blue"), "details": details})
        await self.say("again", ConnectionRefusedError("refused"))
        self.assertEqual([e["details"] for e in self.events if e["type"] == "reply"], [details, None])

    async def test_a_plan_is_proposed_and_carried_out_one_cycle_a_move(self):
        plan = {"kind": "plan", "moves": [place("toy", spot="blue"), place("mug", x=0.5, y=0.65)]}
        await self.say("toy to blue, then the mug 10 cm left of it", {"reply": "ok", "action": plan})
        proposal = self.talk.state()["proposal"]
        self.assertEqual(proposal["text"], "toy to the blue spot, then mug to (0.500, 0.650)")
        self.assertEqual([m["where"] for m in proposal["moves"]], ["the blue spot", "(0.500, 0.650)"])
        self.assertIsNone(self.talk.confirm())
        await self.control.settled()
        self.assertEqual([c for c in self.cell.calls if c[0] == "cycle"],
                         [("cycle", 0, "start pose 0 (move 1/2)"), ("cycle", 1, "start pose 1 (move 2/2)")])
        confirmed = [e for e in self.events if e["type"] == "confirmed"][0]
        self.assertEqual(confirmed["text"], "confirmed: toy to the blue spot, then mug to (0.500, 0.650), in 2 cycles, one a move")

    async def test_claude_reads_whether_a_move_goes_on_from_where_the_last_left_it(self):
        self.addCleanup(lambda: [cell_layout.remove_spot(n) for n in list(cell_layout.added_spots())])
        cell_layout.add_spot("t1", (0.6, -0.1), (1.0, 0.8, 0.0))
        cell_layout.add_spot("t2", (0.4, 0.4), (0.0, 1.0, 1.0))
        plan = {"kind": "plan", "moves": [place("mug", spot="t1"), place("mug", "where_it_lies", spot="t2")]}
        await self.say("杯子先放 t1，接著從 t1 移到 t2", {"reply": "ok", "action": plan})
        self.assertEqual(self.talk.state()["proposal"]["text"], "mug to the t1 spot, then mug from where it lies to the t2 spot")
        self.talk.confirm()
        await self.control.settled()
        self.assertEqual([c for c in self.cell.calls if c[0] == "cycle"],
                         [("cycle", 0, "start pose 0 (move 1/2)"), ("cycle", 1, "where it lies (move 2/2)")])
        current = self.talk.state()["scene"]["current"]
        self.assertEqual((current["object_at"], current["can_take_where_it_lies"]),
                         ("where the last move left it, on the t2 spot, at (0.400, 0.400)", True))

    async def test_a_move_from_where_it_lies_that_cannot_be_is_not_proposed(self):
        await self.say("move it on to blue", {"reply": "ok", "action": place("mug", "where_it_lies", spot="blue")})
        self.assertIsNone(self.talk.state()["proposal"])
        self.assertEqual(self.said()[-1],
                         ("reply", "Claude: ok  (mug cannot be taken where it lies: the object is at its start spot)"))

    async def test_a_plan_with_a_move_the_cell_cannot_take_is_not_proposed(self):
        plan = {"kind": "plan", "moves": [place("toy", spot="blue"), place("valve", spot="red")]}
        await self.say("x", {"reply": "ok", "action": plan})
        self.assertIsNone(self.talk.state()["proposal"])
        self.assertEqual(self.said()[-1], ("reply", "Claude: ok  (move 2: valve is not offered with the 2F-140)"))

    async def test_a_point_is_proposed_as_a_place_on_the_table(self):
        await self.say("10 cm left of blue", {"reply": "ok", "action": place("mug", x=0.5, y=0.65)})
        self.assertEqual(self.talk.state()["proposal"]["text"], "mug to (0.500, 0.650)")

    async def test_while_claude_reads_it_says_so_and_takes_no_other_sentence(self):
        self.service.gate = threading.Event()
        self.service.answers.append({"reply": "?", "action": None})
        self.talk.say("hello")
        self.assertTrue(self.talk.state()["waiting"])
        self.assertEqual([e["type"] for e in self.events], ["said", "state"])  # the views hear of it at once
        self.assertEqual(self.talk.say("again"), "wait for the answer to what was said before")
        self.service.gate.set()
        await self.control.settled()
        self.assertFalse(self.talk.state()["waiting"])

    async def test_while_claude_reads_the_controls_are_held(self):
        self.service.gate = threading.Event()
        self.service.answers.append({"reply": "ok", "action": place("toy", spot="blue")})
        self.talk.say("toy to blue")
        self.assertEqual(self.control.state()["held"], READING)
        for problem in (self.control.run(1), self.control.choose_object("toy"), self.control.choose_place(spot="red"),
                        self.control.set_pose(4), self.control.choose_gripper("onrobot_rg2")):
            self.assertEqual(problem, READING)
        self.service.gate.set()
        await self.control.settled()
        self.assertIsNone(self.control.state()["held"])
        self.assertEqual(self.cell.calls, [])  # nothing reached the cell meanwhile
        self.assertIsNone(self.control.run(1))  # free again
        await self.control.settled()

    async def test_nothing_can_be_said_while_cycles_run(self):
        self.cell.gate = asyncio.Event()
        self.control.run(1)
        await asyncio.sleep(0)
        self.assertEqual(self.talk.say("toy to blue"), BUSY)
        self.assertEqual([e for e in self.events if e["type"] == "said"], [])
        self.cell.gate.set()
        await self.control.settled()

    async def test_nothing_can_be_said_while_a_confirmed_move_runs(self):
        await self.say("toy to blue", {"reply": "ok", "action": place("toy", spot="blue")})
        self.cell.gate = asyncio.Event()
        self.talk.confirm()
        await asyncio.sleep(0)
        self.assertEqual(self.control.state()["by"], "conversation")
        self.assertEqual(self.talk.say("and the mug"), BUSY)
        self.assertEqual(self.control.run(1), BUSY)
        self.cell.gate.set()
        await self.control.settled()

    async def test_an_answer_not_in_the_agreed_form_frees_the_controls_too(self):
        await self.say("x", {"reply": "ok", "action": "place the toy"})
        self.assertEqual(self.said()[-1], ("reply", "Claude: ok  (the move is not in the agreed form)"))
        self.assertEqual((self.control.state()["held"], self.talk.state()["waiting"]), (None, False))

    async def test_a_question_back_proposes_nothing_and_drops_the_last_proposal(self):
        await self.say("toy to blue", {"reply": "ok", "action": place("toy", spot="blue")})
        await self.say("hmm", {"reply": "Which object?", "action": None})
        self.assertIsNone(self.talk.state()["proposal"])
        self.assertEqual(self.said()[-1], ("reply", "Claude: Which object?"))

    async def test_a_move_the_cell_cannot_take_is_not_proposed_and_says_why(self):
        cases = [(place("valve", spot="blue"), "valve is not offered with the 2F-140"),
                 (place("toy", spot="purple"), "there is no spot 'purple'"),
                 (place("toy", x=0.1, y=0.1), "(0.100, 0.100) is within 0.3 m of the arm's base"),
                 (place("toy", x=1.2, y=0.0), "(1.200, 0.000) is off the table or within 8 cm of its edge"),
                 ({"kind": "place", "object": "toy"}, "the move has no place")]
        for action, why in cases:
            with self.subTest(why=why):
                await self.say("do it", {"reply": "ok", "action": action})
                reply = [e for e in self.events if e["type"] == "reply"][-1]
                self.assertIsNone(reply["moves"])
                self.assertTrue(reply["problem"].startswith(why), reply["problem"])
                self.assertTrue(reply["text"].startswith(f"Claude: ok  ({why}"), reply["text"])
                self.assertIsNone(self.talk.state()["proposal"])

    async def test_a_service_that_does_not_answer_is_said_in_the_results(self):
        await self.say("hello", ConnectionRefusedError("refused"))
        self.assertEqual(self.said()[-1], ("reply", "Claude: (no answer)  (the instruction service did not answer: refused)"))
        self.assertFalse(self.talk.state()["waiting"])
        await self.say("hello again", {"reply": "Hi", "action": None})  # and it goes on
        self.assertEqual(self.said()[-1], ("reply", "Claude: Hi"))

    async def test_a_reason_from_the_service_is_said_with_the_reply(self):
        await self.say("x", {"reply": "Claude declined to answer that.", "action": None, "problem": "declined"})
        self.assertEqual(self.said()[-1], ("reply", "Claude: Claude declined to answer that.  (declined)"))

    async def test_nothing_said_is_refused(self):
        self.assertEqual(self.talk.say("   "), "nothing was said")
        self.assertEqual(self.events, [])

    async def test_a_confirmed_move_is_carried_out_in_one_cycle(self):
        await self.say("toy to blue", {"reply": "ok", "action": place("toy", spot="blue")})
        self.assertIsNone(self.talk.confirm())
        self.assertIsNone(self.talk.state()["proposal"])
        await self.control.settled()
        self.assertEqual(self.cell.calls, [("load_object", "toy"), ("set_place", "blue"), ("show", 0),
                                           ("begin_run",), ("cycle", 0, "start pose 0"), ("show", 1, "where it lies")])
        self.assertEqual([e["type"] for e in self.events if e["type"] not in ("state",)],
                         ["said", "reply", "confirmed", "heading", "result"])
        confirmed = [e for e in self.events if e["type"] == "confirmed"][0]
        self.assertEqual((confirmed["text"], confirmed["moves"][0]["object"]), ("confirmed: toy to the blue spot, in one cycle", "toy"))
        self.assertEqual(self.talk.confirm(), "nothing to confirm")

    async def test_a_move_confirmed_while_cycles_run_waits_for_them(self):
        await self.say("toy to blue", {"reply": "ok", "action": place("toy", spot="blue")})
        self.cell.gate = asyncio.Event()
        self.control.run(1)
        await asyncio.sleep(0)
        self.assertEqual(self.talk.confirm(), BUSY)
        self.assertIsNotNone(self.talk.state()["proposal"])  # kept, to confirm after
        self.cell.gate.set()
        await self.control.settled()
        self.assertIsNone(self.talk.confirm())
        await self.control.settled()

    async def test_a_proposal_can_be_dismissed(self):
        self.assertEqual(self.talk.dismiss(), "nothing to dismiss")
        await self.say("toy to blue", {"reply": "ok", "action": place("toy", spot="blue")})
        self.assertIsNone(self.talk.dismiss())
        self.assertIsNone(self.talk.state()["proposal"])
        self.assertEqual([e["text"] for e in self.events if e["type"] == "dismissed"], ["dismissed: toy to the blue spot"])
        self.assertEqual(self.talk.confirm(), "nothing to confirm")

    async def test_the_state_shows_the_scene_claude_gets_next(self):
        self.assertEqual(self.talk.state()["scene"], self.talk.scene())
        self.control.choose_place(spot="red")
        await self.control.settled()
        self.assertEqual(self.talk.state()["scene"]["current"], {
            "gripper": "2F-140", "object": "mug", "place": "the red spot", "object_at": "at its start spot, at (0.750, -0.350)",
            "can_take_where_it_lies": False, "why_not_where_it_lies": "the object is at its start spot"})

    async def test_at_start_the_services_conversation_starts_afresh(self):
        await self.talk.start()
        self.assertEqual(self.service.forgotten, ["cell"])

    async def test_a_service_not_up_at_start_is_no_matter(self):
        self.service.forget = lambda session: (_ for _ in ()).throw(ConnectionRefusedError("refused"))
        await self.talk.start()


class KindTest(unittest.TestCase):
    def test_an_objects_kind_is_its_name_without_the_id(self):
        self.assertEqual([kind(n) for n in ("mug_A07RDPW843", "toy_block_6MPL7NVFVU", "toy")], ["mug", "toy block", "toy"])

    def test_a_free_point_is_inside_the_tables_edge(self):
        self.assertEqual(free_area(), {"x": [-0.27, 1.17], "y": [-0.72, 0.72]})


class HttpServiceTest(unittest.TestCase):
    """HttpService against a stand-in for instruction_server.py, over HTTP."""

    def setUp(self):
        self.bodies = []
        test = self

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):  # noqa: N802
                body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                test.bodies.append((self.path, body))
                status, out = (200, {"reply": "好", "action": None}) if body.get("text") != "bad" else \
                    (400, {"error": "InstructionError: the scene has no objects"})
                data = json.dumps(out, ensure_ascii=False).encode()
                self.send_response(status)
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def log_message(self, format, *args):  # noqa: A002
                pass

        self.srv = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()
        self.addCleanup(self.srv.server_close)
        self.addCleanup(self.srv.shutdown)
        self.service = HttpService(f"http://127.0.0.1:{self.srv.server_address[1]}/", timeout=5)

    def test_interpret_and_forget(self):
        self.assertEqual(self.service.interpret({"text": "放好"}), {"reply": "好", "action": None})
        self.service.forget("cell")
        self.assertEqual(self.bodies, [("/interpret", {"text": "放好"}), ("/forget", {"session": "cell"})])

    def test_the_services_error_is_raised_with_its_words(self):
        with self.assertRaisesRegex(RuntimeError, "^InstructionError: the scene has no objects$"):
            self.service.interpret({"text": "bad"})

    def test_no_service_is_an_error(self):
        self.srv.shutdown()
        self.srv.server_close()
        with self.assertRaises(OSError):
            HttpService(self.service.url, timeout=2).interpret({"text": "x"})


if __name__ == "__main__":
    unittest.main()
