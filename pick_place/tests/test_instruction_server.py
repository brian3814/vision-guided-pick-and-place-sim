"""instruction_server.py: a sentence and the scene to Claude, and Claude's answer checked against the
scene, with a stand-in for Claude (no API call, no key, no cost; standard library only).

    python -m unittest discover -s pick_place/tests
"""

import copy
import json
import pathlib
import sys
import tempfile
import unittest
import urllib.error
import urllib.request
from types import SimpleNamespace

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import instruction_server as ins  # noqa: E402

SCENE = {"objects": [{"name": "mug_A07RDPW843", "kind": "mug"}],
         "spots": [{"name": "green", "xy": [0.75, 0.35]}, {"name": "blue", "xy": [0.5, 0.5]}],
         "table": {"x": [-0.35, 1.25], "y": [-0.8, 0.8]},
         "frame": "x: metres forward from the robot's base; y: metres to its left"}


def answer(reply, action=None, stop="end_turn"):
    """A response as the SDK gives it: a thinking block (empty, as by default), then the JSON."""
    text = json.dumps({"reply": reply, "action": action or {"kind": "none"}}, ensure_ascii=False)
    return SimpleNamespace(stop_reason=stop, content=[SimpleNamespace(type="thinking", thinking=""),
                                                       SimpleNamespace(type="text", text=text)])


def place(obj, source="start", **target):
    return {"kind": "place", "object": obj, "target": target, "from": source}


class FakeClaude:
    """beta.messages.create as the SDK's: gives the responses it is handed, keeps each request."""

    def __init__(self, *responses):
        self.responses, self.requests = list(responses), []
        self.beta = SimpleNamespace(messages=SimpleNamespace(create=self.create))

    def create(self, **kw):
        self.requests.append(copy.deepcopy(kw))
        return self.responses.pop(0)


class InterpretTest(unittest.TestCase):
    def interpret(self, *responses, text="把杯子放到藍色標記上", scene=SCENE, **kw):
        self.claude = FakeClaude(*responses)
        self.it = ins.Interpreter(self.claude, **kw)
        return self.it.interpret("page", text, scene)

    def test_the_sentence_goes_with_the_scene_in_a_fixed_form(self):
        self.interpret(answer("好的", place("mug_A07RDPW843", spot="blue")))
        r = self.claude.requests[0]
        self.assertEqual((r["model"], r["output_config"]["effort"]), ("claude-opus-5-5", "low"))
        self.assertEqual(r["output_config"]["format"], {"type": "json_schema", "schema": ins.SCHEMA})
        self.assertEqual((r["betas"], r["fallbacks"]), ([ins.FALLBACK_BETA], "default"))
        self.assertEqual(r["system"], ins.SYSTEM)
        scene_text, said = r["messages"][0]["content"]
        self.assertEqual(json.loads(scene_text["text"].removeprefix("Scene now:\n")), SCENE)
        self.assertEqual(said["text"], "把杯子放到藍色標記上")

    def test_the_operators_language_goes_before_the_sentence(self):
        self.claude = FakeClaude(answer("要放到哪裡？"))
        ins.Interpreter(self.claude).interpret("page", "放好", SCENE, language="zh-TW")
        _, language, said = self.claude.requests[0]["messages"][0]["content"]
        self.assertEqual((language["text"], said["text"]), ("(The operator's language: zh-TW.)", "放好"))

    def test_a_move_to_a_spot(self):
        out = self.interpret(answer("把 mug 放到 blue 標記上，確認嗎？", place("mug_A07RDPW843", spot="blue")))
        self.assertEqual({k: v for k, v in out.items() if k != "details"}, {"reply": "把 mug 放到 blue 標記上，確認嗎？",
                               "action": place("mug_A07RDPW843", spot="blue"), "problem": None})

    def test_an_object_named_by_its_kind(self):
        out = self.interpret(answer("ok", place("Mug", spot="green")))
        self.assertEqual(out["action"]["object"], "mug_A07RDPW843")

    def test_a_free_target_on_the_table(self):
        out = self.interpret(answer("ok", place("mug_A07RDPW843", x=0.5, y=0.4)), text="藍色標記左邊 10 公分")
        self.assertEqual(out["action"]["target"], {"x": 0.5, "y": 0.4})

    def test_a_question_back_is_no_move(self):
        out = self.interpret(answer("要放到哪一個標記？綠色或藍色。"), text="把杯子放好")
        self.assertEqual({k: v for k, v in out.items() if k != "details"},
                         {"reply": "要放到哪一個標記？綠色或藍色。", "action": None, "problem": None})

    def test_the_conversation_goes_on_with_what_claude_said(self):
        self.interpret(answer("要放到哪一個標記？"), answer("好", place("mug_A07RDPW843", spot="green")),
                       text="把杯子放好")
        out = self.it.interpret("page", "綠色", SCENE)
        self.assertEqual(out["action"], place("mug_A07RDPW843", spot="green"))
        sent = self.claude.requests[1]["messages"]
        self.assertEqual([m["role"] for m in sent], ["user", "assistant", "user"])
        self.assertEqual(sent[1]["content"][0].type, "thinking")  # Claude's turn as it came, thinking included
        self.assertEqual(sent[2]["content"][1]["text"], "綠色")

    def test_a_move_the_scene_cannot_take_is_sent_back_once(self):
        out = self.interpret(answer("ok", place("mug_A07RDPW843", spot="red")),
                             answer("ok", place("mug_A07RDPW843", spot="green")))
        self.assertEqual(out["action"], place("mug_A07RDPW843", spot="green"))
        correction = self.claude.requests[1]["messages"][-1]
        self.assertEqual(correction["role"], "user")
        self.assertIn("there is no spot 'red'; the spots are green, blue", correction["content"])

    def test_the_details_say_what_each_request_gave(self):
        first = answer("ok", place("mug_A07RDPW843", spot="red"))
        first.usage, first.model = SimpleNamespace(input_tokens=1830, output_tokens=96), "claude-opus-5-5"
        out = self.interpret(first, answer("ok", place("mug_A07RDPW843", spot="green")))
        details = out["details"]
        self.assertEqual(details["model"], ins.MODEL)
        self.assertGreaterEqual(details["seconds"], 0)
        self.assertEqual(details["tries"][0], {"model": "claude-opus-5-5", "stop": "end_turn", "input_tokens": 1830,
                                               "output_tokens": 96, "action": place("mug_A07RDPW843", spot="red"),
                                               "sent_back": "there is no spot 'red'; the spots are green, blue"})
        self.assertEqual((details["tries"][1]["action"], "sent_back" in details["tries"][1]),
                         (place("mug_A07RDPW843", spot="green"), False))
        json.dumps(out)

    def test_a_declined_sentence_has_details_too(self):
        out = self.interpret(answer("", stop="refusal"))
        self.assertEqual([t["stop"] for t in out["details"]["tries"]], ["refusal"])

    def test_a_plan_of_moves_in_order(self):
        plan = {"kind": "plan", "moves": [place("Mug", spot="green"), place("mug_A07RDPW843", x=0.6, y=0.0)]}
        out = self.interpret(answer("先放綠色，再放到 (0.6, 0)，每次都從起點開始。", plan), text="杯子先放綠色再放到 0.6, 0")
        self.assertEqual(out["action"], {"kind": "plan", "moves": [place("mug_A07RDPW843", spot="green"),
                                                                   place("mug_A07RDPW843", x=0.6, y=0.0)]})
        self.assertIn("plan", json.dumps(self.claude.requests[0]["output_config"]["format"]["schema"]))

    def test_a_plan_with_a_wrong_move_is_sent_back_with_which(self):
        bad = {"kind": "plan", "moves": [place("mug_A07RDPW843", spot="green"), place("mug_A07RDPW843", spot="red")]}
        out = self.interpret(answer("ok", bad), answer("ok", place("mug_A07RDPW843", spot="blue")))
        self.assertEqual(out["details"]["tries"][0]["sent_back"], "move 2: there is no spot 'red'; the spots are green, blue")
        self.assertEqual(out["action"], place("mug_A07RDPW843", spot="blue"))

    def test_a_plan_of_one_move_is_that_move(self):
        out = self.interpret(answer("ok", {"kind": "plan", "moves": [place("mug_A07RDPW843", spot="blue")]}))
        self.assertEqual(out["action"], place("mug_A07RDPW843", spot="blue"))

    def test_two_wrong_moves_make_no_move(self):
        out = self.interpret(answer("ok", place("cup", spot="green")), answer("ok", place("cup", spot="green")))
        self.assertIsNone(out["action"])
        self.assertEqual(out["problem"], "there is no object 'cup' in the scene; it has mug_A07RDPW843 (mug)")
        self.assertEqual(len(self.claude.requests), 2)

    def test_off_the_table(self):
        out = self.interpret(answer("ok", place("mug_A07RDPW843", x=2.0, y=0.0)),
                             answer("ok", place("mug_A07RDPW843", x=1.3, y=0.0)))
        self.assertEqual(out["problem"], "(1.300, 0.000) is off the table (x -0.35 to 1.25, y -0.8 to 0.8)")

    def test_two_objects_of_a_kind_must_be_named(self):
        scene = dict(SCENE, objects=[{"name": "mug_A", "kind": "mug"}, {"name": "mug_B", "kind": "mug"}])
        out = self.interpret(answer("ok", place("mug", spot="green")), answer("ok", place("mug_B", spot="green")),
                             scene=scene)
        self.assertEqual(out["action"]["object"], "mug_B")
        self.assertIn("(more than one of that kind)", self.claude.requests[1]["messages"][-1]["content"])

    def test_a_declined_sentence_leaves_no_trace(self):
        out = self.interpret(answer("", stop="refusal"), answer("好", place("mug_A07RDPW843", spot="green")))
        self.assertEqual((out["action"], out["problem"]), (None, "declined"))
        self.it.interpret("page", "放到綠色", SCENE)
        self.assertEqual([m["role"] for m in self.claude.requests[1]["messages"]], ["user"])

    def test_cut_off_or_out_of_form_is_an_error(self):
        with self.assertRaisesRegex(ins.InstructionError, "cut off"):
            self.interpret(answer("", stop="max_tokens"))
        self.assertEqual(self.it.sessions["page"], [])
        bad = SimpleNamespace(stop_reason="end_turn", content=[SimpleNamespace(type="text", text="sure!")])
        with self.assertRaisesRegex(ins.InstructionError, "not in the agreed form: 'sure!'"):
            self.interpret(bad)

    def test_a_long_conversation_starts_afresh(self):
        self.interpret(*[answer("?") for _ in range(3)], max_turns=2)
        self.it.interpret("page", "2", SCENE)
        self.it.interpret("page", "3", SCENE)
        self.assertEqual([len(r["messages"]) for r in self.claude.requests], [1, 3, 1])

    def test_forget(self):
        self.interpret(answer("?"), answer("?"))
        self.it.forget("page")
        self.it.interpret("page", "again", SCENE)
        self.assertEqual(len(self.claude.requests[1]["messages"]), 1)

    def test_what_cannot_be_asked(self):
        for scene, text, problem in ((SCENE, "  ", "nothing was said"),
                                     (dict(SCENE, objects=[]), "x", "no objects"),
                                     ({"objects": SCENE["objects"]}, "x", "no x range")):
            with self.assertRaisesRegex(ins.InstructionError, problem):
                self.interpret(text=text, scene=scene)


class ServiceTest(unittest.TestCase):
    def setUp(self):
        import threading

        self.claude = FakeClaude(answer("把 mug 放到 blue 標記上？", place("mug_A07RDPW843", spot="blue")),
                                 answer("?"))
        self.srv = ins.server(ins.Interpreter(self.claude))
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()
        self.addCleanup(self.srv.server_close)
        self.addCleanup(self.srv.shutdown)
        self.url = f"http://127.0.0.1:{self.srv.server_address[1]}"

    def post(self, path, body):
        req = urllib.request.Request(self.url + path, data=json.dumps(body).encode(), method="POST",
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=10) as resp:
                return resp.status, json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as e:
            with e:
                return e.code, json.loads(e.read().decode("utf-8"))

    def test_over_http(self):
        status, out = self.post("/interpret", {"session": "p", "text": "把杯子放到藍色標記上", "scene": SCENE,
                                               "language": "zh-TW"})
        self.assertEqual((status, out["reply"], out["action"]),
                         (200, "把 mug 放到 blue 標記上？", place("mug_A07RDPW843", spot="blue")))
        self.assertIn("zh-TW", self.claude.requests[0]["messages"][0]["content"][1]["text"])
        self.assertEqual(self.post("/forget", {"session": "p"}), (200, {"ok": True}))
        self.post("/interpret", {"session": "p", "text": "again", "scene": SCENE})
        self.assertEqual(len(self.claude.requests[1]["messages"]), 1)

    def test_errors_are_400(self):
        self.assertEqual(self.post("/interpret", {"text": "x", "scene": {}}),
                         (400, {"error": "InstructionError: the scene has no objects"}))
        self.assertEqual(self.post("/act", {})[0], 400)


class StartTest(unittest.TestCase):
    """What the service reads before it starts: .env, and whether there are credentials."""

    def dotenv(self, text: str) -> pathlib.Path:
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        path = pathlib.Path(folder.name) / ".env"
        path.write_text(text, encoding="utf-8")
        return path

    def test_settings_are_read_from_dotenv(self):
        path = self.dotenv("# Claude\nANTHROPIC_API_KEY=sk-test-1\n\nexport A_QUOTED = \"two words # kept\"\n"
                           "B_SINGLE='x=y'\nC_BARE=plain # a comment\n")
        environ = {}
        self.assertEqual(ins.load_dotenv(path, environ), ["ANTHROPIC_API_KEY", "A_QUOTED", "B_SINGLE", "C_BARE"])
        self.assertEqual(environ, {"ANTHROPIC_API_KEY": "sk-test-1", "A_QUOTED": "two words # kept",
                                   "B_SINGLE": "x=y", "C_BARE": "plain"})

    def test_the_environment_wins_unless_it_is_empty(self):
        path = self.dotenv("ANTHROPIC_API_KEY=from-file\nOTHER=from-file\n")
        environ = {"ANTHROPIC_API_KEY": "from-environment", "OTHER": ""}
        self.assertEqual(ins.load_dotenv(path, environ), ["OTHER"])
        self.assertEqual(environ, {"ANTHROPIC_API_KEY": "from-environment", "OTHER": "from-file"})

    def test_lines_that_are_not_settings_are_skipped(self):
        path = self.dotenv("just words\n=no name\nbad name=1\n#COMMENTED=1\nGOOD=1\n")
        environ = {}
        self.assertEqual(ins.load_dotenv(path, environ), ["GOOD"])

    def test_without_the_file_nothing_is_read(self):
        environ = {}
        self.assertEqual(ins.load_dotenv(pathlib.Path(tempfile.gettempdir()) / "no-such-dir" / ".env", environ), [])
        self.assertEqual(environ, {})

    def test_credentials_are_a_key_a_token_or_a_profile(self):
        none = {"api_key": None, "auth_token": None, "credentials": None}
        self.assertFalse(ins.has_credentials(SimpleNamespace(**none)))
        self.assertFalse(ins.has_credentials(SimpleNamespace(**{**none, "api_key": ""})))
        for given in ({"api_key": "sk-test"}, {"auth_token": "t"}, {"credentials": object()}):
            self.assertTrue(ins.has_credentials(SimpleNamespace(**{**none, **given})), given)


if __name__ == "__main__":
    unittest.main()
