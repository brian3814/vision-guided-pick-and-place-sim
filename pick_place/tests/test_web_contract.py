"""The messages a web page gets in one session, kept in web/src/cell/contract.json for the page's tests
(web/src/cell/contract.test.ts): the real controller and bridge, with a fake cell and a fake viewport. This test fails
when what the bridge sends changes; then write the file again and see that the page's tests pass:

    python pick_place/tests/test_web_contract.py --write
    cd web && npm test

The session: hello; two cycles (one dropped, with a warning before it); another object; a start pose;
the blue spot; a cycle stopped, with a request and a sentence refused while it runs and the camera
switched; another gripper; a point on the table; a cycle with nothing measured by the camera; a
point clicked in the view; a point of the view checked as a target, on the table and by the pick spot; two targets
added, and one of them chosen; a sentence read as a move to another object and spot, with the controls
refused while Claude reads it, confirmed and run by a policy, its progress in the state as it goes; a move on from where it lies, confirmed and run; a sentence the
instruction service did not answer; a plan of two moves proposed and dismissed; a camera the stage does not have; a point off the table, given
and clicked; nothing to dismiss; an unknown action; hello again, as a page that reloads.
"""

import asyncio
import itertools
import json
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import cell_layout  # noqa: E402
from cell_control import CellControl  # noqa: E402
from conversation import Conversation  # noqa: E402
from fake_cell import LABELS, MENU, FakeCell  # noqa: E402
from fake_viewport import WRIST_CAMERA, FakeViewport  # noqa: E402
from test_conversation import FakeService, place  # noqa: E402
from viewport_cameras import ViewportCameras  # noqa: E402
from web_bridge import RESPONSE, WebBridge  # noqa: E402

CONTRACT = pathlib.Path(__file__).resolve().parents[2] / "web" / "src" / "cell" / "contract.json"


async def session() -> list[dict]:
    """What the page sends (`send`: a request's payload) and gets (`receive`: a message), in order."""
    steps: list[dict] = []
    cell = FakeCell()
    control = CellControl(cell, MENU, LABELS, "camera")
    ticks = itertools.count()
    control.clock = lambda: next(ticks) * 0.1  # a policy's progress goes out every third call or so, the same each time
    clock = itertools.count(1_795_000_000)
    service = FakeService({"reply": "I'll put the valve on the red spot.", "action": place("valve", spot="red"),
                           "details": {"model": "claude-opus-5-5", "seconds": 2.41, "tries": [
                               {"model": "claude-opus-5-5", "stop": "end_turn", "input_tokens": 1830, "output_tokens": 96,
                                "action": place("valve", spot="purple"), "sent_back": "there is no spot 'purple'"},
                               {"model": "claude-opus-5-5", "stop": "end_turn", "input_tokens": 1962, "output_tokens": 88,
                                "action": place("valve", spot="red")}]}},
                          {"reply": "I'll move the valve on from the red spot to t2.",
                           "action": place("valve", "where_it_lies", spot="t2")},
                          ConnectionRefusedError("[WinError 10061] the connection was refused"),
                          {"reply": "The toy to the blue spot, then the valve to t2?",
                           "action": {"kind": "plan", "moves": [place("toy", spot="blue"), place("valve", spot="t2")]}})
    bridge = WebBridge(control, lambda kind, payload: steps.append({"receive": {"event_type": kind, "payload": payload}}),
                       clock=lambda: float(next(clock)), view=ViewportCameras(FakeViewport()),
                       talk=Conversation(control, service))
    ids = itertools.count(1)

    def ask(action: str, **args) -> None:
        request = {"action": action, "request_id": f"r{next(ids)}", **args}
        steps.append({"send": request})
        answer = bridge.handle(action, {k: v for k, v in request.items() if k != "action"})
        steps.append({"receive": {"event_type": RESPONSE, "payload": answer}})

    async def done() -> None:
        await control.settled()

    await control.start()
    ask("hello")
    cell.outcomes, cell.warnings = ["placed", "dropped_lift"], ["the wrist camera had been moved in the stage (3.0 mm); put back on its mount"]
    ask("run", n=2)
    await done()
    ask("object", name="toy")
    await done()
    ask("pose", pose=7)
    await done()
    ask("place", spot="blue")
    await done()
    cell.gate = asyncio.Event()
    ask("run", n=5)
    await asyncio.sleep(0)
    ask("object", name="jar")  # refused: busy
    ask("say", text="and the jar", language="en-GB")  # refused: busy
    ask("camera", path=WRIST_CAMERA)  # taken: only what the stream shows
    ask("grid", on=True)  # taken too
    ask("stop")
    cell.gate.set()
    await done()
    cell.gate = None
    ask("gripper", name="onrobot_rg2")
    await done()
    ask("place", x=0.6, y=0.0)
    await done()
    cell.overrides = {"est_centre_mm": None, "est_rot_deg": None, "detail": None}
    ask("run", n=1)
    await done()
    ask("place_at", u=0.6, v=0.3)  # the fake viewport looks straight down on the table
    await done()
    ask("table_point", u=0.6, v=0.3)
    ask("table_point", u=0.625, v=0.7333)  # by the pick spot: no target there
    ask("add_targets", targets=[{"name": "T1", "x": 0.7, "y": 0.3, "colour": "#f2c12e"},
                                {"name": "t2", "x": 0.4, "y": 0.4, "colour": "#2ec4c4"}])
    await done()
    ask("place", spot="t1")
    await done()
    ask("say", text="put the valve on the red marker", language="en-GB")
    ask("run", n=1)  # refused: Claude reads
    await done()
    cell.policy = ([{"policy": "replay:results/episodes/demos", "instruction": "pick up the valve and put it on the red spot",
                     "requests": n, "last_ms": 100 + n, "mean_ms": 100 + n // 2, "actions": 10,
                     "gripper": "closed" if n >= 4 else "open", "tool": [0.8, -0.3 + 0.05 * n, 0.3], "elapsed_s": n,
                     "max_s": 40.0} for n in range(1, 7)],
                   {"policy": "replay:results/episodes/demos", "instruction": "pick up the valve and put it on the red spot",
                    "ask_every_s": 0.1, "max_s": 40.0,
                    "requests": [{"t": float(n - 1), "ms": 100 + n, "actions": 10} for n in range(1, 7)],
                    "gripper": [{"t": 3.0, "to": "close"}, {"t": 5.5, "to": "open"}], "end": "done", "cycle_s": 6.2})
    ask("confirm")
    await done()
    cell.policy = None
    ask("say", text="now move it on to t2", language="en-GB")
    await done()
    ask("confirm")
    await done()
    ask("say", text="and again", language="en-GB")
    await done()
    ask("say", text="the toy to blue, then the valve to t2", language="en-GB")
    await done()
    ask("dismiss")
    ask("camera", path="/World/nothing")
    ask("place", x=1.3, y=0.0)
    ask("place_at", u=1.0, v=0.5)
    ask("dismiss")  # refused: nothing to dismiss
    ask("fly")
    ask("hello")
    bridge.close()
    for name in list(cell_layout.added_spots()):  # the spots are the process's: as they were, for the next session
        cell_layout.remove_spot(name)
    return json.loads(json.dumps(steps))


def written() -> str:
    return json.dumps(asyncio.run(session()), indent=1) + "\n"


class ContractTest(unittest.TestCase):
    def test_the_page_tests_against_what_the_bridge_sends(self):
        self.assertTrue(CONTRACT.exists(), f"{CONTRACT} is missing: run this file with --write")
        self.assertEqual(json.loads(CONTRACT.read_text(encoding="utf-8")), json.loads(written()),
                         f"what the bridge sends changed: run {pathlib.Path(__file__).name} --write, then the page's tests")


if __name__ == "__main__":
    if "--write" in sys.argv:
        CONTRACT.parent.mkdir(parents=True, exist_ok=True)
        CONTRACT.write_text(written(), encoding="utf-8", newline="\n")
        print(f"wrote {CONTRACT}")
    else:
        unittest.main()
