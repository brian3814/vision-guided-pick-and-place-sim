"""A fake cell for the tests: cell_control.Cell without Isaac Sim, recording what was asked of it."""

import asyncio
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import cell_layout  # noqa: E402

MENU = {
    "robotiq_2f_140": (["jar", "mug", "toy"], {"jar": 3, "mug": 12, "toy": 40}, {"mug", "toy"}),
    "onrobot_rg2": (["toy", "valve"], {"toy": 7, "valve": 2}, set()),
    "robotiq_hand_e": (["mug"], {"mug": 5}, set()),
}
LABELS = {"robotiq_2f_140": "2F-140", "onrobot_rg2": "RG2", "robotiq_hand_e": "HAND-E"}


class Scalar(float):
    """Stands in for a numpy scalar (numpy.float64 is a float with item())."""

    def item(self):
        return float(self)


class FakeCell:
    """The cell as cell_control.Cell, recording what was asked of it."""

    def __init__(self, gripper="robotiq_2f_140", object_name="mug"):
        self.gripper, self.object_name = gripper, object_name
        self.place = cell_layout.spot(cell_layout.DEFAULT)
        self.calls: list[tuple] = []
        self.unusable: dict[str, str] = {}
        self.outcomes: list[str] = []  # the next cycles' outcomes (default: placed)
        self.warnings: list[str] = []  # what the next guard() puts back
        self.fail_cycle: Exception | None = None  # an exception the next cycle raises
        self.gate: asyncio.Event | None = None  # a cycle waits for it
        self.overrides: dict = {}  # fields of the next results, in place of the camera's (None: not measured)
        self.unloadable: set[str] = set()  # objects load_object fails for
        self.lies: tuple[float, float] | str = "no cycle has run yet"  # where the last cycle left the object, or why not
        # A policy drives the next cycles: (what it says as it goes, each to on_progress; the trace of what it did)
        self.policy: tuple[list[dict], dict] | None = None

    @property
    def grasp_count(self):
        return MENU[self.gripper][1][self.object_name]

    def cannot_use(self, gripper):
        return self.unusable.get(gripper)

    async def load_object(self, name):
        self.calls.append(("load_object", name))
        if name in self.unloadable:
            return False
        self.object_name = name
        self.lies = "the object is at its start spot"
        return True

    async def build(self, gripper, name):
        self.calls.append(("build", gripper, name))
        self.gripper, self.object_name = gripper, name
        self.lies = "the object is at its start spot"
        return True

    async def set_place(self, place):
        self.calls.append(("set_place", str(place)))
        self.place = place

    async def show_targets(self):
        self.calls.append(("show_targets", *sorted(cell_layout.added_spots())))

    def where_it_lies(self):
        return self.lies

    async def show(self, pose, where_it_lies=False):
        if where_it_lies:
            self.calls.append(("show", pose, "where it lies"))
            return 10.0 * pose, self.lies
        self.calls.append(("show", pose))
        self.lies = "the object is at its start spot"
        return 10.0 * pose, (0.75, -0.35)

    async def begin_run(self):
        self.calls.append(("begin_run",))

    def guard(self):
        warnings, self.warnings = self.warnings, []
        return warnings

    async def run_cycle(self, pose, label, on_log, where_it_lies=False, on_progress=None):
        self.calls.append(("cycle", pose, label))
        if where_it_lies and isinstance(self.lies, str):
            raise ValueError(self.lies)
        on_log(f"[cell] cycle {label}: object turned")
        if self.policy is not None and on_progress is not None:
            for progress in self.policy[0]:
                on_progress(progress)
        if self.gate is not None:
            await self.gate.wait()
        if self.fail_cycle is not None:
            raise self.fail_cycle
        outcome = self.outcomes.pop(0) if self.outcomes else "placed"
        self.lies = tuple(self.place.xy) if outcome == "placed" else f"the last cycle ended {outcome}"
        return {"outcome": outcome, "place_error_m": Scalar(0.0042), "tilt_deg": 0.1, "est_centre_mm": 0.6,
                "est_rot_deg": 0.8, "grasp_index": 116, "detail": "approach: tool 7.0 mm off", "cycle_s": 15.2,
                **({} if self.policy is None else {"policy": self.policy[1]}), **self.overrides}
