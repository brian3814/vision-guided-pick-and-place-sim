"""One pick-and-place cycle driven by a policy instead of the planner (run_cell.py --policy): from
home, the policy sees the scene camera's image, the arm's state and the instruction, and says where
the joints are to be a tenth of a second later and whether the gripper is to close. Nothing of the
planned cycle is used: no grasp matrix, no planned motion. Runs inside Isaac Sim; import it only
after SimulationApp has started.

The cycle starts as a planned one does (open the gripper, settle at home), then asks the policy
every `every` physics steps, after a step, as the recorder takes its frames: a policy sees what a
recorded episode shows at the same time, and the replay policy's actions come back at the times they
were recorded. While it waits for the policy the cycle yields PLANNING, so the simulation is paused
(cell_session.run_cycle), as it is while a planned cycle waits for a plan.

Each action is checked by the safety shell (policy_rules.check_action) before it is played; a
refused action stops the cycle with the arm held where it is. The cycle ends when the policy says it
is done or after max_s simulated seconds; the object is then left to settle and the outcome is
judged from what the object and the gripper did (policy_rules.judge).

What the policy did is kept as the cycle goes, in `trace` (also the result's "policy"; plain
numbers and strings, apart from the outcome and its detail): each request (when, how long the
policy took, how many actions it gave), each turn of the gripper, and how the cycle ended. With
`on_progress`, the cycle also says how it stands after each request and each turn of the gripper.
"""

import numpy as np

import controller
import policy
import policy_rules
import planner as planner_mod


class PolicyCycle(controller.Cycle):
    """A cycle the policy at `client` (policy.Client) drives. episode: the /reset request (object,
    gripper, seed, cycle, instruction). scene, wrist: the scene camera (scene_camera.SceneCamera)
    and the wrist camera (wrist_camera.WristCamera, its colour image). name: the policy, as the
    trace names it. on_progress: called with progress() after each request and each turn of the
    gripper."""

    def __init__(self, robot, c, plan: planner_mod.Planner, object_start: np.ndarray, place_shift: np.ndarray,
                 dt: float, client: policy.Client, scene, wrist, episode: dict, every: int, max_s: float, on_phase=None,
                 name: str = "", on_progress=None):
        super().__init__(robot, c, plan, [], object_start, place_shift, dt, on_phase=on_phase)
        self.client, self.scene, self.wrist, self.episode = client, scene, wrist, episode
        self.every, self.max_steps = every, int(round(max_s / dt))
        self.spheres = np.array([[*centre, 1.0] for centre, _ in c.tool_spheres()])  # in the gripper frame
        self.on_progress = on_progress
        self.started = 0  # the step the policy's first request follows
        self.last_wall_s = 0.0  # how long the last call took
        # end: "done", "ran out of time" or "safety stop" (None while it runs, or if it raised)
        self.trace = {"policy": name, "instruction": episode["instruction"], "ask_every_s": round(every * dt, 3),
                      "max_s": round(float(max_s), 1), "requests": [], "gripper": [], "end": None, "cycle_s": None}
        self.result["policy"] = self.trace

    def call(self, fn, *args):
        """fn(*args) on a thread; yields PLANNING until it answers. Its time counts as plan_wall_s."""
        job = planner_mod.Pending(fn, *args)
        while not job.wait(controller.PLANNING_FRAME_S):
            yield controller.PLANNING
        self.result["plan_wall_s"] += job.wall_s
        self.last_wall_s = job.wall_s
        return job.result()

    def elapsed_s(self) -> float:
        """Simulated seconds since the policy's first request."""
        return (self.steps_taken - self.started) * self.dt

    def progress(self) -> dict:
        """How the cycle stands: the policy, the instruction, the requests so far, the last one's time
        and actions, the mean time, the gripper, the tool's position, and the seconds gone of the most."""
        t, requests = self.trace, self.trace["requests"]
        return {"policy": t["policy"], "instruction": t["instruction"], "requests": len(requests),
                "last_ms": requests[-1]["ms"] if requests else None,
                "mean_ms": round(sum(q["ms"] for q in requests) / len(requests)) if requests else None,
                "actions": requests[-1]["actions"] if requests else None,
                "gripper": "closed" if self.gripper_closed else "open",
                "tool": [round(float(v), 3) for v in self.tool()[:3, 3]],
                "elapsed_s": round(self.elapsed_s(), 1), "max_s": t["max_s"]}

    def tell(self) -> None:
        if self.on_progress is not None:
            self.on_progress(self.progress())

    def sphere_z(self, q: np.ndarray) -> np.ndarray:
        """The heights of the gripper's spheres' centres with the arm at q."""
        return (self.planner.tool_pose(q) @ self.spheres.T)[2]

    def run(self):
        r, dt = self.result, self.dt
        self.set_finger(self.finger_open)
        yield from self.wait(controller.SETTLE_STEPS)
        yield from self.wait(1)  # a step, then the first observation: as the recorder's frames follow a step
        obj0 = self.obj()
        expected = controller.translation(self.place_shift) @ obj0  # where the object should end up (scoring)
        track = policy_rules.Track(start_z=float(obj0[2, 3]))
        yield from self.call(self.client.reset, self.episode)
        start = self.started = self.steps_taken
        prev = self.q()
        self.command(prev)
        queue: list[dict] = []
        finished, asked = False, 0
        while self.steps_taken - start < self.max_steps:
            if not queue:
                image, wrist = self.scene.read(), self.wrist.read_rgb()
                if image is None or wrist is None:  # no frame yet: hold for a step
                    yield from self.wait(1)
                    continue
                t = (self.steps_taken - 1) * dt  # the recorder's clock: its first frame follows the first step
                obs = policy.observation(t, self.episode["instruction"], image, self.q(), self.finger_fraction(),
                                         self.tool(), wrist)
                queue, finished = yield from self.call(self.client.act, obs)
                asked += 1
                self.trace["requests"].append({"t": round(self.elapsed_s(), 2), "ms": round(self.last_wall_s * 1000),
                                               "actions": len(queue)})
                self.tell()
                if not queue:
                    if finished:
                        break
                    raise policy.PolicyError(f"the policy gave no actions at t={t:.2f} s and is not done")
            a = queue.pop(0)
            target = np.asarray(a["q"], dtype=float)
            problem = policy_rules.check_action(prev, target, self.every * dt, self.sphere_z(target))
            if problem:
                self.command(self.q())
                self.trace["end"], self.trace["cycle_s"] = "safety stop", round(self.elapsed_s(), 2)
                return self.fail("safety_stop", problem)
            close = bool(a["gripper"])
            if close != self.gripper_closed:
                self.set_finger(self.finger_close if close else self.finger_open)
                self.log(f"gripper {'close' if close else 'open'}")
                self.trace["gripper"].append({"t": round(self.elapsed_s(), 2), "to": "close" if close else "open"})
                self.tell()
            velocity = (target - prev) / (self.every * dt)
            for j in range(1, self.every + 1):  # equal steps to the target, which is reached at the interval's end
                self.command(prev + (target - prev) * j / self.every, velocity)
                yield from self.wait(1)
            prev = target
            track.update(float(self.obj()[2, 3]), self.gripper_closed, self.finger_fraction())
        r["cycle_s"] = round((self.steps_taken - start) * dt, 2)
        self.trace["end"], self.trace["cycle_s"] = "done" if finished else "ran out of time", r["cycle_s"]
        r["finger_fraction"] = round(track.max_closure, 4) if track.closed_ever else None
        self.log(f"policy {'done' if finished else 'ran out of time'} after {r['cycle_s']:.1f} s ({asked} requests)")
        self.command(prev)
        yield from self.wait(controller.FINAL_SETTLE_STEPS)

        final = self.obj()
        r["place_error_m"] = round(float(np.linalg.norm(final[:3, 3] - expected[:3, 3])), 4)
        r["tilt_deg"] = round(float(np.degrees(np.arccos(np.clip(final[:3, 2] @ expected[:3, 2], -1, 1)))), 2)
        placed = r["place_error_m"] < controller.PLACE_TOLERANCE_M and r["tilt_deg"] < controller.MAX_TILT_DEG
        r["outcome"], r["detail"] = policy_rules.judge(track, placed, self.gripper_closed, float(final[2, 3]),
                                                       r["place_error_m"], finished)
        self.log(f"{r['outcome']}: {r['place_error_m'] * 1000:.1f} mm from the target, tilted {r['tilt_deg']:.1f} deg"
                 + (f" ({r['detail']})" if r["detail"] else ""))
