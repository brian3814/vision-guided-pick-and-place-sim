"""The pick-and-place cell ready to run cycles, shared by run_cell.py (a batch of cycles on one
object) and cell_app.py (a window to choose the gripper and object and run cycles one at a time):
the stage, the planner, the robot, and with the camera or ROS 2 the parts that find the object. The
object can be swapped between cycles (load_object); the gripper too, by building the cell again
(build(gripper=...)), except with ROS 2.

Runs inside Isaac Sim; import it only after cell_args.start() (it enables the extensions needed).
"""

import datetime
import json
import pathlib
import sys

import cell  # also puts grasp_matrix/ on the path
import cell_db
import cell_layout
import controller
import gm_config
import numpy as np
import omni.kit.app
import omni.timeline
import planner
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics

from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.simulation_manager import SimulationManager

SETTINGS = {
    "version": 1, "physics_device": "cpu",
    "home_q": cell.HOME_Q, "pick_xy": cell.PICK_XY, "place_xy": cell.PLACE_XY,
    "pre_grasp_m": controller.PRE_GRASP_M, "lift_m": controller.LIFT_M, "place_clearance_m": controller.PLACE_CLEARANCE_M,
    "tool_tolerance_m": controller.TOOL_TOLERANCE_M, "place_tolerance_m": controller.PLACE_TOLERANCE_M,
    "max_tilt_deg": controller.MAX_TILT_DEG, "dt": gm_config.DT,
}
MODELS_DIR = gm_config.ROOT / "results/perception/models"  # object models for the ROS 2 object_locator


def log(msg: str) -> None:
    print(f"[cell] {msg}", flush=True)


def to_np(m: Gf.Matrix4d) -> np.ndarray:
    """Gf matrix (row vectors) -> numpy pose acting on column vectors."""
    return np.array(m, dtype=float).T


def to_gf(m: np.ndarray) -> Gf.Matrix4d:
    return Gf.Matrix4d(m.T.tolist())


LIE_RISE_M = 0.02  # an object this much higher or lower than at its start is not lying on the table


async def next_update() -> None:
    await omni.kit.app.get_app().next_update_async()


async def run_cycle(cyc: controller.Cycle, on_step=None) -> None:
    """Advance the cycle once per physics step until it finishes. It runs from the main loop, one
    app update per physics step (checked against the timeline's clock), so planning happens
    between steps rather than inside PhysX's step callback. on_step: called after each physics
    step (e.g. to record the cycle), not while the cycle waits for a plan.

    While the cycle waits for a plan (it yields controller.PLANNING), the simulation is paused and
    Kit goes on updating: the viewport and the web page's stream keep getting frames, and no physics
    step is taken, as when planning held up Kit's main loop. Before, a page lost the stream when the
    plans at a cycle's start held it up for more than about 7 s."""
    timeline = omni.timeline.get_timeline_interface()
    last = timeline.get_current_time()
    for step in cyc.run():
        if step == controller.PLANNING:
            if timeline.is_playing():
                timeline.pause()
                timeline.commit()  # now, not at the next update: that update must take no step
            await next_update()
            if timeline.is_stopped():
                raise RuntimeError("the simulation was stopped while the cycle waited for a plan, not by the cycle "
                                   "(the toolbar's Stop?); the cycle was abandoned")
            continue
        if not timeline.is_playing():  # paused while the cycle waited for a plan
            timeline.play()
            timeline.commit()
        await next_update()
        if not timeline.is_playing():
            raise RuntimeError("the simulation was stopped or paused while the cycle ran, not by the cycle "
                               "(the toolbar's Play/Stop?); the cycle was abandoned")
        now = timeline.get_current_time()
        if abs(now - last - gm_config.DT) > 1e-5:
            raise RuntimeError(f"an app update advanced the simulation by {now - last:.5f} s, not one step of {gm_config.DT:.5f} s")
        last = now
        if on_step is not None:
            on_step()


class CellSession:
    """The cell with one object at a time. `args` are cell_args.parser()'s options."""

    def __init__(self, args):
        self.args = args
        self.gripper: str = args.gripper
        self.vision = args.perception in ("camera", "ros")
        self.camera = None
        self.scene = None  # scene_camera.SceneCamera with --record or a --policy
        self.wrist = None  # wrist_camera.WristCamera for its colour image then (self.camera with the camera)
        self.link = None  # ros_link.RosLink with --perception ros
        self.policy = None  # policy.Client with a --policy
        self.policy_server = None  # a policy served in this process (replay:<folder>)
        self.conn = None
        self.run_id: int | None = None
        self.settings_extra: dict = {}
        self.place: cell.Place = args.place  # where the object is to go (set_place() between cycles)
        # Where the last cycle left the object, as a start pose's transform (matrix world -> cell), for a
        # cycle to start from there instead (the interactive window's, opt-in); None, with why, if it cannot.
        self.lies: np.ndarray | None = None
        self.lies_why = "no cycle has run yet"
        # Where the robot put it down: the last cycle's target, which the wrist camera looks at then
        # (the robot's own knowledge; `lies` is the simulation's, to put the object back there).
        self.lies_aim: tuple[float, float] | None = None

    # --- building ----------------------------------------------------------------------------
    def handeye_path(self, gripper: str) -> pathlib.Path | None:
        """The hand-eye calibration for the camera on this gripper (--handeye); None: the mount as built."""
        import camera_model

        a = self.args
        if a.handeye == "none":
            return None
        if a.handeye != "auto" and gripper == a.gripper:
            return gm_config.ROOT / a.handeye
        return gm_config.ROOT / camera_model.handeye_file(gripper)

    def cannot_use(self, gripper: str) -> str | None:
        """Why the cell cannot be built with this gripper (with the camera: no hand-eye calibration
        for it), or None."""
        if not self.vision:
            return None
        path = self.handeye_path(gripper)
        if path is not None and not path.exists():
            return (f"no hand-eye calibration for {gripper} ({path.relative_to(gm_config.ROOT).as_posix()}); "
                    f"run handeye.py --gripper {gripper}")
        return None

    async def build(self, object_name: str, rest: Gf.Matrix4d | None = None, gripper: str | None = None) -> bool:
        """Build the cell with this object at the pick spot, and this gripper (default: the current
        one; at first --gripper). `rest` is the object's mount after it settles on the grasp
        matrix's table (cell.rest_mount(), computed here if not given). False, and nothing changed,
        if the object has no robust grasps for the gripper.

        Building again, with another gripper, replaces the stage (the gripper is part of the arm's
        articulation, and the planner's model of it changes): only while the simulation is stopped,
        after finish_run(), and not with ROS 2 (the locator's camera mount comes from its launch file)."""
        a = self.args
        gripper = gripper or self.gripper
        if self.link is not None:
            raise RuntimeError("with ROS 2 the gripper cannot change: the object_locator's camera mount comes from "
                               "its launch file (start again with --gripper, and the locator with that gripper's handeye)")
        problem = self.cannot_use(gripper)
        if problem:
            raise RuntimeError(problem)
        SimulationManager.switch_physics_engine("physx")
        g = gm_config.load_grippers()[gripper]
        if not self._load_grasps(object_name, gripper):
            return False
        if self.wrist is not None and self.wrist is not self.camera:  # built before: its render product goes
            self.wrist.close()                                         # with the old stage
        self.wrist = None
        if self.camera is not None:
            self.camera.close()
            self.camera = None
        if self.scene is not None:
            self.scene.close()
            self.scene = None
        self.gripper, self.g = gripper, g
        if rest is None:
            rest = await cell.rest_mount(gripper, g, object_name)
        self.rest = rest
        self.lies, self.lies_why = None, "the object is at its start spot"
        self.cell = c = cell.Cell(gripper, g, object_name, rest * cell.shift(*cell.PICK_XY), self.place)
        spheres = [(np.array(centre), r) for centre, r in c.tool_spheres()]
        if self.vision:
            import camera_model
            import wrist_camera

            self.camera = wrist_camera.WristCamera(c.stage, gripper)
            self._load_model()
            path = self.handeye_path(gripper)
            if path is None:
                self.mount, handeye = camera_model.mount(gripper), {"method": "none (as built)"}
            else:
                handeye = json.loads(path.read_text(encoding="utf-8"))
                if handeye.get("gripper", "robotiq_2f_140") != gripper:  # the first calibration (2F-140) names none
                    raise RuntimeError(f"{path.name} is the hand-eye calibration of {handeye.get('gripper')}, not {gripper}")
                self.mount = np.array(handeye["mount_usd"])
                log(f"camera mount from hand-eye calibration ({handeye['method']}, {handeye['views']} views): "
                    f"{handeye['error_mm']:.2f} mm, {handeye['error_deg']:.3f} deg from the mount as built")
            self.noise = None if a.depth_noise == "perfect" else float(a.depth_noise)
            spheres += camera_model.tool_spheres(gripper)
            self.settings_extra = {"depth_noise": a.depth_noise,
                                   "handeye": {k: handeye.get(k) for k in ("method", "views", "error_mm", "error_deg")}}
        else:
            blind = a.perception == "blind"  # from the look pose and without slip correction, as with the camera
            self.settings_extra = {"slip_correction": not (a.no_slip_correction or blind)}
            if a.look_first or blind:
                import camera_model

                spheres += camera_model.tool_spheres(gripper)
                self.settings_extra["look_first"] = True
        driven = getattr(a, "policy", "planned") != "planned"
        if driven and a.perception != "truth":
            raise RuntimeError(f"--policy {a.policy}: the policy sees the scene camera; --perception {a.perception} "
                               "is for planned cycles")
        if getattr(a, "record", None) or driven:
            import scene_camera

            self.scene = scene_camera.SceneCamera(c.stage)
            if self.camera is not None:
                self.wrist = self.camera
            else:  # its housing is visual only, so the physics is as without it (the planner's model is too)
                import wrist_camera

                self.wrist = wrist_camera.WristCamera(c.stage, gripper)
            if getattr(a, "record", None):
                log(f"recording each cycle into {a.record} at {a.record_hz:g} Hz (scene camera, {scene_camera.SIZE} px; "
                    "the wrist camera's colour image, 320 x 200)")
        if driven and self.policy is None:
            import policy

            url = a.policy
            if not url.startswith("http"):
                self.policy_server, url = policy.start(policy.make(a.policy))
            self.policy = policy.Client(url)
            log(f"the arm is driven by the policy {a.policy} ({url}), asked {a.policy_hz:g} times a second")
        window = getattr(a, "arm_window", "full") == "forward"
        self.planner = pl = planner.Planner(spheres, limits=cell.ARM_WINDOW if window else None)
        log("the planner keeps to the arm's home configuration (--arm-window forward)" if window
            else "the planner may use the UR10's whole joint ranges (--arm-window full)")
        pl.add_cuboid("table", size=[cell.TABLE_X[1] - cell.TABLE_X[0], cell.TABLE_Y[1] - cell.TABLE_Y[0], cell.TABLE_THICKNESS],
                      centre=[sum(cell.TABLE_X) / 2, sum(cell.TABLE_Y) / 2, -cell.TABLE_THICKNESS / 2])
        if controller.DEBUG_STEPS:
            self._report_contacts()
        # CPU physics. With PhysX on the GPU, creating a second cuMotion optimizer crashed the process:
        # very likely CUDA work faulting cuMotion's managed memory (docs/web-stream-cumotion-crash.md).
        # cuMotion now plans in a process of its own; the physics stays on the CPU so that results
        # stay comparable with the batches before.
        SimulationManager.set_device("cpu")
        self.robot = Articulation(cell.ROBOT)
        if a.perception == "ros":
            import ros_link

            root = ros_link.build_graph(cell.ROBOT)  # clock, joint states, TF: published every physics step once playing
            log(f"ROS 2 bridge: /clock, /joint_states and /tf from {root}")
            self.link = ros_link.RosLink()
            self.link.publish_object(object_name)
            log("waiting for the object_locator node (ros2_ws\\ros2env.bat ros2 launch pick_place_ros locator.launch.py)")
            if not self.link.wait_for_locator():
                self.link.close()
                self.link = None
                raise RuntimeError("no object_locator subscribed to /wrist_camera/depth within 60 s")
            problem = self.link.check_mount(self.mount)
            if problem:
                self.link.close()
                self.link = None
                path = self.handeye_path(gripper)
                raise RuntimeError(problem + (f"; launch it with handeye:={path.relative_to(gm_config.ROOT).as_posix()}"
                                              if path else ""))
            log("object_locator is listening, with this gripper's camera mount")
        if not getattr(a, "headless", False):
            from isaacsim.core.rendering_manager import ViewportManager

            ViewportManager.set_camera_view("/OmniverseKit_Persp", eye=[1.9, -1.6, 1.2], target=[0.6, 0.0, 0.15])
        return True

    def load_object(self, object_name: str, rest: Gf.Matrix4d) -> bool:
        """Swap the object for another (only while the simulation is stopped). False, and nothing
        changed, if it has no robust grasps. Finish the current run first (finish_run())."""
        if not self._load_grasps(object_name, self.gripper):
            return False
        self.rest = rest
        self.lies, self.lies_why = None, "the object is at its start spot"
        self.cell.load_object(object_name, rest * cell.shift(*cell.PICK_XY))
        if self.vision:
            self._load_model()
        if controller.DEBUG_STEPS:
            self._report_contacts()
        if self.link is not None:
            self.link.publish_object(object_name)
        return True

    def _load_grasps(self, object_name: str, gripper: str) -> bool:
        grasp_run, grasps = cell_db.robust_grasps(str(gm_config.ROOT / self.args.matrix_db), gripper, object_name)
        if not grasps:
            log(f"{gripper} x {object_name}: no robust grasps in the grasp matrix (run {grasp_run}); nothing to do")
            return False
        log(f"{gripper} x {object_name}: {len(grasps)} robust grasps from grasp-matrix run {grasp_run}")
        self.object_name, self.grasp_run, self.grasps = object_name, grasp_run, grasps
        self.grasps_matrix = [dict(gr, pose=controller.make_pose(gr["position"], controller.quat_matrix(*gr["quat_wxyz"])))
                              for gr in grasps]
        return True

    def _load_model(self) -> None:
        """The object's model for the perception, and its body pose at rest in the grasp matrix's
        world (the cell has just put it at the pick spot). With ROS 2 the locator reads the model
        from results/perception/models; it is written there if missing."""
        import wrist_camera

        c = self.cell
        self.model, meshes = wrist_camera.object_model(c.object_body)
        log(f"object model: {len(self.model.points)} points from {meshes}")
        body = to_np(UsdGeom.Xformable(c.object_body).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
        self.rest_body = controller.translation([-cell.PICK_XY[0], -cell.PICK_XY[1], 0.0]) @ body
        path = MODELS_DIR / f"{self.object_name}.npz"
        if self.args.perception == "ros" and not path.exists():
            MODELS_DIR.mkdir(parents=True, exist_ok=True)
            np.savez_compressed(path, points=self.model.points, normals=self.model.normals)
            log(f"object model written for the locator: {path.relative_to(gm_config.ROOT)}")

    def _report_contacts(self) -> None:
        """Report contacts of every body, for controller.contacts()."""
        for prim in Usd.PrimRange(self.cell.stage.GetPrimAtPath("/World")):
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)

    # --- runs and cycles -------------------------------------------------------------------------
    def start_run(self, db: str, **extra) -> int:
        """Start a run of the current object in the results database; extra: more settings to record."""
        a = self.args
        if self.conn is None:
            self.conn = cell_db.connect(str(gm_config.ROOT / db))
        settings = dict(SETTINGS, place_xy=self.place.xy,  # the run's first target: each cycle stores its own
                        max_yaw_deg=a.max_yaw_deg, jitter_m=a.jitter_m, seed=a.seed, speed=a.speed)
        if a.perception != "truth" or a.no_slip_correction or a.look_first:  # step 3's runs stored none of these
            settings.update(perception=a.perception, **self.settings_extra)
        if self.policy is not None:  # nor did the planned runs before policies
            settings.update(policy=a.policy, policy_hz=a.policy_hz, policy_max_s=a.policy_max_s)
        if getattr(a, "arm_window", "full") != "full":  # the runs before 2026-11-30 planned with the full ranges
            settings.update(arm_window=a.arm_window)
        if getattr(a, "grasp_order", "planner") != "planner":  # nor did they store how the grasp was chosen
            settings.update(grasp_order=a.grasp_order)
        settings.update(extra)
        version = (pathlib.Path(sys.executable).resolve().parents[2] / "VERSION")
        self.run_id = self.conn.execute(
            "INSERT INTO cell_runs (gripper, object, settings, grasp_run_id, robust_grasps, started, isaac_sim_version) "
            "VALUES (?, ?, ?, ?, ?, ?, ?)",
            (self.gripper, self.object_name, json.dumps(settings), self.grasp_run, len(self.grasps),
             datetime.datetime.now().isoformat(timespec="seconds"), version.read_text().strip() if version.exists() else "unknown"),
        ).lastrowid
        self.conn.commit()
        return self.run_id

    def finish_run(self) -> None:
        if self.run_id is not None:
            self.conn.execute("UPDATE cell_runs SET finished=? WHERE run_id=?",
                              (datetime.datetime.now().isoformat(timespec="seconds"), self.run_id))
            self.conn.commit()
            self.run_id = None

    def set_place(self, place: cell.Place) -> None:
        """Where the object is to go from the next cycle on, and the place marker there (only while
        the simulation is stopped). Each cycle stores its own target (place_x, place_y)."""
        self.place = place
        if getattr(self, "cell", None) is not None:
            self.cell.set_place(place)

    def start_pose(self, i: int, where_it_lies: bool = False) -> tuple[float, np.ndarray, np.ndarray]:
        """Cycle i's start pose (yaw in degrees, pick point, matrix world -> cell), and put the object there.
        where_it_lies: where the last cycle left the object instead (ValueError, with why, if it cannot be)."""
        a = self.args
        if where_it_lies:
            problem = self.lies_problem()
            if problem:
                raise ValueError(problem)
            move = self.lies
            yaw = float(np.degrees(np.arctan2(move[1, 0], move[0, 0])))
            pick = np.array([move[0, 3], move[1, 3], 0.0])
        else:
            yaw, pick, move = cell.start_pose(a.seed, i, a.max_yaw_deg, a.jitter_m)
            self.lies, self.lies_why = None, "the object is at its start spot"
        self.cell.set_object_mount(to_gf(move @ to_np(self.rest)))
        return yaw, pick, move

    def lies_problem(self) -> str | None:
        """Why a cycle cannot start where the last one left the object, or None if it can."""
        if self.args.perception == "ros":
            return ("a cycle starts where the object lies only with --perception truth or camera: the object_locator "
                    "node looks for it at its start spot")
        if self.args.perception == "blind":
            return "a cycle starts where the object lies only with --perception truth or camera: blind, the robot takes it to be at its start spot"
        if self.policy is not None:
            return "a cycle starts where the object lies only with the planner, not a policy"
        return self.lies_why if self.lies is None else None

    def _note_where_it_lies(self, end: np.ndarray, start: np.ndarray, move: np.ndarray, aim) -> None:
        """Where the cycle left the object (`end`, the body's pose; `start`, where it started; `move`, its
        start pose's transform; `aim`, the place it was to go): a start pose for the next cycle, if it
        is upright on the table. Kept level: its turn about the vertical and its place on the table,
        not the little it settled."""
        self.lies_aim = (float(aim[0]), float(aim[1]))
        tilt = float(np.degrees(np.arccos(np.clip(end[:3, 2] @ start[:3, 2], -1.0, 1.0))))
        x, y, rise = end[0, 3], end[1, 3], end[2, 3] - start[2, 3]
        if tilt > controller.MAX_TILT_DEG:
            self.lies, self.lies_why = None, f"the object fell over in the last cycle (tilted {tilt:.0f} deg)"
        elif abs(rise) > LIE_RISE_M or not (cell_layout.TABLE_X[0] < x < cell_layout.TABLE_X[1]
                                              and cell_layout.TABLE_Y[0] < y < cell_layout.TABLE_Y[1]):
            self.lies, self.lies_why = None, "the object is not on the table after the last cycle"
        else:
            delta = end @ np.linalg.inv(start)
            turn = np.arctan2(delta[1, 0], delta[0, 0])
            c, s = np.cos(turn), np.sin(turn)
            level = np.array([[c, -s, 0, delta[0, 3]], [s, c, 0, delta[1, 3]], [0, 0, 1, 0], [0, 0, 0, 1.0]])
            self.lies, self.lies_why = level @ move, ""

    def where_it_lies(self) -> tuple[float, float] | None:
        """Where the last cycle left the object, on the table, if a cycle can start there."""
        return None if self.lies is None or self.lies_problem() else (float(self.lies[0, 3]), float(self.lies[1, 3]))

    async def run_cycle(self, i: int, label: str, on_phase=None, on_log=None, where_it_lies: bool = False,
                        on_progress=None) -> dict:
        """Run cycle i (its start pose is seeded by i) and record it in the current run. label: how
        the cycle is named in the log, e.g. "3/10". on_log: also called with each line the cycle logs.
        where_it_lies: start where the last cycle left the object, not at the seeded start pose (the
        interactive window's continued moves; lies_problem() says when it cannot). on_progress: with a
        policy, called with how its cycle stands (PolicyCycle.progress) as it goes; the result's
        "policy" holds what it did (PolicyCycle.trace)."""
        a = self.args
        yaw, pick, move = self.start_pose(i, where_it_lies)
        object_start = to_np(UsdGeom.Xformable(self.cell.object_body).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
        cycle_grasps = [dict(gr, pose=move @ gr["pose"], matrix_pose=gr["pose"]) for gr in self.grasps_matrix]
        target = self.place.xy
        place_shift = np.array([target[0] - pick[0], target[1] - pick[1], 0.0])
        line = f"cycle {label}: object {'where it lies, ' if where_it_lies else ''}turned {yaw:+.0f} deg at ({pick[0]:.3f}, {pick[1]:.3f})"
        if self.place.spot != cell_layout.DEFAULT:
            line += f", to go to {self.place}"
        log(line)
        if on_log:
            on_log(line)

        timeline = omni.timeline.get_timeline_interface()
        timeline.play()
        await next_update()
        vision = None
        if self.vision:
            # From where the last cycle left the object, the camera looks where the robot put it down.
            look = {"roi_centre": self.lies_aim} if where_it_lies else {}
            vision = controller.Vision(self.camera, self.model, self.mount, self.rest_body, self.noise,
                                       np.random.default_rng([a.seed, i, 7]), link=self.link, **look)
        assumed = None
        if a.perception == "blind":  # the object where it would be with no turn and no shift
            _, nominal_pick, nominal = cell.start_pose(a.seed, i, 0.0, 0.0)
            assumed = (nominal @ np.linalg.inv(move) @ object_start,
                       np.array([target[0] - nominal_pick[0], target[1] - nominal_pick[1], 0.0]))
        if self.policy is not None:
            import policy_cycle
            import recorder

            episode = {"object": self.object_name, "gripper": self.gripper, "seed": a.seed, "cycle": i,
                       "instruction": recorder.instruction(self.object_name)}
            cyc = policy_cycle.PolicyCycle(self.robot, self.cell, self.planner, object_start, place_shift, gm_config.DT,
                                           self.policy, self.scene, self.wrist, episode,
                                           max(1, round(1.0 / (a.policy_hz * gm_config.DT))), a.policy_max_s, on_phase,
                                           name=a.policy, on_progress=on_progress)
        else:
            cyc = controller.Cycle(self.robot, self.cell, self.planner, cycle_grasps, object_start, place_shift, gm_config.DT,
                                   a.speed, on_phase, vision=vision, slip_correction=not a.no_slip_correction,
                                   look_first=a.look_first or a.perception == "blind", assumed=assumed,
                                   grasp_order=getattr(a, "grasp_order", "planner"),
                                   look_xy=self.lies_aim if where_it_lies else None)
        if on_log:
            cycle_log = cyc.log
            cyc.log = lambda msg: (cycle_log(msg), on_log(msg))
        rec, on_step = None, None
        if getattr(a, "record", None):
            import camera_model
            import recorder
            import scene_camera

            rec = recorder.Recorder(max(1, round(1.0 / (a.record_hz * gm_config.DT))), gm_config.DT, {
                "object": self.object_name, "gripper": self.gripper, "seed": a.seed, "cycle": i,
                "perception": a.perception, "policy": getattr(a, "policy", "planned"),
                "arm_window": getattr(a, "arm_window", "full"), "grasp_order": getattr(a, "grasp_order", "planner"),
                "instruction": recorder.instruction(self.object_name),
                "yaw_deg": round(yaw, 2), "pick_xy": [round(float(pick[0]), 4), round(float(pick[1]), 4)],
                "place_xy": [round(float(v), 4) for v in target],
                "arm_joints": cell.ARM_JOINTS, "camera": {"eye": scene_camera.EYE, "target": scene_camera.TARGET,
                                                          "focal_mm": scene_camera.FOCAL_MM, "size": scene_camera.SIZE},
                "wrist_camera": {"mount": camera_model.mount(self.gripper).round(5).tolist(), "size": [320, 200]}})
            scene, wrist = self.scene, self.wrist

            def observe():  # a frame once both cameras have an image
                w = wrist.read_rgb()
                return None if w is None else cyc.observe(scene.read(), w)

            on_step = lambda: rec.step(observe)  # noqa: E731
        self.lies, self.lies_why = None, "the last cycle did not finish"
        try:
            await run_cycle(cyc, on_step)
            if hasattr(cyc, "obj"):  # the planner's cycle: where it left the object, before the simulation stops
                self._note_where_it_lies(cyc.obj(), object_start, move, target)
            else:
                self.lies_why = "the last cycle was a policy's"
        finally:
            timeline.stop()
            await next_update()

        r = cyc.result
        if rec is not None:
            import recorder

            path = rec.save(gm_config.ROOT / a.record / recorder.file_name(self.object_name, a.seed, i),
                            outcome=r["outcome"], detail=r["detail"], run_id=self.run_id)
            log(f"episode: {len(rec)} frames -> {path.relative_to(gm_config.ROOT) if path.is_relative_to(gm_config.ROOT) else path}")
        r.update(yaw_deg=round(yaw, 2), pick_x=round(float(pick[0]), 4), pick_y=round(float(pick[1]), 4),
                 place_x=round(float(target[0]), 4), place_y=round(float(target[1]), 4),
                 motion_s=round(r.get("motion_s", 0.0), 2), plan_wall_s=round(r["plan_wall_s"], 2),
                 max_tool_error_m=round(r["max_tool_error_m"], 4))
        self.conn.execute(f"INSERT INTO cell_cycles (run_id, cycle, {', '.join(cell_db.CYCLE_COLUMNS)}) "
                          f"VALUES (?, ?, {', '.join('?' * len(cell_db.CYCLE_COLUMNS))})",
                          (self.run_id, i, *[r.get(k) for k in cell_db.CYCLE_COLUMNS]))
        self.conn.commit()
        return r

    def close(self) -> None:
        self.finish_run()
        if self.policy_server is not None:
            self.policy_server.shutdown()
            self.policy_server = None
        if self.link is not None:
            self.link.close()
            self.link = None
