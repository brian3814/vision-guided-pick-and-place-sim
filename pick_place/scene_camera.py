"""A fixed third-person camera on the cell, for policies that act from images (VLA models) and the
episodes recorded to train them. Runs inside Isaac Sim; import it after SimulationApp has started.

Where it looks from is in camera_view(), in plain numpy, so it can be checked without Isaac Sim.
It sees the pick spot, the place marker, the arm's reach between them and the gripper from in front
of the table and above, as the single third-person view OpenVLA's training data mostly has.
"""

import numpy as np

PATH = "/World/SceneCamera"
EYE = (1.95, 0.0, 1.05)        # in front of the table, on the line between the pick and place spots
TARGET = (0.62, 0.0, 0.05)     # a little above the table, between the spots
FOCAL_MM = 24.0                # with a 20.955 mm aperture: 47 degrees across
H_APERTURE_MM = 20.955
SIZE = 256                     # square images; policies resize them (OpenVLA: 224)


def look_at(eye, target, up=(0.0, 0.0, 1.0)) -> np.ndarray:
    """The camera's pose (4x4, column vectors) at eye looking at target: USD cameras look along
    their -z with +y up."""
    eye, target, up = (np.asarray(v, dtype=float) for v in (eye, target, up))
    z = eye - target
    z /= np.linalg.norm(z)
    x = np.cross(up, z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    pose = np.eye(4)
    pose[:3, 0], pose[:3, 1], pose[:3, 2], pose[:3, 3] = x, y, z, eye
    return pose


def camera_view() -> np.ndarray:
    return look_at(EYE, TARGET)


def project(points: np.ndarray, pose: np.ndarray | None = None) -> np.ndarray:
    """Pixel coordinates (u right, v down) of world points in the SIZE x SIZE image, for checking
    what the camera sees; points behind it come out as nan."""
    pose = camera_view() if pose is None else pose
    pts = np.atleast_2d(np.asarray(points, dtype=float))
    local = (np.linalg.inv(pose) @ np.c_[pts, np.ones(len(pts))].T).T[:, :3]
    f_px = FOCAL_MM / H_APERTURE_MM * SIZE
    depth = -local[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = SIZE / 2 + f_px * local[:, 0] / depth
        v = SIZE / 2 - f_px * local[:, 1] / depth
    out = np.c_[u, v]
    out[depth <= 0] = np.nan
    return out


class SceneCamera:
    """The camera prim and a render product giving RGB, read through a plain Replicator annotator on
    the CPU (as the wrist camera is: no CUDA work in Kit's process)."""

    def __init__(self, stage):
        import omni.replicator.core as rep
        from pxr import Gf, UsdGeom

        cam = UsdGeom.Camera.Define(stage, PATH)
        xf = UsdGeom.Xformable(cam.GetPrim())
        xf.ClearXformOpOrder()
        xf.AddTransformOp().Set(Gf.Matrix4d(camera_view().T.tolist()))
        cam.CreateFocalLengthAttr(FOCAL_MM)
        cam.CreateHorizontalApertureAttr(H_APERTURE_MM)
        cam.CreateVerticalApertureAttr(H_APERTURE_MM)  # square image, square pixels
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 20.0))
        self.render_product = rep.create.render_product(PATH, (SIZE, SIZE))
        rp = stage.GetPrimAtPath(self.render_product.path)
        if "OmniRtxPostDebugSettingsAPI_1" not in rp.GetAppliedSchemas():
            rp.ApplyAPI("OmniRtxPostDebugSettingsAPI_1")
        rp.GetAttribute("omni:rtx:post:aa:op").Set("none")  # render at this size: no DLSS upscaling
        self.annotator = rep.AnnotatorRegistry.get_annotator("rgb", device="cpu")
        self.annotator.attach(self.render_product)

    def close(self) -> None:
        """Detach the annotator and destroy the render product (before the stage is replaced)."""
        if self.annotator is not None:
            self.annotator.detach()
            self.annotator = None
            self.render_product.destroy()

    def read(self) -> np.ndarray | None:
        """RGB (SIZE, SIZE, 3) uint8, or None before the first frame."""
        assert self.annotator is not None
        rgb = np.asarray(self.annotator.get_data())
        if rgb.size != SIZE * SIZE * 4:
            return None
        return rgb.reshape(SIZE, SIZE, 4)[..., :3].astype(np.uint8)


def spots() -> dict[str, tuple[float, float, float]]:
    """Points the camera must see, for checking its view: the pick and place spots, the arm's base."""
    import cell  # imports pxr: inside Isaac Sim only

    return {"pick": (*cell.PICK_XY, 0.0), "place": (*cell.PLACE_XY, 0.0), "base": (0.0, 0.0, 0.0)}
