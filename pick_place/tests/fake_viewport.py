"""A fake viewport for the tests: viewport_cameras.Viewport without Isaac Sim, recording what it was told."""

import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from viewport_cameras import KIT_CAMERAS, PERSPECTIVE  # noqa: E402

WRIST_CAMERA = "/World/UR10/wrist_3_link/WristCamera"


def looking_down(centre=(0.5, 0.0), half=(1.0, 0.75), height=4.0, depth=5.0) -> list[list[float]]:
    """From the view to the world (viewport_cameras.on_table_top) for a camera without perspective
    straight above `centre`, the view's right along x and its top along y: the view's edges are `half`
    away from the centre, its near plane `height` above the table and its far plane `depth` below that."""
    (cx, cy), (hx, hy) = centre, half
    return [[hx, 0.0, 0.0, 0.0], [0.0, hy, 0.0, 0.0], [0.0, 0.0, -depth / 2, 0.0], [cx, cy, height - depth / 2, 1.0]]


def pinhole_down(at=(0.5, 0.0, 2.0), spread=0.5, near=0.1, far=10.0) -> list[list[float]]:
    """From the view to the world for a camera with perspective at `at`, looking straight down, the view's
    right along x and its top along y: a point of the view's edge is `spread` off the axis for each unit down."""
    cx, cy, h = at
    a, b = (far + near) / (2 * far * near), (far - near) / (2 * far * near)  # 1 / distance down = a - b * depth
    return [[spread, 0.0, 0.0, 0.0], [0.0, spread, 0.0, 0.0], [-b * cx, -b * cy, -b * h, -b], [a * cx, a * cy, a * h - 1.0, a]]


class FakeViewport:
    """A viewport looking through Perspective, on a stage in metres with Kit's cameras and `extra` ones.
    It sees the table from above, without perspective (looking_down())."""

    def __init__(self, extra=(WRIST_CAMERA,)):
        self.key = 1
        self.paths = [*extra, *KIT_CAMERAS]  # Kit's own last, as a stage lists its session layer's prims
        self.looking: str | None = PERSPECTIVE
        self.told: list[str] = []  # the paths it was told to look through
        self.mpu: float | None = 1.0  # the stage's metersPerUnit
        self.matrix: list[list[float]] | None = looking_down()  # from the view to the world
        self.grid_on: bool | None = False  # None: no grid setting

    def stage(self):
        return self.key

    def cameras(self):
        return list(self.paths)

    def camera(self):
        return self.looking

    def look_through(self, path):
        self.told.append(path)
        self.looking = path

    def meters_per_unit(self):
        return self.mpu

    def ndc_to_world(self):
        return self.matrix

    def grid(self):
        return self.grid_on

    def show_grid(self, on):
        self.grid_on = on

    def new_stage(self, extra=(WRIST_CAMERA,), looking: str | None = PERSPECTIVE) -> None:
        """Another stage opened, with these cameras; the viewport looks through `looking` on it."""
        self.key += 1
        self.paths = [*extra, *KIT_CAMERAS]
        self.looking = looking
