"""viewport_cameras.ViewportCameras with a fake viewport: no Isaac Sim needed.

    python -m unittest discover -s pick_place/tests
"""

import pathlib
import re
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from fake_viewport import WRIST_CAMERA, FakeViewport, looking_down, pinhole_down  # noqa: E402
from viewport_cameras import PERSPECTIVE, ViewportCameras, on_table_top, unit_name  # noqa: E402

TOP = "/OmniverseKit_Top"
# A camera without perspective looking along x at 0.5 m above the table: the view's right along y, its top along z.
ALONG = [[0.0, 0.75, 0.0, 0.0], [0.0, 0.0, 0.4, 0.0], [2.5, 0.0, 0.0, 0.0], [-2.0, 0.0, 0.5, 1.0]]


class OnTableTopTest(unittest.TestCase):
    def assertPoint(self, point, expected):
        self.assertIsNotNone(point)
        for got, want in zip(point, expected, strict=True):
            self.assertAlmostEqual(got, want, places=9)

    def test_without_perspective_a_point_of_the_view_is_the_one_under_it(self):
        matrix = looking_down(centre=(0.5, 0.0), half=(1.0, 0.75))
        self.assertPoint(on_table_top(matrix, 0.5, 0.5), (0.5, 0.0))  # the view's centre
        self.assertPoint(on_table_top(matrix, 0.75, 0.25), (1.0, 0.375))  # right of it and above it
        self.assertPoint(on_table_top(matrix, 0.0, 1.0), (-0.5, -0.75))  # the bottom left corner

    def test_with_perspective_a_point_lands_further_off_the_higher_the_camera(self):
        self.assertPoint(on_table_top(pinhole_down(at=(0.5, 0.0, 2.0), spread=0.5), 0.5, 0.5), (0.5, 0.0))
        self.assertPoint(on_table_top(pinhole_down(at=(0.5, 0.0, 2.0), spread=0.5), 1.0, 0.0), (1.5, 1.0))
        self.assertPoint(on_table_top(pinhole_down(at=(0.5, 0.0, 1.0), spread=0.5), 1.0, 0.0), (1.0, 0.5))

    def test_a_table_beyond_the_far_plane_is_not_seen(self):
        self.assertIsNone(on_table_top(pinhole_down(at=(0.5, 0.0, 2.0), far=1.5), 0.5, 0.5))

    def test_a_camera_under_the_table_looking_down_does_not_see_it(self):
        self.assertIsNone(on_table_top(pinhole_down(at=(0.5, 0.0, -1.0)), 0.5, 0.5))

    def test_looking_along_the_table_meets_it_nowhere(self):
        self.assertIsNone(on_table_top(ALONG, 0.5, 0.9))


class ViewportCamerasTest(unittest.TestCase):
    def setUp(self):
        self.viewport = FakeViewport()
        self.cameras = ViewportCameras(self.viewport)

    def test_lists_kits_cameras_first_then_the_stages_by_name(self):
        self.assertEqual(self.cameras.state(), {
            "camera": PERSPECTIVE,
            "cameras": [{"path": PERSPECTIVE, "name": "Perspective"}, {"path": TOP, "name": "Top"},
                        {"path": "/OmniverseKit_Front", "name": "Front"}, {"path": "/OmniverseKit_Right", "name": "Right"},
                        {"path": WRIST_CAMERA, "name": "WristCamera"}],
            "unit": "m", "grid": False})

    def test_lists_only_the_cameras_the_stage_has(self):
        self.viewport.paths = [PERSPECTIVE]
        self.assertEqual(self.cameras.state()["cameras"], [{"path": PERSPECTIVE, "name": "Perspective"}])

    def test_switching_looks_through_the_camera(self):
        self.assertIsNone(self.cameras.set_camera(WRIST_CAMERA))
        self.assertEqual(self.viewport.told, [WRIST_CAMERA])
        self.assertEqual(self.cameras.state()["camera"], WRIST_CAMERA)

    def test_a_camera_the_stage_does_not_have_is_refused(self):
        self.assertEqual(self.cameras.set_camera("/World/nothing"), "the stage has no camera /World/nothing")
        self.assertEqual((self.viewport.told, self.viewport.looking), ([], PERSPECTIVE))

    def test_on_a_new_stage_with_the_camera_it_is_looked_through_again(self):
        self.cameras.set_camera(WRIST_CAMERA)
        self.viewport.new_stage()  # the viewport is back on Perspective
        self.assertEqual(self.cameras.state()["camera"], WRIST_CAMERA)
        self.assertEqual(self.viewport.told, [WRIST_CAMERA, WRIST_CAMERA])

    def test_on_a_new_stage_that_still_looks_through_it_nothing_is_done(self):
        self.cameras.set_camera(TOP)
        self.viewport.new_stage(looking=TOP)
        self.assertEqual(self.cameras.state()["camera"], TOP)
        self.assertEqual(self.viewport.told, [TOP])

    def test_on_a_new_stage_without_the_camera_perspective_is_looked_through(self):
        self.cameras.set_camera(WRIST_CAMERA)
        self.viewport.new_stage(extra=(), looking=WRIST_CAMERA)  # a path the new stage has no camera at
        self.assertEqual(self.cameras.state()["camera"], PERSPECTIVE)
        self.viewport.new_stage()  # and Perspective stays the one: the wrist camera is not taken up again
        self.assertEqual(self.cameras.state()["camera"], PERSPECTIVE)

    def test_a_new_stage_is_followed_when_switching_too(self):
        self.cameras.set_camera(TOP)
        self.viewport.new_stage(extra=())
        self.assertEqual(self.cameras.set_camera(WRIST_CAMERA), f"the stage has no camera {WRIST_CAMERA}")
        self.assertEqual(self.viewport.looking, TOP)

    def test_a_camera_chosen_in_kits_own_menu_is_the_one_kept_on_a_new_stage(self):
        self.cameras.set_camera(TOP)
        self.viewport.looking = WRIST_CAMERA  # Kit's camera menu, with Kit's UI shown
        self.assertEqual(self.cameras.state()["camera"], WRIST_CAMERA)
        self.viewport.new_stage()
        self.assertEqual(self.cameras.state()["camera"], WRIST_CAMERA)

    def test_the_state_names_the_stages_unit_as_it_is_now(self):
        self.viewport.mpu = 0.01
        self.assertEqual(self.cameras.state()["unit"], "cm")
        self.viewport.mpu = None  # no stage
        self.assertIsNone(self.cameras.state()["unit"])

    def test_units_are_named_as_kits_unit_box_names_them(self):
        self.assertEqual([unit_name(m) for m in (0.001, 0.01, 0.1, 1.0, 1000.0, 0.0254, 0.3048, 1609.34)],
                         ["mm", "cm", "dm", "m", "km", "in", "ft", "mi"])
        self.assertEqual((unit_name(1.01), unit_name(0.99)), ("m", "m"))  # within 2 %

    def test_a_unit_kit_does_not_name_is_given_in_metres(self):
        self.assertEqual((unit_name(0.5), unit_name(1.05), unit_name(None)), ("0.5 m", "1.05 m", None))

    def test_without_a_viewport_no_camera_is_looked_through(self):
        self.viewport.looking = None
        self.assertIsNone(self.cameras.state()["camera"])

    def test_the_grid_is_turned_on_and_off_and_the_state_says_which(self):
        self.assertIsNone(self.cameras.set_grid(True))
        self.assertTrue(self.cameras.state()["grid"])
        self.assertIsNone(self.cameras.set_grid(False))
        self.assertFalse(self.cameras.state()["grid"])
        self.viewport.grid_on = None
        self.assertEqual(self.cameras.set_grid(True), "Kit's grid cannot be turned on or off here")
        self.assertIsNone(self.cameras.state()["grid"])

    def test_a_point_of_the_view_is_put_on_the_table_in_metres_to_the_millimetre(self):
        self.assertEqual(self.cameras.table_point(0.6, 0.3), (0.7, 0.3))
        self.assertEqual(self.cameras.table_point(0.6004, 0.3), (0.701, 0.3))

    def test_on_a_stage_in_centimetres_the_point_is_still_in_metres(self):
        self.viewport.mpu = 0.01
        self.viewport.matrix = looking_down(centre=(50.0, 0.0), half=(100.0, 75.0), height=400.0, depth=500.0)
        self.assertEqual(self.cameras.table_point(0.6, 0.3), (0.7, 0.3))

    def test_a_point_with_no_table_behind_it_is_refused_with_why(self):
        for u, v, why in ((1.2, 0.5, "(1.200, 0.500) is not in the view, whose points go from (0, 0) to (1, 1)"),
                          (0.5, -0.1, "(0.500, -0.100) is not in the view, whose points go from (0, 0) to (1, 1)")):
            with self.subTest(u=u, v=v), self.assertRaisesRegex(ValueError, f"^{re.escape(why)}$"):
                self.cameras.table_point(u, v)
        self.viewport.matrix = ALONG
        with self.assertRaisesRegex(ValueError, "^the view does not look down on the table's top there$"):
            self.cameras.table_point(0.5, 0.9)
        self.viewport.matrix = None
        with self.assertRaisesRegex(ValueError, "^no viewport to point in$"):
            self.cameras.table_point(0.5, 0.5)


if __name__ == "__main__":
    unittest.main()
