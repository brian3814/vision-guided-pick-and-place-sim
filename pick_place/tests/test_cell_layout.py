"""cell_layout.py: where the object may be put down, as the --place option takes it; the place
targets' columns in the results database; and the named spots in the scene camera's view (that one
needs numpy: Isaac Sim's python.bat, or skipped).

    python -m unittest discover -s pick_place/tests
"""

import math
import pathlib
import sqlite3
import sys
import tempfile
import unittest

try:
    import numpy as np
except ImportError:  # the project venv has no numpy
    np = None

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import cell_args  # noqa: E402
import cell_db  # noqa: E402
import cell_layout as layout  # noqa: E402


class PlaceTest(unittest.TestCase):
    def test_the_default_is_the_green_spot_where_the_cell_always_placed(self):
        self.assertEqual(layout.PLACE_XY, (0.75, 0.35))
        green = layout.place("green")
        self.assertEqual((green.xy, green.spot, green.colour, str(green)), ((0.75, 0.35), "green", (0.2, 0.7, 0.3), "green"))

    def test_a_spot_by_name(self):
        self.assertEqual(layout.place(" Blue "), layout.Place((0.50, 0.55), "blue"))

    def test_a_free_target(self):
        target = layout.place("0.6, -0.1")
        self.assertEqual((target.xy, target.spot, target.colour, str(target)),
                         ((0.6, -0.1), None, layout.FREE_COLOUR, "(0.600, -0.100)"))

    def test_where_the_object_cannot_go(self):
        for text, problem in (("purple", "'purple': a spot (green, blue, red) or x,y in metres"),
                              ("0.6", "a spot"), ("0.6,0.1,0", "a spot"),
                              ("1.2,0", "(1.200, 0.000) is off the table or within 8 cm of its edge (x -0.27 to 1.17, "
                                        "y -0.72 to 0.72)"),
                              ("0.5,-0.75", "off the table"),
                              ("0.2,0.1", "(0.200, 0.100) is within 0.3 m of the arm's base")):
            with self.assertRaisesRegex(ValueError, problem.replace("(", r"\(").replace(")", r"\)")):
                layout.place(text)

    def test_the_spots_are_clear_of_the_pick_spot_and_of_each_other(self):
        points = [layout.PICK_XY] + [xy for xy, _ in layout.SPOTS.values()]
        for i, a in enumerate(points):
            for b in points[i + 1:]:
                self.assertGreaterEqual(math.dist(a, b), 0.3, (a, b))
        for name, (xy, _) in layout.SPOTS.items():
            self.assertIsNone(layout.off_limits(*xy), name)

    def test_the_option(self):
        p = cell_args.parser("test", "results/test.sqlite")
        self.assertEqual(p.parse_args([]).place, layout.place("green"))
        self.assertEqual(p.parse_args(["--place", "red"]).place.spot, "red")
        self.assertEqual(p.parse_args(["--place=-0.1,0.5"]).place.xy, (-0.1, 0.5))


class AddedSpotTest(unittest.TestCase):
    """Spots the interactive window adds while it runs: named targets of the operator's own."""

    def tearDown(self):
        for name in list(layout.added_spots()):
            layout.remove_spot(name)

    def test_an_added_spot_is_a_spot_like_the_three(self):
        place = layout.add_spot(" T1 ", (0.6, -0.1), (1.0, 0.8, 0.0))
        self.assertEqual((place.spot, place.xy, place.colour), ("t1", (0.6, -0.1), (1.0, 0.8, 0.0)))
        self.assertEqual(layout.spot("t1"), place)
        self.assertEqual(layout.place("T1"), place)
        self.assertEqual(layout.added_spots(), {"t1": ((0.6, -0.1), (1.0, 0.8, 0.0))})
        self.assertEqual(list(layout.SPOTS)[:3], ["green", "blue", "red"])

    def test_what_cannot_be_added_says_why(self):
        layout.add_spot("t1", (0.6, -0.1), (1.0, 0.8, 0.0))
        for args, why in [(("green", (0.6, 0.2), (1, 1, 1)), "there is a spot 'green' already"),
                          (("T1", (0.6, 0.2), (1, 1, 1)), "there is a spot 't1' already"),
                          (("", (0.6, 0.2), (1, 1, 1)), "'': a spot's name is 1 to 20 characters, with no comma"),
                          (("0.6,0.2", (0.6, 0.2), (1, 1, 1)), "'0.6,0.2': a spot's name is 1 to 20 characters, with no comma"),
                          (("t2", (0.6, 0.2), (1, 2, 1)), "t2: a colour is red, green and blue, each from 0 to 1"),
                          (("t2", (0.1, 0.1), (1, 1, 1)), "t2: (0.100, 0.100) is within 0.3 m of the arm's base"),
                          (("t2", (1.2, 0.0), (1, 1, 1)), "t2: (1.200, 0.000) is off the table"),
                          (("t2", (0.8, -0.3), (1, 1, 1)), "t2: (0.800, -0.300) is within 0.2 m of the pick spot")]:
            with self.subTest(args=args):
                self.assertTrue(layout.spot_problem(*args).startswith(why), layout.spot_problem(*args))
                with self.assertRaises(ValueError):
                    layout.add_spot(*args)
        self.assertEqual(list(layout.added_spots()), ["t1"])

    def test_an_added_spot_can_be_taken_away_but_not_the_three(self):
        layout.add_spot("t1", (0.6, -0.1), (1.0, 0.8, 0.0))
        layout.remove_spot("t1")
        self.assertNotIn("t1", layout.SPOTS)
        with self.assertRaises(ValueError):
            layout.remove_spot("green")
        self.assertIn("green", layout.SPOTS)


class DatabaseTest(unittest.TestCase):
    def test_a_database_from_before_gets_the_targets_columns(self):
        with tempfile.TemporaryDirectory() as folder:
            path = str(pathlib.Path(folder) / "old.sqlite")
            old = sqlite3.connect(path)
            old.executescript(cell_db.SCHEMA)
            old.execute("INSERT INTO cell_cycles (run_id, cycle, outcome) VALUES (1, 0, 'placed')")
            old.commit()
            old.close()
            conn = cell_db.connect(path)
            try:
                row = conn.execute("SELECT outcome, place_x, place_y FROM cell_cycles").fetchone()
            finally:
                conn.close()  # before the folder goes: Windows will not remove an open file
            self.assertEqual(tuple(row), ("placed", None, None))
            self.assertEqual(cell_db.CYCLE_COLUMNS[-2:], ["place_x", "place_y"])


@unittest.skipIf(np is None, "needs numpy")
class SceneCameraTest(unittest.TestCase):
    def test_the_scene_camera_sees_every_spots_marker_whole(self):
        import scene_camera

        for name, ((x, y), _) in layout.SPOTS.items():
            rim = [(x + 0.07 * math.cos(a), y + 0.07 * math.sin(a), 0.0) for a in np.linspace(0, 2 * math.pi, 16)]
            uv = scene_camera.project(np.array(rim))
            self.assertTrue(((uv > 8) & (uv < scene_camera.SIZE - 8)).all(), f"{name}: {uv.min(0)} to {uv.max(0)}")


if __name__ == "__main__":
    unittest.main()
