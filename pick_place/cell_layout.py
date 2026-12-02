"""The cell's layout on the table, in plain Python (no Isaac Sim), for the options, the window's
rules and the instruction service as much as for the cell: the table's extent, where the object is
picked up, and where it is put down: on a named spot, or at any free point on the table clear of
its edge and of the arm's base. The interactive window can add spots of its own while it runs
(add_spot), each with a colour; they are in SPOTS from then on, for that process only.

Frame: the robot's base at the origin, x forward from it, y to its left, in metres on the tabletop.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

TABLE_X, TABLE_Y = (-0.35, 1.25), (-0.8, 0.8)
PICK_XY = (0.75, -0.35)

# Named place targets: (x, y), and the place marker's colour (RGB) when the object is to go there.
# green is the cell's place spot, the benchmark's and the demonstrations'. The others are in the
# scene camera's view (tests/test_cell_layout.py) and 0.3 m or more from the pick spot and from
# green.
SPOTS = {
    "green": ((0.75, 0.35), (0.2, 0.7, 0.3)),
    "blue": ((0.50, 0.55), (0.2, 0.4, 0.85)),
    "red": ((0.95, 0.05), (0.8, 0.2, 0.2)),
}
DEFAULT = "green"
PLACE_XY = SPOTS[DEFAULT][0]
FREE_COLOUR = (0.9, 0.9, 0.9)  # the marker on a target that is no spot
EDGE_M = 0.08  # a target this far inside the table's edge: the objects are up to 16 cm across
BASE_M = 0.30  # and this far from the arm's base, which stands there
PICK_CLEAR_M = 0.20  # a spot added while the window runs, this far from the pick spot, where the object starts
BUILT_IN = frozenset(SPOTS)  # the three; others are added while the interactive window runs (add_spot)


@dataclass(frozen=True)
class Place:
    """Where the object is to go: a spot's (spot: its name), or a free point (spot None)."""

    xy: tuple[float, float]
    spot: str | None = None

    @property
    def colour(self) -> tuple[float, float, float]:
        return SPOTS[self.spot][1] if self.spot else FREE_COLOUR

    def __str__(self) -> str:
        return self.spot or f"({self.xy[0]:.3f}, {self.xy[1]:.3f})"


def spot(name: str) -> Place:
    return Place(SPOTS[name][0], name)


def free(x: float, y: float) -> Place:
    """A free target, if the object can be put there (ValueError if not)."""
    problem = off_limits(x, y)
    if problem:
        raise ValueError(problem)
    return Place((float(x), float(y)))


def place(text: str) -> Place:
    """A target as written in an option: a spot's name, or x,y in metres."""
    name = text.strip().lower()
    if name in SPOTS:
        return spot(name)
    try:
        x, y = (float(v) for v in name.split(","))
    except ValueError:
        raise ValueError(f"{text!r}: a spot ({', '.join(SPOTS)}) or x,y in metres") from None
    return free(x, y)


def off_limits(x: float, y: float) -> str | None:
    """Why the object cannot be put down at (x, y), or None if it can (whether the arm reaches it
    there is for the planner to say)."""
    (x0, x1), (y0, y1) = ((round(lo + EDGE_M, 3), round(hi - EDGE_M, 3)) for lo, hi in (TABLE_X, TABLE_Y))
    if not (x0 <= x <= x1 and y0 <= y <= y1):
        return f"({x:.3f}, {y:.3f}) is off the table or within {EDGE_M * 100:g} cm of its edge (x {x0:g} to {x1:g}, " \
               f"y {y0:g} to {y1:g})"
    if math.hypot(x, y) < BASE_M:
        return f"({x:.3f}, {y:.3f}) is within {BASE_M:g} m of the arm's base"
    return None


def target_problem(x: float, y: float) -> str | None:
    """Why (x, y) cannot be a spot of its own, or None if it can: a free point, and clear of the pick spot."""
    problem = off_limits(x, y)
    if problem is None and math.dist((x, y), PICK_XY) < PICK_CLEAR_M:
        problem = f"({x:.3f}, {y:.3f}) is within {PICK_CLEAR_M:g} m of the pick spot, where the object starts"
    return problem


def spot_problem(name: str, xy: tuple[float, float], colour: tuple[float, float, float]) -> str | None:
    """Why a spot cannot be added with this name, point and colour (RGB, 0 to 1), or None if it can."""
    name = name.strip().lower()
    if not name or len(name) > 20 or "," in name:
        return f"{name!r}: a spot's name is 1 to 20 characters, with no comma"
    if name in SPOTS:
        return f"there is a spot {name!r} already"
    if len(colour) != 3 or not all(0.0 <= c <= 1.0 for c in colour):
        return f"{name}: a colour is red, green and blue, each from 0 to 1"
    problem = target_problem(*xy)
    return None if problem is None else f"{name}: {problem}"


def add_spot(name: str, xy: tuple[float, float], colour: tuple[float, float, float]) -> Place:
    """Another named spot, in this process from now on: the interactive window's targets, added while it
    runs (the batch runs have the three). Its name is kept in lower case. ValueError says why not."""
    problem = spot_problem(name, xy, colour)
    if problem:
        raise ValueError(problem)
    name = name.strip().lower()
    r, g, b = (float(c) for c in colour)
    SPOTS[name] = ((float(xy[0]), float(xy[1])), (r, g, b))
    return spot(name)


def remove_spot(name: str) -> None:
    """An added spot taken away again; the three stay."""
    if name in BUILT_IN:
        raise ValueError(f"{name} is one of the cell's own spots")
    SPOTS.pop(name, None)


def added_spots() -> dict[str, tuple[tuple[float, float], tuple[float, float, float]]]:
    """The spots added while the window runs: name -> ((x, y), colour)."""
    return {name: value for name, value in SPOTS.items() if name not in BUILT_IN}
