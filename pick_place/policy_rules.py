"""What a policy-driven cycle (policy_cycle.PolicyCycle) is allowed to do and how it is judged, in
plain numpy so it can be tested without Isaac Sim.

A planned cycle names a failure by the phase whose gate failed (dropped_lift, tracking, ...). A
policy has no phases, so its outcome is inferred from what the object and the gripper did:

  safety_stop  the safety shell refused an action (check_action()); the arm held where it was
  placed       the object came to rest at the place spot, as for a planned cycle
  misplaced    it was lifted, then came to rest near the place spot but not on it, or tipped
  dropped      it was lifted, then came to rest away from the place spot (a planned cycle's
               dropped_lift and dropped_transport)
  missed       the gripper closed but the object was never lifted
  timeout      the policy did not finish: still holding the object at the end, or never closed
               the gripper at all (detail says which, and whether time ran out)
"""

from dataclasses import dataclass

import numpy as np

# The UR10's joint velocity limits (rad/s) and position limits (rad), as in its URDF.
MAX_JOINT_SPEED = np.array([2.0944, 2.0944, 3.1416, 3.1416, 3.1416, 3.1416])
JOINT_LIMITS = np.array([[-2 * np.pi, 2 * np.pi], [-2 * np.pi, 2 * np.pi], [-np.pi, np.pi],
                         [-2 * np.pi, 2 * np.pi], [-2 * np.pi, 2 * np.pi], [-2 * np.pi, 2 * np.pi]])
TABLE_TOP_Z = 0.0     # no gripper sphere's centre may go below the table's top
LIFTED_M = 0.075      # the object rose this much: lifted (a planned cycle's gate after the lift)
HELD_M = 0.02         # at the end, this high above its start with the gripper closed: still held
DROPPED_M = 0.10      # came to rest this far from where it should be: dropped, not misplaced


def check_action(prev_q, q, interval_s: float, sphere_z) -> str | None:
    """Why the action (joint targets q, to reach interval_s after targets prev_q) is refused, or
    None. sphere_z: the heights of the gripper's collision spheres' centres with the arm at q."""
    q, prev_q = np.asarray(q, dtype=float), np.asarray(prev_q, dtype=float)
    if q.shape != (6,) or not np.all(np.isfinite(q)):
        return f"not six finite joint targets: {q.tolist()}"
    low, high = JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1]
    if np.any(q < low) or np.any(q > high):
        j = int(np.argmax((q < low) | (q > high)))
        return f"joint {j} target {q[j]:.3f} rad outside its limits"
    speed = np.abs(q - prev_q) / interval_s
    if np.any(speed > MAX_JOINT_SPEED):
        j = int(np.argmax(speed / MAX_JOINT_SPEED))
        return f"joint {j} would move at {speed[j]:.2f} rad/s (limit {MAX_JOINT_SPEED[j]:.2f})"
    lowest = float(np.min(sphere_z))
    if lowest < TABLE_TOP_Z:
        return f"the gripper would reach {lowest * 1000:.0f} mm into the table"
    return None


@dataclass
class Track:
    """What the object and the gripper did during the cycle (update() at every interval)."""
    start_z: float
    max_rise: float = 0.0
    closed_ever: bool = False
    max_closure: float = 0.0  # how far the fingers closed while commanded to close

    def update(self, object_z: float, closed: bool, closure: float) -> None:
        self.max_rise = max(self.max_rise, object_z - self.start_z)
        if closed:
            self.closed_ever = True
            self.max_closure = max(self.max_closure, closure)


def judge(track: Track, placed: bool, closed_at_end: bool, final_z: float, off_m: float,
          finished: bool) -> tuple[str, str | None]:
    """(outcome, detail) once the cycle has ended and the object has settled. placed: within the
    planned cycle's tolerances; off_m: how far the object came to rest from where it should be;
    finished: the policy said it was done (else time ran out)."""
    ran_out = "" if finished else ", time ran out"
    if placed:
        return "placed", None
    if track.max_rise >= LIFTED_M:
        if closed_at_end and final_z - track.start_z > HELD_M:
            return "timeout", f"still holding the object{ran_out}"
        if off_m > DROPPED_M:
            return "dropped", f"lifted {track.max_rise * 1000:.0f} mm, came to rest {off_m * 1000:.0f} mm from the place spot"
        return "misplaced", f"{off_m * 1000:.0f} mm from the place spot"
    if track.closed_ever:
        return "missed", (f"never lifted (rose {track.max_rise * 1000:.0f} mm); fingers closed to "
                          f"{track.max_closure:.2f} of the way{ran_out}")
    return "timeout", f"never closed the gripper{ran_out}"
