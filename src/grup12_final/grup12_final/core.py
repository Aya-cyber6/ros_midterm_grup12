"""Geometry and bounded commands. No ROS dependency, used by the offline tests."""
from math import atan2, sin, cos, hypot, pi, isfinite


def angle(a):
    return atan2(sin(a), cos(a))


def clamp(a, cap):
    return max(-cap, min(a, cap))


def steer(pose, goal):
    """Return v, omega, arrived for the empty, pre-surveyed rectangle only."""
    x, y, yaw = pose
    dx, dy = goal[0] - x, goal[1] - y
    d = hypot(dx, dy)
    if d < 0.075:
        return 0.0, 0.0, True
    error = angle(atan2(dy, dx) - yaw)
    v = min(0.26, 0.85*d) if abs(error) < 0.13 else 0.0
    return v, clamp(1.8 * error, 0.54), False


def front_distance(ranges, low, step, min_range, max_range):
    return min((r for i,r in enumerate(ranges)
                if isfinite(r) and min_range <= r <= max_range
                and abs(angle(low + i*step)) < pi/6), default=None)


def errors(estimate, truth):
    return (hypot(estimate[0]-truth[0], estimate[1]-truth[1]),
            abs(angle(estimate[2]-truth[2])))


def box_gap(x, y, box, half_side=0.3, radius=0.36):
    """Signed margin for a bounding disk vs. the axis-aligned extra box."""
    dx = max(abs(x - box[0])-half_side, 0.)
    dy = max(abs(y - box[1])-half_side, 0.)
    return hypot(dx, dy) - radius
