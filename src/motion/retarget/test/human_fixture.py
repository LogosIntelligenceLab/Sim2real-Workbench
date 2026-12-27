"""Synthetic human poses shared by native integration tests."""
import math


def body(frame):
    # Standard 24-joint order, xyz + xyzw in a right-handed Z-up frame.
    positions = [
        (0, 0, 1), (-.10, 0, .95), (.10, 0, .95), (0, 0, 1.12),
        (-.10, 0, .55), (.10, 0, .55), (0, 0, 1.32),
        (-.10, 0, .11), (.10, 0, .11), (0, 0, 1.50),
        (-.10, .10, .04), (.10, .10, .04), (0, 0, 1.64),
        (-.08, 0, 1.52), (.08, 0, 1.52), (0, 0, 1.82),
        (-.20, 0, 1.50), (.20, 0, 1.50), (-.37, 0, 1.27),
        (.37, 0, 1.27), (-.48, .05, 1.06), (.48, .05, 1.06),
        (-.52, .08, 1.01), (.52, .08, 1.01),
    ]
    yaw = .03 * math.sin(frame * .15)
    c, s = math.cos(yaw), math.sin(yaw)
    dx = .04 * math.sin(frame * .07)
    return [[c*x-s*y+dx, s*x+c*y, z+.01*math.sin(frame*.09),
             0, 0, math.sin(yaw/2), math.cos(yaw/2)]
            for x, y, z in positions]
