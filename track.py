
import math

from map import graph, coordinates


def distance_to_segment(point, start, end):
    px, py = point
    x1, y1 = start
    x2, y2 = end

    dx = x2 - x1
    dy = y2 - y1

    length_squared = dx * dx + dy * dy

    if length_squared == 0:
        return math.hypot(px - x1, py - y1)

    t = (
        (px - x1) * dx +
        (py - y1) * dy
    ) / length_squared

    t = max(0, min(1, t))

    closest_x = x1 + t * dx
    closest_y = y1 + t * dy

    return math.hypot(
        px - closest_x,
        py - closest_y
    )


def is_on_track(x, y, track_width=5):
    point = (x, y)

    for node, neighbors in graph.items():

        for neighbor in neighbors:

            start = coordinates[node]
            end = coordinates[neighbor]

            distance = distance_to_segment(
                point,
                start,
                end
            )

            if distance <= track_width:
                return True

    return False
