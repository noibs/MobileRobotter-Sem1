import math

from map import coordinates

# The coordinates are measured by hand, so a smaller turn than this counts as straight
STRAIGHT_TOLERANCE_DEG = 10

def get_direction(previous_node, current_node, next_node):

    x1, y1 = coordinates[previous_node]
    x2, y2 = coordinates[current_node]
    x3, y3 = coordinates[next_node]

    # The direction the robot comes from, and the direction it is going
    dx1 = x2 - x1
    dy1 = y2 - y1

    dx2 = x3 - x2
    dy2 = y3 - y2

    # The cross product gives the side, and the dot product tells straight from a u-turn.
    # The track in map.py is mirrored, so a negative cross product is left
    cross_product = dx1 * dy2 - dy1 * dx2

    dot_product = dx1 * dx2 + dy1 * dy2

    angle = math.degrees(math.atan2(cross_product, dot_product))
    if abs(angle) < STRAIGHT_TOLERANCE_DEG:
        return "straight"
    if abs(angle) > 180 - STRAIGHT_TOLERANCE_DEG:
        return "u-turn"

    if cross_product < 0:
        return "left"
    elif cross_product > 0:
        return "right"
    elif dot_product > 0:
        return "straight"
    else:
        return "u-turn"
