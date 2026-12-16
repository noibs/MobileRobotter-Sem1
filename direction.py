import math

from map import coordinates

# A turn smaller than this counts as straight on. Why: the coordinates are measured by hand, so a
# straight road is almost never exactly straight (I12 -> I11 -> I10 bends 0.3 degrees). Without a
# tolerance that tiny bend counts as a turn, and the robot turns 90 degrees onto the wrong road.
# The smallest real turn in map.py is about 30 degrees (I11 -> I18 -> I19)
STRAIGHT_TOLERANCE_DEG = 10

def get_direction(previous_node, current_node, next_node):

    x1, y1 = coordinates[previous_node]
    x2, y2 = coordinates[current_node]
    x3, y3 = coordinates[next_node]

    # direction the robot came from
    dx1 = x2 - x1
    dy1 = y2 - y1

    # direction the robot is going to
    dx2 = x3 - x2
    dy2 = y3 - y2

    # Calculate the cross product and dot product to determine the turn direction
    # cross product > 0 => left turn, 
    # cross product < 0 => right turn, 
    # cross product = 0 => straight or u-turn (180 degrees)
    cross_product = dx1 * dy2 - dy1 * dx2

    # Calculate the dot product to determine if it's a straight or u-turn
    # dot product > 0 => straight,
    # dot product < 0 => u-turn (180 degrees)
    dot_product = dx1 * dx2 + dy1 * dy2

    # The turn angle, -180 to 180 degrees: atan2 of cross (sine part) and dot (cosine part)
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