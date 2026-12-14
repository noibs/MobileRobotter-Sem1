from map import coordinates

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

    if cross_product > 0:
        return "left"
    elif cross_product < 0:
        return "right"
    elif dot_product > 0:
        return "straight"
    else:
        return "u-turn"