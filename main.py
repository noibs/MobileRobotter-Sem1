from direction import get_direction
from map import graph
from route import build_route
from time import sleep_ms


# Mission: S -> P1 (pick up white) -> all WD -> P2 (pick up red) -> all RD
START_NODE = "S"
WHITE_PICKUP = "P1"
WHITE_DROPOFFS = ["WD1", "WD2", "WD3", "WD4", "WD5"]
RED_PICKUP = "P2"
RED_DROPOFFS = ["RD1", "RD2", "RD3", "RD4", "RD5"]

OUTER_CHANNELS = (0, 1, 6, 7)
JUNCTION_THRESHOLD = 2
JUNCTION_FRAMES = 3
JUNCTION_CLEAR_FRAMES = 3
EDGE_DISTANCE_MULTIPLIER = 1.5
EDGE_DISTANCE_TOLERANCE_CM = 10
# Nodes on the ring of the roundabout
ROUNDABOUT = ("I16", "I17", "I18", "I19", "I20", "I21")
SPEED_CM_S = 8
TURN_SPEED_CM_S = 8


def make_junction_detector(sensor, noise_floor=100, channels=OUTER_CHANNELS, threshold=JUNCTION_THRESHOLD):
    if sensor.min_value is None or sensor._span is None:
        raise ValueError("Line sensor is not calibrated; run calibrate.py first.")
    if sensor.channels != 8:
        raise ValueError("Route following requires exactly 8 line sensor channels.")

    clear_count = 0
    junction_count = 0
    armed = False
    detected = False

    def outer_line_count():
        count = 0
        for channel in channels:
            span = sensor._span[channel]
            if span <= 0:
                continue
            strength = (
                (sensor.values[channel] - sensor.min_value[channel]) * 1000 // span
            )
            if strength >= noise_floor:
                count += 1
        return count

    def junction_seen():
        nonlocal clear_count, junction_count, armed, detected
        if detected:
            return True

        outer_count = outer_line_count()
        if not armed:
            if outer_count == 0:
                clear_count += 1
                if clear_count >= JUNCTION_CLEAR_FRAMES:
                    armed = True
            else:
                clear_count = 0
            return False

        # if armed
        if outer_count >= threshold:
            junction_count += 1
            if junction_count >= JUNCTION_FRAMES:
                detected = True
        else:
            junction_count = 0
        return detected

    return junction_seen


def follow_edge(robot, start, destination, speed_cm_s=SPEED_CM_S):
    edge_distance = graph[start][destination]
    # Stop at a junction (3+ lines) and at the stripe of a pickup/drop-off (a dead end, 1 line).
    # Only a bend (2 lines) has nothing to see, so it goes by distance
    expects_junction = len(graph[destination]) != 2

    channels = OUTER_CHANNELS
    threshold = JUNCTION_THRESHOLD
    robot.steer_channels = (2, 3, 4, 5)
    if start in ROUNDABOUT and destination in ROUNDABOUT:
        # In the ring the curve pulls the line to the inside, while the exit leaves on the outside.
        # So watch only the outermost sensor on the exit's side: the curve can't reach it
        channels = (ring_exit_channel(start, destination),)
        threshold = 1
        # The ring is too tight to hold with the middle four sensors, so steer with all eight
        robot.steer_channels = None

    junction_seen = (
        make_junction_detector(robot.sensor, robot.noise_floor, channels, threshold)
        if expects_junction
        else None
    )
    max_distance = edge_distance * EDGE_DISTANCE_MULTIPLIER + EDGE_DISTANCE_TOLERANCE_CM

    robot.follow_line(
        speed_cm_s,
        distance_cm=max_distance if expects_junction else edge_distance,
        until=junction_seen,
    )

    if expects_junction and not junction_seen():
        raise RuntimeError(
            "Junction %s was not detected from %s." % (destination, start)
        )


def ring_exit_channel(start, destination):
    # The outermost sensor on the side where destination's exit leaves the ring.
    # "left" -> channel 0, the same side sensor_turn("left") looks for lines on
    for neighbor in graph[destination]:
        if neighbor not in ROUNDABOUT:
            if get_direction(start, destination, neighbor) == "left":
                return 0
            return 7
    raise ValueError("%s has no exit from the ring." % destination)


def turn_for_route(robot, previous, current, next_node, speed_cm_s=TURN_SPEED_CM_S):
    direction = get_direction(previous, current, next_node)
    # Driving around the ring is straight on: get_direction sees the circle's bend as a turn.
    # Why return and not drive the 14 cm: drive() goes in a straight line, and the ring bends away under it
    if previous in ROUNDABOUT and current in ROUNDABOUT and next_node in ROUNDABOUT:
        return
    is_branch = len(graph[current]) > 2

    if not is_branch and direction != "u-turn":
        return
    if direction == "u-turn":
        robot.sensor_turn("right")
        return
    # The robot braked past the junction: drive only the rest of the 14 cm, so the axle is on it.
    # end_speed 0 (default): stop before spinning, or one wheel jumps from forward to backward
    braked_cm = (SPEED_CM_S**2 - robot.start_speed_cm_s**2) / (2 * robot.acceleration_cm_s2)
    if 14 - braked_cm > 0:
        robot.drive(speed_cm_s, distance_cm=14 - braked_cm)
    if direction != "straight":
        robot.sensor_turn(direction)


def build_mission():
    # S -> P1, then P1 -> all white drop-offs -> P2, then P2 -> all red drop-offs.
    # build_route() picks the drop-off order (nearest neighbor). [1:] so the shared node isn't there twice
    route = build_route(START_NODE, [], WHITE_PICKUP)
    route += build_route(WHITE_PICKUP, WHITE_DROPOFFS, RED_PICKUP)[1:]
    route += build_route(RED_PICKUP, RED_DROPOFFS)[1:]
    return route


def action_at(node):
    # What to do at a node: "pickup", "dropoff" or None (just drive on).
    # Why the name is enough: pickups and drop-offs are dead ends, so the shortest path never
    # drives THROUGH one. The robot only reaches them when they are the stop
    if node in (WHITE_PICKUP, RED_PICKUP):
        return "pickup"
    if node in WHITE_DROPOFFS or node in RED_DROPOFFS:
        return "dropoff"
    return None


def do_action(robot, collector, action, packages_to_pick=5):
    # Runs when the robot has stopped at a stop. packages_to_pick: one pickup_package() per package
    if action == "pickup":
        collector.lift_robot()
        for _ in range(packages_to_pick):
            collector.pickup_package()
        collector.lower_robot()
    elif action == "dropoff":
        robot.drive(SPEED_CM_S, 5)
        collector.deliver_package()
        robot.drive(SPEED_CM_S, 8, direction="backward")


def follow_route(
    robot, route, collector=None, speed_cm_s=SPEED_CM_S, turn_speed_cm_s=TURN_SPEED_CM_S
):
    # collector=None: just drive the route, no pickups or drop-offs
    if len(route) < 2:
        return

    for start, destination in zip(route, route[1:]):
        if start not in graph or destination not in graph[start]:
            raise ValueError(
                "Route contains a non-adjacent edge: %s -> %s." % (start, destination)
            )

    for index in range(len(route) - 1):
        start = route[index]
        destination = route[index + 1]
        follow_edge(robot, start, destination, speed_cm_s)

        # Is destination one of the stops? Then the robot is standing still there now
        action = action_at(destination)
        if action is not None and collector is not None:
            print("At", destination, "->", action)
            do_action(robot, collector, action)

        if index + 2 < len(route):
            turn_for_route(
                robot,
                start,
                destination,
                route[index + 2],
                turn_speed_cm_s,
            )

    robot.stop()


def main():
    from robot_config_logistic import robot, collector

    robot.drive(SPEED_CM_S, 20, end_speed_cm_s=SPEED_CM_S)
    route = build_mission()
    print("Route:", " -> ".join(route))
    follow_route(robot, route, collector)


sleep_ms(500)

if __name__ == "__main__":
    main()
