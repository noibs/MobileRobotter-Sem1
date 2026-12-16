from direction import get_direction
from map import graph
from route import build_route
from time import sleep_ms


START_NODE = "P1"
DROP_OFFS = ["WD1", "WD2", "WD3", "WD4", "WD5"]
DESTINATION = "P2"

OUTER_CHANNELS = (0, 1, 6, 7)
JUNCTION_THRESHOLD = 2
JUNCTION_FRAMES = 3
JUNCTION_CLEAR_FRAMES = 3
EDGE_DISTANCE_MULTIPLIER = 1.5
EDGE_DISTANCE_TOLERANCE_CM = 10
SPEED_CM_S = 8
TURN_SPEED_CM_S = 8


def make_junction_detector(sensor, noise_floor=100):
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
        for channel in OUTER_CHANNELS:
            span = sensor._span[channel]
            if span <= 0:
                continue
            strength = (sensor.values[channel] - sensor.min_value[channel]) * 1000 // span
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
        if outer_count >= JUNCTION_THRESHOLD:
            junction_count += 1
            if junction_count >= JUNCTION_FRAMES:
                detected = True
        else:
            junction_count = 0
        return detected

    return junction_seen


def follow_edge(robot, start, destination, speed_cm_s=SPEED_CM_S):
    edge_distance = graph[start][destination]
    expects_junction = len(graph[destination]) > 2
    junction_seen = make_junction_detector(robot.sensor, robot.noise_floor) if expects_junction else None
    max_distance = edge_distance * EDGE_DISTANCE_MULTIPLIER + EDGE_DISTANCE_TOLERANCE_CM

    robot.follow_line(
        speed_cm_s,
        distance_cm=max_distance if expects_junction else edge_distance,
        until=junction_seen,
    )

    if expects_junction and not junction_seen():
        raise RuntimeError("Junction %s was not detected from %s." % (destination, start))


def turn_for_route(robot, previous, current, next_node, speed_cm_s=TURN_SPEED_CM_S):
    direction = get_direction(previous, current, next_node)
    is_branch = len(graph[current]) > 2

    if direction == "straight" or (not is_branch and direction != "u-turn"):
        return
    if direction == "u-turn":
        robot.turn_in_place(180, "left", speed_cm_s=speed_cm_s)
    else:
        robot.drive(speed_cm_s=speed_cm_s, distance_cm=14)  # drive a bit forward to make the turn easier
        robot.sensor_turn(direction)


def follow_route(robot, route, speed_cm_s=SPEED_CM_S, turn_speed_cm_s=TURN_SPEED_CM_S):
    if len(route) < 2:
        return

    for start, destination in zip(route, route[1:]):
        if start not in graph or destination not in graph[start]:
            raise ValueError("Route contains a non-adjacent edge: %s -> %s." % (start, destination))

    for index in range(len(route) - 1):
        start = route[index]
        destination = route[index + 1]
        follow_edge(robot, start, destination, speed_cm_s)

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
    from robot_config_logistic import robot

    route = build_route(START_NODE, DROP_OFFS, DESTINATION)
    print("Route:", " -> ".join(route))
    follow_route(robot, route)

sleep_ms(500)

if __name__ == "__main__":
    main()