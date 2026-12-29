import sys
from time import sleep_ms

# The Pico does not look in the folders by itself
sys.path.insert(0, "src")
sys.path.insert(0, "logistics")

from direction import get_direction
from map import graph
from route import build_route


# The mission: S -> P1 -> all WD -> P2 -> all RD
START_NODE = "S"
WHITE_PICKUP = "P1"
WHITE_DROPOFFS = ["WD1", "WD2", "WD3", "WD4", "WD5"]
RED_PICKUP = "P2"
RED_DROPOFFS = ["RD1", "RD2", "RD3", "RD4", "RD5"]


# Junction detector: a junction is when enough of the outer sensors see a line
OUTER_CHANNELS = (0, 1, 6, 7)
JUNCTION_THRESHOLD = 2
JUNCTION_FRAMES = 3
JUNCTION_CLEAR_FRAMES = 3
EDGE_DISTANCE_MULTIPLIER = 1.5
EDGE_DISTANCE_TOLERANCE_CM = 10
# Nodes on the ring of the roundabout
ROUNDABOUT = ("I16", "I17", "I18", "I19", "I20", "I21")
# Curved roads outside the ring, driven at curve speed like the ring
CURVED_EDGES = (("I16", "I15"),)
CURVE_SPEED_CM_S = 10
# How far the robot keeps curve speed after leaving the ring
RING_EXIT_CM = 15
SPEED_CM_S = 35
# Speed for the last APPROACH_ZONE_CM before a stop or a turn
APPROACH_SPEED_CM_S = 13
APPROACH_ZONE_CM = 10
# The detector is only on this close to a node, so a curve does not look like a junction.
# Must be bigger than the biggest error in the distances in map.py
DETECT_WINDOW_CM = 25
# The detector is off until the sensor is this far past the last junction
LEAVE_NODE_CM = 8
# How far the robot drives straight before it follows the line from S
START_DRIVE_CM = 20

AXLE_TO_SENSOR_CM = 14

DROPOFF_PAST_STRIPE_CM = 6
PICKUP_PAST_STRIPE_CM = 1.5
DROPOFF_BACK_CM = 8
# Roads too short to turn around on, so the robot backs out to the junction first
BACK_OUT_STOPS = ("WD3",)
# Bends too sharp to follow the line around, so the robot turns on the spot
SHARP_BENDS = ("I12",)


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
        # Wait until the outer sensors are clear of the last junction
        if not armed:
            if outer_count == 0:
                clear_count += 1
                if clear_count >= JUNCTION_CLEAR_FRAMES:
                    armed = True
            else:
                clear_count = 0
            return False

        if outer_count >= threshold:
            junction_count += 1
            if junction_count >= JUNCTION_FRAMES:
                detected = True
        else:
            junction_count = 0
        return detected

    return junction_seen


def node_type(previous, current, next_node):
    # What the robot does at current:
    # "stop": pickup, drop-off or the end of the route
    # "turn": a junction where the route turns
    # "pass": a junction the route goes straight through
    # "bend": only two lines, so there is nothing to detect
    if next_node is None or len(graph[current]) == 1:
        return "stop"
    if current in SHARP_BENDS:
        return "turn"
    if len(graph[current]) == 2:
        return "bend"
    # get_direction() sees the bend of the ring as a turn
    if previous in ROUNDABOUT and current in ROUNDABOUT and next_node in ROUNDABOUT:
        return "pass"
    if get_direction(previous, current, next_node) == "straight":
        return "pass"
    return "turn"


def stop_past_line_cm(kind, destination):
    # How far past the line the robot should stop
    if kind == "turn":
        return AXLE_TO_SENSOR_CM
    if action_at(destination) == "dropoff":
        return DROPOFF_PAST_STRIPE_CM
    if action_at(destination) == "pickup":
        return PICKUP_PAST_STRIPE_CM
    return 0


def is_curved(start, destination):
    if start in ROUNDABOUT and destination in ROUNDABOUT:
        return True
    return (start, destination) in CURVED_EDGES or (destination, start) in CURVED_EDGES


def follow_edge(robot, start, destination, kind, sensor_cm, speed_cm_s=SPEED_CM_S):
    # Follows the line from start to destination.
    # sensor_cm: how far along the edge the sensor already is
    to_node_cm = graph[start][destination] - sensor_cm

    robot.steer_channels = (2, 3, 4, 5)
    # The middle four sensors lose the line in a tight curve
    if is_curved(start, destination):
        robot.steer_channels = None
        speed_cm_s = min(speed_cm_s, CURVE_SPEED_CM_S)
        if start in ROUNDABOUT and destination in ROUNDABOUT:
            robot.steer_channels = ring_steer_channels(start, destination)

    # The first part after the ring is still curved
    if start in ROUNDABOUT and destination not in ROUNDABOUT:
        slow_cm = min(RING_EXIT_CM, to_node_cm - 1)
        robot.follow_line(CURVE_SPEED_CM_S, distance_cm=slow_cm, end_speed_cm_s=CURVE_SPEED_CM_S)
        to_node_cm -= slow_cm

    # Nothing to detect at a bend, so drive the distance from the map
    if kind == "bend":
        if to_node_cm > 1:
            robot.follow_line(speed_cm_s, distance_cm=to_node_cm, end_speed_cm_s=speed_cm_s)
        return

    # The road bends into the ring, so slow down before it
    window_speed = speed_cm_s
    if destination in ROUNDABOUT:
        window_speed = min(speed_cm_s, CURVE_SPEED_CM_S)

    max_distance = to_node_cm * EDGE_DISTANCE_MULTIPLIER + EDGE_DISTANCE_TOLERANCE_CM
    sensor_now_cm = graph[start][destination] - to_node_cm
    # Drive the first part with the detector off
    blind_cm = max(to_node_cm - DETECT_WINDOW_CM, LEAVE_NODE_CM - sensor_now_cm)
    blind_cm = min(blind_cm, to_node_cm - 2)
    if blind_cm > 0:
        robot.follow_line(speed_cm_s, distance_cm=blind_cm, end_speed_cm_s=window_speed)
        to_node_cm -= blind_cm
        max_distance -= blind_cm
    speed_cm_s = window_speed

    channels = OUTER_CHANNELS
    threshold = JUNCTION_THRESHOLD
    if start in ROUNDABOUT and destination in ROUNDABOUT:
        # Only watch the outermost sensor on the side of the exit, as the curve cannot reach it
        channels = (ring_exit_channel(start, destination),)
        threshold = 1

    junction_seen = make_junction_detector(robot.sensor, robot.noise_floor, channels, threshold)

    # Go on at the same speed when the junction is seen
    if kind == "pass":
        robot.follow_line(speed_cm_s, distance_cm=max_distance, end_speed_cm_s=speed_cm_s, until=junction_seen)
        check_junction_seen(robot, junction_seen, start, destination)
        return

    # Turn or stop: drive fast, then slowly the last APPROACH_ZONE_CM
    stop_past_cm = stop_past_line_cm(kind, destination)
    approach_cm_s = min(APPROACH_SPEED_CM_S, speed_cm_s)
    fast_cm = to_node_cm - APPROACH_ZONE_CM
    seen_early = False
    if fast_cm > 0:
        robot.follow_line(speed_cm_s, distance_cm=fast_cm, end_speed_cm_s=approach_cm_s, until=junction_seen)
        seen_early = junction_seen()
    else:
        fast_cm = 0

    if not seen_early:
        creep_end_speed = approach_cm_s if stop_past_cm > 0 else 0
        robot.follow_line(
            approach_cm_s,
            distance_cm=max_distance - fast_cm,
            end_speed_cm_s=creep_end_speed,
            until=junction_seen,
        )
        check_junction_seen(robot, junction_seen, start, destination)
        # Brake evenly from the line to the stop
        if stop_past_cm > 0:
            robot.drive(approach_cm_s, distance_cm=stop_past_cm)
        return

    # The junction came early, so the robot is already past the line.
    # Calculate how far it took to brake and drive the rest, or back
    if speed_cm_s > approach_cm_s:
        print("Warning: %s seen early, map distance from %s may be too long" % (destination, start))
    braked_cm = (speed_cm_s**2 - approach_cm_s**2) / (2 * robot.acceleration_cm_s2)
    forward_cm = stop_past_cm - braked_cm
    robot.drive(approach_cm_s, distance_cm=max(forward_cm, 1))
    if forward_cm < 1:
        robot.drive(approach_cm_s, distance_cm=1 - forward_cm, direction="backward")


def check_junction_seen(robot, junction_seen, start, destination):
    if not junction_seen():
        robot.stop()
        raise RuntimeError("Junction %s was not detected from %s." % (destination, start))


def ring_exit_channel(start, destination):
    # The outermost sensor on the side where the exit leaves the ring
    for neighbor in graph[destination]:
        if neighbor not in ROUNDABOUT:
            if get_direction(start, destination, neighbor) == "left":
                return 0
            return 7
    raise ValueError("%s has no exit from the ring." % destination)


def ring_steer_channels(start, destination):
    # Steer without the two sensors on the side of the exit, so it does not pull the robot out of the ring
    if all(neighbor in ROUNDABOUT for neighbor in graph[destination]):
        return None
    if ring_exit_channel(start, destination) == 0:
        return (2, 3, 4, 5, 6, 7)
    return (0, 1, 2, 3, 4, 5)


def turn_for_route(robot, previous, current, next_node, kind):
    # follow_edge() stopped with the axle on the junction, so only the turn is left
    if kind == "turn":
        robot.sensor_turn(get_direction(previous, current, next_node))
    elif kind == "stop":
        robot.sensor_turn("right")


def build_mission():
    # [1:] so the node two routes share is not there twice
    route = build_route(START_NODE, [], WHITE_PICKUP)
    route += build_route(WHITE_PICKUP, WHITE_DROPOFFS, RED_PICKUP)[1:]
    route += build_route(RED_PICKUP, RED_DROPOFFS)[1:]
    return route


def action_at(node):
    if node in (WHITE_PICKUP, RED_PICKUP):
        return "pickup"
    if node in WHITE_DROPOFFS or node in RED_DROPOFFS:
        return "dropoff"
    return None


def do_action(robot, collector, action, packages_to_pick=5):
    # Runs when the robot stands still at a stop
    if action == "pickup":
        collector.lift_robot()
        for _ in range(packages_to_pick):
            collector.pickup_package()
        collector.lower_robot()
    elif action == "dropoff":
        collector.deliver_package()
        robot.drive(SPEED_CM_S, DROPOFF_BACK_CM, direction="backward")


def sensor_past_stripe_cm(stop, collector):
    # Where the sensor is after the action, measured from the stripe
    cm = stop_past_line_cm("stop", stop)
    if action_at(stop) == "dropoff" and collector is not None:
        cm -= DROPOFF_BACK_CM
    return cm


def sensor_after_node_cm(kind, destination, collector):
    # How far along the next edge the sensor is when it starts
    if kind == "turn":
        return AXLE_TO_SENSOR_CM
    if kind == "stop":
        return 2 * AXLE_TO_SENSOR_CM - sensor_past_stripe_cm(destination, collector)
    return 0


def back_out_to_junction(robot, junction, stop, collector):
    # Back out until the axle is on the junction
    sensor_cm = graph[junction][stop] + sensor_past_stripe_cm(stop, collector)
    axle_cm = sensor_cm - AXLE_TO_SENSOR_CM
    if axle_cm > 0.5:
        robot.drive(APPROACH_SPEED_CM_S, axle_cm, direction="backward")
    elif axle_cm < -0.5:
        robot.drive(APPROACH_SPEED_CM_S, -axle_cm)


def turn_facing_stop(stop, junction, next_node):
    # The robot still faces the stop it backed out of, so left and right are swapped
    direction = get_direction(stop, junction, next_node)
    if direction == "left":
        return "right", 0
    if direction == "right":
        return "left", 0
    # Straight on from the stop is half a turn, past one line
    return "right", 1


def follow_route(robot, route, collector=None, speed_cm_s=SPEED_CM_S, sensor_cm=0):
    # collector=None: only drive the route
    if len(route) < 2:
        return

    for start, destination in zip(route, route[1:]):
        if start not in graph or destination not in graph[start]:
            raise ValueError(
                "Route contains a non-adjacent edge: %s -> %s." % (start, destination)
            )

    index = 0
    while index < len(route) - 1:
        start = route[index]
        destination = route[index + 1]
        next_node = route[index + 2] if index + 2 < len(route) else None
        kind = node_type(start, destination, next_node)
        follow_edge(robot, start, destination, kind, sensor_cm, speed_cm_s)
        sensor_cm = sensor_after_node_cm(kind, destination, collector)

        action = action_at(destination)
        if action is not None and collector is not None:
            print("At", destination, "->", action)
            do_action(robot, collector, action)

        # The edge back to the junction is driven here, so skip it
        if destination in BACK_OUT_STOPS and index + 3 < len(route):
            back_out_to_junction(robot, start, destination, collector)
            direction, skip_lines = turn_facing_stop(destination, start, route[index + 3])
            robot.sensor_turn(direction, skip_lines=skip_lines)
            sensor_cm = AXLE_TO_SENSOR_CM
            index += 2
            continue

        if next_node is not None:
            turn_for_route(robot, start, destination, next_node, kind)
        index += 1

    robot.stop()


def main():
    from robot_config_logistic import robot, collector

    robot.drive(SPEED_CM_S, START_DRIVE_CM, end_speed_cm_s=SPEED_CM_S)
    route = build_mission()
    # The robot starts with the sensor on S
    sensor_cm = START_DRIVE_CM
    print("Route:", " -> ".join(route))
    follow_route(robot, route, collector, sensor_cm=sensor_cm)


sleep_ms(500)

if __name__ == "__main__":
    main()
