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
# Curved roads outside the ring, driven like the ring: all eight sensors and CURVE_SPEED_CM_S.
# One pair per road, the order doesn't matter. Add more here if another curve loses the line
CURVED_EDGES = (("I16", "I15"),)
# Top speed on the ring and the curved roads. Why slower: at full speed the robot can't steer
# hard enough in time and drives off the curve
CURVE_SPEED_CM_S = 10
# Leaving the ring: how far the robot keeps curve speed before it speeds up
RING_EXIT_CM = 15
# Speed between nodes. Raise this one to test how fast the robot can go
SPEED_CM_S = 35
# Speed the robot creeps onto a stop or turn line with, so it stops exactly where it should.
# Why a fixed slow speed: driving straight at a stripe, the sensor sees nothing until it is on it,
# so the map distance is the only warning. We slow down in time and look for the line slowly
APPROACH_SPEED_CM_S = 13
# How long before a stop or turn node the robot is down to APPROACH_SPEED_CM_S
APPROACH_ZONE_CM = 10
# The junction detector is only on for the last DETECT_WINDOW_CM before a node. Why: a curve, or the
# ring right after leaving it, can push the line under the outer sensors and look like a junction.
# Must be bigger than the biggest error in the map's distances, or a junction is driven past unseen
DETECT_WINDOW_CM = 25
# The detector stays off until the sensor is this far past the junction the edge starts at. Why: after
# driving straight through a junction, its lines (or a road leaving at a slant) are still under the
# outer sensors, and the detector would count the same junction twice
LEAVE_NODE_CM = 8
# How far the robot drives straight at the start, before it follows the line from S
START_DRIVE_CM = 20
# From the sensor to the wheel axle: drive this far past a turn line, so the robot turns on the junction
AXLE_TO_SENSOR_CM = 14
# How far past the drop-off stripe the robot stops before delivering
DROPOFF_PAST_STRIPE_CM = 6
# How far past the pickup stripe the robot stops, so the magnet reaches the packages. MEASURE: 1-2 cm
PICKUP_PAST_STRIPE_CM = 1.5
# How far the robot backs after delivering
DROPOFF_BACK_CM = 8
# Spurs too short to turn around on: turning on the spot, the sensor (14 cm in front of the axle)
# sweeps over the junction's other lines and stops on the wrong one. The robot backs out to the
# junction instead and turns there. WD3 is only 17 cm long
BACK_OUT_STOPS = ("WD3",)
# Bends (2 lines) that are too sharp to take at full speed: the robot slows down to
# APPROACH_SPEED_CM_S at the bend. I12 is a 90 degree corner in map.py
SHARP_BENDS = ("I12",)
# How far past a sharp bend the robot keeps approach speed before it speeds up again.
# The axle is 14 cm behind the sensor, so the robot is through the corner a bit after that
SHARP_BEND_EXIT_CM = 20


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


def node_type(previous, current, next_node):
    # What the robot does at current, decided before it drives there:
    #   "stop": pickup or drop-off (a dead end), or the end of the route. Creep onto the stripe and stop
    #   "turn": a junction where the route turns. Creep onto it, stop with the axle on it, turn
    #   "pass": a junction the route goes straight through, also around the ring. Don't brake at all
    #   "bend": 2 lines, nothing to see. Goes by the map distance and doesn't stop
    if next_node is None or len(graph[current]) == 1:
        return "stop"
    if len(graph[current]) == 2:
        return "bend"
    # Driving around the ring is straight on: get_direction sees the circle's bend as a turn
    if previous in ROUNDABOUT and current in ROUNDABOUT and next_node in ROUNDABOUT:
        return "pass"
    if get_direction(previous, current, next_node) == "straight":
        return "pass"
    return "turn"


def stop_past_line_cm(kind, destination):
    # How far past the line the robot should stand still at a "turn" or "stop" node
    if kind == "turn":
        return AXLE_TO_SENSOR_CM
    if action_at(destination) == "dropoff":
        return DROPOFF_PAST_STRIPE_CM
    if action_at(destination) == "pickup":
        return PICKUP_PAST_STRIPE_CM
    return 0  # end of route: stop on the line


def is_curved(start, destination):
    # Every edge on the ring, plus the curved roads in CURVED_EDGES (either direction)
    if start in ROUNDABOUT and destination in ROUNDABOUT:
        return True
    return (start, destination) in CURVED_EDGES or (destination, start) in CURVED_EDGES


def follow_edge(robot, start, destination, kind, sensor_cm, speed_cm_s=SPEED_CM_S):
    # Follow the line from start to destination. kind (from node_type) says how the edge ends.
    # sensor_cm: how far along the edge the sensor already is. Why: the sensor is 14 cm in front of
    # the axle, so after turning on a junction it is already 14 cm into the new edge
    to_node_cm = graph[start][destination] - sensor_cm  # how far the robot drives until the sensor is on destination

    if start in SHARP_BENDS:
        # The sensor is on the corner, but the robot hasn't turned yet. Why slow here too: the robot
        # arrives slowly, but would speed up again in the middle of the corner. All eight sensors,
        # because the line swings far out to the side in a 90 degree corner
        robot.steer_channels = None
        slow_cm = min(SHARP_BEND_EXIT_CM, to_node_cm - 1)
        robot.follow_line(APPROACH_SPEED_CM_S, distance_cm=slow_cm, end_speed_cm_s=APPROACH_SPEED_CM_S)
        to_node_cm -= slow_cm

    robot.steer_channels = (2, 3, 4, 5)
    if is_curved(start, destination):
        # Too tight to hold with the middle four sensors at full speed: steer with all eight, slower
        robot.steer_channels = None
        speed_cm_s = min(speed_cm_s, CURVE_SPEED_CM_S)
        if start in ROUNDABOUT and destination in ROUNDABOUT:
            robot.steer_channels = ring_steer_channels(start, destination)

    if start in ROUNDABOUT and destination not in ROUNDABOUT:
        # Leaving the ring: the robot turned on the ring's junction, so the first part is still in the
        # curve. Drive it at curve speed before speeding up (like the last part into the ring)
        slow_cm = min(RING_EXIT_CM, to_node_cm - 1)
        robot.follow_line(CURVE_SPEED_CM_S, distance_cm=slow_cm, end_speed_cm_s=CURVE_SPEED_CM_S)
        to_node_cm -= slow_cm

    if kind == "bend":
        # Nothing to see at a bend, so drive the map distance and go on without stopping.
        # A sharp bend ends slowly, so the robot takes the corner at approach speed
        end_speed = APPROACH_SPEED_CM_S if destination in SHARP_BENDS else speed_cm_s
        if to_node_cm > 1:
            robot.follow_line(speed_cm_s, distance_cm=to_node_cm, end_speed_cm_s=end_speed)
        return

    # Driving into the ring: the last part of the road (the detector window) at curve speed too.
    # Why: the road bends into the ring, and at full speed the robot overshoots the ring's junctions
    window_speed = speed_cm_s
    if destination in ROUNDABOUT:
        window_speed = min(speed_cm_s, CURVE_SPEED_CM_S)

    # The junction detector is off for most of the edge, so curves can't fool it, and for the first
    # LEAVE_NODE_CM past the start node, where the junction we just passed is still under the sensor
    max_distance = to_node_cm * EDGE_DISTANCE_MULTIPLIER + EDGE_DISTANCE_TOLERANCE_CM
    sensor_now_cm = graph[start][destination] - to_node_cm
    blind_cm = max(to_node_cm - DETECT_WINDOW_CM, LEAVE_NODE_CM - sensor_now_cm)
    blind_cm = min(blind_cm, to_node_cm - 2)  # always look for the junction over the last 2 cm at least
    if blind_cm > 0:
        robot.follow_line(speed_cm_s, distance_cm=blind_cm, end_speed_cm_s=window_speed)
        to_node_cm -= blind_cm
        max_distance -= blind_cm
    speed_cm_s = window_speed

    channels = OUTER_CHANNELS
    threshold = JUNCTION_THRESHOLD
    if start in ROUNDABOUT and destination in ROUNDABOUT:
        # In the ring the curve pulls the line to the inside, while the exit leaves on the outside.
        # So watch only the outermost sensor on the exit's side: the curve can't reach it
        channels = (ring_exit_channel(start, destination),)
        threshold = 1

    junction_seen = make_junction_detector(robot.sensor, robot.noise_floor, channels, threshold)

    if kind == "pass":
        # end_speed = full speed: when the junction is seen the move just ends, without braking,
        # and the next edge goes on at the same speed
        robot.follow_line(speed_cm_s, distance_cm=max_distance, end_speed_cm_s=speed_cm_s, until=junction_seen)
        check_junction_seen(robot, junction_seen, start, destination)
        return

    # "turn" or "stop": fast until APPROACH_ZONE_CM before the node, then creep onto the line.
    # The detector is on in both parts, so a line that comes early (map distance too long) is still seen
    stop_past_cm = stop_past_line_cm(kind, destination)
    # Never creep faster than the edge itself: in the ring the curve speed can be the lower one
    approach_cm_s = min(APPROACH_SPEED_CM_S, speed_cm_s)
    fast_cm = to_node_cm - APPROACH_ZONE_CM
    seen_early = False
    if fast_cm > 0:
        # move() brakes by itself so it is down to approach speed exactly at the end of fast_cm
        robot.follow_line(speed_cm_s, distance_cm=fast_cm, end_speed_cm_s=approach_cm_s, until=junction_seen)
        seen_early = junction_seen()
    else:
        fast_cm = 0

    if not seen_early:
        # Why end at approach speed when there is still a bit to drive: the move ends the moment the
        # line is seen without braking, and the drive below brakes evenly over the rest of the distance
        creep_end_speed = approach_cm_s if stop_past_cm > 0 else 0
        robot.follow_line(
            approach_cm_s,
            distance_cm=max_distance - fast_cm,
            end_speed_cm_s=creep_end_speed,
            until=junction_seen,
        )
        check_junction_seen(robot, junction_seen, start, destination)
        if stop_past_cm > 0:
            # One even braking from the line to the stop point, no stop in between
            robot.drive(approach_cm_s, distance_cm=stop_past_cm)
        return

    # Seen in the fast part: the robot braked down to approach speed past the line.
    # Estimate how far that took (v^2 = v_start^2 + 2*a*s) and drive only the rest, or back if too far
    if speed_cm_s > approach_cm_s:  # same speed in both parts (e.g. the ring): nothing went wrong
        print("Warning: %s seen early, map distance from %s may be too long" % (destination, start))
    braked_cm = (speed_cm_s**2 - approach_cm_s**2) / (2 * robot.acceleration_cm_s2)
    forward_cm = stop_past_cm - braked_cm
    # At least 1 cm forward, so the robot brakes down from approach speed instead of stopping at once
    robot.drive(approach_cm_s, distance_cm=max(forward_cm, 1))
    if forward_cm < 1:
        robot.drive(approach_cm_s, distance_cm=1 - forward_cm, direction="backward")


def check_junction_seen(robot, junction_seen, start, destination):
    if not junction_seen():
        robot.stop()
        raise RuntimeError("Junction %s was not detected from %s." % (destination, start))


def ring_exit_channel(start, destination):
    # The outermost sensor on the side where destination's exit leaves the ring.
    # "left" -> channel 0, the same side sensor_turn("left") looks for lines on
    for neighbor in graph[destination]:
        if neighbor not in ROUNDABOUT:
            if get_direction(start, destination, neighbor) == "left":
                return 0
            return 7
    raise ValueError("%s has no exit from the ring." % destination)


def ring_steer_channels(start, destination):
    # The ring bends to the inside, and its exits leave on the outside. With all eight sensors the
    # robot drives straight past the exits, so an exit under the outer sensors would pull it out of
    # the ring. So steer with the middle four plus the two on the inside of the curve
    if all(neighbor in ROUNDABOUT for neighbor in graph[destination]):
        return None  # destination has no exit (I17), nothing to pull the robot out
    if ring_exit_channel(start, destination) == 0:
        return (2, 3, 4, 5, 6, 7)
    return (0, 1, 2, 3, 4, 5)


def turn_for_route(robot, previous, current, next_node, kind):
    # follow_edge() already stopped the robot with the axle on the junction, so only the turn is left.
    # "pass" and "bend" nodes need nothing: the robot is still driving
    if kind == "turn":
        robot.sensor_turn(get_direction(previous, current, next_node))
    elif kind == "stop":
        robot.sensor_turn("right")  # u-turn at a dead end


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
        # The 5 cm past the stripe is driven in follow_edge (DROPOFF_PAST_STRIPE_CM), in one braking
        collector.deliver_package()
        robot.drive(SPEED_CM_S, DROPOFF_BACK_CM, direction="backward")


def sensor_past_stripe_cm(stop, collector):
    # Where the sensor stands after the stop's action, counted from the stripe (negative = before it):
    # how far past the stripe we stopped, minus what the drop-off backed
    cm = stop_past_line_cm("stop", stop)
    if action_at(stop) == "dropoff" and collector is not None:
        cm -= DROPOFF_BACK_CM
    return cm


def sensor_after_node_cm(kind, destination, collector):
    # How far along the NEXT edge the sensor is when it starts, see follow_edge()
    if kind == "turn":
        return AXLE_TO_SENSOR_CM  # turned with the axle on the junction
    if kind == "stop":
        # u-turn around the axle, which is 14 cm behind the sensor: the sensor ends 14 cm behind the axle
        return 2 * AXLE_TO_SENSOR_CM - sensor_past_stripe_cm(destination, collector)
    return 0  # "pass" and "bend": the edge ended with the sensor on the node


def back_out_to_junction(robot, junction, stop, collector):
    # Back straight out of a short spur until the wheel axle is on the junction
    sensor_cm = graph[junction][stop] + sensor_past_stripe_cm(stop, collector)
    axle_cm = sensor_cm - AXLE_TO_SENSOR_CM
    if axle_cm > 0.5:
        robot.drive(APPROACH_SPEED_CM_S, axle_cm, direction="backward")
    elif axle_cm < -0.5:
        robot.drive(APPROACH_SPEED_CM_S, -axle_cm)


def turn_facing_stop(stop, junction, next_node):
    # The robot stands on the junction but faces the stop it backed out of.
    # get_direction() gives the turn for a robot coming FROM the stop, so facing the other way:
    # left and right swap. Returns (direction, lines to skip) for sensor_turn()
    direction = get_direction(stop, junction, next_node)
    if direction == "left":
        return "right", 0
    if direction == "right":
        return "left", 0
    # Straight on from the stop = turn half around. On a 4-way junction the sensor passes
    # one side line on the way, so skip it
    return "right", 1


def follow_route(robot, route, collector=None, speed_cm_s=SPEED_CM_S, sensor_cm=0):
    # collector=None: just drive the route, no pickups or drop-offs.
    # sensor_cm: how far past the first node the sensor is when we start
    if len(route) < 2:
        return

    for start, destination in zip(route, route[1:]):
        if start not in graph or destination not in graph[start]:
            raise ValueError(
                "Route contains a non-adjacent edge: %s -> %s." % (start, destination)
            )

    # What the robot believed it drove, printed when it stops (also on an error or Ctrl-C).
    # Why not print as it drives: printing between two moves at speed makes the steppers stutter
    driven = []
    try:
        follow_route_edges(robot, route, collector, speed_cm_s, sensor_cm, driven)
    finally:
        robot.stop()
        print("Driven:", " | ".join(driven))


def follow_route_edges(robot, route, collector, speed_cm_s, sensor_cm, driven):
    index = 0
    while index < len(route) - 1:
        start = route[index]
        destination = route[index + 1]
        next_node = route[index + 2] if index + 2 < len(route) else None
        kind = node_type(start, destination, next_node)
        driven.append("%s->%s %s" % (start, destination, kind))
        follow_edge(robot, start, destination, kind, sensor_cm, speed_cm_s)
        sensor_cm = sensor_after_node_cm(kind, destination, collector)

        # Is destination one of the stops? Then the robot is standing still there now
        action = action_at(destination)
        if action is not None and collector is not None:
            print("At", destination, "->", action)
            do_action(robot, collector, action)

        if destination in BACK_OUT_STOPS and index + 3 < len(route):
            # No room to turn around: back out to the junction (start) and turn there towards
            # the node after it. Why index + 2: the edge back to the junction is now driven
            back_out_to_junction(robot, start, destination, collector)
            direction, skip_lines = turn_facing_stop(destination, start, route[index + 3])
            robot.sensor_turn(direction, skip_lines=skip_lines)
            sensor_cm = AXLE_TO_SENSOR_CM  # turned with the axle on the junction
            index += 2
            continue

        if next_node is not None:
            turn_for_route(robot, start, destination, next_node, kind)
        index += 1


def main():
    from robot_config_logistic import robot, collector

    # Shows which main.py the Pico runs. If this line is missing, the Pico has an old copy
    print("main.py with ring speed: speed %d, curve %d, ring exit %d cm" % (SPEED_CM_S, CURVE_SPEED_CM_S, RING_EXIT_CM))

    robot.drive(SPEED_CM_S, START_DRIVE_CM, end_speed_cm_s=SPEED_CM_S)
    route = build_mission()
    sensor_cm = START_DRIVE_CM  # assumes the robot started with the sensor on S
    print("Route:", " -> ".join(route))
    follow_route(robot, route, collector, sensor_cm=sensor_cm)


sleep_ms(500)

if __name__ == "__main__":
    main()
