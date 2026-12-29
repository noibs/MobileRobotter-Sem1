import sys
from time import sleep

# The Pico does not look in the folders by itself
sys.path.insert(0, "src")

from robot_config_racer import robot


ACC = 150  # cm/s^2, base speed up/down

PARTS = [
    # speed, distance, end speed, kp, kd, max wheel speed, fixed steer for different sections of the lap
    (120, 100, 110, 0.3, 0.3, 150, 0.0),
    (110, 345, 150, 0.2, 0, 150, 0.0),  # big curve
    (150, 250, 80, 0.2, 0, 150, 0.0),
    (80, 400, 100, 0.6, 0.3, 110, 0.0),  # the S
    (100, None, 120, 0.3, 0.4, 150, 0.0),
]



# How long to go before searching for the red start line
START_SEARCH_CM = 140

start_seen_at_cm = None


def at_start():
    # The start mark is a gap in the line: no sensor sees it for 2.5 cm
    global start_seen_at_cm
    if robot.sensor.line_count != 0:
        start_seen_at_cm = None
        return False
    if start_seen_at_cm is None:
        start_seen_at_cm = robot.driven_cm()
    if robot.driven_cm() - start_seen_at_cm >= 2.5:
        start_seen_at_cm = None
        return True
    return False


def at_start_after_s():
    # until() for part 5: the start mark, but not in the first START_SEARCH_CM
    return robot.driven_cm() > START_SEARCH_CM and at_start()


steer = robot.steer_along_line  # the real steering
fixed_steer = 0.0  # this part's fixed steer


def steer_with_fixed():
    # follow_line() calls robot.steer_along_line, so the parts with a fixed steer get this one instead
    left, right = steer()
    return left + fixed_steer, right - fixed_steer


sleep(1)  # time to let go of the robot
robot.follow_line(100, until=at_start, end_speed_cm_s=120)  # drive to the start mark
while True:
    for speed, distance, end, kp, kd, wheel_max, fixed in PARTS:
        robot.max_wheel_speed_cm_s = wheel_max  # read at the start of each move
        fixed_steer = fixed
        robot.steer_along_line = steer_with_fixed if fixed else steer
        robot.follow_line(
            speed,
            distance,
            end_speed_cm_s=end,
            until=None if distance else at_start_after_s,
            acceleration_cm_s2=ACC,
            kp=kp,
            kd=kd,
        )
