from robot_config_racer import robot

start_seen_at_cm = None


def looks_like_start():
    return robot.sensor.line_count == 0


def at_start():
    global start_seen_at_cm
    if not looks_like_start():
        start_seen_at_cm = None  # pattern broken: start over
        return False
    if start_seen_at_cm is None:
        start_seen_at_cm = robot.driven_cm()
    return robot.driven_cm() - start_seen_at_cm >= 2.5

ACC = 250  # cm/s^2, base speed up/down. MEASURE: raise until the wheels slip or lose steps

while True:
    # end_speed_cm_s = the next segment's speed: the robot brakes BEFORE the slow part
    robot.follow_line(120, 400, end_speed_cm_s=150, acceleration_cm_s2=ACC, kp=1, kd=1)
    robot.follow_line(150, 300, end_speed_cm_s=100, acceleration_cm_s2=ACC, kp=1, kd=1)
    robot.follow_line(100, 130, end_speed_cm_s=120, acceleration_cm_s2=ACC, kp=1, kd=1)
    robot.follow_line(120, until=at_start, end_speed_cm_s=120, acceleration_cm_s2=ACC, kp=1, kd=1)