from racer.robot_config_racer import robot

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

ACC = 150  # cm/s^2, base speed up/down. MEASURE: raise until the wheels slip or lose steps

robot.follow_line(100, until=at_start, end_speed_cm_s=120)
while True:
    # end_speed_cm_s = the next segment's speed: the robot brakes BEFORE the slow part
    robot.follow_line(120, 100, end_speed_cm_s=110, acceleration_cm_s2=ACC, kp=0.3, kd=0.3)
    robot.follow_line(110, 345, end_speed_cm_s=150, acceleration_cm_s2=ACC, kp=0.6, kd=0.6)
    robot.follow_line(150, 250, end_speed_cm_s=80, acceleration_cm_s2=ACC, kp=0.2, kd=0.6) # 0.2, 0.5
    robot.follow_line(80, 400, end_speed_cm_s=100, acceleration_cm_s2=ACC, kp=0.6, kd=0)
    robot.follow_line(100, until=at_start, end_speed_cm_s=120, acceleration_cm_s2=ACC, kp=0.3, kd=0.3)
