from robot_config_racer import robot

robot.move(lambda: (0.5, 1.5), 20, 40)  # left curve
robot.move(lambda: (1.5, 0.5), 20, 40)  # right curve
