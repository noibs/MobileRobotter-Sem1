import sys

# The Pico does not look in the folders by itself
sys.path.insert(0, "src")

# Use the line for the robot you are calibrating
from robot_config_racer import robot, sensor
# from robot_config_logistic import robot, sensor

sensor.calibrate(robot)
print("Calibrated. min:", sensor.min_value, "max:", sensor.max_value)
