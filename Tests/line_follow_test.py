import sys

sys.path.insert(0, "src")

from robot_config_racer import robot

robot.follow_line(80, 500)
print("Jitter (latest step):", robot.max_late_us, "us")
print("Slowest core 1 loop:", robot.slowest_loop_us, "us")

