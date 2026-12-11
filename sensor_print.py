import time

from robot_config import robot;
s = robot.sensor

while True:
    v = s.read_raw()
    print([(v[i] - s.min_value[i]) * 1000 // s._span[i] for i in range(8)], "\n\n\n\n\n\n\n\n\n")
    time.sleep_ms(10)