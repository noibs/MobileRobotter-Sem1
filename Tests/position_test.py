import sys
from time import sleep_ms

sys.path.insert(0, "src")

from robot_config_racer import sensor


while True:
    print(sensor.read_position(), sensor.line_count)
    sleep_ms(500)
