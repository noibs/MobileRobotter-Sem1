import sys
from time import sleep_ms, ticks_diff, ticks_us

sys.path.insert(0, "src")

from robot_config_racer import sensor

# Prints how long one read of all sensors takes, and the raw values
while True:
    start = ticks_us()
    values = sensor.read_raw()
    elapsed = ticks_diff(ticks_us(), start)
    print(elapsed, "us", values)
    sleep_ms(200)
