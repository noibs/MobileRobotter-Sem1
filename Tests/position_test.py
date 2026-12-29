from time import sleep_ms

from racer.robot_config_racer import sensor


while True:
    print(sensor.read_position(), sensor.line_count)
    sleep_ms(500)
