
from track import is_on_track


def read_sensors(sensor_positions):
    readings = []

    for x, y in sensor_positions:

        if is_on_track(x, y):
            readings.append(1)
        else:
            readings.append(0)

    return readings
