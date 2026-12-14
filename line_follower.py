
def calculate_error(sensor_readings):
    """
    Beregner linjens placering ud fra 8 IR-sensorer.
    1 = sort
    0 = hvid
    """

    weights = [-7, -5, -3, -1, 1, 3, 5, 7]

    active_positions = [
        weights[i]
        for i in range(8)
        if sensor_readings[i] == 1
    ]

    if not active_positions:
        return None  # Linjen er ikke fundet

    error = sum(active_positions) / len(active_positions)

    return error


def get_correction(error):
    if error is None:
        return "LINE_LOST"

    if error < 0:
        return "LEFT"

    elif error > 0:
        return "RIGHT"

    else:
        return "STRAIGHT"


# Test
tests = [
    [0, 0, 0, 1, 1, 0, 0, 0],
    [1, 1, 0, 0, 0, 0, 0, 0],
    [0, 0, 0, 0, 0, 1, 1, 1],
    [0, 0, 0, 0, 0, 0, 0, 0],
    [0, 1, 1, 1, 0, 0, 0, 0]
]

for readings in tests:
    error = calculate_error(readings)
    correction = get_correction(error)

    print("Sensorer:", readings)
    print("Fejl:", error)
    print("Retning:", correction)
    print()
