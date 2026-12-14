from direction import get_direction

tests = [
    ("S", "I1", "I2"),
    ("S", "I1", "I3"),
    ("I1", "I2", "I5"),
    ("I2", "I5", "I6"),
    ("I5", "I6", "I7"),
]

for previous_node, current_node, next_node in tests:
    direction = get_direction(previous_node, current_node, next_node)

    print(f"From {previous_node} -> {current_node} -> {next_node}: {direction}")