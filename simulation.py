import matplotlib.pyplot as plt
import networkx as nx
import math

from direction import get_direction
from sensors import read_sensors
from line_follower import calculate_error, get_correction

from map import graph, coordinates
from route import build_route

def get_angle(start, end):
    x1, y1 = coordinates[start]
    x2, y2 = coordinates[end]

    return math.atan2(y2 - y1, x2 - x1)


# Beregn ruten
dropoffs = ["WD1", "WD2", "WD3", "WD4", "WD5"]
route = build_route("P1", dropoffs, "P2")


# Opret graf
G = nx.Graph()

for node, neighbors in graph.items():
    for neighbor, weight in neighbors.items():
        G.add_edge(node, neighbor, weight=weight)


# Tegn kortet
fig, ax = plt.subplots(figsize=(12, 9))

nx.draw(
    G,
    coordinates,
    with_labels=True,
    node_size=500,
    node_color="lightblue",
    ax=ax
)

# Tegn ruten
route_edges = list(zip(route[:-1], route[1:]))

nx.draw_networkx_edges(
    G,
    coordinates,
    edgelist=route_edges,
    edge_color="green",
    width=3,
    ax=ax
)


# Robot
robot, = ax.plot([], [], "ro", markersize=12)

robot_arrow = ax.annotate(
    "",
    xy=(0, 0),
    xytext=(0, 0),
    arrowprops=dict(arrowstyle="->", color="red", lw=2),
)

# Sensorer bag på robotten
sensor_points, = ax.plot([], [], "bo", markersize=5)

ax.set_title("Robot Simulation")
ax.set_aspect("equal")

plt.ion()


# Indstillinger
steps = 15
delay = 0.03
sensor_spacing = 2
sensor_distance = 5

current_angle = None

turn_duration = 0.8
steps = 15
delay = 0.03


# Bevæg robotten
for i in range(len(route) - 1):

    start = route[i]
    end = route[i + 1]

    x1, y1 = coordinates[start]
    x2, y2 = coordinates[end]

    target_angle = get_angle(start, end)

    if i == 0:
        direction = "START"
        current_angle = target_angle

    else:
        previous = route[i - 1]
        direction = get_direction(previous, start, end)

        # Vent ved krydset
        robot.set_data([x1], [y1])
        ax.set_title(f"Stop ved {start} - {direction}")
        plt.pause(1.5)

        # Beregn drejevinkel
        angle_difference = (
            target_angle - current_angle + math.pi
        ) % (2 * math.pi) - math.pi

        # Drej gradvist
        turn_steps = 20

        for turn_step in range(1, turn_steps + 1):

            t = turn_step / turn_steps

            angle = current_angle + angle_difference * t

            arrow_x = x1 + math.cos(angle) * 25
            arrow_y = y1 + math.sin(angle) * 25

            robot.set_data([x1], [y1])

            robot_arrow.xy = (arrow_x, arrow_y)
            robot_arrow.set_position((x1, y1))

            ax.set_title(f"Robot drejer {direction}")

            plt.pause(turn_duration / turn_steps)

        current_angle = target_angle

    # Kør fremad
    for step in range(steps):

        t = step / (steps - 1)

        x = x1 + (x2 - x1) * t
        y = y1 + (y2 - y1) * t

        arrow_x = x + math.cos(current_angle) * 12
        arrow_y = y + math.sin(current_angle) * 12

        robot.set_data([x], [y])

        robot_arrow.xy = (arrow_x, arrow_y)
        robot_arrow.set_position((x, y))

        ax.set_title(f"Robot: {start} -> {end} | {direction}")

        plt.pause(delay)

plt.ioff()
plt.show()
