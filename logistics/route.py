from dijkstra import dijkstra
from nearest_neighbor import nearest_neighbor

def get_shortest_path(start, end):
    distances, previous = dijkstra(start)
    path = [end]

    if distances[end] == float("inf"):
        raise ValueError(f"No path found from {start} to {end}")

    while path[-1] != start:
        path.append(previous[path[-1]])

    path.reverse()
    return path


def build_route(start, dropoffs, destination=None):
    order = nearest_neighbor(start, dropoffs)

    if destination is not None:
        order.append(destination)

    full_route = [start]
    current = start

    for next_stop in order:
        path = get_shortest_path(current, next_stop)

        # Skip the first node, as it is already in the route
        full_route.extend(path[1:])
        current = next_stop

    return full_route


def print_route(start, dropoffs, destination=None):
    stops = [start]
    stops.extend(dropoffs)
    if destination is not None:
        stops.append(destination)

    for leg_start, leg_end in zip(stops, stops[1:]):
        distances, previous = dijkstra(leg_start)
        path = [leg_end]

        while path[-1] != leg_start:
            path.append(previous[path[-1]])

        path.reverse()
        print(f"{' -> '.join(path)} (distance: {distances[leg_end]})")


def main():
    white_dropoffs = ["WD1", "WD2", "WD3", "WD4", "WD5"]
    route = nearest_neighbor("P1", white_dropoffs)
    print_route("P1", route, "P2")


if __name__ == "__main__":
    main()
