import heapq
from map import graph

def dijkstra(start):

    # Shortest known distance to each node
    distances = {node: float('infinity') for node in graph}

    # The node we came from, used to build the path
    previous = {}

    distances[start] = 0

    queue = [(0, start)]

    while queue:

        current_distance, current_node = heapq.heappop(queue)

        # A shorter path was already found
        if current_distance > distances[current_node]:
            continue

        for neighbor, weight in graph[current_node].items():

            new_distance = current_distance + weight

            # Save the new path if it is shorter
            if new_distance < distances[neighbor]:

                distances[neighbor] = new_distance

                previous[neighbor] = current_node

                heapq.heappush(queue, (new_distance, neighbor))

    return distances, previous
