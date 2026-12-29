from dijkstra import dijkstra

def nearest_neighbor(current_node, dropoffs):

    remaining_nodes = dropoffs.copy()
    order = []

    while remaining_nodes:

        distances, _ = dijkstra(current_node)

        # The closest stop from where we are now
        nearest_node = min(remaining_nodes, key=lambda node: distances[node])

        order.append(nearest_node)

        remaining_nodes.remove(nearest_node)

        current_node = nearest_node

    return order
