"""Plot the nodes and coordinates defined in the sibling map.py module."""

import importlib
from collections.abc import Mapping

import matplotlib.pyplot as plt


def _point(value):
	return (
		isinstance(value, (tuple, list))
		and len(value) >= 2
		and isinstance(value[0], (int, float))
		and isinstance(value[1], (int, float))
	)


def _find_coordinates(map_module):
	"""Select the largest mapping of node names to (x, y) coordinates."""
	candidates = []
	for name, value in vars(map_module).items():
		if name.startswith("_"):
			continue
		if isinstance(value, Mapping):
			points = {key: val for key, val in value.items() if _point(val)}
			if points:
				candidates.append(points)
	if not candidates:
		raise ValueError("map.py must contain a mapping of node names to (x, y) coordinates")
	return max(candidates, key=len)


def _category(node):
	name = str(node).lower().replace("_", " ").replace("-", " ")
	if "s" in name:
		return "start"
	if "p" in name or "pick up" in name:
		return "pickup"
	if "rd" in name:
		return "rd"
	if "wd" in name:
		return "wd"
	return "junction"


def draw_map():
	map_module = importlib.import_module("map")
	coordinates = _find_coordinates(map_module)
	graph = getattr(map_module, "graph", {})
	styles = {
		"junction": {"color": "black", "label": "Junction"},
		"start": {"color": "green", "label": "Start"},
		"pickup": {"color": "blue", "label": "Pickup"},
		"rd": {"color": "red", "label": "RD"},
		"wd": {"color": "white", "edgecolors": "black", "label": "WD"},
	}

	fig, ax = plt.subplots()
	seen_edges = set()
	if isinstance(graph, Mapping):
		for node, neighbors in graph.items():
			if node not in coordinates or not isinstance(neighbors, Mapping):
				continue

			for neighbor, weight in neighbors.items():
				edge = frozenset((node, neighbor))

				if neighbor not in coordinates or edge in seen_edges:
					continue

				seen_edges.add(edge)

				start = coordinates[node]
				end = coordinates[neighbor]

				# Draw the connection line between the two nodes.
				ax.plot(
					[start[0], end[0]],
					[start[1], end[1]],
					color="gray",
					linewidth=1,
					alpha=0.7,
					zorder=1,
				)

				# Find the midpoint of the line to place the weight annotation.
				mid_x = (start[0] + end[0]) / 2
				mid_y = (start[1] + end[1]) / 2

				# Show the weight of the edge on the map.
				ax.annotate(
					str(weight),
					(mid_x, mid_y),
					fontsize=7,
					color="gray",
				)

	for category, style in styles.items():
		nodes = [(node, point) for node, point in coordinates.items() if _category(node) == category]
		if not nodes:
			continue
		ax.scatter(
			[point[0] for _, point in nodes],
			[point[1] for _, point in nodes],
			marker="o",
			s=100,
			zorder=2,
			**style,
		)
		for node, (x, y, *_) in nodes:
			ax.annotate(str(node), (x, y), xytext=(5, 5), textcoords="offset points")

	ax.set(title="Mobile Robot Map", xlabel="X", ylabel="Y")
	ax.set_aspect("equal", adjustable="datalim")
	ax.grid(True, linestyle="--", alpha=0.35)
	ax.legend()
	plt.show()
	return fig, ax


if __name__ == "__main__":
	draw_map()
