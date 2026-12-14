"""Order horizontal survey tracks and connect them inside the selected area."""

from collections import Counter
from heapq import heappop, heappush
from itertools import combinations
from math import dist

from pv_navigation.survey_geometry import turn


EPSILON_M = 1e-7


# Horizontal reserve at turns for tracking error and the tilted downward ray.
TURN_INSET_M = 0.60


def inset_track(start, end):
    """Shorten each end of a swath, preserving at least half of short tracks."""
    length = dist(start, end)
    if length <= EPSILON_M:
        raise ValueError('Bahnabschnitt zu kurz.')
    fraction = min(0.25, TURN_INSET_M / length)
    dx, dy = ((b - a) * fraction for a, b in zip(start, end))
    return (start[0] + dx, start[1] + dy), (end[0] - dx, end[1] - dy)


def _inside(point, edges):
    """Test polygon membership, including its boundary."""
    x, y = point
    inside = False
    for a, b in edges:
        if (
            abs(turn(a, b, point)) <= EPSILON_M * dist(a, b)
            and min(a[0], b[0]) - EPSILON_M <= x <= max(a[0], b[0]) + EPSILON_M
            and min(a[1], b[1]) - EPSILON_M <= y <= max(a[1], b[1]) + EPSILON_M
        ):
            return True
        if (a[1] > y) != (b[1] > y):
            crossing_x = a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
            if crossing_x > x:
                inside = not inside
    return inside


def _segment_inside(start, end, edges):
    """Check every interval between boundary intersections."""
    if not (_inside(start, edges) and _inside(end, edges)):
        return False

    length = dist(start, end)
    if length <= EPSILON_M:
        return True
    ux = (end[0] - start[0]) / length
    uy = (end[1] - start[1]) / length
    cuts = [0.0, length]

    for a, b in edges:
        ax, ay = a[0] - start[0], a[1] - start[1]
        bx, by = b[0] - start[0], b[1] - start[1]
        along_a, along_b = ax * ux + ay * uy, bx * ux + by * uy
        side_a, side_b = ux * ay - uy * ax, ux * by - uy * bx

        if abs(side_a) <= EPSILON_M and 0.0 < along_a < length:
            cuts.append(along_a)
        if abs(side_b) <= EPSILON_M and 0.0 < along_b < length:
            cuts.append(along_b)
        if side_a * side_b < 0.0:
            crossing = along_a + (along_b - along_a) * side_a / (side_a - side_b)
            if 0.0 < crossing < length:
                cuts.append(crossing)

    cuts.sort()
    for low, high in zip(cuts, cuts[1:]):
        if high - low <= EPSILON_M:
            continue
        midpoint = (low + high) / 2.0
        if not _inside((start[0] + midpoint * ux, start[1] + midpoint * uy), edges):
            return False
    return True


def _group_tracks(tracks):
    """Group adjacent rows until the sweep splits, merges, or loses overlap."""
    ordered = sorted(
        (tuple(sorted(track)) for track in tracks),
        key=lambda track: (track[0][1], track[0][0]),
    )
    rows = []
    for track in ordered:
        if not rows or track[0][1] - rows[-1][0][0][1] > EPSILON_M:
            rows.append([])
        rows[-1].append(track)

    sections = []
    previous = []
    for row in rows:
        predecessors = [
            [
                index for index, (other, _) in enumerate(previous)
                if min(track[1][0], other[1][0]) - max(track[0][0], other[0][0]) > EPSILON_M
            ]
            for track in row
        ]
        successors = Counter(index for overlap in predecessors for index in overlap)
        current = []
        for track, overlap in zip(row, predecessors):
            if len(overlap) == 1 and successors[overlap[0]] == 1:
                section = previous[overlap[0]][1]
            else:
                section = []
                sections.append(section)
            section.append(track)
            current.append((track, section))
        previous = current
    return sections


def _orient_section(section, north_to_south=False, start_east=False):
    """Sweep a section in either row order and alternate track direction."""
    rows = reversed(section) if north_to_south else section
    return [
        (east, west) if bool(index % 2) != start_east else (west, east)
        for index, (west, east) in enumerate(rows)
    ]


def _next_section(start, sections, connect):
    """Choose the closest reachable entrance among the remaining sections."""
    candidates = []
    for index, section in enumerate(sections):
        for descending, track in ((False, section[0]), (True, section[-1])):
            for start_east, end in enumerate(track):
                candidates.append((dist(start, end), index, descending, bool(start_east), end))
    candidates.sort()

    best_length = float('inf')
    best = None
    for lower_bound, index, descending, start_east, end in candidates:
        if lower_bound >= best_length:
            break
        connection = connect(start, end)
        length = sum(dist(a, b) for a, b in zip(connection, connection[1:]))
        if length < best_length:
            best_length = length
            best = (index, descending, start_east, connection)
    return best


def _link(graph, points, edges, first, second):
    """Add a visibility edge only when the segment remains inside the selected polygon."""
    a, b = points[first], points[second]
    if _segment_inside(a, b, edges):
        distance = dist(a, b)
        graph[first].append((second, distance))
        graph[second].append((first, distance))


def _connect(start, end, vertices, edges, boundary_graph):
    """Find a shortest connection through mutually visible polygon vertices."""
    points = [*vertices, start, end]
    first, last = len(vertices), len(vertices) + 1
    graph = [neighbors.copy() for neighbors in boundary_graph] + [[], []]
    for index in range(len(vertices)):
        _link(graph, points, edges, first, index)
        _link(graph, points, edges, last, index)

    distances = {first: 0.0}
    previous = {}
    queue = [(0.0, first)]
    while queue:
        distance, index = heappop(queue)
        if index == last:
            connection = [end]
            while index != first:
                index = previous[index]
                if points[index] != connection[-1]:
                    connection.append(points[index])
            return connection[::-1]
        if distance > distances[index]:
            continue
        for neighbor, length in graph[index]:
            candidate = distance + length
            if candidate < distances.get(neighbor, float('inf')):
                distances[neighbor] = candidate
                previous[neighbor] = index
                heappush(queue, (candidate, neighbor))

    raise ValueError('Zwischen zwei Bahnen gibt es keine Verbindung innerhalb der Fläche.')


def plan_route(vertices, tracks):
    """Return route points, oriented track segments and connecting polylines."""
    sections = _group_tracks(tracks)
    if not sections:
        raise ValueError('Es sind keine Bahnen zum Verbinden vorhanden.')

    edges = list(zip(vertices, vertices[1:] + vertices[:1]))
    for section in sections:
        for start, end in section:
            if not _segment_inside(start, end, edges):
                raise ValueError('Ein Bahnabschnitt liegt außerhalb der bestätigten Fläche.')

    boundary_graph = None

    def connect(start, end):
        """Use a direct interior segment if possible and build the visibility graph only on demand."""
        nonlocal boundary_graph
        if start == end:
            return [start]
        if _segment_inside(start, end, edges):
            return [start, end]
        if boundary_graph is None:
            boundary_graph = [[] for _ in vertices]
            for first, second in combinations(range(len(vertices)), 2):
                _link(boundary_graph, vertices, edges, first, second)
        return _connect(start, end, vertices, edges, boundary_graph)

    current = _orient_section(sections.pop(0))
    route = [current[0][0]]
    directed_tracks = []
    connections = []

    while True:
        for start, end in current:
            if route[-1] != start:
                connection = connect(route[-1], start)
                connections.append(connection)
                route.extend(connection[1:])
            if route[-1] != end:
                route.append(end)
        directed_tracks.extend(current)

        if not sections:
            return route, directed_tracks, connections

        index, descending, start_east, connection = _next_section(route[-1], sections, connect)
        if len(connection) > 1:
            connections.append(connection)
            route.extend(connection[1:])
        current = _orient_section(sections.pop(index), descending, start_east)
