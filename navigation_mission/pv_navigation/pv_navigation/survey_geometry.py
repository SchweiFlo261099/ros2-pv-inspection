"""Check a planar selection before passing it to Fields2Cover. Coordinates are in metres."""

from itertools import combinations
from math import fsum


def turn(a, b, c):
    """Gibt an, auf welcher Seite der Kante a → b der Punkt c liegt."""
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def edges_intersect(a, b, c, d):
    """Prüft, ob sich zwei Kanten im Kartenkoordinatensystem berühren."""
    # Ohne Überlappung in x oder y können sich die Kanten nicht treffen.
    for axis in (0, 1):
        lower = max(min(a[axis], b[axis]), min(c[axis], d[axis]))
        upper = min(max(a[axis], b[axis]), max(c[axis], d[axis]))
        if lower > upper:
            return False

    return (
        turn(a, b, c) * turn(a, b, d) <= 0
        and turn(c, d, a) * turn(c, d, b) <= 0
    )


def polygon_area(vertices):
    """Prüft den Umriss und gibt seine horizontale Fläche in m² zurück."""
    count = len(vertices)
    if count < 3:
        raise ValueError('Klicke mindestens drei Eckpunkte an.')
    if len(set(vertices)) != count:
        raise ValueError('Ein Eckpunkt wurde doppelt erfasst.')

    # Die letzte Kante führt vom letzten Eckpunkt zurück zum ersten.
    edges = list(zip(vertices, vertices[1:] + vertices[:1]))
    for (i, first), (j, second) in combinations(enumerate(edges), 2):
        if j == i + 1 or (i == 0 and j == count - 1):
            # Nachbarkanten teilen sich absichtlich einen Eckpunkt.
            continue
        if edges_intersect(*first, *second):
            raise ValueError('Die Kanten kreuzen oder berühren sich.')

    # Die orientierten Teilflächen ergeben zusammen die Polygonfläche.
    # Der Betrag macht das Ergebnis unabhängig von der Klickrichtung.
    area = abs(fsum(turn(vertices[0], a, b) for a, b in edges)) / 2.0
    if area == 0.0:
        raise ValueError('Die Eckpunkte schließen keine Fläche ein.')

    return area
