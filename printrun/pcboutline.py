# This file is part of the Printrun suite.
#
# Printrun is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# Printrun is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with Printrun.  If not, see <http://www.gnu.org/licenses/>.

"""Mill a KiCad board out along its edge"""

import math

import numpy as np

from . import pcbview
from .utils import install_locale
install_locale('pronterface')

APPROACH = 0.5  # mm above the surface
TAB_WIDTH = 2.0  # Material left between board and frame
TAB_THICKNESS = 0.7  # Material left at the bottom of the board
TOLERANCE = 0.005  # Allowed deviation when removing superfluous points


class OutlineError(ValueError):
    """The board can't be milled"""


def signed_area(loop):
    return sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(loop, loop[1:] + loop[:1])) / 2


def contains(loop, point):
    x, y = point
    inside = False
    for (x1, y1), (x2, y2) in zip(loop, loop[1:] + loop[:1]):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) / (y2 - y1) * (x2 - x1):
            inside = not inside
    return inside


def simplify(loop):
    """Remove points which are on a straight line with their neighbours"""
    def reduce(points):
        # Douglas-Peucker algorithm
        first, last = np.array(points[0]), np.array(points[-1])
        if len(points) < 3:
            return points
        inner = np.array(points[1:-1])
        distances = distances_to_segments(inner, first[None], last[None])
        index = int(distances.argmax())
        if distances[index] <= TOLERANCE:
            return [points[0], points[-1]]
        return reduce(points[:index + 2])[:-1] + reduce(points[index + 1:])

    # Split at two points which are corners for sure
    start = max(range(len(loop)), key = lambda i: loop[i])
    loop = loop[start:] + loop[:start]
    half = max(range(len(loop)), key = lambda i: math.dist(loop[i], loop[0]))
    return reduce(loop[:half + 1])[:-1] + reduce(loop[half:] + loop[:1])[:-1]


def distances_to_segments(points, starts, ends):
    """Distance of each point to the nearest segment"""
    result = np.full(len(points), np.inf)
    for a, b in zip(starts, ends):
        d = b - a
        length = d @ d
        t = np.clip((points - a) @ d / length, 0, 1) if length else np.zeros(len(points))
        result = np.minimum(result, np.linalg.norm(points - a - t[:, None] * d, axis = 1))
    return result


def tool_paths(outlines, diameter):
    """Move the board edge outwards, and the edge of cutouts inwards, by the
    radius of the mill.

    Returns the paths as (loop, is_cutout), cutouts first. All of them have the
    board on their right side (climb milling). The last value tells whether
    there are places the mill doesn't fit into."""
    contours = []
    for loop in outlines:
        others = sum(other is not loop and contains(other, loop[0]) for other in outlines)
        # Counterclockwise around material, clockwise around cutouts
        if (signed_area(loop) > 0) != (others % 2 == 0):
            loop = loop[::-1]
        contours.append(loop)
    grown = contours + [pcbview.capsule(a, b, diameter)
                        for loop in contours for a, b in zip(loop, loop[1:] + loop[:1])]
    paths = []
    for loop in pcbview.union_boundary(grown):
        if len(loop) >= 3 and abs(signed_area(loop)) > 0.01:
            loop = simplify(loop)
            paths.append((loop[::-1], signed_area(loop) < 0))
    if not paths:
        raise OutlineError(_("The board has no outline"))
    paths.sort(key = lambda path: not path[1])

    starts = np.array([p for loop, _cutout in paths for p in loop])
    ends = np.array([p for loop, _cutout in paths for p in loop[1:] + loop[:1]])
    # Check the whole edge, not only its corners: boards next to each other may
    # have a gap in between which is too small
    edge = np.concatenate([np.linspace(a, b, max(2, math.ceil(math.dist(a, b)) + 1))
                           for loop in contours for a, b in zip(loop, loop[1:] + loop[:1])])
    # The mill can't get closer to the corner of a rectangular cutout than this
    limit = diameter / 2 * math.sqrt(2) + 0.1
    return paths, bool((distances_to_segments(edge, starts, ends) > limit).any())


def place_tabs(loop, count, width):
    """Choose the centers (distances along the loop) of the holding tabs,
    evenly distributed but preferably not in corners"""
    lengths = [math.dist(a, b) for a, b in zip(loop, loop[1:] + loop[:1])]
    total = sum(lengths)
    count = min(count, int(total / (3 * width)))
    allowed = []
    position = 0
    for length in lengths:
        if length > width + 1:
            allowed.append((position + (width + 1) / 2, position + length - (width + 1) / 2))
        position += length
    tabs = []
    for i in range(count):
        target = (i + 0.5) * total / count
        candidates = [min(max(target, low), high) for low, high in allowed] + [target]
        candidates = [c for c in candidates
                      if all(min(abs(c - t), total - abs(c - t)) > width + 1 for t in tabs)]
        if candidates:
            on_line = [c for c in candidates if c != target or any(a <= c <= b for a, b in allowed)]
            tabs.append(min(on_line or candidates, key = lambda c: abs(c - target)))
    return sorted(tabs), total


def split_at_tabs(loop, count, width):
    """Return the moves around the loop as (end point, is on a tab). The first
    point is the start and is as far as possible from the tabs"""
    tabs, total = place_tabs(loop, count, width)
    marks = []
    position = 0
    for a, b in zip(loop, loop[1:] + loop[:1]):
        marks.append((position, a))
        position += math.dist(a, b)

    def locate(distance):
        distance %= total
        index = max(i for i, mark in enumerate(marks) if mark[0] <= distance)
        begin, a = marks[index]
        end, b = marks[index + 1] if index + 1 < len(marks) else (total, loop[0])
        t = (distance - begin) / (end - begin) if end > begin else 0
        return a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t

    start = 0
    if tabs:
        gaps = [((later - tab) % total or total, tab)
                for tab, later in zip(tabs, tabs[1:] + tabs[:1])]
        gap, tab = max(gaps)
        start = (tab + gap / 2) % total
    borders = {0.0, total}
    borders.update((mark[0] - start) % total for mark in marks)
    ranges = [((tab - start) % total - width / 2, (tab - start) % total + width / 2) for tab in tabs]
    for limits in ranges:
        borders.update(limits)
    borders = sorted(borders)
    moves = [(locate(start), False)]
    for a, b in zip(borders, borders[1:]):
        if b - a > 1e-6:
            on_tab = any(low <= (a + b) / 2 <= high for low, high in ranges)
            moves.append((locate(start + b), on_tab))
    return moves


def outline_gcode(outlines, settings):
    """Create the G-Code for contours in machine coordinates. Returns the lines
    and whether there are places which can't be reached by the mill"""
    paths, unreachable = tool_paths(outlines, settings.mill)
    tab_top = TAB_THICKNESS - pcbview.THICKNESS
    up = "G0 Z%.3f F%g" % (settings.travel_height, settings.travel_feed)
    passes = math.ceil(settings.depth / settings.mill_step - 1e-6)
    depths = [-settings.depth * (i + 1) / passes for i in range(passes)]
    lines = [up]
    for loop, cutout in paths:
        # The piece which falls out of a small cutout is harmless
        length = sum(math.dist(a, b) for a, b in zip(loop, loop[1:] + loop[:1]))
        tabs = settings.tabs if not cutout or length > 60 else 0
        moves = split_at_tabs(loop, tabs, TAB_WIDTH + settings.mill)
        lines += ["G0 X%.4f Y%.4f F%g" % (*moves[0][0], settings.travel_feed),
                  "G0 Z%.3f F%g" % (APPROACH, settings.travel_feed)]
        for depth in depths:
            z = depth
            lines.append("G1 Z%.3f F%g" % (z, settings.mill_plunge))
            feed = " F%g" % settings.mill_feed
            for (x, y), on_tab in moves[1:]:
                wanted = max(depth, tab_top) if on_tab else depth
                if wanted != z:
                    z = wanted
                    lines.append("G1 Z%.3f F%g" % (z, settings.mill_plunge))
                    feed = " F%g" % settings.mill_feed
                lines.append("G1 X%.4f Y%.4f%s" % (x, y, feed))
                feed = ""
        lines.append(up)
    return lines, unreachable
