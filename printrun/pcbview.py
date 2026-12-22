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

"""Read the outline and the copper of a KiCad board to display it in 3D"""

import json
import math
import os
import re
from ctypes import CFUNCTYPE, POINTER, c_double, c_float, c_ubyte, c_uint, c_void_p, cast

import numpy as np

from .gcodealign import BOARD_PREFIX
from .utils import install_locale
install_locale('pronterface')

THICKNESS = 1.5  # mm
COPPER_HEIGHT = 0.035  # mm

token_exp = re.compile(r'"((?:[^"\\]|\\.)*)"|([()])|([^\s()"]+)')


class BoardGeometry:
    """Triangles (n x 3 arrays of vertices) in G-Code coordinates"""

    def __init__(self, sheet, copper):
        self.sheet = sheet
        self.copper = copper
        corners = np.concatenate((sheet, copper))
        self.bounds = list(zip(corners.min(0).tolist(), corners.max(0).tolist()))


def parse_sexpr(text):
    """Parse a KiCad file into nested lists of strings"""
    root = []
    stack = [root]
    for quoted, bracket, word in token_exp.findall(text):
        if bracket == "(":
            node = []
            stack[-1].append(node)
            stack.append(node)
        elif bracket:
            stack.pop()
        else:
            stack[-1].append(word or quoted)
    return root[0]


def child(node, name):
    return next((c for c in node if isinstance(c, list) and c and c[0] == name), None)


def children(node, *names):
    return [c for c in node if isinstance(c, list) and c and c[0] in names]


def numbers(node, name, default = None):
    found = child(node, name)
    if found is None:
        return default
    return [float(v) for v in found[1:] if isinstance(v, str) and re.fullmatch(r"[-+.\deE]+", v)]


def point(node, name):
    return tuple(numbers(node, name)[:2])


def placement(x, y, angle):
    """Function which rotates like KiCad (Y pointing down) and moves a point"""
    cos, sin = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    return lambda p: (x + p[0] * cos + p[1] * sin, y - p[0] * sin + p[1] * cos)


def turn(center, start, sweep):
    """Points of an arc, including both ends"""
    dx, dy = start[0] - center[0], start[1] - center[1]
    # Deviate from the real arc by at most 0.01 mm
    step = 2 * math.acos(max(0.9, 1 - 0.01 / max(math.hypot(dx, dy), 1e-6)))
    count = max(2, math.ceil(abs(sweep) / step))
    angles = (sweep * i / count for i in range(count + 1))
    return [(center[0] + dx * math.cos(a) - dy * math.sin(a),
             center[1] + dx * math.sin(a) + dy * math.cos(a)) for a in angles]


def arc_points(start, mid, end):
    """Points of the arc through three points"""
    (ax, ay), (bx, by), (cx, cy) = start, mid, end
    d = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(d) < 1e-9:
        return [start, end]
    a2, b2, c2 = ax * ax + ay * ay, bx * bx + by * by, cx * cx + cy * cy
    center = ((a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d,
              (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d)
    angles = [math.atan2(p[1] - center[1], p[0] - center[0]) for p in (start, mid, end)]
    sweep = (angles[2] - angles[0]) % math.tau
    if (angles[1] - angles[0]) % math.tau > sweep:
        sweep -= math.tau
    return turn(center, start, sweep)[:-1] + [end]


def circle(center, radius):
    return turn(center, (center[0] + radius, center[1]), math.tau)[:-1]


def capsule(a, b, width):
    """Outline of a line with round ends"""
    r = width / 2
    length = math.dist(a, b)
    if length < 1e-6:
        return circle(a, r)
    nx, ny = (b[1] - a[1]) / length * r, (a[0] - b[0]) / length * r
    return turn(b, (b[0] + nx, b[1] + ny), math.pi) + turn(a, (a[0] - nx, a[1] - ny), math.pi)


def rounded_rect(width, height, radius):
    x, y = width / 2 - radius, height / 2 - radius
    if radius < 1e-6:
        return [(-x, -y), (x, -y), (x, y), (-x, y)]
    result = []
    for cx, cy, dx, dy in ((x, y, radius, 0), (-x, y, 0, radius),
                           (-x, -y, -radius, 0), (x, -y, 0, -radius)):
        result += turn((cx, cy), (cx + dx, cy + dy), math.pi / 2)
    return result


def point_list(node):
    """Read (pts (xy X Y) (arc ...) ...)"""
    result = []
    for item in child(node, "pts")[1:]:
        if item[0] == "xy":
            result.append((float(item[1]), float(item[2])))
        elif item[0] == "arc":
            result += arc_points(point(item, "start"), point(item, "mid"), point(item, "end"))
    return result


def graphic_path(node):
    """Points of a gr_*/fp_* item and whether they form a closed shape"""
    kind = node[0].split("_")[1]
    if kind == "line":
        return [point(node, "start"), point(node, "end")], False
    if kind == "arc":
        if child(node, "mid"):
            return arc_points(point(node, "start"), point(node, "mid"), point(node, "end")), False
        # KiCad 5: "start" is the center
        angle = math.radians(numbers(node, "angle")[0])
        return turn(point(node, "start"), point(node, "end"), angle), False
    if kind == "circle":
        center = point(node, "center")
        return circle(center, math.dist(center, point(node, "end"))), True
    if kind == "rect":
        (x1, y1), (x2, y2) = point(node, "start"), point(node, "end")
        radius = (numbers(node, "radius") or [0])[0]
        move = placement((x1 + x2) / 2, (y1 + y2) / 2, 0)
        return [move(p) for p in rounded_rect(abs(x2 - x1), abs(y2 - y1), radius)], True
    if kind == "poly":
        return point_list(node), True
    if kind == "curve":
        a, b, c, d = point_list(node)
        return [tuple((1 - t) ** 3 * a[k] + 3 * (1 - t) ** 2 * t * b[k]
                      + 3 * (1 - t) * t * t * c[k] + t ** 3 * d[k] for k in (0, 1))
                for t in (i / 16 for i in range(17))], False
    return [], False


def graphic_shapes(node, move):
    """Copper contours of a graphic item"""
    path, closed = graphic_path(node)
    path = [move(p) for p in path]
    if not path:
        return []
    stroke = numbers(child(node, "stroke") or node, "width") or [0]
    result = []
    if closed and (child(node, "fill") or ["", "yes"])[1] not in ("no", "none"):
        result.append(path)
    if stroke[0] > 0:
        ends = path[1:] + path[:1] if closed else path[1:]
        result += [capsule(a, b, stroke[0]) for a, b in zip(path, ends)]
    return result


def pad_shapes(pad, move):
    """Copper contours of a pad"""
    kind = pad[3]
    x, y, angle = (numbers(pad, "at") + [0])[:3]
    width, height = numbers(pad, "size")[:2]
    drill = child(pad, "drill")
    offset = numbers(drill, "offset", [0, 0]) if drill else [0, 0]
    place = placement(*move((x, y)), angle)
    if kind == "custom":
        options = child(pad, "options")
        kind = (child(options, "anchor") or ["", "circle"])[1] if options else "circle"
    ratio = {"circle": 0.5, "oval": 0.5}.get(kind, 0)
    if kind == "roundrect":
        ratio = (numbers(pad, "roundrect_rratio") or [0.25])[0]
    if kind == "circle":
        height = width
    outline = rounded_rect(width, height, min(width, height) * ratio)
    result = [[place((px + offset[0], py + offset[1])) for px, py in outline]]
    for item in (child(pad, "primitives") or [])[1:]:
        result += graphic_shapes(item, place)
    return result


def on_layer(node, layer):
    layers = (child(node, "layers") or child(node, "layer") or [])[1:]
    return layer in layers or layer != "Edge.Cuts" and ("*.Cu" in layers or "F&B.Cu" in layers)


def join_paths(paths, strict = False, tolerance = 0.02):
    """Join lines and arcs to closed contours. Open ones are closed by a
    straight line or, if strict, raise a ValueError"""
    paths = [list(p) for p in paths if len(p) > 1]
    loops = []
    while paths:
        loop = paths.pop()
        while math.dist(loop[0], loop[-1]) > tolerance or len(loop) < 3:
            for i, other in enumerate(paths):
                if math.dist(other[0], loop[-1]) <= tolerance:
                    loop += paths.pop(i)[1:]
                    break
                if math.dist(other[-1], loop[-1]) <= tolerance:
                    loop += paths.pop(i)[-2::-1]
                    break
            else:
                if strict:
                    raise ValueError(_("The board outline is not closed near X%.2f Y%.2f") % tuple(loop[-1]))
                break
        if len(loop) >= 3:
            loops.append(loop)
    return loops


def read_board(text, layer, strict = False):
    """Return the contours of the board edge and of the copper layer. If strict,
    there has to be a real, closed edge"""
    board = parse_sexpr(text)
    old_format = (numbers(board, "version") or [0])[0] < 20200000
    if old_format:
        # Up to KiCad 5, items refer to copper layers by their custom names
        number = "0" if layer == "F.Cu" else "31"
        layer = next((entry[1] for entry in child(board, "layers") or []
                      if isinstance(entry, list) and entry[0] == number), layer)
    edges, closed_edges, copper = [], [], []

    def add_graphics(parent, prefix, move):
        for item in parent:
            if not isinstance(item, list) or not item or not item[0].startswith(prefix):
                continue
            if on_layer(item, "Edge.Cuts"):
                path, closed = graphic_path(item)
                (closed_edges if closed else edges).append([move(p) for p in path])
            elif on_layer(item, layer):
                copper.extend(graphic_shapes(item, move))

    add_graphics(board, "gr_", lambda p: p)
    for footprint in children(board, "footprint", "module"):
        move = placement(*(numbers(footprint, "at") + [0])[:3])
        add_graphics(footprint, "fp_", move)
        for pad in children(footprint, "pad"):
            if pad[2] != "np_thru_hole" and on_layer(pad, layer):
                copper += pad_shapes(pad, move)
    for track in children(board, "segment", "arc"):
        if on_layer(track, layer):
            path = [point(track, "start"), point(track, "end")]
            if track[0] == "arc":
                path = arc_points(path[0], point(track, "mid"), path[1])
            width = numbers(track, "width")[0]
            copper += [capsule(a, b, width) for a, b in zip(path, path[1:])]
    for via in children(board, "via"):
        copper.append(circle(point(via, "at"), numbers(via, "size")[0] / 2))
    for zone in children(board, "zone"):
        for polygon in children(zone, "filled_polygon"):
            if on_layer(polygon, layer) or not child(polygon, "layer") and on_layer(zone, layer):
                path = point_list(polygon)
                copper.append(path)
                if old_format and (child(zone, "filled_areas_thickness") or ["", "yes"])[1] != "no":
                    # The fill of old zones also has a border line
                    width = (numbers(zone, "min_thickness") or [0])[0]
                    if width:
                        copper += [capsule(a, b, width) for a, b in zip(path, path[1:] + path[:1])]
    copper = [c for c in copper if len(c) >= 3]
    outlines = closed_edges + join_paths(edges, strict)
    if not outlines and strict:
        raise ValueError(_("The board has no outline"))
    if not outlines and copper:
        # Board without edge: use the area of the copper
        xs, ys = zip(*(p for contour in copper for p in contour))
        outlines = [[(min(xs), min(ys)), (max(xs), min(ys)), (max(xs), max(ys)), (min(xs), max(ys))]]
    return outlines, copper


def triangulate(contours, union):
    """Triangulate the union of all contours or, if not union, the area inside
    of an odd number of contours. Returns an array of n x 2 vertices"""
    oriented = []
    for contour in contours:
        area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(contour, contour[1:] + contour[:1]))
        oriented.append(contour if area > 0 else contour[::-1])
    points, primitives = tesselate(oriented, union, False)
    indices = [index for primitive in primitives for index in primitive]
    return np.array(points, dtype = float).reshape(-1, 2)[indices]


def union_boundary(contours):
    """Return the loops around the union of all contours, where clockwise
    contours are holes. Material is at the left side of the resulting loops"""
    points, loops = tesselate(contours, True, True)
    return [[points[index] for index in loop] for loop in loops]


def tesselate(contours, union, boundary_only):
    """Run the GLU tesselator. Returns the points and lists of their indices"""
    from pyglet.gl import glu

    def raw(name, result, *arguments):
        """GLU function without pyglet's error check. That one uses the state
        of the GUI thread and may even drop the result, but we usually run in
        another thread. The tesselator doesn't need any GL context."""
        address = cast(getattr(glu, name), c_void_p).value
        return CFUNCTYPE(result, *arguments)(address)

    new_tess = raw("gluNewTess", c_void_p)
    delete_tess = raw("gluDeleteTess", None, c_void_p)
    set_callback = raw("gluTessCallback", None, c_void_p, c_uint, c_void_p)
    set_property = raw("gluTessProperty", None, c_void_p, c_uint, c_double)
    set_normal = raw("gluTessNormal", None, c_void_p, c_double, c_double, c_double)
    begin_polygon = raw("gluTessBeginPolygon", None, c_void_p, c_void_p)
    begin_contour = raw("gluTessBeginContour", None, c_void_p)
    add_vertex = raw("gluTessVertex", None, c_void_p, POINTER(c_double), c_void_p)
    end_contour = raw("gluTessEndContour", None, c_void_p)
    end_polygon = raw("gluTessEndPolygon", None, c_void_p)

    points = []
    keep = []  # Coordinates have to stay alive until the end
    primitives = []
    errors = []

    def on_vertex(data):
        primitives[-1].append((data or 0) - 1)

    def on_combine(coords, _data, _weight, out):
        points.append((coords[0], coords[1]))
        out[0] = len(points)

    callbacks = [
        (glu.GLU_TESS_BEGIN, CFUNCTYPE(None, c_uint)(lambda mode: primitives.append([]))),
        (glu.GLU_TESS_VERTEX, CFUNCTYPE(None, c_void_p)(on_vertex)),
        (glu.GLU_TESS_END, CFUNCTYPE(None)(lambda: None)),
        (glu.GLU_TESS_ERROR, CFUNCTYPE(None, c_uint)(errors.append)),
        (glu.GLU_TESS_COMBINE, CFUNCTYPE(None, POINTER(c_double), POINTER(c_void_p),
                                         POINTER(c_float), POINTER(c_void_p))(on_combine))]
    if not boundary_only:
        # Having this callback makes GLU create independent triangles only
        callbacks.append((glu.GLU_TESS_EDGE_FLAG, CFUNCTYPE(None, c_ubyte)(lambda flag: None)))
    tess = new_tess()
    if not tess:
        raise MemoryError("Could not create a GLU tesselator")
    try:
        for which, function in callbacks:
            set_callback(tess, which, cast(function, c_void_p))
        set_property(tess, glu.GLU_TESS_WINDING_RULE,
                     glu.GLU_TESS_WINDING_NONZERO if union else glu.GLU_TESS_WINDING_ODD)
        set_property(tess, glu.GLU_TESS_BOUNDARY_ONLY, boundary_only)
        set_normal(tess, 0, 0, 1)
        begin_polygon(tess, None)
        for contour in contours:
            begin_contour(tess)
            for x, y in contour:
                points.append((x, y))
                coords = (c_double * 3)(x, y, 0)
                keep.append(coords)
                add_vertex(tess, coords, c_void_p(len(points)))
            end_contour(tess)
        end_polygon(tess)
    finally:
        delete_tess(tess)
    if errors:
        raise ValueError("Could not triangulate the board (GLU error %d)" % errors[0])
    return points, primitives


def build_geometry(outlines, copper, matrix):
    """Create the triangles, matrix = [a, b, c, d, x, y] places the board"""
    a, b, c, d, x, y = matrix

    def place(points, z):
        points = np.asarray(points, dtype = float).reshape(-1, 2)
        # KiCad's Y axis points down
        px, py = points[:, 0], -points[:, 1]
        return np.column_stack((a * px + b * py + x, c * px + d * py + y, np.full(len(px), z)))

    flat = triangulate(outlines, union = False)
    sheet = [place(flat, 0), place(flat, -THICKNESS)]
    for outline in outlines:
        top, bottom = place(outline, 0), place(outline, -THICKNESS)
        next_top, next_bottom = np.roll(top, -1, 0), np.roll(bottom, -1, 0)
        sheet.append(np.stack((top, bottom, next_top, next_top, bottom, next_bottom), 1).reshape(-1, 3))
    return BoardGeometry(np.concatenate(sheet).astype(np.float32),
                         place(triangulate(copper, union = True), COPPER_HEIGHT).astype(np.float32))


def read_for_gcode(lines, folder):
    """Read the board a drilling job (lines of text) was made from. Returns
    outlines, copper and matrix, or None if there isn't any board"""
    line = next((line for line in lines[:10] if line.startswith(BOARD_PREFIX)), None)
    if line is None:
        return None
    info = json.loads(line[len(BOARD_PREFIX):])
    filename = os.path.join(folder, os.path.basename(info["file"]))
    if not os.path.exists(filename):
        return None
    with open(filename, encoding = "utf-8") as f:
        outlines, copper = read_board(f.read(), info["layer"])
    return outlines, copper, info["matrix"]


def load_for_gcode(lines, folder):
    """Triangles of the board a drilling job was made from, None if there isn't any"""
    board = read_for_gcode([line.raw for line in lines[:10]], folder)
    return build_geometry(*board) if board else None


def contours_for_gcode(lines, folder):
    """Outlines and copper of the board in G-Code coordinates, as lists of
    n x 2 arrays. None if there isn't any board"""
    board = read_for_gcode(lines, folder)
    if not board:
        return None
    outlines, copper, (a, b, c, d, x, y) = board
    # KiCad's Y axis points down
    turned = np.array([[a, c], [-b, -d]])
    return tuple([np.asarray(contour, dtype = float) @ turned + (x, y) for contour in contours]
                 for contours in (outlines, copper))
