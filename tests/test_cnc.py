# How to run the tests (requires Python 3.11+):
#   python3 -m unittest discover tests
# Standard libraries:
# 3rd Party/Custom libraries:
"""Test suite for milling jobs: `printrun.gcodealign` and CNC detection"""

import math
import os
import tempfile
import unittest
from unittest import mock

from printrun import gcodealign, gcoder, pcbdrill, pcboutline, pcbview
from printrun.gcodealign import AlignError, Alignment, align_lines

JOB = """(milling job)
G21
G90
G0 Z5
G0 X10 Y0
G1 Z-1 F60
G1 X20
G2 X30 Y10 I0 J10 K0 F180
G3 X30 Y10 I-5 J0
G1 Y20 (up)
G0 Z5
G91
G1 X-3
G90
G0 X1 Y2
M5
M2""".splitlines()


def parse(lines):
    return gcoder.GCode(lines, cutting_as_extrusion = True)


def trace(lines):
    """Sample the XYZ path of the tool"""
    path = []
    x = y = z = 0
    for line in parse(lines).lines:
        if not line.is_move:
            continue
        end = line.current_x, line.current_y, line.current_z
        if line.command in ("G2", "G3"):
            i, j = line.i or 0, line.j or 0
            start_angle = math.atan2(-j, -i)
            sweep = gcoder.arc_sweep(start_angle,
                                     math.atan2(end[1] - y - j, end[0] - x - i),
                                     line.command == "G2")
            for step in range(1, 8):
                angle = start_angle + sweep * step / 8
                path.append((x + i + math.hypot(i, j) * math.cos(angle),
                             y + j + math.hypot(i, j) * math.sin(angle), z))
        path.append(end)
        x, y, z = end
    return path


class TestAlignment(unittest.TestCase):

    def test_rotation_and_offset(self):
        alignment = Alignment([(0, 0), (10, 0)], [(5, 5), (5, 15)])
        self.assertAlmostEqual(alignment.angle, 90)
        self.assertAlmostEqual(alignment.error, 0)
        self.assertAlmostEqual(alignment.apply(complex(10, 2)), complex(3, 15))

    def test_distance_difference(self):
        points = [(0, 0), (100, 0)], [(0, 0), (101, 0)]
        self.assertAlmostEqual(Alignment(*points).error, 0.5)
        self.assertAlmostEqual(Alignment(*points).scale, 1)
        self.assertAlmostEqual(Alignment(*points, scale = True).error, 0)
        self.assertAlmostEqual(Alignment(*points, scale = True).scale, 1.01)

    def test_same_points(self):
        with self.assertRaises(AlignError):
            Alignment([(1, 1), (1, 1)], [(0, 0), (1, 0)])


class TestAlignLines(unittest.TestCase):

    def check_path(self, lines, alignment):
        before = trace(lines)
        after = trace(align_lines(lines, alignment))
        self.assertEqual(len(before), len(after))
        known = False
        for old, new in zip(before, after):
            # Nothing to compare until the first XY move
            known = known or old[:2] != (0, 0)
            if not known:
                continue
            expected = alignment.apply(complex(*old[:2]))
            self.assertAlmostEqual(new[0], expected.real, delta = 0.001)
            self.assertAlmostEqual(new[1], expected.imag, delta = 0.001)
            self.assertAlmostEqual(new[2], old[2], delta = 0.001)

    def test_path(self):
        for scale in (False, True):
            for real in ([(3, 4), (12, -7)], [(0, 0), (-10, 0.1)]):
                with self.subTest(scale = scale, real = real):
                    self.check_path(JOB, Alignment([(0, 0), (10, 10)], real, scale))

    def test_missing_axis_is_added(self):
        turn = Alignment([(0, 0), (10, 0)], [(0, 0), (0, 10)])
        self.assertEqual(align_lines(["G0 X1 Y2", "G1 X3 Z-1 F50"], turn),
                         ["G0 X-2.0000 Y1.0000", "G1 X-2.0000 Y3.0000 Z-1 F50"])

    def test_modal_lines_and_leading_zeros(self):
        same = Alignment([(0, 0), (1, 0)], [(0, 0), (1, 0)])
        self.assertEqual(align_lines(["N10 G00 X1 Y2", "X3", "Z-1"], same),
                         ["G0 X1.0000 Y2.0000", "G0 X3.0000 Y2.0000", "G0 Z-1"])

    def test_inches(self):
        shift = Alignment([(0, 0), (1, 0)], [(25.4, 0), (26.4, 0)])
        self.assertEqual(align_lines(["G20", "G0 X1 Y0"], shift)[1],
                         "G0 X2.000000 Y0.000000")

    def test_other_lines_untouched(self):
        same = Alignment([(0, 0), (1, 0)], [(0, 0), (1, 1)])
        lines = ["; X1 Y1", "(G1 X5)", "", "M117 G1 X5", "G0 Z14.000 F600", "G17 G90",
                 "G92 Z0", "G4 P100", "%", "M3 S100"]
        self.assertEqual(align_lines(lines, same), lines)

    def test_unsafe_files_rejected(self):
        same = Alignment([(0, 0), (1, 0)], [(0, 0), (1, 1)])
        for line in ("G81 X1 Y1 Z-1 R1", "G28", "G28 X0", "G92 X0", "G18", "G90.1", "G0 X1",
                     "X1 Y1", "G1 X#1 Y1", "G90 G0 X1 Y1", "G17 G91", "F100 G1 X1 Y1"):
            with self.subTest(line = line), self.assertRaises(AlignError):
                align_lines([line], same)

    def test_write(self):
        same = Alignment([(0, 0), (1, 0)], [(0, 0), (1, 0)])
        with tempfile.TemporaryDirectory() as folder:
            source = os.path.join(folder, "job.gcode")
            for _attempt in range(2):  # Own files can be overwritten
                name = gcodealign.write_aligned(source, JOB, same)
            with open(name, encoding = "utf-8") as f:
                self.assertEqual(gcodealign.source_filename(f), "job.gcode")
            with open(name, "w", encoding = "utf-8") as f:
                f.write("G0 X1\n")
            with self.assertRaises(AlignError):
                gcodealign.write_aligned(source, JOB, same)

    def test_plunges(self):
        lines = ["G0 Z5", "G0 X1 Y1", "G1 Z-1", "G0 Z5", "G0 X9 Y1", "G1 Z-1", "G0 Z5",
                 "G0 X5 Y1", "G1 Z-1"]
        points = gcodealign.find_plunges(lines)
        self.assertEqual(points, [(1, 1), (9, 1), (5, 1)])
        self.assertEqual(gcodealign.distant_pair(points), ((1, 1), (9, 1)))


class TestCncDetection(unittest.TestCase):

    def test_cuts_and_travels(self):
        gcode = parse(["G00 Z5", "G00 X1 Y1", "G01 Z-1", "G01 X9", "G00 Z5"])
        self.assertTrue(gcode.is_cnc)
        self.assertEqual([bool(line.extruding) for line in gcode.lines],
                         [False, False, True, True, False])
        self.assertEqual((gcode.xmin, gcode.xmax, gcode.zmin, gcode.zmax), (1, 9, -1, -1))

    def test_spindle(self):
        gcode = parse(["G1 X1", "M03 S100", "G1 X2", "M05", "G1 X3"])
        self.assertEqual([bool(line.extruding) for line in gcode.lines],
                         [False, False, True, False, False])

    def test_depth_layers(self):
        gcode = parse(["G0 Z5", "G1 Z-1", "G1 X9", "G1 Z-2", "G1 X0", "G0 Z5"])
        self.assertEqual([layer.z for layer in gcode.all_layers if layer], [-1, -2])

    def test_arc_extents(self):
        gcode = parse(["G0 X10 Y0", "G2 X10 Y0 I-10 J0"])
        for value, expected in zip((gcode.xmin, gcode.xmax, gcode.ymin, gcode.ymax),
                                   (-10, 10, -10, 10)):
            self.assertAlmostEqual(value, expected)

    def test_prints_are_not_cnc(self):
        self.assertFalse(parse(["G1 X1 Y1 E1", "G1 X2 E2"]).is_cnc)
        self.assertFalse(gcoder.GCode(["G1 X1 Y1"]).is_cnc)


DRILL_FILE = """M48
; DRILL file
FMAT,2
METRIC
T1C0.800
T2C1.200
%
G90
G05
T1
X100.0Y-50.0
X110.0Y-50.0
T2
X110.0Y-30.0
X110.0Y-30.0
X100.0Y-20.0G85X102.0Y-20.0
M30""".splitlines()


class TestPcbDrill(unittest.TestCase):

    def holes_of(self, **settings):
        lines = pcbdrill.drill_gcode(pcbdrill.parse_excellon(DRILL_FILE),
                                     pcbdrill.DrillSettings(**settings))
        return set(gcodealign.find_plunges(lines)), lines

    def test_parse(self):
        holes = pcbdrill.parse_excellon(DRILL_FILE)
        self.assertEqual(len(holes), 5)
        self.assertEqual(holes[0], ((100, -50), (100, -50), 0.8))
        self.assertEqual(holes[4], ((100, -20), (102, -20), 1.2))

    def test_top_and_copper_side(self):
        top, _lines = self.holes_of(copper_side = False)
        self.assertEqual(top, {(0, 0), (10, 0), (10, 20), (0, 30), (1, 30), (2, 30)})
        copper, _lines = self.holes_of()
        # Mirrored, the hole at X110 is now the one at the left
        self.assertEqual(copper, {(0, 0), (10, 0), (0, 20), (10, 30), (9, 30), (8, 30)})

    def test_travels_are_above_the_board(self):
        _holes, lines = self.holes_of()
        z = None
        for line in gcoder.GCode(lines).lines:
            if line.is_move and (line.x is not None or line.y is not None):
                self.assertEqual(z, 3)
            z = line.current_z
        self.assertEqual(z, 3)

    def test_inch(self):
        lines = ["M48", "INCH", "T1C0.0315", "%", "T1", "X1.0Y2.0", "Y3.0"]
        holes = pcbdrill.parse_excellon(lines)
        self.assertAlmostEqual(holes[1][0][0], 25.4)
        self.assertAlmostEqual(holes[1][0][1], 76.2)
        self.assertAlmostEqual(holes[0][2], 0.8, places = 2)

    def test_unsupported(self):
        start = ["METRIC", "T1C1.0", "%", "T1"]
        for lines in (start, start + ["X1Y2"], start + ["G00X1.0Y1.0"], ["T1C1.0"],
                      start + ["T2"], start + ["X1.0"]):
            with self.subTest(lines = lines), self.assertRaises(pcbdrill.DrillError):
                pcbdrill.parse_excellon(lines)
        with self.assertRaises(pcbdrill.DrillError):
            self.holes_of(travel_height = 0.2)

    def test_foreign_file_is_kept(self):
        holes = pcbdrill.parse_excellon(DRILL_FILE)
        with tempfile.TemporaryDirectory() as folder:
            board = os.path.join(folder, "board.drl")
            name = pcbdrill.write_drill_file(board, holes, pcbdrill.DrillSettings())
            pcbdrill.write_drill_file(board, holes, pcbdrill.DrillSettings())
            with open(name, "w", encoding = "utf-8") as f:
                f.write("G0 X1\n")
            with self.assertRaises(AlignError):
                pcbdrill.write_drill_file(board, holes, pcbdrill.DrillSettings())


BOARD = """(kicad_pcb (version 20240108)
  (gr_rect (start 100 20) (end 120 50) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
  (gr_circle (center 105 25) (end 106 25) (layer "Edge.Cuts") (width 0.1))
  (footprint "R" (layer "B.Cu") (at 110 30 90)
    (pad "1" thru_hole rect (at 5 0 90) (size 2 1) (drill 0.8) (layers "*.Cu" "*.Mask"))
    (pad "2" smd rect (at -5 0 90) (size 2 1) (layers "F.Cu")))
  (segment (start 110 40) (end 115 40) (width 1) (layer "B.Cu"))
  (segment (start 112 40) (end 117 40) (width 1) (layer "B.Cu"))
  (segment (start 101 45) (end 119 45) (width 1) (layer "F.Cu")))"""


def area(triangles):
    a, b, c = triangles[0::3], triangles[1::3], triangles[2::3]
    return sum(abs((b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1])
                   - (c[:, 0] - a[:, 0]) * (b[:, 1] - a[:, 1]))) / 2


class TestPcbView(unittest.TestCase):

    def test_areas(self):
        outlines, copper = pcbview.read_board(BOARD, "B.Cu")
        self.assertAlmostEqual(area(pcbview.triangulate(outlines, False)), 600 - math.pi, delta = 0.05)
        # The overlapping tracks count once
        self.assertAlmostEqual(area(pcbview.triangulate(copper, True)),
                               2 + 7 + math.pi / 4, delta = 0.05)

    def test_independent_of_pyglet_error_check(self):
        # pyglet's check returns None while the GUI thread is in a glBegin block
        from pyglet.gl import glu
        square = [[(0, 0), (1, 0), (1, 1), (0, 1)]]
        with mock.patch.object(glu.gluNewTess, "errcheck", lambda *args: None, create = True):
            self.assertAlmostEqual(area(pcbview.triangulate(square, True)), 1)

    def test_pad_position(self):
        _outlines, copper = pcbview.read_board(BOARD, "B.Cu")
        xs, ys = zip(*copper[0])
        # Rotated counterclockwise, the pad is above the footprint
        for value, expected in zip((min(xs), max(xs), min(ys), max(ys)), (109.5, 110.5, 24, 26)):
            self.assertAlmostEqual(value, expected)

    def test_board_follows_the_holes(self):
        holes = [((105.0, -25.0), (105.0, -25.0), 1.0), ((110.0, -25.0), (110.0, -25.0), 1.0)]
        alignment = Alignment([(0, 0), (5, 0)], [(7, 3), (7, 8)])
        for copper_side in (True, False):
            lines = pcbdrill.drill_gcode(holes, pcbdrill.DrillSettings(copper_side = copper_side),
                                         "x.kicad_pcb")
            with self.subTest(copper_side = copper_side), tempfile.TemporaryDirectory() as folder:
                with open(os.path.join(folder, "x.kicad_pcb"), "w", encoding = "utf-8") as f:
                    f.write(BOARD)
                for job in (lines, align_lines(lines, alignment)):
                    board = pcbview.load_for_gcode(parse(job).lines, folder)
                    # The pad has to be around one of the holes
                    pad = [v for v in board.copper.tolist()]
                    hole = gcodealign.find_plunges(job)
                    distances = [min(math.dist(v[:2], h) for v in pad) for h in hole]
                    self.assertAlmostEqual(min(distances), math.hypot(1, 0.5), places = 3)
                    # The 2D view has to match the 3D view
                    outlines, copper = pcbview.contours_for_gcode(job, folder)
                    for contours, triangles in ((outlines, board.sheet), (copper, board.copper)):
                        points = [p for contour in contours for p in contour.tolist()]
                        for axis in (0, 1):
                            values = [p[axis] for p in points]
                            self.assertAlmostEqual(min(values), triangles[:, axis].min(), places = 3)
                            self.assertAlmostEqual(max(values), triangles[:, axis].max(), places = 3)
                self.assertIsNone(pcbview.load_for_gcode(parse(lines).lines, folder + "/none"))


SQUARE = [(0, 0), (50, 0), (50, 40), (0, 40)]


class TestOutline(unittest.TestCase):

    def cuts(self, outlines, **settings):
        lines, unreachable = pcboutline.outline_gcode(outlines, pcbdrill.DrillSettings(**settings))
        gcode = parse(lines)
        segments = []
        last = (0, 0, 0)
        for line in gcode.lines:
            position = line.current_x, line.current_y, line.current_z
            if line.extruding:
                segments.append((last, position))
            elif position[:2] != last[:2]:
                self.assertEqual(position[2], 3)  # Travels are above the board
            last = position
        self.assertEqual(last[2], 3)
        return segments, unreachable

    def test_offset(self):
        for loop in (SQUARE, SQUARE[::-1]):
            paths, unreachable = pcboutline.tool_paths([loop], 3)
            self.assertFalse(unreachable)
            (path, cutout), = paths
            self.assertFalse(cutout)
            # Clockwise, straight sides and round corners
            self.assertAlmostEqual(pcboutline.signed_area(path),
                                   -(2000 + 180 * 1.5 + math.pi * 1.5 ** 2), delta = 0.2)
            self.assertAlmostEqual(min(p[0] for p in path), -1.5)
            self.assertAlmostEqual(max(p[1] for p in path), 41.5)

    def test_cutout(self):
        hole = [(10, 10), (20, 10), (20, 20), (10, 20)]
        paths, unreachable = pcboutline.tool_paths([SQUARE, hole], 3)
        self.assertFalse(unreachable)
        self.assertEqual([cutout for _path, cutout in paths], [True, False])
        self.assertAlmostEqual(pcboutline.signed_area(paths[0][0]), 49, delta = 0.05)

    def test_too_narrow(self):
        slit = [(10, 10), (12, 10), (12, 20), (10, 20)]
        self.assertTrue(pcboutline.tool_paths([SQUARE, slit], 3)[1])
        notch = [(0, 0), (20, 0), (20, 20), (22, 20), (22, 0), (50, 0), (50, 40), (0, 40)]
        self.assertTrue(pcboutline.tool_paths([notch], 3)[1])
        for gap, too_narrow in ((1, True), (4, False)):  # Two boards
            neighbour = [(x + 50 + gap, y) for x, y in SQUARE]
            paths, unreachable = pcboutline.tool_paths([SQUARE, neighbour], 3)
            self.assertEqual((len(paths), unreachable), (1, True) if too_narrow else (2, False))

    def test_passes_and_tabs(self):
        segments, _unreachable = self.cuts([SQUARE], depth = 2, mill_step = 0.6)
        self.assertEqual(sorted({round(b[2], 3) for _a, b in segments}), [-2, -1.5, -1, -0.8, -0.5])
        for depth in (-1, -1.5, -2):
            deep = sum(math.dist(a, b) for a, b in segments if a[2] == b[2] == depth)
            self.assertAlmostEqual(deep, 180 + 3 * math.pi - 4 * 5, delta = 0.1)
        tabs = [(a, b) for a, b in segments if a[2] == b[2] == -0.8]
        self.assertAlmostEqual(sum(math.dist(a, b) for a, b in tabs), 3 * 4 * 5, delta = 0.01)
        for a, b in tabs:  # On straight sides
            self.assertTrue(math.isclose(a[0], b[0], abs_tol = 1e-3)
                            or math.isclose(a[1], b[1], abs_tol = 1e-3))
        segments, _unreachable = self.cuts([SQUARE], tabs = 0)
        self.assertEqual({round(b[2], 3) for _a, b in segments}, {-0.5, -1, -1.5, -2})

    def test_open_outline_rejected(self):
        line = '(gr_line (start %s) (end %s) (layer "Edge.Cuts") (width 0.1))'
        for lines in ("", line % ("0 0", "10 0") + line % ("10 0", "10 10")):
            with self.assertRaises(ValueError):
                pcbview.read_board("(kicad_pcb (version 20240108) %s)" % lines, "B.Cu", strict = True)

    def test_aligned_together(self):
        holes = [((105.0, -25.0), (105.0, -25.0), 1.0), ((115.0, -45.0), (115.0, -45.0), 1.0)]
        settings = pcbdrill.DrillSettings()
        alignment = Alignment([(0, 0), (10, 20)], [(3, 4), (-17, 14)])
        with tempfile.TemporaryDirectory() as folder:
            board = os.path.join(folder, "x.kicad_pcb")
            with open(board, "w", encoding = "utf-8") as f:
                f.write(BOARD)
            drill = pcbdrill.write_drill_file(board, holes, settings)
            with open(drill, encoding = "utf-8") as f:
                lines = f.read().splitlines()
            self.assertIsNone(pcbdrill.align_outline(drill, lines, alignment))
            outline, warnings = pcbdrill.write_outline_file(board, holes, settings)
            self.assertEqual(len(warnings), 1)  # The 2 mm hole of the board
            aligned = pcbdrill.align_outline(drill, lines, alignment)
            self.assertTrue(aligned.endswith("x_outline_aligned.gcode"))
            with open(outline, encoding = "utf-8") as before, open(aligned, encoding = "utf-8") as after:
                for old, new in zip(trace(before), trace(after)):
                    if old[:2] != (0, 0):
                        expected = alignment.apply(complex(*old[:2]))
                        self.assertAlmostEqual(abs(complex(*new[:2]) - expected), 0, places = 3)
            # Another drilling job with a different zero point
            pcbdrill.write_outline_file(board, holes[:1], settings)
            with self.assertRaises(AlignError):
                pcbdrill.align_outline(drill, lines, alignment)


if __name__ == '__main__':
    unittest.main()
