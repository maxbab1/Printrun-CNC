# How to run the tests (requires Python 3.11+):
#   python3 -m unittest discover tests
# Standard libraries:
# 3rd Party/Custom libraries:
"""Test suite for milling jobs: `printrun.gcodealign` and CNC detection"""

import math
import os
import tempfile
import unittest

from printrun import gcodealign, gcoder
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


if __name__ == '__main__':
    unittest.main()
