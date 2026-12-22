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

"""Create drilling and milling G-Code from KiCad boards or Excellon drill files.

All holes are drilled with one single bit, bigger ones have to be opened up by
hand. Can also be used from the command line:

    python -m printrun.pcbdrill board.kicad_pcb
"""

import argparse
import glob
import json
import math
import os
import re
import shutil
import subprocess
import tempfile
from collections import Counter
from dataclasses import dataclass

from . import pcboutline, pcbview
from .gcodealign import BOARD_PREFIX, AlignError, write_aligned, write_generated
from .utils import install_locale
install_locale('pronterface')

HEADER = "; Drill job created by Pronterface from: "
DRILL_SUFFIX = "_drill.gcode"
OUTLINE_SUFFIX = "_outline.gcode"
EXTENSIONS = (".drl", ".kicad_pcb")
# Height above the surface where the bit stops before drilling (mm)
APPROACH = 0.5

tool_exp = re.compile(r"T(\d+)(?:[FSBHZ][-+.\d]+)*C([.\d]+)")
hit_exp = re.compile(r"(?:X([-+.\d]+))?(?:Y([-+.\d]+))?(?:G85(?:X([-+.\d]+))?(?:Y([-+.\d]+))?)?")
ignored_exp = re.compile(r"M48|M95|M30|M71|M72|%|FMAT,2|G90|G05|T0*|(?:METRIC|INCH)(?:,.*)?|ICI,OFF")


class DrillError(ValueError):
    """The board can't be converted"""


@dataclass
class DrillSettings:
    bit: float = 0.8  # Diameter
    depth: float = 2.0  # Below the surface
    travel_height: float = 3.0  # Above the surface
    drill_feed: float = 60.0  # mm/min
    travel_feed: float = 600.0  # mm/min
    dwell: float = 1.0  # Seconds to wait above each hole
    copper_side: bool = True  # Mirrored, as seen from the bottom copper layer
    outline: bool = True  # Also create a job which mills out the board
    mill: float = 3.0  # Diameter
    mill_step: float = 0.5  # Depth of each pass
    mill_feed: float = 120.0  # mm/min
    mill_plunge: float = 45.0  # mm/min
    tabs: int = 4  # Connections to the frame which hold the board

    def check(self):
        if min(self.bit, self.depth, self.drill_feed, self.travel_feed) <= 0 or self.dwell < 0:
            raise DrillError(_("Drill size, depth and speeds must be positive"))
        if self.outline and (min(self.mill, self.mill_step, self.mill_feed, self.mill_plunge) <= 0
                             or self.tabs < 0):
            raise DrillError(_("Mill size, depth per pass and speeds must be positive"))
        if self.travel_height <= APPROACH:
            raise DrillError(_("The travel height must be above %.1f mm") % APPROACH)


def parse_excellon(lines):
    """Return a list of ((x1, y1), (x2, y2), diameter) in mm. Both points are
    the same for round holes and the ends of the center line for slots"""
    tools = {}
    holes = []
    unit = None
    diameter = None
    x = y = None
    for number, raw in enumerate(lines, 1):
        line = raw.split(";")[0].strip().upper()

        def fail(message):
            raise DrillError(_("Line %d (%s): %s") % (number, raw.strip(), message))

        def coordinate(text, last):
            if text is None:
                return last
            if "." not in text:
                fail(_("only decimal coordinates are supported"))
            return float(text) * unit

        if not line:
            continue
        if line.startswith(("METRIC", "M71")):
            unit = 1.0
        elif line.startswith(("INCH", "M72")):
            unit = 25.4
        if ignored_exp.fullmatch(line):
            continue
        if unit is None:
            fail(_("the unit is missing"))
        tool = tool_exp.fullmatch(line)
        if tool:
            tools[int(tool[1])] = float(tool[2]) * unit
        elif re.fullmatch(r"T\d+", line):
            if int(line[1:]) not in tools:
                fail(_("unknown tool"))
            diameter = tools[int(line[1:])]
        else:
            hit = hit_exp.fullmatch(line)
            if not hit:
                fail(_("not supported"))
            x, y = coordinate(hit[1], x), coordinate(hit[2], y)
            if x is None or y is None or diameter is None:
                fail(_("incomplete hole"))
            start = x, y
            x, y = coordinate(hit[3], x), coordinate(hit[4], y)
            holes.append((start, (x, y), diameter))
    if not holes:
        raise DrillError(_("There are no holes in this file"))
    return holes


def read_holes(filename):
    """Read the holes of an Excellon file or, using KiCad, of a board"""
    if not filename.lower().endswith(".kicad_pcb"):
        with open(filename, encoding = "utf-8", errors = "replace") as f:
            return parse_excellon(f)
    kicad = shutil.which("kicad-cli")
    if not kicad:
        raise DrillError(_("kicad-cli was not found. Please export a drill file from KiCad and open that."))
    with tempfile.TemporaryDirectory() as folder:
        try:
            result = subprocess.run([kicad, "pcb", "export", "drill", "--excellon-units", "mm",
                                     "--excellon-oval-format", "alternate",
                                     "-o", folder + os.sep, os.path.abspath(filename)],
                                    capture_output = True, text = True, timeout = 60)
        except subprocess.TimeoutExpired:
            raise DrillError(_("KiCad did not answer in time"))
        files = glob.glob(os.path.join(folder, "*.drl"))
        if result.returncode or not files:
            raise DrillError(_("KiCad could not export the holes: %s")
                             % (result.stderr or result.stdout).strip())
        holes = []
        for name in files:
            holes += read_holes(name)
        return holes


def drill_points(holes, bit):
    """Positions to drill, slots become a row of holes which don't overlap"""
    points = {}
    for start, end, diameter in holes:
        length = math.dist(start, end)
        steps = max(1, int(length / (bit * 1.05))) if length > 0.001 else 0
        for step in range(steps + 1):
            t = step / steps if steps else 0
            points[(round(start[0] + (end[0] - start[0]) * t, 4),
                    round(start[1] + (end[1] - start[1]) * t, 4))] = True
    return list(points)


def sort_points(points, start):
    """Find a short path through all points: nearest neighbour, then 2-opt"""
    remaining = set(points)
    remaining.discard(start)
    path = [start]
    while remaining:
        # The point itself makes the choice reproducible
        nearest = min(remaining, key = lambda p: (math.dist(p, path[-1]), p))
        remaining.remove(nearest)
        path.append(nearest)
    improved = len(path) <= 400  # Would take too long for huge boards
    passes = 0
    while improved and passes < 20:
        improved = False
        passes += 1
        for i in range(1, len(path) - 1):
            for j in range(i + 1, len(path)):
                before = math.dist(path[i - 1], path[i])
                after = math.dist(path[i - 1], path[j])
                if j + 1 < len(path):
                    before += math.dist(path[j], path[j + 1])
                    after += math.dist(path[i], path[j + 1])
                if after < before - 1e-6:
                    path[i:j + 1] = path[i:j + 1][::-1]
                    improved = True
    return path


def machine_matrix(holes, settings):
    """Transformation [a, b, c, d, x, y] from the drill file to the machine.
    The hole next to the lower left corner becomes X0 Y0"""
    sign = -1 if settings.copper_side else 1
    points = [(sign * x, y) for x, y in drill_points(holes, settings.bit)]
    corner = min(p[0] for p in points), min(p[1] for p in points)
    origin = min(points, key = lambda p: (math.dist(p, corner), p))
    return [sign, 0, 0, 1, -origin[0], -origin[1]]


def job_start(comment, settings, matrix, board):
    """First lines of all jobs. The name of the KiCad board is only needed to
    display it"""
    lines = []
    if board:
        info = {"file": os.path.basename(board),
                "layer": "B.Cu" if settings.copper_side else "F.Cu",
                "matrix": matrix}
        lines.append(BOARD_PREFIX + json.dumps(info))
    return lines + [
        "; %s, %s" % (comment, "seen from the bottom copper side" if settings.copper_side
                      else "seen from the top"),
        "; Z0 is the board surface, X0 Y0 the hole at the lower left",
        # Without a timeout for the motors, the position could get lost while
        # changing the tool between two jobs
        "M84 S0",
        "G21", "G90"]


def drill_gcode(holes, settings, board = None):
    """Create the G-Code which drills all holes"""
    settings.check()
    matrix = machine_matrix(holes, settings)
    points = [(round(matrix[0] * x + matrix[4], 4) + 0.0, round(y + matrix[5], 4) + 0.0)
              for x, y in drill_points(holes, settings.bit)]
    up = "G0 Z%.3f F%g" % (settings.travel_height, settings.travel_feed)
    lines = job_start("%d holes with a %g mm bit" % (len(points), settings.bit),
                      settings, matrix, board) + [up]
    for x, y in sort_points(points, (0.0, 0.0)):
        lines += ["G0 X%.4f Y%.4f F%g" % (x, y, settings.travel_feed),
                  "G0 Z%.3f F%g" % (APPROACH, settings.travel_feed)]
        if settings.dwell:
            lines.append("G4 P%d" % round(settings.dwell * 1000))
        lines += ["G1 Z%.3f F%g" % (-settings.depth, settings.drill_feed), up]
    return lines


def write_outline_file(filename, holes, settings):
    """Write the G-Code which mills out the board. It uses the same coordinates
    as the drilling job. Returns the file name and a list of warnings"""
    settings.check()
    matrix = machine_matrix(holes, settings)
    with open(filename, encoding = "utf-8") as f:
        text = f.read()
    try:
        outlines, _copper = pcbview.read_board(text, "B.Cu", strict = True)
        # KiCad's Y axis points down
        outlines = [[(matrix[0] * x + matrix[4], matrix[5] - y) for x, y in loop] for loop in outlines]
        lines, unreachable = pcboutline.outline_gcode(outlines, settings)
    except ValueError as e:
        raise DrillError(str(e))
    comment = "Board outline with a %g mm mill" % settings.mill
    name = os.path.splitext(filename)[0] + OUTLINE_SUFFIX
    write_generated(name, HEADER, filename, job_start(comment, settings, matrix, filename) + lines)
    warnings = []
    if unreachable:
        warnings.append(_("Warning: the outline has cutouts, notches or gaps between boards which "
                          "are too narrow for the %g mm mill, they are not milled completely") % settings.mill)
    return name, warnings


def align_outline(filename, lines, alignment):
    """Align the outline job which belongs to a drilling job, return the new
    file name or None if there isn't any"""
    if not filename.endswith(DRILL_SUFFIX):
        return None
    outline = filename[:-len(DRILL_SUFFIX)] + OUTLINE_SUFFIX
    if not os.path.exists(outline):
        return None
    with open(outline, encoding = "utf-8") as f:
        outline_lines = f.read().splitlines()

    def board_position(job):
        return next((line for line in job[:10] if line.startswith(BOARD_PREFIX)), None)
    if board_position(lines) is None or board_position(lines) != board_position(outline_lines):
        raise AlignError(_("%s does not belong to this drilling job and was not aligned. "
                           "Please open the board again to create both.") % outline)
    return write_aligned(outline, outline_lines, alignment)


def describe(holes, bit):
    """Lines of text telling which holes don't get their final size"""
    sizes = Counter(round(diameter, 3) for _start, _end, diameter in holes)
    bigger = ["%dx %g mm" % (n, d) for d, n in sorted(sizes.items()) if d > bit + 0.05]
    smaller = ["%dx %g mm" % (n, d) for d, n in sorted(sizes.items()) if d < bit - 0.05]
    slots = sum(start != end for start, end, _diameter in holes)
    text = []
    if bigger:
        text.append(_("To be opened up by hand: %s") % ", ".join(bigger))
    if smaller:
        text.append(_("Warning, these holes will be larger than designed: %s") % ", ".join(smaller))
    if slots:
        text.append(_("%d slots are drilled as rows of holes") % slots)
    return text


def write_drill_file(filename, holes, settings):
    """Write the G-Code next to the board, return its name"""
    name = os.path.splitext(filename)[0] + DRILL_SUFFIX
    write_generated(name, HEADER, filename, drill_gcode(
        holes, settings, filename if filename.lower().endswith(".kicad_pcb") else None))
    return name


def main():
    defaults = DrillSettings()
    parser = argparse.ArgumentParser(description = "Create drilling G-Code from a KiCad board or drill file")
    parser.add_argument("filename", help = ".kicad_pcb or .drl file")
    for name in ("bit", "depth", "travel_height", "drill_feed", "travel_feed", "dwell", "mill", "mill_step",
                 "mill_feed", "mill_plunge"):
        parser.add_argument("--" + name.replace("_", "-"), type = float,
                            default = getattr(defaults, name), help = "default: %(default)s")
    parser.add_argument("--top", dest = "copper_side", action = "store_false",
                        help = "drill from the top instead of the bottom copper side")
    parser.add_argument("--tabs", type = int, default = defaults.tabs,
                        help = "number of holding tabs of the outline, default: %(default)s")
    parser.add_argument("--no-outline", dest = "outline", action = "store_false",
                        help = "don't create the job which mills out the board")
    args = vars(parser.parse_args())
    filename = args.pop("filename")
    settings = DrillSettings(**args)
    try:
        holes = read_holes(filename)
        print(write_drill_file(filename, holes, settings))
        text = describe(holes, settings.bit)
        if settings.outline and filename.lower().endswith(".kicad_pcb"):
            name, warnings = write_outline_file(filename, holes, settings)
            print(name)
            text += warnings
    except (DrillError, AlignError, OSError) as e:
        parser.exit(1, "%s\n" % e)
    for line in text:
        print(line)


if __name__ == "__main__":
    main()
