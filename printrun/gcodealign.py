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

"""Rotate and move a G-Code file so that it matches a workpiece whose position
was measured on the machine at two reference points.

XY points are handled as complex numbers, which makes the transformation
a simple `factor * point + offset`.
"""

import cmath
import json
import math
import os
import re

from . import gcoder
from .utils import install_locale
install_locale('pronterface')

# First line of the files we write: allows to find the original file again and
# to know that the file can safely be overwritten
HEADER = "; Aligned by Pronterface from: "

# Comment which tells where the KiCad board of a drilling job is located
BOARD_PREFIX = "; PCB: "

comment_exp = re.compile(r"\([^()]*\)|;.*")
word_exp = re.compile(r"([A-Za-z])\s*([-+]?(?:\d+\.?\d*|\.\d+))\s*")

# Commands which don't depend on the XY coordinates
HARMLESS = {"4", "17", "21", "40", "49", "54", "80", "90", "91.1", "94"}


class AlignError(ValueError):
    """The file or the points can't be handled"""


class Alignment:
    """Transformation which puts two file points onto two measured points"""

    def __init__(self, file_points, measured_points, scale = False):
        file1, file2 = (complex(*p) for p in file_points)
        real1, real2 = (complex(*p) for p in measured_points)
        self.file_distance = abs(file2 - file1)
        self.real_distance = abs(real2 - real1)
        if self.file_distance < 0.01 or self.real_distance < 0.01:
            raise AlignError(_("The two reference points must be different"))
        self.factor = (real2 - real1) / (file2 - file1)
        if not scale:
            self.factor /= abs(self.factor)
        # Match the middle of both points, so that a difference in the distance
        # is split evenly between them
        self.offset = (real1 + real2) / 2 - self.factor * (file1 + file2) / 2
        self.error = abs(self.apply(file1) - real1)

    def apply(self, point):
        return self.factor * point + self.offset

    @property
    def angle(self):
        """Rotation in degrees, counterclockwise"""
        return math.degrees(cmath.phase(self.factor))

    @property
    def scale(self):
        return abs(self.factor)


def _format(letter, value, digits):
    text = f"{value:.{digits}f}"
    if float(text) == 0:
        text = text.lstrip("-")
    return letter + text


def _align_board(line, alignment):
    info = json.loads(line[len(BOARD_PREFIX):])
    a, b, c, d, x, y = info["matrix"]
    first, second = alignment.factor * complex(a, c), alignment.factor * complex(b, d)
    offset = alignment.apply(complex(x, y))
    info["matrix"] = [first.real, second.real, first.imag, second.imag, offset.real, offset.imag]
    return BOARD_PREFIX + json.dumps(info)


def align_lines(lines, alignment):
    """Return the transformed copy of the given G-Code lines.

    Lines without XY coordinates are kept as they are. AlignError is raised if
    the file contains anything that can't be transformed reliably."""
    result = []
    x = y = None  # Last position in the file, None as long as it is unknown
    motion = None
    relative = False
    unit = 1.0
    for number, raw in enumerate(lines, 1):
        raw = raw.rstrip("\r\n")

        def fail(message):
            raise AlignError(_("Line %d (%s): %s") % (number, raw.strip(), message))

        if raw.startswith(BOARD_PREFIX):
            result.append(_align_board(raw, alignment))
            continue
        code = comment_exp.sub("", raw).strip()
        words = [(w[0].upper(), w[1]) for w in word_exp.findall(code)]
        if words and words[0][0] == "N":
            del words[0]
        # Only G commands and lines which continue the previous motion matter
        if not words or words[0][0] not in "GXYZIJR":
            if any(letter == "G" for letter, _value in words) and words[0][0] == "F":
                fail(_("G command after the feedrate"))
            result.append(raw)
            continue
        if word_exp.sub("", code):
            fail(_("can't be parsed"))

        commands = [f"{float(value):g}" for letter, value in words if letter == "G"]
        if len(commands) > 1:
            # Marlin only looks at the first command of a line
            if set(commands) - HARMLESS or relative or unit != 1:
                fail(_("several G commands in one line are not supported"))
            result.append(raw)
            continue
        if commands:
            command = commands[0]
            if words[0][0] != "G":
                fail(_("can't be parsed"))
            if command in ("0", "1", "2", "3"):
                motion = command
        elif motion is None:
            fail(_("coordinates without a G command"))
        else:
            command = motion
        args = {letter: float(value) for letter, value in words if letter != "G"}

        if command not in ("0", "1", "2", "3"):
            if command == "90":
                relative = False
            elif command == "91":
                relative = True
            elif command == "20":
                unit = 25.4
            elif command == "21":
                unit = 1.0
            elif command in ("28", "92"):
                if not args or "X" in args or "Y" in args:
                    fail(_("changes the XY coordinate system"))
            elif command not in HARMLESS:
                fail(_("G%s is not supported") % command)
            result.append(raw)
            continue

        digits = 4 if unit == 1 else 6
        new = {}
        if "X" in args or "Y" in args:
            if relative:
                dx, dy = args.get("X", 0) * unit, args.get("Y", 0) * unit
                target = alignment.factor * complex(dx, dy)
                x = None if x is None else x + dx
                y = None if y is None else y + dy
            else:
                x = args["X"] * unit if "X" in args else x
                y = args["Y"] * unit if "Y" in args else y
                if x is None or y is None:
                    fail(_("the first XY move must contain both X and Y"))
                target = alignment.apply(complex(x, y))
            new["X"], new["Y"] = target.real / unit, target.imag / unit
        if command in ("2", "3"):
            if "I" in args or "J" in args:
                center = alignment.factor * complex(args.get("I", 0), args.get("J", 0))
                new["I"], new["J"] = center.real, center.imag
            if "R" in args:
                new["R"] = args["R"] * alignment.scale
        if not new and commands:
            result.append(raw)
            continue

        out = ["G" + command]
        out += [_format(letter, new[letter], digits) for letter in "XY" if letter in new]
        out += [letter + value for letter, value in words if letter == "Z"]
        out += [_format(letter, new[letter], digits) for letter in "IJR" if letter in new]
        out += [letter + value for letter, value in words if letter not in "GXYZIJR"]
        out += comment_exp.findall(raw)
        result.append(" ".join(out))
    return result


def find_plunges(lines):
    """List the XY positions where the tool goes straight down into the
    material, i.e. the holes of a drilling job, in file order"""
    gcode = gcoder.GCode(list(lines), cutting_as_extrusion = True)
    points = {}
    previous = (0, 0, 0)
    for line in gcode.lines:
        if not line.is_move:
            continue
        position = (line.current_x, line.current_y, line.current_z)
        if line.extruding and position[:2] == previous[:2] and position[2] < previous[2]:
            points[(round(position[0], 4), round(position[1], 4))] = True
        previous = position
    return list(points)


def distant_pair(points):
    """Choose two points far away from each other, which is what gives the best
    accuracy for the rotation"""
    if len(points) < 2:
        return None
    center = (sum(p[0] for p in points) / len(points), sum(p[1] for p in points) / len(points))
    first = max(points, key = lambda p: math.dist(p, center))
    second = max(points, key = lambda p: math.dist(p, first))
    return tuple(sorted((first, second)))


def source_filename(lines):
    """Return the original file name if the lines were written by us"""
    first = next(iter(lines), "").strip()
    return first[len(HEADER):] if first.startswith(HEADER) else None


def write_generated(name, header, source, lines):
    """Write a generated file, but never replace one which isn't ours"""
    if os.path.exists(name):
        with open(name, encoding = "utf-8", errors = "replace") as existing:
            if not existing.readline().startswith(header):
                raise AlignError(_("%s already exists and was not created by this tool") % name)
    with open(name, "w", encoding = "utf-8") as output:
        output.write("\n".join([header + os.path.basename(source)] + lines) + "\n")


def write_aligned(filename, lines, alignment):
    """Write the aligned copy next to the original file, return its name"""
    aligned = align_lines(lines, alignment)
    base, extension = os.path.splitext(filename)
    name = base + "_aligned" + (extension or ".gcode")
    write_generated(name, HEADER, filename, aligned)
    return name
