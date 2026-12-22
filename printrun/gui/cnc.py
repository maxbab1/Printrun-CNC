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


"""Controls for milling machines: work position and two point alignment"""

import os
import re

import wx

from printrun import gcodealign, pcbdrill, pcbview
from printrun.utils import install_locale
from .utils import make_button
from .widgets import get_space
install_locale('pronterface')

number_exp = re.compile(r"[-+]?(?:\d+(?:[.,]\d+)?|[.,]\d+)")


def parse_number(text):
    """Read a number written with either decimal point or comma"""
    return float(text.strip().replace(",", "."))


def parse_point(text):
    """Read a position such as "X12.5 Y3" or "12.5 3", None if invalid"""
    numbers = number_exp.findall(text)
    if len(numbers) != 2:
        return None
    return tuple(parse_number(number) for number in numbers)


def format_point(point):
    return "X%.3f Y%.3f" % tuple(point[:2])


class PositionQuery(str):
    """M114 command which can be told apart from those sent after each jog"""
    index = None


class PositionReader:
    """Asks the machine for its position.

    Commands aren't acknowledged one by one while not printing, so the answers
    to M114s of previous jogs may still be on their way when a new request is
    made. Requests and answers are therefore counted."""

    SETTLE_TIME = 300  # ms without any further report
    TIMEOUT = 10000  # ms

    def __init__(self, root):
        self.root = root
        self.sent = 0
        self.received = 0
        self.query = None
        self.callback = None
        self.settle_timer = None
        self.timeout_timer = None

    def request(self, callback):
        """Call callback(position), with None if there's no answer"""
        self.cancel()
        self.callback = callback
        self.query = PositionQuery("M114")
        self.timeout_timer = wx.CallLater(self.TIMEOUT, self._finish, False)
        self.root.p.send_now(self.query)

    def cancel(self):
        self.query = self.callback = None
        for timer in (self.settle_timer, self.timeout_timer):
            if timer:
                timer.Stop()
        self.settle_timer = self.timeout_timer = None

    def on_sent(self, line):
        """Called from the sender thread for each M114"""
        self.sent += 1
        if isinstance(line, PositionQuery):
            line.index = self.sent

    def on_report(self):
        """Called from the reader thread for each position report"""
        # Marlin also reports the position on its own, e.g. after homing
        self.received = min(self.received + 1, self.sent)
        wx.CallAfter(self._check, self.received)

    def _check(self, received):
        if self.query and self.query.index and received >= self.query.index:
            if self.settle_timer:
                self.settle_timer.Stop()
            self.settle_timer = wx.CallLater(self.SETTLE_TIME, self._finish, True)

    def _finish(self, success):
        callback = self.callback
        self.cancel()
        if not success:
            self.received = self.sent
        if callback:
            callback(tuple(self.root.current_pos) if success else None)


class WorkPositionSizer(wx.BoxSizer):
    """Set the coordinates of the current tool position (G92)"""

    def __init__(self, root, parentpanel):
        super().__init__(wx.VERTICAL)
        space = get_space('mini')

        values = wx.BoxSizer(wx.HORIZONTAL)
        for axis in "XYZ":
            field = wx.TextCtrl(parentpanel, value = "0", size = (60, -1))
            field.SetToolTip(_("Coordinate to assign to the current %s position (mm)") % axis)
            button = make_button(parentpanel, _("Set %s") % axis,
                                 lambda event, a = axis, f = field: self.set_from_field(root, a, f),
                                 _("Assign this coordinate to the current %s position. "
                                   "The machine does not move.") % axis,
                                 style = wx.BU_EXACTFIT)
            root.printerControls.append(button)
            values.Add(field, 1, wx.ALIGN_CENTER_VERTICAL | wx.LEFT, space)
            values.Add(button, 0, wx.ALIGN_CENTER_VERTICAL)
        self.Add(values, 0, wx.EXPAND | wx.TOP, space)

        zeros = wx.BoxSizer(wx.HORIZONTAL)
        for label, axes in ((_("Zero XY"), "XY"), (_("Zero Z"), "Z"), (_("Zero all"), "XYZ")):
            button = make_button(parentpanel, label,
                                 lambda event, a = axes: root.set_work_position(dict.fromkeys(a, 0.)),
                                 _("Make the current position the zero point of %s. "
                                   "The machine does not move.") % ", ".join(axes),
                                 style = wx.BU_EXACTFIT)
            root.printerControls.append(button)
            zeros.Add(button, 1)
        zeros.Add(make_button(parentpanel, _("Align..."), root.align_gcode,
                              _("Rotate and move the loaded G-Code to match two points "
                                "measured on the workpiece"),
                              style = wx.BU_EXACTFIT), 1)
        self.Add(zeros, 0, wx.EXPAND | wx.TOP | wx.BOTTOM, space)

    @staticmethod
    def set_from_field(root, axis, field):
        try:
            value = parse_number(field.GetValue())
        except ValueError:
            root.logError(_("Invalid %s coordinate: %s") % (axis, field.GetValue()))
            return
        root.set_work_position({axis: value})


class DrillDialog(wx.Dialog):
    """Asks for the settings of a PCB drilling job"""

    FIELDS = (  # Setting, label, digits, increment, maximum
        ("bit", _("Drill bit (mm):"), 2, 0.1, 10),
        ("depth", _("Depth below the surface (mm):"), 2, 0.1, 20),
        ("travel_height", _("Travel height above the surface (mm):"), 1, 0.5, 100),
        ("drill_feed", _("Drilling speed (mm/min):"), 0, 10, 5000),
        ("travel_feed", _("Travel speed (mm/min):"), 0, 50, 20000),
        ("dwell", _("Wait above each hole (s):"), 1, 0.5, 60),
    )
    OUTLINE_FIELDS = (
        ("mill", _("Mill diameter (mm):"), 2, 0.1, 20),
        ("mill_step", _("Depth of each pass (mm):"), 2, 0.1, 20),
        ("mill_feed", _("Milling speed (mm/min):"), 0, 10, 5000),
        ("mill_plunge", _("Plunge speed (mm/min):"), 0, 5, 5000),
        ("tabs", _("Holding tabs (0 for none):"), 0, 1, 50),
    )

    def __init__(self, root, filename, holes, settings):
        super().__init__(root, title = _("Drill %s") % os.path.basename(filename))
        self.holes = holes
        space = get_space('minor')
        sizer = wx.BoxSizer(wx.VERTICAL)
        help_text = wx.StaticText(self, label = _(
            "All holes are drilled with the same bit. Z0 is the surface of the board, X0 Y0 "
            "the hole at the lower left. The bit stops just above each hole for the waiting "
            "time, so that you can check its position and pause if it is wrong.\n"
            "The spindle has to be switched on by hand."))
        help_text.Wrap(460)
        sizer.Add(help_text, 0, wx.ALL, space)
        self.widgets = {}

        def add_fields(fields):
            grid = wx.FlexGridSizer(2, space, space)
            grid.AddGrowableCol(0, 1)
            for name, label, digits, increment, maximum in fields:
                widget = wx.SpinCtrlDouble(self, min = 0, max = maximum, inc = increment,
                                           initial = getattr(settings, name), size = (150, -1))
                widget.SetDigits(digits)
                grid.Add(wx.StaticText(self, label = label), 0, wx.ALIGN_CENTER_VERTICAL)
                grid.Add(widget)
                self.widgets[name] = widget
            sizer.Add(grid, 0, wx.EXPAND | wx.ALL, space)

        add_fields(self.FIELDS)
        self.widgets["copper_side"] = wx.CheckBox(self, label = _("Bottom copper side faces up (mirrored)"))
        self.widgets["copper_side"].SetValue(settings.copper_side)
        sizer.Add(self.widgets["copper_side"], 0, wx.ALL, space)
        sizer.Add(wx.StaticText(self, label = _("%d holes") % len(holes)), 0, wx.ALL, space)
        outline_box = wx.CheckBox(self, label = _("Also create a file to mill out the board (same depth)"))
        self.widgets["outline"] = outline_box
        sizer.Add(wx.StaticLine(self), 0, wx.EXPAND | wx.LEFT | wx.RIGHT, space)
        sizer.Add(outline_box, 0, wx.ALL, space)
        add_fields(self.OUTLINE_FIELDS)

        def outline_toggled(event = None):
            for field in self.OUTLINE_FIELDS:
                self.widgets[field[0]].Enable(outline_box.GetValue())
        outline_box.SetValue(settings.outline)
        outline_box.Bind(wx.EVT_CHECKBOX, outline_toggled)
        outline_toggled()
        if not filename.lower().endswith(".kicad_pcb"):
            # Drill files don't contain the outline. Keep the stored setting
            outline_box.Disable()
            outline_box.SetToolTip(_("Only possible when opening the .kicad_pcb file"))
        sizer.Add(self.CreateButtonSizer(wx.OK | wx.CANCEL), 0, wx.EXPAND | wx.ALL, space)
        self.SetSizerAndFit(sizer)
        self.Bind(wx.EVT_BUTTON, self.on_ok, id = wx.ID_OK)
        self.CenterOnParent()

    def get_settings(self):
        defaults = vars(pcbdrill.DrillSettings())
        return pcbdrill.DrillSettings(**{name: type(defaults[name])(widget.GetValue())
                                         for name, widget in self.widgets.items()})

    def on_ok(self, event):
        try:
            self.get_settings().check()
        except pcbdrill.DrillError as e:
            wx.MessageBox(str(e), self.GetTitle(), wx.OK | wx.ICON_ERROR, self)
            return
        event.Skip()


class HoleView(wx.Panel):
    """Shows the part of the board around one hole, as seen from above the
    machine"""

    SECTION = 30  # Width and height of the visible part (mm)
    HOLE = 0.8  # Displayed diameter (mm)

    def __init__(self, parent, board, holes):
        """board: result of pcbview.contours_for_gcode, may be None"""
        super().__init__(parent, size = (260, 260), style = wx.FULL_REPAINT_ON_RESIZE)
        self.SetMinSize((260, 260))
        self.SetBackgroundStyle(wx.BG_STYLE_PAINT)
        self.outlines, copper = board or ([], [])
        self.copper = [(contour, contour.min(0), contour.max(0)) for contour in copper]
        self.holes = holes
        self.point = None
        self.Bind(wx.EVT_PAINT, self.on_paint)

    def set_point(self, point):
        if point != self.point:
            self.point = point
            self.Refresh()

    def on_paint(self, event):
        dc = wx.AutoBufferedPaintDC(self)
        dc.SetBackground(wx.Brush(self.GetBackgroundColour()))
        dc.Clear()
        gc = wx.GraphicsContext.Create(dc)
        width, height = self.GetClientSize()
        size = min(width, height)
        if not gc or size < 10:
            return
        # The section is a square in the middle of the panel
        gc.Translate((width - size) / 2, (height - size) / 2)
        gc.Clip(0, 0, size, size)
        gc.SetPen(wx.TRANSPARENT_PEN)
        gc.SetBrush(wx.Brush(wx.Colour(40, 40, 40)))
        gc.DrawRectangle(0, 0, size, size)
        if self.point is None:
            return
        scale = size / self.SECTION
        cx, cy = self.point
        reach = self.SECTION / 2

        def place(x, y):
            return size / 2 + (x - cx) * scale, size / 2 - (y - cy) * scale

        def add_contour(path, contour):
            points = [place(x, y) for x, y in contour.tolist()]
            path.MoveToPoint(*points[0])
            for position in points[1:]:
                path.AddLineToPoint(*position)
            path.CloseSubpath()

        def draw_circle(center, radius):
            x, y = place(*center)
            gc.DrawEllipse(x - radius, y - radius, 2 * radius, 2 * radius)

        if self.outlines:
            path = gc.CreatePath()
            for outline in self.outlines:
                add_contour(path, outline)
            gc.SetBrush(wx.Brush(wx.Colour(30, 95, 55)))
            gc.SetPen(wx.Pen(wx.Colour(225, 225, 225), 2))
            gc.DrawPath(path, wx.ODDEVEN_RULE)
        gc.SetPen(wx.TRANSPARENT_PEN)
        gc.SetBrush(wx.Brush(wx.Colour(215, 135, 65)))
        for contour, low, high in self.copper:
            if (low[0] < cx + reach and high[0] > cx - reach
                    and low[1] < cy + reach and high[1] > cy - reach):
                path = gc.CreatePath()
                add_contour(path, contour)
                gc.FillPath(path, wx.WINDING_RULE)

        radius = max(2, self.HOLE / 2 * scale)
        gc.SetBrush(wx.Brush(wx.Colour(20, 20, 20) if self.copper else wx.Colour(190, 190, 190)))
        for hole in self.holes:
            if max(abs(hole[0] - cx), abs(hole[1] - cy)) < reach + self.HOLE:
                draw_circle(hole, radius)

        # Ring around the selected hole, marks at the edges to find it quickly.
        # A full crosshair would cover other holes in the same row
        ring = radius + 1.2 * scale
        middle = size / 2
        mark = 2.5 * scale
        gc.SetBrush(wx.TRANSPARENT_BRUSH)
        for color, thickness in ((wx.Colour(0, 0, 0), 5), (wx.Colour(0, 230, 255), 2)):
            gc.SetPen(wx.Pen(color, thickness))
            draw_circle(self.point, ring)
            for start, end in ((0, mark), (size - mark, size)):
                gc.StrokeLine(start, middle, end, middle)
                gc.StrokeLine(middle, start, middle, end)


class AlignDialog(wx.Dialog):
    """Creates a copy of the G-Code which matches the position of the workpiece"""

    # Differences of the point distance above this value are suspicious (mm)
    WARN_ERROR = 0.5

    def __init__(self, root, lines, filename):
        super().__init__(root, title = _("Align %s") % os.path.basename(filename),
                         style = wx.DEFAULT_DIALOG_STYLE | wx.RESIZE_BORDER)
        self.root = root
        self.lines = lines
        self.filename = filename
        space = get_space('minor')

        plunges = gcodealign.find_plunges(lines)
        pair = gcodealign.distant_pair(plunges)

        sizer = wx.BoxSizer(wx.VERTICAL)
        help_text = wx.StaticText(self, label = _(
            "For both points: choose a hole of the file, jog the tool exactly above the same "
            "hole of the workpiece and click \"Use current position\". The farther apart the "
            "points are, the better.\n"
            "Do not zero or home X and Y between measuring and running the aligned file."))
        help_text.Wrap(560)
        sizer.Add(help_text, 0, wx.ALL, space)

        grid = wx.FlexGridSizer(4, space, space)
        grid.AddGrowableCol(1, 1)
        grid.AddGrowableCol(2, 1)
        for label in ("", _("Position in the file"), _("Measured position"), ""):
            grid.Add(wx.StaticText(self, label = label))
        self.file_fields = []
        self.real_fields = []
        self.measure_buttons = []
        choices = [format_point(point) for point in plunges]
        for index in range(2):
            file_field = wx.ComboBox(self, value = format_point(pair[index]) if pair else "",
                                     choices = choices, size = (190, -1))
            real_field = wx.TextCtrl(self, size = (170, -1))
            button = wx.Button(self, label = _("Use current position"))
            button.Bind(wx.EVT_BUTTON, lambda event, i = index: self.measure(i))
            for field in (file_field, real_field):
                field.Bind(wx.EVT_TEXT, self.update)
            file_field.Bind(wx.EVT_COMBOBOX, self.update)
            grid.Add(wx.StaticText(self, label = _("Point %d:") % (index + 1)),
                     0, wx.ALIGN_CENTER_VERTICAL)
            grid.Add(file_field, 1, wx.EXPAND)
            grid.Add(real_field, 1, wx.EXPAND)
            grid.Add(button)
            self.file_fields.append(file_field)
            self.real_fields.append(real_field)
            self.measure_buttons.append(button)
        sizer.Add(grid, 0, wx.EXPAND | wx.ALL, space)

        try:
            board = pcbview.contours_for_gcode(lines, os.path.dirname(filename))
        except Exception as e:
            # The alignment also works without seeing the board
            board = None
            root.logError(_("Could not display the PCB: %s") % e)
        views = wx.BoxSizer(wx.HORIZONTAL)
        self.hole_views = []
        for index in range(2):
            view = HoleView(self, board, plunges)
            view.SetToolTip(_("%d x %d mm around the hole, seen from above with X to the right "
                              "and Y to the back") % (view.SECTION, view.SECTION))
            column = wx.BoxSizer(wx.VERTICAL)
            column.Add(wx.StaticText(self, label = _("Point %d:") % (index + 1)), 0, wx.BOTTOM, space)
            column.Add(view, 1, wx.EXPAND)
            views.Add(column, 1, wx.EXPAND | wx.LEFT | wx.RIGHT, space)
            self.hole_views.append(view)
        sizer.Add(views, 1, wx.EXPAND | wx.TOP | wx.BOTTOM, space)

        self.scale_box = wx.CheckBox(self, label = _("Also scale to the measured distance"))
        self.scale_box.SetToolTip(_("Compensates a print or etching mask which came out slightly "
                                    "too large or too small. Applies to X and Y equally."))
        self.scale_box.Bind(wx.EVT_CHECKBOX, self.update)
        sizer.Add(self.scale_box, 0, wx.ALL, space)

        self.result = wx.StaticText(self, label = "\n" * 4, style = wx.ST_NO_AUTORESIZE)
        # Keep room for the longest message
        self.result.SetMinSize((-1, self.result.GetBestSize().height))
        sizer.Add(self.result, 0, wx.EXPAND | wx.ALL, space)

        buttons = wx.BoxSizer(wx.HORIZONTAL)
        buttons.AddStretchSpacer()
        self.create_button = wx.Button(self, label = _("Create and load aligned file"))
        self.create_button.Bind(wx.EVT_BUTTON, self.create)
        close_button = wx.Button(self, wx.ID_CLOSE)
        close_button.Bind(wx.EVT_BUTTON, lambda event: self.Close())
        self.SetEscapeId(wx.ID_CLOSE)
        buttons.Add(self.create_button, 0, wx.RIGHT, space)
        buttons.Add(close_button)
        sizer.Add(buttons, 0, wx.EXPAND | wx.ALL, space)

        self.SetSizerAndFit(sizer)
        self.Bind(wx.EVT_CLOSE, self.on_close)
        self.update()
        self.CenterOnParent()

    def on_close(self, event):
        self.root.position_reader.cancel()
        self.root.align_dialog = None
        self.Destroy()

    def measure(self, index):
        if not self.root.can_move_origin():
            return
        for button in self.measure_buttons:
            button.Disable()
        self.real_fields[index].SetValue("")
        # Motors which are switched off when idle would lose the position
        self.root.p.send_now("M84 S0")

        def done(position):
            for button in self.measure_buttons:
                button.Enable()
            if position is None:
                self.root.logError(_("The machine did not report its position, please try again."))
            else:
                self.real_fields[index].SetValue(format_point(position))
        self.root.position_reader.request(done)

    def origin_changed(self):
        """The machine coordinates changed, measured points are void"""
        if any(field.GetValue() for field in self.real_fields):
            for field in self.real_fields:
                field.SetValue("")
            self.root.log(_("The coordinate system changed, please measure the alignment points again."))

    def get_alignment(self):
        points = [parse_point(field.GetValue()) for field in self.file_fields + self.real_fields]
        if None in points:
            return None
        return gcodealign.Alignment(points[:2], points[2:], self.scale_box.GetValue())

    def update(self, event = None):
        """Show the selected holes and what the current points result in"""
        for view, field in zip(self.hole_views, self.file_fields):
            view.set_point(parse_point(field.GetValue()))
        alignment = None
        try:
            alignment = self.get_alignment()
            message = _("Enter both points as X and Y coordinates.")
        except gcodealign.AlignError as e:
            message = str(e)
        if alignment:
            difference = alignment.real_distance - alignment.file_distance
            message = _("Rotation: %.3f°\n"
                        "Distance in the file: %.3f mm\n"
                        "Distance measured: %.3f mm (%+.3f mm, %+.2f %%)\n"
                        "Remaining error at each point: %.3f mm") % (
                            alignment.angle, alignment.file_distance, alignment.real_distance,
                            difference, 100 * difference / alignment.file_distance, alignment.error)
            if abs(difference) > self.WARN_ERROR:
                message += "\n" + _("The distances do not match. Are these really the same holes?")
        self.result.SetLabel(message)
        self.create_button.Enable(alignment is not None)
        if event:
            event.Skip()

    def create(self, event):
        alignment = self.get_alignment()
        if not alignment or not self.root.can_load_aligned():
            return
        if abs(alignment.real_distance - alignment.file_distance) > self.WARN_ERROR:
            if wx.MessageBox(_("The measured distance differs from the file by more than %.1f mm. "
                               "Create the file anyway?") % self.WARN_ERROR,
                             _("Align"), wx.YES_NO | wx.NO_DEFAULT | wx.ICON_WARNING, self) != wx.YES:
                return
        try:
            name = gcodealign.write_aligned(self.filename, self.lines, alignment)
        except (gcodealign.AlignError, OSError) as e:
            wx.MessageBox(str(e), _("Align"), wx.OK | wx.ICON_ERROR, self)
            return
        self.root.log(_("Aligned G-Code saved to %s (rotated by %.3f°)") % (name, alignment.angle))
        try:
            outline = pcbdrill.align_outline(self.filename, self.lines, alignment)
            if outline:
                self.root.log(_("The outline was aligned as well: %s\nAfter drilling, change the tool, "
                                "zero Z only and load this file.") % outline)
        except (gcodealign.AlignError, OSError) as e:
            self.root.logError(str(e))
        self.Close()
        self.root.loadfile(None, name)
