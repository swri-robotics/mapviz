#!/usr/bin/env python3
# Copyright (c) 2027, Southwest Research Institute® (SwRI®)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#     * Redistributions of source code must retain the above copyright
#       notice, this list of conditions and the following disclaimer.
#     * Redistributions in binary form must reproduce the above copyright
#       notice, this list of conditions and the following disclaimer in the
#       documentation and/or other materials provided with the distribution.
#     * Neither the name of the Southwest Research Institute® (SwRI®) nor the
#       names of its contributors may be used to endorse or promote products
#       derived from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
# DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
# (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
# ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
# (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
# SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
"""
Check that mapviz draws a map, by comparing what is on the screen.

Runs the real mapviz, on its own and in rqt, and multires_view_node on a virtual
display, drawn in software, and looks at the colors on that display rather than
at what the programs say they drew.  A map can be right in its widget's own
framebuffer and still be wrong on the screen.

Needs python3-pil, Xvfb (for X11) or weston (for Wayland), and a sourced
workspace with mapviz, mapviz_plugins, multires_image and tile_map.  Scenes
with displays that weren't built are skipped.  It doesn't use the network or the
desktop it is run from:

    tools/render_test.py                       # check every scene, on X11
    tools/render_test.py --platform wayland    # the same, on Wayland
    tools/render_test.py --output shots tiles  # check one, and keep its files

The output directory gets a screenshot and the log of each scene.
"""

import argparse
import contextlib
import functools
import glob
import http.server
import io
import json
import math
import os
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time

from ament_index_python.packages import get_package_share_directory
from PIL import Image, ImageChops, ImageGrab

SCREEN = (1280, 960)
WINDOW = (1000, 760)
ORIGIN = (29.45, -98.61)  # roughly; see ORIGIN_TILE
TIMEOUT_S = 60

# The same in 16-bit color, which Qt uses on Wayland for windows without a title
# bar.
BACKGROUND = (33, 65, 99)
RED = (220, 20, 20)
GREEN = (20, 200, 20)
BLUE = (20, 20, 220)
YELLOW = (230, 230, 20)
WHITE = (255, 255, 255)
GRAY = (128, 128, 128)
CYAN = (0, 255, 255)
ORANGE = (255, 128, 0)
SKY = (100, 149, 237)
GROUND = (160, 82, 45)
# For tiles that mapviz may load ahead of time but must not be showing, and for
# contour lines.
MAGENTA = (255, 0, 255)

# Four pictures that meet in the middle of the view, by column and row.  All
# the colors differ, so a flipped or misplaced map, or one with red and blue
# swapped, can't pass.
QUADRANTS = {(-1, -1): RED, (0, -1): GREEN, (-1, 0): BLUE, (0, 0): YELLOW}

ZOOM = 16
EARTH_CIRCUMFERENCE = 40075016.686


def latlon_to_tile(latitude, longitude):
    """Return the corner between map tiles that is nearest."""
    latitude = math.radians(latitude)
    x = (longitude + 180) / 360 * 2**ZOOM
    y = (1 - math.asinh(math.tan(latitude)) / math.pi) / 2 * 2**ZOOM
    return round(x), round(y)


def tile_to_latlon(x, y):
    """Return the north west corner of a map tile."""
    latitude = math.atan(math.sinh(math.pi * (1 - 2 * y / 2**ZOOM)))
    return math.degrees(latitude), x / 2**ZOOM * 360 - 180


# The map's origin is a corner that four tiles share.
ORIGIN_TILE = latlon_to_tile(*ORIGIN)
ORIGIN = tile_to_latlon(*ORIGIN_TILE)

# Show tiles at a little more than their own size, as zooming in does.
TILE_WIDTH = 300
TILE_SCALE = (
    EARTH_CIRCUMFERENCE * math.cos(math.radians(ORIGIN[0])) / 2**ZOOM / TILE_WIDTH)

# The ground is flat west of the origin and rises to the east.
FLAT_HEIGHT = 50
SLOPE = 0.5
# How mapviz shades a slope of 1 in 2 when it is exaggerated twice.
SHADED = 1 - math.sqrt(0.5)


def meters_to_latlon(east, north):
    """Return the position this far from the origin."""
    degrees = 360 / EARTH_CIRCUMFERENCE
    return (ORIGIN[0] + north * degrees,
            ORIGIN[1] + east * degrees / math.cos(math.radians(ORIGIN[0])))


def picture(color, size=256):
    """Return a picture of one color, with a white square in its top left."""
    image = Image.new('RGB', (size, size), color)
    image.paste(WHITE, (size // 8, size // 8, size * 3 // 8, size * 3 // 8))
    return image


def quadrant_picture(size):
    """Return one picture with the four in QUADRANTS."""
    image = Image.new('RGB', (size, size))
    half = size // 2
    for (column, row), color in QUADRANTS.items():
        image.paste(picture(color, half), ((column + 1) * half, (row + 1) * half))
    return image


def quadrant_checks(size):
    """Return the checks for QUADRANTS drawn `size` pixels wide and high."""
    checks = []
    for (column, row), color in QUADRANTS.items():
        for u, v, expected in (
                (0.25, 0.25, WHITE), (0.75, 0.25, color), (0.25, 0.75, color),
                (0.75, 0.75, color)):
            checks.append(Spot((column + u) * size, (row + v) * size, expected))
    return checks


# Places on the map that displays draw lines between, in meters.
ODOMETRY = [(-400, 100), (-400, 200), (-300, 200)]
NAVSAT = [(50, 100), (50, 200), (130, 200)]
PATH = [(200, 200), (200, 100), (300, 100)]
ROUTE = [(-200, -100), (-100, -100), (-100, -150), (-100, -200)]
DRAWN = [(50, -100), (130, -100), (130, -200)]

# A frame that is a quarter turn to the left of the map's, and has its origin
# here.  What is drawn from a message or a point in it has to be transformed.
TURNED = (40, -30)


def in_turned(x, y):
    """Return a place on the map in the coordinates of TURNED."""
    return y - TURNED[1], TURNED[0] - x


def moved(checks, x, y, quarter_turns=0):
    """Return checks for a picture turned to the left and moved right and down."""
    for _ in range(quarter_turns):
        checks = [Spot(check.y, -check.x, check.color) for check in checks]
    return [Spot(check.x + x, check.y + y, check.color) for check in checks]


def blend(color, alpha):
    """Return a partly transparent color as it looks on the background."""
    return tuple(round(a * alpha + b * (1 - alpha)) for a, b in zip(color, BACKGROUND))


def hexadecimal(color):
    """Return a color the way mapviz's config has it."""
    return f'"#{bytes(color).hex()}"'


def close(pixel, color, tolerance):
    """Return whether two colors are nearly the same."""
    return all(abs(a - b) <= tolerance for a, b in zip(pixel, color))


class Spot:
    """A place on the map, right and down from its middle, that has one color."""

    def __init__(self, x, y, color):
        self.x, self.y, self.color = x, y, color

    def problem(self, canvas):
        """Return what is wrong in an image of the canvas, or None."""
        x = round(canvas.width / 2 + self.x)
        y = round(canvas.height / 2 + self.y)
        if not (3 <= x < canvas.width - 3 and 3 <= y < canvas.height - 3):
            return (f'{round(self.x):+}, {round(self.y):+} from the middle is outside the '
                    f'{canvas.width}x{canvas.height} map')
        for dx, dy in ((0, 0), (-3, 0), (3, 0), (0, -3), (0, 3)):
            pixel = canvas.getpixel((x + dx, y + dy))
            if not close(pixel, self.color, 12):
                return (f'{pixel} instead of {self.color} at {round(self.x):+}, '
                        f'{round(self.y):+} from the middle')
        return None


class Strokes:
    """A box on the map, from its middle, in which something thin is drawn."""

    def __init__(self, what, box, color, pixels):
        self.what, self.box, self.color, self.pixels = what, box, color, pixels

    def problem(self, canvas):
        """Return what is wrong in an image of the canvas, or None."""
        left, top, right, bottom = self.box
        middle = canvas.width / 2, canvas.height / 2
        region = canvas.crop((
            round(middle[0] + left), round(middle[1] + top),
            round(middle[0] + right), round(middle[1] + bottom)))
        # Thin lines and text are blended with the background.
        found = sum(
            count for count, pixel in region.getcolors(region.width * region.height)
            if close(pixel, self.color, 80))
        if found < self.pixels:
            return f'{self.what}: {found} pixels drawn, expected at least {self.pixels}'
        return None


class Line(Strokes):
    """A straight line between two places on the map, in meters."""

    def __init__(self, what, start, end, color, width=3):
        margin = width / 2 + 3
        (x1, y1), (x2, y2) = start, end
        box = (min(x1, x2) - margin, -max(y1, y2) - margin,
               max(x1, x2) + margin, -min(y1, y2) + margin)
        # Less than all of it, because its edges are blended.
        super().__init__(
            what, box, color, round(math.hypot(x2 - x1, y2 - y1) * width * 0.6))


class InCorner:
    """A check whose place is from the middle of a box in a corner of the map."""

    def __init__(self, corner, size, check):
        self.corner, self.size, self.check = corner, size, check

    def problem(self, canvas):
        """Return what is wrong in an image of the canvas, or None."""
        (column, row), (width, height) = self.corner, self.size
        left = canvas.width - width if column > 0 else 0
        top = canvas.height - height if row > 0 else 0
        found = self.check.problem(canvas.crop((left, top, left + width, top + height)))
        corner = f'{"bottom" if row > 0 else "top"} {"right" if column > 0 else "left"}'
        return found and f'in the {corner} corner, {found}'


class MapServer:
    """Serves map tiles, buildings and trees on this computer."""

    def __init__(self):
        class Handler(http.server.BaseHTTPRequestHandler):
            """Answers a request for a tile, or for what is on the map."""

            def do_GET(self):  # noqa: N802
                if self.path.startswith('/overpass?'):
                    body, kind = overpass_json(), 'application/json'
                else:
                    try:
                        zoom, x, y = (int(n) for n in self.path.strip('/').split('/'))
                    except ValueError:
                        self.send_error(404)
                        return
                    body, kind = tile_png(zoom, x, y), 'image/png'
                self.send_response(200)
                self.send_header('Content-Type', kind)
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                with contextlib.suppress(ConnectionError):
                    self.wfile.write(body)

            def log_message(self, *args):
                pass

        self.server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        address = f'http://127.0.0.1:{self.server.server_port}'
        self.tile_url = address + '/{level}/{x}/{y}'
        self.overpass_url = address + '/overpass'
        threading.Thread(target=self.server.serve_forever, daemon=True).start()


@functools.lru_cache
def tile_png(zoom, x, y):
    """Return the PNG of a map tile."""
    place = x - ORIGIN_TILE[0], y - ORIGIN_TILE[1]
    if zoom != ZOOM:
        image = picture(MAGENTA)
    else:
        image = picture(QUADRANTS.get(place, GRAY))
    data = io.BytesIO()
    image.save(data, 'PNG')
    return data.getvalue()


# The building, in pixels from the middle of the view.  It stands on the white
# square of the south west tile, and rises from there by BUILDING_RISE.
BUILDING = (-255, 45, -195, 105)
BUILDING_RISE = 50
LEAN = 0.6
# The tree's foot, also in pixels, and how far up the screen its top is.
TREE = (-150, -60)
TREE_RISE = 40


def overpass_json():
    """Return a building and a tree, the way an Overpass server does."""
    left, top, right, bottom = BUILDING
    corners = ((left, top), (right, top), (right, bottom), (left, bottom), (left, top))

    def position(x, y):
        latitude, longitude = meters_to_latlon(x * TILE_SCALE, -y * TILE_SCALE)
        return {'lat': latitude, 'lon': longitude}

    def height(rise):
        return str(rise * TILE_SCALE / LEAN)

    return json.dumps({'elements': [
        {'type': 'way', 'id': 1, 'geometry': [position(*corner) for corner in corners],
         'tags': {'building': 'yes', 'height': height(BUILDING_RISE)}},
        {'type': 'node', 'id': 2, **position(*TREE),
         'tags': {'natural': 'tree', 'height': height(TREE_RISE), 'diameter_crown': '60'}},
    ]}).encode()


def write_elevation_set(directory):
    """Write tile_map's elevation for the ground around the origin."""
    size = 1024
    half_width_m = 2000
    row = []
    for column in range(size):
        east = ((column + 0.5) / size * 2 - 1) * half_width_m
        # The Terrarium encoding.
        value = round((FLAT_HEIGHT + max(0, east * SLOPE) + 32768) * 256)
        row.append(((value >> 16) & 255, (value >> 8) & 255, value & 255))
    image = Image.new('RGB', (size, 1))
    image.putdata(row)
    folder = os.path.join(directory, 'layer0')
    os.makedirs(folder)
    image.resize((size, size), Image.NEAREST).save(os.path.join(folder, 'tile00000x00000.png'))
    north, west = meters_to_latlon(-half_width_m, half_width_m)
    south, east = meters_to_latlon(half_width_m, -half_width_m)
    with open(os.path.join(directory, 'render_test.geo'), 'w') as geo:
        geo.write(f"""\
encoding: terrarium
image_path: "."
image_width: {size}
image_height: {size}
tile_size: {size}
projection: wgs84
tiepoints:
  - point: [0, 0, {west}, {north}]
  - point: [{size}, 0, {east}, {north}]
  - point: [0, {size}, {west}, {south}]
""")


def write_tile_set(directory, half_width_m):
    """Write a multires_image tile set centered on the origin; return its .geo file."""
    size = 1024
    image = quadrant_picture(size)
    for layer in range(3):
        folder = os.path.join(directory, f'layer{layer}')
        os.makedirs(folder)
        width = size >> layer
        scaled = image.resize((width, width), Image.BOX)
        for row in range(width // 256):
            for column in range(width // 256):
                left, top = column * 256, row * 256
                tile = scaled.crop((left, top, left + 256, top + 256))
                tile.save(os.path.join(folder, f'tile{row:05}x{column:05}.png'))

    north, west = meters_to_latlon(-half_width_m, half_width_m)
    south, east = meters_to_latlon(half_width_m, -half_width_m)
    path = os.path.join(directory, 'render_test.geo')
    with open(path, 'w') as geo:
        geo.write(f"""\
image_path: "."
image_width: {size}
image_height: {size}
tile_size: 256
extension: png
datum: wgs84
projection: geographic
tiepoints:
  - point: [0, 0, {west}, {north}]
  - point: [{size}, 0, {east}, {north}]
  - point: [0, {size}, {west}, {south}]
""")
    return path


def write_robot(directory):
    """Write a robot model with a yellow box at the front of a red one; return its file."""
    path = os.path.join(directory, 'robot.urdf')
    with open(path, 'w') as file:
        file.write(f"""\
<robot name="render_test">
  <link name="robot">
    <visual>
      <geometry><box size="120 60 10"/></geometry>
      <material name="red"><color rgba="{' '.join(str(c / 255) for c in RED)} 1"/></material>
    </visual>
    <visual>
      <origin xyz="40 0 10"/>
      <geometry><box size="30 30 10"/></geometry>
      <material name="yellow">
        <color rgba="{' '.join(str(c / 255) for c in YELLOW)} 1"/>
      </material>
    </visual>
  </link>
</robot>
""")
    return path


class Scene:
    """What mapviz is asked to show, and what should then be on the screen."""

    def __init__(self, displays, checks, view_scale=1.0):
        self.displays, self.checks, self.view_scale = displays, checks, view_scale

    def reason_to_skip(self):
        """Return why the scene can't be checked here, or None."""
        return None

    def command(self, config):
        """Return the command that shows the scene."""
        with open(config, 'w') as file:
            file.write(self.config())
        return [
            'ros2', 'run', 'mapviz', 'mapviz', '--ros-args', '-p', f'config:={config}',
            '-p', 'auto_save_backup:=false']

    def problems(self, screen, canvas_box):
        """Return the map's box in the window, and a list of what is wrong there."""
        window = crop_window(screen)
        if window is None:
            return canvas_box, ['there is no window']
        canvas = window.crop(canvas_box)
        found = (check.problem(canvas) for check in self.checks)
        return canvas_box, [problem for problem in found if problem]

    def config(self):
        """Return the mapviz config file."""
        return f"""\
fixed_frame: map
target_frame: <none>
fix_orientation: false
rotate_90: false
enable_antialiasing: true
show_displays: false
show_status_bar: false
show_capture_tools: false
window_width: {WINDOW[0]}
window_height: {WINDOW[1]}
view_scale: {self.view_scale}
offset_x: 0
offset_y: 0
use_latest_transforms: true
background: "#{bytes(BACKGROUND).hex()}"
lean_25d: {LEAN}
displays:{self.displays or ' []'}
"""


class EmptyScene(Scene):
    """Mapviz without displays, which shows where the map is on the screen."""

    def __init__(self):
        super().__init__('', [])

    def problems(self, screen, canvas_box):
        """Return the map's box in the window, and a list of what is wrong there."""
        box, problem = find_canvas(screen)
        return box, [problem] if problem else []


class RqtScene(Scene):
    """A scene in mapviz's rqt plugin."""

    def command(self, config):
        """Return the command that shows the scene."""
        # rqt doesn't pass parameters on, so use the default config file.
        with open(os.path.expanduser('~/.mapviz_config'), 'w') as file:
            file.write(self.config())
        return ['ros2', 'run', 'rqt_gui', 'rqt_gui', '--standalone', 'mapviz/rqt_mapviz']

    def problems(self, screen, canvas_box):
        """Return mapviz's box, unchanged, and a list of what is wrong."""
        # rqt has its own controls around the map.
        window = crop_window(screen)
        box = window and background_mask(window).getbbox()
        if not box:
            return canvas_box, ['the background color is not on the screen']
        return canvas_box, super().problems(screen, box)[1]


class MouseScene(RqtScene):
    """
    A scene in mapviz's rqt plugin that takes the mouse to draw.

    rqt is a Python program, so the mouse can be simulated inside it.  That works
    the same way on X11 and on Wayland, which has no way to do it from outside.
    """

    def __init__(self, displays, checks, actions, needs=None):
        super().__init__(displays, checks)
        self.actions, self.needs = actions, needs

    def reason_to_skip(self):
        """Return why the scene can't be checked here, or None."""
        share = get_package_share_directory('mapviz_plugins')
        if self.needs and not os.path.exists(os.path.join(share, self.needs)):
            return f'mapviz_plugins was built without {self.needs}'
        return None

    def command(self, config):
        """Return the command that shows the scene."""
        super().command(config)
        return [sys.executable, os.path.abspath(__file__), '--mouse', json.dumps(self.actions)]


class CaptureScene(MouseScene):
    """A scene that mapviz takes screenshots and videos of, which have to be right too."""

    # Over and over, because the first ones can be from before the map was loaded.
    ACTIONS = [
        ['push', 'recordbutton'], ['wait', 1], ['push', 'stopbutton'],
        ['push', 'screenshotbutton'], ['repeat']]

    def __init__(self, displays, checks, directory):
        super().__init__(displays, checks, self.ACTIONS)
        self.directory = directory
        os.makedirs(directory)

    def config(self):
        """Return the mapviz config file."""
        return f'capture_directory: {self.directory}\n{super().config()}'

    def problems(self, screen, canvas_box):
        """Return mapviz's box, unchanged, and a list of what is wrong."""
        box, problems = super().problems(screen, canvas_box)
        for what, extension, load in (
                ('screenshot', 'png', Image.open), ('video', 'avi', last_video_frame)):
            files = sorted(
                glob.glob(os.path.join(self.directory, f'*.{extension}')), key=os.path.getmtime)
            # The last one may not be finished.
            if len(files) < 2:
                problems.append(f'there is no {what}')
                continue
            with load(files[-2]) as image:
                found = [check.problem(image.convert('RGB')) for check in self.checks]
            problems += [f'in the {what}, {problem}' for problem in found if problem]
        return box, problems


def last_video_frame(path):
    """Return the last picture in a video from mapviz, which is an AVI file of JPEGs."""
    with open(path, 'rb') as file:
        data = file.read()
    # The index at the end has the name of each frame too, but no JPEG after it.
    start = data.rfind(b'\xff\xd8\xff')
    if start < 0:
        raise RuntimeError(f'{path} has no frames')
    return Image.open(io.BytesIO(data[start:]))


def run_rqt_with_mouse(actions):
    """
    Run mapviz in rqt, and do what `actions` says once the map is there.

    That is a list of `['push', button's name]`, `['wait', seconds]` or of `['press', x, y]`,
    `['move', x, y]` and `['release', x, y]`, right and down from the middle of the map.
    `['repeat']` at the end starts over.
    """
    from python_qt_binding.QtCore import QCoreApplication, QEvent, QPointF, Qt, QTimer
    from python_qt_binding.QtGui import QMouseEvent
    from python_qt_binding.QtWidgets import QPushButton
    from rqt_gui.main import Main

    left, none = Qt.MouseButton.LeftButton, Qt.MouseButton.NoButton
    # The event, the button that changed, and the buttons that are then down.
    events = {
        'press': (QEvent.Type.MouseButtonPress, left, left),
        'move': (QEvent.Type.MouseMove, none, left),
        'release': (QEvent.Type.MouseButtonRelease, left, none),
    }

    class MouseMain(Main):
        """Runs rqt, and a timer that waits for the map."""

        def create_application(self, argv):
            self.app = super().create_application(argv)
            self.size, self.unchanged = None, 0
            self.timer = QTimer()
            self.timer.timeout.connect(self.check_map)
            self.timer.start(100)
            return self.app

        def check_map(self):
            """Use the mouse when the map has had the same size for a second."""
            canvas = next((
                widget for widget in self.app.allWidgets()
                if widget.metaObject().className() == 'mapviz::MapCanvas'
                and widget.isVisible()), None)
            size = canvas and (canvas.width(), canvas.height())
            self.unchanged = self.unchanged + 1 if size and size == self.size else 0
            self.size = size
            if self.unchanged < 10:
                return
            self.timer.stop()
            for kind, *where in actions:
                if kind == 'push':
                    next(
                        widget for widget in self.app.allWidgets()
                        if isinstance(widget, QPushButton) and widget.objectName() == where[0]
                    ).click()
                    continue
                if kind == 'wait':
                    end = time.monotonic() + where[0]
                    while time.monotonic() < end:
                        QCoreApplication.processEvents()
                        time.sleep(0.01)
                    continue
                if kind == 'repeat':
                    self.unchanged = 0
                    self.timer.start()
                    continue
                place = QPointF(size[0] / 2 + where[0], size[1] / 2 + where[1])
                event, button, buttons = events[kind]
                QCoreApplication.sendEvent(canvas, QMouseEvent(
                    event, place, QPointF(canvas.mapToGlobal(place.toPoint())), button, buttons,
                    Qt.KeyboardModifier.NoModifier))

    return MouseMain().main(['rqt_gui'], standalone='mapviz/rqt_mapviz')


class ViewerScene:
    """The tile set in multires_view_node, which fits it in its window."""

    def __init__(self, geo):
        self.geo = geo

    def reason_to_skip(self):
        """Return why the scene can't be checked here, or None."""
        return None

    def command(self, config):
        """Return the command that shows the scene."""
        return [
            'ros2', 'run', 'multires_image', 'multires_view_node', '--ros-args',
            '-p', f'image_path:={self.geo}']

    def problems(self, screen, canvas_box):
        """Return mapviz's box, unchanged, and a list of what is wrong."""
        # The map fills the window.
        canvas = crop_window(screen)
        if canvas is None:
            return canvas_box, ['there is no window']
        if canvas.width < 600 or canvas.height < 400:
            return canvas_box, [f'the window is only {canvas.width}x{canvas.height}']
        size = min(canvas.size) / 2
        found = (check.problem(canvas) for check in quadrant_checks(size))
        return canvas_box, [problem for problem in found if problem]


def marker_scene():
    """Return the scene with the types of markers that `shapes` doesn't have."""
    return Scene("""
  - type: mapviz_plugins/marker
    name: markers
    config:
      visible: true
      topic: /render_test/marker_types
""", [
        # An arrow with a pose, which starts at it and points down.
        Spot(-400, -170, RED), Spot(-400, -260, BACKGROUND),
        # One with two points, to the right, whose head has a barb on each side.
        Spot(-250, -200, GREEN), Spot(-207, -207, GREEN), Spot(-207, -193, GREEN),
        Spot(-285, -215, BACKGROUND), Spot(-285, -185, BACKGROUND),
        # A line strip, and a line list, which has a gap.
        Spot(-130, -200, BLUE), Spot(-90, -160, BLUE), Spot(-90, -200, BACKGROUND),
        Spot(0, -200, YELLOW), Spot(60, -200, YELLOW), Spot(30, -200, BACKGROUND),
        # Points, each with its own color.
        Spot(150, -240, ORANGE), Spot(150, -160, CYAN), Spot(150, -200, BACKGROUND),
        # Half a square.
        Spot(240, -180, WHITE), Spot(280, -220, BACKGROUND),
        # A cylinder is a circle from above.
        Spot(-350, 150, RED), Spot(-320, 150, RED), Spot(-350, 120, RED),
        Spot(-317, 117, BACKGROUND),
        # A sphere that is longer than it is wide, and is turned to point up.
        Spot(-200, 150, GREEN), Spot(-200, 110, GREEN), Spot(-200, 190, GREEN),
        Spot(-165, 150, BACKGROUND), Spot(-235, 150, BACKGROUND),
        # Lists of spheres and of cubes.
        Spot(-50, 110, BLUE), Spot(-50, 190, BLUE), Spot(-50, 150, BACKGROUND),
        Spot(85, 110, YELLOW), Spot(85, 190, YELLOW), Spot(60, 150, BACKGROUND),
        Spot(60, 135, BACKGROUND)])


def track_scene():
    """Return the scene with the displays that draw where something was."""
    # An arrow is drawn for the track, and again for the newest point.
    arrow = 0.75

    def arrow_checks(what, x, y, forward, color):
        """Return the checks for an arrow of 80 meters from x, y."""
        (fx, fy), (sx, sy) = forward, (-forward[1], forward[0])
        tip = (x + 80 * fx, y + 80 * fy)
        color = blend(color, arrow)
        return [Line(f"{what}'s arrow", (x, y), tip, color, 4)] + [
            Line(f"{what}'s arrowhead", tip,
                 (x + 60 * fx + 16 * side * sx, y + 60 * fy + 16 * side * sy), color, 4)
            for side in (-1, 1)]

    (x1, y1), (x2, y2), (x3, y3) = (in_turned(*place) for place in DRAWN)
    return Scene(f"""
  - type: mapviz_plugins/odometry
    name: odometry
    config:
      visible: true
      topic: /render_test/odometry
      color: {hexadecimal(ORANGE)}
      draw_style: lines
      position_tolerance: 1
      buffer_size: 20
      show_covariance: true
      show_timestamps: 1
  - type: mapviz_plugins/pose
    name: pose
    config:
      visible: true
      topic: /render_test/pose
      color: {hexadecimal(YELLOW)}
      draw_style: arrows
      position_tolerance: 1
      static_arrow_sizes: true
      arrow_size: 80
  - type: mapviz_plugins/gps
    name: gps
    config:
      visible: true
      topic: /render_test/gps
      color: {hexadecimal(CYAN)}
      draw_style: arrows
      position_tolerance: 1
      static_arrow_sizes: true
      arrow_size: 80
  - type: mapviz_plugins/navsat
    name: navsat
    config:
      visible: true
      topic: /render_test/navsat
      color: {hexadecimal(GREEN)}
      draw_style: lines
      position_tolerance: 1
      buffer_size: 20
  - type: mapviz_plugins/path
    name: path
    config:
      visible: true
      topic: /render_test/path
      color: {hexadecimal(WHITE)}
  - type: mapviz_plugins/tf_frame
    name: frame
    config:
      visible: true
      frame: arrow
      color: {hexadecimal(MAGENTA)}
      draw_style: arrows
      position_tolerance: 1
      static_arrow_sizes: true
      arrow_size: 80
  - type: mapviz_plugins/route
    name: route
    config:
      visible: true
      topic: /render_test/route
      color: {hexadecimal(CYAN)}
      postopic: /render_test/route_position
      poscolor: {hexadecimal(RED)}
      icon_size: 30
      draw_style: lines
  - type: mapviz_plugins/draw_marker
    name: drawing
    config:
      visible: true
      frame: turned
      topic: /render_test/drawing
      type: 2
      color: {hexadecimal(YELLOW)}
      alpha: 1
      vertices: [[{x1}, {y1}], [{x2}, {y2}], [{x3}, {y3}]]
""", [
        Line('odometry', *ODOMETRY[:2], ORANGE), Line('odometry', *ODOMETRY[1:], ORANGE),
        # It is at the middle one of the three, and less sure of x than of y.
        Strokes('covariance, on the left', (-465, -210, -455, -190), ORANGE, 40),
        Strokes('covariance, at the top', (-410, -235, -390, -225), ORANGE, 40),
        Spot(-455, -227, BACKGROUND),
        Strokes('time', (-395, -118, -360, -98), ORANGE, 30),
        *arrow_checks('pose', -200, 100, (-1, 0), YELLOW),
        *arrow_checks('GPS', -100, 100, (1, 0), CYAN),
        Line('NavSat', *NAVSAT[:2], GREEN), Line('NavSat', *NAVSAT[1:], GREEN),
        Line('path', *PATH[:2], WHITE), Line('path', *PATH[1:], WHITE),
        *(Strokes("path's point", (x - 4, -y - 4, x + 4, -y + 4),
                  tuple(c // 2 for c in WHITE), 16) for x, y in PATH),
        *arrow_checks('frame', -300, -100, (-1, 0), MAGENTA),
        Line('route', ROUTE[0], ROUTE[1], CYAN), Line('route', ROUTE[1], ROUTE[2], CYAN),
        # A triangle that points down, where the route does.
        Spot(-100, 180, RED), Spot(-108, 174, RED), Spot(-92, 174, RED),
        Spot(-113, 190, BACKGROUND), Spot(-87, 190, BACKGROUND),
        *(Spot(x, -y, YELLOW) for x, y in DRAWN),
        *(Line('drawing', *ends, YELLOW, 2)
          for ends in zip(DRAWN, DRAWN[1:] + DRAWN[:1]))])


def surface_scene(directory):
    """Return the scene with the displays that fill a part of the map."""
    image = os.path.join(directory, 'robot.png')
    quadrant_picture(128).save(image)
    return Scene(f"""
  - type: mapviz_plugins/occupancy_grid
    name: grid
    config:
      visible: true
      topic: /render_test/occupancy_grid
      alpha: 1
      scheme: map
  - type: mapviz_plugins/laserscan
    name: scan
    config:
      visible: true
      topic: /render_test/scan
      size: 20
      buffer_size: 1
      color_transformer: Range
      min_color: {hexadecimal(RED)}
      max_color: {hexadecimal(BLUE)}
      value_min: 60
      value_max: 100
      alpha: 1
      use_rainbow: false
  - type: mapviz_plugins/robot_image
    name: robot image
    config:
      visible: true
      frame: robot
      offset_x: 0
      offset_y: 95
      image: {image}
      width: 90
      height: 90
      ratio: custom
  - type: mapviz_plugins/textured_marker
    name: textured marker
    config:
      visible: true
      topic: /render_test/textured_marker
      alpha: 1
  - type: mapviz_plugins/robot_model
    name: robot model
    config:
      visible: true
      source_type: 1
      file_path: {write_robot(directory)}
      alpha: 1
""", [
        # Three cells wide and two high.  Unknown cells are partly transparent.
        Spot(-380, -140, WHITE), Spot(-340, -140, (0, 0, 0)), Spot(-300, -140, GRAY),
        Spot(-380, -180, (0, 0, 0)), Spot(-340, -180, blend((112, 137, 134), 160 / 255)),
        Spot(-300, -180, WHITE),
        Spot(-420, -160, BACKGROUND), Spot(-260, -160, BACKGROUND),
        # Ahead of, to the left of and to the right of TURNED, and nothing behind.
        Spot(40, -30, RED), Spot(-40, 30, (120, 20, 120)), Spot(140, 30, BLUE),
        Spot(40, 110, BACKGROUND), Spot(40, 30, BACKGROUND),
        # The robot faces up, so this is to the left of it.
        *moved(quadrant_checks(45), 205, -150, 1),
        *moved(quadrant_checks(60), 300, 150, 2),
        Spot(300, -120, RED), Spot(300, -190, YELLOW), Spot(300, -165, RED),
        Spot(255, -150, BACKGROUND), Spot(345, -150, BACKGROUND)])


def overlay_scene():
    """Return the scene with the displays that stay in place on the screen."""
    top_left, top_right, bottom_left, bottom_right = (-1, -1), (1, -1), (-1, 1), (1, 1)
    attitude = [
        Spot(-50, -30, SKY), Spot(50, 30, GROUND), Spot(-92, 92, (0, 0, 0)),
        Strokes('level', (-90, -5, -25, 5), WHITE, 60)]
    # What mapviz gives the lowest disparity, the highest, and those between.
    disparity = [
        Spot(-40, -30, (150, 150, 150)), Spot(40, -30, (0, 4, 255)),
        Spot(-40, 30, (2, 255, 0)), Spot(40, 30, (255, 0, 0)), Spot(-90, 0, BACKGROUND)]
    return Scene(f"""
  - type: mapviz_plugins/attitude_indicator
    name: attitude
    config:
      visible: true
      topic: /render_test/imu
      x: 20
      y: 20
      width: 200
      height: 200
  - type: mapviz_plugins/disparity
    name: disparity
    config:
      visible: true
      topic: /render_test/disparity
      anchor: bottom right
      units: pixels
      offset_x: 20
      offset_y: 20
      width: 160
      height: 120
  - type: mapviz_plugins/string
    name: string
    config:
      visible: true
      topic: /render_test/string
      color: {hexadecimal(CYAN)}
      anchor: top right
      units: pixels
      offset_x: 20
      offset_y: 20
  - type: mapviz_plugins/float
    name: float
    config:
      visible: true
      topic: /render_test/float
      color: {hexadecimal(ORANGE)}
      postfix_text: " m/s"
      anchor: bottom left
      units: pixels
      offset_x: 20
      offset_y: 20
""", [
        *(InCorner(top_left, (240, 240), check) for check in attitude),
        *(InCorner(bottom_right, (200, 160), check) for check in disparity),
        InCorner(top_right, (80, 60), Strokes('string', (-20, -12, 20, 10), CYAN, 30)),
        InCorner(bottom_left, (80, 60), Strokes('float', (-20, -10, 20, 12), ORANGE, 30))])


def measuring_scene():
    """Return the scene in which a distance is measured with two clicks."""
    clicks = [(-200, -60), (60, -60)]
    color = blend(MAGENTA, 0.6)
    return MouseScene(f"""
  - type: mapviz_plugins/measuring
    name: measuring
    config:
      visible: true
      main_color: {hexadecimal(MAGENTA)}
      bkgnd_color: {hexadecimal(WHITE)}
      show_bkgnd_color: true
      show_measurements: true
      font_size: 12
      alpha: 1
""", [
        Strokes('line', (-190, -64, -75, -56), color, 70),
        # Its label covers a quarter of the second one.
        *(Strokes('end', (x - 4, y - 4, x + 4, y + 4), color, 30) for x, y in clicks),
        # The length is below the middle of the line, and the total at its end.
        Strokes("length's box", (-68, -58, 12, -44), WHITE, 300),
        Strokes('length', (-68, -58, 12, -44), MAGENTA, 50),
        Strokes("total's box", (64, -58, 144, -44), WHITE, 300),
        Strokes('total', (64, -58, 144, -44), MAGENTA, 50),
        Spot(-130, -40, BACKGROUND), Spot(-130, -80, BACKGROUND)],
        [[kind, *place] for place in clicks for kind in ('press', 'release')])


def move_base_scene():
    """Return the scene in which a pose is being dragged to the lower right."""
    x, y = -60, -40
    along = math.sqrt(0.5)

    def spot(forward, right, color):
        """Return a check for a place on the arrow, or next to it."""
        return Spot(x + (forward - right) * along, y + (forward + right) * along, color)

    # The same as Qt::green.
    green = (0, 255, 0)
    return MouseScene("""
  - type: mapviz_plugins/move_base
    name: move base
    config:
      visible: true
""", [
        spot(10, 0, green), spot(50, 0, green), spot(90, 0, green),
        spot(69, 13, green), spot(69, -13, green),
        spot(30, 20, BACKGROUND), spot(30, -20, BACKGROUND), spot(-10, 0, BACKGROUND)],
        [['push', 'pushButtonInitialPose'], ['press', x, y], ['move', x + 50, y + 50]],
        needs='move_base_plugin.xml')


def make_scenes(directory):
    """Return every scene by name.  `empty` has to be first: it finds the map."""
    scenes = {'empty': EmptyScene()}

    # Lines and filled shapes, and text, which Qt draws instead of OpenGL.
    scenes['shapes'] = Scene("""
  - type: mapviz_plugins/grid
    name: grid
    config:
      visible: true
      color: "#ffffff"
      alpha: 1
      frame: map
      x: -300
      y: -200
      size: 100
      rows: 4
      columns: 6
  - type: mapviz_plugins/marker
    name: markers
    config:
      visible: true
      topic: /render_test/markers
  - type: mapviz_plugins/pointcloud2
    name: points
    config:
      visible: true
      topic: /render_test/points
      size: 20
      buffer_size: 1
      alpha: 1
      color_transformer: Flat Color
      min_color: "#ff8000"
      max_color: "#ff8000"
""", [
        Spot(-150, -150, RED), Spot(150, -150, GREEN),
        Spot(-150, 150, BLUE), Spot(150, 150, YELLOW),
        Spot(-250, -50, ORANGE), Spot(50, 150, ORANGE),
        Spot(-50, -150, BACKGROUND), Spot(50, 50, BACKGROUND), Spot(250, -50, BACKGROUND),
        Strokes('grid', (-250, -210, 250, -190), WHITE, 400),
        Strokes('grid', (-310, -150, -290, 150), WHITE, 240),
        Strokes('text', (-60, -40, 60, 40), CYAN, 30)])

    scenes['camera'] = Scene("""
  - type: mapviz_plugins/image
    name: camera
    config:
      visible: true
      topic: /render_test/image
      anchor: center
      units: pixels
      offset_x: 0
      offset_y: 0
      width: 400
      height: 400
""", quadrant_checks(200) + [Spot(-230, 0, BACKGROUND), Spot(0, 230, BACKGROUND)])

    scenes['markers'] = marker_scene()
    scenes['tracks'] = track_scene()
    scenes['surfaces'] = surface_scene(directory)
    scenes['overlays'] = overlay_scene()
    scenes['measuring'] = measuring_scene()
    scenes['move_base'] = move_base_scene()

    half_width = 260
    geo = write_tile_set(os.path.join(directory, 'tile_set'), half_width)
    around = half_width + 30
    multires_image = f"""
  - type: mapviz_plugins/multires_image
    name: image
    config:
      visible: true
      path: {geo}
      offset_x: 0
      offset_y: 0
"""
    scenes['image'] = Scene(multires_image, quadrant_checks(half_width) + [
        Spot(-around, 0, BACKGROUND), Spot(around, 0, BACKGROUND),
        Spot(0, -around, BACKGROUND), Spot(0, around, BACKGROUND)])

    # At half the size, because rqt's window can be small.
    scenes['rqt'] = RqtScene(multires_image, quadrant_checks(half_width / 2), 2)

    scenes['capture'] = CaptureScene(
        multires_image, scenes['rqt'].checks, os.path.join(directory, 'captures'))
    scenes['capture'].view_scale = 2

    scenes['viewer'] = ViewerScene(geo)

    elevation = os.path.join(directory, 'elevation')
    write_elevation_set(elevation)
    server = MapServer()

    def tile_scene(checks, options=''):
        return Scene(f"""
  - type: mapviz_plugins/tile_map
    name: tiles
    config:
      visible: true
      custom_sources:
        - base_url: {server.tile_url}
          max_zoom: {ZOOM}
          name: render_test
          type: wmts
      source: render_test
      elevation_source: local
      elevation_directory: {elevation}
{options}""", checks, TILE_SCALE)

    flat = quadrant_checks(TILE_WIDTH)
    west = [check for check in flat if check.x < 0]
    east = [check for check in flat if check.x > 0]
    scenes['tiles'] = tile_scene(flat)

    # The slope is shaded.  The roof shows the white square that the building
    # stands on, and is above it on the screen; the south wall is below that.
    left, top, right, bottom = BUILDING
    middle = (left + right) / 2
    roof = (top + bottom) / 2 - BUILDING_RISE
    scenes['2.5d'] = tile_scene([
        *(check for check in west
          if not (left < check.x < right and top - BUILDING_RISE < check.y < bottom)),
        *(Spot(check.x, check.y, tuple(round(c * SHADED) for c in check.color))
          for check in east),
        Spot(middle, roof, WHITE), Spot(middle, bottom - BUILDING_RISE / 2, (163, 160, 155)),
        Strokes('tree', (TREE[0] - 40, TREE[1] - 60, TREE[0] + 40, TREE[1] + 20),
                (40, 74, 31), 100)], f"""\
      render_25d:
        enabled: true
        terrain_shading: true
        shading_strength: 1
        exaggeration: 2
        buildings: true
        building_source: overpass
        trees: true
        tree_source: osm
        imagery_textures: true
        overpass_url: {server.overpass_url}
""")

    # Every fifth line is thicker and has labels, in white outlines.
    interval = 20
    lines = []
    for line in (1, 2):
        x = (line * 5 * interval - FLAT_HEIGHT) / SLOPE / TILE_SCALE
        lines.append(Strokes(f'contour line {line}', (x - 4, -290, x + 4, 290), MAGENTA, 400))
    lines.append(Strokes('contour labels', (x - 20, -290, x + 20, 290), WHITE, 50))
    scenes['topographic'] = tile_scene(west + lines, f"""\
      topographic:
        enabled: true
        contour_interval: {interval}
        contour_labels: true
        contour_color: "#ff00ff"
""")
    return scenes


def background_mask(screen):
    """Return an image that is white where a screenshot has the background color."""
    difference = ImageChops.difference(screen, Image.new('RGB', screen.size, BACKGROUND))
    red, green, blue = (band.point([255] * 3 + [0] * 253) for band in difference.split())
    return ImageChops.darker(ImageChops.darker(red, green), blue)


def crop_window(screen):
    """Return the part of a screenshot with the window, or None without one."""
    # The rest of the screen is black.
    box = screen.getbbox()
    return screen.crop(box) if box else None


def find_canvas(screen):
    """Return the box of the map in the window of `empty`, or what is wrong."""
    window = crop_window(screen)
    if window is None:
        return None, 'there is no window'
    mask = background_mask(window)
    box = mask.getbbox()
    if box is None:
        return None, 'the background color is not on the screen'
    width, height = box[2] - box[0], box[3] - box[1]
    if width < window.width * 0.95 or height < window.height * 0.85:
        return None, f'the map is only {width}x{height} in a {window.width}x{window.height} window'
    filled = mask.crop(box).histogram()[255] / (width * height)
    if filled < 0.999:
        return None, f'only {filled:.1%} of the empty map has the background color'
    if box[1] < 10 or len(window.crop((box[0], 0, box[2], box[1])).getcolors(1 << 20)) < 3:
        return None, 'there is no menu above the map'
    return box, None


@contextlib.contextmanager
def running(command, log, **kwargs):
    """Run a program, and everything it starts, until the end of the block."""
    process = subprocess.Popen(
        command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True, **kwargs)
    try:
        yield process
    finally:
        for stop in (signal.SIGTERM, signal.SIGKILL):
            with contextlib.suppress(ProcessLookupError):
                os.killpg(process.pid, stop)
            with contextlib.suppress(subprocess.TimeoutExpired):
                process.wait(5)


@contextlib.contextmanager
def x11_display(log):
    """Start an X server without a monitor, and return how to take a screenshot."""
    reader, writer = os.pipe()
    # Qt 5 enlarges windows to match any more than 96 dots per inch.  Without
    # -noreset, the server restarts when a screenshot is taken before the
    # window opens, and the window can't be opened while it does.
    command = [
        'Xvfb', '-displayfd', str(writer), '-screen', '0', f'{SCREEN[0]}x{SCREEN[1]}x24',
        '-dpi', '96', '-noreset', '-nolisten', 'tcp']
    with running(command, log, pass_fds=[writer]):
        os.close(writer)
        with os.fdopen(reader) as numbers:
            number = numbers.readline().strip()
        if not number:
            raise RuntimeError('Xvfb did not start')
        os.environ.update({'DISPLAY': f':{number}', 'QT_QPA_PLATFORM': 'xcb'})
        yield lambda: ImageGrab.grab(xdisplay=f':{number}')


@contextlib.contextmanager
def wayland_display(log):
    """Start a Wayland compositor without a monitor, and return how to take a screenshot."""
    runtime = tempfile.mkdtemp(dir=os.environ['HOME'])
    name = 'wayland-render-test'
    # --debug lets weston-screenshooter in.  Weston 9, in Ubuntu 22.04, needs
    # these names for the backend and renderer; version 14 still takes them.
    command = [
        'weston', '--backend=headless-backend.so', '--use-pixman', f'--width={SCREEN[0]}',
        f'--height={SCREEN[1]}', f'--socket={name}', '--idle-time=0', '--debug']
    os.environ.pop('DISPLAY', None)
    os.environ.update({
        'XDG_RUNTIME_DIR': runtime, 'WAYLAND_DISPLAY': name, 'QT_QPA_PLATFORM': 'wayland'})
    version = subprocess.run(['weston', '--version'], capture_output=True, text=True, check=True)
    if int(version.stdout.split()[1].split('.')[0]) >= 13:
        # Gives each window the whole screen.
        command += ['--no-config', '--shell=kiosk-shell.so']
    else:
        # The kiosk shell doesn't allow screenshots yet.
        config = os.path.join(runtime, 'weston.ini')
        with open(config, 'w') as file:
            file.write("""\
[shell]
background-color=0xff000000
panel-position=none
locking=false
animation=none
close-animation=none
startup-animation=none
focus-animation=none
""")
        command.append(f'--config={config}')
        os.environ['QT_WAYLAND_DISABLE_WINDOWDECORATION'] = '1'
    environment = {key: value for key, value in os.environ.items() if key != 'WAYLAND_DISPLAY'}

    def screenshot():
        pattern = os.path.join(runtime, 'wayland-screenshot-*.png')
        for old in glob.glob(pattern):
            os.remove(old)
        subprocess.run(['weston-screenshooter'], cwd=runtime, stdout=log, stderr=log, timeout=10)
        files = glob.glob(pattern)
        if not files:
            raise RuntimeError('weston-screenshooter did not write a file')
        with Image.open(files[0]) as image:
            image.load()
            return image

    with running(command, log, env=environment) as process:
        deadline = time.monotonic() + 20
        while not os.path.exists(os.path.join(runtime, name)):
            if process.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('weston did not start')
            time.sleep(0.1)
        yield screenshot


def set_pose(position, orientation, x, y, degrees):
    """Set a place, and a direction to the left of east."""
    position.x, position.y = float(x), float(y)
    orientation.z = math.sin(math.radians(degrees) / 2)
    orientation.w = math.cos(math.radians(degrees) / 2)


def set_turned_pose(pose, x, y, degrees=0):
    """Set a pose in TURNED to a place on the map and a direction there."""
    set_pose(pose.position, pose.orientation, *in_turned(x, y), degrees - 90)


def make_transforms():
    """Return where the frames that the scenes use are on the map."""
    import geometry_msgs.msg

    transforms = []
    for frame, *place in (
            ('origin', 0, 0, 0), ('turned', *TURNED, 90), ('arrow', -300, -100, 180),
            ('robot', 300, 150, 90)):
        transform = geometry_msgs.msg.TransformStamped()
        transform.header.frame_id = 'map'
        transform.child_frame_id = frame
        set_pose(transform.transform.translation, transform.transform.rotation, *place)
        transforms.append(transform)
    return transforms


def make_marker_types():
    """Return the markers in the `markers` scene."""
    from geometry_msgs.msg import Point
    from std_msgs.msg import ColorRGBA
    from visualization_msgs.msg import Marker, MarkerArray

    markers = MarkerArray()

    def rgba(color):
        red, green, blue = (c / 255 for c in color)
        return ColorRGBA(r=red, g=green, b=blue, a=1.0)

    def add(kind, place, scale, color, points=(), colors=()):
        """Add a marker; its points are to the right of and up from its place."""
        marker = Marker(type=kind, id=len(markers.markers), ns='render_test', color=rgba(color))
        marker.header.frame_id = 'turned'
        set_turned_pose(marker.pose, *place)
        marker.scale.x, marker.scale.y, marker.scale.z = (float(size) for size in scale)
        marker.points = [Point(x=float(x), y=float(y)) for x, y in points]
        marker.colors = [rgba(c) for c in colors]
        markers.markers.append(marker)

    add(Marker.ARROW, (-400, 240, -90), (100, 10, 10), RED)
    add(Marker.ARROW, (-300, 200), (10, 80, 0), GREEN, [(0, 0), (100, 0)])
    add(Marker.LINE_STRIP, (-130, 240), (10, 0, 0), BLUE, [(0, 0), (0, -80), (80, -80)])
    add(Marker.LINE_LIST, (0, 240), (10, 0, 0), YELLOW, [(0, 0), (0, -80), (60, 0), (60, -80)])
    add(Marker.POINTS, (150, 240), (20, 20, 0), WHITE, [(0, 0), (0, -80)], [ORANGE, CYAN])
    add(Marker.TRIANGLE_LIST, (220, 160), (1, 1, 1), WHITE, [(0, 0), (80, 0), (0, 80)])
    add(Marker.CYLINDER, (-350, -150), (80, 80, 1), RED)
    add(Marker.SPHERE, (-200, -150, 90), (100, 40, 1), GREEN)
    add(Marker.SPHERE_LIST, (-50, -110), (40, 40, 40), BLUE, [(0, 0), (0, -80)])
    add(Marker.CUBE_LIST, (60, -110), (60, 20, 1), YELLOW, [(0, 0), (0, -80)])
    return markers


def make_tracks():
    """Return the topics in the `tracks` scene with their messages."""
    import geometry_msgs.msg
    import gps_msgs.msg
    import marti_nav_msgs.msg
    import nav_msgs.msg
    import sensor_msgs.msg

    def there_and_back(places):
        """Return the places in an order that can be repeated along the same lines."""
        return [*places, places[1]]

    odometry = []
    for place in there_and_back(ODOMETRY):
        message = nav_msgs.msg.Odometry()
        message.header.frame_id = 'turned'
        # Shown next to it.
        message.header.stamp.sec = 1234
        set_turned_pose(message.pose.pose, *place)
        # Three standard deviations are drawn: 60 meters in x and 30 in y.
        message.pose.covariance[0] = 10.0**2
        message.pose.covariance[7] = 20.0**2
        odometry.append(message)

    pose = geometry_msgs.msg.PoseStamped()
    pose.header.frame_id = 'turned'
    set_turned_pose(pose.pose, -200, 100, 180)

    latitude, longitude = meters_to_latlon(-100, 100)
    gps = gps_msgs.msg.GPSFix(latitude=latitude, longitude=longitude, track=90.0)

    navsat = []
    for place in there_and_back(NAVSAT):
        latitude, longitude = meters_to_latlon(*place)
        navsat.append(sensor_msgs.msg.NavSatFix(latitude=latitude, longitude=longitude))

    path = nav_msgs.msg.Path()
    path.header.frame_id = 'turned'
    for place in PATH:
        point = geometry_msgs.msg.PoseStamped()
        set_turned_pose(point.pose, *place)
        path.poses.append(point)

    route = marti_nav_msgs.msg.Route()
    route.header.frame_id = 'turned'
    for number, place in enumerate(ROUTE):
        point = marti_nav_msgs.msg.RoutePoint(id=str(number))
        set_turned_pose(point.pose, *place)
        route.route_points.append(point)
    # Where the route is straight: it turns gradually between points.
    position = marti_nav_msgs.msg.RoutePosition(id='2', distance=20.0)

    return {
        'odometry': odometry, 'pose': [pose], 'gps': [gps], 'navsat': navsat, 'path': [path],
        'route': [route], 'route_position': [position]}


def make_surfaces():
    """Return the topics in the `surfaces` scene with their messages."""
    import marti_visualization_msgs.msg
    import nav_msgs.msg
    import sensor_msgs.msg

    grid = nav_msgs.msg.OccupancyGrid()
    grid.header.frame_id = 'turned'
    grid.info.width, grid.info.height, grid.info.resolution = 3, 2, 40.0
    set_turned_pose(grid.info.origin, -400, 120)
    # From the lower left.
    grid.data = [0, 100, 50, 100, -1, 0]

    scan = sensor_msgs.msg.LaserScan(
        angle_increment=math.pi / 2, angle_max=math.pi * 3 / 2, range_max=200.0,
        ranges=[60.0, 80.0, math.inf, 100.0])
    scan.header.frame_id = 'turned'

    size = 128
    red, green, blue = quadrant_picture(size).split()
    marker = marti_visualization_msgs.msg.TexturedMarker(resolution=120 / size, alpha=1.0)
    marker.header.frame_id = 'turned'
    marker.image = sensor_msgs.msg.Image(
        height=size, width=size, encoding='bgr8', step=3 * size,
        data=Image.merge('RGB', (blue, green, red)).tobytes())
    set_turned_pose(marker.pose, 300, -150, 180)

    return {'occupancy_grid': [grid], 'scan': [scan], 'textured_marker': [marker]}


def make_overlays():
    """Return the topics in the `overlays` scene with their messages."""
    import sensor_msgs.msg
    import std_msgs.msg
    import stereo_msgs.msg

    imu = sensor_msgs.msg.Imu()
    roll = math.radians(60)
    imu.orientation.x, imu.orientation.w = math.sin(roll / 2), math.cos(roll / 2)

    width, height = 80, 60
    rows = [[0.0, 85.0], [170.0, 255.0]]
    values = [rows[row * 2 // height][column * 2 // width]
              for row in range(height) for column in range(width)]
    disparity = stereo_msgs.msg.DisparityImage(min_disparity=0.0, max_disparity=255.0)
    disparity.image = sensor_msgs.msg.Image(
        height=height, width=width, encoding='32FC1', step=4 * width,
        data=struct.pack(f'<{len(values)}f', *values))

    return {
        'imu': [imu], 'disparity': [disparity],
        'string': [std_msgs.msg.String(data='Mapviz MMMMMM')],
        'float': [std_msgs.msg.Float32(data=12.5)]}


@contextlib.contextmanager
def ros_publishers(log):
    """Publish where the map is, and the messages that the scenes show."""
    import rclpy
    from rclpy.executors import ExternalShutdownException
    import sensor_msgs.msg
    import tf2_ros
    import visualization_msgs.msg

    rclpy.init()
    node = rclpy.create_node('render_test')
    broadcaster = tf2_ros.StaticTransformBroadcaster(node)
    broadcaster.sendTransform(make_transforms())

    topics = {
        'marker_types': [make_marker_types()], **make_tracks(), **make_surfaces(),
        **make_overlays()}
    publishers = [
        (node.create_publisher(type(messages[0]), f'/render_test/{name}', 10), messages)
        for name, messages in topics.items()]

    marker_type = visualization_msgs.msg.Marker
    markers = visualization_msgs.msg.MarkerArray()

    def add(kind, x, y, color, text=''):
        marker = marker_type()
        marker.header.frame_id = 'map'
        marker.ns = 'render_test'
        marker.id = len(markers.markers)
        marker.type = kind
        marker.pose.position.x = float(x)
        marker.pose.position.y = float(y)
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 60.0
        marker.color.r, marker.color.g, marker.color.b = (c / 255 for c in color)
        marker.color.a = 1.0
        marker.text = text
        markers.markers.append(marker)

    add(marker_type.CUBE, -150, 150, RED)
    add(marker_type.CUBE, 150, 150, GREEN)
    add(marker_type.CUBE, -150, -150, BLUE)
    add(marker_type.CUBE, 150, -150, YELLOW)
    add(marker_type.TEXT_VIEW_FACING, 0, 0, CYAN, 'Mapviz')
    publisher = node.create_publisher(
        visualization_msgs.msg.MarkerArray, '/render_test/markers', 1)

    field_type = sensor_msgs.msg.PointField
    points = [(-250.0, 50.0, 0.0), (50.0, -150.0, 0.0)]
    cloud = sensor_msgs.msg.PointCloud2()
    cloud.header.frame_id = 'map'
    cloud.height, cloud.width = 1, len(points)
    cloud.fields = [
        field_type(name=axis, offset=4 * i, datatype=field_type.FLOAT32, count=1)
        for i, axis in enumerate('xyz')]
    cloud.point_step, cloud.row_step = 12, 12 * len(points)
    cloud.data = b''.join(struct.pack('<fff', *point) for point in points)
    cloud.is_dense = True
    cloud_publisher = node.create_publisher(
        sensor_msgs.msg.PointCloud2, '/render_test/points', 1)

    size = 128
    image = sensor_msgs.msg.Image(
        height=size, width=size, encoding='rgb8', step=3 * size,
        data=quadrant_picture(size).tobytes())
    image.header.frame_id = 'map'
    image_publisher = node.create_publisher(sensor_msgs.msg.Image, '/render_test/image', 1)

    def publish():
        publisher.publish(markers)
        cloud_publisher.publish(cloud)
        image_publisher.publish(image)
        for topic_publisher, messages in publishers:
            for message in messages:
                topic_publisher.publish(message)

    node.create_timer(0.5, publish)

    def spin():
        with contextlib.suppress(ExternalShutdownException):
            rclpy.spin(node)

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    origins = (f'[{{name: render_test, latitude: {ORIGIN[0]}, longitude: {ORIGIN[1]}, '
               'altitude: 0.0, heading: 0.0}]')
    command = [
        'ros2', 'run', 'swri_transform_util', 'initialize_origin.py', '--ros-args',
        '-p', 'local_xy_frame:=map', '-p', 'local_xy_origin:=render_test',
        '-p', f'local_xy_origins:="{origins}"']
    try:
        with running(command, log):
            yield
    finally:
        rclpy.shutdown()
        thread.join()


def check_scene(name, scene, canvas_box, take_screenshot, output):
    """Show a scene; return the map's box in mapviz and a list of problems."""
    command = scene.command(os.path.join(output, f'{name}.mvc'))
    with open(os.path.join(output, f'{name}.log'), 'w') as log, \
            running(command, log) as process:
        deadline = time.monotonic() + TIMEOUT_S
        good_since = None
        while True:
            time.sleep(0.5)
            if process.poll() is not None:
                return canvas_box, [f'exited early, with status {process.returncode}']
            screen = take_screenshot().convert('RGB')
            screen.save(os.path.join(output, f'{name}.png'))
            box, problems = scene.problems(screen, canvas_box)
            now = time.monotonic()
            if problems:
                good_since = None
                if now > deadline:
                    return box, problems
            # It has to stay right, not just look right for a moment while loading.
            elif good_since is None:
                good_since = now
            elif now - good_since >= 2:
                return box, []


def main():
    """Check the scenes that were asked for, and print what is wrong."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('scenes', nargs='*', help='the scenes to check (default: all)')
    parser.add_argument('--platform', choices=('x11', 'wayland'), default='x11')
    parser.add_argument('--output', help='where to keep the screenshots and logs')
    # Runs rqt for a MouseScene.
    parser.add_argument('--mouse', type=json.loads, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.mouse:
        return run_rqt_with_mouse(args.mouse)

    with tempfile.TemporaryDirectory(prefix='mapviz_render_test_') as scratch:
        output = os.path.abspath(args.output or scratch)
        os.makedirs(output, exist_ok=True)
        scenes = make_scenes(scratch)
        unknown = set(args.scenes) - set(scenes)
        if unknown:
            parser.error(f'no such scene: {", ".join(unknown)}; there are {", ".join(scenes)}')
        os.environ.pop('ROS_WORKSPACE', None)
        # Leave the user's mapviz config and cached tiles alone, and don't mix
        # with ROS nodes on other computers.
        os.environ.update({
            'HOME': scratch, 'XDG_RUNTIME_DIR': scratch, 'ROS_LOG_DIR': scratch,
            'LIBGL_ALWAYS_SOFTWARE': '1'})
        if os.environ.get('ROS_DISTRO') == 'humble':
            os.environ['ROS_LOCALHOST_ONLY'] = '1'
        else:
            os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

        failed = False
        box = None
        virtual_display = wayland_display if args.platform == 'wayland' else x11_display
        with open(os.path.join(output, 'other.log'), 'w') as log:
            with ros_publishers(log):
                for name, scene in scenes.items():
                    if args.scenes and name not in args.scenes and name != 'empty':
                        continue
                    reason = scene.reason_to_skip()
                    if reason:
                        print(f'skip {name}: {reason}', flush=True)
                        continue
                    start = time.monotonic()
                    # A new display each time, because weston 13 sometimes
                    # crashes when a window closes.
                    with virtual_display(log) as take_screenshot:
                        box, problems = check_scene(name, scene, box, take_screenshot, output)
                    took = time.monotonic() - start
                    print(f'{"FAIL" if problems else "ok  "} {name} ({took:.0f} s)', flush=True)
                    for problem in problems:
                        print(f'       {problem}', flush=True)
                    failed = failed or bool(problems)
                    if box is None:
                        print('The other scenes need the map that `empty` finds.')
                        break
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
