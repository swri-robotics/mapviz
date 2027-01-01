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
workspace with mapviz, mapviz_plugins, multires_image and tile_map.  It doesn't
use the network or the desktop it is run from:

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


class Scene:
    """What mapviz is asked to show, and what should then be on the screen."""

    def __init__(self, displays, checks, view_scale=1.0):
        self.displays, self.checks, self.view_scale = displays, checks, view_scale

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


class ViewerScene:
    """The tile set in multires_view_node, which fits it in its window."""

    def __init__(self, geo):
        self.geo = geo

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


@contextlib.contextmanager
def ros_publishers(log):
    """Publish where the map is, and the messages that the scenes show."""
    import geometry_msgs.msg
    import rclpy
    from rclpy.executors import ExternalShutdownException
    import sensor_msgs.msg
    import tf2_ros
    import visualization_msgs.msg

    rclpy.init()
    node = rclpy.create_node('render_test')
    transform = geometry_msgs.msg.TransformStamped()
    transform.header.frame_id = 'map'
    transform.child_frame_id = 'origin'
    transform.transform.rotation.w = 1.0
    broadcaster = tf2_ros.StaticTransformBroadcaster(node)
    broadcaster.sendTransform(transform)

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
    args = parser.parse_args()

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
