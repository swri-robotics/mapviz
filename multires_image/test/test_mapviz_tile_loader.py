# Copyright (c) 2026, Southwest Research Institute® (SwRI®)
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
"""Tests for nodes/mapviz_tile_loader, without a running mapviz."""

import importlib.machinery
import importlib.util
import math
import os
import sys
import types

import pytest
import rclpy.logging
import yaml

try:
    import pyproj  # noqa: F401
    HAVE_PYPROJ = True
except ImportError:
    # Only UTM bounds need pyproj; the checks before them run without it.
    sys.modules['pyproj'] = types.ModuleType('pyproj')
    HAVE_PYPROJ = False

needs_pyproj = pytest.mark.skipif(not HAVE_PYPROJ, reason='pyproj not installed')

PACKAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
SCRIPT = os.path.join(PACKAGE, 'nodes', 'mapviz_tile_loader')
# The node has no .py extension, so name its loader explicitly.
loader = importlib.machinery.SourceFileLoader('mapviz_tile_loader', SCRIPT)
spec = importlib.util.spec_from_loader('mapviz_tile_loader', loader)
mtl = importlib.util.module_from_spec(spec)
loader.exec_module(mtl)


class FakeNode:
    """Stands in for the node, whose methods only need its logger."""

    def get_logger(self):
        # A real one, since its methods differ between distros: warn() is gone
        # in Lyrical, where calling it ended the node.
        return rclpy.logging.get_logger('test_mapviz_tile_loader')


def parse(tmp_path, geodata):
    geofile = tmp_path / 'tiles.geo'
    geofile.write_text(geodata if isinstance(geodata, str) else yaml.safe_dump(geodata))
    return mtl.MapvizTileLoader.parse_georeference(FakeNode(), str(geofile))


def utm_geo(zone=14, band='R'):
    # Around San Antonio, Texas, in UTM zone 14R.
    return {
        'image_path': 'tiles',
        'projection': 'utm',
        'utm_zone': zone,
        'utm_band': band,
        'tiepoints': [
            {'point': [0, 0, 550000.0, 3260000.0]},
            {'point': [1000, 0, 551000.0, 3260000.0]},
            {'point': [0, 1000, 550000.0, 3259000.0]},
        ],
    }


def test_distance_from_a_point_to_itself_is_zero():
    # At this latitude, rounding puts the cosine at 1.0000000000000002.
    assert mtl.distance(75.42821136463738, -147.4, 75.42821136463738, -147.4) == 0.0


def test_distance_is_the_angle_between_points():
    assert mtl.distance(0.0, 0.0, 1.0, 0.0) == pytest.approx(math.radians(1.0))
    assert mtl.distance(0.0, 0.0, 0.0, 180.0) == pytest.approx(math.pi)


@needs_pyproj
def test_bounds_a_utm_tile_set(tmp_path):
    georef = parse(tmp_path, utm_geo())
    assert georef is not None
    assert 29.45 < georef.min_lat < georef.max_lat < 29.47
    assert -98.49 < georef.min_lon < georef.max_lon < -98.47
    assert georef.area > 0.0


@needs_pyproj
def test_accepts_a_lower_case_utm_band(tmp_path):
    assert parse(tmp_path, utm_geo(band='r')) is not None


@pytest.mark.parametrize('zone', [0, 61, -14])
def test_rejects_an_invalid_utm_zone(tmp_path, zone):
    assert parse(tmp_path, utm_geo(zone=zone)) is None


@pytest.mark.parametrize('band', ['A', 'B', 'I', 'O', 'Y', 'Z', 'RR', ''])
def test_rejects_an_invalid_utm_band(tmp_path, band):
    assert parse(tmp_path, utm_geo(band=band)) is None


@pytest.mark.parametrize('projection', ['wgs84', 'geographic', 'WGS84'])
def test_bounds_a_wgs84_tile_set(tmp_path, projection):
    # In the wgs84 frame, x is longitude and y is latitude.
    georef = parse(tmp_path, {
        'image_path': 'tiles',
        'projection': projection,
        'tiepoints': [
            {'point': [0, 0, -98.62, 29.46]},
            {'point': [1000, 0, -98.60, 29.46]},
            {'point': [0, 1000, -98.62, 29.44]},
        ],
    })
    assert georef is not None
    assert georef.min_lat == pytest.approx(29.44)
    assert georef.max_lat == pytest.approx(29.46)
    assert georef.min_lon == pytest.approx(-98.62)
    assert georef.max_lon == pytest.approx(-98.60)


@pytest.mark.parametrize('projection', ['map', None])
def test_skips_a_projection_without_latitude_and_longitude(tmp_path, projection):
    geodata = utm_geo()
    del geodata['projection']
    if projection is not None:
        geodata['projection'] = projection
    assert parse(tmp_path, geodata) is None


def test_skips_a_file_that_is_not_yaml():
    # The package's test.geo predates the YAML format.
    geofile = os.path.join(PACKAGE, 'test.geo')
    assert mtl.MapvizTileLoader.parse_georeference(FakeNode(), geofile) is None


def test_skips_an_empty_file(tmp_path):
    assert parse(tmp_path, '') is None


# A file with bad values used to end the node (#1237).


def test_skips_a_file_that_is_not_text(tmp_path):
    geofile = tmp_path / 'tiles.geo'
    geofile.write_bytes(b'projection: \xff\xfe')
    assert mtl.MapvizTileLoader.parse_georeference(FakeNode(), str(geofile)) is None


def test_skips_a_file_with_an_impossible_date(tmp_path):
    # YAML reads this as a date, which raises a ValueError.
    assert parse(tmp_path, 'projection: 2024-99-99') is None


@pytest.mark.parametrize('zone', ['14N', None, [14], math.inf])
def test_skips_a_utm_zone_that_is_not_a_number(tmp_path, zone):
    assert parse(tmp_path, utm_geo(zone=zone)) is None


@pytest.mark.parametrize('tiepoints', [
    None,
    14,
    'tiepoints',
    [None, None],
    [{'point': [0, 0, -98.62, 29.46]}],
    [{'point': [0, 0, -98.62, 29.46]}, {'point': [1000, 0, -98.60]}],
    [{'point': [0, 0, -98.62, 29.46]}, {'point': None}],
    [{'point': [0, 0, -98.62, 29.46]}, {}],
    [{'point': [0, 0, -98.62, 29.46]}, {'point': [1000, 0, 'west', 29.46]}],
    [{'point': [0, 0, -98.62, 29.46]}, {'point': [1000, 0, None, 29.46]}],
    [{'point': [0, 0, -98.62, 29.46]}, {'point': [1000, 0, math.nan, 29.46]}],
    # This one loaded, but choosing a tile set then ended the node.
    [{'point': [0, 0, -98.62, 29.46]}, {'point': [1000, 0, -98.60, math.inf]}],
])
def test_skips_bad_tiepoints(tmp_path, tiepoints):
    assert parse(tmp_path, {'projection': 'wgs84', 'tiepoints': tiepoints}) is None


class FakeFuture:

    def add_done_callback(self, callback):
        self.callback = callback

    def result(self):
        return self.response

    def respond(self, success=True):
        self.response = mtl.AddMapvizDisplay.Response(success=success)
        self.callback(self)


class FakeClient:
    srv_name = 'add_mapviz_display'

    def __init__(self):
        self.requests = []
        self.futures = []
        self.removed = []

    def call_async(self, request):
        self.requests.append(request)
        self.futures.append(FakeFuture())
        return self.futures[-1]

    def remove_pending_request(self, future):
        self.removed.append(future)

    def paths(self):
        return [request.properties[0].value for request in self.requests]


class LoaderNode(FakeNode):
    """Runs the node's own timer against a mapviz that only responds when told to."""

    on_timer = mtl.MapvizTileLoader.on_timer
    on_tileset_response = mtl.MapvizTileLoader.on_tileset_response
    select_tileset = mtl.MapvizTileLoader.select_tileset
    update_tileset = mtl.MapvizTileLoader.update_tileset

    def __init__(self):
        self.display_name = 'satellite'
        self.draw_order = 1
        self.use_local_xy = True
        self.georeferences = [
            mtl.GeoReference('west.geo', 29.0, -99.0, 30.0, -98.0, 1.0),
            mtl.GeoReference('east.geo', 29.0, -96.0, 30.0, -95.0, 1.0),
        ]
        self._client = FakeClient()
        self._last_path = None
        self._local_xy = None
        self._request = None
        self._request_deadline = 0.0

    def set_origin(self, lat, lon):
        self._local_xy = mtl.PoseStamped()
        self._local_xy.pose.position.x = lon
        self._local_xy.pose.position.y = lat


def test_follows_a_changed_origin():
    # Only the first origin was used (#1237).
    node = LoaderNode()
    node.on_timer()
    assert node._client.paths() == []

    node.set_origin(29.5, -98.5)
    node.on_timer()
    node._client.futures[-1].respond()
    node.on_timer()
    assert node._client.paths() == ['west.geo']

    node.set_origin(29.5, -95.5)
    node.on_timer()
    node._client.futures[-1].respond()
    node.on_timer()
    assert node._client.paths() == ['west.geo', 'east.geo']


def test_does_nothing_without_tile_sets():
    node = LoaderNode()
    node.georeferences = []
    node.set_origin(29.5, -98.5)
    node.on_timer()
    assert node._client.paths() == []


def test_gives_up_on_a_request_without_a_response(monkeypatch):
    # The node never sent another request (#1237).
    now = 100.0
    monkeypatch.setattr(mtl.time, 'monotonic', lambda: now)
    node = LoaderNode()
    node.set_origin(29.5, -98.5)
    node.on_timer()

    now += mtl.REQUEST_TIMEOUT - 1.0
    node.on_timer()
    assert node._client.paths() == ['west.geo']

    now += 2.0
    node.on_timer()
    assert node._client.removed == node._client.futures[:1]
    assert node._client.paths() == ['west.geo', 'west.geo']

    node._client.futures[-1].respond()
    now += 2.0 * mtl.REQUEST_TIMEOUT
    node.on_timer()
    assert node._client.paths() == ['west.geo', 'west.geo']


def test_a_late_response_does_not_end_the_wait_for_a_newer_request(monkeypatch):
    now = 100.0
    monkeypatch.setattr(mtl.time, 'monotonic', lambda: now)
    node = LoaderNode()
    node.set_origin(29.5, -98.5)
    node.on_timer()
    now += mtl.REQUEST_TIMEOUT + 1.0
    node.on_timer()
    assert len(node._client.futures) == 2

    node._client.futures[0].respond(success=False)
    node.on_timer()
    assert len(node._client.futures) == 2


def test_tries_again_after_a_failure():
    node = LoaderNode()
    node.set_origin(29.5, -98.5)
    node.on_timer()
    node._client.futures[-1].respond(success=False)
    node.on_timer()
    assert node._client.paths() == ['west.geo', 'west.geo']


@pytest.mark.parametrize('fix_type', [
    mtl.GPSFix,
    pytest.param(mtl.GNSSFix, marks=pytest.mark.skipif(
        mtl.GNSSFix is None, reason='gps_msgs has no GNSSFix')),
])
def test_only_keeps_fixes_with_a_position(fix_type):
    node = FakeNode()
    fix = fix_type()
    fix.latitude = 29.45
    fix.longitude = -98.61
    mtl.MapvizTileLoader.gps_callback(node, fix)
    assert node._gps_fix is fix

    no_fix = fix_type()
    no_fix.status.status = no_fix.status.STATUS_NO_FIX
    no_position = fix_type()
    no_position.latitude = math.nan
    no_position.longitude = -98.61
    for unusable in (no_fix, no_position):
        mtl.MapvizTileLoader.gps_callback(node, unusable)
        assert node._gps_fix is fix
