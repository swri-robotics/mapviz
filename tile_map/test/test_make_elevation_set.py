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
"""Tests for scripts/make_elevation_set.py, without network access."""

import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

SCRIPT = Path(__file__).resolve().parent.parent / 'scripts' / 'make_elevation_set.py'
spec = importlib.util.spec_from_file_location('make_elevation_set', SCRIPT)
mes = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mes)

if mes.gdal is not None:
    from osgeo import osr
    mes.gdal.UseExceptions()

needs_gdal = pytest.mark.skipif(mes.gdal is None, reason='GDAL Python bindings not installed')


def names_in(folder):
    """Return the sorted names of what is in `folder`."""
    return sorted(path.name for path in folder.iterdir())


def test_encoding_round_trips_to_a_256th_of_a_meter():
    heights = np.array([[0.0, -12.5, 8848.86], [233.719, -32768.0, np.nan]])
    decoded = mes.decode(mes.encode(heights))
    assert np.isnan(decoded[1, 2])
    finite = np.isfinite(heights)
    assert np.allclose(decoded[finite], heights[finite], atol=1.0 / 512.0)


def test_encoding_matches_the_terrarium_formula():
    rgba = mes.encode(np.array([[100.0]]))
    r, g, b, a = (int(v) for v in rgba[0, 0])
    assert r * 256 + g + b / 256.0 - 32768.0 == 100.0
    assert a == 255


def test_decode_without_alpha_has_no_gaps():
    rgb = mes.encode(np.array([[5.0, np.nan]]))[..., :3]
    decoded = mes.decode(rgb)
    assert decoded[0, 0] == 5.0
    assert np.isfinite(decoded[0, 1])


def test_tiles_cover_the_bounds():
    x0, x1, y0, y1 = mes.terrarium_tiles((29.44, -98.63, 29.47, -98.59), 15)
    assert (x0, x1) == (mes.tile_column(-98.63, 15), mes.tile_column(-98.59, 15))
    # Rows count down from the north.
    assert y0 == mes.tile_row(29.47, 15) and y1 == mes.tile_row(29.44, 15)
    assert x0 <= x1 and y0 <= y1
    assert mes.tile_column(-180.0, 3) == 0 and mes.tile_column(180.0, 3) == 7


def test_tiles_go_on_past_180_degrees():
    # Column 0 comes after the last one, 1023.
    bounds = (-17.1, 179.8, -16.6, -179.8)
    x0, x1, _, _ = mes.terrarium_tiles(bounds, 10)
    assert (x0, x1) == (1023, 1024)
    fetched = set()

    def fetch(zoom, x, y):
        fetched.add(x)
        return mes.encode(np.full((256, 256), 1.0 if x == 0 else 2.0))[..., :3]

    heights, transform, srs = mes.mosaic_terrarium(bounds, 10, fetch=fetch, workers=2)
    assert fetched == {1023, 0}
    assert heights.shape[1] == 512
    assert (heights[:, :256] == 2.0).all() and (heights[:, 256:] == 1.0).all()
    # The line, between the two columns, is in the middle of the map.
    assert srs == mes.MERCATOR_AROUND_180
    assert transform[0] + 256 * transform[1] == pytest.approx(0.0, abs=1e-6)


def test_middle_of_bounds_that_cross_180_degrees():
    assert mes.center_of((-17.0, 179.8, -16.0, -179.4)) == pytest.approx((-16.5, -179.8))
    assert mes.center_of((-17.0, 179.4, -16.0, -179.8)) == pytest.approx((-16.5, 179.8))
    assert mes.center_of((29.0, -99.0, 30.0, -98.0)) == pytest.approx((29.5, -98.5))


def test_utm_zones():
    assert mes.utm_zone(29.45, -98.61) == (14, 'R')
    assert mes.utm_zone(-33.9, 151.2) == (56, 'H')
    assert mes.utm_zone(84.0, 0.0)[1] == 'X'


def test_downsample_averages_the_cells_with_data():
    heights = np.array([[1.0, 3.0, 5.0], [np.nan, 5.0, np.nan], [7.0, 7.0, 9.0]])
    half = mes.downsample(heights)
    assert half.shape == (2, 2)
    assert half[0, 0] == pytest.approx(3.0)
    assert half[0, 1] == pytest.approx(5.0)
    assert half[1, 0] == pytest.approx(7.0)
    assert half[1, 1] == pytest.approx(9.0)
    assert np.isnan(mes.downsample(np.full((2, 2), np.nan))[0, 0])


def test_layer_count_matches_multires_image():
    assert mes.layer_count(200, 100, 256) == 1
    assert mes.layer_count(300, 100, 256) == 2
    assert mes.layer_count(1024, 1000, 256) == 3
    assert mes.layer_count(1025, 10, 256) == 4


@needs_gdal
def test_mosaic_joins_tiles_in_web_mercator():
    bounds = (29.44, -98.63, 29.47, -98.59)
    x0, x1, y0, y1 = mes.terrarium_tiles(bounds, 15)

    def fetch(zoom, x, y):
        return mes.encode(np.full((256, 256), float((x - x0) * 10 + (y - y0))))[..., :3]

    heights, transform, srs = mes.mosaic_terrarium(bounds, 15, fetch=fetch, workers=2)
    assert srs == 'EPSG:3857'
    assert heights.shape == ((y1 - y0 + 1) * 256, (x1 - x0 + 1) * 256)
    assert heights[0, 0] == 0.0
    assert heights[-1, -1] == (x1 - x0) * 10 + (y1 - y0)
    assert heights[0, 256] == 10.0
    tile_meters = mes.EARTH_CIRCUMFERENCE / 2 ** 15
    assert transform[1] == pytest.approx(tile_meters / 256.0)
    assert transform[0] == pytest.approx(-mes.MERCATOR_HALF_WIDTH + x0 * tile_meters)


@needs_gdal
def test_written_set_has_tiles_and_corner_tiepoints(tmp_path):
    rows, columns = 300, 600
    heights = np.add.outer(np.arange(rows), np.arange(columns)).astype(np.float32)
    heights[:, 512:] = np.nan
    transform = (-98.6, 0.0001, 0.0, 29.5, 0.0, -0.0001)
    written, size = mes.write_set(
        heights, transform, {'projection': 'wgs84'}, tmp_path, 'site', 256, 'Me "too"')
    assert size > 0

    info = yaml.safe_load((tmp_path / 'site.geo').read_text())
    assert info['image_path'] == 'site'
    assert (info['image_width'], info['image_height']) == (columns, rows)
    assert info['encoding'] == 'terrarium' and info['extension'] == 'png'
    assert info['attribution'] == 'Me "too"'
    corners = {tuple(p['point'][:2]): p['point'][2:] for p in info['tiepoints']}
    assert corners[(0, 0)] == pytest.approx([-98.6, 29.5])
    assert corners[(columns, rows)] == pytest.approx([-98.6 + 0.06, 29.5 - 0.03])

    # Layer 0 is 3 x 2 tiles, but the column of tiles from 512 on has no data.
    layer0 = names_in(tmp_path / 'site' / 'layer0')
    assert layer0 == ['tile00000x00000.png', 'tile00000x00001.png',
                      'tile00001x00000.png', 'tile00001x00001.png']
    assert names_in(tmp_path / 'site' / 'layer1') == ['tile00000x00000.png']
    assert names_in(tmp_path / 'site' / 'layer2') == ['tile00000x00000.png']
    assert written == 6

    tile = mes.gdal.Open(str(tmp_path / 'site' / 'layer0' / 'tile00001x00001.png'))
    pixels = np.dstack([tile.GetRasterBand(b + 1).ReadAsArray() for b in range(4)])
    decoded = mes.decode(pixels)
    assert decoded[0, 0] == pytest.approx(256 + 256)
    # Past the edge of the data: rows from 300 on.
    assert np.isnan(decoded[300 - 256, 0])


@needs_gdal
def test_dem_in_feet_and_utm_comes_out_in_meters_and_wgs84(tmp_path):
    path = str(tmp_path / 'dem.tif')
    dataset = mes.gdal.GetDriverByName('GTiff').Create(path, 100, 80, 1, mes.gdal.GDT_Float32)
    # 10 m pixels in UTM zone 14 north, near 29.45 N, 98.61 W.
    dataset.SetGeoTransform((536000.0, 10.0, 0.0, 3259000.0, 0.0, -10.0))
    dataset.SetProjection('EPSG:32614')
    band = dataset.GetRasterBand(1)
    band.SetUnitType('ft')
    band.SetNoDataValue(-9999.0)
    values = np.full((80, 100), 1000.0, dtype=np.float32)
    values[:, :10] = -9999.0
    band.WriteArray(values)
    dataset = None

    assert mes.main(['dem', path, '--output', str(tmp_path), '--name', 'dem_set',
                     '--attribution', 'Données © Exemple']) == 0
    info = yaml.safe_load((tmp_path / 'dem_set.geo').read_text(encoding='utf-8'))
    assert info['projection'] == 'wgs84'
    assert info['attribution'] == 'Données © Exemple'
    text = (tmp_path / 'dem_set' / 'ATTRIBUTION.md').read_text(encoding='utf-8')
    assert 'Données © Exemple' in text
    assert '- dem.tif' in text
    assert 'converted to meters' in text
    lon, lat = info['tiepoints'][0]['point'][2:]
    assert lat == pytest.approx(29.46, abs=0.02) and lon == pytest.approx(-98.62, abs=0.02)

    tile = mes.gdal.Open(str(tmp_path / 'dem_set' / 'layer0' / 'tile00000x00000.png'))
    pixels = np.dstack([tile.GetRasterBand(b + 1).ReadAsArray() for b in range(4)])
    decoded = mes.decode(pixels)
    finite = decoded[np.isfinite(decoded)]
    assert finite.size > 0
    assert finite == pytest.approx(304.8, abs=0.01)
    # The no-data strip along the west edge stays empty.
    assert np.isnan(decoded[40, 0])


@needs_gdal
def test_dem_to_utm_at_a_set_resolution(tmp_path):
    path = str(tmp_path / 'dem.tif')
    dataset = mes.gdal.GetDriverByName('GTiff').Create(path, 50, 50, 1, mes.gdal.GDT_Float32)
    dataset.SetGeoTransform((-98.62, 0.0002, 0.0, 29.46, 0.0, -0.0002))
    dataset.SetProjection('EPSG:4326')
    dataset.GetRasterBand(1).WriteArray(np.full((50, 50), 250.0, dtype=np.float32))
    dataset = None

    assert mes.main(['dem', path, '--output', str(tmp_path), '--name', 'utm_set',
                     '--projection', 'utm', '--resolution', '5']) == 0
    info = yaml.safe_load((tmp_path / 'utm_set.geo').read_text())
    assert (info['projection'], info['utm_zone'], info['utm_band']) == ('utm', 14, 'R')
    points = {tuple(p['point'][:2]): p['point'][2:] for p in info['tiepoints']}
    width = info['image_width']
    assert points[(width, 0)][0] - points[(0, 0)][0] == pytest.approx(5.0 * width)
    # About 0.01 degrees of longitude across: roughly 970 m, so about 194 pixels.
    assert math.isclose(width, 194, abs_tol=4)


def write_dem(path, srs='EPSG:4326', transform=(-98.62, 0.0002, 0.0, 29.46, 0.0, -0.0002)):
    """Write a small GeoTIFF, 250 m high, and return its path as a string."""
    dataset = mes.gdal.GetDriverByName('GTiff').Create(
        str(path), 50, 50, 1, mes.gdal.GDT_Float32)
    if srs:
        dataset.SetProjection(srs)
    if transform:
        dataset.SetGeoTransform(transform)
    dataset.GetRasterBand(1).WriteArray(np.full((50, 50), 250.0, dtype=np.float32))
    return str(path)


def expect_refused(tmp_path, capsys, *args):
    """Check that `dem` fails without writing a set, and return its message."""
    output = tmp_path / 'sets'
    assert mes.main(['dem', *args, '--output', str(output), '--name', 'site']) == 1
    assert names_in(output) == []
    return capsys.readouterr().err


@needs_gdal
def test_files_that_cannot_be_read_are_named(tmp_path, capsys):
    # These ended with a traceback (#1252).
    good = write_dem(tmp_path / 'good.tif')
    missing = str(tmp_path / 'missing.tif')
    assert expect_refused(tmp_path, capsys, good, missing).startswith(f"Can't read {missing}: ")

    text = tmp_path / 'text.tif'
    text.write_text('not elevation')
    assert expect_refused(tmp_path, capsys, str(text)).startswith(f"Can't read {text}: ")

    # The start of the file is fine, so it can be opened but not read.
    cut = tmp_path / 'cut.tif'
    cut.write_bytes(Path(good).read_bytes()[:-5000])
    assert expect_refused(tmp_path, capsys, str(cut)).startswith(f"Can't convert {cut}: ")


@needs_gdal
def test_files_that_do_not_say_where_they_are_are_named(tmp_path, capsys):
    path = write_dem(tmp_path / 'no_srs.tif', srs=None)
    assert f'{path} has no coordinate system' in expect_refused(tmp_path, capsys, path)

    path = write_dem(tmp_path / 'no_position.tif', transform=None)
    assert f"Can't tell where {path} is" in expect_refused(tmp_path, capsys, path)

    path = write_dem(tmp_path / 'neither.tif', srs=None, transform=None)
    message = expect_refused(tmp_path, capsys, path, '--bounds', '29', '-99', '30', '-98')
    assert message.startswith(f"Can't convert {path}: ")


def test_files_without_heights_of_their_own_are_named(monkeypatch):
    class Dataset:
        RasterCount = 0

    class Gdal:

        @staticmethod
        def Open(path):
            return Dataset()

    monkeypatch.setattr(mes, 'gdal', Gdal)
    with pytest.raises(ValueError, match='grids.nc has no heights of its own'):
        mes.open_file('grids.nc')


@needs_gdal
def test_a_failed_download_is_reported(tmp_path, capsys, monkeypatch):
    def fail(*args, **kwargs):
        raise OSError('no network')

    monkeypatch.setattr(mes, 'mosaic_terrarium', fail)
    assert mes.main(['terrarium', '--bounds', '29.44', '-98.63', '29.47', '-98.59',
                     '--output', str(tmp_path), '--name', 'site']) == 1
    assert "Can't download the tiles: no network" in capsys.readouterr().err
    assert names_in(tmp_path) == []


def test_pixels_stay_narrow_at_the_poles():
    # They were many times wider than the map (#1252).
    for latitude in (90.0, -90.0, 89.9999):
        width, height = mes.pixel_size('wgs84', 30.0, latitude)
        assert width == pytest.approx(0.0154, abs=0.0001)
        assert height == pytest.approx(0.00027, abs=0.00001)
    assert mes.pixel_size('utm', 30.0, 90.0) == (30.0, 30.0)
    # Elsewhere, they are the size asked for.
    width, height = mes.pixel_size('wgs84', 30.0, 60.0)
    assert width == pytest.approx(2.0 * height)


@pytest.mark.parametrize('resolution', ['0', '-5', 'nan', 'inf'])
def test_resolutions_that_are_not_a_size_are_refused(resolution, capsys):
    with pytest.raises(SystemExit):
        mes.parse_args(['dem', 'a.tif', '--output', 'o', '--name', 'n',
                        '--resolution', resolution])
    assert '--resolution must be more than 0' in capsys.readouterr().err


def make_dem_set(tmp_path, files, *args):
    """Convert files with `dem`, and return what is in the .geo file."""
    assert mes.main(['dem', *files, '--output', str(tmp_path / 'sets'), '--name', 'site',
                     *args]) == 0
    return yaml.safe_load((tmp_path / 'sets' / 'site.geo').read_text(encoding='utf-8'))


def corners(info):
    """Return the west, north, east and south ends of a set, in its coordinates."""
    first, last = info['tiepoints'][0]['point'], info['tiepoints'][3]['point']
    return [float(value) for value in (*first[2:], *last[2:])]


# 5 km files that cross 180 degrees, near Fiji and in the Aleutian Islands.
CROSSING = [
    ('EPSG:32760', (816500.0, 100.0, 0.0, 8122500.0, 0.0, -100.0), (60, 'K'), (179.97, 180.02)),
    ('EPSG:32701', (178500.0, 100.0, 0.0, 8122500.0, 0.0, -100.0), (1, 'K'), (179.98, 180.03)),
    ('EPSG:32660', (703500.0, 100.0, 0.0, 5757500.0, 0.0, -100.0), (60, 'U'), (179.95, 180.03)),
]


@needs_gdal
@pytest.mark.parametrize('srs, transform, zone, longitudes', CROSSING)
def test_files_that_cross_180_degrees_can_be_converted(
        srs, transform, zone, longitudes, tmp_path):
    # These couldn't be converted to wgs84, and got the UTM zone on the other
    # side of the Earth (#1316).
    path = write_dem(tmp_path / 'dem.tif', srs, transform)
    info = make_dem_set(tmp_path, [path])
    assert info['projection'] == 'wgs84'
    assert (info['image_width'], info['image_height']) == pytest.approx((50, 45), abs=20)
    west, north, east, south = corners(info)
    assert (west, east) == pytest.approx(longitudes, abs=0.01)
    assert 0.03 < north - south < 0.06

    info = make_dem_set(tmp_path, [path], '--projection', 'utm')
    assert (info['utm_zone'], info['utm_band']) == zone
    assert (info['image_width'], info['image_height']) == (50, 50)
    assert corners(info)[:2] == pytest.approx((transform[0], transform[3]), abs=0.01)


@needs_gdal
def test_files_on_both_sides_of_180_degrees_are_joined(tmp_path):
    # This made a set all the way around the Earth (#1316).
    files = [write_dem(tmp_path / 'west.tif', transform=(179.99, 0.0002, 0.0, 52.0, 0.0, -0.0002)),
             write_dem(tmp_path / 'east.tif', transform=(-180.0, 0.0002, 0.0, 52.0, 0.0, -0.0002))]
    info = make_dem_set(tmp_path, files)
    assert (info['image_width'], info['image_height']) == (100, 50)
    assert corners(info) == pytest.approx((179.99, 52.0, 180.01, 51.99))


@needs_gdal
@pytest.mark.parametrize('west, step', [
    (-98.62, 0.0002), (-0.005, 0.0002), (179.99, 0.0002), (-180.0, 0.0002), (179.995, 0.0002),
    (190.0, 0.0002), (-180.0, 7.2), (0.0, 7.2), (-180.0, 7.0), (0.0, 7.0)])
def test_other_files_keep_their_longitudes(west, step, tmp_path):
    north, down = (10.0, step) if step < 1.0 else (85.0, 3.4)
    path = write_dem(tmp_path / 'dem.tif', transform=(west, step, 0.0, north, 0.0, -down))
    assert not mes.fits_better_past_180([mes.gdal.Open(path)])
    info = make_dem_set(tmp_path, [path])
    assert corners(info)[0] == pytest.approx(west)
    # Wide pixels are made square, so the last one can end further east.
    assert corners(info)[2] == pytest.approx(west + 50 * step, abs=0.5 * step)


def height_at(longitude, latitude):
    """Heights that rise going east past 180 degrees, and going north."""
    return 1000.0 + 500.0 * (longitude % 360.0 - 180.0) + 100.0 * latitude


def expect_heights(tmp_path, info):
    """Check that every height in the set's layer 0 is that of its place."""
    west, north, east, south = corners(info)
    size = 256
    for path in (tmp_path / 'sets' / 'site' / 'layer0').iterdir():
        row, column = int(path.stem[4:9]) * size, int(path.stem[10:15]) * size
        decoded = mes.decode(np.moveaxis(mes.gdal.Open(str(path)).ReadAsArray(), 0, -1))
        x = west + (np.arange(size) + column + 0.5) * (east - west) / info['image_width']
        y = north + (np.arange(size) + row + 0.5) * (south - north) / info['image_height']
        if info['projection'] == 'utm':
            source = osr.SpatialReference()
            source.ImportFromEPSG(
                (32600 if info['utm_band'] >= 'N' else 32700) + info['utm_zone'])
            target = osr.SpatialReference()
            target.ImportFromEPSG(4326)
            target.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
            transform = osr.CoordinateTransformation(source, target)
            x, y = np.moveaxis(np.array(transform.TransformPoints(
                np.dstack(np.meshgrid(x, y)).reshape(-1, 2).tolist())).reshape(size, size, 3),
                -1, 0)[:2]
        else:
            x, y = np.meshgrid(x, y)
        in_set = np.zeros((size, size), dtype=bool)
        in_set[:info['image_height'] - row, :info['image_width'] - column] = True
        assert np.isfinite(decoded[in_set]).all()
        assert decoded[in_set] == pytest.approx(height_at(x, y)[in_set], abs=0.5)


BOUNDS_ACROSS_180 = ['--bounds', '-17.1', '179.8', '-16.6', '-179.8']


@needs_gdal
@pytest.mark.parametrize('projection', ['wgs84', 'utm'])
@pytest.mark.parametrize('source', ['terrarium', 'dem'])
def test_bounds_can_cross_180_degrees(source, projection, tmp_path, monkeypatch, capfd):
    if source == 'terrarium':
        def fetch(zoom, x, y):
            n = 2 ** zoom
            longitudes = (x + (np.arange(256) + 0.5) / 256) / n * 360.0 - 180.0
            r = math.pi * (1.0 - 2.0 * (y + (np.arange(256) + 0.5) / 256) / n)
            latitudes = np.degrees(np.arctan(np.sinh(r)))
            return mes.encode(height_at(*np.meshgrid(longitudes, latitudes)))[..., :3]

        real = mes.mosaic_terrarium
        monkeypatch.setattr(
            mes, 'mosaic_terrarium',
            lambda bounds, zoom, progress: real(bounds, zoom, fetch=fetch, progress=progress))
        args = ['terrarium', '--zoom', '10']
    else:
        # A file on either side.
        files = []
        for west in (179.0, -180.0):
            path = str(tmp_path / f'{west}.tif')
            dataset = mes.gdal.GetDriverByName('GTiff').Create(
                path, 500, 500, 1, mes.gdal.GDT_Float32)
            dataset.SetProjection('EPSG:4326')
            dataset.SetGeoTransform((west, 0.002, 0.0, -16.4, 0.0, -0.002))
            centers = (np.arange(500) + 0.5) * 0.002
            dataset.GetRasterBand(1).WriteArray(
                height_at(*np.meshgrid(west + centers, -16.4 - centers)).astype(np.float32))
            dataset = None
            files.append(path)
        args = ['dem', *files]

    assert mes.main([*args, *BOUNDS_ACROSS_180, '--projection', projection,
                     '--output', str(tmp_path / 'sets'), '--name', 'site']) == 0
    assert capfd.readouterr().err == ''
    info = yaml.safe_load((tmp_path / 'sets' / 'site.geo').read_text(encoding='utf-8'))
    west, north, east, south = corners(info)
    if projection == 'wgs84':
        assert (west, north, east, south) == pytest.approx((179.8, -16.6, 180.2, -17.1), abs=0.002)
    else:
        assert info['utm_zone'] in (1, 60)
        # 0.4 degrees of longitude and 0.5 of latitude.
        assert east - west == pytest.approx(43000.0, abs=1000.0)
        assert north - south == pytest.approx(55500.0, abs=1500.0)
    expect_heights(tmp_path, info)


@needs_gdal
def test_utm_zone_of_a_file_past_180_degrees(tmp_path):
    path = write_dem(tmp_path / 'dem.tif', transform=(195.0, 0.0002, 0.0, 10.0, 0.0, -0.0002))
    assert make_dem_set(tmp_path, [path], '--projection', 'utm')['utm_zone'] == 3


def test_terrarium_attribution_lists_every_source(tmp_path):
    (tmp_path / 'site').mkdir()
    path = mes.write_attribution(
        tmp_path, 'site', 'Elevation: Mapzen Terrain Tiles', mes.terrarium_sources(15),
        ['Reprojected.'])
    text = path.read_text(encoding='utf-8')
    assert 'Elevation: Mapzen Terrain Tiles' in text
    assert mes.TERRARIUM_ATTRIBUTION_URL in text
    for _, _, credit in mes.TERRARIUM_SOURCES:
        assert credit in text
    assert 'Contains information licensed under the Open Government Licence – Canada.' in text
    assert '- Reprojected.' in text


def test_terrarium_credit_names_the_regional_sources():
    # The same places as test_elevation_set.cpp's credit test, so the two copies
    # of the regional table stay in step.
    usgs = ('Elevation: Mapzen Terrain Tiles; 3DEP, SRTM and GMTED2010 courtesy of the U.S. '
            'Geological Survey; ETOPO1 terrain data U.S. NOAA')
    assert mes.terrarium_attribution((29.40, -98.70, 29.50, -98.55), 15) == usgs

    oslo = mes.terrarium_attribution((59.85, 10.60, 59.95, 10.85), 15)
    assert oslo.startswith('Elevation: Mapzen Terrain Tiles; SRTM and GMTED2010')
    assert 'EU-DEM layers' in oslo
    assert 'Norway terrain data © Kartverket' in oslo
    assert 'ArcticDEM' not in oslo
    assert 'Canada' not in oslo
    assert 'Kartverket' not in mes.terrarium_attribution((59.85, 10.60, 59.95, 10.85), 5)

    def credit(bounds, zoom):
        return mes.terrarium_attribution(bounds, zoom)

    # Along borders, the credit goes with the side of the border the view is on.
    toronto = credit((43.60, -79.50, 43.75, -79.30), 12)
    assert 'Canada' in toronto and '3DEP' not in toronto
    seattle = credit((47.55, -122.40, 47.65, -122.25), 12)
    assert '3DEP' in seattle and 'Canada' not in seattle
    munich = credit((48.10, 11.50, 48.20, 11.65), 12)
    assert 'EU-DEM' in munich and 'Austria' not in munich
    dublin = credit((53.30, -6.35, 53.40, -6.20), 12)
    assert 'EU-DEM' in dublin and 'United Kingdom' not in dublin
    monterrey = credit((25.60, -100.40, 25.75, -100.20), 12)
    assert 'INEGI' in monterrey and '3DEP' not in monterrey
    assert 'INEGI' not in credit((14.55, -90.60, 14.70, -90.45), 12)  # Guatemala City
    assert 'EU-DEM' not in credit((50.40, 30.40, 50.50, 30.60), 12)  # Kyiv

    # An area across 180 degrees is credited for both sides of it.
    assert 'New Zealand' in credit((-40.0, 178.0, -39.0, -179.0), 12)
    assert 'New Zealand' not in credit((-40.0, 179.0, -39.0, -179.0), 12)
    assert '3DEP' in credit((60.5, 179.0, 61.5, -179.0), 12)
    assert '3DEP' not in credit((60.5, 178.0, 61.5, 179.0), 12)

    vienna = mes.terrarium_attribution((48.1, 16.2, 48.3, 16.5), 12)
    assert 'Geländemodell' in vienna
    assert 'EU-DEM layers' in vienna

    assert mes.terrarium_attribution((-90.0, -180.0, 90.0, 180.0), 0) == (
        'Elevation: Mapzen Terrain Tiles; SRTM and GMTED2010 courtesy of the U.S. Geological '
        'Survey; ETOPO1 terrain data U.S. NOAA')


def test_attribution_can_be_set_for_either_source():
    terrarium = mes.parse_args(['terrarium', '--bounds', '1', '2', '3', '4', '--output', 'o',
                                '--name', 'n', '--attribution', 'EU-DEM credit'])
    assert terrarium.attribution == 'EU-DEM credit'
    assert mes.parse_args(['terrarium', '--bounds', '1', '2', '3', '4', '--output', 'o',
                           '--name', 'n']).attribution is None
    assert mes.parse_args(['dem', 'a.tif', '--output', 'o', '--name', 'n']).attribution is None


def test_unknown_height_unit_is_refused():
    class Band:

        def GetUnitType(self):
            return 'cubits'

    class Dataset:

        def GetRasterBand(self, index):
            return Band()

        def GetDescription(self):
            return 'odd.tif'

    with pytest.raises(ValueError):
        mes.height_scale([Dataset()], 'auto')
    assert mes.height_scale([Dataset()], 'us-ft') == pytest.approx(0.3048006096)


@pytest.mark.parametrize('bounds, problem', [
    (['29.5', '-98.7', '29.4', '-98.55'], 'SOUTH must be less than NORTH'),
    (['29.4', '-98.55', '29.5', '-98.7'], 'WEST must be less than EAST'),
    (['29.4', '-98.7', '29.4', '-98.55'], 'SOUTH must be less than NORTH'),
    (['-91', '-98.7', '29.5', '-98.55'], 'latitudes must be from -90 to 90'),
    (['29.4', '-98.7', '29.5', '181'], 'longitudes must be from -180 to 180'),
    (['nan', '-98.7', '29.5', '-98.55'], 'latitudes must be from -90 to 90'),
    # No width, whichever way around.
    (['29.4', '180', '29.5', '-180'], 'WEST must be less than EAST'),
    (['29.4', '10', '29.5', '10'], 'WEST must be less than EAST'),
    # The shortest way between these doesn't cross 180 degrees.
    (['29.4', '100', '29.5', '-80'], 'WEST must be less than EAST'),
])
@pytest.mark.parametrize('source', ['terrarium', 'dem'])
def test_bad_bounds_are_refused(source, bounds, problem, capsys):
    files = ['a.tif'] if source == 'dem' else []
    with pytest.raises(SystemExit):
        mes.parse_args([source, *files, '--bounds', *bounds, '--output', 'o', '--name', 'n'])
    assert problem in capsys.readouterr().err


@pytest.mark.parametrize('bounds, crosses', [
    (['-90', '-180', '90', '180'], False),
    (['-10', '-100', '10', '100'], False),
    (['-17.1', '179.8', '-16.6', '-179.8'], True),
    (['-10', '100', '10', '-81'], True),
])
def test_good_bounds_are_taken(bounds, crosses):
    args = mes.parse_args(['terrarium', '--bounds', *bounds, '--output', 'o', '--name', 'n'])
    assert args.bounds == [float(value) for value in bounds]
    assert mes.crosses_180(args.bounds) == crosses


@pytest.mark.parametrize('source', ['terrarium', 'dem'])
@pytest.mark.parametrize('name', ['', '.', '..', '../site', 'sub/site', 'site/', '/tmp/site',
                                  'sub\\site'])
def test_names_that_are_not_a_plain_folder_name_are_refused(source, name, capsys):
    # The set's folder is deleted before it is written, so '.' would delete
    # everything in --output (#1217).
    files = ['a.tif'] if source == 'dem' else []
    with pytest.raises(SystemExit):
        mes.parse_args([source, *files, '--bounds', '1', '2', '3', '4', '--output', 'o',
                        '--name', name])
    assert '--name must be' in capsys.readouterr().err


@pytest.mark.parametrize('name', ['site', '.site', 'site.v1..2', 'Site 1', 'Zürich'])
def test_plain_names_are_taken(name):
    assert mes.parse_args(['dem', 'a.tif', '--output', 'o', '--name', name]).name == name


def test_a_folder_that_is_not_an_elevation_set_is_kept(tmp_path, capsys):
    (tmp_path / 'site').mkdir()
    (tmp_path / 'site' / 'notes.txt').write_text('keep')
    assert mes.main(['dem', 'a.tif', '--output', str(tmp_path), '--name', 'site']) == 1
    assert 'was not made by make_elevation_set' in capsys.readouterr().err
    assert (tmp_path / 'site' / 'notes.txt').read_text() == 'keep'


@pytest.mark.parametrize('with_folder', [True, False])
def test_an_imagery_set_is_kept(with_folder, tmp_path, capsys):
    # Imagery and elevation sets can share a folder.
    if with_folder:
        (tmp_path / 'site' / 'layer0').mkdir(parents=True)
    (tmp_path / 'site.geo').write_text('image_path: site\n')
    assert mes.main(['dem', 'a.tif', '--output', str(tmp_path), '--name', 'site']) == 1
    assert 'site.geo exists' in capsys.readouterr().err
    assert (tmp_path / 'site.geo').read_text() == 'image_path: site\n'
    assert (tmp_path / 'site').exists() == with_folder


@pytest.mark.parametrize('kind', ['link', 'file'])
def test_a_link_or_file_in_place_of_the_folder_is_kept(kind, tmp_path):
    # Even next to a .geo file made here: neither can be replaced by a folder.
    (tmp_path / 'site.geo').write_text(mes.SET_HEADER + '\n')
    (tmp_path / 'target').mkdir()
    if kind == 'link':
        (tmp_path / 'site').symlink_to(tmp_path / 'target')
    else:
        (tmp_path / 'site').touch()
    assert f"{tmp_path / 'site'} exists" in mes.replace_problem(tmp_path, 'site')


@pytest.mark.parametrize('kind', ['link', 'folder'])
def test_a_link_or_folder_in_place_of_the_geo_file_is_kept(kind, tmp_path):
    if kind == 'link':
        (tmp_path / 'site.geo').symlink_to(tmp_path / 'missing')
    else:
        (tmp_path / 'site.geo').mkdir()
    assert 'site.geo exists' in mes.replace_problem(tmp_path, 'site')


@pytest.mark.parametrize('output, name', [('file', 'site'), ('file/sub', 'site'),
                                          ('new', 'n' * 300)])
def test_paths_that_cannot_be_used_are_reported(output, name, tmp_path, capsys):
    # Before downloading anything, and without a traceback.
    (tmp_path / 'file').touch()
    assert mes.main(['dem', 'a.tif', '--output', str(tmp_path / output), '--name', name]) == 1
    assert "Can't use --output" in capsys.readouterr().err


def test_new_names_empty_folders_and_elevation_sets_can_be_written(tmp_path):
    assert mes.replace_problem(tmp_path / 'new', 'site') is None
    assert mes.replace_problem(tmp_path, 'site') is None
    (tmp_path / 'site').mkdir()
    assert mes.replace_problem(tmp_path, 'site') is None
    (tmp_path / 'site' / 'layer0').mkdir()
    assert mes.replace_problem(tmp_path, 'site') is not None
    # The line that sets made by earlier versions start with.
    (tmp_path / 'site.geo').write_text(
        '# Elevation for mapviz tile_map, made by make_elevation_set.\nimage_path: site\n')
    assert mes.replace_problem(tmp_path, 'site') is None


@needs_gdal
def test_a_set_made_here_is_replaced(tmp_path):
    heights = np.full((10, 10), 5.0, dtype=np.float32)
    transform = (-98.6, 0.0001, 0.0, 29.5, 0.0, -0.0001)
    for _ in range(2):
        assert mes.replace_problem(tmp_path, 'site') is None
        mes.write_set(heights, transform, {'projection': 'wgs84'}, tmp_path, 'site')
        assert not (tmp_path / 'site' / 'old').exists()
        (tmp_path / 'site' / 'old').touch()


@pytest.mark.parametrize('attribution', [
    'C:\\maps\\credit',
    'Ends in a backslash \\',
    'Quote " and backslash \\" together',
    'Two\nlines',
    'Tab\there',
    'Données © Exemple',
    'Odd \x7f \x85 \u2028 \U0001F5FA characters',
])
def test_attribution_survives_yaml(attribution):
    assert yaml.safe_load('attribution: ' + mes.yaml_string(attribution)) == {
        'attribution': attribution}
