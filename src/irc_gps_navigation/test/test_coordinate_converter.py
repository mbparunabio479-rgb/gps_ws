import math
import pytest

from irc_gps_navigation.coordinate_converter import (
    CoordinateConverter,
    validate_lat_lon,
)


def test_validate_lat_lon_rejects_invalid():
    with pytest.raises(ValueError):
        validate_lat_lon(float('nan'), 76.9)
    with pytest.raises(ValueError):
        validate_lat_lon(11.0, float('inf'))
    with pytest.raises(ValueError):
        validate_lat_lon(91.0, 76.9)
    with pytest.raises(ValueError):
        validate_lat_lon(85.0, 76.9)
    with pytest.raises(ValueError):
        validate_lat_lon(11.0, 181.0)
    with pytest.raises(ValueError):
        validate_lat_lon(0.0, 0.0)


def test_same_zone_metric_distance():
    conv = CoordinateConverter()
    # ~10 m North of origin in South India
    cur_lat, cur_lon = 11.000000, 76.900000
    c_utm = conv.latlon_to_utm(cur_lat, cur_lon)
    import utm
    goal_lat, goal_lon = utm.to_latlon(
        c_utm.easting + 3.0, c_utm.northing + 4.0, c_utm.zone_number, c_utm.zone_letter
    )
    c2, g2, crossed = conv.project_pair_consistent_utm(cur_lat, cur_lon, goal_lat, goal_lon)
    assert not crossed
    dx, dy, dist = conv.compute_vector_and_distance(c2.easting, c2.northing, g2.easting, g2.northing)
    assert dx == pytest.approx(3.0, abs=1e-2)
    assert dy == pytest.approx(4.0, abs=1e-2)
    assert dist == pytest.approx(5.0, abs=1e-2)


def test_utm_zone_boundary_crossing_78e():
    conv = CoordinateConverter()
    # 78.0 deg E separates UTM zone 43 and zone 44
    cur_lat, cur_lon = 11.0, 77.9999
    goal_lat, goal_lon = 11.0, 78.0001
    c_utm, g_utm, crossed = conv.project_pair_consistent_utm(
        cur_lat, cur_lon, goal_lat, goal_lon
    )
    assert crossed is True
    assert c_utm.zone_number == g_utm.zone_number == 43
    dx, dy, dist = conv.compute_vector_and_distance(
        c_utm.easting, c_utm.northing, g_utm.easting, g_utm.northing
    )
    assert dx > 0.0
    assert abs(dy) < 1.0
    assert 20.0 < dist < 24.0


def test_equator_hemisphere_crossing():
    conv = CoordinateConverter()
    c_utm, g_utm, crossed = conv.project_pair_consistent_utm(0.0001, 77.0, -0.0001, 77.0)
    assert crossed is True
    dx, dy, dist = conv.compute_vector_and_distance(
        c_utm.easting, c_utm.northing, g_utm.easting, g_utm.northing
    )
    assert abs(dx) < 0.1
    assert dy < 0.0
    assert dist == pytest.approx(22.12, abs=0.2)


def test_excessive_zone_span_rejected():
    conv = CoordinateConverter(max_zone_span=2)
    with pytest.raises(ValueError):
        conv.project_pair_consistent_utm(11.0, 76.0, 11.0, 120.0)
