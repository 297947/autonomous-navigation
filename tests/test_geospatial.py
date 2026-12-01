import math

import pytest

from shipnav.geospatial.bathymetry import safe_water_geometry, select_depth_bin


def test_depth_bin_selection_is_conservative():
    assert select_depth_bin([0, 5, 10, 20, 50], 6.16) == 10
    assert select_depth_bin([0, 5, 10], 10.0) == 10
    assert select_depth_bin([0, 5, 10], 0.0) == 0
    with pytest.raises(ValueError, match="No chart depth bin"):
        select_depth_bin([0, 5, 10], 10.1)


@pytest.mark.parametrize("required", [-1.0, float("nan"), float("inf")])
def test_depth_bin_rejects_invalid_required_depth(required):
    with pytest.raises(ValueError, match="finite and non-negative"):
        select_depth_bin([0, 5, 10], required)


def test_safe_water_geometry_returns_selected_bin():
    class GeometryStub:
        is_empty = False

    geometry_5, geometry_10 = GeometryStub(), GeometryStub()
    selected_geometry, selected_bin = safe_water_geometry(
        {5: geometry_5, 10: geometry_10}, 6.0
    )
    assert selected_geometry is geometry_10
    assert selected_bin == 10


def test_local_enu_origin_and_projected_round_trip():
    pytest.importorskip("pyproj")
    from shipnav.geospatial.coordinate_transform import LocalENUFrame

    frame = LocalENUFrame.from_projected_origin(
        38500.0, 6955450.0, source_crs="EPSG:25833"
    )
    east0, north0, up0 = frame.projected_to_enu(38500.0, 6955450.0)
    assert east0 == pytest.approx(0.0, abs=1e-6)
    assert north0 == pytest.approx(0.0, abs=1e-6)
    assert up0 == pytest.approx(0.0, abs=1e-6)

    east, north, _ = frame.projected_to_enu(38600.0, 6955450.0)
    assert east > 90.0
    assert math.hypot(east, north) == pytest.approx(100.0, abs=2.0)
    easting, northing = frame.enu_to_projected(east, north)
    assert easting == pytest.approx(38600.0, abs=0.02)
    assert northing == pytest.approx(6955450.0, abs=0.02)


def test_local_enu_geometry_transform_preserves_area_scale():
    pytest.importorskip("pyproj")
    pytest.importorskip("shapely")
    from shapely.geometry import Polygon
    from shipnav.geospatial.coordinate_transform import LocalENUFrame

    frame = LocalENUFrame.from_projected_origin(
        38500.0, 6955450.0, source_crs="EPSG:25833"
    )
    polygon = Polygon(
        [
            (38500.0, 6955450.0),
            (38600.0, 6955450.0),
            (38600.0, 6955550.0),
            (38500.0, 6955550.0),
        ]
    )
    local = frame.transform_geometry(polygon)
    assert local.is_valid
    assert local.area == pytest.approx(10000.0, rel=0.03)


def test_conservative_clearance_and_land_buffer():
    pytest.importorskip("shapely")
    from shapely.geometry import GeometryCollection, Point, box
    from shipnav.geospatial.obstacle_buffer import (
        build_navigable_geometry,
        conservative_clearance_radius_m,
    )

    radius = conservative_clearance_radius_m(64.0, 11.6, 25.0)
    assert radius == pytest.approx(57.52, abs=0.01)

    extent = box(0.0, 0.0, 100.0, 100.0)
    land = box(40.0, 40.0, 60.0, 60.0)
    navigable, blocked = build_navigable_geometry(
        extent, land, GeometryCollection(), extent, 10.0
    )
    assert not navigable.covers(Point(35.0, 50.0))
    assert navigable.covers(Point(25.0, 50.0))
    assert blocked.covers(Point(35.0, 50.0))


def test_unknown_and_shallow_water_are_buffered_as_blocked():
    pytest.importorskip("shapely")
    from shapely.geometry import GeometryCollection, Point, box
    from shipnav.geospatial.obstacle_buffer import build_navigable_geometry

    extent = box(0.0, 0.0, 100.0, 100.0)
    safe_water = box(10.0, 10.0, 90.0, 90.0)
    navigable, _ = build_navigable_geometry(
        safe_water, GeometryCollection(), GeometryCollection(), extent, 10.0
    )
    assert not navigable.covers(Point(15.0, 50.0))
    assert navigable.covers(Point(30.0, 50.0))


def test_occupancy_grid_uses_lower_left_origin_and_full_cell_coverage():
    pytest.importorskip("shapely")
    from shapely.geometry import box
    from shipnav.geospatial.occupancy_builder import build_occupancy_grid

    navigable = box(0.0, 50.0, 100.0, 100.0)
    grid = build_occupancy_grid(
        navigable, (0.0, 0.0, 100.0, 100.0), 50.0
    )
    assert grid.occupancy[0] == [True, True]
    assert grid.occupancy[1] == [False, False]
    assert grid.free_cell_count == 2


def test_occupancy_grid_blocks_cells_intersecting_unsafe_holes():
    pytest.importorskip("shapely")
    from shapely.geometry import box
    from shipnav.geospatial.occupancy_builder import build_occupancy_grid

    navigable = box(0.0, 0.0, 100.0, 100.0).difference(
        box(40.0, 40.0, 60.0, 60.0)
    )
    grid = build_occupancy_grid(
        navigable, (0.0, 0.0, 100.0, 100.0), 25.0
    )
    assert grid.occupancy[0][0] is False
    assert grid.occupancy[1][1] is True
    assert grid.occupancy[2][2] is True


def test_occupancy_grid_rejects_non_positive_resolution():
    pytest.importorskip("shapely")
    from shapely.geometry import box
    from shipnav.geospatial.occupancy_builder import build_occupancy_grid

    with pytest.raises(ValueError, match="resolution_m"):
        build_occupancy_grid(box(0, 0, 10, 10), (0, 0, 10, 10), 0.0)
