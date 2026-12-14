"""Projected/geodetic coordinate conversion to a local East-North-Up frame."""

from __future__ import annotations

from math import atan2, cos, isfinite, radians, sin

import numpy as np


class LocalENUFrame:
    """Local tangent ENU frame using WGS84 geodetic and ECEF transformations."""

    def __init__(
        self,
        origin_longitude_deg: float,
        origin_latitude_deg: float,
        *,
        source_crs: str = "EPSG:25833",
        origin_height_m: float = 0.0,
    ) -> None:
        try:
            from pyproj import CRS, Transformer
        except ImportError as exc:
            raise ImportError("LocalENUFrame requires pyproj") from exc

        values = (origin_longitude_deg, origin_latitude_deg, origin_height_m)
        if not all(isfinite(float(value)) for value in values):
            raise ValueError("ENU origin coordinates must be finite")
        if not -180.0 <= float(origin_longitude_deg) <= 180.0:
            raise ValueError("origin longitude must be in [-180, 180]")
        if not -90.0 <= float(origin_latitude_deg) <= 90.0:
            raise ValueError("origin latitude must be in [-90, 90]")

        self.source_crs = CRS.from_user_input(source_crs)
        self.origin_longitude_deg = float(origin_longitude_deg)
        self.origin_latitude_deg = float(origin_latitude_deg)
        self.origin_height_m = float(origin_height_m)
        self._source_to_geodetic = Transformer.from_crs(
            self.source_crs, CRS.from_epsg(4326), always_xy=True
        )
        self._geodetic_to_source = Transformer.from_crs(
            CRS.from_epsg(4326), self.source_crs, always_xy=True
        )
        self._geodetic_to_ecef = Transformer.from_crs(
            CRS.from_epsg(4979), CRS.from_epsg(4978), always_xy=True
        )
        self._ecef_to_geodetic = Transformer.from_crs(
            CRS.from_epsg(4978), CRS.from_epsg(4979), always_xy=True
        )
        self._origin_ecef = tuple(
            float(value)
            for value in self._geodetic_to_ecef.transform(
                self.origin_longitude_deg,
                self.origin_latitude_deg,
                self.origin_height_m,
            )
        )
        lon = radians(self.origin_longitude_deg)
        lat = radians(self.origin_latitude_deg)
        self._sin_lon, self._cos_lon = sin(lon), cos(lon)
        self._sin_lat, self._cos_lat = sin(lat), cos(lat)

    @classmethod
    def from_projected_origin(
        cls,
        easting_m: float,
        northing_m: float,
        *,
        source_crs: str = "EPSG:25833",
        origin_height_m: float = 0.0,
    ) -> "LocalENUFrame":
        """Create a frame from an origin in the source projected CRS."""
        try:
            from pyproj import CRS, Transformer
        except ImportError as exc:
            raise ImportError("LocalENUFrame requires pyproj") from exc
        if not isfinite(float(easting_m)) or not isfinite(float(northing_m)):
            raise ValueError("Projected origin coordinates must be finite")
        transformer = Transformer.from_crs(
            CRS.from_user_input(source_crs), CRS.from_epsg(4326), always_xy=True
        )
        longitude, latitude = transformer.transform(
            float(easting_m), float(northing_m)
        )
        return cls(
            longitude,
            latitude,
            source_crs=source_crs,
            origin_height_m=origin_height_m,
        )

    @staticmethod
    def _scalar_or_array(value):
        array = np.asarray(value, dtype=float)
        return float(array) if array.ndim == 0 else array

    def geodetic_to_enu(self, longitude_deg, latitude_deg, height_m=0.0):
        """Transform WGS84 longitude/latitude/height into local ENU metres."""
        lon, lat, height = np.broadcast_arrays(
            np.asarray(longitude_deg, dtype=float),
            np.asarray(latitude_deg, dtype=float),
            np.asarray(height_m, dtype=float),
        )
        if not (
            np.all(np.isfinite(lon))
            and np.all(np.isfinite(lat))
            and np.all(np.isfinite(height))
        ):
            raise ValueError("Geodetic coordinates must be finite")
        x, y, z = self._geodetic_to_ecef.transform(lon, lat, height)
        dx = np.asarray(x) - self._origin_ecef[0]
        dy = np.asarray(y) - self._origin_ecef[1]
        dz = np.asarray(z) - self._origin_ecef[2]
        east = -self._sin_lon * dx + self._cos_lon * dy
        north = (
            -self._sin_lat * self._cos_lon * dx
            - self._sin_lat * self._sin_lon * dy
            + self._cos_lat * dz
        )
        up = (
            self._cos_lat * self._cos_lon * dx
            + self._cos_lat * self._sin_lon * dy
            + self._sin_lat * dz
        )
        return tuple(self._scalar_or_array(v) for v in (east, north, up))

    def projected_to_enu(self, easting_m, northing_m, height_m=0.0):
        """Transform source-CRS coordinates into local ENU metres."""
        lon, lat = self._source_to_geodetic.transform(easting_m, northing_m)
        return self.geodetic_to_enu(lon, lat, height_m)

    def enu_to_geodetic(self, east_m, north_m, up_m=0.0):
        """Transform local ENU metres to WGS84 longitude/latitude/height."""
        east, north, up = np.broadcast_arrays(
            np.asarray(east_m, dtype=float),
            np.asarray(north_m, dtype=float),
            np.asarray(up_m, dtype=float),
        )
        if not (
            np.all(np.isfinite(east))
            and np.all(np.isfinite(north))
            and np.all(np.isfinite(up))
        ):
            raise ValueError("ENU coordinates must be finite")
        dx = (
            -self._sin_lon * east
            - self._sin_lat * self._cos_lon * north
            + self._cos_lat * self._cos_lon * up
        )
        dy = (
            self._cos_lon * east
            - self._sin_lat * self._sin_lon * north
            + self._cos_lat * self._sin_lon * up
        )
        dz = self._cos_lat * north + self._sin_lat * up
        lon, lat, height = self._ecef_to_geodetic.transform(
            self._origin_ecef[0] + dx,
            self._origin_ecef[1] + dy,
            self._origin_ecef[2] + dz,
        )
        return tuple(self._scalar_or_array(v) for v in (lon, lat, height))

    def enu_to_projected(self, east_m, north_m, up_m=0.0):
        """Transform local ENU metres back to the source projected CRS."""
        lon, lat, _height = self.enu_to_geodetic(east_m, north_m, up_m)
        easting, northing = self._geodetic_to_source.transform(lon, lat)
        return self._scalar_or_array(easting), self._scalar_or_array(northing)

    def transform_geometry(self, geometry):
        """Transform a Shapely geometry from source CRS into local ENU."""
        try:
            import shapely
        except ImportError as exc:
            raise ImportError("Geometry transformation requires shapely") from exc

        if hasattr(shapely, "transform"):
            def _transform_xy(x, y):
                east, north, _up = self.projected_to_enu(x, y)
                return east, north

            return shapely.transform(
                geometry, _transform_xy, interleaved=False
            )

        from shapely.ops import transform

        def _transform_legacy(x, y, z=None):
            east, north, up = self.projected_to_enu(
                x, y, 0.0 if z is None else z
            )
            return (east, north) if z is None else (east, north, up)

        return transform(_transform_legacy, geometry)

    def projected_heading_to_enu(
        self,
        easting_m: float,
        northing_m: float,
        heading_clockwise_from_grid_north_rad: float,
        *,
        probe_distance_m: float = 100.0,
    ) -> float:
        """Convert grid-north clockwise heading into true local ENU heading."""
        if not isfinite(float(heading_clockwise_from_grid_north_rad)):
            raise ValueError("heading must be finite")
        if not isfinite(float(probe_distance_m)) or probe_distance_m <= 0:
            raise ValueError("probe_distance_m must be finite and positive")
        heading = float(heading_clockwise_from_grid_north_rad)
        e1 = float(easting_m) + sin(heading) * probe_distance_m
        n1 = float(northing_m) + cos(heading) * probe_distance_m
        e0_enu, n0_enu, _ = self.projected_to_enu(easting_m, northing_m)
        e1_enu, n1_enu, _ = self.projected_to_enu(e1, n1)
        return atan2(
            float(n1_enu) - float(n0_enu),
            float(e1_enu) - float(e0_enu),
        )
