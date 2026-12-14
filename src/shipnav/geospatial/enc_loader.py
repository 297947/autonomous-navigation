"""Adapter around the pinned seacharts ENC reader."""

from __future__ import annotations

from contextlib import contextmanager
from dataclasses import dataclass
from math import isfinite
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import RLock
from typing import Any


_CACHE_REDIRECT_LOCK = RLock()


@dataclass(frozen=True)
class ENCSourceConfig:
    """Input extent and chart settings for a single seacharts load."""

    dataset_path: Path
    origin_easting_m: float
    origin_northing_m: float
    size_east_m: float
    size_north_m: float
    utm_zone: int = 33
    source_crs: str = "EPSG:25833"
    depth_bins_m: tuple[int, ...] = (10,)

    def __post_init__(self) -> None:
        object.__setattr__(self, "dataset_path", Path(self.dataset_path))
        depths = tuple(self.depth_bins_m)
        if not depths or any(
            not isinstance(depth, int) or isinstance(depth, bool) or depth < 0
            for depth in depths
        ):
            raise ValueError("Depth bins must be non-negative integer metres")
        object.__setattr__(self, "depth_bins_m", tuple(sorted(set(depths))))
        values = (
            self.origin_easting_m,
            self.origin_northing_m,
            self.size_east_m,
            self.size_north_m,
        )
        if not all(isfinite(float(value)) for value in values):
            raise ValueError("ENC extent coordinates must be finite")
        if self.size_east_m <= 0 or self.size_north_m <= 0:
            raise ValueError("ENC window dimensions must be positive")
        if self.utm_zone != 33 or self.source_crs.upper() != "EPSG:25833":
            raise ValueError(
                "Pinned seacharts output is hard-coded to EPSG:25833; "
                "only UTM zone 33 / EPSG:25833 is supported"
            )


@dataclass(frozen=True)
class ENCChartData:
    """In-memory chart geometries returned by the upstream ENC reader."""

    land_geometry: Any
    shore_geometry: Any
    seabed_by_depth: dict[int, Any]
    dataset_path: Path
    source_crs: str
    utm_zone: int
    origin_utm_m: tuple[float, float]
    size_m: tuple[float, float]


@contextmanager
def _redirect_seacharts_cache(cache_root: Path):
    """Keep upstream shapefile/cache writes out of site-packages and the repo."""
    import seacharts.utils.paths as paths

    root = Path(cache_root)
    names = (
        "root",
        "data",
        "external",
        "shapefiles",
        "vessels",
        "hazards",
        "dynamic",
        "static",
        "paths",
        "path1",
        "path2",
        "reports",
        "frames_dir",
        "simulation",
        "frame_files",
    )
    with _CACHE_REDIRECT_LOCK:
        previous = {name: getattr(paths, name) for name in names}
        paths.root = root
        paths.data = root / "data"
        paths.external = paths.data / "external"
        paths.shapefiles = paths.data / "shapefiles"
        paths.vessels = paths.data / "vessels.csv"
        paths.hazards = paths.data / "hazards"
        paths.dynamic = paths.hazards / "dynamic.csv"
        paths.static = paths.hazards / "static.csv"
        paths.paths = paths.data / "paths"
        paths.path1 = paths.paths / "path1.csv"
        paths.path2 = paths.paths / "path2.csv"
        paths.reports = root / "reports"
        paths.frames_dir = paths.reports / "frames"
        paths.simulation = paths.reports / "simulation.gif"
        paths.frame_files = paths.frames_dir / "frame_*.png"
        try:
            yield
        finally:
            for name, value in previous.items():
                setattr(paths, name, value)


def _validate_file_crs(dataset_path: Path, expected_crs: str) -> None:
    """Check that spatial FileGDB layers match the CRS written by seacharts."""
    try:
        import fiona
        from pyproj import CRS
    except ImportError as exc:
        raise ImportError("ENC loading requires Fiona and pyproj") from exc

    layer_names = fiona.listlayers(str(dataset_path))
    if not layer_names:
        raise ValueError(f"No layers found in ENC dataset: {dataset_path}")
    expected = CRS.from_user_input(expected_crs)
    spatial_layers = 0
    for layer_name in layer_names:
        with fiona.open(str(dataset_path), layer=layer_name) as source:
            geometry_type = source.schema.get("geometry")
            if geometry_type is None or str(geometry_type).lower() == "none":
                continue
            spatial_layers += 1
            crs_value = source.crs_wkt or source.crs
            if not crs_value:
                raise ValueError(f"Spatial ENC layer {layer_name!r} has no CRS")
            actual = CRS.from_user_input(crs_value)
            if not actual.equals(expected):
                raise ValueError(
                    f"ENC layer {layer_name!r} uses {actual.to_string()}, "
                    f"expected {expected.to_string()}"
                )
    if spatial_layers == 0:
        raise ValueError(f"No spatial layers found in ENC dataset: {dataset_path}")


def load_seacharts_enc(config: ENCSourceConfig) -> ENCChartData:
    """Load real chart geometries through seacharts; apply project buffers later."""
    dataset_path = config.dataset_path.expanduser().resolve()
    if not dataset_path.exists():
        raise FileNotFoundError(f"ENC dataset does not exist: {dataset_path}")
    _validate_file_crs(dataset_path, config.source_crs)

    try:
        from shapely.geometry import GeometryCollection
    except ImportError as exc:
        raise ImportError("ENC loading requires shapely") from exc

    with TemporaryDirectory(prefix="shipnav-seacharts-") as temporary_cache:
        with _redirect_seacharts_cache(Path(temporary_cache)):
            from seacharts.enc import ENC

            enc = ENC(
                utm_zone=config.utm_zone,
                size=[config.size_east_m, config.size_north_m],
                origin=[config.origin_easting_m, config.origin_northing_m],
                layers=["seabed", "land", "shore"],
                depths=list(config.depth_bins_m),
                files=[str(dataset_path)],
                new_data=True,
                raw_data=False,
                buffer=0,
                tolerance=0,
                verbose=False,
            )
            land_geometry = getattr(getattr(enc, "land", None), "geometry", None)
            shore_geometry = getattr(getattr(enc, "shore", None), "geometry", None)
            if land_geometry is None:
                land_geometry = GeometryCollection()
            if shore_geometry is None:
                shore_geometry = GeometryCollection()

            seabed_layers = getattr(enc, "seabed", None)
            if not isinstance(seabed_layers, dict):
                raise TypeError("seacharts ENC.seabed did not return a depth mapping")
            seabed_by_depth: dict[int, Any] = {}
            for depth in config.depth_bins_m:
                layer = seabed_layers.get(depth)
                geometry = getattr(layer, "geometry", None)
                if geometry is None or geometry.is_empty:
                    raise ValueError(
                        f"seacharts returned no seabed geometry for depth bin {depth} m"
                    )
                seabed_by_depth[depth] = geometry

    return ENCChartData(
        land_geometry=land_geometry,
        shore_geometry=shore_geometry,
        seabed_by_depth=seabed_by_depth,
        dataset_path=dataset_path,
        source_crs=config.source_crs,
        utm_zone=config.utm_zone,
        origin_utm_m=(config.origin_easting_m, config.origin_northing_m),
        size_m=(config.size_east_m, config.size_north_m),
    )
