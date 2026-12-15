"""WGS84 to UTM coordinate conversion and metric distance/vector calculations."""

from dataclasses import dataclass
import math
from typing import Optional, Tuple

import utm


EQUATOR_FALSE_NORTHING_M = 10_000_000.0


@dataclass(frozen=True)
class UTMCoordinate:
    """Metric UTM coordinate with zone and hemisphere metadata."""

    easting: float
    northing: float
    zone_number: int
    zone_letter: str


def validate_lat_lon(
    latitude: float,
    longitude: float,
    reject_null_island: bool = True,
) -> None:
    """Validate WGS84 latitude and longitude for UTM projection.

    Raises:
        ValueError: If coordinates are non-finite, out of WGS84/UTM bounds,
            or at (0.0, 0.0) when reject_null_island is True.
    """
    if not (math.isfinite(latitude) and math.isfinite(longitude)):
        raise ValueError(f'Coordinates must be finite numbers, got ({latitude}, {longitude})')
    if not (-90.0 <= latitude <= 90.0):
        raise ValueError(f'Latitude {latitude} out of valid range [-90.0, 90.0]')
    if not (-180.0 <= longitude <= 180.0):
        raise ValueError(f'Longitude {longitude} out of valid range [-180.0, 180.0]')
    if not (-80.0 <= latitude <= 84.0):
        raise ValueError(f'Latitude {latitude} outside UTM projection domain [-80.0, 84.0]')
    if reject_null_island and abs(latitude) < 1e-9 and abs(longitude) < 1e-9:
        raise ValueError('Coordinates (0.0, 0.0) rejected as uninitialized GPS fix')


class CoordinateConverter:
    """Converts WGS84 lat/lon into a consistent metric UTM/local-ENU coordinate frame."""

    def __init__(self, max_zone_span: int = 2) -> None:
        self._max_zone_span = max_zone_span
        self._origin_easting: Optional[float] = None
        self._origin_northing: Optional[float] = None
        self._origin_zone_number: Optional[int] = None
        self._origin_zone_letter: Optional[str] = None
        self._origin_latitude: Optional[float] = None

    @property
    def has_origin(self) -> bool:
        return self._origin_easting is not None

    @property
    def origin(self) -> Optional[UTMCoordinate]:
        if not self.has_origin:
            return None
        return UTMCoordinate(
            easting=self._origin_easting,
            northing=self._origin_northing,
            zone_number=self._origin_zone_number,
            zone_letter=self._origin_zone_letter,
        )

    def reset_origin(self) -> None:
        self._origin_easting = None
        self._origin_northing = None
        self._origin_zone_number = None
        self._origin_zone_letter = None
        self._origin_latitude = None

    def set_origin_from_latlon(self, latitude: float, longitude: float) -> UTMCoordinate:
        """Fix the local metric origin using a validated WGS84 coordinate."""
        coord = self.latlon_to_utm(latitude, longitude)
        self._origin_easting = coord.easting
        self._origin_northing = coord.northing
        self._origin_zone_number = coord.zone_number
        self._origin_zone_letter = coord.zone_letter
        self._origin_latitude = latitude
        return coord

    @staticmethod
    def latlon_to_utm(
        latitude: float,
        longitude: float,
        force_zone_number: Optional[int] = None,
        force_zone_letter: Optional[str] = None,
        reject_null_island: bool = True,
    ) -> UTMCoordinate:
        """Convert WGS84 (lat, lon) to UTM Easting/Northing in metres."""
        validate_lat_lon(latitude, longitude, reject_null_island=reject_null_island)
        easting, northing, zone_number, zone_letter = utm.from_latlon(
            latitude,
            longitude,
            force_zone_number=force_zone_number,
            force_zone_letter=force_zone_letter,
        )
        return UTMCoordinate(
            easting=float(easting),
            northing=float(northing),
            zone_number=int(zone_number),
            zone_letter=str(zone_letter),
        )

    def project_pair_consistent_utm(
        self,
        current_lat: float,
        current_lon: float,
        goal_lat: float,
        goal_lon: float,
    ) -> Tuple[UTMCoordinate, UTMCoordinate, bool]:
        """Project both current position and goal into a single shared UTM zone.

        Handles UTM zone boundaries (e.g. 78 deg E in India) and equator crossings
        explicitly so Easting/Northing differences remain metric and continuous.

        Returns:
            (current_utm, goal_utm_in_current_zone, boundary_crossed)
        """
        cur_utm = self.latlon_to_utm(current_lat, current_lon)
        goal_natural = self.latlon_to_utm(goal_lat, goal_lon)

        zone_diff = abs(cur_utm.zone_number - goal_natural.zone_number)
        wrapped_diff = min(zone_diff, 60 - zone_diff)
        if wrapped_diff > self._max_zone_span:
            raise ValueError(
                f'Current UTM zone ({cur_utm.zone_number}{cur_utm.zone_letter}) and goal '
                f'UTM zone ({goal_natural.zone_number}{goal_natural.zone_letter}) are '
                f'{wrapped_diff} zones apart (max allowed {self._max_zone_span})'
            )

        boundary_crossed = (
            cur_utm.zone_number != goal_natural.zone_number
            or cur_utm.zone_letter != goal_natural.zone_letter
        )

        if not boundary_crossed:
            return cur_utm, goal_natural, False

        # Re-project goal into the rover's current UTM zone so Easting/Northing are continuous
        goal_forced = self.latlon_to_utm(
            goal_lat,
            goal_lon,
            force_zone_number=cur_utm.zone_number,
            force_zone_letter=cur_utm.zone_letter,
        )

        northing = goal_forced.northing
        # utm.from_latlon adds 10,000,000 m false northing whenever latitude < 0.
        # Compensate explicitly if current and goal sit on opposite sides of the equator.
        if current_lat >= 0.0 and goal_lat < 0.0:
            northing -= EQUATOR_FALSE_NORTHING_M
        elif current_lat < 0.0 and goal_lat >= 0.0:
            northing += EQUATOR_FALSE_NORTHING_M

        goal_consistent = UTMCoordinate(
            easting=goal_forced.easting,
            northing=northing,
            zone_number=cur_utm.zone_number,
            zone_letter=cur_utm.zone_letter,
        )
        return cur_utm, goal_consistent, True

    def to_local_enu(self, latitude: float, longitude: float) -> Tuple[float, float]:
        """Convert WGS84 lat/lon to local ENU (x=East, y=North) metres relative to origin."""
        if not self.has_origin:
            self.set_origin_from_latlon(latitude, longitude)

        coord = self.latlon_to_utm(
            latitude,
            longitude,
            force_zone_number=self._origin_zone_number,
            force_zone_letter=self._origin_zone_letter,
        )
        northing = coord.northing
        if self._origin_latitude is not None:
            if self._origin_latitude >= 0.0 and latitude < 0.0:
                northing -= EQUATOR_FALSE_NORTHING_M
            elif self._origin_latitude < 0.0 and latitude >= 0.0:
                northing += EQUATOR_FALSE_NORTHING_M

        local_x = coord.easting - self._origin_easting
        local_y = northing - self._origin_northing
        return local_x, local_y

    @staticmethod
    def compute_vector_and_distance(
        xc: float, yc: float, xg: float, yg: float
    ) -> Tuple[float, float, float]:
        """Return (dx, dy, distance_m) from current (xc, yc) to goal (xg, yg) in metres."""
        dx = float(xg) - float(xc)
        dy = float(yg) - float(yc)
        distance = math.hypot(dx, dy)
        return dx, dy, distance
