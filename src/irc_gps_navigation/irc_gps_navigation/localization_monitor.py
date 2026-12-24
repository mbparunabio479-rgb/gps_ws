"""Localization health, RTK GPS quality, and Pixhawk IMU validity monitoring."""

from dataclasses import dataclass
from enum import IntEnum
import math
from typing import Optional

from irc_gps_navigation.coordinate_converter import validate_lat_lon
from irc_gps_navigation.heading_controller import quaternion_to_euler


class GpsQuality(IntEnum):
    """NMEA GGA fix quality codes."""

    UNKNOWN = -1
    NO_FIX = 0
    GPS_3D = 1
    DGPS = 2
    RTK_FIX = 4
    RTK_FLOAT = 5
    WAAS = 9


QUALITY_LABELS = {
    GpsQuality.UNKNOWN: 'UNKNOWN',
    GpsQuality.NO_FIX: 'NO_FIX',
    GpsQuality.GPS_3D: 'GPS_3D',
    GpsQuality.DGPS: 'DGPS',
    GpsQuality.RTK_FIX: 'RTK_FIX',
    GpsQuality.RTK_FLOAT: 'RTK_FLOAT',
    GpsQuality.WAAS: 'WAAS',
}

QUALITY_LEVEL_SETS = {
    'SINGLE_FIX': {
        GpsQuality.GPS_3D,
        GpsQuality.DGPS,
        GpsQuality.RTK_FLOAT,
        GpsQuality.RTK_FIX,
        GpsQuality.WAAS,
    },
    'SINGLE': {
        GpsQuality.GPS_3D,
        GpsQuality.DGPS,
        GpsQuality.RTK_FLOAT,
        GpsQuality.RTK_FIX,
        GpsQuality.WAAS,
    },
    'ANY_FIX': {
        GpsQuality.GPS_3D,
        GpsQuality.DGPS,
        GpsQuality.RTK_FLOAT,
        GpsQuality.RTK_FIX,
        GpsQuality.WAAS,
    },
    'DGPS': {GpsQuality.DGPS, GpsQuality.RTK_FLOAT, GpsQuality.RTK_FIX, GpsQuality.WAAS},
    'RTK_FLOAT': {GpsQuality.RTK_FLOAT, GpsQuality.RTK_FIX},
    'RTK_FIX': {GpsQuality.RTK_FIX},
}


@dataclass
class LocalizationParams:
    """Thresholds for GPS and IMU sensor validity."""

    position_update_timeout: float = 1.0
    imu_update_timeout: float = 0.5
    gga_quality_timeout: float = 2.0
    min_gps_quality: str = 'SINGLE_FIX'
    max_position_covariance: float = 0.0
    require_explicit_gga_for_rtk: bool = True


@dataclass
class GpsReading:
    """Latest GPS fix snapshot."""

    latitude: float
    longitude: float
    altitude: float
    navsat_status: int
    covariance_xx: float
    covariance_yy: float
    covariance_type: int
    stamp_sec: float


@dataclass
class ImuReading:
    """Latest Pixhawk IMU snapshot."""

    roll_rad: float
    pitch_rad: float
    raw_yaw_enu_rad: float
    yaw_rate_rad_s: float
    stamp_sec: float


@dataclass
class LocalizationHealth:
    """Aggregated localization status evaluated at current timestamp."""

    sensors_available: bool
    gps_valid: bool
    gps_quality_ok: bool
    imu_valid: bool
    gps_quality: GpsQuality
    gps_quality_label: str
    gps_age_sec: float
    imu_age_sec: float
    horizontal_cov_m2: float
    failure_reason: str = ''


class LocalizationMonitor:
    """Tracks GPS, RTK GGA quality, and Pixhawk IMU streams for freshness and quality."""

    def __init__(self, params: LocalizationParams) -> None:
        self.params = params
        self._latest_gps: Optional[GpsReading] = None
        self._latest_imu: Optional[ImuReading] = None
        self._latest_gga_quality: GpsQuality = GpsQuality.UNKNOWN
        self._latest_gga_stamp_sec: Optional[float] = None
        self._latest_satellites: int = 0
        self._latest_hdop: float = float('nan')
        self._latest_odom_speed_mps: float = 0.0
        self._latest_odom_stamp_sec: Optional[float] = None

    @property
    def latest_gps(self) -> Optional[GpsReading]:
        return self._latest_gps

    @property
    def latest_imu(self) -> Optional[ImuReading]:
        return self._latest_imu

    @property
    def latest_satellites(self) -> int:
        return self._latest_satellites

    @property
    def latest_hdop(self) -> float:
        return self._latest_hdop

    @property
    def latest_odom_speed_mps(self) -> float:
        return self._latest_odom_speed_mps

    def update_gps(
        self,
        latitude: float,
        longitude: float,
        altitude: float,
        navsat_status: int,
        covariance_xx: float,
        covariance_yy: float,
        covariance_type: int,
        stamp_sec: float,
    ) -> None:
        self._latest_gps = GpsReading(
            latitude=latitude,
            longitude=longitude,
            altitude=altitude,
            navsat_status=navsat_status,
            covariance_xx=covariance_xx,
            covariance_yy=covariance_yy,
            covariance_type=covariance_type,
            stamp_sec=stamp_sec,
        )

    def update_gga_quality(
        self,
        quality_code: int,
        stamp_sec: float,
        satellites: Optional[int] = None,
        hdop: Optional[float] = None,
    ) -> None:
        try:
            self._latest_gga_quality = GpsQuality(quality_code)
        except ValueError:
            self._latest_gga_quality = GpsQuality.UNKNOWN
        self._latest_gga_stamp_sec = stamp_sec
        if satellites is not None:
            self._latest_satellites = satellites
        if hdop is not None:
            self._latest_hdop = hdop

    def update_imu_quaternion(
        self,
        qx: float,
        qy: float,
        qz: float,
        qw: float,
        yaw_rate_rad_s: float,
        stamp_sec: float,
    ) -> None:
        roll, pitch, yaw = quaternion_to_euler(qx, qy, qz, qw)
        if not math.isfinite(yaw_rate_rad_s):
            yaw_rate_rad_s = 0.0
        self._latest_imu = ImuReading(
            roll_rad=roll,
            pitch_rad=pitch,
            raw_yaw_enu_rad=yaw,
            yaw_rate_rad_s=yaw_rate_rad_s,
            stamp_sec=stamp_sec,
        )

    def update_odometry_speed(self, vx: float, vy: float, stamp_sec: float) -> None:
        if math.isfinite(vx) and math.isfinite(vy):
            self._latest_odom_speed_mps = math.hypot(vx, vy)
            self._latest_odom_stamp_sec = stamp_sec

    def _effective_gps_quality(self, now_sec: float) -> GpsQuality:
        gga_fresh = (
            self._latest_gga_stamp_sec is not None
            and (now_sec - self._latest_gga_stamp_sec) <= self.params.gga_quality_timeout
        )
        if gga_fresh and self._latest_gga_quality != GpsQuality.UNKNOWN:
            return self._latest_gga_quality

        if self._latest_gps is None:
            return GpsQuality.UNKNOWN

        if self._latest_gps.navsat_status < 0:
            return GpsQuality.NO_FIX
        if self._latest_gps.navsat_status == 0:
            return GpsQuality.GPS_3D
        if self._latest_gps.navsat_status == 1:
            return GpsQuality.DGPS
        # NavSatStatus.STATUS_GBAS_FIX (2) cannot distinguish RTK_FIX from RTK_FLOAT/WAAS
        if self._latest_gps.navsat_status >= 2:
            if self.params.require_explicit_gga_for_rtk:
                return GpsQuality.UNKNOWN
            return GpsQuality.RTK_FLOAT
        return GpsQuality.UNKNOWN

    def evaluate(self, now_sec: float) -> LocalizationHealth:
        """Evaluate GPS, RTK quality, and Pixhawk IMU availability and validity."""
        reasons = []

        # 1. Evaluate IMU
        imu_valid = False
        imu_age = float('inf')
        if self._latest_imu is None:
            reasons.append('Pixhawk IMU not received')
        else:
            imu_age = max(0.0, now_sec - self._latest_imu.stamp_sec)
            if imu_age > self.params.imu_update_timeout:
                reasons.append(f'Pixhawk IMU stale ({imu_age:.2f}s > {self.params.imu_update_timeout:.2f}s)')
            elif not math.isfinite(self._latest_imu.raw_yaw_enu_rad):
                reasons.append('Pixhawk IMU yaw non-finite')
            else:
                imu_valid = True

        # 2. Evaluate GPS fix & coordinates
        gps_valid = False
        gps_age = float('inf')
        horiz_cov = float('inf')
        if self._latest_gps is None:
            reasons.append('GPS /fix not received')
        else:
            gps_age = max(0.0, now_sec - self._latest_gps.stamp_sec)
            horiz_cov = max(self._latest_gps.covariance_xx, self._latest_gps.covariance_yy)
            if gps_age > self.params.position_update_timeout:
                reasons.append(f'GPS fix stale ({gps_age:.2f}s > {self.params.position_update_timeout:.2f}s)')
            elif self._latest_gps.navsat_status < 0:
                reasons.append('GPS reports NO_FIX (status < 0)')
            else:
                try:
                    validate_lat_lon(self._latest_gps.latitude, self._latest_gps.longitude)
                    gps_valid = True
                except ValueError as exc:
                    reasons.append(f'Invalid GPS coordinates: {exc}')

        # 3. Evaluate GPS RTK quality & covariance
        quality = self._effective_gps_quality(now_sec)
        quality_label = QUALITY_LABELS.get(quality, 'UNKNOWN')
        required_key = self.params.min_gps_quality.upper()
        allowed_set = QUALITY_LEVEL_SETS.get(required_key, QUALITY_LEVEL_SETS['SINGLE_FIX'])

        gps_quality_ok = False
        if gps_valid:
            if quality not in allowed_set:
                reasons.append(
                    f'GPS quality {quality_label} below required {required_key}'
                )
            elif not math.isfinite(horiz_cov):
                reasons.append('GPS covariance is non-finite')
            elif (
                self.params.max_position_covariance > 0.0
                and horiz_cov > self.params.max_position_covariance
            ):
                reasons.append(
                    f'GPS covariance {horiz_cov:.4f} > max {self.params.max_position_covariance:.4f}'
                )
            else:
                gps_quality_ok = True

        sensors_available = (self._latest_gps is not None) and (self._latest_imu is not None)
        return LocalizationHealth(
            sensors_available=sensors_available,
            gps_valid=gps_valid,
            gps_quality_ok=gps_quality_ok,
            imu_valid=imu_valid,
            gps_quality=quality,
            gps_quality_label=quality_label,
            gps_age_sec=gps_age,
            imu_age_sec=imu_age,
            horizontal_cov_m2=horiz_cov,
            failure_reason='; '.join(reasons),
        )
