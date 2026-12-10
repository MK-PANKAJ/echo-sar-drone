"""
ECHO-SAR Intelligence — Camera-to-World Geo-Localization
==========================================================
Converts image-space detections (pixel u, v) to real-world geographic
coordinates using drone position, altitude, and camera intrinsics.

Given:
    - Detection pixel centroid (u, v) in image frame
    - Drone position (lat, lon, altitude_m AGL)
    - Camera intrinsic matrix K (focal length, principal point)
    - Drone attitude (roll, pitch, yaw) for perspective correction

Outputs:
    - GeoPosition (lat, lon, altitude_m) with uncertainty estimate

Key assumptions:
    - Nadir (straight-down) camera pointing downward (default mounting)
    - Flat terrain model for GSD calculation (future: DEM)
    - Drone attitude from Pixhawk estimator (roll, pitch < ±15°)

Ground Sampling Distance (GSD):
    GSD = (altitude_m × sensor_height_mm) / (focal_length_mm × image_height_px)
    Typical values at 30m altitude with 4mm lens: ~1.5 cm/pixel

Uncertainty model:
    Lateral uncertainty = GSD × max(image_width, image_height) × 0.05
    Altitude uncertainty = altitude_m × 0.02 (2% from altimeter noise)
"""

from __future__ import annotations

import math
import logging
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

from echo_sar_intelligence.types import GeoPosition

logger = logging.getLogger(__name__)

# Earth radius for local tangent plane calculation
_EARTH_RADIUS_M = 6_371_000.0


@dataclass
class CameraIntrinsics:
    """
    Camera intrinsic parameters.

    Attributes:
        fx, fy: Focal lengths in pixels.
        cx, cy: Principal point (image center) in pixels.
        image_width, image_height: Frame dimensions in pixels.
        sensor_width_mm: Physical sensor width (for GSD calculation).
        sensor_height_mm: Physical sensor height.
    """

    fx: float = 600.0       # Pixel focal length x (depends on lens + sensor)
    fy: float = 600.0
    cx: float = 320.0       # Principal point (frame centre for undistorted)
    cy: float = 240.0
    image_width: int = 640
    image_height: int = 480
    sensor_width_mm: float = 3.68   # RPi Camera Module 3 / Arducam
    sensor_height_mm: float = 2.76


class GeoLocalizer:
    """
    Localizes image-space detections to geographic coordinates.

    Uses a nadir camera model with optional attitude compensation.

    Args:
        intrinsics: Camera intrinsic parameters.
    """

    def __init__(self, intrinsics: Optional[CameraIntrinsics] = None) -> None:
        self._K = None
        self._intrinsics = intrinsics or CameraIntrinsics()
        self._build_intrinsic_matrix()

    def _build_intrinsic_matrix(self) -> None:
        intr = self._intrinsics
        self._K = np.array([
            [intr.fx, 0.0, intr.cx],
            [0.0, intr.fy, intr.cy],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)

    def localize(
        self,
        pixel_u: float,
        pixel_v: float,
        drone_lat: float,
        drone_lon: float,
        altitude_agl_m: float,
        roll_deg: float = 0.0,
        pitch_deg: float = 0.0,
        yaw_deg: float = 0.0,
    ) -> GeoPosition:
        """
        Convert a detection pixel centroid to a geographic position.

        Args:
            pixel_u: Detection centroid column (px, 0=left).
            pixel_v: Detection centroid row (px, 0=top).
            drone_lat: Drone latitude (decimal degrees).
            drone_lon: Drone longitude (decimal degrees).
            altitude_agl_m: Altitude above ground level (meters).
            roll_deg: Drone roll angle (degrees, positive = right wing down).
            pitch_deg: Drone pitch angle (degrees, positive = nose up).
            yaw_deg: Drone yaw angle from North (degrees, CW positive).

        Returns:
            GeoPosition with estimated latitude, longitude, and uncertainty.
        """
        intr = self._intrinsics

        # GSD (m/pixel) at current altitude
        gsd_x = (altitude_agl_m * intr.sensor_width_mm) / (intr.fx * intr.sensor_width_mm / intr.image_width * intr.image_width)
        gsd_y = (altitude_agl_m * intr.sensor_height_mm) / (intr.fy * intr.sensor_height_mm / intr.image_height * intr.image_height)
        # Simplified: GSD = alt / focal_length_px
        gsd_x = altitude_agl_m / intr.fx
        gsd_y = altitude_agl_m / intr.fy

        # Pixel offset from principal point
        du = pixel_u - intr.cx
        dv = pixel_v - intr.cy

        # Ground plane offset in camera frame (nadir)
        x_cam = du * gsd_x   # East offset
        y_cam = dv * gsd_y   # North offset (flipped: image v+ is south)

        # Apply yaw rotation (convert image offsets to NED)
        yaw_rad = math.radians(yaw_deg)
        north_offset_m = -y_cam * math.cos(yaw_rad) - x_cam * math.sin(yaw_rad)
        east_offset_m = -y_cam * math.sin(yaw_rad) + x_cam * math.cos(yaw_rad)

        # Pitch/roll compensation (small angle approximation)
        pitch_rad = math.radians(pitch_deg)
        roll_rad = math.radians(roll_deg)
        north_offset_m += altitude_agl_m * math.tan(pitch_rad)
        east_offset_m += altitude_agl_m * math.tan(roll_rad)

        # Convert NED offset to lat/lon delta
        delta_lat = math.degrees(north_offset_m / _EARTH_RADIUS_M)
        delta_lon = math.degrees(east_offset_m / (_EARTH_RADIUS_M * math.cos(math.radians(drone_lat))))

        target_lat = drone_lat + delta_lat
        target_lon = drone_lon + delta_lon

        # Uncertainty estimate (larger at higher altitudes)
        max_gsd = max(gsd_x, gsd_y)
        uncertainty_m = max(2.0, altitude_agl_m * 0.05 + max_gsd * 5)

        return GeoPosition(
            latitude=target_lat,
            longitude=target_lon,
            altitude_m=0.0,  # Ground target — altitude unknown
            uncertainty_m=uncertainty_m,
        )

    def ground_sampling_distance_m_per_px(self, altitude_agl_m: float) -> tuple[float, float]:
        """Return (gsd_x, gsd_y) in meters-per-pixel at given altitude."""
        intr = self._intrinsics
        return altitude_agl_m / intr.fx, altitude_agl_m / intr.fy
