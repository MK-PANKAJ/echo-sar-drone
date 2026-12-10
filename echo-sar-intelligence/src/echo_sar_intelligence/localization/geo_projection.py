"""
ECHO-SAR Intelligence — Geo-Localization
=========================================
Converts 2D image-plane detections into 3D geographic coordinates.

Pipeline:
    Pixel (u, v) in image
        → Pixel-to-ray (camera intrinsics)
        → Ray in camera frame
        → Ray in body frame (camera extrinsics)
        → Ray in world frame (drone pose)
        → Ground/terrain intersection
        → Geographic position (lat, lon, alt)
        → Uncertainty estimation

Key inputs:
    - Camera intrinsics (focal length, principal point, distortion coefficients)
    - Camera-to-body transform (extrinsic calibration)
    - Drone pose (position + orientation from state estimator)
    - Ground model (flat earth or terrain data where available)

IMPORTANT:
    - High-uncertainty detections should trigger additional investigation,
      NOT immediate mission commitment.
    - All outputs must include position_uncertainty_m.
    - Camera intrinsics must be calibrated — do not use default/assumed values.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

from echo_sar_intelligence.types import GeoPosition

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Camera Intrinsics
# ---------------------------------------------------------------------------


@dataclass
class CameraIntrinsics:
    """
    Calibrated camera intrinsic parameters.

    Obtain these from camera calibration (e.g., OpenCV's calibrateCamera).
    Do NOT use assumed or default values in production.

    Attributes:
        fx: Focal length in pixels (x-axis).
        fy: Focal length in pixels (y-axis).
        cx: Principal point x-coordinate (pixels).
        cy: Principal point y-coordinate (pixels).
        k1, k2, p1, p2, k3: Distortion coefficients.
        width: Image width in pixels.
        height: Image height in pixels.
    """

    fx: float
    fy: float
    cx: float
    cy: float
    k1: float = 0.0
    k2: float = 0.0
    p1: float = 0.0
    p2: float = 0.0
    k3: float = 0.0
    width: int = 0
    height: int = 0

    def camera_matrix(self) -> np.ndarray:
        """Return the 3×3 camera matrix K."""
        return np.array([
            [self.fx, 0.0, self.cx],
            [0.0, self.fy, self.cy],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)

    def distortion_coefficients(self) -> np.ndarray:
        """Return the distortion coefficient vector for OpenCV."""
        return np.array([self.k1, self.k2, self.p1, self.p2, self.k3], dtype=np.float64)


# ---------------------------------------------------------------------------
# Drone Pose
# ---------------------------------------------------------------------------


@dataclass
class DronePose:
    """
    Current drone pose from the state estimator.

    Attributes:
        latitude: Decimal degrees (WGS84).
        longitude: Decimal degrees (WGS84).
        altitude_m: Altitude above sea level in meters.
        roll_rad: Roll angle in radians.
        pitch_rad: Pitch angle in radians.
        yaw_rad: Yaw angle in radians (heading from North, clockwise).
        timestamp_ns: Pose timestamp in nanoseconds.
    """

    latitude: float
    longitude: float
    altitude_m: float
    roll_rad: float
    pitch_rad: float
    yaw_rad: float
    timestamp_ns: int


# ---------------------------------------------------------------------------
# Geo-Localizer
# ---------------------------------------------------------------------------


class GeoLocalizer:
    """
    Projects image-plane detections to geographic coordinates.

    Uses a flat-earth ground model by default. Pass terrain_altitude_m
    per-call to use local terrain height data where available.

    Args:
        intrinsics: Calibrated camera intrinsic parameters.
        camera_to_body_transform: 4×4 homogeneous transform from camera
            frame to drone body frame. Must be from extrinsic calibration.
    """

    def __init__(
        self,
        intrinsics: CameraIntrinsics,
        camera_to_body_transform: Optional[np.ndarray] = None,
    ) -> None:
        self._intrinsics = intrinsics
        self._K_inv = np.linalg.inv(intrinsics.camera_matrix())

        # Default: camera aligned with body (no rotation/translation)
        if camera_to_body_transform is None:
            self._T_cam_to_body = np.eye(4, dtype=np.float64)
            logger.warning(
                "No camera-to-body transform provided. Using identity. "
                "This is only acceptable in simulation."
            )
        else:
            self._T_cam_to_body = camera_to_body_transform

    def localize(
        self,
        pixel_u: float,
        pixel_v: float,
        drone_pose: DronePose,
        terrain_altitude_m: Optional[float] = None,
    ) -> Optional[GeoPosition]:
        """
        Project a pixel coordinate to a geographic position on the ground.

        Args:
            pixel_u: Pixel x-coordinate (column).
            pixel_v: Pixel y-coordinate (row).
            drone_pose: Current drone pose from the state estimator.
            terrain_altitude_m: Ground elevation at the expected intersection.
                If None, assumes a flat ground at altitude_m=0.

        Returns:
            GeoPosition with latitude, longitude, altitude, and uncertainty,
            or None if the ray does not intersect the ground plane.
        """
        # Step 1: Pixel → normalized ray in camera frame
        p_image = np.array([pixel_u, pixel_v, 1.0], dtype=np.float64)
        ray_cam = self._K_inv @ p_image
        ray_cam = ray_cam / np.linalg.norm(ray_cam)

        # Step 2: Camera frame → body frame
        ray_body = self._T_cam_to_body[:3, :3] @ ray_cam

        # Step 3: Body frame → world (NED) frame via drone attitude
        R_body_to_world = self._rotation_matrix(
            drone_pose.roll_rad,
            drone_pose.pitch_rad,
            drone_pose.yaw_rad,
        )
        ray_world = R_body_to_world @ ray_body

        # Step 4: Ray-ground intersection
        # Ground plane: z_world = terrain_altitude_m (or 0 if unknown)
        ground_alt = terrain_altitude_m if terrain_altitude_m is not None else 0.0
        drone_alt = drone_pose.altitude_m

        height_above_ground = drone_alt - ground_alt
        if height_above_ground <= 0:
            logger.warning("Drone altitude is at or below ground level. Cannot geo-localize.")
            return None

        # ray_world[2] is the downward component (NED: z is down)
        if ray_world[2] <= 0:
            logger.debug("Ray does not intersect ground (pointing upward).")
            return None

        # Scale factor to reach ground
        t = height_above_ground / ray_world[2]

        # Intersection point in meters (North, East offsets from drone)
        north_offset_m = ray_world[0] * t
        east_offset_m = ray_world[1] * t

        # Step 5: Convert metric offsets to lat/lon
        lat, lon = self._offset_to_latlon(
            ref_lat=drone_pose.latitude,
            ref_lon=drone_pose.longitude,
            north_m=north_offset_m,
            east_m=east_offset_m,
        )

        # Step 6: Uncertainty estimation
        # Uncertainty grows with altitude, attitude uncertainty, and pixel position
        uncertainty_m = self._estimate_uncertainty(
            height_above_ground=height_above_ground,
            pixel_u=pixel_u,
            pixel_v=pixel_v,
        )

        return GeoPosition(
            latitude=lat,
            longitude=lon,
            altitude_m=ground_alt,
            uncertainty_m=uncertainty_m,
        )

    @staticmethod
    def _rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
        """
        Compute rotation matrix from body to world (NED) frame
        using ZYX Euler angles (yaw-pitch-roll).
        """
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)

        return np.array([
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp,     cp * sr,                cp * cr],
        ], dtype=np.float64)

    @staticmethod
    def _offset_to_latlon(
        ref_lat: float,
        ref_lon: float,
        north_m: float,
        east_m: float,
    ) -> tuple[float, float]:
        """Convert metric NED offsets from a reference point to lat/lon."""
        earth_radius_m = 6_371_000.0
        dlat = north_m / earth_radius_m
        dlon = east_m / (earth_radius_m * math.cos(math.radians(ref_lat)))
        return ref_lat + math.degrees(dlat), ref_lon + math.degrees(dlon)

    def _estimate_uncertainty(
        self,
        height_above_ground: float,
        pixel_u: float,
        pixel_v: float,
    ) -> float:
        """
        Estimate localization uncertainty in meters.

        Uncertainty grows with: altitude (projection magnification),
        angular offset from nadir (edge pixels have higher uncertainty),
        and implicit attitude/calibration errors.

        Returns uncertainty radius in meters (1-sigma).
        """
        # Base uncertainty from altitude and focal length
        pixel_size_m = height_above_ground / self._intrinsics.fy
        base_uncertainty_m = pixel_size_m * 3.0  # 3-pixel base error

        # Additional uncertainty for off-nadir pixels
        cx, cy = self._intrinsics.cx, self._intrinsics.cy
        pixel_offset = math.sqrt((pixel_u - cx) ** 2 + (pixel_v - cy) ** 2)
        max_offset = math.sqrt(cx**2 + cy**2)
        off_nadir_factor = 1.0 + 2.0 * (pixel_offset / max(max_offset, 1.0))

        return base_uncertainty_m * off_nadir_factor
