"""Tests for the camera-to-world geo-localizer."""

import math
import pytest
from echo_sar_intelligence.localization.geo_localizer import (
    CameraIntrinsics,
    GeoLocalizer,
)


class TestGeoLocalizer:

    def _localizer(self, fx: float = 600.0, fy: float = 600.0,
                   cx: float = 320.0, cy: float = 240.0) -> GeoLocalizer:
        intr = CameraIntrinsics(fx=fx, fy=fy, cx=cx, cy=cy, image_width=640, image_height=480)
        return GeoLocalizer(intrinsics=intr)

    def test_principal_point_returns_nadir(self) -> None:
        """A detection at the principal point should map to directly below the drone."""
        gl = self._localizer()
        pos = gl.localize(
            pixel_u=320.0, pixel_v=240.0,   # Exactly at cx, cy
            drone_lat=51.5, drone_lon=-0.1,
            altitude_agl_m=30.0,
            yaw_deg=0.0,
        )
        # Should be very close to drone position
        assert abs(pos.latitude - 51.5) < 0.001
        assert abs(pos.longitude - (-0.1)) < 0.001

    def test_offset_right_maps_east(self) -> None:
        """Pixel to the right of principal point (east) at yaw=0 → east offset."""
        gl = self._localizer()
        pos = gl.localize(
            pixel_u=400.0, pixel_v=240.0,  # 80px right of centre
            drone_lat=51.5, drone_lon=-0.1,
            altitude_agl_m=30.0,
            yaw_deg=0.0,
        )
        # East → positive longitude delta
        assert pos.longitude > -0.1

    def test_uncertainty_increases_with_altitude(self) -> None:
        gl = self._localizer()
        pos_low = gl.localize(320, 240, 51.5, -0.1, altitude_agl_m=10.0)
        pos_high = gl.localize(320, 240, 51.5, -0.1, altitude_agl_m=60.0)
        assert pos_high.uncertainty_m > pos_low.uncertainty_m

    def test_uncertainty_positive(self) -> None:
        gl = self._localizer()
        pos = gl.localize(320, 240, 51.5, -0.1, altitude_agl_m=30.0)
        assert pos.uncertainty_m > 0.0

    def test_yaw_rotates_offset(self) -> None:
        """Pixel right of centre at yaw=90° should map to south, not east."""
        gl = self._localizer()
        pos_yaw0 = gl.localize(400, 240, 51.5, -0.1, 30.0, yaw_deg=0.0)
        pos_yaw90 = gl.localize(400, 240, 51.5, -0.1, 30.0, yaw_deg=90.0)
        # At yaw=0: east offset → lon increases
        # At yaw=90: same pixel maps to south → lat decreases
        assert pos_yaw0.longitude > -0.1
        assert pos_yaw90.latitude < 51.5

    def test_gsd_increases_with_altitude(self) -> None:
        gl = self._localizer()
        gsd_low_x, gsd_low_y = gl.ground_sampling_distance_m_per_px(10.0)
        gsd_high_x, gsd_high_y = gl.ground_sampling_distance_m_per_px(50.0)
        assert gsd_high_x > gsd_low_x
        assert gsd_high_y > gsd_low_y
