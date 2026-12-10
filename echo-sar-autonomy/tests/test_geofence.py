"""Tests for the Geofence module."""

import pytest
from echo_sar_autonomy.safety.geofence import (
    Geofence,
    GeofenceConfig,
    GeofenceViolationType,
    NoFlyZone,
)


# Rectangular boundary polygon (~1km × 1km centred on origin)
BOUNDARY_LATS = [-0.0045, -0.0045, 0.0045, 0.0045]
BOUNDARY_LONS = [-0.0045, 0.0045, 0.0045, -0.0045]


class TestGeofence:

    def _geofence(self) -> Geofence:
        config = GeofenceConfig(
            max_distance_from_home_m=500.0,
            max_altitude_m=100.0,
        )
        g = Geofence(config=config, home_lat=0.0, home_lon=0.0)
        g.set_boundary(BOUNDARY_LATS, BOUNDARY_LONS)
        return g

    def test_position_inside_boundary_is_safe(self) -> None:
        g = self._geofence()
        violation = g.check(0.001, 0.001, 30.0)
        assert violation.violation_type == GeofenceViolationType.NONE

    def test_position_outside_boundary_violates(self) -> None:
        g = self._geofence()
        violation = g.check(1.0, 1.0, 30.0)  # Far outside boundary
        assert violation.violation_type in (
            GeofenceViolationType.BOUNDARY_BREACH,
            GeofenceViolationType.HOME_DISTANCE,
        )

    def test_altitude_ceiling_violated(self) -> None:
        g = self._geofence()
        violation = g.check(0.0, 0.0, 120.0)  # Above 100m ceiling
        assert violation.violation_type == GeofenceViolationType.ALTITUDE_CEILING

    def test_exactly_at_ceiling_is_safe(self) -> None:
        g = self._geofence()
        violation = g.check(0.0, 0.0, 100.0)
        assert violation.violation_type == GeofenceViolationType.NONE

    def test_home_distance_exceeded(self) -> None:
        config = GeofenceConfig(max_distance_from_home_m=100.0, max_altitude_m=200.0)
        g = Geofence(config=config, home_lat=0.0, home_lon=0.0)
        # ~157m from home
        violation = g.check(0.001, 0.001, 30.0)
        assert violation.violation_type == GeofenceViolationType.HOME_DISTANCE

    def test_no_fly_zone_violation(self) -> None:
        g = self._geofence()
        g.add_no_fly_zone(NoFlyZone(
            center_lat=0.0005,
            center_lon=0.0005,
            radius_m=200.0,
            description="Test NFZ",
        ))
        # Very close to the no-fly zone center
        violation = g.check(0.0005, 0.0005, 30.0)
        assert violation.violation_type == GeofenceViolationType.NO_FLY_ZONE

    def test_no_fly_zone_outside_radius_is_safe(self) -> None:
        g = self._geofence()
        g.add_no_fly_zone(NoFlyZone(
            center_lat=0.0, center_lon=0.0,
            radius_m=10.0,
            description="Small NFZ",
        ))
        # Far from the no-fly zone
        violation = g.check(0.001, 0.001, 30.0)
        assert violation.violation_type != GeofenceViolationType.NO_FLY_ZONE

    def test_invalid_boundary_polygon_ignored(self) -> None:
        """An invalid polygon should not cause a crash."""
        g = Geofence()
        g.set_boundary([0.0, 0.001], [0.0, 0.0])  # Only 2 points — invalid
        # Should not crash
        violation = g.check(0.0, 0.0, 30.0)
        assert violation is not None
