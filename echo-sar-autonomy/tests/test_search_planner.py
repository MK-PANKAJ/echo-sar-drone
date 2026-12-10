"""Tests for the Coverage Search Planner."""

import math
import pytest
from echo_sar_autonomy.planning.coverage.search_planner import (
    CoveragePlanner,
    SearchPattern,
    SearchPlannerConfig,
    Waypoint,
)


# A simple rectangular search area (~100m × 100m)
AREA_LATS = [0.0, 0.0009, 0.0009, 0.0]
AREA_LONS = [0.0, 0.0, 0.0009, 0.0009]
START_LAT = 0.00045
START_LON = 0.00045


class TestCoveragePlanner:

    def test_boustrophedon_returns_waypoints(self) -> None:
        config = SearchPlannerConfig(
            pattern=SearchPattern.BOUSTROPHEDON,
            strip_spacing_m=20.0,
            altitude_m=30.0,
        )
        planner = CoveragePlanner(config)
        waypoints = planner.plan(AREA_LATS, AREA_LONS, START_LAT, START_LON)
        assert len(waypoints) > 0, "Boustrophedon plan should produce waypoints"

    def test_boustrophedon_altitude_is_correct(self) -> None:
        config = SearchPlannerConfig(altitude_m=25.0)
        planner = CoveragePlanner(config)
        waypoints = planner.plan(AREA_LATS, AREA_LONS, START_LAT, START_LON)
        for wp in waypoints:
            assert abs(wp.altitude_m - 25.0) < 0.01

    def test_spiral_returns_waypoints(self) -> None:
        config = SearchPlannerConfig(pattern=SearchPattern.SPIRAL_INWARD, strip_spacing_m=20.0)
        planner = CoveragePlanner(config)
        waypoints = planner.plan(AREA_LATS, AREA_LONS, START_LAT, START_LON)
        assert len(waypoints) > 0

    def test_expanding_square_returns_waypoints(self) -> None:
        config = SearchPlannerConfig(
            pattern=SearchPattern.EXPANDING_SQUARE,
            strip_spacing_m=15.0,
            max_waypoints=50,
        )
        planner = CoveragePlanner(config)
        waypoints = planner.plan(AREA_LATS, AREA_LONS, START_LAT, START_LON)
        assert len(waypoints) <= 50

    def test_max_waypoints_respected(self) -> None:
        config = SearchPlannerConfig(
            pattern=SearchPattern.BOUSTROPHEDON,
            strip_spacing_m=2.0,
            max_waypoints=20,
        )
        planner = CoveragePlanner(config)
        waypoints = planner.plan(AREA_LATS, AREA_LONS, START_LAT, START_LON)
        assert len(waypoints) <= 20

    def test_invalid_polygon_returns_empty(self) -> None:
        planner = CoveragePlanner()
        # Only 2 points — invalid polygon
        waypoints = planner.plan([0.0, 0.001], [0.0, 0.0], 0.0, 0.0)
        assert waypoints == []

    def test_mismatched_polygon_returns_empty(self) -> None:
        planner = CoveragePlanner()
        waypoints = planner.plan([0.0, 0.001, 0.001], [0.0, 0.0], 0.0, 0.0)
        assert waypoints == []

    def test_waypoints_have_valid_fields(self) -> None:
        planner = CoveragePlanner()
        waypoints = planner.plan(AREA_LATS, AREA_LONS, START_LAT, START_LON)
        for wp in waypoints:
            assert isinstance(wp, Waypoint)
            assert -90 <= wp.latitude <= 90
            assert -180 <= wp.longitude <= 180
            assert wp.altitude_m > 0
            assert wp.speed_ms > 0
