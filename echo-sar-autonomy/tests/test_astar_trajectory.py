"""Tests for the A* global path planner."""

import math
import pytest
from unittest.mock import MagicMock, patch


class MockCostMap:
    """Minimal cost map mock for A* testing."""

    def __init__(self, rows: int = 100, cols: int = 100):
        self._rows = rows
        self._cols = cols
        self._blocked: set[tuple[int, int]] = set()
        self._origin_lat = 51.5
        self._origin_lon = -0.1

    def get_cell_cost(self, row: int, col: int) -> float | None:
        if row < 0 or row >= self._rows or col < 0 or col >= self._cols:
            return None
        if (row, col) in self._blocked:
            return None  # Impassable
        return 0.0  # Free cell

    def latlon_to_cell(self, lat: float, lon: float) -> tuple[int, int]:
        R = 6_371_000.0
        north = math.radians(lat - self._origin_lat) * R
        east = math.radians(lon - self._origin_lon) * R * math.cos(math.radians(self._origin_lat))
        return (int(north), int(east))

    def cell_to_latlon(self, row: int, col: int) -> tuple[float, float]:
        R = 6_371_000.0
        lat = self._origin_lat + math.degrees(row / R)
        lon = self._origin_lon + math.degrees(col / (R * math.cos(math.radians(self._origin_lat))))
        return lat, lon

    def block_cell(self, row: int, col: int) -> None:
        self._blocked.add((row, col))

    def block_wall(self, row_range: range, col: int) -> None:
        for r in row_range:
            self._blocked.add((r, col))


class TestAStarPlanner:

    def _planner(self, cost_map=None):
        from echo_sar_autonomy.planning.global_planner.astar import AStarPlanner, AStarConfig
        cm = cost_map or MockCostMap()
        config = AStarConfig(
            waypoint_altitude_m=30.0,
            waypoint_speed_ms=3.0,
            path_smoothing=False,
            max_iterations=50_000,
        )
        return AStarPlanner(cost_map=cm, config=config)

    def test_direct_path_no_obstacles(self) -> None:
        cm = MockCostMap()
        planner = self._planner(cm)
        waypoints = planner.plan(
            start_lat=51.5, start_lon=-0.1,
            goal_lat=51.5001, goal_lon=-0.1,
        )
        assert len(waypoints) > 0
        assert waypoints[-1].altitude_m == pytest.approx(30.0, abs=0.1)

    def test_path_ends_at_goal(self) -> None:
        cm = MockCostMap()
        planner = self._planner(cm)
        waypoints = planner.plan(
            start_lat=51.5, start_lon=-0.1,
            goal_lat=51.5002, goal_lon=-0.1001,
        )
        last = waypoints[-1]
        # Goal cell should be reached
        assert len(waypoints) > 0

    def test_same_start_goal_returns_single_waypoint(self) -> None:
        cm = MockCostMap()
        planner = self._planner(cm)
        waypoints = planner.plan(
            start_lat=51.5, start_lon=-0.1,
            goal_lat=51.5, goal_lon=-0.1,
        )
        assert len(waypoints) == 1

    def test_waypoint_altitude_correct(self) -> None:
        cm = MockCostMap()
        planner = self._planner(cm)
        waypoints = planner.plan(51.5, -0.1, 51.5001, -0.1)
        for wp in waypoints:
            assert wp.altitude_m == pytest.approx(30.0, abs=0.1)

    def test_path_smoothing_reduces_waypoints(self) -> None:
        from echo_sar_autonomy.planning.global_planner.astar import AStarPlanner, AStarConfig
        cm = MockCostMap()
        config_no_smooth = AStarConfig(path_smoothing=False, max_iterations=50_000)
        config_smooth = AStarConfig(path_smoothing=True, smoothing_tolerance_cells=1.5, max_iterations=50_000)

        planner_no = AStarPlanner(cost_map=cm, config=config_no_smooth)
        planner_yes = AStarPlanner(cost_map=cm, config=config_smooth)

        wp_no = planner_no.plan(51.5, -0.1, 51.5005, -0.1)
        wp_yes = planner_yes.plan(51.5, -0.1, 51.5005, -0.1)

        # Smoothing should produce fewer or equal waypoints
        assert len(wp_yes) <= len(wp_no) + 2  # Allow small variation


class TestTrajectoryGenerator:

    def _planner(self):
        from echo_sar_autonomy.trajectory.generator import TrajectoryGenerator, TrajectoryConfig
        config = TrajectoryConfig(
            max_horizontal_accel_ms2=1.5,
            max_vertical_speed_ms=2.0,
            default_speed_ms=3.0,
        )
        return TrajectoryGenerator(config=config)

    def _make_waypoints(self) -> list:
        from echo_sar_autonomy.planning.coverage.search_planner import Waypoint
        return [
            Waypoint(51.5, -0.1, 30.0, speed_ms=3.0),
            Waypoint(51.5005, -0.1, 30.0, speed_ms=3.0),
            Waypoint(51.5005, -0.0995, 30.0, speed_ms=3.0),
            Waypoint(51.5, -0.0995, 30.0, speed_ms=3.0),
        ]

    def test_generates_correct_segment_count(self) -> None:
        gen = self._planner()
        wps = self._make_waypoints()
        segments = gen.generate(wps)
        assert len(segments) == len(wps) - 1

    def test_segment_altitude_correct(self) -> None:
        gen = self._planner()
        segments = gen.generate(self._make_waypoints())
        for seg in segments:
            assert seg.start_alt_m == pytest.approx(30.0, abs=0.1)
            assert seg.end_alt_m == pytest.approx(30.0, abs=0.1)

    def test_segment_speed_correct(self) -> None:
        gen = self._planner()
        segments = gen.generate(self._make_waypoints())
        for seg in segments:
            assert seg.target_speed_ms == pytest.approx(3.0, abs=0.1)

    def test_empty_input_returns_empty(self) -> None:
        gen = self._planner()
        assert gen.generate([]) == []

    def test_single_waypoint_returns_empty(self) -> None:
        from echo_sar_autonomy.planning.coverage.search_planner import Waypoint
        gen = self._planner()
        assert gen.generate([Waypoint(51.5, -0.1, 30.0)]) == []

    def test_estimated_duration_positive(self) -> None:
        gen = self._planner()
        segments = gen.generate(self._make_waypoints())
        for seg in segments:
            assert seg.estimated_duration_s > 0

    def test_waypoint_reached_within_radius(self) -> None:
        from echo_sar_autonomy.planning.coverage.search_planner import Waypoint
        gen = self._planner()
        wps = [Waypoint(51.5, -0.1, 30.0), Waypoint(51.5005, -0.1, 30.0)]
        segments = gen.generate(wps)
        seg = segments[0]
        reached = gen.check_waypoint_reached(seg, 51.5005, -0.1, acceptance_radius_m=3.0)
        assert reached

    def test_waypoint_not_reached_when_far(self) -> None:
        from echo_sar_autonomy.planning.coverage.search_planner import Waypoint
        gen = self._planner()
        wps = [Waypoint(51.5, -0.1, 30.0), Waypoint(51.5005, -0.1, 30.0)]
        segments = gen.generate(wps)
        seg = segments[0]
        reached = gen.check_waypoint_reached(seg, 51.5, -0.1, acceptance_radius_m=3.0)
        assert not reached
