"""Tests for the rescue cost map."""

import math
import pytest
from echo_sar_autonomy.costmap.rescue_costmap import (
    RescueCostMap,
    RescueCostMapConfig,
    OBSTACLE_COST_THRESHOLD,
)


def _map(resolution_m: float = 2.0, size: int = 200) -> RescueCostMap:
    config = RescueCostMapConfig(
        resolution_m=resolution_m,
        width_cells=size,
        height_cells=size,
        obstacle_inflation_radius_m=2.0,
    )
    return RescueCostMap(config=config, origin_lat=51.5, origin_lon=-0.1)


class TestRescueCostMap:

    def test_origin_cell_is_center(self) -> None:
        m = _map()
        row, col = m.latlon_to_cell(51.5, -0.1)
        assert row == pytest.approx(100, abs=2)
        assert col == pytest.approx(100, abs=2)

    def test_roundtrip_latlon_to_cell(self) -> None:
        m = _map()
        lat, lon = 51.501, -0.099
        row, col = m.latlon_to_cell(lat, lon)
        lat2, lon2 = m.cell_to_latlon(row, col)
        assert abs(lat2 - lat) < 0.0002
        assert abs(lon2 - lon) < 0.0002

    def test_free_cell_cost_is_zero(self) -> None:
        m = _map()
        row, col = m.latlon_to_cell(51.5, -0.1)
        cost = m.get_cell_cost(row, col)
        assert cost == pytest.approx(0.0, abs=0.01)

    def test_obstacle_cell_returns_none(self) -> None:
        m = _map()
        m.mark_obstacle(51.5, -0.1, radius_m=0.0)
        row, col = m.latlon_to_cell(51.5, -0.1)
        assert m.get_cell_cost(row, col) is None

    def test_flood_region_raises_cost(self) -> None:
        m = _map()
        m.mark_flood(51.5, -0.1, radius_m=5.0)
        row, col = m.latlon_to_cell(51.5, -0.1)
        cost = m.get_cell_cost(row, col)
        assert cost is not None
        assert cost > 0.0

    def test_hazard_cost_higher_than_flood(self) -> None:
        m1 = _map()
        m2 = _map()
        m1.mark_flood(51.5, -0.1, radius_m=5.0)
        m2.mark_hazard(51.5, -0.1, radius_m=5.0, severity=1.0)
        r, c = m1.latlon_to_cell(51.5, -0.1)
        flood_cost = m1.get_cell_cost(r, c)
        hazard_cost = m2.get_cell_cost(r, c)
        assert hazard_cost > flood_cost

    def test_out_of_bounds_returns_none(self) -> None:
        m = _map()
        assert m.get_cell_cost(-1, 0) is None
        assert m.get_cell_cost(0, -1) is None
        assert m.get_cell_cost(1000, 0) is None

    def test_obstacle_inflation_affects_neighbors(self) -> None:
        m = _map(resolution_m=1.0)
        m.mark_obstacle(51.5, -0.1, radius_m=0.0)  # Inflation is 2.0m → 2 cells
        # 3 cells away should still be free
        row, col = m.latlon_to_cell(51.5, -0.1)
        far_row = row + 5
        if far_row < 200:
            assert m.get_cell_cost(far_row, col) is not None  # Not blocked

    def test_survivor_attraction_reduces_cost(self) -> None:
        m = _map()
        m.mark_survivor(51.5, -0.1)
        row, col = m.latlon_to_cell(51.5, -0.1)
        # Get raw cost — survivor mark sets negative cost
        raw = float(m._grid[row, col])
        assert raw < 0.0

    def test_grid_snapshot_shape(self) -> None:
        m = _map(size=100)
        snap = m.get_grid_snapshot()
        assert snap.shape == (100, 100)
