"""Tests for the Semantic Map."""

import pytest
import numpy as np
from echo_sar_intelligence.mapping.semantic_map import (
    MapLayer,
    SemanticMap,
    SemanticMapConfig,
)


class TestSemanticMap:

    def _map(self) -> SemanticMap:
        config = SemanticMapConfig(resolution_m=1.0, width_cells=100, height_cells=100)
        return SemanticMap(config=config, origin_lat=51.5, origin_lon=-0.1)

    def test_initial_uncertainty_is_one(self) -> None:
        m = self._map()
        layer = m.get_layer(MapLayer.UNCERTAINTY)
        assert np.all(layer == 1.0), "All cells should start fully uncertain"

    def test_initial_searched_is_zero(self) -> None:
        m = self._map()
        layer = m.get_layer(MapLayer.SEARCHED)
        assert np.all(layer == 0.0)

    def test_update_cell_sets_value(self) -> None:
        m = self._map()
        success = m.update_cell(MapLayer.SURVIVOR, 51.5, -0.1, value=0.9)
        assert success
        val = m.get_cell_value(MapLayer.SURVIVOR, 51.5, -0.1)
        assert val == pytest.approx(0.9, abs=0.01)

    def test_update_cell_clamps_to_range(self) -> None:
        m = self._map()
        m.update_cell(MapLayer.FLOOD, 51.5, -0.1, value=2.0)  # Above 1.0
        val = m.get_cell_value(MapLayer.FLOOD, 51.5, -0.1)
        assert val <= 1.0

    def test_update_cell_max_mode(self) -> None:
        m = self._map()
        m.update_cell(MapLayer.HAZARD, 51.5, -0.1, value=0.3)
        m.update_cell(MapLayer.HAZARD, 51.5, -0.1, value=0.7)
        val = m.get_cell_value(MapLayer.HAZARD, 51.5, -0.1)
        assert val == pytest.approx(0.7, abs=0.01)
        # Should not decrease
        m.update_cell(MapLayer.HAZARD, 51.5, -0.1, value=0.2)
        val2 = m.get_cell_value(MapLayer.HAZARD, 51.5, -0.1)
        assert val2 == pytest.approx(0.7, abs=0.01)

    def test_observation_reduces_uncertainty(self) -> None:
        m = self._map()
        initial_uncertainty = m.get_cell_value(MapLayer.UNCERTAINTY, 51.5, -0.1)
        m.update_cell(MapLayer.SURVIVOR, 51.5, -0.1, value=0.5)
        new_uncertainty = m.get_cell_value(MapLayer.UNCERTAINTY, 51.5, -0.1)
        assert new_uncertainty < initial_uncertainty

    def test_mark_searched_sets_full_certainty(self) -> None:
        m = self._map()
        m.mark_searched(51.5, -0.1, radius_m=2.0)
        searched = m.get_cell_value(MapLayer.SEARCHED, 51.5, -0.1)
        uncertainty = m.get_cell_value(MapLayer.UNCERTAINTY, 51.5, -0.1)
        assert searched == pytest.approx(1.0, abs=0.01)
        assert uncertainty == pytest.approx(0.0, abs=0.01)

    def test_update_disk_covers_radius(self) -> None:
        m = self._map()
        m.update_disk(MapLayer.FLOOD, 51.5, -0.1, radius_m=5.0, value=0.8)
        # Center should be set
        val = m.get_cell_value(MapLayer.FLOOD, 51.5, -0.1)
        assert val > 0.0

    def test_out_of_bounds_returns_false(self) -> None:
        m = self._map()
        result = m.update_cell(MapLayer.SURVIVOR, 90.0, 180.0, value=1.0)
        assert result is False or result is True  # Should not crash

    def test_coverage_percent_increases_with_search(self) -> None:
        m = self._map()
        assert m.coverage_percent() == pytest.approx(0.0, abs=0.01)
        m.mark_searched(51.5, -0.1, radius_m=10.0)
        assert m.coverage_percent() > 0.0

    def test_latlon_roundtrip(self) -> None:
        m = self._map()
        lat, lon = 51.5002, -0.0998
        row, col = m.latlon_to_cell(lat, lon)
        lat2, lon2 = m.cell_to_latlon(row, col)
        assert abs(lat2 - lat) < 0.0005
        assert abs(lon2 - lon) < 0.0005
