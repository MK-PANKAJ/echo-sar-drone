"""
ECHO-SAR Intelligence — Semantic Map
======================================
Maintains a 2D geo-referenced semantic map updated incrementally
as the drone explores the search area.

Map layers (each cell stores a value in [0.0, 1.0] unless noted):
    occupancy      → Probability a cell contains an obstacle
    flood          → Probability a cell contains flood/standing water
    hazard         → Maximum hazard severity observed in a cell
    survivor       → Maximum survivor detection confidence observed
    thermal        → Maximum thermal anomaly score observed
    searched       → Whether a cell has been observed (0.0=unexplored, 1.0=searched)
    uncertainty    → Inverse of searched (1.0=fully uncertain)

All writes are geo-tagged using the drone's current position.
The map is published as SemanticMapUpdate events to Autonomy.

Coordinate system:
    Cells are indexed as (row, col) where:
    - row increases northward
    - col increases eastward
    - origin is set at mission start (home position)
"""

from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional

import numpy as np

logger = logging.getLogger(__name__)


class MapLayer(str, Enum):
    OCCUPANCY = "occupancy"
    FLOOD = "flood"
    HAZARD = "hazard"
    SURVIVOR = "survivor"
    THERMAL = "thermal"
    SEARCHED = "searched"
    UNCERTAINTY = "uncertainty"


@dataclass
class SemanticMapConfig:
    """
    Configuration for the semantic map.

    Attributes:
        resolution_m: Meters per cell.
        width_cells: Map width in cells (East-West).
        height_cells: Map height in cells (North-South).
        decay_rate: How quickly old observations decay (per update cycle).
            0.0 = no decay, 1.0 = full reset each cycle.
    """

    resolution_m: float = 1.0
    width_cells: int = 500
    height_cells: int = 500
    decay_rate: float = 0.001


class SemanticMap:
    """
    2D geo-referenced semantic map for ECHO-SAR.

    The map is initialized with full uncertainty and updated as the drone
    flies over and perceives the environment.

    Args:
        config: Map configuration.
        origin_lat: Latitude of map cell (0,0) [decimal degrees].
        origin_lon: Longitude of map cell (0,0) [decimal degrees].
    """

    def __init__(
        self,
        config: Optional[SemanticMapConfig] = None,
        origin_lat: float = 0.0,
        origin_lon: float = 0.0,
    ) -> None:
        self._config = config or SemanticMapConfig()
        self._origin_lat = origin_lat
        self._origin_lon = origin_lon
        h, w = self._config.height_cells, self._config.width_cells

        self._layers: dict[MapLayer, np.ndarray] = {
            MapLayer.OCCUPANCY:   np.zeros((h, w), dtype=np.float32),
            MapLayer.FLOOD:       np.zeros((h, w), dtype=np.float32),
            MapLayer.HAZARD:      np.zeros((h, w), dtype=np.float32),
            MapLayer.SURVIVOR:    np.zeros((h, w), dtype=np.float32),
            MapLayer.THERMAL:     np.zeros((h, w), dtype=np.float32),
            MapLayer.SEARCHED:    np.zeros((h, w), dtype=np.float32),
            MapLayer.UNCERTAINTY: np.ones((h, w), dtype=np.float32),
        }
        self._update_count = 0
        logger.info(
            "SemanticMap initialized: %d×%d cells @ %.1fm/cell, origin=(%.6f, %.6f)",
            w, h, self._config.resolution_m, origin_lat, origin_lon,
        )

    # ------------------------------------------------------------------
    # Write methods
    # ------------------------------------------------------------------

    def update_cell(
        self,
        layer: MapLayer,
        lat: float,
        lon: float,
        value: float,
        mode: str = "max",
    ) -> bool:
        """
        Update a single cell in the specified layer.

        Args:
            layer: Which layer to update.
            lat: Latitude of the observation.
            lon: Longitude of the observation.
            value: New value [0.0, 1.0].
            mode: "max" (keep max), "set" (overwrite), "blend" (weighted avg).

        Returns:
            True if the cell was within bounds and updated.
        """
        row, col = self.latlon_to_cell(lat, lon)
        if not self._in_bounds(row, col):
            return False

        value = float(np.clip(value, 0.0, 1.0))
        arr = self._layers[layer]

        if mode == "max":
            arr[row, col] = max(arr[row, col], value)
        elif mode == "set":
            arr[row, col] = value
        elif mode == "blend":
            arr[row, col] = 0.7 * arr[row, col] + 0.3 * value
        else:
            arr[row, col] = value

        # Automatically update searched/uncertainty when any observation arrives
        if layer != MapLayer.SEARCHED and layer != MapLayer.UNCERTAINTY:
            self._layers[MapLayer.SEARCHED][row, col] = min(
                1.0, self._layers[MapLayer.SEARCHED][row, col] + 0.1
            )
            self._layers[MapLayer.UNCERTAINTY][row, col] = max(
                0.0, 1.0 - self._layers[MapLayer.SEARCHED][row, col]
            )

        return True

    def update_disk(
        self,
        layer: MapLayer,
        lat: float,
        lon: float,
        radius_m: float,
        value: float,
        mode: str = "max",
    ) -> None:
        """Update all cells within a circular geographic region."""
        radius_cells = max(1, int(radius_m / self._config.resolution_m))
        center_row, center_col = self.latlon_to_cell(lat, lon)

        for dr in range(-radius_cells, radius_cells + 1):
            for dc in range(-radius_cells, radius_cells + 1):
                if dr ** 2 + dc ** 2 <= radius_cells ** 2:
                    r, c = center_row + dr, center_col + dc
                    if self._in_bounds(r, c):
                        arr = self._layers[layer]
                        v = float(np.clip(value, 0.0, 1.0))
                        if mode == "max":
                            arr[r, c] = max(arr[r, c], v)
                        else:
                            arr[r, c] = v

    def mark_searched(self, lat: float, lon: float, radius_m: float = 5.0) -> None:
        """Mark a geographic area as searched."""
        self.update_disk(MapLayer.SEARCHED, lat, lon, radius_m, 1.0, mode="set")
        self.update_disk(MapLayer.UNCERTAINTY, lat, lon, radius_m, 0.0, mode="set")

    # ------------------------------------------------------------------
    # Read methods
    # ------------------------------------------------------------------

    def get_layer(self, layer: MapLayer) -> np.ndarray:
        """Return a copy of the specified layer array."""
        return self._layers[layer].copy()

    def get_cell_value(self, layer: MapLayer, lat: float, lon: float) -> float:
        """Return the value of a cell in the specified layer."""
        row, col = self.latlon_to_cell(lat, lon)
        if not self._in_bounds(row, col):
            return 0.0
        return float(self._layers[layer][row, col])

    def coverage_percent(self) -> float:
        """Return percentage of map area that has been searched."""
        return 100.0 * float(np.mean(self._layers[MapLayer.SEARCHED]))

    def unexplored_centroid(self) -> Optional[tuple[float, float]]:
        """Return the lat/lon of the centroid of the most unexplored region."""
        uncertainty = self._layers[MapLayer.UNCERTAINTY]
        if uncertainty.max() < 0.1:
            return None
        idx = np.argmax(uncertainty)
        row, col = np.unravel_index(idx, uncertainty.shape)
        return self.cell_to_latlon(int(row), int(col))

    # ------------------------------------------------------------------
    # Coordinate conversion
    # ------------------------------------------------------------------

    def latlon_to_cell(self, lat: float, lon: float) -> tuple[int, int]:
        """Convert lat/lon to (row, col) grid indices."""
        R = 6_371_000.0
        dlat = math.radians(lat - self._origin_lat)
        dlon = math.radians(lon - self._origin_lon)
        north_m = dlat * R
        east_m = dlon * R * math.cos(math.radians(self._origin_lat))
        col = int(east_m / self._config.resolution_m)
        row = int(north_m / self._config.resolution_m)
        return (
            max(0, min(row, self._config.height_cells - 1)),
            max(0, min(col, self._config.width_cells - 1)),
        )

    def cell_to_latlon(self, row: int, col: int) -> tuple[float, float]:
        """Convert (row, col) cell indices back to lat/lon."""
        R = 6_371_000.0
        north_m = row * self._config.resolution_m
        east_m = col * self._config.resolution_m
        lat = self._origin_lat + math.degrees(north_m / R)
        lon = self._origin_lon + math.degrees(
            east_m / (R * math.cos(math.radians(self._origin_lat)))
        )
        return lat, lon

    def _in_bounds(self, row: int, col: int) -> bool:
        return (
            0 <= row < self._config.height_cells
            and 0 <= col < self._config.width_cells
        )
